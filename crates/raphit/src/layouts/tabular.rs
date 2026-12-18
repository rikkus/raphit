//! Tabular layout.
//!
//! Places nodes in a regular grid of rows and columns and **resets all edge
//! routes**: tabular layout only places nodes, so every edge bend is removed.
//! All six modes are implemented:
//!
//! * `AutoSize` – near-square grid (`columns = ceil(sqrt(n))`),
//! * `SingleRow` / `SingleColumn`,
//! * `FixedSize` – `row_count * column_count` must hold every node,
//! * `ExistingTable` – reuse top-level table nodes, their row/column bands
//!   and the node-to-cell assignments (at most one node per cell),
//! * `FromSketch` – derive rows from overlapping y ranges and columns from
//!   overlapping x ranges of the input drawing.
//!
//! Cell sizes are the maximum of the configured minimum and the largest node
//! (optionally including its labels) plus the cell inset.  Nodes are aligned
//! inside their cell according to the vertical/horizontal alignment options.
//! With `consider_edges` the node-to-cell assignment is improved by a
//! deterministic BFS seed plus a pairwise-swap local search on the total
//! (unweighted Manhattan) edge length in grid coordinates.
//!
//! ## Scope and table handling
//!
//! * `AutoSize`, `SingleRow`, `SingleColumn`, `FixedSize` and `FromSketch`
//!   treat the **top-level items** of the graph as table items.  A top-level
//!   plain group is laid out recursively (near-square) and then acts as one
//!   larger cell item.  Because moving nodes inside a table node would
//!   invalidate its fixed cell membership, graphs that contain table nodes are
//!   rejected in these modes with [`LayoutError::InvalidTable`]: use
//!   `ExistingTable` to arrange the contents of an existing table.
//! * `ExistingTable` requires at least one top-level table node, every node
//!   must belong to one of those tables, and each cell may hold at most one
//!   node.  Row and column bands are resized from their minimum sizes and the
//!   contained nodes, the table node is grown to enclose the whole grid, and
//!   the table nodes are placed left to right.  Nodes are aligned inside the
//!   cell content area (cell band minus row/column insets and the cell inset).
//!   Group containers inside a table are rejected for this mode because their
//!   contents would share cells with the group itself.
//! * Nodes that are not part of any table in `ExistingTable` mode are rejected
//!   with `InvalidTable`; this keeps the "one node per cell" contract explicit.

use crate::errors::{LayoutError, LayoutResult};
use crate::geometry::{Insets, Point, Rect};
use crate::graph::{Graph, Node, NodeId};
use crate::options::{Alignment, HorizontalAlignment, LayoutOptions, TabularMode, TabularOptions};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const EPS: f64 = 1e-7;

/// Public entry point for `LayoutKind::Tabular`.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let opt = &options.tabular;
    if opt.mode == TabularMode::ExistingTable {
        layout_existing_table(graph, opt, options)
    } else {
        if graph.has_tables() {
            return Err(LayoutError::invalid_table(
                "tabular layout modes other than ExistingTable cannot rearrange the contents of table nodes; use ExistingTable",
            ));
        }
        layout_free(graph, opt)
    }
}

// ---------------------------------------------------------------------------
// Shared extents / alignment / band helpers
// ---------------------------------------------------------------------------

/// Bounding box of a node together with (optionally) its labels, expressed
/// relative to the node center.
#[derive(Clone, Copy, Debug)]
struct Extent {
    w: f64,
    h: f64,
    off_x: f64,
    off_y: f64,
}

fn extent_of(node: &Node, include_labels: bool) -> Extent {
    let mut min_x = -node.width * 0.5;
    let mut max_x = node.width * 0.5;
    let mut min_y = -node.height * 0.5;
    let mut max_y = node.height * 0.5;
    if include_labels {
        for label in &node.labels {
            min_x = min_x.min(label.dx - label.width * 0.5);
            max_x = max_x.max(label.dx + label.width * 0.5);
            min_y = min_y.min(label.dy - label.height * 0.5);
            max_y = max_y.max(label.dy + label.height * 0.5);
        }
    }
    Extent {
        w: (max_x - min_x).max(1.0),
        h: (max_y - min_y).max(1.0),
        off_x: (min_x + max_x) * 0.5,
        off_y: (min_y + max_y) * 0.5,
    }
}

/// Center a node's extent box inside `content` according to the alignment
/// options and return the required node center.
fn aligned_center(ext: Extent, content: Rect, h: HorizontalAlignment, v: Alignment) -> Point {
    let box_cx = match h {
        HorizontalAlignment::Left => content.left() + ext.w * 0.5,
        HorizontalAlignment::Center => content.center().x,
        HorizontalAlignment::Right => content.right() - ext.w * 0.5,
    };
    let box_cy = match v {
        Alignment::Top => content.top() + ext.h * 0.5,
        Alignment::Center => content.center().y,
        Alignment::Bottom => content.bottom() - ext.h * 0.5,
    };
    Point::new(box_cx - ext.off_x, box_cy - ext.off_y)
}

/// Content rectangle of a cell: row band × column band, shrunk by both band
/// insets and the cell inset on all four sides.
#[allow(clippy::too_many_arguments)]
fn cell_content_rect(
    col_left: f64,
    col_right: f64,
    row_top: f64,
    row_bottom: f64,
    row_inset: Insets,
    col_inset: Insets,
    pad: f64,
) -> Rect {
    let left = col_left + row_inset.left + col_inset.left + pad;
    let right = col_right - row_inset.right - col_inset.right - pad;
    let top = row_top + row_inset.top + col_inset.top + pad;
    let bottom = row_bottom - row_inset.bottom - col_inset.bottom - pad;
    let w = (right - left).max(0.0);
    let h = (bottom - top).max(0.0);
    Rect::new(left, top, w, h)
}

fn band_offsets(sizes: &[f64], start: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(sizes.len());
    let mut cur = start;
    for &s in sizes {
        let s = s.max(0.0);
        out.push((cur, cur + s));
        cur += s;
    }
    out
}

fn reset_edges(graph: &mut Graph) {
    for edge in &mut graph.edges {
        edge.route.clear();
        for label in &mut edge.labels {
            label.position = None;
        }
    }
}

// ---------------------------------------------------------------------------
// Free-standing tabular modes (AutoSize, SingleRow, SingleColumn, FixedSize,
// FromSketch)
// ---------------------------------------------------------------------------

fn layout_free(graph: &mut Graph, opt: &TabularOptions) -> LayoutResult<()> {
    let items = graph.top_level();
    if !items.is_empty() {
        layout_items(graph, &items, opt, opt.mode)?;
    }
    reset_edges(graph);
    Ok(())
}

fn union_rects(rects: &[Rect]) -> Option<Rect> {
    let mut iter = rects.iter();
    let first = *iter.next()?;
    let mut out = first;
    for r in iter {
        out = out.union(r);
    }
    Some(out)
}

/// Recursively lay out `items` (all at one hierarchy level) as a table.
/// Nested groups are laid out first (near-square) and then act as a single
/// cell item; their box is recomputed from the children plus `group_insets`.
fn layout_items(
    graph: &mut Graph,
    items: &[NodeId],
    opt: &TabularOptions,
    mode: TabularMode,
) -> LayoutResult<()> {
    let n = items.len();
    if n == 0 {
        return Ok(());
    }
    // Capture the original rectangles *before* anything moves: FromSketch uses
    // the drawing as it was supplied by the user.
    let orig_rects: Vec<Rect> = items.iter().map(|&i| graph.nodes[i].rect()).collect();

    // Bottom-up: lay out the contents of top-level groups.
    for &item in items {
        let children = graph.direct_children(item);
        if children.is_empty() {
            continue;
        }
        layout_items(graph, &children, opt, TabularMode::AutoSize)?;
        let rects: Vec<Rect> = children.iter().map(|&c| graph.nodes[c].rect()).collect();
        if let Some(bbox) = union_rects(&rects) {
            let insets = graph.nodes[item].group_insets;
            let new_rect = bbox.expand_by(insets);
            graph.nodes[item].center = new_rect.center();
            graph.nodes[item].width = new_rect.width.max(1.0);
            graph.nodes[item].height = new_rect.height.max(1.0);
        }
    }

    let assignment = match mode {
        TabularMode::FromSketch => assign_from_sketch(&orig_rects),
        _ => assign_grid(graph, items, opt, mode)?,
    };
    let extents: Vec<Extent> = items
        .iter()
        .map(|&i| extent_of(&graph.nodes[i], opt.consider_node_labels))
        .collect();
    let pad = opt.cell_inset.max(0.0);

    let mut row_h = vec![opt.min_row_height.max(0.0); assignment.rows];
    let mut col_w = vec![opt.min_column_width.max(0.0); assignment.cols];
    for (i, &(r, c)) in assignment.cells.iter().enumerate() {
        row_h[r] = row_h[r].max(extents[i].h + 2.0 * pad);
        col_w[c] = col_w[c].max(extents[i].w + 2.0 * pad);
    }
    let rows = band_offsets(&row_h, 0.0);
    let cols = band_offsets(&col_w, 0.0);
    let zero = Insets::ZERO;
    let targets: Vec<Point> = assignment
        .cells
        .iter()
        .enumerate()
        .map(|(i, &(r, c))| {
            let content =
                cell_content_rect(cols[c].0, cols[c].1, rows[r].0, rows[r].1, zero, zero, pad);
            aligned_center(
                extents[i],
                content,
                opt.horizontal_alignment,
                opt.vertical_alignment,
            )
        })
        .collect();

    for (i, &item) in items.iter().enumerate() {
        let target = targets[i];
        if graph.direct_children(item).is_empty() {
            graph.nodes[item].center = target;
        } else {
            // A group acts as one item: translate its complete subtree.
            let delta = target - graph.nodes[item].center;
            graph.translate_subtree(item, delta);
        }
    }
    Ok(())
}

struct Assignment {
    rows: usize,
    cols: usize,
    /// Cell (row, column) for each item, in item order.
    cells: Vec<(usize, usize)>,
}

fn auto_dimensions(n: usize) -> (usize, usize) {
    if n == 0 {
        return (0, 1);
    }
    let cols = (n as f64).sqrt().ceil().max(1.0) as usize;
    let rows = (n + cols - 1) / cols;
    (rows, cols)
}

fn grid_dimensions(
    mode: TabularMode,
    opt: &TabularOptions,
    n: usize,
) -> LayoutResult<(usize, usize)> {
    match mode {
        TabularMode::AutoSize => Ok(auto_dimensions(n)),
        TabularMode::SingleRow => Ok((1, n.max(1))),
        TabularMode::SingleColumn => Ok((n.max(1), 1)),
        TabularMode::FixedSize => {
            let mut rows = opt.row_count;
            let mut cols = opt.column_count;
            if rows == 0 && cols == 0 {
                return Ok(auto_dimensions(n));
            }
            if rows == 0 {
                rows = (n + cols - 1) / cols;
            } else if cols == 0 {
                cols = (n + rows - 1) / rows;
            }
            let cells = rows
                .checked_mul(cols)
                .ok_or_else(|| LayoutError::invalid_table("fixed table dimensions overflow"))?;
            if cells < n {
                return Err(LayoutError::invalid_table(format!(
                    "fixed table size {rows} x {cols} = {cells} cells cannot hold {n} nodes"
                )));
            }
            Ok((rows, cols))
        }
        _ => Ok(auto_dimensions(n)),
    }
}

/// Item adjacency derived from graph edges, used by the `consider_edges`
/// heuristic.  Endpoints are mapped to the top-level item that contains them.
fn item_edges(graph: &Graph, items: &[NodeId]) -> Vec<(usize, usize, f64)> {
    let n = graph.nodes.len();
    let mut owner = vec![usize::MAX; n];
    for (ii, &item) in items.iter().enumerate() {
        owner[item] = ii;
        for d in graph.descendants(item) {
            if d < n {
                owner[d] = ii;
            }
        }
    }
    let mut weights: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    for edge in &graph.edges {
        let (a, b) = (owner[edge.source], owner[edge.target]);
        if a == usize::MAX || b == usize::MAX || a == b {
            continue;
        }
        let key = if a < b { (a, b) } else { (b, a) };
        *weights.entry(key).or_insert(0.0) += 1.0;
    }
    weights.into_iter().map(|((a, b), w)| (a, b, w)).collect()
}

fn assignment_cost(cells: &[(usize, usize)], edges: &[(usize, usize, f64)]) -> f64 {
    let mut total = 0.0;
    for &(a, b, w) in edges {
        let (ar, ac) = cells[a];
        let (br, bc) = cells[b];
        total += w * ((ar as f64 - br as f64).abs() + (ac as f64 - bc as f64).abs());
    }
    total
}

fn bfs_order(n: usize, edges: &[(usize, usize, f64)]) -> Vec<usize> {
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b, _) in edges {
        if a < n && b < n && a != b {
            adj[a].push(b);
            adj[b].push(a);
        }
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    let mut seen = vec![false; n];
    let mut order = Vec::with_capacity(n);
    for start in 0..n {
        if seen[start] {
            continue;
        }
        let mut queue = VecDeque::new();
        queue.push_back(start);
        seen[start] = true;
        while let Some(u) = queue.pop_front() {
            order.push(u);
            for &v in &adj[u] {
                if !seen[v] {
                    seen[v] = true;
                    queue.push_back(v);
                }
            }
        }
    }
    order
}

fn assign_grid(
    graph: &Graph,
    items: &[NodeId],
    opt: &TabularOptions,
    mode: TabularMode,
) -> LayoutResult<Assignment> {
    let n = items.len();
    let (rows, cols) = grid_dimensions(mode, opt, n)?;
    let mut cells: Vec<(usize, usize)> = (0..n).map(|i| (i / cols, i % cols)).collect();
    if n > 1 && opt.consider_edges {
        let edges = item_edges(graph, items);
        if !edges.is_empty() {
            let mut best = assignment_cost(&cells, &edges);
            let order = bfs_order(n, &edges);
            if order.len() == n {
                let mut bfs_cells = vec![(0usize, 0usize); n];
                for (pos, &item) in order.iter().enumerate() {
                    bfs_cells[item] = (pos / cols, pos % cols);
                }
                let c = assignment_cost(&bfs_cells, &edges);
                if c + 1e-9 < best {
                    best = c;
                    cells = bfs_cells;
                }
            }
            // Pairwise-swap local search.  For large tables we only keep the
            // BFS seed (the search is quadratic per pass).
            if n <= 96 {
                let mut improved = true;
                let mut passes = 0usize;
                while improved && passes < 16 {
                    improved = false;
                    passes += 1;
                    for i in 0..n {
                        for j in (i + 1)..n {
                            if cells[i] == cells[j] {
                                continue;
                            }
                            cells.swap(i, j);
                            let c = assignment_cost(&cells, &edges);
                            if c + 1e-9 < best {
                                best = c;
                                improved = true;
                            } else {
                                cells.swap(i, j);
                            }
                        }
                    }
                }
            }
        }
    }
    Ok(Assignment { rows, cols, cells })
}

/// Group intervals into connected components of overlapping ranges.
fn overlap_components(intervals: &[(f64, f64)]) -> Vec<Vec<usize>> {
    let n = intervals.len();
    let mut seen = vec![false; n];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for start in 0..n {
        if seen[start] {
            continue;
        }
        let mut comp = Vec::new();
        let mut stack = vec![start];
        seen[start] = true;
        while let Some(u) = stack.pop() {
            comp.push(u);
            let (u0, u1) = intervals[u];
            for v in 0..n {
                if seen[v] {
                    continue;
                }
                let (v0, v1) = intervals[v];
                // A line crosses both boxes iff their closed intervals overlap.
                if u0 <= v1 + EPS && v0 <= u1 + EPS {
                    seen[v] = true;
                    stack.push(v);
                }
            }
        }
        comp.sort_unstable();
        comps.push(comp);
    }
    comps
}

fn assign_from_sketch(rects: &[Rect]) -> Assignment {
    let n = rects.len();
    if n == 0 {
        return Assignment {
            rows: 0,
            cols: 1,
            cells: Vec::new(),
        };
    }
    let y_intervals: Vec<(f64, f64)> = rects.iter().map(|r| (r.top(), r.bottom())).collect();
    let x_intervals: Vec<(f64, f64)> = rects.iter().map(|r| (r.left(), r.right())).collect();
    let y_comps = overlap_components(&y_intervals);
    let x_comps = overlap_components(&x_intervals);

    let mean = |comp: &[usize], f: &dyn Fn(&Rect) -> f64| -> f64 {
        let mut v: Vec<f64> = comp.iter().map(|&i| f(&rects[i])).collect();
        v.sort_by(|a, b| a.total_cmp(b));
        v[v.len() / 2]
    };
    let mut rows_sorted: Vec<(f64, Vec<usize>)> = y_comps
        .into_iter()
        .map(|c| (mean(&c, &|r| r.center().y), c))
        .collect();
    rows_sorted.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.first().cmp(&b.1.first()))
    });
    let mut cols_sorted: Vec<(f64, Vec<usize>)> = x_comps
        .into_iter()
        .map(|c| (mean(&c, &|r| r.center().x), c))
        .collect();
    cols_sorted.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.first().cmp(&b.1.first()))
    });

    let mut row_of = vec![0usize; n];
    for (ri, (_, comp)) in rows_sorted.iter().enumerate() {
        for &i in comp {
            row_of[i] = ri;
        }
    }
    let mut col_of = vec![0usize; n];
    for (ci, (_, comp)) in cols_sorted.iter().enumerate() {
        for &i in comp {
            col_of[i] = ci;
        }
    }
    let rows = rows_sorted.len().max(1);
    let mut cols = cols_sorted.len().max(1);
    let mut cells = vec![(0usize, 0usize); n];
    // Resolve multiple nodes that the sketch mapped to the same cell: keep the
    // earlier column and push later ones to the next free column of that row,
    // preserving the left-to-right sketch order.
    for r in 0..rows {
        let mut members: Vec<usize> = (0..n).filter(|&i| row_of[i] == r).collect();
        members.sort_by(|&a, &b| {
            col_of[a]
                .cmp(&col_of[b])
                .then_with(|| rects[a].center().x.total_cmp(&rects[b].center().x))
                .then_with(|| a.cmp(&b))
        });
        let mut used: BTreeSet<usize> = BTreeSet::new();
        for i in members {
            let mut c = col_of[i];
            while used.contains(&c) {
                c += 1;
            }
            used.insert(c);
            cells[i] = (r, c);
            cols = cols.max(c + 1);
        }
    }
    Assignment { rows, cols, cells }
}

// ---------------------------------------------------------------------------
// ExistingTable
// ---------------------------------------------------------------------------

fn layout_existing_table(
    graph: &mut Graph,
    opt: &TabularOptions,
    options: &LayoutOptions,
) -> LayoutResult<()> {
    let n = graph.nodes.len();
    let top_tables: Vec<usize> = graph
        .tables
        .iter()
        .enumerate()
        .filter(|(_, t)| t.node < n && graph.nodes[t.node].parent.is_none())
        .map(|(i, _)| i)
        .collect();
    if top_tables.is_empty() {
        return Err(LayoutError::invalid_table(
            "ExistingTable mode requires at least one top-level table node",
        ));
    }

    let mut table_of: Vec<Option<usize>> = vec![None; n];
    for &ti in &top_tables {
        let owner = graph.tables[ti].node;
        table_of[owner] = Some(ti);
        for i in 0..n {
            if i == owner {
                continue;
            }
            if graph.nodes[i].table == Some(ti)
                || (graph.nodes[i].table.is_none() && graph.is_ancestor(owner, i))
            {
                table_of[i] = Some(ti);
            }
        }
    }
    for (i, slot) in table_of.iter().enumerate() {
        if slot.is_none() {
            return Err(LayoutError::invalid_table(format!(
                "ExistingTable mode: node {i} ('{}') does not belong to any top-level table",
                graph.nodes[i].id
            )));
        }
    }

    // Validate the table topology and assign each node to a unique cell.
    let mut plans: Vec<TablePlan> = Vec::with_capacity(top_tables.len());
    for &ti in &top_tables {
        let owner = graph.tables[ti].node;
        let t = &graph.tables[ti];
        let rows_n = t.rows.len();
        let cols_n = t.columns.len();
        if rows_n == 0 && cols_n == 0 {
            return Err(LayoutError::invalid_table(format!(
                "ExistingTable mode: table '{}' has neither rows nor columns",
                graph.nodes[owner].id
            )));
        }
        let mut cells: BTreeMap<(usize, usize), NodeId> = BTreeMap::new();
        for i in 0..n {
            if table_of[i] != Some(ti) || i == owner {
                continue;
            }
            if !graph.direct_children(i).is_empty() {
                return Err(LayoutError::invalid_table(format!(
                    "ExistingTable mode: group node {i} ('{}') inside a table would share cells with its children",
                    graph.nodes[i].id
                )));
            }
            let node = &graph.nodes[i];
            let r = if rows_n > 0 {
                match node.row {
                    Some(r) if r < rows_n => r,
                    Some(r) => {
                        return Err(LayoutError::invalid_table(format!(
                            "node {i} ('{}') has out-of-range row {r} in table {ti}",
                            node.id
                        )))
                    }
                    None => {
                        return Err(LayoutError::invalid_table(format!(
                            "node {i} ('{}') has no table row in ExistingTable mode",
                            node.id
                        )))
                    }
                }
            } else {
                0
            };
            let c = if cols_n > 0 {
                match node.column {
                    Some(c) if c < cols_n => c,
                    Some(c) => {
                        return Err(LayoutError::invalid_table(format!(
                            "node {i} ('{}') has out-of-range column {c} in table {ti}",
                            node.id
                        )))
                    }
                    None => {
                        return Err(LayoutError::invalid_table(format!(
                            "node {i} ('{}') has no table column in ExistingTable mode",
                            node.id
                        )))
                    }
                }
            } else {
                0
            };
            if let Some(prev) = cells.insert((r, c), i) {
                return Err(LayoutError::invalid_table(format!(
                    "ExistingTable mode: table {ti} cell ({r}, {c}) contains more than one node ('{}' and '{}'); only one node per cell is allowed",
                    graph.nodes[prev].id, graph.nodes[i].id
                )));
            }
        }
        plans.push(TablePlan {
            table: ti,
            owner,
            rows_n,
            cols_n,
            cells,
        });
    }

    let pad = opt.cell_inset.max(0.0);
    let gap = options.swimlane.min_node_distance.max(20.0);

    // First compute all sizes in table-local coordinates (node centers only;
    // we can size the grid from the extents without moving anything yet).
    #[derive(Debug, Clone)]
    struct PlacedTable {
        row_sizes: Vec<f64>,
        col_sizes: Vec<f64>,
        width: f64,
        height: f64,
    }
    let mut placed: Vec<PlacedTable> = Vec::with_capacity(plans.len());
    for plan in &plans {
        let t = &graph.tables[plan.table];
        let mut row_sizes: Vec<f64> = (0..plan.rows_n)
            .map(|r| t.rows[r].min_size.max(0.0))
            .collect();
        let mut col_sizes: Vec<f64> = (0..plan.cols_n)
            .map(|c| t.columns[c].min_size.max(0.0))
            .collect();
        // Rows/columns that exist but contain no node still use their minimum
        // size (or the configured minimum cell dimension).
        for r in 0..plan.rows_n {
            row_sizes[r] = row_sizes[r].max(0.0);
        }
        for c in 0..plan.cols_n {
            col_sizes[c] = col_sizes[c].max(0.0);
        }
        for (&(r, c), &ni) in &plan.cells {
            let ext = extent_of(&graph.nodes[ni], opt.consider_node_labels);
            let (rt, rb, rl, rr) = if plan.rows_n > 0 {
                let b = &t.rows[r];
                (b.inset.top, b.inset.bottom, b.inset.left, b.inset.right)
            } else {
                (0.0, 0.0, 0.0, 0.0)
            };
            let (ct, cb, cl, cr) = if plan.cols_n > 0 {
                let b = &t.columns[c];
                (b.inset.top, b.inset.bottom, b.inset.left, b.inset.right)
            } else {
                (0.0, 0.0, 0.0, 0.0)
            };
            let need_h = ext.h + 2.0 * pad + rt + rb + ct + cb;
            let need_w = ext.w + 2.0 * pad + rl + rr + cl + cr;
            if plan.rows_n > 0 {
                row_sizes[r] = row_sizes[r].max(need_h);
            } else {
                row_sizes = vec![row_sizes.first().copied().unwrap_or(0.0).max(need_h)];
            }
            if plan.cols_n > 0 {
                col_sizes[c] = col_sizes[c].max(need_w);
            } else {
                col_sizes = vec![col_sizes.first().copied().unwrap_or(0.0).max(need_w)];
            }
        }
        // A rows-empty or columns-empty table still has one implicit band.
        if plan.rows_n == 0 && row_sizes.is_empty() {
            row_sizes.push(0.0);
        }
        if plan.cols_n == 0 && col_sizes.is_empty() {
            col_sizes.push(0.0);
        }
        let width = t.insets.horizontal() + col_sizes.iter().sum::<f64>();
        let height = t.insets.vertical() + row_sizes.iter().sum::<f64>();
        placed.push(PlacedTable {
            row_sizes,
            col_sizes,
            width,
            height,
        });
    }

    // Place tables left to right, top-aligned.
    let mut cursor = 0.0f64;
    for (pi, plan) in plans.iter().enumerate() {
        let pt = &placed[pi];
        let table_insets = graph.tables[plan.table].insets;
        let row_insets: Vec<Insets> = graph.tables[plan.table]
            .rows
            .iter()
            .map(|b| b.inset)
            .collect();
        let col_insets: Vec<Insets> = graph.tables[plan.table]
            .columns
            .iter()
            .map(|b| b.inset)
            .collect();
        let table_rect = Rect::new(cursor, 0.0, pt.width.max(1.0), pt.height.max(1.0));
        graph.nodes[plan.owner].center = table_rect.center();
        graph.nodes[plan.owner].width = table_rect.width;
        graph.nodes[plan.owner].height = table_rect.height;

        let inner = table_rect.shrink_by(table_insets);
        let rows = band_offsets(&pt.row_sizes, inner.top());
        let cols = band_offsets(&pt.col_sizes, inner.left());
        let row_sizes_out: Vec<f64> = rows.iter().map(|(a, b)| b - a).collect();
        let col_sizes_out: Vec<f64> = cols.iter().map(|(a, b)| b - a).collect();
        if plan.rows_n > 0 {
            for (r, band) in graph.tables[plan.table].rows.iter_mut().enumerate() {
                band.size = row_sizes_out[r];
            }
        }
        if plan.cols_n > 0 {
            for (c, band) in graph.tables[plan.table].columns.iter_mut().enumerate() {
                band.size = col_sizes_out[c];
            }
        }

        for (&(r, c), &ni) in &plan.cells {
            let (row_inset, col_inset) = (
                if plan.rows_n > 0 {
                    row_insets[r]
                } else {
                    Insets::ZERO
                },
                if plan.cols_n > 0 {
                    col_insets[c]
                } else {
                    Insets::ZERO
                },
            );
            let (rt, rb) = rows[r];
            let (cl, cr_) = cols[c];
            let content = cell_content_rect(cl, cr_, rt, rb, row_inset, col_inset, pad);
            let ext = extent_of(&graph.nodes[ni], opt.consider_node_labels);
            let center = aligned_center(
                ext,
                content,
                opt.horizontal_alignment,
                opt.vertical_alignment,
            );
            graph.nodes[ni].center = center;
        }
        cursor += pt.width.max(1.0) + gap;
    }

    reset_edges(graph);
    Ok(())
}

struct TablePlan {
    table: usize,
    owner: NodeId,
    rows_n: usize,
    cols_n: usize,
    cells: BTreeMap<(usize, usize), NodeId>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_dimensions_are_near_square() {
        assert_eq!(auto_dimensions(9), (3, 3));
        assert_eq!(auto_dimensions(5), (2, 3));
        assert_eq!(auto_dimensions(1), (1, 1));
        assert_eq!(auto_dimensions(0), (0, 1));
    }

    #[test]
    fn sketch_clusters_overlapping_intervals() {
        let comps = overlap_components(&[(0.0, 10.0), (5.0, 15.0), (20.0, 30.0)]);
        assert_eq!(comps.len(), 2);
        assert_eq!(comps[0], vec![0, 1]);
        assert_eq!(comps[1], vec![2]);
    }

    #[test]
    fn extents_include_labels() {
        let mut n = Node::new("n", Point::ZERO, 40.0, 20.0);
        n.labels
            .push(crate::graph::NodeLabel::new("long", 80.0, 18.0).with_offset(0.0, 20.0));
        let e = extent_of(&n, true);
        assert!(e.w >= 80.0);
        assert!(
            (e.h - 39.0).abs() < 1e-9,
            "label extent height should be 39, got {}",
            e.h
        );
        let e2 = extent_of(&n, false);
        assert_eq!(e2.w, 40.0);
    }
}
