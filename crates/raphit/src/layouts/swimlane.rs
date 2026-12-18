//! Swimlane layouts: Hierarchical and Organic.
//!
//! Both layouts are table/swimlane-aware node layouts.  Only **top-level**
//! table/swimlane nodes create placement constraints: a table (or swimlane)
//! nested inside a group, or a nested table node, is treated as an ordinary
//! group.
//!
//! * [`layout_hierarchic`] arranges the contents of every top-level table in
//!   its fixed row/column bands.  In the canonical top-to-bottom orientation
//!   the rows are the primary layers and the columns are lateral lanes; a
//!   rows-only table is layered by its rows and its nodes receive a horizontal
//!   hierarchical rank, while a columns-only table keeps the columns as lanes
//!   and assigns the vertical rank from the edge structure.  Top-level tables
//!   are placed side by side with equal height; free nodes go below the
//!   leftmost table.  All four orientations are supported by transforming into
//!   canonical coordinates internally.
//! * [`layout_organic`] runs a deterministic force-directed simulation
//!   (Fruchterman-Reingold style attraction / repulsion with gravity toward the
//!   cell center), clamps every node to its cell content rectangle and repairs
//!   leftover overlaps.  The same canonical orientation mapping is used.
//!   `compact_swimlanes` controls whether the original band sizes are kept as
//!   lower bounds or the bands shrink to their content.  A table that contains
//!   a group container falls back to the table-constrained hierarchical
//!   placement so that the group can enclose its descendants without unrelated
//!   overlaps.
//!
//! ## Shared table engine
//!
//! Both layouts build a grid of **layer bands** (the vertical axis) and
//! **lane bands** (the horizontal axis) from the table's row/column bands and
//! their insets.  Leaf nodes are assigned to a layer and a lane; groups are
//! *derived* containers: their rectangle is recomputed bottom-up as the
//! bounding box of their children plus `group_insets`.  When a group spans
//! several rows (or lanes) the leaf placement reserves contiguous slots for the
//! group's children: leaves inside a row-spanning group are aligned to the same
//! slot across rows, and leaves of a lane-spanning group are pushed to the
//! boundary facing the other lane.  Because the base padding is at least the
//! largest group inset, the derived group box fits into that reservation.
//! A deterministic retry loop expands the padding when a derived group box
//! would still collide with an unrelated node.
//!
//! ## Edge routing
//!
//! The default routing style is orthogonal.  A sparse-grid A* router chooses
//! border ports on both endpoints, finds a minimum-cost axis-aligned path that
//! avoids unrelated node rectangles (and the endpoint rectangles themselves),
//! charges a bend penalty, and emits a full polyline whose first/last points
//! lie exactly on the source/target border.  Parallel edges get different port
//! fractions, self-loops get a small outside loop, and edge label positions are
//! recomputed from the final route.  `Straight` uses the clipped straight
//! segment; `Polyline`/`Octilinear`/`Curved` reuse the obstacle-avoiding
//! orthogonal polyline (known limitation: no true octilinear or curved edge
//! shape is produced).
//!
//! ## Deliberate simplifications
//!
//! * Group nodes may be moved with their complete subtree; nested (non
//!   top-level) table nodes are treated as ordinary groups and their row/column
//!   metadata is ignored.
//! * `selected_only` is a best-effort scope hint for the hierarchical layout:
//!   selected nodes are laid out normally, unselected nodes keep their cell
//!   membership and are still part of the same table grid (the swimlane
//!   layouts are global grid layouts; a partial swimlane layout is not
//!   meaningful without moving the lanes).
//! * `from_sketch` / `LayerAssignment::FromSketch` uses the initial
//!   coordinates for layer clustering and ordering; the other layer assignment
//!   policies are approximated by longest-path / BFS ranking.
//! * When a group spans non-adjacent rows and another unrelated node sits in a
//!   spanned row, the reservation heuristic is best effort: the overlap-repair
//!   loop increases the padding; samples in the repository contain only
//!   adjacent group spans.

use crate::errors::LayoutResult;
use crate::geometry::{
    clip_segment_to_rects, segment_intersects_rect_interior, Insets, Point, Rect,
};
use crate::graph::{point_at_fraction, Band, EdgeId, Graph, Node, NodeId};
use crate::options::{LayerAssignment, LayoutOptions, Orientation, RoutingStyle};
use crate::rng::Rng;
use crate::validation;
use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

const EPS: f64 = 1e-7;
/// Sort bias that pushes a leaf of a lane-spanning group to the end of the
/// leftmost lane or to the front of the rightmost lane.
const BIG_BIAS: f64 = 1.0e6;

// ===========================================================================
// Table membership helpers (shared with tabular / bpmn through `pub(crate)`)
// ===========================================================================

/// Index of the top-level table owner node for every top-level table, in
/// `graph.tables` order.  Only tables whose owner has no parent create
/// placement constraints.
pub(crate) fn top_level_table_ids(graph: &Graph) -> Vec<usize> {
    graph
        .tables
        .iter()
        .enumerate()
        .filter(|(_, t)| t.node < graph.nodes.len() && graph.nodes[t.node].parent.is_none())
        .map(|(i, _)| i)
        .collect()
}

/// Nodes belonging to the table `ti` (everything except the table owner).
/// The importer assigns `Node::table` to every descendant of a table node; a
/// node without a table id that is a descendant of the owner is included too.
pub(crate) fn table_member_nodes(graph: &Graph, ti: usize) -> Vec<NodeId> {
    let Some(table) = graph.tables.get(ti) else {
        return Vec::new();
    };
    let owner = table.node;
    if owner >= graph.nodes.len() {
        return Vec::new();
    }
    let mut out = Vec::new();
    for i in 0..graph.nodes.len() {
        if i == owner {
            continue;
        }
        let node = &graph.nodes[i];
        if node.table == Some(ti) || (node.table.is_none() && graph.is_ancestor(owner, i)) {
            out.push(i);
        }
    }
    out
}

/// The highest ancestor of `node` that is still below `owner` (or `node`
/// itself when it is a direct child).  Returns the node itself when the parent
/// chain does not reach `owner`.
pub(crate) fn top_item_of(graph: &Graph, owner: NodeId, node: NodeId) -> NodeId {
    let mut cur = node;
    let mut guard = 0usize;
    while let Some(p) = graph.nodes.get(cur).and_then(|n| n.parent) {
        if p == owner {
            return cur;
        }
        if p >= graph.nodes.len() || guard > graph.nodes.len() {
            break;
        }
        cur = p;
        guard += 1;
    }
    cur
}

/// A node is a *placement leaf* when it has no children.  A group with no
/// children (e.g. a collapsed/empty subprocess) is therefore still a leaf item.
pub(crate) fn is_placement_leaf(graph: &Graph, node: NodeId) -> bool {
    graph.direct_children(node).is_empty()
}

/// Bounding box of a node plus (optionally) its labels, relative to the node
/// center.  Used to make `consider_node_labels` grow the cell/slot size.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Extent {
    pub w: f64,
    pub h: f64,
    pub off_x: f64,
    pub off_y: f64,
}

pub(crate) fn effective_extent(node: &Node, include_labels: bool) -> Extent {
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

fn union_rects_opt(rects: impl Iterator<Item = Rect>) -> Option<Rect> {
    let mut out: Option<Rect> = None;
    for r in rects {
        out = Some(match out {
            Some(b) => b.union(&r),
            None => r,
        });
    }
    out
}

fn depth_of(graph: &Graph, node: NodeId) -> usize {
    graph.ancestors(node).len()
}

// ===========================================================================
// Generic grid placement engine (layers x lanes)
// ===========================================================================

/// One vertical band (a table row in the swimlane layouts, or a flow layer
/// inside a row for BPMN).  `size` is the initial band size and `min_size` the
/// floor respected by the engine; `inset` describes the row header / padding
/// that is reserved inside the band.
#[derive(Clone, Debug, Default)]
pub(crate) struct GridBand {
    pub size: f64,
    pub min_size: f64,
    pub inset: Insets,
}

impl GridBand {
    pub(crate) fn from_band(b: &Band) -> Self {
        Self {
            size: b.size,
            min_size: b.min_size,
            inset: b.inset,
        }
    }
    pub(crate) fn synthetic() -> Self {
        Self {
            size: 0.0,
            min_size: 0.0,
            inset: Insets::ZERO,
        }
    }
}

/// A leaf node assigned to a (layer, lane) cell.  `order` is the initial
/// ordering hint within the cell (node index, or initial x for sketch mode).
#[derive(Clone, Debug)]
pub(crate) struct GridCell {
    pub node: NodeId,
    pub layer: usize,
    pub lane: usize,
    pub order: f64,
}

/// Input for [`place_grid`].
#[derive(Clone, Debug)]
pub(crate) struct GridSpec {
    pub layers: Vec<GridBand>,
    pub lanes: Vec<GridBand>,
    pub cells: Vec<GridCell>,
    pub pad: f64,
    /// If true, bands may shrink to their content (bounded by `min_size`);
    /// otherwise the incoming band `size` is kept as a lower bound.
    pub compact: bool,
    pub allow_overlaps: bool,
    /// Run barycenter sweeps to order leaves inside cells (hierarchic layouts).
    pub reorder: bool,
    pub consider_node_labels: bool,
}

/// Result of [`place_grid`]; contains the final band sizes and the table size.
#[derive(Clone, Debug)]
pub(crate) struct GridOutcome {
    pub layers: Vec<GridBand>,
    pub lanes: Vec<GridBand>,
    pub layer_sizes: Vec<f64>,
    pub lane_sizes: Vec<f64>,
    pub width: f64,
    pub height: f64,
}

/// Recompute the geometry of all group containers inside a table from their
/// children, deepest first.  Returns the union of all members' rectangles.
fn recompute_table_containers(graph: &mut Graph, ti: usize) -> Option<Rect> {
    let members = table_member_nodes(graph, ti);
    let owner = graph.tables[ti].node;
    let mut containers: Vec<NodeId> = members
        .iter()
        .copied()
        .filter(|&i| !graph.direct_children(i).is_empty())
        .collect();
    containers.sort_by_key(|&i| (Reverse(depth_of(graph, i)), i));
    for g in containers {
        let children = graph.direct_children(g);
        if children.is_empty() {
            continue;
        }
        let bbox = union_rects_opt(children.iter().map(|&c| graph.nodes[c].rect()));
        if let Some(b) = bbox {
            let insets = graph.nodes[g].group_insets;
            let new_rect = b.expand_by(insets);
            if new_rect.is_finite() && new_rect.width > 0.0 && new_rect.height > 0.0 {
                graph.nodes[g].center = new_rect.center();
                graph.nodes[g].width = new_rect.width;
                graph.nodes[g].height = new_rect.height;
            }
        }
    }
    let mut all = union_rects_opt(members.iter().map(|&i| graph.nodes[i].rect()));
    all = match all {
        Some(b) => Some(
            match union_rects_opt(std::iter::once(graph.nodes[owner].rect())) {
                Some(o) => b.union(&o),
                None => b,
            },
        ),
        None => Some(graph.nodes[owner].rect()),
    };
    all
}

/// Lay out the leaf cells of a table on a fixed layer/lane grid.
///
/// The engine only moves placement leaves and derived group containers; it
/// does not write the table's row/column bands (the caller maps the returned
/// layer/lane sizes back to the appropriate bands, which differ between the
/// swimlane layouts and BPMN).
pub(crate) fn place_grid(
    graph: &mut Graph,
    ti: usize,
    origin: Point,
    spec: &GridSpec,
) -> GridOutcome {
    let owner = graph.tables[ti].node;
    let nodes_len = graph.nodes.len();
    let n_layers = spec.layers.len().max(1);
    let n_lanes = spec.lanes.len().max(1);
    let mut layers = spec.layers.clone();
    let mut lanes = spec.lanes.clone();
    while layers.len() < n_layers {
        layers.push(GridBand::synthetic());
    }
    while lanes.len() < n_lanes {
        lanes.push(GridBand::synthetic());
    }

    // Effective extents of placement leaves.
    let nc = spec.cells.len();
    let ext: Vec<Extent> = spec
        .cells
        .iter()
        .map(|c| effective_extent(&graph.nodes[c.node], spec.consider_node_labels))
        .collect();

    // ---- top-level item membership and spans ------------------------------
    let mut item_index: BTreeMap<NodeId, usize> = BTreeMap::new();
    let mut item_of = vec![0usize; nc];
    for (i, cell) in spec.cells.iter().enumerate() {
        let item = top_item_of(graph, owner, cell.node);
        let next = item_index.len();
        let idx = *item_index.entry(item).or_insert(next);
        item_of[i] = idx;
    }
    let n_items = item_index.len();
    let mut item_node = vec![usize::MAX; n_items];
    for (&node, &idx) in &item_index {
        item_node[idx] = node;
    }
    let mut spans = vec![(usize::MAX, 0usize, usize::MAX, 0usize); n_items];
    for (i, cell) in spec.cells.iter().enumerate() {
        let s = &mut spans[item_of[i]];
        s.0 = s.0.min(cell.layer);
        s.1 = s.1.max(cell.layer);
        s.2 = s.2.min(cell.lane);
        s.3 = s.3.max(cell.lane);
    }
    let mut item_order = vec![0usize; n_items];
    {
        let mut order: Vec<usize> = (0..n_items).collect();
        order.sort_by(|&a, &b| {
            spans[a]
                .0
                .cmp(&spans[b].0)
                .then_with(|| spans[a].2.cmp(&spans[b].2))
                .then_with(|| item_node[a].cmp(&item_node[b]))
        });
        for (rank, &idx) in order.iter().enumerate() {
            item_order[idx] = rank;
        }
    }

    // ---- ordering keys ----------------------------------------------------
    let mut bias = vec![0.0f64; nc];
    let mut align = vec![0.0f64; nc];
    let mut sub = vec![0.0f64; nc];
    for (i, cell) in spec.cells.iter().enumerate() {
        let it = item_of[i];
        let (l0, l1, c0, c1) = spans[it];
        let lane_span = c1 > c0;
        let multi_cell = l1 > l0 || lane_span;
        if lane_span {
            if cell.lane == c0 {
                bias[i] = BIG_BIAS;
            } else if cell.lane == c1 {
                bias[i] = -BIG_BIAS;
            }
        }
        if multi_cell {
            align[i] = 1.0;
            sub[i] = item_order[it] as f64;
        }
    }

    // Neighbour graph among cells (undirected, for barycenter ordering).
    let mut cell_of_node = vec![usize::MAX; nodes_len];
    for (i, cell) in spec.cells.iter().enumerate() {
        if cell.node < nodes_len {
            cell_of_node[cell.node] = i;
        }
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); nc];
    for edge in &graph.edges {
        if edge.source < nodes_len && edge.target < nodes_len {
            let a = cell_of_node[edge.source];
            let b = cell_of_node[edge.target];
            if a != usize::MAX && b != usize::MAX && a != b {
                adj[a].push(b);
                adj[b].push(a);
            }
        }
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }

    // ---- sort cells within each (layer, lane) -----------------------------
    let mut cells_by_slot: Vec<Vec<usize>> = vec![Vec::new(); n_layers * n_lanes];
    for (i, cell) in spec.cells.iter().enumerate() {
        let l = cell.layer.min(n_layers - 1);
        let c = cell.lane.min(n_lanes - 1);
        cells_by_slot[l * n_lanes + c].push(i);
    }
    let mut pos = vec![0.0f64; nc];
    let mut slot_of = vec![0usize; nc];
    let mut bary = vec![0.0f64; nc];
    let sort_cells = |cells_by_slot: &mut Vec<Vec<usize>>,
                      bias: &[f64],
                      align: &[f64],
                      sub: &[f64],
                      bary: &[f64],
                      order: &[f64],
                      slot_of: &mut [usize],
                      pos: &mut [f64],
                      n_lanes: usize| {
        for (key, members) in cells_by_slot.iter_mut().enumerate() {
            let lane = key % n_lanes;
            members.sort_by(|&a, &b| {
                bias[a]
                    .total_cmp(&bias[b])
                    .then_with(|| align[a].total_cmp(&align[b]))
                    .then_with(|| sub[a].total_cmp(&sub[b]))
                    .then_with(|| bary[a].total_cmp(&bary[b]))
                    .then_with(|| order[a].total_cmp(&order[b]))
                    .then_with(|| a.cmp(&b))
            });
            for (slot, &ci) in members.iter().enumerate() {
                slot_of[ci] = slot;
                pos[ci] = lane as f64 * 1.0e4 + slot as f64;
            }
        }
    };
    let order_hint: Vec<f64> = spec.cells.iter().map(|c| c.order).collect();
    let bary0 = vec![0.0f64; nc];
    sort_cells(
        &mut cells_by_slot,
        &bias,
        &align,
        &sub,
        &bary0,
        &order_hint,
        &mut slot_of,
        &mut pos,
        n_lanes,
    );
    if spec.reorder && !spec.allow_overlaps {
        for _sweep in 0..3 {
            for i in 0..nc {
                if adj[i].is_empty() {
                    bary[i] = order_hint[i];
                } else {
                    let mut sum = 0.0;
                    for &nb in &adj[i] {
                        sum += pos[nb];
                    }
                    bary[i] = sum / adj[i].len() as f64;
                }
            }
            sort_cells(
                &mut cells_by_slot,
                &bias,
                &align,
                &sub,
                &bary,
                &order_hint,
                &mut slot_of,
                &mut pos,
                n_lanes,
            );
        }
    }
    if spec.allow_overlaps {
        for slot in slot_of.iter_mut() {
            *slot = 0;
        }
    }

    // ---- slot widths and band sizes --------------------------------------
    let mut slot_count = vec![1usize; n_lanes];
    for (l, c) in (0..n_layers).flat_map(|l| (0..n_lanes).map(move |c| (l, c))) {
        let members = &cells_by_slot[l * n_lanes + c];
        if members.is_empty() {
            continue;
        }
        let max_slot = members.iter().map(|&i| slot_of[i]).max().unwrap_or(0);
        slot_count[c] = slot_count[c].max(max_slot + 1);
    }
    let mut slot_maxw: Vec<Vec<f64>> = slot_count.iter().map(|&k| vec![0.0; k]).collect();
    for i in 0..nc {
        let c = spec.cells[i].lane.min(n_lanes - 1);
        let k = slot_of[i].min(slot_maxw[c].len() - 1);
        slot_maxw[c][k] = slot_maxw[c][k].max(ext[i].w);
    }
    if spec.allow_overlaps {
        for c in 0..n_lanes {
            let m = spec
                .cells
                .iter()
                .enumerate()
                .filter(|(_, x)| x.lane.min(n_lanes - 1) == c)
                .map(|(i, _)| ext[i].w)
                .fold(0.0f64, f64::max);
            slot_maxw[c][0] = m;
        }
    }

    let pad = spec.pad.max(0.0);
    let mut layer_sizes = vec![1.0f64; n_layers];
    for l in 0..n_layers {
        let mut max_h = 0.0f64;
        let mut max_v = 0.0f64;
        for i in 0..nc {
            if spec.cells[i].layer.min(n_layers - 1) == l {
                max_h = max_h.max(ext[i].h);
                let c = spec.cells[i].lane.min(n_lanes - 1);
                max_v = max_v.max(lanes[c].inset.vertical());
            }
        }
        let req = max_h + layers[l].inset.vertical() + max_v + 2.0 * pad;
        let base = if spec.compact {
            layers[l].min_size
        } else {
            layers[l].size.max(layers[l].min_size)
        };
        layer_sizes[l] = base.max(req).max(1.0);
    }
    let mut lane_sizes = vec![1.0f64; n_lanes];
    for c in 0..n_lanes {
        let mut sum_slot = 0.0f64;
        for k in 0..slot_count[c] {
            sum_slot += slot_maxw[c][k] + 2.0 * pad;
        }
        let mut layer_h_inset = 0.0f64;
        for l in 0..n_layers {
            if !cells_by_slot[l * n_lanes + c].is_empty() {
                layer_h_inset = layer_h_inset.max(layers[l].inset.horizontal());
                layer_h_inset = layer_h_inset.max(0.0);
            }
        }
        // Insets that belong to the band itself apply even when empty.
        let req = sum_slot + lanes[c].inset.horizontal() + layer_h_inset;
        let base = if spec.compact {
            lanes[c].min_size
        } else {
            lanes[c].size.max(lanes[c].min_size)
        };
        lane_sizes[c] = base.max(req).max(1.0);
    }

    // ---- absolute band starts --------------------------------------------
    let table_insets = graph.tables[ti].insets;
    let mut lane_starts = Vec::with_capacity(n_lanes);
    {
        let mut x = origin.x + table_insets.left;
        for c in 0..n_lanes {
            lane_starts.push(x);
            x += lane_sizes[c];
        }
    }
    let mut layer_starts = Vec::with_capacity(n_layers);
    {
        let mut y = origin.y + table_insets.top;
        for l in 0..n_layers {
            layer_starts.push(y);
            y += layer_sizes[l];
        }
    }

    // ---- place placement leaves ------------------------------------------
    for i in 0..nc {
        let cell = &spec.cells[i];
        let l = cell.layer.min(n_layers - 1);
        let c = cell.lane.min(n_lanes - 1);
        let slot = slot_of[i].min(slot_count[c].saturating_sub(1));
        let base_x = lane_starts[c] + lanes[c].inset.left + layers[l].inset.left + pad;
        let mut off = 0.0;
        for j in 0..slot {
            off += slot_maxw[c][j] + 2.0 * pad;
        }
        let x_center = base_x + off + slot_maxw[c][slot] * 0.5;
        let avail_top = layer_starts[l] + layers[l].inset.top + lanes[c].inset.top + pad;
        let avail_bottom =
            layer_starts[l] + layer_sizes[l] - layers[l].inset.bottom - lanes[c].inset.bottom - pad;
        let y_center = (avail_top + avail_bottom) * 0.5;
        let e = ext[i];
        graph.nodes[cell.node].center = Point::new(x_center - e.off_x, y_center - e.off_y);
    }

    // ---- derived group containers ----------------------------------------
    recompute_table_containers(graph, ti);

    // ---- table node geometry ---------------------------------------------
    let width = (table_insets.horizontal() + lane_sizes.iter().sum::<f64>()).max(1.0);
    let height = (table_insets.vertical() + layer_sizes.iter().sum::<f64>()).max(1.0);
    if owner < nodes_len {
        graph.nodes[owner].center = Point::new(origin.x + width * 0.5, origin.y + height * 0.5);
        graph.nodes[owner].width = width;
        graph.nodes[owner].height = height;
    }

    let mut out_layers = layers;
    for (l, band) in out_layers.iter_mut().enumerate() {
        band.size = layer_sizes[l];
        band.min_size = layer_sizes[l];
    }
    let mut out_lanes = lanes;
    for (c, band) in out_lanes.iter_mut().enumerate() {
        band.size = lane_sizes[c];
        band.min_size = lane_sizes[c];
    }
    GridOutcome {
        layers: out_layers,
        lanes: out_lanes,
        layer_sizes,
        lane_sizes,
        width,
        height,
    }
}

/// True when two nodes belonging to this table (or its owner) overlap.  The
/// global overlap graph is filtered so tables that have not been placed yet
/// do not influence the retry decision.
fn table_has_member_overlap(graph: &Graph, ti: usize) -> bool {
    let Some(table) = graph.tables.get(ti) else {
        return false;
    };
    let mut set: BTreeSet<NodeId> = table_member_nodes(graph, ti).into_iter().collect();
    set.insert(table.node);
    validation::node_overlaps(graph, 0.5)
        .into_iter()
        .any(|(a, b)| set.contains(&a) && set.contains(&b))
}

/// Repeat the placement with growing padding until no unrelated nodes inside
/// the table overlap.  Group containers are recomputed from their children in
/// every pass, so a larger padding separates their derived boxes from sibling
/// leaves.  At most 14 attempts; the last placement is returned even if a
/// pathological input still overlaps.
pub(crate) fn place_grid_with_repair(
    graph: &mut Graph,
    ti: usize,
    origin: Point,
    spec: &GridSpec,
) -> GridOutcome {
    let mut current = spec.clone();
    let mut outcome = place_grid(graph, ti, origin, &current);
    for attempt in 0..14 {
        if !table_has_member_overlap(graph, ti) {
            break;
        }
        current.pad = if attempt < 3 {
            current.pad * 1.4 + 4.0
        } else {
            current.pad * 1.7 + 8.0
        };
        outcome = place_grid(graph, ti, origin, &current);
    }
    outcome
}

// ===========================================================================
// Orthogonal edge routing (sparse-grid A*)
// ===========================================================================

/// Tunable routing parameters shared by the swimlane and BPMN routers.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RouteCfg {
    /// Length of the port stub (from the node border to the first grid point).
    pub stub: f64,
    /// Node rectangles are inflated by this obstacle clearance.
    pub clearance: f64,
    /// Cost of a 90-degree bend (in pixels).
    pub bend: f64,
}

impl Default for RouteCfg {
    fn default() -> Self {
        Self {
            stub: 10.0,
            clearance: 2.0,
            bend: 20.0,
        }
    }
}

const DIRS: [(i32, i32); 4] = [(1, 0), (0, 1), (-1, 0), (0, -1)];
const OPP: [usize; 4] = [2, 3, 0, 1];
/// Outward normal direction for side 0=Top, 1=Right, 2=Bottom, 3=Left.
const SIDE_OUT: [usize; 4] = [3, 0, 1, 2];

fn side_port(rect: &Rect, side: usize, frac: f64, stub: f64) -> (Point, Point, usize) {
    let frac = frac.clamp(0.02, 0.98);
    let (bx, by) = match side {
        0 => (rect.left() + rect.width * frac, rect.top()),
        1 => (rect.right(), rect.top() + rect.height * frac),
        2 => (rect.left() + rect.width * frac, rect.bottom()),
        _ => (rect.left(), rect.top() + rect.height * frac),
    };
    let dir = SIDE_OUT[side & 3];
    let (dx, dy) = DIRS[dir];
    (
        Point::new(bx, by),
        Point::new(bx + dx as f64 * stub, by + dy as f64 * stub),
        dir,
    )
}

/// Rectangles an edge must not enter: every node that is unrelated to both
/// endpoints (mirroring the rule used by `validation::route_node_crossings`),
/// plus the endpoint rectangles themselves unless one endpoint is an ancestor
/// of the other (a group-to-child edge).
fn edge_blocked_rects(graph: &Graph, s: NodeId, t: NodeId) -> Vec<Rect> {
    let n = graph.nodes.len();
    let mut out = Vec::new();
    let related = graph.is_ancestor(s, t) || graph.is_ancestor(t, s);
    for ni in 0..n {
        if ni == s || ni == t {
            continue;
        }
        if graph.is_ancestor(ni, s)
            || graph.is_ancestor(ni, t)
            || graph.is_ancestor(s, ni)
            || graph.is_ancestor(t, ni)
        {
            continue;
        }
        let r = graph.nodes[ni].rect();
        if r.width > 0.0 && r.height > 0.0 {
            out.push(r);
        }
    }
    if !related {
        for &e in &[s, t] {
            let r = graph.nodes[e].rect();
            if r.width > 0.0 && r.height > 0.0 {
                out.push(r);
            }
        }
    }
    out
}

fn facing_side(dx: f64, dy: f64) -> usize {
    if dx.abs() >= dy.abs() {
        if dx >= 0.0 {
            1
        } else {
            3
        }
    } else if dy >= 0.0 {
        2
    } else {
        0
    }
}

fn candidate_pairs(s: Point, t: Point) -> Vec<(usize, usize)> {
    let sf = facing_side(t.x - s.x, t.y - s.y);
    let tf = OPP[sf];
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for p in [(sf, tf), (2, 0), (1, 3), (0, 2), (3, 1)] {
        if !pairs.contains(&p) {
            pairs.push(p);
        }
    }
    pairs
}

fn strictly_inside(p: Point, r: &Rect) -> bool {
    p.x > r.left() + 1e-6
        && p.x < r.right() - 1e-6
        && p.y > r.top() + 1e-6
        && p.y < r.bottom() - 1e-6
}

/// A sparse routing grid built from all obstacle boundaries and port stubs.
struct RoutingGrid {
    xs: Vec<f64>,
    ys: Vec<f64>,
    nx: usize,
    ny: usize,
    /// Horizontal step blocked: index `y * (nx - 1) + x`.
    h_blocked: Vec<bool>,
    /// Vertical step blocked: index `y * nx + x` (between ys[y] and ys[y+1]).
    v_blocked: Vec<bool>,
}

impl RoutingGrid {
    fn find_x(&self, x: f64) -> Option<usize> {
        self.xs.iter().position(|v| (v - x).abs() <= 1e-5)
    }
    fn find_y(&self, y: f64) -> Option<usize> {
        self.ys.iter().position(|v| (v - y).abs() <= 1e-5)
    }
    fn h_ok(&self, ix: usize, iy: usize) -> bool {
        ix + 1 < self.nx && !self.h_blocked[iy * (self.nx - 1) + ix]
    }
    fn v_ok(&self, ix: usize, iy: usize) -> bool {
        iy + 1 < self.ny && !self.v_blocked[iy * self.nx + ix]
    }
}

fn build_routing_grid(
    inflated: &[Rect],
    s_rect: &Rect,
    t_rect: &Rect,
    frac: f64,
    cfg: &RouteCfg,
) -> RoutingGrid {
    let mut xs: Vec<f64> = Vec::new();
    let mut ys: Vec<f64> = Vec::new();
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut note = |r: &Rect, xs: &mut Vec<f64>, ys: &mut Vec<f64>| {
        xs.push(r.left());
        xs.push(r.right());
        ys.push(r.top());
        ys.push(r.bottom());
        min_x = min_x.min(r.left());
        max_x = max_x.max(r.right());
        min_y = min_y.min(r.top());
        max_y = max_y.max(r.bottom());
    };
    for r in inflated {
        note(r, &mut xs, &mut ys);
    }
    note(s_rect, &mut xs, &mut ys);
    note(t_rect, &mut xs, &mut ys);
    for rect in [s_rect, t_rect] {
        for side in 0..4 {
            let (b, stub, _) = side_port(rect, side, frac, cfg.stub);
            xs.push(b.x);
            xs.push(stub.x);
            ys.push(b.y);
            ys.push(stub.y);
            min_x = min_x.min(b.x.min(stub.x));
            max_x = max_x.max(b.x.max(stub.x));
            min_y = min_y.min(b.y.min(stub.y));
            max_y = max_y.max(b.y.max(stub.y));
        }
    }
    let margin = cfg.stub + cfg.clearance + 12.0;
    xs.push(min_x - margin);
    xs.push(max_x + margin);
    ys.push(min_y - margin);
    ys.push(max_y + margin);
    xs.sort_by(|a, b| a.total_cmp(b));
    xs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    ys.sort_by(|a, b| a.total_cmp(b));
    ys.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let nx = xs.len();
    let ny = ys.len();
    let mut h_blocked = vec![false; ny * nx.saturating_sub(1)];
    for j in 0..ny {
        for i in 0..nx.saturating_sub(1) {
            let a = Point::new(xs[i], ys[j]);
            let b = Point::new(xs[i + 1], ys[j]);
            if inflated
                .iter()
                .any(|r| segment_intersects_rect_interior(a, b, r, 1e-7))
            {
                h_blocked[j * (nx - 1) + i] = true;
            }
        }
    }
    let mut v_blocked = vec![false; (ny.saturating_sub(1)) * nx];
    for j in 0..ny.saturating_sub(1) {
        for i in 0..nx {
            let a = Point::new(xs[i], ys[j]);
            let b = Point::new(xs[i], ys[j + 1]);
            if inflated
                .iter()
                .any(|r| segment_intersects_rect_interior(a, b, r, 1e-7))
            {
                v_blocked[j * nx + i] = true;
            }
        }
    }
    RoutingGrid {
        xs,
        ys,
        nx,
        ny,
        h_blocked,
        v_blocked,
    }
}

#[derive(Clone, Copy, Debug)]
struct HeapEntry {
    f: f64,
    s: usize,
}

impl PartialEq for HeapEntry {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f && self.s == other.s
    }
}
impl Eq for HeapEntry {}
impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        // reversed: BinaryHeap is a max-heap, we want the smallest f first.
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.s.cmp(&self.s))
    }
}

/// A* over the (grid point, incoming direction) state graph.  Returns the
/// point sequence from the source stub to the target stub and its cost.
#[allow(clippy::too_many_arguments)]
fn astar(
    grid: &RoutingGrid,
    start: (usize, usize, usize),
    goal: (usize, usize),
    goal_in: usize,
    stub: f64,
    bend: f64,
) -> Option<(Vec<Point>, f64)> {
    let nx = grid.nx;
    let ny = grid.ny;
    let nstates = nx * ny * 4;
    let mut dist = vec![f64::INFINITY; nstates];
    let mut prev = vec![usize::MAX; nstates];
    let mut heap: BinaryHeap<HeapEntry> = BinaryHeap::new();
    let (six, siy, sdir) = start;
    let start_state = ((siy * nx + six) * 4) + sdir;
    dist[start_state] = stub;
    let h0 = (grid.xs[six] - grid.xs[goal.0]).abs() + (grid.ys[siy] - grid.ys[goal.1]).abs();
    heap.push(HeapEntry {
        f: stub + h0,
        s: start_state,
    });
    let mut best_total = f64::INFINITY;
    let mut best_state = usize::MAX;
    while let Some(HeapEntry { f, s }) = heap.pop() {
        if f >= best_total {
            break;
        }
        let g = dist[s];
        let d = s % 4;
        let p = s / 4;
        let ix = p % nx;
        let iy = p / nx;
        if ix == goal.0 && iy == goal.1 {
            let cand = g + stub + if d == goal_in { 0.0 } else { bend };
            if cand < best_total {
                best_total = cand;
                best_state = s;
            }
            continue;
        }
        let (px, py) = (grid.xs[ix], grid.ys[iy]);
        for nd in 0..4 {
            if nd == OPP[d] {
                continue;
            }
            let (dx, dy) = DIRS[nd];
            let nix = ix as i32 + dx;
            let niy = iy as i32 + dy;
            if nix < 0 || niy < 0 || nix >= nx as i32 || niy >= ny as i32 {
                continue;
            }
            let (nix, niy) = (nix as usize, niy as usize);
            let ok = match nd {
                0 => grid.h_ok(ix, iy),
                1 => grid.v_ok(ix, iy),
                2 => ix > 0 && grid.h_ok(ix - 1, iy),
                _ => iy > 0 && grid.v_ok(ix, iy - 1),
            };
            if !ok {
                continue;
            }
            let step = (grid.xs[nix] - px).abs() + (grid.ys[niy] - py).abs();
            let turn = if nd == d { 0.0 } else { bend };
            let ng = g + step + turn;
            if ng + 1e-9 >= dist[((niy * nx + nix) * 4) + nd] {
                continue;
            }
            let ns = (niy * nx + nix) * 4 + nd;
            dist[ns] = ng;
            prev[ns] = s;
            let h = (grid.xs[nix] - grid.xs[goal.0]).abs() + (grid.ys[niy] - grid.ys[goal.1]).abs();
            heap.push(HeapEntry { f: ng + h, s: ns });
        }
    }
    if best_state == usize::MAX {
        return None;
    }
    // Reconstruct from the goal back to the start.
    let mut chain: Vec<usize> = Vec::new();
    let mut cur = best_state;
    while cur != usize::MAX {
        chain.push(cur);
        if cur == start_state {
            break;
        }
        cur = prev[cur];
    }
    if chain.last().copied() != Some(start_state) {
        return None;
    }
    chain.reverse();
    let mut pts: Vec<Point> = Vec::with_capacity(chain.len());
    for st in chain {
        let p = st / 4;
        pts.push(Point::new(grid.xs[p % nx], grid.ys[p / nx]));
    }
    Some((pts, best_total))
}

/// Route a single edge with the sparse-grid A* router.  Returns a full route
/// whose first and last point lie on the source/target border.
pub(crate) fn route_one_edge(
    graph: &Graph,
    ei: usize,
    frac: f64,
    cfg: &RouteCfg,
) -> Option<Vec<Point>> {
    let edge = graph.edges.get(ei)?;
    let (s, t) = (edge.source, edge.target);
    let sn = graph.nodes.get(s)?;
    let tn = graph.nodes.get(t)?;
    let s_rect = sn.rect();
    let t_rect = tn.rect();
    if s_rect.width <= 0.0
        || s_rect.height <= 0.0
        || t_rect.width <= 0.0
        || t_rect.height <= 0.0
        || !s_rect.is_finite()
        || !t_rect.is_finite()
    {
        return None;
    }
    let raw_blocked = edge_blocked_rects(graph, s, t);
    let inflated: Vec<Rect> = raw_blocked
        .iter()
        .map(|r| r.inflate(cfg.clearance))
        .collect();
    let pairs = candidate_pairs(sn.center, tn.center);
    let mut fracs = vec![frac];
    if (frac - 0.5).abs() > 1e-6 {
        fracs.push(0.5);
    }
    for f in fracs {
        let grid = build_routing_grid(&inflated, &s_rect, &t_rect, f, cfg);
        let mut best: Option<(Vec<Point>, f64)> = None;
        for &(ss, ts) in &pairs {
            let (sb, sstub, sout) = side_port(&s_rect, ss, f, cfg.stub);
            let (tb, tstub, tout) = side_port(&t_rect, ts, f, cfg.stub);
            if inflated.iter().any(|r| strictly_inside(sstub, r)) {
                continue;
            }
            if inflated.iter().any(|r| strictly_inside(tstub, r)) {
                continue;
            }
            let (Some(six), Some(siy)) = (grid.find_x(sstub.x), grid.find_y(sstub.y)) else {
                continue;
            };
            let (Some(gix), Some(giy)) = (grid.find_x(tstub.x), grid.find_y(tstub.y)) else {
                continue;
            };
            let goal_in = OPP[tout];
            if let Some((pts, cost)) = astar(
                &grid,
                (six, siy, sout),
                (gix, giy),
                goal_in,
                cfg.stub,
                cfg.bend,
            ) {
                let mut route = Vec::with_capacity(pts.len() + 2);
                route.push(sb);
                route.extend(pts);
                route.push(tb);
                let route = validation::simplify_collinear(&route, 1e-6);
                if route.len() >= 2 && best.as_ref().map(|(_, c)| cost < *c - 1e-9).unwrap_or(true)
                {
                    best = Some((route, cost));
                }
            }
        }
        if let Some((route, _)) = best {
            return Some(route);
        }
    }
    None
}

/// A small rectangular self-loop on the first side of the node that has room.
fn self_loop_route_for(graph: &Graph, s: NodeId) -> Vec<Point> {
    let node = &graph.nodes[s];
    let rect = node.rect();
    let c = rect.center();
    let half = (rect.height * 0.18).clamp(4.0, 14.0);
    let out = 16.0f64;
    let others: Vec<Rect> = (0..graph.nodes.len())
        .filter(|&i| i != s && graph.are_unrelated(i, s))
        .map(|i| graph.nodes[i].rect())
        .collect();
    // Try right, bottom, left, top.
    let candidates: [(Rect, Point, Point); 4] = [
        // (loop bounding box, border start, border end)
        (
            Rect::new(rect.right(), c.y - half, out, 2.0 * half),
            Point::new(rect.right(), c.y - half),
            Point::new(rect.right(), c.y + half),
        ),
        (
            Rect::new(c.x - half, rect.bottom(), 2.0 * half, out),
            Point::new(c.x - half, rect.bottom()),
            Point::new(c.x + half, rect.bottom()),
        ),
        (
            Rect::new(rect.left() - out, c.y - half, out, 2.0 * half),
            Point::new(rect.left(), c.y - half),
            Point::new(rect.left(), c.y + half),
        ),
        (
            Rect::new(c.x - half, rect.top() - out, 2.0 * half, out),
            Point::new(c.x - half, rect.top()),
            Point::new(c.x + half, rect.top()),
        ),
    ];
    for (i, (bbox, start, end)) in candidates.iter().enumerate() {
        if others.iter().any(|r| bbox.overlaps(r)) {
            continue;
        }
        return match i {
            0 => vec![
                *start,
                Point::new(rect.right() + out, c.y - half),
                Point::new(rect.right() + out, c.y + half),
                *end,
            ],
            1 => vec![
                *start,
                Point::new(c.x - half, rect.bottom() + out),
                Point::new(c.x + half, rect.bottom() + out),
                *end,
            ],
            2 => vec![
                *start,
                Point::new(rect.left() - out, c.y - half),
                Point::new(rect.left() - out, c.y + half),
                *end,
            ],
            _ => vec![
                *start,
                Point::new(c.x - half, rect.top() - out),
                Point::new(c.x + half, rect.top() - out),
                *end,
            ],
        };
    }
    vec![
        Point::new(rect.right(), c.y - half),
        Point::new(rect.right() + out, c.y - half),
        Point::new(rect.right() + out, c.y + half),
        Point::new(rect.right(), c.y + half),
    ]
}

fn clipped_straight_route(graph: &Graph, ei: usize) -> Vec<Point> {
    let edge = &graph.edges[ei];
    let (Some(s), Some(t)) = (graph.nodes.get(edge.source), graph.nodes.get(edge.target)) else {
        return Vec::new();
    };
    if edge.source == edge.target || s.center.is_approx(t.center, 1e-9) {
        return self_loop_route_for(graph, edge.source);
    }
    let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
    if a.is_approx(b, 0.25) {
        vec![s.center, t.center]
    } else {
        vec![a, b]
    }
}

fn assign_route_labels(edge: &mut crate::graph::Edge) {
    if edge.route.len() < 2 {
        return;
    }
    let route = edge.route.clone();
    for label in &mut edge.labels {
        label.position = Some(point_at_fraction(&route, label.preferred_ratio));
    }
}

/// Route the given edges orthogonally with the A* router.  Edges not in
/// `edge_ids` are left untouched (including their label positions).
pub(crate) fn route_edges_orthogonal(graph: &mut Graph, edge_ids: &[EdgeId], cfg: &RouteCfg) {
    // Group parallel edges (same unordered endpoint pair) so that they receive
    // distinct port fractions.
    let mut pair_members: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for &ei in edge_ids {
        if ei >= graph.edges.len() {
            continue;
        }
        let e = &graph.edges[ei];
        if e.source == e.target || e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        let key = (e.source.min(e.target), e.source.max(e.target));
        pair_members.entry(key).or_default().push(ei);
    }
    for members in pair_members.values_mut() {
        members.sort_unstable();
    }

    let mut order: Vec<usize> = edge_ids
        .iter()
        .copied()
        .filter(|&ei| ei < graph.edges.len())
        .collect();
    order.sort_unstable();
    order.dedup();
    for ei in order {
        let (s, t, same_center) = {
            let e = &graph.edges[ei];
            let s = e.source;
            let t = e.target;
            let same = s == t
                || (s < graph.nodes.len()
                    && t < graph.nodes.len()
                    && graph.nodes[s].center.is_approx(graph.nodes[t].center, 1e-9));
            (s, t, same)
        };
        if s >= graph.nodes.len() || t >= graph.nodes.len() {
            continue;
        }
        let route = if same_center {
            self_loop_route_for(graph, s)
        } else {
            let key = (s.min(t), s.max(t));
            let mut frac = 0.5;
            if let Some(members) = pair_members.get(&key) {
                let m = members.len();
                if m > 1 {
                    let k = members.iter().position(|&x| x == ei).unwrap_or(0);
                    frac = 0.5 + (k as f64 - (m as f64 - 1.0) * 0.5) / (m as f64 + 1.0);
                }
            }
            route_one_edge(graph, ei, frac, cfg)
                .unwrap_or_else(|| clipped_straight_route(graph, ei))
        };
        if route.len() >= 2 {
            graph.edges[ei].route = route;
            assign_route_labels(&mut graph.edges[ei]);
        }
    }
}

/// Route edges according to the requested routing style.  `Straight` emits clipped
/// straight segments; every other style uses the obstacle-avoiding orthogonal
/// polyline router.
pub(crate) fn route_edges_by_style(
    graph: &mut Graph,
    style: RoutingStyle,
    edge_ids: &[EdgeId],
    cfg: &RouteCfg,
) {
    if style == RoutingStyle::Straight {
        let mut order: Vec<usize> = edge_ids
            .iter()
            .copied()
            .filter(|&ei| ei < graph.edges.len())
            .collect();
        order.sort_unstable();
        order.dedup();
        for ei in order {
            let route = clipped_straight_route(graph, ei);
            if route.len() >= 2 {
                graph.edges[ei].route = route;
                assign_route_labels(&mut graph.edges[ei]);
            }
        }
    } else {
        route_edges_orthogonal(graph, edge_ids, cfg);
    }
}

// ===========================================================================
// Local layered fallback (no top-level tables) and BPMN free-graph support
// ===========================================================================

/// Configuration of the local Sugiyama-style layered fallback.
#[derive(Clone, Debug)]
pub(crate) struct LayeredConfig {
    pub layer_assignment: LayerAssignment,
    pub from_sketch: bool,
    pub node_gap: f64,
    pub layer_gap: f64,
}

/// DFS-based acyclic ordering: reverse postorder and the edges that go forward
/// in that order.  Back edges (to a gray node) are ignored for layering, which
/// is the usual cycle-breaking heuristic.
fn dag_order(n: usize, edges: &[(usize, usize)]) -> (Vec<usize>, Vec<Vec<usize>>) {
    let mut adj = vec![Vec::new(); n];
    for &(a, b) in edges {
        if a < n && b < n && a != b {
            adj[a].push(b);
        }
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    let mut state = vec![0u8; n];
    let mut topo = Vec::with_capacity(n);
    for start in 0..n {
        if state[start] != 0 {
            continue;
        }
        let mut stack: Vec<(usize, usize)> = vec![(start, 0)];
        state[start] = 1;
        while let Some(&mut (u, ref mut idx)) = stack.last_mut() {
            if *idx < adj[u].len() {
                let v = adj[u][*idx];
                *idx += 1;
                if state[v] == 0 {
                    state[v] = 1;
                    stack.push((v, 0));
                }
            } else {
                state[u] = 2;
                topo.push(u);
                stack.pop();
            }
        }
    }
    topo.reverse();
    let mut pos = vec![0usize; n];
    for (i, &u) in topo.iter().enumerate() {
        pos[u] = i;
    }
    let mut fwd = vec![Vec::new(); n];
    for u in 0..n {
        for &v in &adj[u] {
            if pos[v] > pos[u] {
                fwd[u].push(v);
            }
        }
    }
    (topo, fwd)
}

/// Cluster items into sketch layers by overlapping intervals along the main
/// axis (used by `FromSketch` and `from_sketch`).
fn sketch_layers(n: usize, centers: &[f64], lengths: &[f64]) -> Vec<usize> {
    if n == 0 {
        return Vec::new();
    }
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        (centers[a] - lengths[a] * 0.5)
            .total_cmp(&(centers[b] - lengths[b] * 0.5))
            .then_with(|| a.cmp(&b))
    });
    let mut layers = vec![0usize; n];
    let mut layer = 0usize;
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    let mut first = true;
    for &i in &order {
        let t = centers[i] - lengths[i] * 0.5;
        let b = centers[i] + lengths[i] * 0.5;
        if first {
            lo = t;
            hi = b;
            first = false;
            layers[i] = 0;
            continue;
        }
        if t <= hi + EPS && lo <= b + EPS {
            lo = lo.max(t);
            hi = hi.min(b);
            layers[i] = layer;
        } else {
            layer += 1;
            lo = t;
            hi = b;
            layers[i] = layer;
        }
    }
    layers
}

/// Assign a layer to every item.  `sketch_y`/`heights` describe the initial
/// drawing along the flow axis.
pub(crate) fn assign_layers(
    n: usize,
    edges: &[(usize, usize)],
    policy: LayerAssignment,
    from_sketch: bool,
    sketch_y: &[f64],
    heights: &[f64],
) -> Vec<usize> {
    if n == 0 {
        return Vec::new();
    }
    if policy == LayerAssignment::FromSketch {
        return sketch_layers(n, sketch_y, heights);
    }
    let (topo, fwd) = dag_order(n, edges);
    if policy == LayerAssignment::Bfs && !from_sketch {
        let mut inc: Vec<Vec<usize>> = vec![Vec::new(); n];
        for u in 0..n {
            for &v in &fwd[u] {
                inc[v].push(u);
            }
        }
        let mut layer = vec![0usize; n];
        for &v in &topo {
            if let Some(m) = inc[v].iter().map(|&p| layer[p] + 1).min() {
                layer[v] = m;
            }
        }
        return layer;
    }
    let mut layer = if from_sketch {
        sketch_layers(n, sketch_y, heights)
    } else {
        vec![0usize; n]
    };
    for &u in &topo {
        for &v in &fwd[u] {
            if layer[v] < layer[u] + 1 {
                layer[v] = layer[u] + 1;
            }
        }
    }
    layer
}

/// Barycenter ordering plus coordinate assignment for a flat list of items.
#[allow(clippy::too_many_arguments)]
fn place_items_layered(
    n: usize,
    sizes: &[(f64, f64)],
    edges: &[(usize, usize)],
    layers: &[usize],
    sketch_x: &[f64],
    from_sketch: bool,
    cfg: &LayeredConfig,
) -> Vec<Point> {
    if n == 0 {
        return Vec::new();
    }
    let layer_count = layers.iter().copied().max().unwrap_or(0) + 1;
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); layer_count];
    for i in 0..n {
        members[layers[i]].push(i);
    }
    for list in &mut members {
        list.sort_by(|&a, &b| {
            let ka = if from_sketch { sketch_x[a] } else { a as f64 };
            let kb = if from_sketch { sketch_x[b] } else { b as f64 };
            ka.total_cmp(&kb).then_with(|| a.cmp(&b))
        });
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b) in edges {
        if a < n && b < n && a != b {
            adj[a].push(b);
            adj[b].push(a);
        }
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    let mut pos_in_layer = vec![0f64; n];
    for list in &members {
        for (idx, &v) in list.iter().enumerate() {
            pos_in_layer[v] = idx as f64;
        }
    }
    let mut score = vec![0f64; n];
    for sweep in 0..5 {
        let layer_iter: Vec<usize> = if sweep % 2 == 0 {
            (1..layer_count).collect()
        } else {
            (0..layer_count.saturating_sub(1)).rev().collect()
        };
        for &l in &layer_iter {
            let other = if sweep % 2 == 0 { l - 1 } else { l + 1 };
            for &v in &members[l] {
                let mut sum = 0.0;
                let mut cnt = 0usize;
                for &nb in &adj[v] {
                    if layers[nb] == other {
                        sum += pos_in_layer[nb];
                        cnt += 1;
                    }
                }
                score[v] = if cnt > 0 {
                    sum / cnt as f64
                } else {
                    pos_in_layer[v] + 0.5
                };
            }
            let mut list = members[l].clone();
            list.sort_by(|&a, &b| {
                score[a]
                    .total_cmp(&score[b])
                    .then_with(|| pos_in_layer[a].total_cmp(&pos_in_layer[b]))
                    .then_with(|| a.cmp(&b))
            });
            members[l] = list;
            for (idx, &v) in members[l].iter().enumerate() {
                pos_in_layer[v] = idx as f64;
            }
        }
    }

    let mut centers = vec![Point::ZERO; n];
    let mut layer_heights = vec![0.0f64; layer_count];
    for l in 0..layer_count {
        let mut total = 0.0;
        for (idx, &i) in members[l].iter().enumerate() {
            if idx > 0 {
                total += cfg.node_gap;
            }
            total += sizes[i].0;
            layer_heights[l] = layer_heights[l].max(sizes[i].1);
        }
        let mut cursor = -total * 0.5;
        for &i in &members[l] {
            centers[i].x = cursor + sizes[i].0 * 0.5;
            cursor += sizes[i].0 + cfg.node_gap;
        }
    }
    let mut min_left = f64::INFINITY;
    for i in 0..n {
        min_left = min_left.min(centers[i].x - sizes[i].0 * 0.5);
    }
    if min_left.is_finite() {
        for c in &mut centers {
            c.x -= min_left;
        }
    }
    let mut y = 0.0;
    for l in 0..layer_count {
        for &i in &members[l] {
            centers[i].y = y + layer_heights[l] * 0.5;
        }
        y += layer_heights[l] + cfg.layer_gap;
    }
    centers
}

/// Recursive layered layout of a hierarchy level.  `children` are all direct
/// children of `parent` (or the top-level roots when `parent` is `None`).
#[allow(clippy::too_many_arguments)]
fn layout_layered_level(
    graph: &mut Graph,
    parent: Option<NodeId>,
    children: &[NodeId],
    allowed: &[usize],
    cfg: &LayeredConfig,
    from_sketch: bool,
    orig_centers: &[Point],
) {
    if children.is_empty() {
        return;
    }
    for &ch in children {
        let kids = graph.direct_children(ch);
        if !kids.is_empty() {
            layout_layered_level(
                graph,
                Some(ch),
                &kids,
                allowed,
                cfg,
                from_sketch,
                orig_centers,
            );
        }
    }
    let m = children.len();
    let sizes: Vec<(f64, f64)> = children
        .iter()
        .map(|&c| {
            let n = &graph.nodes[c];
            (n.width.max(1.0), n.height.max(1.0))
        })
        .collect();
    let nn = graph.nodes.len();
    let mut item_of = vec![usize::MAX; nn];
    for (idx, &c) in children.iter().enumerate() {
        if c < nn {
            item_of[c] = idx;
        }
        for d in graph.descendants(c) {
            if d < nn {
                item_of[d] = idx;
            }
        }
    }
    let mut mapped: Vec<(usize, usize)> = Vec::new();
    let mut seen: BTreeSet<(usize, usize)> = BTreeSet::new();
    for &ei in allowed {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        if !e.directed || e.source >= nn || e.target >= nn {
            continue;
        }
        let a = item_of[e.source];
        let b = item_of[e.target];
        if a != usize::MAX && b != usize::MAX && a != b && seen.insert((a, b)) {
            mapped.push((a, b));
        }
    }
    let sketch_y: Vec<f64> = children.iter().map(|&c| orig_centers[c].y).collect();
    let sketch_x: Vec<f64> = children.iter().map(|&c| orig_centers[c].x).collect();
    let heights: Vec<f64> = sizes.iter().map(|s| s.1).collect();
    let layers = assign_layers(
        m,
        &mapped,
        cfg.layer_assignment,
        from_sketch,
        &sketch_y,
        &heights,
    );
    let centers = place_items_layered(m, &sizes, &mapped, &layers, &sketch_x, from_sketch, cfg);
    for (idx, &c) in children.iter().enumerate() {
        let target = centers[idx];
        let has_children = !graph.direct_children(c).is_empty();
        if has_children {
            let delta = target - graph.nodes[c].center;
            graph.translate_subtree(c, delta);
        } else {
            graph.nodes[c].center = target;
        }
    }
    if let Some(g) = parent {
        if let Some(b) = union_rects_opt(children.iter().map(|&c| graph.nodes[c].rect())) {
            let r = b.expand_by(graph.nodes[g].group_insets);
            if r.is_finite() && r.width > 0.0 && r.height > 0.0 {
                graph.nodes[g].center = r.center();
                graph.nodes[g].width = r.width;
                graph.nodes[g].height = r.height;
            }
        }
    }
}

/// Lay out a forest of roots (leaves and/or groups) with the local layered
/// fallback.  Groups are handled recursively, bottom-up.
pub(crate) fn layered_layout_roots(
    graph: &mut Graph,
    roots: &[NodeId],
    allowed_edges: &[EdgeId],
    cfg: &LayeredConfig,
    from_sketch: bool,
) {
    if roots.is_empty() {
        return;
    }
    let orig_centers: Vec<Point> = graph.nodes.iter().map(|n| n.center).collect();
    let allowed: Vec<usize> = allowed_edges
        .iter()
        .copied()
        .filter(|&e| e < graph.edges.len())
        .collect();
    let sketch = from_sketch || cfg.from_sketch;
    layout_layered_level(graph, None, roots, &allowed, cfg, sketch, &orig_centers);
}

// ===========================================================================
// Hierarchical Swimlanes
// ===========================================================================

/// Rank the leaves of a rows-only / columns-only table along the axis without
/// fixed bands.  For an x-rank the sketch interval is the node width, for a
/// y-rank the node height.
fn rank_leaves(
    graph: &Graph,
    leaves: &[NodeId],
    policy: LayerAssignment,
    from_sketch: bool,
    along_x: bool,
) -> Vec<usize> {
    let n = leaves.len();
    if n == 0 {
        return Vec::new();
    }
    let nn = graph.nodes.len();
    let mut idx_of = vec![usize::MAX; nn];
    for (i, &nd) in leaves.iter().enumerate() {
        if nd < nn {
            idx_of[nd] = i;
        }
    }
    let mut edges: Vec<(usize, usize)> = Vec::new();
    let mut seen: BTreeSet<(usize, usize)> = BTreeSet::new();
    for e in &graph.edges {
        if !e.directed || e.source >= nn || e.target >= nn {
            continue;
        }
        let a = idx_of[e.source];
        let b = idx_of[e.target];
        if a != usize::MAX && b != usize::MAX && a != b && seen.insert((a, b)) {
            edges.push((a, b));
        }
    }
    let centers: Vec<f64> = leaves
        .iter()
        .map(|&nd| {
            if along_x {
                graph.nodes[nd].center.x
            } else {
                graph.nodes[nd].center.y
            }
        })
        .collect();
    let lengths: Vec<f64> = leaves
        .iter()
        .map(|&nd| {
            if along_x {
                graph.nodes[nd].width
            } else {
                graph.nodes[nd].height
            }
        })
        .collect();
    assign_layers(n, &edges, policy, from_sketch, &centers, &lengths)
}

/// Build the grid specification for a top-level table in the hierarchic
/// swimlane layout.  Rows are primary layers when present; columns are lanes.
/// Rows-only tables get a synthetic horizontal rank; columns-only tables get a
/// synthetic vertical rank.
fn build_swimlane_hier_grid(graph: &Graph, ti: usize, options: &LayoutOptions) -> GridSpec {
    let sw = &options.swimlane;
    let table = &graph.tables[ti];
    let rows_n = table.rows.len();
    let cols_n = table.columns.len();
    let members = table_member_nodes(graph, ti);
    let leaves: Vec<NodeId> = members
        .iter()
        .copied()
        .filter(|&i| is_placement_leaf(graph, i))
        .collect();

    let layers: Vec<GridBand>;
    let lanes: Vec<GridBand>;
    let mut leaf_layer = vec![0usize; leaves.len()];
    let mut leaf_lane = vec![0usize; leaves.len()];
    match (rows_n > 0, cols_n > 0) {
        (true, true) => {
            layers = table.rows.iter().map(GridBand::from_band).collect();
            lanes = table.columns.iter().map(GridBand::from_band).collect();
            for (i, &nd) in leaves.iter().enumerate() {
                leaf_layer[i] = graph.nodes[nd].row.filter(|&r| r < rows_n).unwrap_or(0);
                leaf_lane[i] = graph.nodes[nd].column.filter(|&c| c < cols_n).unwrap_or(0);
            }
        }
        (true, false) => {
            layers = table.rows.iter().map(GridBand::from_band).collect();
            let ranks = rank_leaves(graph, &leaves, sw.layer_assignment, sw.from_sketch, true);
            let count = ranks.iter().copied().max().unwrap_or(0) + 1;
            lanes = (0..count).map(|_| GridBand::synthetic()).collect();
            for (i, &nd) in leaves.iter().enumerate() {
                leaf_layer[i] = graph.nodes[nd].row.filter(|&r| r < rows_n).unwrap_or(0);
                leaf_lane[i] = ranks[i];
            }
        }
        (false, true) => {
            lanes = table.columns.iter().map(GridBand::from_band).collect();
            let ranks = rank_leaves(graph, &leaves, sw.layer_assignment, sw.from_sketch, false);
            let count = ranks.iter().copied().max().unwrap_or(0) + 1;
            layers = (0..count).map(|_| GridBand::synthetic()).collect();
            for (i, &nd) in leaves.iter().enumerate() {
                leaf_layer[i] = ranks[i];
                leaf_lane[i] = graph.nodes[nd].column.filter(|&c| c < cols_n).unwrap_or(0);
            }
        }
        (false, false) => {
            layers = vec![GridBand::synthetic()];
            lanes = vec![GridBand::synthetic()];
        }
    }

    let mut pad = sw.min_insets.max(2.0);
    for &m in &members {
        if !graph.direct_children(m).is_empty() {
            let gi = graph.nodes[m].group_insets;
            pad = pad.max(gi.top).max(gi.left).max(gi.bottom).max(gi.right);
        }
    }
    let from_sketch = sw.from_sketch;
    let cells = leaves
        .iter()
        .enumerate()
        .map(|(i, &nd)| GridCell {
            node: nd,
            layer: leaf_layer[i],
            lane: leaf_lane[i],
            order: if from_sketch {
                graph.nodes[nd].center.x
            } else {
                nd as f64
            },
        })
        .collect();
    GridSpec {
        layers,
        lanes,
        cells,
        pad,
        compact: sw.compact_swimlanes,
        allow_overlaps: sw.allow_overlaps,
        reorder: true,
        consider_node_labels: sw.consider_node_labels,
    }
}

fn write_swimlane_bands(graph: &mut Graph, ti: usize, outcome: &GridOutcome) {
    let rows_n = graph.tables[ti].rows.len();
    let cols_n = graph.tables[ti].columns.len();
    if rows_n > 0 {
        for (i, band) in graph.tables[ti].rows.iter_mut().enumerate() {
            if i < outcome.layer_sizes.len() {
                band.size = outcome.layer_sizes[i];
            }
        }
    }
    if cols_n > 0 {
        for (i, band) in graph.tables[ti].columns.iter_mut().enumerate() {
            if i < outcome.lane_sizes.len() {
                band.size = outcome.lane_sizes[i];
            }
        }
    }
}

/// Public entry point for `LayoutKind::SwimlaneHierarchic`.
pub fn layout_hierarchic(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let orientation = options.orientation;
    if orientation == Orientation::TopToBottom {
        return layout_hierarchic_canonical(graph, options);
    }
    crate::orientation::to_canonical(graph, orientation);
    let result = layout_hierarchic_canonical(graph, options);
    crate::orientation::from_canonical(graph, orientation);
    result
}

fn layout_hierarchic_canonical(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let sw = &options.swimlane;
    let route_cfg = RouteCfg::default();
    let node_gap = options.node_distance.max(sw.min_node_distance).max(20.0);
    let layer_gap = options.layer_distance.max(30.0);
    let layered_cfg = LayeredConfig {
        layer_assignment: sw.layer_assignment,
        from_sketch: sw.from_sketch,
        node_gap,
        layer_gap,
    };
    let tables = top_level_table_ids(graph);
    if tables.is_empty() {
        let roots = graph.top_level();
        let allowed: Vec<usize> = graph
            .edges
            .iter()
            .enumerate()
            .filter(|(_, e)| e.directed)
            .map(|(i, _)| i)
            .collect();
        layered_layout_roots(graph, &roots, &allowed, &layered_cfg, sw.from_sketch);
        let all: Vec<usize> = (0..graph.edges.len()).collect();
        route_edges_by_style(graph, sw.routing, &all, &route_cfg);
        return Ok(());
    }

    // Sort top-level tables in their current canonical left-to-right order so
    // that the result is stable and respects the drawing (for LTR this is the
    // physical top-to-bottom order).
    let mut sorted = tables.clone();
    sorted.sort_by(|&a, &b| {
        let ra = graph.nodes[graph.tables[a].node].rect();
        let rb = graph.nodes[graph.tables[b].node].rect();
        ra.left()
            .total_cmp(&rb.left())
            .then_with(|| ra.top().total_cmp(&rb.top()))
            .then_with(|| graph.tables[a].node.cmp(&graph.tables[b].node))
    });

    struct TableInfo {
        ti: usize,
        spec: GridSpec,
        outcome: GridOutcome,
    }
    let mut infos: Vec<TableInfo> = Vec::with_capacity(sorted.len());
    for &ti in &sorted {
        let spec = build_swimlane_hier_grid(graph, ti, options);
        let outcome = place_grid_with_repair(graph, ti, Point::ZERO, &spec);
        write_swimlane_bands(graph, ti, &outcome);
        infos.push(TableInfo { ti, spec, outcome });
    }

    // Equalise the heights of all top-level tables (canonical TTB/BTT: same
    // height; LTR/RTL after the orientation transform: same width).
    let target_h = infos
        .iter()
        .map(|x| x.outcome.height)
        .fold(0.0f64, f64::max);
    for info in infos.iter_mut() {
        if info.outcome.height + 1e-6 >= target_h {
            continue;
        }
        let extra = target_h - info.outcome.height;
        let mut spec = info.spec.clone();
        spec.layers = info.outcome.layers.clone();
        if let Some(last) = spec.layers.last_mut() {
            last.size += extra;
            last.min_size = last.size;
        }
        spec.compact = false;
        let out2 = place_grid_with_repair(graph, info.ti, Point::ZERO, &spec);
        write_swimlane_bands(graph, info.ti, &out2);
        info.spec = spec;
        info.outcome = out2;
    }

    // Place tables side by side, top aligned, in canonical coordinates.
    let table_gap = sw.min_node_distance.max(30.0);
    let mut cursor = 0.0f64;
    for info in &infos {
        let owner = graph.tables[info.ti].node;
        let r = graph.nodes[owner].rect();
        let delta = Point::new(cursor - r.left(), -r.top());
        if delta.x != 0.0 || delta.y != 0.0 {
            graph.translate_subtree(owner, delta);
        }
        cursor += info.outcome.width + table_gap;
    }
    let tables_bottom = infos
        .iter()
        .map(|x| graph.nodes[graph.tables[x.ti].node].rect().bottom())
        .fold(f64::NEG_INFINITY, f64::max);

    // Nodes outside every top-level table are laid out as a local hierarchical
    // drawing below the leftmost table.
    let mut table_nodes: BTreeSet<NodeId> = BTreeSet::new();
    for info in &infos {
        table_nodes.insert(graph.tables[info.ti].node);
        for m in table_member_nodes(graph, info.ti) {
            table_nodes.insert(m);
        }
    }
    let free_roots: Vec<NodeId> = graph
        .top_level()
        .into_iter()
        .filter(|i| !table_nodes.contains(i))
        .collect();
    if !free_roots.is_empty() {
        let allowed: Vec<usize> = graph
            .edges
            .iter()
            .enumerate()
            .filter(|(_, e)| e.directed)
            .map(|(i, _)| i)
            .collect();
        layered_layout_roots(graph, &free_roots, &allowed, &layered_cfg, sw.from_sketch);
        if let Some(b) = union_rects_opt(free_roots.iter().map(|&r| graph.nodes[r].rect())) {
            let delta = Point::new(-b.left(), tables_bottom + table_gap - b.top());
            for &r in &free_roots {
                if graph.direct_children(r).is_empty() {
                    graph.nodes[r].center += delta;
                } else {
                    graph.translate_subtree(r, delta);
                }
            }
        }
    }

    let all: Vec<usize> = (0..graph.edges.len()).collect();
    route_edges_by_style(graph, sw.routing, &all, &route_cfg);
    Ok(())
}

// ===========================================================================
// Organic Swimlanes
// ===========================================================================

#[derive(Clone, Copy, PartialEq, Eq)]
enum PackingMode {
    Matrix,
    RowLanes,
    ColLanes,
}

/// Number of sub-columns and sub-rows used to pack `k` nodes into one cell.
fn packing_shape(k: usize, mode: PackingMode) -> (usize, usize) {
    if k == 0 {
        return (1, 1);
    }
    match mode {
        PackingMode::RowLanes => (k, 1),
        PackingMode::ColLanes => (1, k),
        PackingMode::Matrix => {
            let cols = (k as f64).sqrt().ceil().max(1.0) as usize;
            let rows = (k + cols - 1) / cols;
            (cols, rows)
        }
    }
}

fn clamp_extent_to_content(content: Rect, e: Extent) -> (f64, f64, f64, f64) {
    let mut min_x = content.left() + e.w * 0.5 - e.off_x;
    let mut max_x = content.right() - e.w * 0.5 - e.off_x;
    if min_x > max_x {
        let mid = content.center().x - e.off_x;
        min_x = mid;
        max_x = mid;
    }
    let mut min_y = content.top() + e.h * 0.5 - e.off_y;
    let mut max_y = content.bottom() - e.h * 0.5 - e.off_y;
    if min_y > max_y {
        let mid = content.center().y - e.off_y;
        min_y = mid;
        max_y = mid;
    }
    (min_x, max_x, min_y, max_y)
}

fn clamp_pos(pos: &mut Point, bounds: (f64, f64, f64, f64)) {
    pos.x = pos.x.clamp(bounds.0, bounds.1);
    pos.y = pos.y.clamp(bounds.2, bounds.3);
}

fn content_rect_of(
    lane_x0: f64,
    lane_x1: f64,
    layer_y0: f64,
    layer_y1: f64,
    lane_inset: Insets,
    layer_inset: Insets,
    pad: f64,
) -> Rect {
    let left = lane_x0 + lane_inset.left + layer_inset.left + pad;
    let right = lane_x1 - lane_inset.right - layer_inset.right - pad;
    let top = layer_y0 + layer_inset.top + lane_inset.top + pad;
    let bottom = layer_y1 - layer_inset.bottom - lane_inset.bottom - pad;
    Rect::new(left, top, (right - left).max(0.0), (bottom - top).max(0.0))
}

/// Organic, cell-constrained layout of one top-level table (no container
/// groups inside it; those are handled by the caller with the grid engine).
fn organic_table_layout(graph: &mut Graph, ti: usize, options: &LayoutOptions) {
    let sw = &options.swimlane;
    let owner = graph.tables[ti].node;
    let table_insets = graph.tables[ti].insets;
    let rows_n = graph.tables[ti].rows.len();
    let cols_n = graph.tables[ti].columns.len();
    let members = table_member_nodes(graph, ti);
    let leaves: Vec<NodeId> = members
        .iter()
        .copied()
        .filter(|&i| is_placement_leaf(graph, i))
        .collect();
    let n = leaves.len();
    if n == 0 {
        // Still rebuild a consistent table geometry from the existing bands.
        let mut layers: Vec<GridBand> = graph.tables[ti]
            .rows
            .iter()
            .map(GridBand::from_band)
            .collect();
        let mut lanes: Vec<GridBand> = graph.tables[ti]
            .columns
            .iter()
            .map(GridBand::from_band)
            .collect();
        if layers.is_empty() {
            layers.push(GridBand::synthetic());
        }
        if lanes.is_empty() {
            lanes.push(GridBand::synthetic());
        }
        let width =
            table_insets.horizontal() + lanes.iter().map(|b| b.size.max(b.min_size)).sum::<f64>();
        let height =
            table_insets.vertical() + layers.iter().map(|b| b.size.max(b.min_size)).sum::<f64>();
        graph.nodes[owner].center = Point::new(width * 0.5, height * 0.5);
        graph.nodes[owner].width = width.max(1.0);
        graph.nodes[owner].height = height.max(1.0);
        return;
    }

    let layers: Vec<GridBand>;
    let lanes: Vec<GridBand>;
    let mut leaf_layer = vec![0usize; n];
    let mut leaf_lane = vec![0usize; n];
    let mode;
    match (rows_n > 0, cols_n > 0) {
        (true, true) => {
            layers = graph.tables[ti]
                .rows
                .iter()
                .map(GridBand::from_band)
                .collect();
            lanes = graph.tables[ti]
                .columns
                .iter()
                .map(GridBand::from_band)
                .collect();
            for (i, &nd) in leaves.iter().enumerate() {
                leaf_layer[i] = graph.nodes[nd].row.filter(|&r| r < rows_n).unwrap_or(0);
                leaf_lane[i] = graph.nodes[nd].column.filter(|&c| c < cols_n).unwrap_or(0);
            }
            mode = PackingMode::Matrix;
        }
        (true, false) => {
            layers = graph.tables[ti]
                .rows
                .iter()
                .map(GridBand::from_band)
                .collect();
            lanes = vec![GridBand::synthetic()];
            for (i, &nd) in leaves.iter().enumerate() {
                leaf_layer[i] = graph.nodes[nd].row.filter(|&r| r < rows_n).unwrap_or(0);
                leaf_lane[i] = 0;
            }
            mode = PackingMode::RowLanes;
        }
        (false, true) => {
            lanes = graph.tables[ti]
                .columns
                .iter()
                .map(GridBand::from_band)
                .collect();
            layers = vec![GridBand::synthetic()];
            for (i, &nd) in leaves.iter().enumerate() {
                leaf_layer[i] = 0;
                leaf_lane[i] = graph.nodes[nd].column.filter(|&c| c < cols_n).unwrap_or(0);
            }
            mode = PackingMode::ColLanes;
        }
        (false, false) => {
            layers = vec![GridBand::synthetic()];
            lanes = vec![GridBand::synthetic()];
            mode = PackingMode::Matrix;
        }
    }
    let n_layers = layers.len();
    let n_lanes = lanes.len();
    let ext: Vec<Extent> = leaves
        .iter()
        .map(|&nd| effective_extent(&graph.nodes[nd], sw.consider_node_labels))
        .collect();
    let mut cell_members: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for i in 0..n {
        let l = leaf_layer[i].min(n_layers - 1);
        let c = leaf_lane[i].min(n_lanes - 1);
        leaf_layer[i] = l;
        leaf_lane[i] = c;
        cell_members.entry((l, c)).or_default().push(i);
    }

    let pad = sw.min_insets.max(2.0);
    let gap = sw.min_node_distance.max(0.0);
    let mut layer_sizes: Vec<f64> = layers
        .iter()
        .map(|b| {
            if sw.compact_swimlanes {
                b.min_size
            } else {
                b.size.max(b.min_size)
            }
        })
        .map(|s| s.max(1.0))
        .collect();
    let mut lane_sizes: Vec<f64> = lanes
        .iter()
        .map(|b| {
            if sw.compact_swimlanes {
                b.min_size
            } else {
                b.size.max(b.min_size)
            }
        })
        .map(|s| s.max(1.0))
        .collect();

    for (&(l, c), indexes) in &cell_members {
        let k = indexes.len();
        let mut maxw = 0.0f64;
        let mut maxh = 0.0f64;
        for &i in indexes {
            maxw = maxw.max(ext[i].w);
            maxh = maxh.max(ext[i].h);
        }
        let (kc, kr) = if sw.allow_overlaps {
            (1, 1)
        } else {
            packing_shape(k, mode)
        };
        let cw = if sw.allow_overlaps {
            maxw
        } else {
            kc as f64 * maxw + (kc.saturating_sub(1)) as f64 * gap
        };
        let ch = if sw.allow_overlaps {
            maxh
        } else {
            kr as f64 * maxh + (kr.saturating_sub(1)) as f64 * gap
        };
        let req_h = ch + layers[l].inset.vertical() + lanes[c].inset.vertical() + 2.0 * pad;
        let req_w = cw + layers[l].inset.horizontal() + lanes[c].inset.horizontal() + 2.0 * pad;
        layer_sizes[l] = layer_sizes[l].max(req_h);
        lane_sizes[c] = lane_sizes[c].max(req_w);
    }

    // Table rectangle at the origin (top-left 0,0).
    let width = (table_insets.horizontal() + lane_sizes.iter().sum::<f64>()).max(1.0);
    let height = (table_insets.vertical() + layer_sizes.iter().sum::<f64>()).max(1.0);
    graph.nodes[owner].center = Point::new(width * 0.5, height * 0.5);
    graph.nodes[owner].width = width;
    graph.nodes[owner].height = height;

    let mut lane_x = Vec::with_capacity(n_lanes);
    {
        let mut x = table_insets.left;
        for c in 0..n_lanes {
            lane_x.push(x);
            x += lane_sizes[c];
        }
    }
    let mut layer_y = Vec::with_capacity(n_layers);
    {
        let mut y = table_insets.top;
        for l in 0..n_layers {
            layer_y.push(y);
            y += layer_sizes[l];
        }
    }
    let content_of = |l: usize, c: usize| -> Rect {
        content_rect_of(
            lane_x[c],
            lane_x[c] + lane_sizes[c],
            layer_y[l],
            layer_y[l] + layer_sizes[l],
            lanes[c].inset,
            layers[l].inset,
            pad,
        )
    };

    // ---- initial positions -------------------------------------------------
    let mut rng = Rng::for_domain(options.seed, 0x5357_4F52_4741_4E49u64 ^ (ti as u64));
    let mut pos = vec![Point::ZERO; n];
    let mut bounds: Vec<(f64, f64, f64, f64)> = vec![(0.0, 0.0, 0.0, 0.0); n];
    let mut content_of_leaf = vec![Rect::default(); n];
    for (&(l, c), indexes) in &cell_members {
        let content = content_of(l, c);
        let k = indexes.len();
        let (kc, _kr) = if sw.allow_overlaps {
            (1, 1)
        } else {
            packing_shape(k, mode)
        };
        for (slot, &i) in indexes.iter().enumerate() {
            bounds[i] = clamp_extent_to_content(content, ext[i]);
            content_of_leaf[i] = content;
            if sw.from_sketch {
                pos[i] = graph.nodes[leaves[i]].center;
            } else {
                let col = slot % kc;
                let cw = content.width / kc as f64;
                let sub_top = content.top();
                let sub_h = content.height;
                let cx = content.left() + (col as f64 + 0.5) * cw + rng.range_f64(-0.14, 0.14) * cw;
                let cy = sub_top + 0.5 * sub_h + rng.range_f64(-0.12, 0.12) * sub_h;
                pos[i] = Point::new(cx - ext[i].off_x, cy - ext[i].off_y);
            }
            clamp_pos(&mut pos[i], bounds[i]);
        }
    }

    // ---- edge adjacency among leaves --------------------------------------
    let nn = graph.nodes.len();
    let mut leaf_of_node = vec![usize::MAX; nn];
    for (i, &nd) in leaves.iter().enumerate() {
        if nd < nn {
            leaf_of_node[nd] = i;
        }
    }
    let mut edges: Vec<(usize, usize)> = Vec::new();
    let mut seen: BTreeSet<(usize, usize)> = BTreeSet::new();
    for e in &graph.edges {
        if e.source >= nn || e.target >= nn || e.source == e.target {
            continue;
        }
        let a = leaf_of_node[e.source];
        let b = leaf_of_node[e.target];
        if a == usize::MAX || b == usize::MAX || a == b {
            continue;
        }
        let key = if a < b { (a, b) } else { (b, a) };
        if seen.insert(key) {
            edges.push(key);
        }
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b) in &edges {
        adj[a].push(b);
        adj[b].push(a);
    }

    // ---- force-directed simulation -----------------------------------------
    let iters = sw.iterations.clamp(0, 2000);
    let preferred = sw.preferred_edge_length.max(5.0);
    let k_rep = (preferred * 0.8).max(gap * 1.5).max(30.0);
    let temp0 = (width.max(height) * 0.08).max(24.0);
    // Optional natural-cluster / node-type attraction: nodes sharing the same
    // type key (colour or first label, per `LayoutOptions::node_types`) are
    // pulled weakly towards their type centroid.  With the default
    // `NodeTypePolicy::None` this is a no-op.
    let type_keys: Vec<Option<String>> = leaves
        .iter()
        .map(|&nd| options.node_types.key_for(graph, nd))
        .collect();
    let type_clustering = options.organic.natural_clustering;
    for it in 0..iters {
        let temp = temp0 * (1.0 - it as f64 / iters.max(1) as f64) + 0.25;
        let mut disp = vec![Point::ZERO; n];
        // Repulsion only within the same cell (cells are disjoint regions).
        for (&(l, c), indexes) in &cell_members {
            let _ = (l, c);
            for a in 0..indexes.len() {
                for b in (a + 1)..indexes.len() {
                    let i = indexes[a];
                    let j = indexes[b];
                    let mut d = pos[i] - pos[j];
                    let mut dist = d.length();
                    if dist < 0.01 {
                        // Deterministic separation direction.
                        d = Point::new(((i + j) % 7) as f64 - 3.0, ((i * 3 + j) % 5) as f64 - 2.0);
                        dist = d.length().max(0.1);
                    }
                    let f = 0.5 * k_rep * k_rep / dist.max(1.0);
                    let dir = d * (1.0 / dist);
                    disp[i] += dir * f;
                    disp[j] -= dir * f;
                }
            }
        }
        // Spring attraction along edges (any direction, crosses cells).
        for &(a, b) in &edges {
            let d = pos[b] - pos[a];
            let dist = d.length().max(0.01);
            let desired = preferred + (ext[a].w + ext[b].w + ext[a].h + ext[b].h) * 0.25;
            let f = 0.5 * (dist - desired);
            let dir = d * (1.0 / dist);
            disp[a] += dir * f;
            disp[b] -= dir * f;
        }
        // Weak gravity toward the cell center keeps isolated nodes inside.
        for i in 0..n {
            let cc = content_of_leaf[i].center();
            disp[i] += (cc - pos[i]) * 0.02;
        }
        if type_clustering {
            let mut sums: BTreeMap<&str, (f64, f64, usize)> = BTreeMap::new();
            for i in 0..n {
                if let Some(k) = type_keys[i].as_deref() {
                    let e = sums.entry(k).or_default();
                    e.0 += pos[i].x;
                    e.1 += pos[i].y;
                    e.2 += 1;
                }
            }
            for i in 0..n {
                if let Some(k) = type_keys[i].as_deref() {
                    if let Some(&(sx, sy, cnt)) = sums.get(k) {
                        if cnt > 1 {
                            let centroid = Point::new(sx / cnt as f64, sy / cnt as f64);
                            disp[i] += (centroid - pos[i]) * 0.03;
                        }
                    }
                }
            }
        }
        for i in 0..n {
            let len = disp[i].length();
            let step = if len > temp {
                disp[i] * (temp / len)
            } else {
                disp[i]
            };
            pos[i] += step;
            clamp_pos(&mut pos[i], bounds[i]);
        }
    }

    // ---- overlap removal ---------------------------------------------------
    if !sw.allow_overlaps {
        let margin = gap.max(1.0);
        for (&(l, c), indexes) in &cell_members {
            let content = content_of(l, c);
            let k = indexes.len();
            if k <= 1 {
                continue;
            }
            let mut order = indexes.clone();
            for _pass in 0..120 {
                let mut moved = false;
                for a in 0..k {
                    for b in (a + 1)..k {
                        let i = order[a];
                        let j = order[b];
                        let wi = graph.nodes[leaves[i]].width;
                        let hi = graph.nodes[leaves[i]].height;
                        let wj = graph.nodes[leaves[j]].width;
                        let hj = graph.nodes[leaves[j]].height;
                        let oi = (wi + wj) * 0.5 + margin;
                        let oj = (hi + hj) * 0.5 + margin;
                        let dx = pos[j].x - pos[i].x;
                        let dy = pos[j].y - pos[i].y;
                        let ox = oi - dx.abs();
                        let oy = oj - dy.abs();
                        if ox > 0.0 && oy > 0.0 {
                            moved = true;
                            if ox < oy {
                                let shift = ox * 0.5 + 0.25;
                                let sign = if dx >= 0.0 { 1.0 } else { -1.0 };
                                pos[i].x -= sign * shift;
                                pos[j].x += sign * shift;
                            } else {
                                let shift = oy * 0.5 + 0.25;
                                let sign = if dy >= 0.0 { 1.0 } else { -1.0 };
                                pos[i].y -= sign * shift;
                                pos[j].y += sign * shift;
                            }
                            clamp_pos(&mut pos[i], bounds[i]);
                            clamp_pos(&mut pos[j], bounds[j]);
                        }
                    }
                }
                if !moved {
                    break;
                }
            }
            // Deterministic packing fallback if the separation did not converge.
            let still_overlapping = {
                let mut bad = false;
                'pairs: for a in 0..k {
                    for b in (a + 1)..k {
                        let i = order[a];
                        let j = order[b];
                        let ri = Rect::from_center(
                            pos[i],
                            graph.nodes[leaves[i]].width,
                            graph.nodes[leaves[i]].height,
                        );
                        let rj = Rect::from_center(
                            pos[j],
                            graph.nodes[leaves[j]].width,
                            graph.nodes[leaves[j]].height,
                        );
                        if ri.overlaps_with_tolerance(&rj, 1e-6) {
                            bad = true;
                            break 'pairs;
                        }
                    }
                }
                bad
            };
            if still_overlapping {
                order.sort_by(|&a, &b| {
                    pos[a]
                        .x
                        .total_cmp(&pos[b].x)
                        .then_with(|| pos[a].y.total_cmp(&pos[b].y))
                        .then_with(|| a.cmp(&b))
                });
                let (kc, kr) = packing_shape(k, mode);
                let cell_w = content.width / kc as f64;
                let cell_h = content.height / kr as f64;
                for (slot, &i) in order.iter().enumerate() {
                    let col = slot % kc;
                    let row = slot / kc;
                    let cx = content.left() + (col as f64 + 0.5) * cell_w;
                    let cy = content.top() + (row as f64 + 0.5) * cell_h;
                    pos[i] = Point::new(cx - ext[i].off_x, cy - ext[i].off_y);
                    clamp_pos(&mut pos[i], bounds[i]);
                }
            }
        }
    }

    for (i, &nd) in leaves.iter().enumerate() {
        graph.nodes[nd].center = pos[i];
    }
    if rows_n > 0 {
        for (i, band) in graph.tables[ti].rows.iter_mut().enumerate() {
            if i < layer_sizes.len() {
                band.size = layer_sizes[i];
            }
        }
    }
    if cols_n > 0 {
        for (i, band) in graph.tables[ti].columns.iter_mut().enumerate() {
            if i < lane_sizes.len() {
                band.size = lane_sizes[i];
            }
        }
    }
    let _ = (adj, n_layers, n_lanes);
}

// ---- free-standing organic layout (no tables, recursive groups) -----------

fn organic_level(
    graph: &mut Graph,
    parent: Option<NodeId>,
    children: &[NodeId],
    options: &LayoutOptions,
    orig_centers: &[Point],
) {
    if children.is_empty() {
        return;
    }
    for &ch in children {
        let kids = graph.direct_children(ch);
        if !kids.is_empty() {
            organic_level(graph, Some(ch), &kids, options, orig_centers);
        }
    }
    let sw = &options.swimlane;
    let m = children.len();
    let sizes: Vec<(f64, f64)> = children
        .iter()
        .map(|&c| {
            let n = &graph.nodes[c];
            (n.width.max(1.0), n.height.max(1.0))
        })
        .collect();
    let nn = graph.nodes.len();
    let mut item_of = vec![usize::MAX; nn];
    for (idx, &c) in children.iter().enumerate() {
        if c < nn {
            item_of[c] = idx;
        }
        for d in graph.descendants(c) {
            if d < nn {
                item_of[d] = idx;
            }
        }
    }
    let mut edges: Vec<(usize, usize)> = Vec::new();
    let mut seen: BTreeSet<(usize, usize)> = BTreeSet::new();
    for e in &graph.edges {
        if e.source >= nn || e.target >= nn || e.source == e.target {
            continue;
        }
        let a = item_of[e.source];
        let b = item_of[e.target];
        if a == usize::MAX || b == usize::MAX || a == b {
            continue;
        }
        let key = if a < b { (a, b) } else { (b, a) };
        if seen.insert(key) {
            edges.push(key);
        }
    }
    let mut rng = Rng::for_domain(options.seed, 0x4F52_4746_5245_4500u64 ^ (m as u64));
    let gap = sw.min_node_distance.max(10.0);
    let preferred = sw.preferred_edge_length.max(5.0);

    // Initial positions: deterministic grid (or the sketch).
    let mut pos = vec![Point::ZERO; m];
    if sw.from_sketch {
        for i in 0..m {
            pos[i] = orig_centers[children[i]];
        }
    } else {
        let cols = (m as f64).sqrt().ceil().max(1.0) as usize;
        let mut col_w = vec![0.0f64; cols];
        let mut row_h: Vec<f64> = Vec::new();
        for i in 0..m {
            let c = i % cols;
            let r = i / cols;
            col_w[c] = col_w[c].max(sizes[i].0 + gap);
            if row_h.len() <= r {
                row_h.push(0.0);
            }
            row_h[r] = row_h[r].max(sizes[i].1 + gap);
        }
        for i in 0..m {
            let c = i % cols;
            let r = i / cols;
            let x: f64 = col_w[..c].iter().sum::<f64>() + col_w[c] * 0.5;
            let y: f64 = row_h[..r].iter().sum::<f64>() + row_h[r] * 0.5;
            pos[i] = Point::new(
                x + rng.range_f64(-3.0, 3.0) - sizes[i].0 * 0.5,
                y + rng.range_f64(-3.0, 3.0) - sizes[i].1 * 0.5,
            );
        }
    }
    let area: f64 = sizes.iter().map(|s| s.0 * s.1).sum::<f64>() * 4.0 + (m as f64) * gap * gap;
    let k_rep = (area / m as f64).sqrt().max(30.0);
    let iters = sw.iterations.clamp(0, 2000);
    let temp0 = (area.sqrt() * 0.15).max(24.0);
    let type_keys: Vec<Option<String>> = children
        .iter()
        .map(|&c| options.node_types.key_for(graph, c))
        .collect();
    let type_clustering = options.organic.natural_clustering;
    for it in 0..iters {
        let temp = temp0 * (1.0 - it as f64 / iters.max(1) as f64) + 0.25;
        let mut disp = vec![Point::ZERO; m];
        for i in 0..m {
            for j in (i + 1)..m {
                let mut d = pos[i] - pos[j];
                let mut dist = d.length();
                if dist < 0.01 {
                    d = Point::new(((i + j) % 7) as f64 - 3.0, ((i * 3 + j) % 5) as f64 - 2.0);
                    dist = d.length().max(0.1);
                }
                let f = 0.5 * k_rep * k_rep / dist.max(1.0);
                let dir = d * (1.0 / dist);
                disp[i] += dir * f;
                disp[j] -= dir * f;
            }
        }
        for &(a, b) in &edges {
            let d = pos[b] - pos[a];
            let dist = d.length().max(0.01);
            let desired = preferred + (sizes[a].0 + sizes[b].0 + sizes[a].1 + sizes[b].1) * 0.25;
            let f = 0.5 * (dist - desired);
            let dir = d * (1.0 / dist);
            disp[a] += dir * f;
            disp[b] -= dir * f;
        }
        for i in 0..m {
            let len = disp[i].length();
            let step = if len > temp {
                disp[i] * (temp / len)
            } else {
                disp[i]
            };
            pos[i] += step;
        }
        if type_clustering {
            let mut sums: BTreeMap<&str, (f64, f64, usize)> = BTreeMap::new();
            for i in 0..m {
                if let Some(k) = type_keys[i].as_deref() {
                    let e = sums.entry(k).or_default();
                    e.0 += pos[i].x;
                    e.1 += pos[i].y;
                    e.2 += 1;
                }
            }
            for i in 0..m {
                if let Some(k) = type_keys[i].as_deref() {
                    if let Some(&(sx, sy, cnt)) = sums.get(k) {
                        if cnt > 1 {
                            let centroid = Point::new(sx / cnt as f64, sy / cnt as f64);
                            let cur = pos[i];
                            pos[i] = cur + (centroid - cur) * 0.03;
                        }
                    }
                }
            }
        }
    }
    // Overlap removal (unbounded): push apart along the cheaper axis.
    if !sw.allow_overlaps {
        let margin = gap.max(1.0);
        for _pass in 0..120 {
            let mut moved = false;
            for i in 0..m {
                for j in (i + 1)..m {
                    let oi = (sizes[i].0 + sizes[j].0) * 0.5 + margin;
                    let oj = (sizes[i].1 + sizes[j].1) * 0.5 + margin;
                    let dx = pos[j].x - pos[i].x;
                    let dy = pos[j].y - pos[i].y;
                    let ox = oi - dx.abs();
                    let oy = oj - dy.abs();
                    if ox > 0.0 && oy > 0.0 {
                        moved = true;
                        if ox < oy {
                            let sign = if dx >= 0.0 { 1.0 } else { -1.0 };
                            let shift = ox * 0.5 + 0.25;
                            pos[i].x -= sign * shift;
                            pos[j].x += sign * shift;
                        } else {
                            let sign = if dy >= 0.0 { 1.0 } else { -1.0 };
                            let shift = oy * 0.5 + 0.25;
                            pos[i].y -= sign * shift;
                            pos[j].y += sign * shift;
                        }
                    }
                }
            }
            if !moved {
                break;
            }
        }
    }
    // Shift to a non-negative origin.
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    for i in 0..m {
        min_x = min_x.min(pos[i].x - sizes[i].0 * 0.5);
        min_y = min_y.min(pos[i].y - sizes[i].1 * 0.5);
    }
    if min_x.is_finite() && min_y.is_finite() {
        for p in &mut pos {
            p.x -= min_x;
            p.y -= min_y;
        }
    }
    for (i, &c) in children.iter().enumerate() {
        let target = pos[i];
        if !graph.direct_children(c).is_empty() {
            let delta = target - graph.nodes[c].center;
            graph.translate_subtree(c, delta);
        } else {
            graph.nodes[c].center = target;
        }
    }
    if let Some(g) = parent {
        if let Some(b) = union_rects_opt(children.iter().map(|&c| graph.nodes[c].rect())) {
            let r = b.expand_by(graph.nodes[g].group_insets);
            if r.is_finite() && r.width > 0.0 && r.height > 0.0 {
                graph.nodes[g].center = r.center();
                graph.nodes[g].width = r.width;
                graph.nodes[g].height = r.height;
            }
        }
    }
}

fn organic_free_layout(graph: &mut Graph, roots: &[NodeId], options: &LayoutOptions) {
    if roots.is_empty() {
        return;
    }
    let orig: Vec<Point> = graph.nodes.iter().map(|n| n.center).collect();
    organic_level(graph, None, roots, options, &orig);
}

/// Public entry point for `LayoutKind::SwimlaneOrganic`.
pub fn layout_organic(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let orientation = options.orientation;
    if orientation == Orientation::TopToBottom {
        return layout_organic_canonical(graph, options);
    }
    crate::orientation::to_canonical(graph, orientation);
    let result = layout_organic_canonical(graph, options);
    crate::orientation::from_canonical(graph, orientation);
    result
}

fn layout_organic_canonical(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let sw = &options.swimlane;
    let route_cfg = RouteCfg::default();
    let tables = top_level_table_ids(graph);
    if tables.is_empty() {
        let roots = graph.top_level();
        organic_free_layout(graph, &roots, options);
        let all: Vec<usize> = (0..graph.edges.len()).collect();
        route_edges_by_style(graph, sw.routing, &all, &route_cfg);
        return Ok(());
    }
    let mut sorted = tables.clone();
    sorted.sort_by(|&a, &b| {
        let ra = graph.nodes[graph.tables[a].node].rect();
        let rb = graph.nodes[graph.tables[b].node].rect();
        ra.left()
            .total_cmp(&rb.left())
            .then_with(|| ra.top().total_cmp(&rb.top()))
            .then_with(|| graph.tables[a].node.cmp(&graph.tables[b].node))
    });
    for &ti in &sorted {
        let members = table_member_nodes(graph, ti);
        let has_groups = members
            .iter()
            .any(|&m| !graph.direct_children(m).is_empty());
        if has_groups {
            // A group inside a table needs a reserved block so that it can
            // enclose its descendants without overlapping unrelated nodes.
            let spec = build_swimlane_hier_grid(graph, ti, options);
            let outcome = place_grid_with_repair(graph, ti, Point::ZERO, &spec);
            write_swimlane_bands(graph, ti, &outcome);
        } else {
            organic_table_layout(graph, ti, options);
        }
    }
    let table_gap = sw.min_node_distance.max(30.0);
    let mut cursor = 0.0f64;
    for &ti in &sorted {
        let owner = graph.tables[ti].node;
        let r = graph.nodes[owner].rect();
        let delta = Point::new(cursor - r.left(), -r.top());
        if delta.x != 0.0 || delta.y != 0.0 {
            graph.translate_subtree(owner, delta);
        }
        cursor += r.width + table_gap;
    }
    let tables_bottom = sorted
        .iter()
        .map(|&ti| graph.nodes[graph.tables[ti].node].rect().bottom())
        .fold(f64::NEG_INFINITY, f64::max);
    let mut table_nodes: BTreeSet<NodeId> = BTreeSet::new();
    for &ti in &sorted {
        table_nodes.insert(graph.tables[ti].node);
        for m in table_member_nodes(graph, ti) {
            table_nodes.insert(m);
        }
    }
    let free_roots: Vec<NodeId> = graph
        .top_level()
        .into_iter()
        .filter(|i| !table_nodes.contains(i))
        .collect();
    if !free_roots.is_empty() {
        organic_free_layout(graph, &free_roots, options);
        if let Some(b) = union_rects_opt(free_roots.iter().map(|&r| graph.nodes[r].rect())) {
            let delta = Point::new(-b.left(), tables_bottom + table_gap - b.top());
            for &r in &free_roots {
                if graph.direct_children(r).is_empty() {
                    graph.nodes[r].center += delta;
                } else {
                    graph.translate_subtree(r, delta);
                }
            }
        }
    }
    let all: Vec<usize> = (0..graph.edges.len()).collect();
    route_edges_by_style(graph, sw.routing, &all, &route_cfg);
    Ok(())
}
