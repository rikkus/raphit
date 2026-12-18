//! BPMN layout.
//!
//! A BPMN-aware hierarchical layout.  The entry reads `options.bpmn` (layout
//! mode, automatic orientation, minimum node/edge/pool distances, lane border
//! inset) and `options.orientation`.
//!
//! ## Orientation
//!
//! `automatic_orientation` chooses `LeftToRight` for lane/pool tables (their
//! rows are lanes), `TopToBottom` for column-lane tables (vertical swimlanes)
//! and otherwise falls back to the aspect ratio of the existing drawing.
//! Internally the layout is computed in canonical top-to-bottom coordinates
//! with the same `to_canonical` / `from_canonical` mapping used by the other
//! orientation-sensitive layouts; after the mapping, **columns are lanes** and
//! **rows are coarse phases**, and flow layers are virtual sub-bands inside a
//! row.  For `LeftToRight` this is exactly the physical `rows = lanes` view;
//! for `TopToBottom` the physical columns are the lanes.
//!
//! ## Pools and lanes
//!
//! Top-level table nodes are pools.  Inside a pool:
//!
//! * every leaf node stays in its original row (phase) and column (lane);
//! * sequence flows (solid directed edges within a pool) drive a per-row
//!   longest-path / BFS layer assignment; layers become sub-bands of the row;
//! * a gateway/event/activity therefore lands on the flow rank of its
//!   sequence flows, and nodes of the same layer are aligned vertically;
//! * BPMN artifacts / data objects that only have association or message
//!   edges are placed on the average layer of their neighbours;
//! * group subprocesses inside a table are derived containers: their box is
//!   the bounding box of their leaf descendants plus `group_insets`; a group
//!   spanning several lanes reserves contiguous content slots (see the
//!   swimlane module's grid engine).
//!
//! Pools are placed side by side in canonical coordinates (physical
//! left-to-right for `TopToBottom`, stacked top-to-bottom for `LeftToRight`)
//! with `minimum_pool_distance` between them.  Non-table BPMN drawings are laid
//! out by the recursive layered fallback, which treats groups (expanded
//! subprocesses) as nested blocks and recomputes their bounds bottom-up.
//!
//! ## Edge routing
//!
//! Sequence flows, message flows (dashed, or any solid edge between different
//! pools) and associations (dotted or undirected) are all routed with the
//! obstacle-avoiding orthogonal A* router.  Message flows cross pool borders
//! and use the gap between pools; unrelated nodes and other pools are avoided.
//! Edge label positions are recomputed from the final routes.
//!
//! ## Modes
//!
//! * `FullLayout` – complete layout and routing.
//! * `UseDrawingAsSketch` – full layout; the initial y coordinates seed the
//!   layer assignment and the initial x coordinates order nodes inside a
//!   layer, and the sketch clustering keeps visually aligned nodes together.
//! * `RouteSelectedEdges` – node geometry is untouched; selected edges (and
//!   every edge incident to a selected node) are re-routed, all other routes
//!   and labels are left exactly as they were.  With no selection at all, all
//!   edges are routed.
//! * `IntegrateSelectedElements` – unselected nodes keep their positions.
//!   Selected leaf nodes are moved near their neighbours into free space
//!   (overlap-free, inside their fixed parent group when there is one); a
//!   selected top-level group moves with its subtree.  Only edges incident to
//!   moved/selected nodes (plus selected edges) are re-routed.  If nothing is
//!   selected the mode behaves like `FullLayout`; if only edges are selected it
//!   behaves like `RouteSelectedEdges`.
//!
//! ## Limitations
//!
//! * No dedicated port-balancing / back-loop layer assigner is implemented;
//!   cycle breaking uses DFS back edges and the standard longest-path / BFS
//!   heuristics.  `options.hierarchical.layer_assignment` selects the policy.
//! * Phase rows (the canonical rows) act as hard bands; flow layers never
//!   cross a row boundary.  This guarantees the "node stays in its original
//!   row" invariant even for matrix-shaped BPMN tables.
//! * `IntegrateSelectedElements` is a best-effort partial placement, not a
//!   constrained incremental layout; it never moves unselected nodes.

use crate::errors::LayoutResult;
use crate::geometry::{Insets, Point, Rect};
use crate::graph::{EdgeId, Graph, NodeId};
use crate::options::{BpmnLayoutMode, LayoutOptions, Orientation};
use std::collections::{BTreeMap, BTreeSet};

use super::swimlane::{
    assign_layers, effective_extent, is_placement_leaf, layered_layout_roots,
    place_grid_with_repair, route_edges_orthogonal, table_member_nodes, top_level_table_ids,
    GridBand, GridCell, GridSpec, LayeredConfig, RouteCfg,
};

// ===========================================================================
// Edge classification
// ===========================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EdgeKind {
    Sequence,
    Message,
    Association,
}

/// The top-level pool (table owner node) that contains `node`, if any.
fn pool_of(graph: &Graph, node: NodeId) -> Option<NodeId> {
    let mut cur = Some(node);
    let mut guard = 0usize;
    while let Some(i) = cur {
        if i < graph.nodes.len()
            && graph.nodes[i].parent.is_none()
            && graph.tables.iter().any(|t| t.node == i)
        {
            return Some(i);
        }
        if guard > graph.nodes.len() {
            break;
        }
        cur = graph.nodes.get(i).and_then(|n| n.parent);
        guard += 1;
    }
    None
}

fn edge_kind(graph: &Graph, ei: usize) -> EdgeKind {
    let Some(edge) = graph.edges.get(ei) else {
        return EdgeKind::Association;
    };
    let lt = edge.line_type.as_deref().unwrap_or("").to_ascii_lowercase();
    let dotted = lt.contains("dotted") || lt == "dot";
    let dashed = lt.contains("dashed") && !lt.contains("dotted");
    if !edge.directed || dotted {
        return EdgeKind::Association;
    }
    if dashed {
        return EdgeKind::Message;
    }
    let ps = pool_of(graph, edge.source);
    let pt = pool_of(graph, edge.target);
    if ps != pt {
        return EdgeKind::Message;
    }
    EdgeKind::Sequence
}

fn sequence_flow_edges(graph: &Graph) -> Vec<EdgeId> {
    (0..graph.edges.len())
        .filter(|&ei| edge_kind(graph, ei) == EdgeKind::Sequence)
        .collect()
}

// ===========================================================================
// Automatic orientation
// ===========================================================================

fn automatic_orientation(graph: &Graph) -> Orientation {
    let tables = top_level_table_ids(graph);
    if !tables.is_empty() {
        let mut lane_rows = 0usize;
        let mut lane_cols = 0usize;
        for &ti in &tables {
            let t = &graph.tables[ti];
            if t.rows.len() > 1 {
                lane_rows += 1;
            }
            if t.columns.len() > 1 {
                lane_cols += 1;
            }
        }
        if lane_rows > 0 && lane_cols == 0 {
            return Orientation::LeftToRight;
        }
        if lane_cols > 0 && lane_rows == 0 {
            return Orientation::TopToBottom;
        }
        if lane_rows > 0 && lane_cols > 0 {
            // Matrix tables: more lane rows than columns suggests horizontal
            // lane flow, the opposite suggests vertical lanes.
            let rows: usize = tables.iter().map(|&ti| graph.tables[ti].rows.len()).sum();
            let cols: usize = tables
                .iter()
                .map(|&ti| graph.tables[ti].columns.len())
                .sum();
            return if rows >= cols {
                Orientation::LeftToRight
            } else {
                Orientation::TopToBottom
            };
        }
    }
    let b = graph.all_bounds();
    if b.width > b.height * 1.05 {
        Orientation::LeftToRight
    } else {
        Orientation::TopToBottom
    }
}

// ===========================================================================
// Public entry point
// ===========================================================================

/// Public entry point for `LayoutKind::Bpmn`.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let bpmn = &options.bpmn;
    if bpmn.mode == BpmnLayoutMode::RouteSelectedEdges {
        route_selected_edges(graph, options);
        return Ok(());
    }
    let orientation = if bpmn.automatic_orientation {
        automatic_orientation(graph)
    } else {
        options.orientation
    };
    let transform = orientation != Orientation::TopToBottom;
    if transform {
        crate::orientation::to_canonical(graph, orientation);
    }
    let result = match bpmn.mode {
        BpmnLayoutMode::FullLayout => full_layout(graph, options, false),
        BpmnLayoutMode::UseDrawingAsSketch => full_layout(graph, options, true),
        BpmnLayoutMode::IntegrateSelectedElements => integrate_selected(graph, options),
        BpmnLayoutMode::RouteSelectedEdges => Ok(()),
    };
    if transform {
        crate::orientation::from_canonical(graph, orientation);
    }
    result
}

fn route_all_bpmn(graph: &mut Graph) {
    let all: Vec<usize> = (0..graph.edges.len()).collect();
    route_edges_orthogonal(graph, &all, &RouteCfg::default());
}

// ===========================================================================
// Full layout
// ===========================================================================

fn full_layout(graph: &mut Graph, options: &LayoutOptions, sketch: bool) -> LayoutResult<()> {
    let tables = top_level_table_ids(graph);
    if tables.is_empty() {
        return full_layout_without_tables(graph, options, sketch);
    }
    let bpmn = &options.bpmn;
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
        layout_bpmn_table(graph, ti, options, sketch);
    }
    let pool_gap = bpmn.minimum_pool_distance.max(10.0);
    let mut cursor = 0.0f64;
    for &ti in &sorted {
        let owner = graph.tables[ti].node;
        let r = graph.nodes[owner].rect();
        let delta = Point::new(cursor - r.left(), -r.top());
        if delta.x != 0.0 || delta.y != 0.0 {
            graph.translate_subtree(owner, delta);
        }
        cursor += r.width + pool_gap;
    }
    let pools_bottom = sorted
        .iter()
        .map(|&ti| graph.nodes[graph.tables[ti].node].rect().bottom())
        .fold(f64::NEG_INFINITY, f64::max);

    // Nodes outside all pools (rare, but supported) go below the pool row.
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
        let allowed = sequence_flow_edges(graph);
        let cfg = LayeredConfig {
            layer_assignment: options.hierarchical.layer_assignment,
            from_sketch: sketch,
            node_gap: bpmn.minimum_node_distance.max(10.0),
            layer_gap: bpmn.minimum_node_distance.max(20.0),
        };
        layered_layout_roots(graph, &free_roots, &allowed, &cfg, sketch);
        if let Some(b) = union_rects(free_roots.iter().map(|&r| graph.nodes[r].rect())) {
            let delta = Point::new(-b.left(), pools_bottom + pool_gap - b.top());
            for &r in &free_roots {
                if graph.direct_children(r).is_empty() {
                    graph.nodes[r].center += delta;
                } else {
                    graph.translate_subtree(r, delta);
                }
            }
        }
    }
    route_all_bpmn(graph);
    Ok(())
}

fn union_rects(rects: impl Iterator<Item = Rect>) -> Option<Rect> {
    let mut out: Option<Rect> = None;
    for r in rects {
        out = Some(match out {
            Some(b) => b.union(&r),
            None => r,
        });
    }
    out
}

fn full_layout_without_tables(
    graph: &mut Graph,
    options: &LayoutOptions,
    sketch: bool,
) -> LayoutResult<()> {
    let bpmn = &options.bpmn;
    let roots = graph.top_level();
    let allowed = sequence_flow_edges(graph);
    let cfg = LayeredConfig {
        layer_assignment: options.hierarchical.layer_assignment,
        from_sketch: sketch,
        node_gap: bpmn.minimum_node_distance.max(10.0),
        layer_gap: bpmn.minimum_node_distance.max(20.0),
    };
    layered_layout_roots(graph, &roots, &allowed, &cfg, sketch);
    route_all_bpmn(graph);
    Ok(())
}

// ===========================================================================
// Table (pool) layout
// ===========================================================================

/// Lay out the contents of one top-level BPMN pool table.  The table node is
/// positioned at the origin (the caller translates pools into a row).
fn layout_bpmn_table(graph: &mut Graph, ti: usize, options: &LayoutOptions, sketch: bool) {
    let bpmn = &options.bpmn;
    let table = &graph.tables[ti];
    let rows_n = table.rows.len();
    let cols_n = table.columns.len();
    let members = table_member_nodes(graph, ti);
    let leaves: Vec<NodeId> = members
        .iter()
        .copied()
        .filter(|&i| is_placement_leaf(graph, i))
        .collect();
    let nn = graph.nodes.len();
    let n_leaves = leaves.len();

    let mut leaf_index = vec![usize::MAX; nn];
    for (i, &nd) in leaves.iter().enumerate() {
        if nd < nn {
            leaf_index[nd] = i;
        }
    }

    let nrows = if rows_n > 0 { rows_n } else { 1 };
    let row_of: Vec<usize> = leaves
        .iter()
        .map(|&nd| {
            if rows_n > 0 {
                graph.nodes[nd].row.filter(|&r| r < rows_n).unwrap_or(0)
            } else {
                0
            }
        })
        .collect();

    // Sequence flow edges among leaves (used for ranking inside a row).
    let mut seq_edges: Vec<(usize, usize)> = Vec::new();
    let mut seq_seen: BTreeSet<(usize, usize)> = BTreeSet::new();
    for ei in sequence_flow_edges(graph) {
        let e = &graph.edges[ei];
        if e.source >= nn || e.target >= nn || e.source == e.target {
            continue;
        }
        let a = leaf_index[e.source];
        let b = leaf_index[e.target];
        if a != usize::MAX && b != usize::MAX && a != b && seq_seen.insert((a, b)) {
            seq_edges.push((a, b));
        }
    }

    let mut leaves_by_row: Vec<Vec<usize>> = vec![Vec::new(); nrows];
    for (i, &r) in row_of.iter().enumerate() {
        leaves_by_row[r.min(nrows - 1)].push(i);
    }

    // Per-row layer ranks (within the row) for every leaf.
    let mut layer_rank = vec![0usize; n_leaves];
    let mut row_layer_count = vec![1usize; nrows];
    for r in 0..nrows {
        let idxs = &leaves_by_row[r];
        if idxs.is_empty() {
            row_layer_count[r] = 1;
            continue;
        }
        let m = idxs.len();
        let local_of: BTreeMap<usize, usize> =
            idxs.iter().enumerate().map(|(li, &gi)| (gi, li)).collect();
        let mut edges_local: Vec<(usize, usize)> = seq_edges
            .iter()
            .filter_map(|&(a, b)| Some((*local_of.get(&a)?, *local_of.get(&b)?)))
            .collect();
        edges_local.sort_unstable();
        edges_local.dedup();
        let centers_y: Vec<f64> = idxs
            .iter()
            .map(|&gi| graph.nodes[leaves[gi]].center.y)
            .collect();
        let heights: Vec<f64> = idxs
            .iter()
            .map(|&gi| {
                effective_extent(
                    &graph.nodes[leaves[gi]],
                    options.swimlane.consider_node_labels,
                )
                .h
            })
            .collect();
        let mut local_layers = assign_layers(
            m,
            &edges_local,
            options.hierarchical.layer_assignment,
            sketch,
            &centers_y,
            &heights,
        );

        // BPMN artifact/data-object heuristic: leaves without a sequence flow
        // incident inside this row are placed on the average layer of their
        // neighbours (including the leaf descendants of a neighbouring group).
        let mut touched = vec![false; m];
        for &(a, b) in &edges_local {
            touched[a] = true;
            touched[b] = true;
        }
        if touched.iter().any(|t| !t) {
            let mut all_adj: Vec<Vec<usize>> = vec![Vec::new(); m];
            for e in &graph.edges {
                if e.source >= nn || e.target >= nn || e.source == e.target {
                    continue;
                }
                let a = leaf_index[e.source];
                let b = leaf_index[e.target];
                if a == usize::MAX || b == usize::MAX || a == b {
                    continue;
                }
                if row_of[a] != r || row_of[b] != r {
                    continue;
                }
                if let (Some(&la), Some(&lb)) = (local_of.get(&a), local_of.get(&b)) {
                    all_adj[la].push(lb);
                    all_adj[lb].push(la);
                }
            }
            for li in 0..m {
                if touched[li] {
                    continue;
                }
                let nd = leaves[idxs[li]];
                let mut votes: Vec<f64> = Vec::new();
                for &nb in &all_adj[li] {
                    votes.push(local_layers[nb] as f64);
                }
                for e in &graph.edges {
                    let other = if e.source == nd {
                        e.target
                    } else if e.target == nd {
                        e.source
                    } else {
                        continue;
                    };
                    if other >= nn || other == nd || leaf_index[other] != usize::MAX {
                        continue;
                    }
                    // Container neighbour: use its leaf descendants in this row.
                    for d in graph.descendants(other) {
                        if d >= nn {
                            continue;
                        }
                        let g = leaf_index[d];
                        if g != usize::MAX && row_of[g] == r {
                            if let Some(&l) = local_of.get(&g) {
                                votes.push(local_layers[l] as f64);
                            }
                        }
                    }
                }
                if !votes.is_empty() {
                    let avg = votes.iter().sum::<f64>() / votes.len() as f64;
                    let max_l = local_layers.iter().copied().max().unwrap_or(0);
                    local_layers[li] = (avg.round() as isize).clamp(0, max_l as isize) as usize;
                }
            }
        }
        // Normalise the layer numbers to 0..count-1 preserving order.
        let mut uniq = local_layers.clone();
        uniq.sort_unstable();
        uniq.dedup();
        for v in &mut local_layers {
            *v = uniq.binary_search(v).unwrap_or(0);
        }
        for (li, &gi) in idxs.iter().enumerate() {
            layer_rank[gi] = local_layers[li];
        }
        row_layer_count[r] = uniq.len().max(1);
    }

    // Flatten rows into contiguous layer bands.
    let row_inset = |r: usize| -> Insets {
        if rows_n > 0 {
            graph.tables[ti].rows[r].inset
        } else {
            Insets::ZERO
        }
    };
    let mut layer_bands: Vec<GridBand> = Vec::new();
    let mut row_ranges: Vec<(usize, usize)> = Vec::with_capacity(nrows);
    let mut row_min_sizes: Vec<f64> = Vec::with_capacity(nrows);
    for r in 0..nrows {
        let start = layer_bands.len();
        let count = row_layer_count[r].max(1);
        let inset = row_inset(r);
        for _ in 0..count {
            layer_bands.push(GridBand {
                size: 0.0,
                min_size: 0.0,
                inset,
            });
        }
        row_ranges.push((start, start + count));
        row_min_sizes.push(if rows_n > 0 {
            graph.tables[ti].rows[r].min_size
        } else {
            0.0
        });
    }

    // Lanes are the table columns.  Their top/bottom header insets are applied
    // once at the top/bottom of the pool (first/last flow layer), not for every
    // layer, keeping the pool compact.
    let mut lanes: Vec<GridBand> = if cols_n > 0 {
        graph.tables[ti]
            .columns
            .iter()
            .map(GridBand::from_band)
            .collect()
    } else {
        vec![GridBand::synthetic()]
    };
    let mut max_lane_top = 0.0f64;
    let mut max_lane_bottom = 0.0f64;
    for l in &mut lanes {
        max_lane_top = max_lane_top.max(l.inset.top);
        max_lane_bottom = max_lane_bottom.max(l.inset.bottom);
        l.inset.top = 0.0;
        l.inset.bottom = 0.0;
    }
    if let Some(first) = layer_bands.first_mut() {
        first.inset.top += max_lane_top;
    }
    if let Some(last) = layer_bands.last_mut() {
        last.inset.bottom += max_lane_bottom;
    }

    // Cells.
    let mut cells: Vec<GridCell> = Vec::with_capacity(n_leaves);
    for (i, &nd) in leaves.iter().enumerate() {
        let r = row_of[i].min(nrows - 1);
        let layer = row_ranges[r].0 + layer_rank[i].min(row_ranges[r].1 - row_ranges[r].0 - 1);
        let lane = if cols_n > 0 {
            graph.nodes[nd].column.filter(|&c| c < cols_n).unwrap_or(0)
        } else {
            0
        };
        let order = if sketch {
            graph.nodes[nd].center.x
        } else {
            nd as f64
        };
        cells.push(GridCell {
            node: nd,
            layer,
            lane,
            order,
        });
    }

    let mut pad = bpmn.lane_border_inset.max(2.0);
    for &m in &members {
        if !graph.direct_children(m).is_empty() {
            let gi = graph.nodes[m].group_insets;
            pad = pad.max(gi.top).max(gi.left).max(gi.bottom).max(gi.right);
        }
    }
    let spec = GridSpec {
        layers: layer_bands,
        lanes,
        cells,
        pad,
        compact: true,
        allow_overlaps: false,
        reorder: true,
        consider_node_labels: options.swimlane.consider_node_labels,
    };

    // First pass: natural layer sizes from content.
    let outcome1 = place_grid_with_repair(graph, ti, Point::ZERO, &spec);

    // Honour row minimum sizes (the table's default/minimum lane heights) by
    // giving the remainder to the row's last flow layer.
    let mut adjusted_layers = outcome1.layers.clone();
    let mut need_second = false;
    for r in 0..nrows {
        let (s, e) = row_ranges[r];
        let current: f64 = outcome1.layer_sizes[s..e].iter().sum();
        if current + 1e-9 < row_min_sizes[r] {
            let extra = row_min_sizes[r] - current;
            let last = e - 1;
            adjusted_layers[last].size += extra;
            adjusted_layers[last].min_size = adjusted_layers[last].size;
            need_second = true;
        }
    }
    let outcome = if need_second {
        let mut spec2 = spec.clone();
        spec2.layers = adjusted_layers;
        spec2.lanes = outcome1.lanes.clone();
        spec2.compact = false;
        place_grid_with_repair(graph, ti, Point::ZERO, &spec2)
    } else {
        outcome1
    };

    // Write band sizes back to the table description.
    if rows_n > 0 {
        for r in 0..rows_n {
            let (s, e) = row_ranges[r];
            let sum: f64 = outcome.layer_sizes[s..e].iter().sum();
            graph.tables[ti].rows[r].size = sum;
        }
    }
    if cols_n > 0 {
        for (c, band) in graph.tables[ti].columns.iter_mut().enumerate() {
            if c < outcome.lane_sizes.len() {
                band.size = outcome.lane_sizes[c];
            }
        }
    }
}

// ===========================================================================
// Route selected edges mode
// ===========================================================================

fn route_selected_edges(graph: &mut Graph, options: &LayoutOptions) {
    let cfg = RouteCfg::default();
    let selected_nodes: BTreeSet<usize> = options.selected_nodes.iter().copied().collect();
    let mut ids: BTreeSet<usize> = options
        .selected_edges
        .iter()
        .copied()
        .filter(|&ei| ei < graph.edges.len())
        .collect();
    for (ei, e) in graph.edges.iter().enumerate() {
        if selected_nodes.contains(&e.source) || selected_nodes.contains(&e.target) {
            ids.insert(ei);
        }
    }
    if options.selected_edges.is_empty() && selected_nodes.is_empty() {
        ids = (0..graph.edges.len()).collect();
    }
    let list: Vec<usize> = ids.into_iter().collect();
    route_edges_orthogonal(graph, &list, &cfg);
}

// ===========================================================================
// Integrate selected elements mode
// ===========================================================================

fn rect_conflicts(
    cand: &Rect,
    root: NodeId,
    fixed: &[(NodeId, Rect)],
    placed: &[(NodeId, Rect)],
    graph: &Graph,
) -> bool {
    for &(i, r) in fixed {
        if i == root || !graph.are_unrelated(root, i) {
            continue;
        }
        if cand.overlaps_with_tolerance(&r, 0.5) {
            return true;
        }
    }
    for &(_, r) in placed {
        if cand.overlaps_with_tolerance(&r, 0.5) {
            return true;
        }
    }
    false
}

fn integrate_selected(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let bpmn = &options.bpmn;
    let selected_nodes: BTreeSet<NodeId> = options
        .selected_nodes
        .iter()
        .copied()
        .filter(|&i| i < graph.nodes.len())
        .collect();
    let selected_edges: BTreeSet<EdgeId> = options
        .selected_edges
        .iter()
        .copied()
        .filter(|&i| i < graph.edges.len())
        .collect();
    if selected_nodes.is_empty() && selected_edges.is_empty() {
        return full_layout(graph, options, false);
    }
    let cfg = RouteCfg::default();
    if selected_nodes.is_empty() {
        // Selected edges plus any edge that has no explicit route yet (an
        // untouched edge with a valid existing route keeps it).
        let mut ids: BTreeSet<usize> = selected_edges.iter().copied().collect();
        for (ei, e) in graph.edges.iter().enumerate() {
            if e.route.len() < 2 {
                ids.insert(ei);
            }
        }
        let ids: Vec<usize> = ids.into_iter().collect();
        route_edges_orthogonal(graph, &ids, &cfg);
        return Ok(());
    }
    let nn = graph.nodes.len();
    // Movable set: selected nodes plus the complete subtree of selected groups.
    let mut movable: BTreeSet<NodeId> = BTreeSet::new();
    for &s in &selected_nodes {
        movable.insert(s);
        for d in graph.descendants(s) {
            movable.insert(d);
        }
    }
    let mut roots: Vec<NodeId> = selected_nodes
        .iter()
        .copied()
        .filter(|&s| {
            !graph
                .ancestors(s)
                .iter()
                .any(|a| selected_nodes.contains(a))
        })
        .collect();
    roots.sort_unstable();

    let fixed_rects: Vec<(NodeId, Rect)> = (0..nn)
        .filter(|i| !movable.contains(i))
        .map(|i| (i, graph.nodes[i].rect()))
        .collect();
    let drawing_bottom = fixed_rects
        .iter()
        .map(|(_, r)| r.bottom())
        .fold(f64::NEG_INFINITY, f64::max);
    let mut cursor_x = fixed_rects
        .iter()
        .map(|(_, r)| r.left())
        .fold(f64::INFINITY, f64::min);
    if !cursor_x.is_finite() {
        cursor_x = 0.0;
    }
    let gap = bpmn.minimum_node_distance.max(15.0);
    let original_centers: Vec<Point> = graph.nodes.iter().map(|n| n.center).collect();
    let mut placed: Vec<(NodeId, Rect)> = Vec::new();
    let mut moved: BTreeSet<NodeId> = BTreeSet::new();

    for &root in &roots {
        let has_children = !graph.direct_children(root).is_empty();
        let has_unselected_ancestor = graph.ancestors(root).iter().any(|a| !movable.contains(a));
        if has_children {
            if has_unselected_ancestor {
                continue;
            }
            let r = graph.nodes[root].rect();
            let target_left = cursor_x;
            let target_top = drawing_bottom + gap;
            let delta = Point::new(target_left - r.left(), target_top - r.top());
            graph.translate_subtree(root, delta);
            cursor_x += r.width + gap;
            moved.insert(root);
            for d in graph.descendants(root) {
                moved.insert(d);
            }
            continue;
        }
        if has_unselected_ancestor {
            // A selected leaf inside a fixed group can only move within the
            // group's current rectangle; keep it in place if that is not possible.
            let parent_group = graph
                .ancestors(root)
                .into_iter()
                .find(|a| !movable.contains(a));
            let w = graph.nodes[root].width;
            let h = graph.nodes[root].height;
            // Desired position from neighbours that are not movable.
            let mut sx = 0.0;
            let mut sy = 0.0;
            let mut cnt = 0usize;
            for e in &graph.edges {
                let other = if e.source == root {
                    Some(e.target)
                } else if e.target == root {
                    Some(e.source)
                } else {
                    None
                };
                let Some(other) = other else { continue };
                if other >= nn || other == root || movable.contains(&other) {
                    continue;
                }
                sx += graph.nodes[other].center.x;
                sy += graph.nodes[other].center.y;
                cnt += 1;
            }
            let desired = if cnt > 0 {
                Point::new(sx / cnt as f64, sy / cnt as f64)
            } else {
                original_centers[root]
            };
            let step_x = w + gap;
            let step_y = h + gap;
            let placeholder: Vec<(NodeId, Rect)> = Vec::new();
            let mut chosen: Option<Point> = None;
            'inner: for ring in 0..10i32 {
                let lim = ring;
                for dx in -lim..=lim {
                    for dy in -lim..=lim {
                        if dx.abs() != lim && dy.abs() != lim {
                            continue;
                        }
                        let c = Point::new(
                            desired.x + dx as f64 * step_x,
                            desired.y + dy as f64 * step_y,
                        );
                        let cand = Rect::from_center(c, w, h);
                        if let Some(pg) = parent_group {
                            if !graph.nodes[pg].rect().contains_rect(&cand) {
                                continue;
                            }
                        }
                        if rect_conflicts(&cand, root, &fixed_rects, &placeholder, graph) {
                            continue;
                        }
                        if rect_conflicts(&cand, root, &[], &placed, graph) {
                            continue;
                        }
                        chosen = Some(c);
                        break 'inner;
                    }
                }
            }
            if let Some(c) = chosen {
                graph.nodes[root].center = c;
                placed.push((root, Rect::from_center(c, w, h)));
                moved.insert(root);
            }
            continue;
        }

        // Top-level leaf: pick free space near its neighbours, else below.
        let w = graph.nodes[root].width;
        let h = graph.nodes[root].height;
        let mut sx = 0.0;
        let mut sy = 0.0;
        let mut cnt = 0usize;
        for e in &graph.edges {
            let other = if e.source == root {
                Some(e.target)
            } else if e.target == root {
                Some(e.source)
            } else {
                None
            };
            let Some(other) = other else { continue };
            if other >= nn || other == root || movable.contains(&other) {
                continue;
            }
            sx += graph.nodes[other].center.x;
            sy += graph.nodes[other].center.y;
            cnt += 1;
        }
        let desired = if cnt > 0 {
            Point::new(sx / cnt as f64, sy / cnt as f64)
        } else {
            original_centers[root]
        };
        let step_x = w + gap;
        let step_y = h + gap;
        let mut chosen: Option<Point> = None;
        'outer: for ring in 0..14i32 {
            let lim = ring;
            for dx in -lim..=lim {
                for dy in -lim..=lim {
                    if dx.abs() != lim && dy.abs() != lim {
                        continue;
                    }
                    let c = Point::new(
                        desired.x + dx as f64 * step_x,
                        desired.y + dy as f64 * step_y,
                    );
                    let cand = Rect::from_center(c, w, h);
                    if rect_conflicts(&cand, root, &fixed_rects, &placed, graph) {
                        continue;
                    }
                    chosen = Some(c);
                    break 'outer;
                }
            }
        }
        let c = match chosen {
            Some(c) => c,
            None => {
                let c = Point::new(cursor_x + w * 0.5, drawing_bottom + gap + h * 0.5);
                cursor_x += w + gap;
                c
            }
        };
        graph.nodes[root].center = c;
        placed.push((root, Rect::from_center(c, w, h)));
        moved.insert(root);
    }

    // Re-route selected edges and everything whose endpoint moved/was selected.
    let mut reroute: BTreeSet<usize> = selected_edges.clone();
    for (ei, e) in graph.edges.iter().enumerate() {
        if selected_nodes.contains(&e.source)
            || selected_nodes.contains(&e.target)
            || moved.contains(&e.source)
            || moved.contains(&e.target)
            || e.route.len() < 2
        {
            reroute.insert(ei);
        }
    }
    let ids: Vec<usize> = reroute.into_iter().collect();
    route_edges_orthogonal(graph, &ids, &cfg);
    Ok(())
}
