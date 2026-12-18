//! Flowchart layout.
//!
//! A hierarchical variant tailored to flowcharts.  It reuses the layered
//! engine in [`super::hierarchical`] and adds the flowchart-specific
//! behaviour:
//!
//! * **Decision detection** — a node is a decision if its `style` mentions a
//!   flowchart decision glyph (`com.raphit.flowchart.decision`, case
//!   insensitive) or, as a fallback, if it has two or more outgoing edges.
//! * **Branch classification** — the outgoing edges of a decision are matched
//!   (case-insensitively, trimmed) against `positive_branch_label` ("Yes") and
//!   `negative_branch_label` ("No").  Missing labels are filled in
//!   heuristically: the first unmatched outgoing edge is the positive branch,
//!   the second one the negative branch, any further one follows the positive
//!   direction.
//! * **Branch directions** — relative to the canonical top-to-bottom
//!   orientation:
//!   - `DirectionWithTheFlow`: the target goes one layer below, aligned under
//!     the decision (`align_hints`).
//!   - `DirectionFlatwise`: the target shares the decision's layer, placed
//!     immediately beside it (`same_layer` constraint + adjacency hint).
//!     The first flatwise branch goes to the right, the second to the left.
//!   - `DirectionLeftInFlow` → to the right side of the decision: "left in
//!     flow" means the left hand side when looking along the flow, which is
//!     screen-right for top-to-bottom flow.
//!   - `DirectionRightInFlow` → to the left side.
//!   - `DirectionUndefined`: no constraint (the layering decides).
//!   `allow_flatwise_edges == false` turns same-layer requests into with-flow
//!   branches.  If a same-layer constraint conflicts with the DAG (two flat
//!   constraints whose contraction would create a cycle), the engine drops
//!   that constraint and the target falls back to the next layer without
//!   error.
//! * **Continuation alignment** — degree-1 chains are aligned on the same
//!   in-layer index as their predecessor, reinforcing the vertical "spine" of
//!   the flowchart.
//! * **In-edge grouping** — `InEdgeGrouping::Optimized` groups the incoming
//!   edges of nodes with three or more incoming edges; `All` groups nodes
//!   with two or more; `None` disables grouping.  Grouped edges share one
//!   target port and one routing track (a bus-like fan-in).
//! * **Metrics** — `minimum_node_distance` maps to the horizontal node gap,
//!   `minimum_edge_distance` to the node/edge clearance and track separation,
//!   `minimum_pool_distance` plus `lane_insets` to the gap between layout
//!   components (the flat graph model has no swimlane/pool nodes, so these
//!   two options control the spacing between disconnected flowchart
//!   "pools").
//!
//! Orientation is handled by the dispatcher (`Flowchart` is
//! `honors_orientation`); this module always receives canonical top-to-bottom
//! coordinates and never reads `options.orientation` itself.

use super::hierarchical::{self, LayeredSettings, OrderSide};
use crate::errors::LayoutResult;
use crate::graph::Graph;
use crate::options::{Alignment, BranchDirection, InEdgeGrouping, LayoutOptions, RoutingStyle};

fn nonneg(value: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value.max(0.0)
    } else {
        fallback
    }
}

fn is_decision_style(style: &str) -> bool {
    let s = style.to_ascii_lowercase();
    s.contains("flowchart.decision")
        || s.contains("flowchart_decision")
        || s.ends_with(".decision")
        || s.ends_with("decision")
}

fn edge_matches_label(graph: &Graph, edge: usize, needle: &str) -> bool {
    let needle = needle.trim();
    if needle.is_empty() {
        return false;
    }
    graph.edges[edge]
        .labels
        .iter()
        .any(|l| l.text.trim().eq_ignore_ascii_case(needle))
}

fn is_flat_direction(dir: BranchDirection) -> bool {
    matches!(
        dir,
        BranchDirection::DirectionFlatwise
            | BranchDirection::DirectionLeftInFlow
            | BranchDirection::DirectionRightInFlow
    )
}

/// Apply the Flowchart layout.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let fc = &options.flowchart;
    let h = &options.hierarchical;

    let mut settings = LayeredSettings::from_options(options);
    // Flowchart is a purely orthogonal, top-to-bottom layout family.
    settings.routing = RoutingStyle::Orthogonal;
    settings.symmetric_placement = false;
    settings.layer_alignment = Alignment::Center;
    settings.consider_edge_direction = false;
    settings.node_gap = nonneg(fc.minimum_node_distance, 30.0).max(1.0);
    settings.min_edge_distance = nonneg(fc.minimum_edge_distance, 15.0).max(1.0);
    settings.edge_clearance = nonneg(fc.minimum_edge_distance, 15.0).max(1.0);
    // There are no swimlane/pool table nodes in the flat flowchart model;
    // `minimum_pool_distance` and `lane_insets` widen the gap between
    // independently laid out components (the "pools" of a disconnected
    // flowchart) so the intent of both options is still honoured.
    let pool_gap = nonneg(fc.minimum_pool_distance, 30.0) + nonneg(fc.lane_insets, 0.0);
    settings.component_spacing = settings.component_spacing.max(pool_gap);
    settings.min_first_segment_length = nonneg(h.min_first_segment_length, 15.0);
    settings.min_last_segment_length = nonneg(h.min_last_segment_length, 15.0);
    settings.min_edge_length = nonneg(h.min_edge_length, 20.0);
    settings.edge_labeling = h.edge_labeling;
    settings.consider_node_labels = h.consider_node_labels;
    settings.from_sketch = h.from_sketch || h.incremental;
    settings.incremental = h.incremental;
    settings.selected_only = h.selected_only;

    // Outgoing grouping only when explicitly requested through the shared
    // hierarchical options; incoming grouping follows InEdgeGrouping.
    settings.out_group_min = if h.automatic_bus_routing {
        Some(3)
    } else if h.automatic_edge_grouping {
        Some(2)
    } else {
        None
    };
    let mut in_min = match fc.in_edge_grouping {
        InEdgeGrouping::All => Some(2usize),
        InEdgeGrouping::Optimized => Some(3usize),
        InEdgeGrouping::None => None,
    };
    if h.automatic_edge_grouping {
        in_min = Some(in_min.map_or(2, |v| v.min(2)));
    }
    if h.automatic_bus_routing {
        in_min = Some(in_min.map_or(3, |v| v.min(3)));
    }
    settings.in_group_min = in_min;

    // ---- graph structure ---------------------------------------------------
    let mut out_edges: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut in_edges: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (e, ed) in graph.edges.iter().enumerate() {
        if ed.source < n && ed.target < n {
            out_edges[ed.source].push(e);
            in_edges[ed.target].push(e);
        }
    }
    let mut is_decision = vec![false; n];
    for i in 0..n {
        let style_hit = graph.nodes[i]
            .style
            .as_deref()
            .map(is_decision_style)
            .unwrap_or(false);
        is_decision[i] = style_hit || out_edges[i].len() >= 2;
    }

    let pos_label = fc.positive_branch_label.as_str();
    let neg_label = fc.negative_branch_label.as_str();

    let mut same_layer: Vec<(usize, usize)> = Vec::new();
    let mut adjacency_hints: Vec<(usize, usize, OrderSide)> = Vec::new();
    let mut branch_align: Vec<(usize, usize)> = Vec::new();
    let mut seen_pairs: std::collections::BTreeSet<(usize, usize)> =
        std::collections::BTreeSet::new();

    for d in 0..n {
        if !is_decision[d] {
            continue;
        }
        let outs = &out_edges[d];
        if outs.len() < 2 {
            continue;
        }
        // 1 = positive branch, -1 = negative branch, 0 = unclassified.
        let mut role: Vec<i8> = vec![0; outs.len()];
        for (k, &e) in outs.iter().enumerate() {
            if edge_matches_label(graph, e, pos_label) {
                role[k] = 1;
            } else if edge_matches_label(graph, e, neg_label) {
                role[k] = -1;
            }
        }
        if !role.iter().any(|&r| r == 1) {
            if let Some(slot) = role.iter_mut().find(|r| **r == 0) {
                *slot = 1;
            }
        }
        if !role.iter().any(|&r| r == -1) {
            if let Some(slot) = role.iter_mut().find(|r| **r == 0) {
                *slot = -1;
            }
        }
        for r in role.iter_mut() {
            if *r == 0 {
                *r = 1;
            }
        }

        let mut used_right = false;
        let mut used_left = false;
        for (k, &e) in outs.iter().enumerate() {
            let target = graph.edges[e].target;
            if target == d {
                continue; // self-loops are not branch targets
            }
            let dir = if role[k] == 1 {
                fc.positive_branch_direction
            } else {
                fc.negative_branch_direction
            };
            if is_flat_direction(dir) && fc.allow_flatwise_edges {
                let side = match dir {
                    BranchDirection::DirectionLeftInFlow => OrderSide::Right,
                    BranchDirection::DirectionRightInFlow => OrderSide::Left,
                    _ => {
                        // Flexible flat side: first flat branch to the right,
                        // second to the left, further ones alternate back.
                        if !used_right {
                            OrderSide::Right
                        } else if !used_left {
                            OrderSide::Left
                        } else {
                            OrderSide::Right
                        }
                    }
                };
                match side {
                    OrderSide::Left => used_left = true,
                    OrderSide::Right => used_right = true,
                }
                let key = if d < target { (d, target) } else { (target, d) };
                if seen_pairs.insert(key) {
                    same_layer.push((d, target));
                }
                adjacency_hints.push((d, target, side));
            } else if dir == BranchDirection::DirectionUndefined {
                // Unspecified: let the layering decide.
            } else {
                // With-the-flow branch (also the fallback for flatwise
                // requests when allow_flatwise_edges is off).
                branch_align.push((d, target));
            }
        }
    }

    // Degree-1 continuations align with their predecessor.  Branch hints are
    // appended afterwards so they take precedence when the same target is
    // mentioned twice.
    let mut align_hints: Vec<(usize, usize)> = Vec::new();
    for e in 0..graph.edges.len() {
        let ed = &graph.edges[e];
        if ed.source >= n || ed.target >= n || ed.source == ed.target {
            continue;
        }
        if out_edges[ed.source].len() == 1 && in_edges[ed.target].len() == 1 {
            align_hints.push((ed.source, ed.target));
        }
    }
    align_hints.extend(branch_align);

    settings.same_layer = same_layer;
    settings.adjacency_hints = adjacency_hints;
    settings.align_hints = align_hints;

    hierarchical::layout_layered(graph, options, &settings)
}
