//! Straight-line edge router.
//!
//! Each processed non-self-loop edge becomes a two-point route clipped to the
//! source and target node borders (`clip_segment_to_rects` of the node centre
//! line).  Existing bends are discarded.  Self-loops become a small loop so
//! that the result still has two distinct border endpoints.

use crate::errors::LayoutResult;
use crate::graph::Graph;
use crate::options::LayoutOptions;

use super::common::{
    clipped_straight_route, obstacles_for_edge, orthogonal_self_loop, place_edge_labels,
    scope_edges, self_loop_slot, Distances,
};

pub fn route_straight_line(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    for &ei in &processed {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        let route: Vec<crate::geometry::Point> = if e.source == e.target {
            let Some(node) = graph.nodes.get(e.source) else {
                continue;
            };
            let obs = obstacles_for_edge(graph, ei, &d, d.use_labels);
            orthogonal_self_loop(
                node.rect(),
                self_loop_slot(graph, ei),
                d.node_clearance,
                d.edge_clearance.max(8.0),
                &obs,
            )
        } else if e.source < graph.nodes.len() && e.target < graph.nodes.len() {
            match clipped_straight_route(graph, ei) {
                Some(mut r) => {
                    if r.len() < 2 {
                        r = vec![graph.nodes[e.source].center, graph.nodes[e.target].center];
                    }
                    r
                }
                None => continue,
            }
        } else {
            continue;
        };
        if route.len() >= 2 && route.iter().all(|p| p.is_finite()) {
            if let Some(edge) = graph.edges.get_mut(ei) {
                edge.route = route;
            }
        }
    }
    place_edge_labels(graph, &processed, options);
    Ok(())
}
