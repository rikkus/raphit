//! Integration tests for the hierarchical layout family:
//! `Hierarchical`, `Flowchart` and `SBGN`.
//!
//! Tests are deliberately property based: layer ordering, spacing, route
//! validity, containment, determinism and option sensitivity — never exact
//! pixel coordinates.

use std::collections::BTreeSet;
use std::path::PathBuf;
use std::time::Instant;

use raphit::geometry::{distance_point_to_polyline, Point, Rect};
use raphit::graphml::read_graphml;
use raphit::validation::*;
use raphit::*;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn default_options() -> LayoutOptions {
    LayoutOptions::default()
}

fn assert_structurally_clean(g: &Graph, label: &str) {
    let issues = structural_issues(g, 0.75);
    assert!(issues.is_empty(), "{label}: structural issues: {issues:#?}");
    assert!(
        invalid_node_geometry(g).is_empty(),
        "{label}: invalid node geometry"
    );
    assert!(
        g.nodes.iter().all(|n| n.center.is_finite()),
        "{label}: non-finite centre"
    );
}

fn assert_all_routed(g: &Graph, label: &str) {
    for (e, edge) in g.edges.iter().enumerate() {
        assert!(
            edge.route.len() >= 2,
            "{label}: edge {e} has no explicit route"
        );
        assert!(
            edge.route.iter().all(|p| p.is_finite()),
            "{label}: edge {e} route has non-finite points"
        );
    }
}

fn assert_routes_valid(g: &Graph, label: &str) {
    let ep = route_endpoint_issues(g, 1.0, false);
    assert!(ep.is_empty(), "{label}: route endpoint issues {ep:?}");
    let crossings = route_node_crossings(g, 0.5);
    assert!(
        crossings.is_empty(),
        "{label}: route/node crossings {crossings:?}"
    );
}

fn assert_orthogonal_routes(g: &Graph, label: &str) {
    let audit = audit_orthogonal(g, 0.75);
    assert!(
        audit.non_orthogonal_edges.is_empty(),
        "{label}: non-orthogonal edges {:?}",
        audit.non_orthogonal_edges
    );
    assert!(
        audit.route_endpoint_issues.is_empty(),
        "{label}: endpoint issues {:?}",
        audit.route_endpoint_issues
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "{label}: route/node crossings {:?}",
        audit.route_node_crossings
    );
    assert_eq!(
        audit.explicit_route_edges,
        g.edges.len(),
        "{label}: not all edges have explicit routes"
    );
}

/// Layer ranks derived from the y coordinate of the node centres.  Valid for
/// the default `Center` layer alignment (all nodes in a layer share one y).
fn y_ranks(g: &Graph) -> Vec<usize> {
    let mut ys: Vec<f64> = g.nodes.iter().map(|n| n.center.y).collect();
    ys.sort_by(|a, b| a.total_cmp(b));
    let mut uniq: Vec<f64> = Vec::new();
    for y in ys {
        if uniq.last().is_none_or(|&u| (y - u).abs() > 1e-3) {
            uniq.push(y);
        }
    }
    g.nodes
        .iter()
        .map(|n| {
            uniq.iter()
                .position(|&u| (u - n.center.y).abs() <= 1e-3)
                .expect("y rank")
        })
        .collect()
}

fn route_is_orthogonal(route: &[Point], tol: f64) -> bool {
    route
        .windows(2)
        .all(|w| (w[1].x - w[0].x).abs() <= tol || (w[1].y - w[0].y).abs() <= tol)
}

fn route_is_octilinear(route: &[Point]) -> bool {
    route.windows(2).all(|w| {
        let dx = (w[1].x - w[0].x).abs();
        let dy = (w[1].y - w[0].y).abs();
        let tol = 1e-6 * (1.0 + dx + dy);
        dx <= tol || dy <= tol || (dx - dy).abs() <= tol
    })
}

fn sample_path(rel: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../testdata/graphml")
        .join(rel)
}

// ---------------------------------------------------------------------------
// Hierarchical: basic layered structure
// ---------------------------------------------------------------------------

fn layered_dag() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::new("a", Point::ZERO, 100.0, 40.0));
    let b = g.add_node(Node::new("b", Point::ZERO, 140.0, 50.0));
    let c = g.add_node(Node::new("c", Point::ZERO, 60.0, 30.0));
    let d = g.add_node(Node::new("d", Point::ZERO, 80.0, 40.0));
    let e = g.add_node(Node::new("e", Point::ZERO, 120.0, 60.0));
    let f = g.add_node(Node::new("f", Point::ZERO, 40.0, 40.0));
    for (s, t) in [(a, b), (a, c), (b, d), (c, d), (d, e), (b, e), (e, f)] {
        g.add_edge(s, t);
    }
    g
}

#[test]
fn hierarchical_dag_orders_layers_and_routes_cleanly() {
    let mut g = layered_dag();
    apply_layout(&mut g, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&g, "hierarchical DAG");
    assert_all_routed(&g, "hierarchical DAG");
    assert_orthogonal_routes(&g, "hierarchical DAG");

    let ranks = y_ranks(&g);
    assert_eq!(ranks[0], 0, "a is the only source layer");
    assert_eq!(ranks[1], 1, "b");
    assert_eq!(ranks[2], 1, "c");
    assert_eq!(ranks[3], 2, "d");
    assert_eq!(ranks[4], 3, "e");
    assert_eq!(ranks[5], 4, "f");
    for e in &g.edges {
        assert!(
            ranks[e.target] > ranks[e.source],
            "every edge of an acyclic graph must point to a lower layer"
        );
        let s = &g.nodes[e.source];
        let t = &g.nodes[e.target];
        assert!(t.center.y > s.center.y, "edge must flow downwards");
    }
    // Layered nodes are centred in their layer: a is centred over b and c.
    let layer1_mid = (g.nodes[1].center.x + g.nodes[2].center.x) * 0.5;
    assert!(
        (layer1_mid - g.nodes[0].center.x).abs() < 25.0,
        "symmetric diamond should keep the centre aligned (a={}, mid={})",
        g.nodes[0].center.x,
        layer1_mid
    );
}

#[test]
fn hierarchical_respects_node_and_layer_distances() {
    let mut g = layered_dag();
    let mut o = default_options();
    o.node_distance = 55.0;
    o.layer_distance = 90.0;
    o.edge_distance = 20.0;
    o.hierarchical.min_edge_length = 20.0;
    o.hierarchical.min_first_segment_length = 15.0;
    o.hierarchical.min_last_segment_length = 15.0;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "distances");
    assert_orthogonal_routes(&g, "distances");

    let ranks = y_ranks(&g);
    for i in 0..g.nodes.len() {
        for j in (i + 1)..g.nodes.len() {
            if ranks[i] == ranks[j] {
                let a = g.nodes[i].rect();
                let b = g.nodes[j].rect();
                let gap = if a.right() <= b.left() {
                    b.left() - a.right()
                } else if b.right() <= a.left() {
                    a.left() - b.right()
                } else {
                    f64::NEG_INFINITY
                };
                assert!(
                    gap >= 55.0 - 0.75,
                    "same-layer nodes {i},{j} too close: gap {gap}"
                );
            } else {
                let (upper, lower) = if ranks[i] < ranks[j] { (i, j) } else { (j, i) };
                let gap = g.nodes[lower].rect().top() - g.nodes[upper].rect().bottom();
                if ranks[lower] == ranks[upper] + 1 {
                    assert!(
                        gap >= 90.0 - 0.75,
                        "adjacent layers {upper}->{lower} too close: {gap}"
                    );
                }
            }
        }
    }
}

#[test]
fn hierarchical_layer_alignment_variants() {
    for alignment in [Alignment::Top, Alignment::Center, Alignment::Bottom] {
        let mut g = layered_dag();
        let mut o = default_options();
        o.hierarchical.layer_alignment = alignment;
        apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
        assert_structurally_clean(&g, &format!("alignment {alignment:?}"));
        assert_orthogonal_routes(&g, &format!("alignment {alignment:?}"));

        // Group nodes into layers by an order-preserving y sort.
        let mut order: Vec<usize> = (0..g.nodes.len()).collect();
        order.sort_by(|&a, &b| g.nodes[a].center.y.total_cmp(&g.nodes[b].center.y));
        let mut start = 0usize;
        while start < order.len() {
            let mut end = start + 1;
            let anchor = |i: usize| match alignment {
                Alignment::Top => g.nodes[i].rect().top(),
                Alignment::Center => g.nodes[i].center.y,
                Alignment::Bottom => g.nodes[i].rect().bottom(),
            };
            let base = anchor(order[start]);
            while end < order.len() && (anchor(order[end]) - base).abs() < 1e-6 {
                end += 1;
            }
            for &i in &order[start..end] {
                assert!(
                    (anchor(i) - base).abs() < 1e-6,
                    "alignment {alignment:?}: layer anchors differ: {} vs {base}",
                    anchor(i)
                );
            }
            start = end;
        }
    }
}

#[test]
fn hierarchical_orientation_variants() {
    for orientation in Orientation::ALL {
        let mut g = layered_dag();
        let mut o = default_options();
        o.orientation = orientation;
        apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
        assert_structurally_clean(&g, &format!("orientation {orientation:?}"));
        assert_all_routed(&g, &format!("orientation {orientation:?}"));
        assert_orthogonal_routes(&g, &format!("orientation {orientation:?}"));
        let violations = flow_violations(&g, orientation, 0.75);
        assert!(
            violations.is_empty(),
            "orientation {orientation:?}: flow violations {violations:?}"
        );
        // Explicit axis check for the horizontal orientations.
        for e in &g.edges {
            let s = &g.nodes[e.source];
            let t = &g.nodes[e.target];
            match orientation {
                Orientation::LeftToRight => assert!(t.center.x > s.center.x),
                Orientation::RightToLeft => assert!(t.center.x < s.center.x),
                Orientation::TopToBottom => assert!(t.center.y > s.center.y),
                Orientation::BottomToTop => assert!(t.center.y < s.center.y),
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Hierarchical: cycles, self loops, parallel edges, degenerate graphs
// ---------------------------------------------------------------------------

fn cyclic_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::new("a", Point::ZERO, 80.0, 40.0));
    let b = g.add_node(Node::new("b", Point::ZERO, 100.0, 44.0));
    let c = g.add_node(Node::new("c", Point::ZERO, 70.0, 36.0));
    let d = g.add_node(Node::new("d", Point::ZERO, 90.0, 40.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    g.add_edge(c, a); // cycle
    g.add_edge(c, d);
    g.add_edge(d, b); // second feedback edge
    g
}

#[test]
fn hierarchical_cycles_are_broken_and_back_edges_route_around_the_side() {
    let mut g = cyclic_graph();
    apply_layout(&mut g, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&g, "cyclic");
    assert_all_routed(&g, "cyclic");
    assert_orthogonal_routes(&g, "cyclic");

    // At least one edge is a back edge and must be routed outside the node
    // bounding box (around the side), never through the layers.
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for n in &g.nodes {
        min_x = min_x.min(n.rect().left());
        max_x = max_x.max(n.rect().right());
        min_y = min_y.min(n.rect().top());
        max_y = max_y.max(n.rect().bottom());
    }
    let mut outside = false;
    for e in &g.edges {
        let is_back = g.nodes[e.target].center.y <= g.nodes[e.source].center.y;
        if is_back {
            for p in &e.route {
                if p.x < min_x - 1.0 || p.x > max_x + 1.0 || p.y < min_y - 1.0 || p.y > max_y + 1.0
                {
                    outside = true;
                }
            }
        }
    }
    assert!(outside, "back edges should be routed around the outside");
    assert!(
        g.edges
            .iter()
            .any(|e| g.nodes[e.target].center.y <= g.nodes[e.source].center.y),
        "cycle removal should leave at least one upward edge"
    );
}

#[test]
fn hierarchical_self_loops_parallel_edges_and_multiedges() {
    let mut g = Graph::new();
    let a = g.add_node(Node::new("a", Point::ZERO, 90.0, 40.0));
    let b = g.add_node(Node::new("b", Point::ZERO, 80.0, 40.0));
    let c = g.add_node(Node::new("c", Point::ZERO, 70.0, 40.0));
    g.add_edge(a, a); // self loop
    g.add_edge(a, b); // parallel pair
    g.add_edge(a, b);
    g.add_edge(b, c);
    g.add_edge(c, c); // self loop on a sink
    g.add_edge(b, b); // self loop on an internal node
    apply_layout(&mut g, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&g, "loops & parallel");
    assert_all_routed(&g, "loops & parallel");
    assert_orthogonal_routes(&g, "loops & parallel");

    // Self-loop routes: at least 4 points, both ends on the node border.
    for (e, edge) in g.edges.iter().enumerate() {
        if edge.source != edge.target {
            continue;
        }
        assert!(
            edge.route.len() >= 4,
            "self-loop {e} should have a loop shape"
        );
        let r = g.nodes[edge.source].rect();
        let first = edge.route[0];
        let last = *edge.route.last().unwrap();
        let on_border = |p: Point| {
            let on_vertical = (p.x - r.left()).abs() < 1e-6 || (p.x - r.right()).abs() < 1e-6;
            let on_horizontal = (p.y - r.top()).abs() < 1e-6 || (p.y - r.bottom()).abs() < 1e-6;
            (on_vertical && p.y >= r.top() - 1e-6 && p.y <= r.bottom() + 1e-6)
                || (on_horizontal && p.x >= r.left() - 1e-6 && p.x <= r.right() + 1e-6)
        };
        assert!(
            on_border(first) && on_border(last),
            "self-loop {e} endpoints on border"
        );
    }

    // The two parallel a->b edges must be separated, not identical routes.
    let parallel: Vec<usize> = (0..g.edges.len())
        .filter(|&e| g.edges[e].source == 0 && g.edges[e].target == 1)
        .collect();
    assert_eq!(parallel.len(), 2);
    let r0 = &g.edges[parallel[0]].route;
    let r1 = &g.edges[parallel[1]].route;
    assert_ne!(r0, r1, "parallel edges should take distinct routes");
}

#[test]
fn hierarchical_empty_singleton_and_two_node_graphs() {
    // empty
    let mut empty = Graph::new();
    apply_layout(&mut empty, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert!(empty.nodes.is_empty());

    // singleton, no edges
    let mut singleton = Graph::new();
    singleton.add_node(Node::new("only", Point::new(5.0, 7.0), 63.0, 27.0));
    apply_layout(&mut singleton, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&singleton, "singleton");
    assert!(singleton.nodes[0].center.is_finite());

    // singleton with a self loop
    let mut one_loop = Graph::new();
    let n = one_loop.add_node(Node::new("only", Point::ZERO, 80.0, 40.0));
    one_loop.add_edge(n, n);
    apply_layout(&mut one_loop, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&one_loop, "singleton self-loop");
    assert_all_routed(&one_loop, "singleton self-loop");
    assert_orthogonal_routes(&one_loop, "singleton self-loop");

    // two nodes, one edge
    let mut pair = Graph::new();
    let a = pair.add_node(Node::new("a", Point::ZERO, 80.0, 40.0));
    let b = pair.add_node(Node::new("b", Point::ZERO, 60.0, 50.0));
    pair.add_edge(a, b);
    apply_layout(&mut pair, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&pair, "pair");
    assert_orthogonal_routes(&pair, "pair");
    assert!(pair.nodes[b].center.y > pair.nodes[a].center.y);

    // two disconnected nodes
    let mut iso = Graph::new();
    iso.add_node(Node::at("x", 0.0, 0.0));
    iso.add_node(Node::at("y", 0.0, 0.0));
    apply_layout(&mut iso, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_structurally_clean(&iso, "two isolated nodes");
    assert_eq!(node_overlaps(&iso, 0.0).len(), 0);
}

// ---------------------------------------------------------------------------
// Hierarchical: layer assignment policies
// ---------------------------------------------------------------------------

fn optimal_prefers_shorter_edges_graph() -> Graph {
    // a -> b, b -> c0..c2; each c is also the end of a 4-edge chain starting
    // at its own source.  Longest path puts b at layer 1; minimising the sum
    // of edge lengths pushes b down to layer 3, next to the c's.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    g.add_edge(a, b);
    for k in 0..3 {
        let p = g.add_node(Node::at(format!("p{k}"), 0.0, 0.0));
        let q = g.add_node(Node::at(format!("q{k}"), 0.0, 0.0));
        let r = g.add_node(Node::at(format!("r{k}"), 0.0, 0.0));
        let s = g.add_node(Node::at(format!("s{k}"), 0.0, 0.0));
        let c = g.add_node(Node::at(format!("c{k}"), 0.0, 0.0));
        g.add_edge(p, q);
        g.add_edge(q, r);
        g.add_edge(r, s);
        g.add_edge(s, c);
        g.add_edge(b, c);
    }
    g
}

fn total_vertical_edge_length(g: &Graph) -> f64 {
    g.edges
        .iter()
        .map(|e| (g.nodes[e.target].center.y - g.nodes[e.source].center.y).abs())
        .sum()
}

#[test]
fn hierarchical_layer_assignment_variants_and_optimal_ranking() {
    let base = optimal_prefers_shorter_edges_graph();

    let mut topmost = base.clone();
    let mut o_top = default_options();
    o_top.hierarchical.layer_assignment = LayerAssignment::Topmost;
    apply_layout(&mut topmost, LayoutKind::Hierarchical, &o_top).unwrap();
    assert_structurally_clean(&topmost, "topmost");
    assert_orthogonal_routes(&topmost, "topmost");

    let mut optimal = base.clone();
    let mut o_opt = default_options();
    o_opt.hierarchical.layer_assignment = LayerAssignment::Optimal;
    apply_layout(&mut optimal, LayoutKind::Hierarchical, &o_opt).unwrap();
    assert_structurally_clean(&optimal, "optimal");
    assert_orthogonal_routes(&optimal, "optimal");

    let top_span = total_vertical_edge_length(&topmost);
    let opt_span = total_vertical_edge_length(&optimal);
    assert!(
        opt_span < top_span - 1.0,
        "optimal ranking should shorten the total edge length: optimal={opt_span}, topmost={top_span}"
    );
    // Optimal keeps every edge downward.
    let ranks = y_ranks(&optimal);
    for e in &optimal.edges {
        assert!(
            ranks[e.target] > ranks[e.source],
            "optimal must stay feasible"
        );
    }

    // TightTree, Bfs and FromSketch must all produce valid drawings too.
    for policy in [
        LayerAssignment::TightTree,
        LayerAssignment::Bfs,
        LayerAssignment::FromSketch,
    ] {
        let mut g = base.clone();
        let mut o = default_options();
        o.hierarchical.layer_assignment = policy;
        apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
        assert_structurally_clean(&g, &format!("policy {policy:?}"));
        assert_orthogonal_routes(&g, &format!("policy {policy:?}"));
    }
}

#[test]
fn hierarchical_bfs_layering_can_put_connected_nodes_on_the_same_layer() {
    // a -> b, a -> c, b -> c.  Undirected BFS distance: a=0, b=1, c=1, so the
    // b -> c edge is a valid flatwise edge; Topmost would put c below b.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    g.add_edge(a, b);
    g.add_edge(a, c);
    g.add_edge(b, c);

    let mut top = g.clone();
    let mut o_top = default_options();
    o_top.hierarchical.layer_assignment = LayerAssignment::Topmost;
    apply_layout(&mut top, LayoutKind::Hierarchical, &o_top).unwrap();
    assert!(top.nodes[c].center.y > top.nodes[b].center.y + 1.0);
    assert_orthogonal_routes(&top, "topmost flat case");

    let mut bfs = g.clone();
    let mut o_bfs = default_options();
    o_bfs.hierarchical.layer_assignment = LayerAssignment::Bfs;
    apply_layout(&mut bfs, LayoutKind::Hierarchical, &o_bfs).unwrap();
    assert_structurally_clean(&bfs, "bfs flat");
    assert_orthogonal_routes(&bfs, "bfs flat");
    assert!(
        (bfs.nodes[b].center.y - bfs.nodes[c].center.y).abs() < 1e-6,
        "BFS should place b and c on the same layer"
    );
    assert!(bfs.nodes[a].center.y < bfs.nodes[b].center.y);
    // The flat b -> c edge must be a horizontal straight segment.
    let flat_idx = bfs
        .edges
        .iter()
        .position(|e| e.source == b && e.target == c)
        .unwrap();
    let flat = &bfs.edges[flat_idx].route;
    assert!(
        flat.windows(2).all(|w| (w[1].y - w[0].y).abs() < 1e-6),
        "flat edge should be horizontal: {flat:?}"
    );
    assert!(
        bfs.nodes[b].center.x < bfs.nodes[c].center.x,
        "flat target is ordered next to its source"
    );
}

#[test]
fn hierarchical_from_sketch_uses_initial_coordinates_for_layers_and_order() {
    // d is the lowest-index node but sits to the right; a is to the left.
    // Both are at y = 0 and must share the top layer.
    let mut g = Graph::new();
    let d = g.add_node(Node::at("d", 200.0, 0.0));
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 100.0));
    let c = g.add_node(Node::at("c", 0.0, 200.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    g.add_edge(d, c);

    let mut o = default_options();
    o.hierarchical.from_sketch = true;
    o.hierarchical.layout_components_separately = false;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "from sketch");
    assert_orthogonal_routes(&g, "from sketch");

    let ranks = y_ranks(&g);
    assert_eq!(
        ranks[d], ranks[a],
        "nodes at the same sketch y share a layer"
    );
    assert!(ranks[b] > ranks[a]);
    assert!(ranks[c] > ranks[b]);
    assert!(
        g.nodes[a].center.x < g.nodes[d].center.x,
        "sketch x order: a (x=0) must be left of d (x=200)"
    );
}

// ---------------------------------------------------------------------------
// Hierarchical: incremental / selected
// ---------------------------------------------------------------------------

#[test]
fn hierarchical_incremental_integrates_a_selected_node_and_keeps_the_rest_stable() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    let d = g.add_node(Node::at("d", 0.0, 0.0));
    let e = g.add_node(Node::at("e", 0.0, 0.0));
    g.add_edge(a, b);
    g.add_edge(a, c);
    g.add_edge(b, d);
    g.add_edge(c, d);
    g.add_edge(d, e);

    let mut o = default_options();
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    let before: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();

    // Add a new selected node downstream of d.
    let f = g.add_node(Node::at("f", 0.0, 0.0));
    g.add_edge(d, f);
    o.selected_nodes = vec![f];
    o.hierarchical.incremental = true;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();

    assert_structurally_clean(&g, "incremental");
    assert_all_routed(&g, "incremental");
    assert_orthogonal_routes(&g, "incremental");

    // Unselected nodes stay roughly where they were (their relative order and
    // positions are preserved with a small adjustment at most).
    let mut max_move = 0.0f64;
    for i in 0..before.len() {
        max_move = max_move.max(before[i].distance(g.nodes[i].center));
    }
    assert!(
        max_move < 80.0,
        "unselected nodes moved too much in incremental mode: {max_move}"
    );
    // The centroid of the unselected nodes is preserved.
    let mut old_c = Point::ZERO;
    let mut new_c = Point::ZERO;
    for i in 0..before.len() {
        old_c += before[i];
        new_c += g.nodes[i].center;
    }
    old_c = old_c / before.len() as f64;
    new_c = new_c / before.len() as f64;
    assert!(
        old_c.distance(new_c) < 1e-6,
        "unselected centroid should be stable: {old_c:?} vs {new_c:?}"
    );
    // The new node is integrated below d, on the same layer as e.
    assert!(g.nodes[f].center.y > g.nodes[d].center.y + 1.0);
    assert!(
        (g.nodes[f].center.y - g.nodes[e].center.y).abs() < 1e-6,
        "new node should land on the layer after d, together with e"
    );
    assert!(g.nodes[f].center.y > g.nodes[a].center.y);
}

#[test]
fn hierarchical_selected_only_keeps_unselected_nodes_stable() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    let d = g.add_node(Node::at("d", 0.0, 0.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    g.add_edge(c, d);
    let mut o = default_options();
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    let before: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    o.selected_nodes = vec![3];
    o.hierarchical.selected_only = true;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "selected_only");
    let mut max_move = 0.0f64;
    for i in 0..3 {
        max_move = max_move.max(before[i].distance(g.nodes[i].center));
    }
    assert!(max_move < 80.0, "unselected nodes moved {max_move}");
}

// ---------------------------------------------------------------------------
// Hierarchical: routing styles, grid, labels, grouping, symmetry
// ---------------------------------------------------------------------------

fn branch_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::new("a", Point::ZERO, 90.0, 40.0));
    let b = g.add_node(Node::new("b", Point::ZERO, 100.0, 40.0));
    let c = g.add_node(Node::new("c", Point::ZERO, 70.0, 40.0));
    let d = g.add_node(Node::new("d", Point::ZERO, 110.0, 40.0));
    let e = g.add_node(Node::new("e", Point::ZERO, 80.0, 40.0));
    g.add_edge(a, b);
    g.add_edge(a, c);
    g.add_edge(b, d);
    g.add_edge(c, d);
    g.add_edge(d, e);
    g.add_edge(a, e);
    g
}

#[test]
fn hierarchical_routing_styles_are_valid_and_distinct() {
    // Orthogonal: audit clean.
    let mut orth = branch_graph();
    apply_layout(&mut orth, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_orthogonal_routes(&orth, "orthogonal style");

    // Polyline: valid routes, at least one non-orthogonal segment.
    let mut poly = branch_graph();
    let mut o = default_options();
    o.hierarchical.routing = RoutingStyle::Polyline;
    apply_layout(&mut poly, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&poly, "polyline");
    assert_all_routed(&poly, "polyline");
    assert_routes_valid(&poly, "polyline");
    assert!(
        poly.edges
            .iter()
            .any(|e| !route_is_orthogonal(&e.route, 0.5)),
        "polyline routing should contain diagonal segments"
    );

    // Octilinear: every segment is axis-aligned or at 45 degrees.
    let mut octi = branch_graph();
    let mut o = default_options();
    o.hierarchical.routing = RoutingStyle::Octilinear;
    apply_layout(&mut octi, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&octi, "octilinear");
    assert_all_routed(&octi, "octilinear");
    assert_routes_valid(&octi, "octilinear");
    for (e, edge) in octi.edges.iter().enumerate() {
        assert!(
            route_is_octilinear(&edge.route),
            "octilinear edge {e} has a non-octilinear segment: {:?}",
            edge.route
        );
    }
    assert!(
        octi.edges
            .iter()
            .any(|e| !route_is_orthogonal(&e.route, 0.5)),
        "octilinear routing should include at least one 45 degree segment"
    );

    // Curved: valid, some curved (non-orthogonal) sampled route.
    let mut curved = branch_graph();
    let mut o = default_options();
    o.hierarchical.routing = RoutingStyle::Curved;
    apply_layout(&mut curved, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&curved, "curved");
    assert_all_routed(&curved, "curved");
    assert_routes_valid(&curved, "curved");
    assert!(
        curved
            .edges
            .iter()
            .any(|e| !route_is_orthogonal(&e.route, 0.5)),
        "curved routing should produce rounded (non-orthogonal) segments"
    );

    // Straight: still gets explicit, border-clipped routes.  (A straight line
    // between arbitrary nodes cannot avoid unrelated nodes by construction, so
    // only structural validity and border endpoints are required here.)
    let mut straight = branch_graph();
    let mut o = default_options();
    o.hierarchical.routing = RoutingStyle::Straight;
    apply_layout(&mut straight, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&straight, "straight");
    assert_all_routed(&straight, "straight");
    assert!(
        route_endpoint_issues(&straight, 1.0, false).is_empty(),
        "straight routes must end on the node borders"
    );
}

#[test]
fn hierarchical_grid_snaps_node_centres() {
    let mut g = layered_dag();
    let mut o = default_options();
    o.hierarchical.grid = true;
    o.hierarchical.grid_spacing = 20.0;
    o.hierarchical.layer_alignment = Alignment::Center;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "grid");
    assert_orthogonal_routes(&g, "grid");
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(
            (n.center.x / 20.0 - (n.center.x / 20.0).round()).abs() < 1e-6,
            "node {i} x {} is not a grid multiple",
            n.center.x
        );
        assert!(
            (n.center.y / 20.0 - (n.center.y / 20.0).round()).abs() < 1e-6,
            "node {i} y {} is not a grid multiple",
            n.center.y
        );
    }
}

#[test]
fn hierarchical_edge_labeling_places_labels_on_routes() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    g.add_edge(a, b);
    let e = g.add_edge(b, c);
    g.edges[e].labels.push(EdgeLabel::new("yes", 30.0, 16.0));
    g.edges[e]
        .labels
        .push(EdgeLabel::new("maybe", 40.0, 18.0).with_ratio(0.25));

    let mut o = default_options();
    o.hierarchical.edge_labeling = true;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "edge labeling");
    assert_orthogonal_routes(&g, "edge labeling");
    for label in &g.edges[e].labels {
        let pos = label
            .position
            .expect("edge labeling must set label positions");
        assert!(pos.is_finite());
        let d = distance_point_to_polyline(pos, &g.edges[e].route);
        assert!(
            d < 40.0,
            "label should sit close to its route, distance {d}"
        );
    }
}

#[test]
fn hierarchical_consider_node_labels_widens_the_reserved_space() {
    fn build() -> Graph {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let mut big = Node::new("big", Point::ZERO, 80.0, 40.0);
        big.labels
            .push(NodeLabel::new("a very wide node label", 260.0, 20.0));
        let big = g.add_node(big);
        let sib = g.add_node(Node::at("sib", 0.0, 0.0));
        g.add_edge(a, big);
        g.add_edge(a, sib);
        g
    }
    fn gap_between_big_and_sibling(g: &Graph) -> f64 {
        let big = 1usize;
        let sib = 2usize;
        let (l, r) = if g.nodes[big].center.x < g.nodes[sib].center.x {
            (g.nodes[big].rect(), g.nodes[sib].rect())
        } else {
            (g.nodes[sib].rect(), g.nodes[big].rect())
        };
        r.left() - l.right()
    }

    let mut plain = build();
    let mut o = default_options();
    o.hierarchical.consider_node_labels = false;
    apply_layout(&mut plain, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&plain, "labels ignored");
    let gap_plain = gap_between_big_and_sibling(&plain);

    let mut with_labels = build();
    let mut o = default_options();
    o.hierarchical.consider_node_labels = true;
    apply_layout(&mut with_labels, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&with_labels, "labels considered");
    assert_orthogonal_routes(&with_labels, "labels considered");
    let gap_with = gap_between_big_and_sibling(&with_labels);
    assert!(
        gap_with > gap_plain + 30.0,
        "consider_node_labels should reserve label space: without={gap_plain}, with={gap_with}"
    );
}

#[test]
fn hierarchical_edge_grouping_shares_a_source_port_and_track() {
    fn star() -> Graph {
        let mut g = Graph::new();
        let root = g.add_node(Node::new("root", Point::ZERO, 80.0, 40.0));
        for k in 0..3 {
            let leaf = g.add_node(Node::new(format!("l{k}"), Point::ZERO, 60.0, 36.0));
            g.add_edge(root, leaf);
        }
        g
    }

    let mut plain = star();
    apply_layout(&mut plain, LayoutKind::Hierarchical, &default_options()).unwrap();
    assert_orthogonal_routes(&plain, "no grouping");
    let firsts: Vec<Point> = plain.edges.iter().map(|e| e.route[0]).collect();
    let distinct: BTreeSet<(i64, i64)> = firsts
        .iter()
        .map(|p| ((p.x * 100.0) as i64, (p.y * 100.0) as i64))
        .collect();
    assert_eq!(
        distinct.len(),
        3,
        "ungrouped outgoing edges use distinct ports"
    );

    let mut grouped = star();
    let mut o = default_options();
    o.hierarchical.automatic_edge_grouping = true;
    apply_layout(&mut grouped, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&grouped, "edge grouping");
    assert_orthogonal_routes(&grouped, "edge grouping");
    let g_first = grouped.edges[0].route[0];
    for (i, e) in grouped.edges.iter().enumerate() {
        assert!(
            e.route[0].distance(g_first) < 1e-6,
            "grouped edge {i} should share the source port (got {:?} vs {g_first:?})",
            e.route[0]
        );
    }

    let mut bus = star();
    let mut o = default_options();
    o.hierarchical.automatic_bus_routing = true;
    apply_layout(&mut bus, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&bus, "bus routing");
    assert_orthogonal_routes(&bus, "bus routing");
    let b_first = bus.edges[0].route[0];
    for (i, e) in bus.edges.iter().enumerate() {
        assert!(
            e.route[0].distance(b_first) < 1e-6,
            "bus edge {i} should share the source port"
        );
    }
}

#[test]
fn hierarchical_symmetric_placement_balances_a_diamond() {
    let mut g = layered_dag();
    let mut o = default_options();
    o.hierarchical.symmetric_placement = true;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "symmetric");
    assert_orthogonal_routes(&g, "symmetric");
    // b and c are the mirror pair of the diamond; a and d sit between them.
    let bx = g.nodes[1].center.x;
    let cx = g.nodes[2].center.x;
    let ax = g.nodes[0].center.x;
    let dx = g.nodes[3].center.x;
    assert!(
        ((bx + cx) * 0.5 - ax).abs() < 25.0,
        "b and c should be placed symmetrically around a: b={bx}, c={cx}, a={ax}"
    );
    let mx = (bx + cx) * 0.5;
    assert!(
        (mx - dx).abs() < 25.0,
        "d should sit on the axis of the diamond"
    );

    // The option must not break anything when disabled.
    let mut g2 = layered_dag();
    let mut o2 = default_options();
    o2.hierarchical.symmetric_placement = false;
    apply_layout(&mut g2, LayoutKind::Hierarchical, &o2).unwrap();
    assert_structurally_clean(&g2, "asymmetric");
    assert_orthogonal_routes(&g2, "asymmetric");
}

// ---------------------------------------------------------------------------
// Hierarchical: disconnected components and packing
// ---------------------------------------------------------------------------

fn multi_component_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    let d = g.add_node(Node::at("d", 0.0, 0.0));
    let e = g.add_node(Node::at("e", 0.0, 0.0));
    let f = g.add_node(Node::at("f", 0.0, 0.0));
    let iso = g.add_node(Node::at("iso", 0.0, 0.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    g.add_edge(d, e);
    g.add_edge(e, f);
    g.add_edge(f, d);
    g.add_edge(d, f);
    let _ = iso;
    g
}

fn test_component_bounds(g: &Graph) -> Vec<Rect> {
    let comps = g.connected_components();
    comps
        .iter()
        .map(|comp| {
            let mut b = Rect::default();
            for &v in comp {
                b = b.union(&g.nodes[v].rect());
            }
            for e in &g.edges {
                if comp.contains(&e.source) && comp.contains(&e.target) {
                    for p in &e.route {
                        b = b.union(&Rect::new(p.x, p.y, 0.0, 0.0));
                    }
                }
            }
            b
        })
        .collect()
}

#[test]
fn hierarchical_component_arrangement_styles_pack_without_overlap() {
    let styles = [
        ComponentStyle::NoArrangement,
        ComponentStyle::MultipleRows,
        ComponentStyle::SingleRow,
        ComponentStyle::SingleColumn,
        ComponentStyle::PackedRectangle,
        ComponentStyle::CompactRectangle,
        ComponentStyle::PackedCircle,
        ComponentStyle::CompactCircle,
    ];
    for style in styles {
        let mut g = multi_component_graph();
        let mut o = default_options();
        o.hierarchical.component_arrangement = style;
        o.component_spacing = 45.0;
        apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
        assert_structurally_clean(&g, &format!("components {style:?}"));
        assert_orthogonal_routes(&g, &format!("components {style:?}"));
        let bounds = test_component_bounds(&g);
        assert_eq!(bounds.len(), 3, "two components plus an isolated node");
        for i in 0..bounds.len() {
            for j in (i + 1)..bounds.len() {
                assert!(
                    bounds[i].overlap_area(&bounds[j]) <= 1e-6,
                    "components {i} and {j} overlap for {style:?}: {:?} vs {:?}",
                    bounds[i],
                    bounds[j]
                );
            }
        }
        match style {
            ComponentStyle::SingleRow => {
                let min_top = bounds.iter().map(|b| b.top()).fold(f64::INFINITY, f64::min);
                let max_top = bounds
                    .iter()
                    .map(|b| b.top())
                    .fold(f64::NEG_INFINITY, f64::max);
                assert!(
                    (max_top - min_top).abs() < 1.0,
                    "SingleRow should top-align: {bounds:?}"
                );
            }
            ComponentStyle::SingleColumn => {
                let min_left = bounds
                    .iter()
                    .map(|b| b.left())
                    .fold(f64::INFINITY, f64::min);
                let max_left = bounds
                    .iter()
                    .map(|b| b.left())
                    .fold(f64::NEG_INFINITY, f64::max);
                assert!(
                    (max_left - min_left).abs() < 1.0,
                    "SingleColumn should left-align: {bounds:?}"
                );
            }
            _ => {}
        }
    }

    // Without component separation the whole graph is layered jointly, but it
    // must still be structurally and orthogonally valid.
    let mut g = multi_component_graph();
    let mut o = default_options();
    o.hierarchical.layout_components_separately = false;
    apply_layout(&mut g, LayoutKind::Hierarchical, &o).unwrap();
    assert_structurally_clean(&g, "components jointly");
    assert_orthogonal_routes(&g, "components jointly");
}

// ---------------------------------------------------------------------------
// Hierarchical: determinism, robustness, performance
// ---------------------------------------------------------------------------

#[test]
fn hierarchical_is_deterministic() {
    let mut base = cyclic_graph();
    // Add a couple of nodes/edges to make the run less trivial.
    let extra = base.add_node(Node::at("extra", 0.0, 0.0));
    let a = 0usize;
    base.add_edge(a, extra);
    base.add_edge(extra, 2);

    let mut g1 = base.clone();
    let mut g2 = base.clone();
    let mut o = default_options();
    o.hierarchical.routing = RoutingStyle::Orthogonal;
    apply_layout(&mut g1, LayoutKind::Hierarchical, &o).unwrap();
    apply_layout(&mut g2, LayoutKind::Hierarchical, &o).unwrap();
    assert_eq!(
        g1, g2,
        "same graph + same options must give identical output"
    );
    let j1 = serde_json::to_string(&g1).unwrap();
    let j2 = serde_json::to_string(&g2).unwrap();
    assert_eq!(j1, j2, "serialised layout output must be byte-identical");
}

#[test]
fn hierarchical_large_dag_is_clean_and_fast() {
    let mut rng = Rng::new(12345);
    let n = 250usize;
    let mut g = Graph::new();
    for i in 0..n {
        let w = 40.0 + (i % 5) as f64 * 18.0;
        let h = 28.0 + (i % 3) as f64 * 14.0;
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new((i % 17) as f64 * 30.0, (i / 17) as f64 * 25.0),
            w,
            h,
        ));
    }
    for target in 1..n {
        let a = rng.below(target);
        g.add_edge(a, target);
        let b = rng.below(target);
        g.add_edge(b, target);
    }
    // 249 targets * 2 = 498 edges; add two more forward edges to reach 500.
    g.add_edge(0, n - 1);
    g.add_edge(1, n - 2);
    assert_eq!(g.edges.len(), 500);

    let t0 = Instant::now();
    apply_layout(&mut g, LayoutKind::Hierarchical, &default_options()).unwrap();
    let elapsed = t0.elapsed();
    assert_structurally_clean(&g, "large DAG");
    assert_all_routed(&g, "large DAG");
    assert_orthogonal_routes(&g, "large DAG");
    assert!(
        elapsed.as_secs_f64() < 2.0,
        "hierarchical layout of 250 nodes / 500 edges took {elapsed:?} (debug target: < 2s)"
    );
}

// ---------------------------------------------------------------------------
// Flowchart
// ---------------------------------------------------------------------------

/// start -> decision -> {yes -> process, no -> process} -> end
fn flowchart_graph() -> Graph {
    let mut g = Graph::new();
    let start = g.add_node(
        Node::new("start", Point::ZERO, 100.0, 40.0).with_style("com.raphit.flowchart.start1"),
    );
    let d = g.add_node(
        Node::new("decision", Point::ZERO, 120.0, 60.0).with_style("com.raphit.flowchart.decision"),
    );
    let yes = g.add_node(
        Node::new("yes", Point::ZERO, 100.0, 40.0).with_style("com.raphit.flowchart.process"),
    );
    let no = g.add_node(
        Node::new("no", Point::ZERO, 100.0, 40.0).with_style("com.raphit.flowchart.process"),
    );
    let end = g.add_node(
        Node::new("end", Point::ZERO, 100.0, 40.0).with_style("com.raphit.flowchart.terminator"),
    );
    g.add_edge(start, d);
    g.add_edge_with(Edge::new(d, yes).with_label("Yes"));
    g.add_edge_with(Edge::new(d, no).with_label("No"));
    g.add_edge(yes, end);
    g.add_edge(no, end);
    let _ = (start, d, yes, no, end);
    g
}

const FC_START: usize = 0;
const FC_DECISION: usize = 1;
const FC_YES: usize = 2;
const FC_NO: usize = 3;
const FC_END: usize = 4;

#[test]
fn flowchart_positive_branch_flows_down_and_negative_branch_is_flatwise() {
    let mut g = flowchart_graph();
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "flowchart default");
    assert_all_routed(&g, "flowchart default");
    assert_orthogonal_routes(&g, "flowchart default");

    let d = g.nodes[FC_DECISION].center;
    let yes = g.nodes[FC_YES].center;
    let no = g.nodes[FC_NO].center;
    let start = g.nodes[FC_START].center;
    let end = g.nodes[FC_END].center;

    assert!(start.y < d.y, "start sits above the decision");
    assert!(
        yes.y > d.y + 10.0,
        "positive (Yes) successor is below the decision"
    );
    assert!(
        (no.y - d.y).abs() < 1e-6,
        "negative (No) successor shares the decision layer (flatwise): d={d:?}, no={no:?}"
    );
    assert!(
        (no.x - d.x).abs() > 50.0,
        "flatwise negative successor must be placed to the side: d={d:?}, no={no:?}"
    );
    assert!(
        (yes.x - d.x).abs() < 40.0,
        "positive successor should be aligned under the decision: d={d:?}, yes={yes:?}"
    );
    assert!(end.y > yes.y, "flow rejoins at the end node");
}

#[test]
fn flowchart_branch_direction_options_change_the_shape() {
    // With-the-flow negative branch: the No target drops below the decision.
    let mut g = flowchart_graph();
    let mut o = default_options();
    o.flowchart.negative_branch_direction = BranchDirection::DirectionWithTheFlow;
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "flowchart negative with flow");
    assert_orthogonal_routes(&g, "flowchart negative with flow");
    assert!(
        g.nodes[FC_NO].center.y > g.nodes[FC_DECISION].center.y + 10.0,
        "WithTheFlow must place the No target on a later layer"
    );

    // LeftInFlow -> screen-right side for top-to-bottom flow (Raphit convention).
    let mut g = flowchart_graph();
    let mut o = default_options();
    o.flowchart.negative_branch_direction = BranchDirection::DirectionLeftInFlow;
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "flowchart left in flow");
    assert_orthogonal_routes(&g, "flowchart left in flow");
    let dx = g.nodes[FC_NO].center.x - g.nodes[FC_DECISION].center.x;
    assert!(
        dx > 50.0,
        "LeftInFlow should go to the right side in TTB: dx={dx}"
    );
    assert!((g.nodes[FC_NO].center.y - g.nodes[FC_DECISION].center.y).abs() < 1e-6);

    // RightInFlow -> screen-left side for top-to-bottom flow.
    let mut g = flowchart_graph();
    let mut o = default_options();
    o.flowchart.negative_branch_direction = BranchDirection::DirectionRightInFlow;
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "flowchart right in flow");
    assert_orthogonal_routes(&g, "flowchart right in flow");
    let dx = g.nodes[FC_NO].center.x - g.nodes[FC_DECISION].center.x;
    assert!(
        dx < -50.0,
        "RightInFlow should go to the left side in TTB: dx={dx}"
    );
    assert!((g.nodes[FC_NO].center.y - g.nodes[FC_DECISION].center.y).abs() < 1e-6);

    // With allow_flatwise_edges = false the flatwise request falls back to the
    // next layer (no error, same-layer edge is not allowed).
    let mut g = flowchart_graph();
    let mut o = default_options();
    o.flowchart.allow_flatwise_edges = false;
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "flowchart no flatwise");
    assert_orthogonal_routes(&g, "flowchart no flatwise");
    assert!(g.nodes[FC_NO].center.y > g.nodes[FC_DECISION].center.y + 10.0);
    for e in &g.edges {
        let s = &g.nodes[e.source];
        let t = &g.nodes[e.target];
        assert!(
            t.center.y > s.center.y + 1.0 || (t.center.y - s.center.y).abs() < 1e-6,
            "no flat edge should remain when allow_flatwise_edges=false"
        );
    }
}

#[test]
fn flowchart_positive_branch_can_be_flatwise_too() {
    let mut g = flowchart_graph();
    let mut o = default_options();
    o.flowchart.positive_branch_direction = BranchDirection::DirectionFlatwise;
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "flowchart positive flatwise");
    assert_orthogonal_routes(&g, "flowchart positive flatwise");
    let d = g.nodes[FC_DECISION].center;
    let yes = g.nodes[FC_YES].center;
    let no = g.nodes[FC_NO].center;
    assert!(
        (yes.y - d.y).abs() < 1e-6,
        "Yes should be flatwise as requested"
    );
    assert!((no.y - d.y).abs() < 1e-6, "No is flatwise by default");
    assert!(yes.x > d.x + 40.0, "first flatwise branch goes right");
    assert!(no.x < d.x - 40.0, "second flatwise branch goes left");
}

#[test]
fn flowchart_label_matching_is_case_insensitive_and_handles_missing_labels() {
    // Labels with whitespace and mixed case.
    let mut g = Graph::new();
    let d = g.add_node(
        Node::new("d", Point::ZERO, 120.0, 60.0).with_style("com.raphit.flowchart.decision"),
    );
    let y = g.add_node(Node::new("y", Point::ZERO, 100.0, 40.0));
    let n = g.add_node(Node::new("n", Point::ZERO, 100.0, 40.0));
    g.add_edge_with(Edge::new(d, y).with_label("  yEs "));
    g.add_edge_with(Edge::new(d, n).with_label("NO "));
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "flowchart label case");
    assert_orthogonal_routes(&g, "flowchart label case");
    assert!(
        g.nodes[y].center.y > g.nodes[d].center.y + 10.0,
        "Yes matched -> with flow"
    );
    assert!(
        (g.nodes[n].center.y - g.nodes[d].center.y).abs() < 1e-6,
        "No matched -> flatwise"
    );

    // Custom branch labels.
    let mut g = Graph::new();
    let d = g.add_node(
        Node::new("d", Point::ZERO, 120.0, 60.0).with_style("com.raphit.flowchart.decision"),
    );
    let ok = g.add_node(Node::new("ok", Point::ZERO, 100.0, 40.0));
    let rej = g.add_node(Node::new("rej", Point::ZERO, 100.0, 40.0));
    g.add_edge_with(Edge::new(d, ok).with_label("Approve"));
    g.add_edge_with(Edge::new(d, rej).with_label("Reject"));
    let mut o = default_options();
    o.flowchart.positive_branch_label = "approve".to_string();
    o.flowchart.negative_branch_label = "reject".to_string();
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "flowchart custom labels");
    assert_orthogonal_routes(&g, "flowchart custom labels");
    assert!(g.nodes[ok].center.y > g.nodes[d].center.y + 10.0);
    assert!((g.nodes[rej].center.y - g.nodes[d].center.y).abs() < 1e-6);

    // Missing labels: first outgoing edge is treated as positive (with flow),
    // the second as negative (flatwise).
    let mut g = Graph::new();
    let d = g.add_node(
        Node::new("d", Point::ZERO, 120.0, 60.0).with_style("com.raphit.flowchart.decision"),
    );
    let first = g.add_node(Node::new("first", Point::ZERO, 100.0, 40.0));
    let second = g.add_node(Node::new("second", Point::ZERO, 100.0, 40.0));
    g.add_edge(d, first);
    g.add_edge(d, second);
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "flowchart unlabeled branches");
    assert_orthogonal_routes(&g, "flowchart unlabeled branches");
    assert!(
        g.nodes[first].center.y > g.nodes[d].center.y + 10.0,
        "first unlabeled outgoing edge is the positive/with-flow branch"
    );
    assert!(
        (g.nodes[second].center.y - g.nodes[d].center.y).abs() < 1e-6,
        "second unlabeled outgoing edge is the negative/flatwise branch"
    );

    // Outdegree fallback: a node without a decision style but with two
    // labelled outgoing edges is still handled as a decision.
    let mut g = Graph::new();
    let d = g.add_node(Node::new("d", Point::ZERO, 100.0, 40.0));
    let yes = g.add_node(Node::new("yes", Point::ZERO, 100.0, 40.0));
    let no = g.add_node(Node::new("no", Point::ZERO, 100.0, 40.0));
    g.add_edge_with(Edge::new(d, yes).with_label("Yes"));
    g.add_edge_with(Edge::new(d, no).with_label("No"));
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "flowchart outdegree fallback");
    assert_orthogonal_routes(&g, "flowchart outdegree fallback");
    assert!(g.nodes[yes].center.y > g.nodes[d].center.y + 10.0);
    assert!((g.nodes[no].center.y - g.nodes[d].center.y).abs() < 1e-6);
}

#[test]
fn flowchart_in_edge_grouping_optimized_vs_none_and_all() {
    fn three_incoming() -> Graph {
        let mut g = Graph::new();
        let s1 = g.add_node(Node::at("s1", 0.0, 0.0));
        let s2 = g.add_node(Node::at("s2", 0.0, 0.0));
        let s3 = g.add_node(Node::at("s3", 0.0, 0.0));
        let hub = g.add_node(Node::at("hub", 0.0, 0.0));
        let t = g.add_node(Node::at("t", 0.0, 0.0));
        g.add_edge(s1, hub);
        g.add_edge(s2, hub);
        g.add_edge(s3, hub);
        g.add_edge(hub, t);
        g
    }
    fn incoming_last_points(g: &Graph, hub: usize) -> Vec<Point> {
        g.edges
            .iter()
            .filter(|e| e.target == hub)
            .map(|e| *e.route.last().unwrap())
            .collect()
    }
    fn distinct(points: &[Point]) -> usize {
        let mut set: BTreeSet<(i64, i64)> = BTreeSet::new();
        for p in points {
            set.insert(((p.x * 100.0).round() as i64, (p.y * 100.0).round() as i64));
        }
        set.len()
    }

    // Optimized (default): three incoming edges are grouped onto one port.
    let mut g = three_incoming();
    let hub = 3usize;
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "in-edge grouped");
    assert_orthogonal_routes(&g, "in-edge grouped");
    let pts = incoming_last_points(&g, hub);
    assert_eq!(pts.len(), 3);
    assert_eq!(
        distinct(&pts),
        1,
        "Optimized grouping should merge >=3 incoming edges onto one target port: {pts:?}"
    );

    // None: every incoming edge has its own port.
    let mut g = three_incoming();
    let mut o = default_options();
    o.flowchart.in_edge_grouping = InEdgeGrouping::None;
    apply_layout(&mut g, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&g, "in-edge none");
    assert_orthogonal_routes(&g, "in-edge none");
    let pts = incoming_last_points(&g, hub);
    assert_eq!(
        distinct(&pts),
        3,
        "without grouping the incoming edges should use distinct ports: {pts:?}"
    );

    // All groups two incoming edges; Optimized leaves two alone.
    fn two_incoming() -> Graph {
        let mut g = Graph::new();
        let s1 = g.add_node(Node::at("s1", 0.0, 0.0));
        let s2 = g.add_node(Node::at("s2", 0.0, 0.0));
        let hub = g.add_node(Node::at("hub", 0.0, 0.0));
        let t = g.add_node(Node::at("t", 0.0, 0.0));
        g.add_edge(s1, hub);
        g.add_edge(s2, hub);
        g.add_edge(hub, t);
        g
    }
    let mut all = two_incoming();
    let mut o = default_options();
    o.flowchart.in_edge_grouping = InEdgeGrouping::All;
    apply_layout(&mut all, LayoutKind::Flowchart, &o).unwrap();
    assert_structurally_clean(&all, "in-edge all");
    assert_orthogonal_routes(&all, "in-edge all");
    assert_eq!(
        distinct(&incoming_last_points(&all, 2)),
        1,
        "All should group two incoming edges as well"
    );

    let mut optimized = two_incoming();
    apply_layout(&mut optimized, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_eq!(
        distinct(&incoming_last_points(&optimized, 2)),
        2,
        "Optimized leaves two incoming edges alone"
    );
}

#[test]
fn flowchart_flatwise_conflict_falls_back_without_error() {
    // Two decisions, each with a flatwise No target.  d1 -> d2 and t2 -> t1
    // make the two same-layer constraints conflict (contracting both creates
    // a cycle) so the second one must be dropped and t2 falls back to the
    // next layer.
    let mut g = Graph::new();
    let d1 = g.add_node(
        Node::new("d1", Point::ZERO, 120.0, 60.0).with_style("com.raphit.flowchart.decision"),
    );
    let p1 = g.add_node(Node::at("p1", 0.0, 0.0));
    let t1 = g.add_node(Node::at("t1", 0.0, 0.0));
    let d2 = g.add_node(
        Node::new("d2", Point::ZERO, 120.0, 60.0).with_style("com.raphit.flowchart.decision"),
    );
    let p2 = g.add_node(Node::at("p2", 0.0, 0.0));
    let t2 = g.add_node(Node::at("t2", 0.0, 0.0));
    g.add_edge_with(Edge::new(d1, p1).with_label("Yes"));
    g.add_edge_with(Edge::new(d1, t1).with_label("No"));
    g.add_edge_with(Edge::new(d2, p2).with_label("Yes"));
    g.add_edge_with(Edge::new(d2, t2).with_label("No"));
    // Cross edges: each decision also feeds the other decision's flatwise
    // target.  Contracting both same-layer pairs would create the cycle
    // {d1,t1} -> {d2,t2} -> {d1,t1}; the second constraint must be dropped.
    g.add_edge(d1, t2);
    g.add_edge(d2, t1);

    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "flatwise conflict");
    assert_all_routed(&g, "flatwise conflict");
    assert_orthogonal_routes(&g, "flatwise conflict");

    let same = |a: usize, b: usize| (g.nodes[a].center.y - g.nodes[b].center.y).abs() < 1e-6;
    assert!(same(d1, t1), "first flatwise constraint is accepted");
    assert!(
        g.nodes[t2].center.y > g.nodes[d2].center.y + 10.0,
        "conflicting flatwise target should fall back to the next layer"
    );
}

#[test]
fn flowchart_empty_singleton_and_determinism() {
    let mut empty = Graph::new();
    apply_layout(&mut empty, LayoutKind::Flowchart, &default_options()).unwrap();
    assert!(empty.nodes.is_empty());

    let mut one = Graph::new();
    one.add_node(
        Node::new("only", Point::ZERO, 80.0, 40.0).with_style("com.raphit.flowchart.decision"),
    );
    apply_layout(&mut one, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&one, "flowchart singleton");
    assert!(one.nodes[0].center.is_finite());

    let mut pair = Graph::new();
    let a = pair.add_node(Node::at("a", 0.0, 0.0));
    let b = pair.add_node(Node::at("b", 0.0, 0.0));
    pair.add_edge(a, b);
    apply_layout(&mut pair, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&pair, "flowchart pair");
    assert_orthogonal_routes(&pair, "flowchart pair");

    let mut g1 = flowchart_graph();
    let mut g2 = flowchart_graph();
    apply_layout(&mut g1, LayoutKind::Flowchart, &default_options()).unwrap();
    apply_layout(&mut g2, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_eq!(g1, g2, "flowchart layout must be deterministic");
}

#[test]
fn flowchart_sample_problem_solving_structure() {
    let path = sample_path("examples/flowchart/ProblemSolving.graphml");
    if !path.exists() {
        eprintln!(
            "skipping: sample graph not extracted yet: {}",
            path.display()
        );
        return;
    }
    let mut g = read_graphml(&path).unwrap();
    assert_eq!((g.nodes.len(), g.edges.len()), (12, 16));
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "ProblemSolving.graphml");
    assert_all_routed(&g, "ProblemSolving.graphml");
    assert_orthogonal_routes(&g, "ProblemSolving.graphml");

    let is_decision = |i: usize| {
        g.nodes[i]
            .style
            .as_deref()
            .is_some_and(|s| s.to_ascii_lowercase().contains("flowchart.decision"))
    };
    let mut decisions = 0usize;
    let mut flatwise_no = 0usize;
    let mut with_flow_yes = 0usize;
    for d in 0..g.nodes.len() {
        if !is_decision(d) {
            continue;
        }
        decisions += 1;
        let outs: Vec<usize> = (0..g.edges.len())
            .filter(|&e| g.edges[e].source == d)
            .collect();
        let labelled = |e: usize, what: &str| {
            g.edges[e]
                .labels
                .iter()
                .any(|l| l.text.trim().eq_ignore_ascii_case(what))
        };
        let yes = outs.iter().copied().find(|&e| labelled(e, "Yes"));
        let no = outs.iter().copied().find(|&e| labelled(e, "No"));
        if let Some(no) = no {
            let t = g.edges[no].target;
            if (g.nodes[t].center.y - g.nodes[d].center.y).abs() < 1e-6 {
                flatwise_no += 1;
            }
        }
        if let Some(yes) = yes {
            let t = g.edges[yes].target;
            if g.nodes[t].center.y > g.nodes[d].center.y + 1.0 {
                with_flow_yes += 1;
            }
        }
    }
    assert_eq!(decisions, 5, "sample has five decision glyphs");
    assert!(
        flatwise_no >= 3,
        "negative branches should use the flatwise direction: {flatwise_no}"
    );
    assert!(
        with_flow_yes >= 4,
        "positive branches should flow downwards: {with_flow_yes}"
    );
}

#[test]
fn flowchart_sample_student_registration_is_clean() {
    let path = sample_path("examples/flowchart/StudentRegistration.graphml");
    if !path.exists() {
        eprintln!(
            "skipping: sample graph not extracted yet: {}",
            path.display()
        );
        return;
    }
    let mut g = read_graphml(&path).unwrap();
    apply_layout(&mut g, LayoutKind::Flowchart, &default_options()).unwrap();
    assert_structurally_clean(&g, "StudentRegistration.graphml");
    assert_all_routed(&g, "StudentRegistration.graphml");
    assert_orthogonal_routes(&g, "StudentRegistration.graphml");
}

// ---------------------------------------------------------------------------
// SBGN
// ---------------------------------------------------------------------------

fn sbgn_node(id: &str, style: &str, w: f64, h: f64) -> Node {
    Node::new(id, Point::ZERO, w, h).with_style(format!("com.raphit.sbgn.{style}"))
}

#[test]
fn sbgn_process_chain_alternates_layers_and_routes_orthogonally() {
    let mut g = Graph::new();
    let s1 = g.add_node(sbgn_node("s1", "Macromolecule", 80.0, 40.0));
    let p = g.add_node(sbgn_node("p", "Process", 30.0, 30.0));
    let s2 = g.add_node(sbgn_node("s2", "SimpleChemical", 60.0, 30.0));
    g.add_edge(s1, p);
    g.add_edge(p, s2);
    apply_layout(&mut g, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&g, "sbgn chain");
    assert_all_routed(&g, "sbgn chain");
    assert_orthogonal_routes(&g, "sbgn chain");
    assert!(g.nodes[s1].center.y < g.nodes[p].center.y);
    assert!(g.nodes[p].center.y < g.nodes[s2].center.y);
    assert!((g.nodes[s1].center.x - g.nodes[p].center.x).abs() < 1.0);
    assert!((g.nodes[p].center.x - g.nodes[s2].center.x).abs() < 1.0);
}

#[test]
fn sbgn_catalysis_is_secondary_and_does_not_force_a_flow_rank() {
    let mut g = Graph::new();
    let s1 = g.add_node(sbgn_node("s1", "Macromolecule", 80.0, 40.0));
    let p = g.add_node(sbgn_node("p", "Process", 30.0, 30.0));
    let s2 = g.add_node(sbgn_node("s2", "Macromolecule", 80.0, 40.0));
    let cat = g.add_node(sbgn_node("cat", "Macromolecule", 80.0, 40.0));
    // Consumption arc (no arrowhead = undirected), production arc (directed),
    // catalysis arc (directed species -> process).
    g.add_edge_with(Edge::new(s1, p).directed(false));
    g.add_edge_with(Edge::new(p, s2).directed(true));
    g.add_edge_with(Edge::new(cat, p).directed(true)); // catalysis
    apply_layout(&mut g, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&g, "sbgn catalysis");
    assert_all_routed(&g, "sbgn catalysis");
    assert_routes_valid(&g, "sbgn catalysis");

    // Production/consumption drives the ranks: s1 < p < s2.
    assert!(g.nodes[s1].center.y < g.nodes[p].center.y);
    assert!(g.nodes[p].center.y < g.nodes[s2].center.y);

    // Primary (consumption + production) edges are orthogonal; the catalysis
    // route is a smooth secondary curve.
    assert!(
        route_is_orthogonal(&g.edges[0].route, 0.75),
        "consumption route should be orthogonal"
    );
    assert!(
        route_is_orthogonal(&g.edges[1].route, 0.75),
        "production route should be orthogonal"
    );
    let cat_route = &g.edges[2].route;
    assert!(
        cat_route
            .windows(2)
            .any(|w| { (w[1].x - w[0].x).abs() > 0.5 && (w[1].y - w[0].y).abs() > 0.5 }),
        "catalysis should be routed as a curved secondary edge: {cat_route:?}"
    );
    let audit = audit_orthogonal(&g, 0.75);
    assert_eq!(
        audit.non_orthogonal_edges,
        vec![2],
        "only the catalysis edge should be non-orthogonal"
    );
    assert!(audit.route_endpoint_issues.is_empty());
    assert!(audit.route_node_crossings.is_empty());
}

#[test]
fn sbgn_orientation_left_to_right_follows_production_consumption() {
    let mut g = Graph::new();
    let s1 = g.add_node(sbgn_node("s1", "Macromolecule", 80.0, 40.0));
    let p = g.add_node(sbgn_node("p", "Process", 30.0, 30.0));
    let s2 = g.add_node(sbgn_node("s2", "Macromolecule", 80.0, 40.0));
    g.add_edge(s1, p);
    g.add_edge(p, s2);
    let mut o = default_options();
    o.orientation = Orientation::LeftToRight;
    apply_layout(&mut g, LayoutKind::Sbgn, &o).unwrap();
    assert_structurally_clean(&g, "sbgn LTR");
    assert_all_routed(&g, "sbgn LTR");
    assert_orthogonal_routes(&g, "sbgn LTR");
    assert!(g.nodes[s1].center.x < g.nodes[p].center.x);
    assert!(g.nodes[p].center.x < g.nodes[s2].center.x);
}

#[test]
fn sbgn_styleless_graph_uses_the_process_fallback() {
    // s1 -> p <- s2, p -> s3.  p has 2 incoming and 1 outgoing edge, so the
    // structural fallback classifies it as a process.
    let mut g = Graph::new();
    let s1 = g.add_node(Node::at("s1", 0.0, 0.0));
    let s2 = g.add_node(Node::at("s2", 0.0, 0.0));
    let p = g.add_node(Node::at("p", 0.0, 0.0));
    let s3 = g.add_node(Node::at("s3", 0.0, 0.0));
    g.add_edge(s1, p);
    g.add_edge(s2, p);
    g.add_edge(p, s3);
    apply_layout(&mut g, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&g, "sbgn fallback");
    assert_all_routed(&g, "sbgn fallback");
    assert_orthogonal_routes(&g, "sbgn fallback");
    assert!(g.nodes[s1].center.y < g.nodes[p].center.y);
    assert!(g.nodes[s2].center.y < g.nodes[p].center.y);
    assert!(g.nodes[p].center.y < g.nodes[s3].center.y);
    assert!((g.nodes[s1].center.y - g.nodes[s2].center.y).abs() < 1e-6);
}

#[test]
fn sbgn_nested_groups_enclose_their_descendants_and_stay_apart() {
    let mut g = Graph::new();
    let outer = g.add_node(Node::group("outer", Point::ZERO, 400.0, 300.0));
    let s1 = g.add_child(outer, sbgn_node("s1", "Macromolecule", 80.0, 40.0));
    let p = g.add_child(outer, sbgn_node("p", "Process", 30.0, 30.0));
    let complex = g.add_child(
        outer,
        Node::group("complex", Point::ZERO, 200.0, 150.0).with_style("com.raphit.sbgn.Complex"),
    );
    let c1 = g.add_child(complex, sbgn_node("c1", "Macromolecule", 80.0, 40.0));
    let c2 = g.add_child(complex, sbgn_node("c2", "Macromolecule", 80.0, 40.0));
    let out = g.add_node(sbgn_node("out", "Macromolecule", 80.0, 40.0));
    g.add_edge(s1, p);
    g.add_edge(p, c1);
    g.add_edge(c1, c2);
    g.add_edge(c2, out);

    apply_layout(&mut g, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&g, "sbgn groups");
    assert_all_routed(&g, "sbgn groups");
    assert_routes_valid(&g, "sbgn groups");
    assert!(
        group_containment_violations(&g, 0.0).is_empty(),
        "strict containment at tolerance 0"
    );
    assert!(node_overlaps(&g, 0.0).is_empty());

    // The outer compartment directly contains the nested complex, which in
    // turn contains both of its species.  The complex must be fully inside the
    // outer compartment.
    let outer_rect = g.nodes[outer].rect();
    let complex_rect = g.nodes[complex].rect();
    assert!(outer_rect.contains_rect_with_tolerance(&complex_rect, 0.0));
    assert!(complex_rect.contains_rect_with_tolerance(&g.nodes[c1].rect(), 0.0));
    assert!(complex_rect.contains_rect_with_tolerance(&g.nodes[c2].rect(), 0.0));
    assert!(outer_rect.contains_rect_with_tolerance(&g.nodes[s1].rect(), 0.0));
    assert!(outer_rect.contains_rect_with_tolerance(&g.nodes[p].rect(), 0.0));
    // Insets: the group is strictly bigger than the content.
    assert!(complex_rect.width > g.nodes[c1].rect().width);
    assert!(complex_rect.height > g.nodes[c1].rect().height);

    // Nested group contents stay together: both c1 and c2 are inside the complex
    // and there is an actual edge between them.
    let edge_route = &g.edges[2].route;
    assert!(edge_route.len() >= 2);
    assert!(
        complex_rect
            .inflate(1.0)
            .contains_point(*edge_route.first().unwrap())
            || outer_rect.contains_point(*edge_route.first().unwrap())
    );
}

#[test]
fn sbgn_fix_content_of_complexes_preserves_disconnected_contents() {
    let mut g = Graph::new();
    let complex = g.add_node(Node::group("complex", Point::ZERO, 400.0, 300.0));
    let a = g.add_child(complex, sbgn_node("a", "Macromolecule", 80.0, 40.0));
    let b = g.add_child(complex, sbgn_node("b", "Macromolecule", 80.0, 40.0));
    g.nodes[a].center = Point::new(20.0, 30.0);
    g.nodes[b].center = Point::new(320.0, 230.0);
    let out = g.add_node(sbgn_node("out", "Macromolecule", 80.0, 40.0));
    g.add_edge(b, out);
    let original_rel = g.nodes[b].center - g.nodes[a].center;

    // fix_content_of_complexes = true: disconnected complex content keeps its
    // relative positions.
    let mut fixed = g.clone();
    let mut o = default_options();
    o.sbgn.fix_content_of_complexes = true;
    apply_layout(&mut fixed, LayoutKind::Sbgn, &o).unwrap();
    assert_structurally_clean(&fixed, "sbgn fix content");
    assert_routes_valid(&fixed, "sbgn fix content");
    assert!(group_containment_violations(&fixed, 0.0).is_empty());
    let fixed_rel = fixed.nodes[b].center - fixed.nodes[a].center;
    assert!(
        (fixed_rel.x - original_rel.x).abs() < 1e-6 && (fixed_rel.y - original_rel.y).abs() < 1e-6,
        "fixed complex content must keep its relative arrangement: {original_rel:?} -> {fixed_rel:?}"
    );

    // fix_content_of_complexes = false (default): the content is compacted.
    let mut compact = g.clone();
    apply_layout(&mut compact, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&compact, "sbgn compact complex");
    assert_routes_valid(&compact, "sbgn compact complex");
    assert!(group_containment_violations(&compact, 0.0).is_empty());
    let compact_rel = compact.nodes[b].center - compact.nodes[a].center;
    assert!(
        compact_rel.distance(original_rel) > 1.0,
        "without the option a disconnected complex should be re-arranged"
    );
    assert!(
        compact_rel.length() < original_rel.length() + 1.0,
        "re-arrangement should keep the complex compact"
    );

    // A connected complex is laid out even when the option is set (the option
    // only applies to disconnected content).
    let mut connected = g.clone();
    connected.add_edge(a, b);
    let mut o2 = default_options();
    o2.sbgn.fix_content_of_complexes = true;
    apply_layout(&mut connected, LayoutKind::Sbgn, &o2).unwrap();
    assert_structurally_clean(&connected, "sbgn connected complex");
    assert_routes_valid(&connected, "sbgn connected complex");
    let connected_rel = connected.nodes[b].center - connected.nodes[a].center;
    assert!(
        connected_rel.distance(original_rel) > 1.0,
        "connected complex content should still be laid out"
    );
}

#[test]
fn sbgn_orthogonal_style_uses_only_orthogonal_routes() {
    // Flat graph: the orthogonal layout is attempted first, fallback is layered.
    let mut g = Graph::new();
    let s1 = g.add_node(sbgn_node("s1", "Macromolecule", 80.0, 40.0));
    let p = g.add_node(sbgn_node("p", "Process", 30.0, 30.0));
    let s2 = g.add_node(sbgn_node("s2", "Macromolecule", 80.0, 40.0));
    g.add_edge(s1, p);
    g.add_edge(p, s2);
    let mut o = default_options();
    o.sbgn.use_orthogonal_style = true;
    let t0 = Instant::now();
    apply_layout(&mut g, LayoutKind::Sbgn, &o).unwrap();
    let elapsed = t0.elapsed();
    assert_structurally_clean(&g, "sbgn orthogonal flat");
    assert_all_routed(&g, "sbgn orthogonal flat");
    assert_orthogonal_routes(&g, "sbgn orthogonal flat");
    assert!(
        elapsed.as_secs_f64() < 3.0,
        "orthogonal SBGN style too slow: {elapsed:?}"
    );

    // Grouped graph: the hierarchical grouped fallback is used, still
    // producing fully orthogonal routes.
    let mut g = Graph::new();
    let outer = g.add_node(Node::group("outer", Point::ZERO, 300.0, 200.0));
    let a = g.add_child(outer, sbgn_node("a", "Macromolecule", 80.0, 40.0));
    let b = g.add_child(outer, sbgn_node("b", "Macromolecule", 80.0, 40.0));
    let c = g.add_node(sbgn_node("c", "Macromolecule", 80.0, 40.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    apply_layout(&mut g, LayoutKind::Sbgn, &o).unwrap();
    assert_structurally_clean(&g, "sbgn orthogonal grouped");
    assert_all_routed(&g, "sbgn orthogonal grouped");
    assert_orthogonal_routes(&g, "sbgn orthogonal grouped");
    assert!(group_containment_violations(&g, 0.0).is_empty());
}

#[test]
fn sbgn_sample_graphs_are_clean_and_flow_follows_the_samples() {
    let samples = [
        "examples/sbgn/insulin-like_growth_factor_signaling.graphml",
        "examples/sbgn/polyq-proteins-interference.graphml",
    ];
    for rel in samples {
        let path = sample_path(rel);
        if !path.exists() {
            eprintln!(
                "skipping: sample graph not extracted yet: {}",
                path.display()
            );
            continue;
        }
        let base = read_graphml(&path).unwrap();
        assert!(
            base.nodes.iter().any(|n| n.group),
            "{rel}: expected grouped SBGN sample"
        );

        let mut g = base.clone();
        apply_layout(&mut g, LayoutKind::Sbgn, &default_options()).unwrap();
        assert_structurally_clean(&g, &format!("{rel} default"));
        assert_all_routed(&g, &format!("{rel} default"));
        assert_routes_valid(&g, &format!("{rel} default"));
        assert!(
            group_containment_violations(&g, 0.0).is_empty(),
            "{rel}: groups must enclose their descendants"
        );
        assert!(
            node_overlaps(&g, 0.0).is_empty(),
            "{rel}: unrelated nodes overlap"
        );

        // Classify the original edges (same heuristic as the layout) to check
        // that every primary production/consumption edge flows downwards and
        // is orthogonal, while secondary edges are the only curved ones.
        let style_process = |i: usize| {
            base.nodes[i]
                .style
                .as_deref()
                .is_some_and(|s| s.to_ascii_lowercase().contains("sbgn.process"))
        };
        let has_undirected = base.edges.iter().any(|e| !e.directed);
        let primary = |e: usize| -> bool {
            let ed = &base.edges[e];
            let sp = style_process(ed.source);
            let tp = style_process(ed.target);
            if !sp && !tp {
                return false;
            }
            if !has_undirected || sp {
                true
            } else {
                !ed.directed
            }
        };
        let mut primary_count = 0usize;
        for e in 0..g.edges.len() {
            if !primary(e) {
                continue;
            }
            primary_count += 1;
            let s = &g.nodes[g.edges[e].source];
            let t = &g.nodes[g.edges[e].target];
            assert!(
                t.center.y > s.center.y + 1.0,
                "{rel}: primary edge {e} should flow downwards ({} -> {})",
                s.id,
                t.id
            );
            assert!(
                route_is_orthogonal(&g.edges[e].route, 0.75),
                "{rel}: primary edge {e} should be orthogonal"
            );
        }
        assert!(
            primary_count >= 5,
            "{rel}: expected production/consumption edges"
        );
        let audit = audit_orthogonal(&g, 0.75);
        for &e in &audit.non_orthogonal_edges {
            assert!(
                !primary(e),
                "{rel}: primary edge {e} must not be non-orthogonal"
            );
        }

        // Orthogonal style: everything orthogonal, no node crossings.
        let mut h = base.clone();
        let mut o = default_options();
        o.sbgn.use_orthogonal_style = true;
        let t0 = Instant::now();
        apply_layout(&mut h, LayoutKind::Sbgn, &o).unwrap();
        let elapsed = t0.elapsed();
        assert_structurally_clean(&h, &format!("{rel} orthogonal style"));
        assert_orthogonal_routes(&h, &format!("{rel} orthogonal style"));
        assert!(group_containment_violations(&h, 0.0).is_empty());
        assert!(
            elapsed.as_secs_f64() < 5.0,
            "{rel}: orthogonal SBGN style took {elapsed:?}"
        );
    }
}

#[test]
fn sbgn_empty_singleton_and_determinism() {
    let mut empty = Graph::new();
    apply_layout(&mut empty, LayoutKind::Sbgn, &default_options()).unwrap();
    assert!(empty.nodes.is_empty());

    let mut one = Graph::new();
    one.add_node(sbgn_node("only", "Macromolecule", 80.0, 40.0));
    apply_layout(&mut one, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&one, "sbgn singleton");
    assert!(one.nodes[0].center.is_finite());

    let mut pair = Graph::new();
    let a = pair.add_node(sbgn_node("a", "Macromolecule", 80.0, 40.0));
    let b = pair.add_node(sbgn_node("b", "Macromolecule", 80.0, 40.0));
    pair.add_edge(a, b);
    apply_layout(&mut pair, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&pair, "sbgn pair");
    assert_all_routed(&pair, "sbgn pair");
    assert_routes_valid(&pair, "sbgn pair");

    let mut g1 = flowchart_graph();
    let _ = &mut g1;
    let mut s1 = Graph::new();
    let x = s1.add_node(sbgn_node("x", "Macromolecule", 80.0, 40.0));
    let p = s1.add_node(sbgn_node("p", "Process", 30.0, 30.0));
    let y = s1.add_node(sbgn_node("y", "Macromolecule", 80.0, 40.0));
    let loop_node = s1.add_node(sbgn_node("loop", "Macromolecule", 80.0, 40.0));
    s1.add_edge(x, p);
    s1.add_edge(p, y);
    s1.add_edge(loop_node, loop_node); // self-loop on a species
    let mut s2 = s1.clone();
    apply_layout(&mut s1, LayoutKind::Sbgn, &default_options()).unwrap();
    apply_layout(&mut s2, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_eq!(s1, s2, "SBGN layout must be deterministic");
    assert_structurally_clean(&s1, "sbgn determinism");
    assert_routes_valid(&s1, "sbgn determinism");
}

#[test]
fn sbgn_grouped_graph_short_edges_do_not_cross_unrelated_nodes() {
    // A small dense compartment: several species and processes plus a complex
    // and an external node.  All routes must avoid unrelated nodes.
    let mut g = Graph::new();
    let comp = g.add_node(Node::group("comp", Point::ZERO, 500.0, 400.0));
    let a = g.add_child(comp, sbgn_node("a", "Macromolecule", 70.0, 34.0));
    let b = g.add_child(comp, sbgn_node("b", "SimpleChemical", 50.0, 30.0));
    let p = g.add_child(comp, sbgn_node("p", "Process", 26.0, 26.0));
    let q = g.add_child(comp, sbgn_node("q", "Process", 26.0, 26.0));
    let c = g.add_child(comp, sbgn_node("c", "Macromolecule", 70.0, 34.0));
    let d = g.add_child(comp, sbgn_node("d", "Macromolecule", 70.0, 34.0));
    let complex = g.add_child(
        comp,
        Node::group("complex", Point::ZERO, 180.0, 120.0).with_style("com.raphit.sbgn.Complex"),
    );
    let e1 = g.add_child(complex, sbgn_node("e1", "Macromolecule", 60.0, 30.0));
    let e2 = g.add_child(complex, sbgn_node("e2", "Macromolecule", 60.0, 30.0));
    g.add_edge(a, p);
    g.add_edge(b, p);
    g.add_edge(p, c);
    g.add_edge(p, d);
    g.add_edge(c, q);
    g.add_edge(q, e1);
    g.add_edge(e1, e2);
    g.add_edge(a, q); // catalysis (directed into a process from a species)

    apply_layout(&mut g, LayoutKind::Sbgn, &default_options()).unwrap();
    assert_structurally_clean(&g, "sbgn dense compartment");
    assert_all_routed(&g, "sbgn dense compartment");
    assert_routes_valid(&g, "sbgn dense compartment");
    assert!(group_containment_violations(&g, 0.0).is_empty());
    assert!(node_overlaps(&g, 0.0).is_empty());
}

#[test]
fn hierarchical_sample_graphs_and_grouped_sample_are_clean() {
    let flat_samples = [
        "examples/layout/hierarchical1.graphml",
        "examples/layout/hierarchical2.graphml",
    ];
    for rel in flat_samples {
        let path = sample_path(rel);
        if !path.exists() {
            eprintln!(
                "skipping: sample graph not extracted yet: {}",
                path.display()
            );
            continue;
        }
        let mut g = read_graphml(&path).unwrap();
        apply_layout(&mut g, LayoutKind::Hierarchical, &default_options()).unwrap();
        assert_structurally_clean(&g, rel);
        assert_all_routed(&g, rel);
        assert_orthogonal_routes(&g, rel);
    }

    // A grouped sample exercises the generic recursive group wrapper around
    // the flat hierarchical core.
    let grouped = sample_path("demos/showcase/layoutstyles/hierarchicalgroups.graphml");
    if grouped.exists() {
        let mut g = read_graphml(&grouped).unwrap();
        assert!(g.has_groups(), "expected a grouped sample");
        apply_layout(&mut g, LayoutKind::Hierarchical, &default_options()).unwrap();
        assert_structurally_clean(&g, "hierarchicalgroups.graphml");
        assert_all_routed(&g, "hierarchicalgroups.graphml");
        assert_orthogonal_routes(&g, "hierarchicalgroups.graphml");
        assert!(group_containment_violations(&g, 0.75).is_empty());
    }
}

// ---------------------------------------------------------------------------
// Randomized robustness sweep (deterministic seed, small graphs)
// ---------------------------------------------------------------------------

#[test]
fn hierarchical_random_graphs_are_robust_across_options() {
    let mut rng = Rng::new(998_877);
    let routings = [
        RoutingStyle::Orthogonal,
        RoutingStyle::Polyline,
        RoutingStyle::Octilinear,
        RoutingStyle::Curved,
    ];
    let alignments = [Alignment::Top, Alignment::Center, Alignment::Bottom];
    let policies = [
        LayerAssignment::Optimal,
        LayerAssignment::Topmost,
        LayerAssignment::TightTree,
        LayerAssignment::Bfs,
        LayerAssignment::FromSketch,
    ];
    for trial in 0..60usize {
        let n = 2 + rng.below(10);
        let m = rng.below(18);
        let mut g = Graph::new();
        for i in 0..n {
            let w = 24.0 + rng.below(9) as f64 * 12.0;
            let h = 18.0 + rng.below(4) as f64 * 10.0;
            g.add_node(Node::new(
                format!("n{i}"),
                Point::new(rng.range_f64(-150.0, 150.0), rng.range_f64(-100.0, 100.0)),
                w,
                h,
            ));
        }
        for _ in 0..m {
            if n < 2 {
                break;
            }
            let s = rng.below(n);
            let t = rng.below(n);
            let mut e = Edge::new(s, t);
            if rng.below(4) == 0 {
                e.directed = false;
            }
            if rng.below(2) == 0 {
                e.labels.push(EdgeLabel::new("L", 14.0, 10.0));
            }
            g.add_edge_with(e);
        }
        let mut o = default_options();
        o.hierarchical.routing = routings[rng.below(routings.len())];
        o.hierarchical.layer_assignment = policies[rng.below(policies.len())];
        o.hierarchical.layer_alignment = alignments[rng.below(alignments.len())];
        o.hierarchical.symmetric_placement = rng.below(2) == 0;
        o.hierarchical.grid = rng.below(4) == 0;
        o.hierarchical.grid_spacing = 20.0;
        o.hierarchical.from_sketch = rng.below(5) == 0;
        o.hierarchical.layout_components_separately = rng.below(2) == 0;
        o.hierarchical.automatic_edge_grouping = rng.below(5) == 0;
        o.hierarchical.automatic_bus_routing = rng.below(6) == 0;
        o.hierarchical.edge_labeling = rng.below(3) == 0;
        o.hierarchical.consider_node_labels = rng.below(3) == 0;
        o.hierarchical.component_arrangement = match rng.below(5) {
            0 => ComponentStyle::SingleRow,
            1 => ComponentStyle::SingleColumn,
            2 => ComponentStyle::PackedCircle,
            3 => ComponentStyle::CompactRectangle,
            _ => ComponentStyle::PackedRectangle,
        };
        o.node_distance = 24.0 + rng.below(4) as f64 * 8.0;
        o.layer_distance = 36.0 + rng.below(4) as f64 * 12.0;

        let mut g1 = g.clone();
        let label = format!(
            "trial {trial}: n={n} m={m} routing={:?} policy={:?} align={:?}",
            o.hierarchical.routing, o.hierarchical.layer_assignment, o.hierarchical.layer_alignment
        );
        let res = apply_layout(&mut g1, LayoutKind::Hierarchical, &o);
        assert!(res.is_ok(), "{label}: layout failed: {res:?}");
        assert_structurally_clean(&g1, &label);
        assert_all_routed(&g1, &label);
        assert!(
            route_endpoint_issues(&g1, 1.0, false).is_empty(),
            "{label}: endpoint issues {:?}",
            route_endpoint_issues(&g1, 1.0, false)
        );
        assert!(
            route_node_crossings(&g1, 0.5).is_empty(),
            "{label}: route/node crossings {:?}",
            route_node_crossings(&g1, 0.5)
        );
        if o.hierarchical.routing == RoutingStyle::Orthogonal {
            assert!(
                non_orthogonal_edges(&g1, 0.75).is_empty(),
                "{label}: non-orthogonal edges {:?}",
                non_orthogonal_edges(&g1, 0.75)
            );
        }
        if o.hierarchical.routing == RoutingStyle::Octilinear {
            for (e, edge) in g1.edges.iter().enumerate() {
                assert!(
                    route_is_octilinear(&edge.route),
                    "{label}: edge {e} not octilinear: {:?}",
                    edge.route
                );
            }
        }
        // Deterministic re-run.
        let mut g2 = g.clone();
        apply_layout(&mut g2, LayoutKind::Hierarchical, &o).unwrap();
        assert_eq!(g1, g2, "{label}: non-deterministic output");
    }
}

#[test]
fn flowchart_random_graphs_are_robust_across_options() {
    let mut rng = Rng::new(424_242);
    let dirs = [
        BranchDirection::DirectionWithTheFlow,
        BranchDirection::DirectionFlatwise,
        BranchDirection::DirectionLeftInFlow,
        BranchDirection::DirectionRightInFlow,
        BranchDirection::DirectionUndefined,
    ];
    let label_pool = ["Yes", "No", " yes ", "NO", "Approve", "Reject", ""];
    for trial in 0..50usize {
        let n = 2 + rng.below(10);
        let mut g = Graph::new();
        for i in 0..n {
            let style = match rng.below(3) {
                0 => "com.raphit.flowchart.decision",
                1 => "com.raphit.flowchart.process",
                _ => "com.raphit.flowchart.terminator",
            };
            let w = 60.0 + rng.below(4) as f64 * 20.0;
            let h = 30.0 + rng.below(3) as f64 * 16.0;
            g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h).with_style(style));
        }
        let m = rng.below(16);
        for _ in 0..m {
            let s = rng.below(n);
            let t = rng.below(n);
            let mut e = Edge::new(s, t);
            let text = label_pool[rng.below(label_pool.len())];
            if !text.is_empty() {
                e.labels.push(EdgeLabel::new(text, 20.0, 12.0));
            }
            g.add_edge_with(e);
        }
        let mut o = default_options();
        o.flowchart.positive_branch_direction = dirs[rng.below(dirs.len())];
        o.flowchart.negative_branch_direction = dirs[rng.below(dirs.len())];
        o.flowchart.allow_flatwise_edges = rng.below(5) != 0;
        o.flowchart.in_edge_grouping = match rng.below(3) {
            0 => InEdgeGrouping::All,
            1 => InEdgeGrouping::Optimized,
            _ => InEdgeGrouping::None,
        };
        o.flowchart.minimum_node_distance = 20.0 + rng.below(3) as f64 * 10.0;
        o.flowchart.minimum_edge_distance = 8.0 + rng.below(3) as f64 * 6.0;
        o.layer_distance = 36.0 + rng.below(3) as f64 * 12.0;
        let label = format!(
            "flowchart trial {trial}: n={n} m={m} pos={:?} neg={:?} flat={}",
            o.flowchart.positive_branch_direction,
            o.flowchart.negative_branch_direction,
            o.flowchart.allow_flatwise_edges
        );
        let mut g1 = g.clone();
        let res = apply_layout(&mut g1, LayoutKind::Flowchart, &o);
        assert!(res.is_ok(), "{label}: layout failed: {res:?}");
        assert_structurally_clean(&g1, &label);
        assert_all_routed(&g1, &label);
        assert!(
            route_endpoint_issues(&g1, 1.0, false).is_empty(),
            "{label}: endpoint issues {:?}",
            route_endpoint_issues(&g1, 1.0, false)
        );
        assert!(
            non_orthogonal_edges(&g1, 0.75).is_empty(),
            "{label}: non-orthogonal edges {:?}",
            non_orthogonal_edges(&g1, 0.75)
        );
        assert!(
            route_node_crossings(&g1, 0.5).is_empty(),
            "{label}: route/node crossings {:?}",
            route_node_crossings(&g1, 0.5)
        );
        let mut g2 = g.clone();
        apply_layout(&mut g2, LayoutKind::Flowchart, &o).unwrap();
        assert_eq!(g1, g2, "{label}: non-deterministic output");
    }
}

#[test]
fn sbgn_random_grouped_graphs_are_robust() {
    let mut rng = Rng::new(707_070);
    let styles = [
        "com.raphit.sbgn.Process",
        "com.raphit.sbgn.Macromolecule",
        "com.raphit.sbgn.SimpleChemical",
        "com.raphit.sbgn.Phenotype",
    ];
    for trial in 0..30usize {
        let mut g = Graph::new();
        let mut nodes: Vec<usize> = Vec::new();
        // top-level leaves
        for k in 0..4 {
            let style = styles[rng.below(2)];
            let w = 50.0 + rng.below(3) as f64 * 20.0;
            let h = 28.0 + rng.below(2) as f64 * 12.0;
            let i = g.add_node(sbgn_node(
                &format!("t{k}"),
                style.trim_start_matches("com.raphit.sbgn."),
                w,
                h,
            ));
            nodes.push(i);
        }
        // a couple of groups
        let group_count = 1 + rng.below(2);
        for gg in 0..group_count {
            let complex = rng.below(2) == 0;
            let mut grp_node = Node::group(format!("g{gg}"), Point::ZERO, 120.0, 80.0);
            if complex {
                grp_node.style = Some("com.raphit.sbgn.Complex".to_string());
            }
            let grp = g.add_node(grp_node);
            nodes.push(grp);
            let child_count = 2 + rng.below(2);
            for c in 0..child_count {
                let style = styles[rng.below(styles.len())];
                let w = 40.0 + rng.below(3) as f64 * 20.0;
                let h = 24.0 + rng.below(2) as f64 * 12.0;
                let ch = g.add_child(
                    grp,
                    sbgn_node(
                        &format!("g{gg}c{c}"),
                        style.trim_start_matches("com.raphit.sbgn."),
                        w,
                        h,
                    ),
                );
                nodes.push(ch);
            }
        }
        // a nested group inside the first group
        if let Some(&grp) = nodes.iter().find(|&&i| g.nodes[i].group) {
            let nested = g.add_child(
                grp,
                Node::group("nested".to_string(), Point::ZERO, 100.0, 70.0)
                    .with_style("com.raphit.sbgn.Complex"),
            );
            let ch = g.add_child(nested, sbgn_node("nested_c", "Macromolecule", 60.0, 30.0));
            nodes.push(nested);
            nodes.push(ch);
        }
        // random edges among any nodes (including groups and self loops)
        let m = rng.below(16);
        for _ in 0..m {
            let s = nodes[rng.below(nodes.len())];
            let t = nodes[rng.below(nodes.len())];
            let mut e = Edge::new(s, t);
            e.directed = rng.below(4) != 0;
            g.add_edge_with(e);
        }
        let mut o = default_options();
        o.sbgn.use_orthogonal_style = rng.below(4) == 0;
        o.sbgn.minimum_node_distance = 20.0 + rng.below(3) as f64 * 10.0;
        o.sbgn.fix_content_of_complexes = rng.below(2) == 0;
        o.layer_distance = 36.0 + rng.below(3) as f64 * 12.0;
        let label = format!(
            "sbgn trial {trial}: nodes={} edges={} orth={} fix={}",
            g.nodes.len(),
            g.edges.len(),
            o.sbgn.use_orthogonal_style,
            o.sbgn.fix_content_of_complexes
        );
        let mut g1 = g.clone();
        let res = apply_layout(&mut g1, LayoutKind::Sbgn, &o);
        assert!(res.is_ok(), "{label}: layout failed: {res:?}");
        assert_structurally_clean(&g1, &label);
        assert_all_routed(&g1, &label);
        assert!(
            group_containment_violations(&g1, 0.0).is_empty(),
            "{label}: group containment violations {:?}",
            group_containment_violations(&g1, 0.0)
        );
        assert!(
            route_endpoint_issues(&g1, 1.0, false).is_empty(),
            "{label}: endpoint issues {:?}",
            route_endpoint_issues(&g1, 1.0, false)
        );
        let crossings = route_node_crossings(&g1, 0.5);
        assert!(
            crossings.is_empty(),
            "{label}: route/node crossings {crossings:?}"
        );
        if o.sbgn.use_orthogonal_style {
            assert!(
                non_orthogonal_edges(&g1, 0.75).is_empty(),
                "{label}: non-orthogonal edges in orthogonal style {:?}",
                non_orthogonal_edges(&g1, 0.75)
            );
        }
        let mut g2 = g.clone();
        apply_layout(&mut g2, LayoutKind::Sbgn, &o).unwrap();
        assert_eq!(g1, g2, "{label}: non-deterministic output");
    }
}
