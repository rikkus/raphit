//! Integration tests for the tree, balloon and radial layout families.
//!
//! All tests go through the public `apply_layout` entry point so that the
//! central orientation handling, validation and dispatch are exercised as well.

use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

use raphit::validation::{
    group_containment_violations, node_overlaps, non_orthogonal_edges, route_endpoint_issues,
    route_node_crossings, structural_issues,
};
use raphit::{
    apply_layout, CenterPolicy, Graph, LayoutKind, LayoutOptions, Node, NodeLabel, Point,
    RadialCircleAssignment, RadialRouting, RootPolicy, RoutingStyle, TreeLayoutStyle,
};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn node(id: &str, x: f64, y: f64, w: f64, h: f64) -> Node {
    Node::new(id, Point::new(x, y), w, h)
}

/// Deterministic "sketch" initial position for node `i`.
fn sketch_pos(i: usize) -> (f64, f64) {
    ((i % 7) as f64 * 37.0 - 90.0, (i % 5) as f64 * 29.0 - 60.0)
}

fn make_graph(n: usize, edges: &[(usize, usize)], variable_sizes: bool) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        let (x, y) = sketch_pos(i);
        let (w, h) = if variable_sizes {
            (
                60.0 + ((i * 17) % 5) as f64 * 22.0,
                24.0 + ((i * 13) % 4) as f64 * 16.0,
            )
        } else {
            (70.0, 36.0)
        };
        g.add_node(node(&format!("n{i}"), x, y, w, h));
    }
    for &(a, b) in edges {
        g.add_edge(a, b);
    }
    g
}

fn path_edges(n: usize) -> Vec<(usize, usize)> {
    (0..n.saturating_sub(1)).map(|i| (i, i + 1)).collect()
}

fn binary_edges(depth: usize) -> Vec<(usize, usize)> {
    let n = (1usize << depth) - 1;
    let mut edges = Vec::new();
    for i in 0..n {
        let l = 2 * i + 1;
        let r = 2 * i + 2;
        if l < n {
            edges.push((i, l));
        }
        if r < n {
            edges.push((i, r));
        }
    }
    edges
}

fn star_edges(k: usize) -> Vec<(usize, usize)> {
    (1..=k).map(|i| (0, i)).collect()
}

fn general_edges(n: usize) -> Vec<(usize, usize)> {
    // A deterministic connected general graph: spanning path + cycle + chords.
    let mut edges = path_edges(n);
    if n >= 3 {
        edges.push((n - 1, 0));
    }
    for i in 0..n.saturating_sub(3) {
        if i % 3 == 0 {
            edges.push((i, i + 2));
        } else if i % 3 == 1 {
            edges.push((i, i + 3));
        }
    }
    edges.sort_unstable();
    edges.dedup();
    edges
}

fn apply(g: &Graph, kind: LayoutKind, options: &LayoutOptions) -> Graph {
    let mut copy = g.clone();
    apply_layout(&mut copy, kind, options)
        .unwrap_or_else(|e| panic!("{kind:?} layout failed: {e}"));
    copy
}

fn assert_structural(g: &Graph, label: &str) {
    let issues = structural_issues(g, 0.75);
    assert!(issues.is_empty(), "{label}: structural issues: {issues:#?}");
    assert!(
        node_overlaps(g, 0.75).is_empty(),
        "{label}: overlaps {:?}",
        node_overlaps(g, 0.75)
    );
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(
            n.center.is_finite(),
            "{label}: node {i} center not finite: {:?}",
            n.center
        );
        assert!(
            n.width.is_finite() && n.height.is_finite() && n.width > 0.0 && n.height > 0.0,
            "{label}: bad size"
        );
    }
    for (i, e) in g.edges.iter().enumerate() {
        for p in &e.route {
            assert!(p.is_finite(), "{label}: edge {i} route not finite: {p:?}");
        }
    }
}

fn assert_boundary_routes(g: &Graph, label: &str) {
    let bad = route_endpoint_issues(g, 1.0, true);
    assert!(bad.is_empty(), "{label}: route endpoint issues: {bad:?}");
    for (i, e) in g.edges.iter().enumerate() {
        assert!(
            e.route.len() >= 2,
            "{label}: edge {i} has no explicit route ({:?})",
            e.route
        );
    }
}

fn assert_no_tree_crossings(g: &Graph, label: &str) {
    let cross = route_node_crossings(g, 0.5);
    assert!(cross.is_empty(), "{label}: route/node crossings: {cross:?}");
}

fn assert_same_layout(a: &Graph, b: &Graph, label: &str) {
    let ja = serde_json::to_string(a).unwrap();
    let jb = serde_json::to_string(b).unwrap();
    assert_eq!(ja, jb, "{label}: layout is not deterministic");
}

fn radius(g: &Graph, i: usize) -> f64 {
    g.nodes[i].center.distance(Point::ZERO)
}

fn angle(g: &Graph, i: usize) -> f64 {
    g.nodes[i].center.y.atan2(g.nodes[i].center.x)
}

fn norm_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= TAU;
    }
    while a < -PI {
        a += TAU;
    }
    a
}

/// Undirected BFS from `root` on the graph's edge list (ignoring directions).
fn graph_bfs(g: &Graph, root: usize) -> Vec<usize> {
    let n = g.nodes.len();
    let mut adj = vec![Vec::new(); n];
    for e in &g.edges {
        if e.source != e.target {
            adj[e.source].push(e.target);
            adj[e.target].push(e.source);
        }
    }
    for a in &mut adj {
        a.sort_unstable();
        a.dedup();
    }
    let mut dist = vec![usize::MAX; n];
    let mut q = VecDeque::new();
    dist[root] = 0;
    q.push_back(root);
    while let Some(u) = q.pop_front() {
        for &v in &adj[u] {
            if dist[v] == usize::MAX {
                dist[v] = dist[u] + 1;
                q.push_back(v);
            }
        }
    }
    dist
}

/// Rooted view of a tree given undirected parent edges.
struct Rooted {
    children: Vec<Vec<usize>>,
    depth: Vec<usize>,
}

fn root_tree(n: usize, edges: &[(usize, usize)], root: usize) -> Rooted {
    let mut adj = vec![Vec::new(); n];
    for &(a, b) in edges {
        adj[a].push(b);
        adj[b].push(a);
    }
    let mut parent = vec![None; n];
    let mut depth = vec![usize::MAX; n];
    let mut children = vec![Vec::new(); n];
    let mut order = Vec::new();
    let mut seen = vec![false; n];
    let mut q = VecDeque::new();
    q.push_back(root);
    seen[root] = true;
    depth[root] = 0;
    while let Some(u) = q.pop_front() {
        order.push(u);
        for &v in &adj[u] {
            if !seen[v] {
                seen[v] = true;
                parent[v] = Some(u);
                depth[v] = depth[u] + 1;
                children[u].push(v);
                q.push_back(v);
            }
        }
    }
    let _ = (order, parent);
    Rooted { children, depth }
}

fn subtree_nodes(r: &Rooted, v: usize) -> Vec<usize> {
    let mut out = Vec::new();
    let mut stack = vec![v];
    while let Some(u) = stack.pop() {
        out.push(u);
        for &c in &r.children[u] {
            stack.push(c);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Tree > Directed
// ---------------------------------------------------------------------------

#[test]
fn tree_directed_layers_and_all_orientations() {
    let n = 15;
    let edges = binary_edges(4);
    assert_eq!(n, edges.len() + 1);
    let base = make_graph(n, &edges, true);
    let r = root_tree(n, &edges, 0);
    for orientation in raphit::Orientation::ALL {
        let mut opts = LayoutOptions::default();
        opts.orientation = orientation;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        let label = format!("tree {orientation:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        assert_no_tree_crossings(&g, &label);
        // Parent before child along the requested main flow axis.
        for &(p, c) in &edges {
            let (pp, cc) = (g.nodes[p].center, g.nodes[c].center);
            match orientation {
                raphit::Orientation::TopToBottom => {
                    assert!(cc.y > pp.y + 1.0, "{label}: {p}->{c} not downward")
                }
                raphit::Orientation::BottomToTop => {
                    assert!(cc.y < pp.y - 1.0, "{label}: {p}->{c} not upward")
                }
                raphit::Orientation::LeftToRight => {
                    assert!(cc.x > pp.x + 1.0, "{label}: {p}->{c} not rightward")
                }
                raphit::Orientation::RightToLeft => {
                    assert!(cc.x < pp.x - 1.0, "{label}: {p}->{c} not leftward")
                }
            }
        }
    }
    // Canonical TTB: all nodes at the same depth share a layer (same y).
    let g = apply(&base, LayoutKind::TreeDirected, &LayoutOptions::default());
    for i in 0..n {
        for j in 0..n {
            if r.depth[i] == r.depth[j] {
                assert!(
                    (g.nodes[i].center.y - g.nodes[j].center.y).abs() < 1e-6,
                    "depth {} nodes on different y",
                    r.depth[i]
                );
            }
        }
    }
    // Siblings stay in the same layer and ordered left-to-right by initial x
    // (from_sketch default true).
    let mut opts = LayoutOptions::default();
    opts.tree.from_sketch = false;
    let g2 = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_eq!(g.nodes[1].center.y, g.nodes[2].center.y);
    assert_eq!(g2.nodes[1].center.y, g2.nodes[2].center.y);
    assert_structural(&g2, "tree from_sketch=false");
}

#[test]
fn tree_directed_root_policies() {
    let n = 7;
    let edges = path_edges(n);
    let base = make_graph(n, &edges, false);

    let cases: Vec<(RootPolicy, Option<Vec<usize>>, usize)> = vec![
        (RootPolicy::DirectedRoot, None, 0),
        (RootPolicy::CenterRoot, None, 3),
        (RootPolicy::WeightedCenterRoot, None, 3),
        (RootPolicy::SelectedRoot, Some(vec![5]), 5),
    ];
    for (policy, sel, expected_root) in cases {
        let mut opts = LayoutOptions::default();
        opts.tree.root_policy = policy;
        if let Some(sel) = sel {
            opts.selected_nodes = sel;
        }
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        assert_structural(&g, &format!("root policy {policy:?}"));
        let min_y = g
            .nodes
            .iter()
            .map(|n| n.center.y)
            .fold(f64::INFINITY, f64::min);
        let root = (0..n)
            .find(|&i| (g.nodes[i].center.y - min_y).abs() < 1e-6)
            .unwrap();
        assert_eq!(root, expected_root, "root policy {policy:?}");
        // Children of the root are below it; every edge flows downward in TTB.
        for &(a, b) in &edges {
            let (ya, yb) = (g.nodes[a].center.y, g.nodes[b].center.y);
            assert!((ya - yb).abs() > 1.0, "path edge should span layers");
        }
    }
}

#[test]
fn tree_directed_from_sketch_sibling_order() {
    let mut base = Graph::new();
    // Root plus three children; initial x order is n2, n3, n1.
    base.add_node(node("n0", 0.0, 0.0, 60.0, 30.0));
    base.add_node(node("n1", 200.0, 120.0, 60.0, 30.0));
    base.add_node(node("n2", -100.0, 120.0, 60.0, 30.0));
    base.add_node(node("n3", 50.0, 120.0, 60.0, 30.0));
    // Insertion (BFS) order is n1, n2, n3.
    base.add_edge(0, 1);
    base.add_edge(0, 2);
    base.add_edge(0, 3);

    let mut opts = LayoutOptions::default();
    opts.tree.from_sketch = true;
    let g = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g, "sketch tree");
    let mut order: Vec<usize> = vec![1, 2, 3];
    order.sort_by(|&a, &b| {
        g.nodes[a]
            .center
            .x
            .partial_cmp(&g.nodes[b].center.x)
            .unwrap()
    });
    assert_eq!(
        order,
        vec![2, 3, 1],
        "from_sketch must preserve initial x order of siblings"
    );

    let mut opts = LayoutOptions::default();
    opts.tree.from_sketch = false;
    let g2 = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g2, "non-sketch tree");
    let mut order2: Vec<usize> = vec![1, 2, 3];
    order2.sort_by(|&a, &b| {
        g2.nodes[a]
            .center
            .x
            .partial_cmp(&g2.nodes[b].center.x)
            .unwrap()
    });
    assert_eq!(
        order2,
        vec![1, 2, 3],
        "without sketch the edge/BFS order is used"
    );
}

#[test]
fn tree_directed_child_placement_policies() {
    // Root 0; leaf 1; chain 0 -> 2 -> 3.
    let edges = vec![(0, 1), (0, 2), (2, 3)];
    let base = make_graph(4, &edges, false);

    // Siblings in same layer: 1 and 2 share layer 1, 3 is on layer 2.
    let g = apply(&base, LayoutKind::TreeDirected, &LayoutOptions::default());
    assert_structural(&g, "siblings policy");
    assert!((g.nodes[1].center.y - g.nodes[2].center.y).abs() < 1e-6);
    assert!(g.nodes[0].center.y < g.nodes[2].center.y);
    assert!(g.nodes[2].center.y < g.nodes[3].center.y);

    // All leaves in the same layer: leaves 1 and 3 are bottom-aligned.
    let mut opts = LayoutOptions::default();
    opts.tree.child_placement = raphit::ChildPlacement::AllLeavesSameLayer;
    let g = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g, "all leaves policy");
    assert!(
        (g.nodes[1].center.y - g.nodes[3].center.y).abs() < 1e-6,
        "leaves must share the last layer"
    );
    assert!(g.nodes[0].center.y < g.nodes[2].center.y && g.nodes[2].center.y < g.nodes[3].center.y);

    // Enforce global layering: nodes at the same depth share a layer again.
    let mut opts = LayoutOptions::default();
    opts.tree.child_placement = raphit::ChildPlacement::AllLeavesSameLayer;
    opts.tree.enforce_global_layering = true;
    let g = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g, "enforced layering");
    assert!((g.nodes[1].center.y - g.nodes[2].center.y).abs() < 1e-6);
    assert!(g.nodes[2].center.y < g.nodes[3].center.y);

    // Leaves stacked left / right / both for a star.
    let star = make_graph(6, &star_edges(5), false);
    for (placement, left, right) in [
        (raphit::ChildPlacement::LeavesStackedLeft, true, false),
        (raphit::ChildPlacement::LeavesStackedRight, false, true),
        (raphit::ChildPlacement::LeavesStacked, true, true),
    ] {
        let mut opts = LayoutOptions::default();
        opts.tree.from_sketch = false;
        opts.tree.child_placement = placement;
        let g = apply(&star, LayoutKind::TreeDirected, &opts);
        let label = format!("stacked {placement:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        assert_no_tree_crossings(&g, &label);
        assert!(
            non_orthogonal_edges(&g, 0.01).is_empty(),
            "{label}: stacked leaves need bus-style orthogonal edges"
        );
        let root_x = g.nodes[0].center.x;
        let mut ys: Vec<f64> = (1..6).map(|i| g.nodes[i].center.y).collect();
        ys.sort_by(|a, b| a.partial_cmp(b).unwrap());
        ys.dedup_by(|a, b| (*a - *b).abs() < 0.5);
        assert_eq!(ys.len(), 5, "{label}: leaves should be vertically stacked");
        if left {
            assert!(
                (1..6).any(|i| g.nodes[i].center.x < root_x - 1.0),
                "{label}: missing left leaf"
            );
        }
        if right {
            assert!(
                (1..6).any(|i| g.nodes[i].center.x > root_x + 1.0),
                "{label}: missing right leaf"
            );
        }
        if placement != raphit::ChildPlacement::LeavesStacked {
            let xs: Vec<f64> = (1..6).map(|i| g.nodes[i].center.x).collect();
            let spread = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                - xs.iter().cloned().fold(f64::INFINITY, f64::min);
            assert!(
                spread < 1e-6,
                "{label}: one-sided stack should be a single x column"
            );
        }
    }
}

#[test]
fn tree_directed_child_alignment() {
    let mut base = Graph::new();
    base.add_node(node("root", 0.0, 0.0, 60.0, 30.0));
    base.add_node(node("a", 0.0, 0.0, 60.0, 20.0));
    base.add_node(node("b", 0.0, 0.0, 60.0, 40.0));
    base.add_node(node("c", 0.0, 0.0, 60.0, 80.0));
    for i in 1..4 {
        base.add_edge(0, i);
    }
    let cases = [
        (raphit::Alignment::Top, 0usize),
        (raphit::Alignment::Center, 1usize),
        (raphit::Alignment::Bottom, 2usize),
    ];
    for (align, mode) in cases {
        let mut opts = LayoutOptions::default();
        opts.tree.child_alignment = align;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        assert_structural(&g, &format!("alignment {align:?}"));
        let vals: Vec<f64> = (1..4)
            .map(|i| match mode {
                0 => g.nodes[i].center.y - g.nodes[i].height * 0.5, // top border
                1 => g.nodes[i].center.y,                           // center
                _ => g.nodes[i].center.y + g.nodes[i].height * 0.5, // bottom border
            })
            .collect();
        for v in &vals[1..] {
            assert!(
                (v - vals[0]).abs() < 1e-6,
                "alignment {align:?}: borders {vals:?} not aligned"
            );
        }
    }
}

#[test]
fn tree_directed_port_styles_and_straight_routes() {
    // Root with three children, some child sizes differing.
    let mut base = Graph::new();
    base.add_node(node("root", 0.0, 0.0, 120.0, 40.0));
    for i in 1..4 {
        base.add_node(node(&format!("c{i}"), 0.0, 0.0, 70.0, 30.0));
        base.add_edge(0, i);
    }
    for style in [
        raphit::PortStyle::NodeCentered,
        raphit::PortStyle::BorderCentered,
        raphit::PortStyle::BorderDistributed,
        raphit::PortStyle::ConsiderPortConstraints,
    ] {
        let mut opts = LayoutOptions::default();
        opts.tree.from_sketch = false;
        opts.tree.port_style = style;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        let label = format!("port style {style:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        for ei in 0..3 {
            let r = &g.edges[ei].route;
            let src = &g.nodes[g.edges[ei].source];
            let dst = &g.nodes[g.edges[ei].target];
            match style {
                raphit::PortStyle::BorderCentered => {
                    assert!(
                        (r.first().unwrap().x - src.center.x).abs() < 1e-6,
                        "{label}: border-centered source port"
                    );
                    assert!(
                        (r.last().unwrap().x - dst.center.x).abs() < 1e-6,
                        "{label}: border-centered target port"
                    );
                }
                raphit::PortStyle::BorderDistributed
                | raphit::PortStyle::ConsiderPortConstraints => {
                    // Ports spread along the bottom border, not all at the centre.
                    let xs: Vec<f64> = (0..3)
                        .map(|e| g.edges[e].route.first().unwrap().x)
                        .collect();
                    assert!(
                        xs.iter().any(|x| (x - src.center.x).abs() > 1e-6),
                        "{label}: distributed ports should not all be centred"
                    );
                }
                raphit::PortStyle::NodeCentered => {
                    // Source point lies on the centre-to-centre line.
                    let sc = src.center;
                    let tc = dst.center;
                    let dir = tc - sc;
                    let v = *r.first().unwrap() - sc;
                    let cross = dir.cross(v).abs();
                    assert!(
                        cross <= 1e-3 * dir.length().max(1.0),
                        "{label}: node-centred port must follow centre line"
                    );
                }
            }
        }
    }
}

#[test]
fn tree_directed_orthogonal_bus_routing() {
    let mut edges = binary_edges(4);
    // A few non-tree chords to exercise the orthogonal non-tree router.
    edges.push((3, 5));
    edges.push((4, 6));
    edges.push((7, 10));
    let base = make_graph(15, &edges, true);
    for (orthogonal_flag, routing) in [
        (true, RoutingStyle::Straight),
        (false, RoutingStyle::Orthogonal),
    ] {
        let mut opts = LayoutOptions::default();
        opts.tree.orthogonal_edge_routing = orthogonal_flag;
        opts.tree.routing = routing;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        let label = format!("orthogonal tree flag={orthogonal_flag} routing={routing:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        assert!(
            non_orthogonal_edges(&g, 0.01).is_empty(),
            "{label}: non-orthogonal edges {:?}",
            non_orthogonal_edges(&g, 0.01)
        );
        let crossings = route_node_crossings(&g, 0.5);
        assert!(
            crossings.is_empty(),
            "{label}: route/node crossings {crossings:?}"
        );
    }
}

#[test]
fn tree_directed_non_tree_routing_styles() {
    let n = 12;
    let edges = general_edges(n);
    let base = make_graph(n, &edges, true);
    for routing in [
        RoutingStyle::Straight,
        RoutingStyle::Organic,
        RoutingStyle::Orthogonal,
        RoutingStyle::Bundled,
        RoutingStyle::Polyline,
        RoutingStyle::Curved,
    ] {
        let mut opts = LayoutOptions::default();
        opts.tree.routing = routing;
        opts.tree.bundling_strength = 0.8;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        let label = format!("tree routing {routing:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        let g2 = apply(&base, LayoutKind::TreeDirected, &opts);
        assert_same_layout(&g, &g2, &label);
        if routing == RoutingStyle::Orthogonal {
            assert!(
                non_orthogonal_edges(&g, 0.01).is_empty(),
                "{label}: non-orthogonal route"
            );
            let cross = route_node_crossings(&g, 0.5);
            assert!(cross.is_empty(), "{label}: crossings {cross:?}");
        }
        if routing == RoutingStyle::Bundled {
            assert!(
                g.edges.iter().any(|e| e.route.len() > 3),
                "{label}: bundled routes should be sampled curves"
            );
        }
    }
}

#[test]
fn tree_directed_general_and_dag_fallback() {
    // DAG with multiple parents and sources.
    let edges = vec![
        (0, 2),
        (1, 2),
        (2, 3),
        (2, 4),
        (3, 5),
        (4, 5),
        (0, 1),
        (1, 3),
    ];
    let base = make_graph(6, &edges, true);
    for allow_multi in [true, false] {
        let mut opts = LayoutOptions::default();
        opts.tree.allow_multi_parent = allow_multi;
        opts.tree.routing = RoutingStyle::Orthogonal;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        let label = format!("DAG tree allow_multi={allow_multi}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        assert!(
            non_orthogonal_edges(&g, 0.01).is_empty(),
            "{label}: non-orthogonal"
        );
        let cross = route_node_crossings(&g, 0.5);
        assert!(cross.is_empty(), "{label}: crossings {cross:?}");
        let g2 = apply(&base, LayoutKind::TreeDirected, &opts);
        assert_same_layout(&g, &g2, &label);
    }
    // Directed cycle: must still produce a valid spanning-tree layout.
    let cycle = make_graph(5, &[(0, 1), (1, 2), (2, 3), (3, 4), (4, 0), (0, 2)], false);
    let g = apply(&cycle, LayoutKind::TreeDirected, &LayoutOptions::default());
    assert_structural(&g, "cycle tree fallback");
    assert_boundary_routes(&g, "cycle tree fallback");
}

#[test]
fn tree_hv_compact_and_balloon_styles() {
    let n = 15;
    let edges = binary_edges(4);
    let base = make_graph(n, &edges, true);

    // Horizontal-Vertical style: orthogonal bus tree edges.
    let mut opts = LayoutOptions::default();
    opts.tree.style = TreeLayoutStyle::HorizontalVertical;
    opts.tree.routing = RoutingStyle::Orthogonal;
    opts.selected_nodes = vec![1, 2];
    let g = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g, "HV style");
    assert_boundary_routes(&g, "HV style");
    assert!(
        non_orthogonal_edges(&g, 0.01).is_empty(),
        "HV style: non-orthogonal edges"
    );
    let cross = route_node_crossings(&g, 0.5);
    assert!(cross.is_empty(), "HV style crossings {cross:?}");

    // Compact style with two different aspect ratio targets.
    let mut g_a = None;
    let mut g_b = None;
    for (ratio, slot) in [(0.5, &mut g_a), (2.0, &mut g_b)] {
        let mut opts = LayoutOptions::default();
        opts.tree.style = TreeLayoutStyle::Compact;
        opts.tree.compact_aspect_ratio = ratio;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        assert_structural(&g, &format!("compact ratio {ratio}"));
        assert_boundary_routes(&g, &format!("compact ratio {ratio}"));
        let cross = route_node_crossings(&g, 0.5);
        assert!(
            cross.is_empty(),
            "compact ratio {ratio}: crossings {cross:?}"
        );
        *slot = Some(g);
    }
    assert_ne!(
        g_a.unwrap().nodes[1].center,
        g_b.unwrap().nodes[1].center,
        "compact aspect ratio should affect placement"
    );

    let mut opts = LayoutOptions::default();
    opts.tree.style = TreeLayoutStyle::Compact;
    opts.tree.use_aspect_ratio = true;
    let g = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g, "compact use_aspect_ratio");

    // Tree dialog's balloon sub-style.
    let mut opts = LayoutOptions::default();
    opts.tree.style = TreeLayoutStyle::Balloon;
    let g = apply(&base, LayoutKind::TreeDirected, &opts);
    assert_structural(&g, "tree balloon sub-style");
    assert_boundary_routes(&g, "tree balloon sub-style");
}

#[test]
fn tree_minimum_first_and_last_segment_lengths() {
    let n = 15;
    let edges = binary_edges(4);
    let base = make_graph(n, &edges, true);
    for (style, orthogonal) in [
        (TreeLayoutStyle::Directed, true),
        (TreeLayoutStyle::HorizontalVertical, false),
    ] {
        let mut opts = LayoutOptions::default();
        opts.tree.style = style;
        opts.tree.orthogonal_edge_routing = orthogonal;
        opts.tree.min_first_segment_length = 25.0;
        opts.tree.min_last_segment_length = 30.0;
        let g = apply(&base, LayoutKind::TreeDirected, &opts);
        let label = format!("min segments {style:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        assert!(
            non_orthogonal_edges(&g, 0.01).is_empty(),
            "{label}: non-orthogonal"
        );
        for (i, e) in g.edges.iter().enumerate() {
            let first = e.route[0].distance(e.route[1]);
            let last = e.route[e.route.len() - 2].distance(e.route[e.route.len() - 1]);
            assert!(
                first >= 25.0 - 1e-6,
                "{label}: edge {i} first segment {first} < 25"
            );
            assert!(
                last >= 30.0 - 1e-6,
                "{label}: edge {i} last segment {last} < 30"
            );
        }
    }

    // Bus alignment shifts the horizontal bus within the layer gap.
    let mut top = LayoutOptions::default();
    top.tree.orthogonal_edge_routing = true;
    top.tree.edge_bus_alignment = raphit::Alignment::Top;
    top.tree.min_first_segment_length = 5.0;
    top.tree.min_last_segment_length = 5.0;
    let g_top = apply(&base, LayoutKind::TreeDirected, &top);
    let mut bottom = top.clone();
    bottom.tree.edge_bus_alignment = raphit::Alignment::Bottom;
    let g_bottom = apply(&base, LayoutKind::TreeDirected, &bottom);
    let mean_first = |g: &Graph| -> f64 {
        g.edges
            .iter()
            .filter(|e| e.route.len() >= 4)
            .map(|e| e.route[0].distance(e.route[1]))
            .sum::<f64>()
            / g.edges.iter().filter(|e| e.route.len() >= 4).count().max(1) as f64
    };
    assert!(
        mean_first(&g_top) < mean_first(&g_bottom),
        "Top bus alignment should use shorter first segments"
    );
}

// ---------------------------------------------------------------------------
// Tree > Balloon
// ---------------------------------------------------------------------------

#[test]
fn balloon_tree_invariants() {
    let n = 15;
    let edges = binary_edges(4);
    let base = make_graph(n, &edges, true);
    let r = root_tree(n, &edges, 0);
    let mut opts = LayoutOptions::default();
    opts.balloon.from_sketch = false;
    opts.balloon.routing = RoutingStyle::Organic;
    let g = apply(&base, LayoutKind::TreeBalloon, &opts);
    assert_structural(&g, "balloon binary");
    assert_boundary_routes(&g, "balloon binary");
    assert!(radius(&g, 0) < 1e-6, "root must sit at the origin");
    // Parent-child distance respects minimal edge length.
    let min_edge = opts.balloon.minimal_edge_length;
    for &(p, c) in &edges {
        let d = g.nodes[p].center.distance(g.nodes[c].center);
        assert!(
            d >= min_edge - 1e-6,
            "edge {p}->{c} is too short: {d} < {min_edge}"
        );
    }
    // Children lie in a wedge of preferred_child_wedge around the parent's
    // radial direction (root included; root wedge defaults to 360).
    let child_wedge = opts.balloon.preferred_child_wedge_degrees.to_radians() * 0.5 + 1e-7;
    let root_wedge = opts.balloon.preferred_root_wedge_degrees.to_radians() * 0.5 + 1e-7;
    let root_angle = -PI * 0.5;
    for v in 0..n {
        let pa = if v == 0 { root_angle } else { angle(&g, v) };
        let wedge = if v == 0 { root_wedge } else { child_wedge };
        for &c in &r.children[v] {
            let delta = norm_angle(angle(&g, c) - pa);
            assert!(
                delta.abs() <= wedge,
                "child {c} of {v} deviates {} > {wedge}",
                delta.abs()
            );
        }
    }
    // Root-child subtrees occupy disjoint nested angular sectors (unwrapped
    // around the root's wedge start).
    let start = -PI * 0.5 - PI;
    let mut intervals: Vec<(f64, f64, usize)> = Vec::new();
    for &c in &r.children[0] {
        let nodes = subtree_nodes(&r, c);
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for u in nodes {
            let t = (angle(&g, u) - start).rem_euclid(TAU);
            lo = lo.min(t);
            hi = hi.max(t);
        }
        intervals.push((lo, hi, c));
    }
    intervals.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    for w in intervals.windows(2) {
        assert!(
            w[0].1 <= w[1].0 + 1e-6,
            "balloon subtrees overlap in angle: {:?} {:?}",
            w[0],
            w[1]
        );
    }
    // Deterministic rerun.
    let g2 = apply(&base, LayoutKind::TreeBalloon, &opts);
    assert_same_layout(&g, &g2, "balloon determinism");
}

#[test]
fn balloon_root_policies() {
    let n = 7;
    let edges = path_edges(n);
    let base = make_graph(n, &edges, false);
    let cases: Vec<(RootPolicy, Option<Vec<usize>>, usize)> = vec![
        (RootPolicy::DirectedRoot, None, 0),
        (RootPolicy::CenterRoot, None, 3),
        (RootPolicy::WeightedCenterRoot, None, 3),
        (RootPolicy::SelectedRoot, Some(vec![5]), 5),
    ];
    for (policy, sel, expected) in cases {
        let mut opts = LayoutOptions::default();
        opts.balloon.root_policy = policy;
        if let Some(sel) = sel {
            opts.selected_nodes = sel;
        }
        let g = apply(&base, LayoutKind::TreeBalloon, &opts);
        let label = format!("balloon root {policy:?}");
        assert_structural(&g, &label);
        let at_origin: Vec<usize> = (0..n).filter(|&i| radius(&g, i) < 1e-6).collect();
        assert_eq!(at_origin, vec![expected], "{label}: root at origin");
    }
}

#[test]
fn balloon_wedge_and_spacing_options() {
    let n = 15;
    let edges = binary_edges(4);
    let base = make_graph(n, &edges, true);
    let _r = root_tree(n, &edges, 0);

    // Preferred root wedge 180 restricts the whole drawing to a half plane.
    let mut opts = LayoutOptions::default();
    opts.balloon.preferred_root_wedge_degrees = 180.0;
    opts.balloon.preferred_child_wedge_degrees = 120.0;
    let g = apply(&base, LayoutKind::TreeBalloon, &opts);
    assert_structural(&g, "balloon root wedge 180");
    let start = -PI * 0.5 - PI * 0.5;
    for i in 1..n {
        let t = (angle(&g, i) - start).rem_euclid(TAU);
        assert!(t <= PI + 1e-6, "node {i} outside root wedge: t={t}");
    }
    // With a full root wedge the drawing spans more than half a circle.
    let mut opts_full = LayoutOptions::default();
    opts_full.balloon.preferred_root_wedge_degrees = 360.0;
    let g_full = apply(&base, LayoutKind::TreeBalloon, &opts_full);
    let start_full = -PI * 0.5 - PI;
    let ts: Vec<f64> = (1..n)
        .map(|i| (angle(&g_full, i) - start_full).rem_euclid(TAU))
        .collect();
    assert!(
        ts.iter().cloned().fold(0.0, f64::max) > PI,
        "full root wedge should use more than one half"
    );

    // Preferred child wedge bounds the angular spread of a node's children.
    // Root 0 has a single child 1; node 1 has four leaf children (2..5).
    let fan = make_graph(6, &[(0, 1), (1, 2), (1, 3), (1, 4), (1, 5)], false);
    let mut spreads = Vec::new();
    for deg in [50.0_f64, 140.0] {
        let mut opts = LayoutOptions::default();
        opts.balloon.from_sketch = false;
        opts.balloon.preferred_child_wedge_degrees = deg;
        let g = apply(&fan, LayoutKind::TreeBalloon, &opts);
        assert_structural(&g, &format!("balloon child wedge {deg}"));
        let pa = angle(&g, 1);
        let deltas: Vec<f64> = (2..6).map(|i| norm_angle(angle(&g, i) - pa)).collect();
        let spread = (deltas.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
            - deltas.iter().cloned().fold(f64::INFINITY, f64::min))
        .to_degrees();
        assert!(spread <= deg + 1e-3, "wedge {deg}: spread {spread}");
        spreads.push(spread);
    }
    assert!(
        spreads[1] > spreads[0] + 1.0,
        "larger preferred child wedge should fan out more: {spreads:?}"
    );

    // Minimal edge length is a lower bound and scales the drawing.
    let mut small = LayoutOptions::default();
    small.balloon.minimal_edge_length = 40.0;
    let g_small = apply(&base, LayoutKind::TreeBalloon, &small);
    let mut big = LayoutOptions::default();
    big.balloon.minimal_edge_length = 180.0;
    let g_big = apply(&base, LayoutKind::TreeBalloon, &big);
    for &(p, c) in &edges {
        assert!(g_small.nodes[p].center.distance(g_small.nodes[c].center) >= 40.0 - 1e-6);
        assert!(g_big.nodes[p].center.distance(g_big.nodes[c].center) >= 180.0 - 1e-6);
    }
    let max_small = (0..n).map(|i| radius(&g_small, i)).fold(0.0, f64::max);
    let max_big = (0..n).map(|i| radius(&g_big, i)).fold(0.0, f64::max);
    assert!(
        max_big > max_small,
        "larger minimal edge length should enlarge the drawing"
    );
    assert_structural(&g_small, "balloon min edge 40");
    assert_structural(&g_big, "balloon min edge 180");

    // Compactness factor > 1 stretches the target edge length.
    let mut compact = LayoutOptions::default();
    compact.balloon.compactness_factor = 2.0;
    let g_compact = apply(&base, LayoutKind::TreeBalloon, &compact);
    assert_structural(&g_compact, "balloon compactness 2");
    let max_compact = (0..n).map(|i| radius(&g_compact, i)).fold(0.0, f64::max);
    let max_base = (0..n).map(|i| radius(&g_full, i)).fold(0.0, f64::max);
    assert!(
        max_compact >= max_base - 1e-6,
        "compactness should not shrink the drawing"
    );

    // Interleaving changes the radii and remains valid.
    let mut inter = LayoutOptions::default();
    inter.balloon.place_children_interleaved = true;
    let g_inter = apply(&base, LayoutKind::TreeBalloon, &inter);
    assert_structural(&g_inter, "balloon interleaved");
    assert_boundary_routes(&g_inter, "balloon interleaved");
    assert_ne!(g_inter.nodes[2].center, g_full.nodes[2].center);

    // allow_overlaps must be accepted without panics.
    let mut overlaps = LayoutOptions::default();
    overlaps.balloon.allow_overlaps = true;
    overlaps.balloon.minimal_edge_length = 10.0;
    let g_over = apply(&base, LayoutKind::TreeBalloon, &overlaps);
    for &(p, c) in &edges {
        assert!(g_over.nodes[p].center.distance(g_over.nodes[c].center) >= 10.0 - 1e-6);
    }
    assert!(g_over.nodes.iter().all(|nn| nn.center.is_finite()));
}

#[test]
fn balloon_from_sketch_and_chain_straightening() {
    // Star with leaves whose initial angles are in reverse insertion order.
    let mut base = Graph::new();
    base.add_node(node("root", 0.0, 0.0, 50.0, 30.0));
    // Insertion order is 1,2,3,4 but initial angles are descending by id:
    // n1=-30, n2=-60, n3=-100, n4=-150.
    for (i, deg) in [(-30.0_f64), (-60.0), (-100.0), (-150.0)]
        .iter()
        .enumerate()
    {
        let a = deg.to_radians();
        base.add_node(node(
            &format!("n{}", i + 1),
            100.0 * a.cos(),
            100.0 * a.sin(),
            50.0,
            28.0,
        ));
    }
    for i in 1..5 {
        base.add_edge(0, i);
    }
    let mut opts = LayoutOptions::default();
    opts.balloon.from_sketch = true;
    opts.balloon.preferred_child_wedge_degrees = 300.0;
    let g = apply(&base, LayoutKind::TreeBalloon, &opts);
    assert_structural(&g, "balloon sketch star");
    let start = -PI * 0.5 - PI;
    let t = |g: &Graph, i: usize| (angle(g, i) - start).rem_euclid(TAU);
    let mut order: Vec<usize> = (1..5).collect();
    order.sort_by(|&a, &b| t(&g, a).partial_cmp(&t(&g, b)).unwrap());
    assert_eq!(
        order,
        vec![4, 3, 2, 1],
        "from_sketch should follow the original circular order"
    );

    let mut opts = LayoutOptions::default();
    opts.balloon.from_sketch = false;
    opts.balloon.preferred_child_wedge_degrees = 300.0;
    let g = apply(&base, LayoutKind::TreeBalloon, &opts);
    let mut order: Vec<usize> = (1..5).collect();
    order.sort_by(|&a, &b| t(&g, a).partial_cmp(&t(&g, b)).unwrap());
    assert_eq!(
        order,
        vec![1, 2, 3, 4],
        "without sketch the BFS order is used"
    );

    // Straighten chains: a skewed chain is either collinear (straightened) or
    // follows the sketch direction (not straightened).
    let mut chain = Graph::new();
    chain.add_node(node("r", 0.0, 0.0, 40.0, 30.0));
    chain.add_node(node("c", 30.0, 90.0, 40.0, 30.0)); // ~71.6 degrees
    chain.add_node(node("d", 120.0, 100.0, 40.0, 30.0));
    chain.add_node(node("e", 180.0, 20.0, 40.0, 30.0));
    chain.add_edge(0, 1);
    chain.add_edge(1, 2);
    chain.add_edge(2, 3);
    let mut opts = LayoutOptions::default();
    opts.balloon.from_sketch = true;
    opts.balloon.straighten_chains = true;
    opts.balloon.preferred_root_wedge_degrees = 360.0;
    opts.balloon.preferred_child_wedge_degrees = 340.0;
    let g_straight = apply(&chain, LayoutKind::TreeBalloon, &opts);
    assert_structural(&g_straight, "balloon straightened chain");
    let cross = g_straight.nodes[1]
        .center
        .cross(g_straight.nodes[2].center)
        .abs();
    assert!(
        cross < 1e-3,
        "chain should be straight when straighten_chains=true, cross={cross}"
    );
    let cross2 = g_straight.nodes[2]
        .center
        .cross(g_straight.nodes[3].center)
        .abs();
    assert!(cross2 < 1e-3, "chain node 3 should be straight too");

    let mut opts = LayoutOptions::default();
    opts.balloon.from_sketch = true;
    opts.balloon.straighten_chains = false;
    opts.balloon.preferred_root_wedge_degrees = 360.0;
    opts.balloon.preferred_child_wedge_degrees = 340.0;
    let g_skew = apply(&chain, LayoutKind::TreeBalloon, &opts);
    assert_structural(&g_skew, "balloon sketch chain");
    let cross = g_skew.nodes[1].center.cross(g_skew.nodes[2].center).abs();
    assert!(cross > 1e-3, "with straighten_chains=false and from_sketch=true the sketch direction should bend the chain");
}

#[test]
fn balloon_general_graph_routing_and_labels() {
    let n = 14;
    let edges = general_edges(n);
    let base = make_graph(n, &edges, true);
    for routing in [
        RoutingStyle::Straight,
        RoutingStyle::Organic,
        RoutingStyle::Orthogonal,
        RoutingStyle::Bundled,
    ] {
        let mut opts = LayoutOptions::default();
        opts.balloon.routing = routing;
        opts.balloon.bundling_strength = 0.7;
        let g = apply(&base, LayoutKind::TreeBalloon, &opts);
        let label = format!("balloon general {routing:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        let g2 = apply(&base, LayoutKind::TreeBalloon, &opts);
        assert_same_layout(&g, &g2, &label);
        if routing == RoutingStyle::Orthogonal {
            // Tree edges remain straight radial segments; at most n-1 edges
            // (the spanning-tree edges) may be non-orthogonal.
            let nonorth = non_orthogonal_edges(&g, 0.01);
            assert!(
                nonorth.len() <= n - 1,
                "{label}: too many non-orthogonal edges {nonorth:?}"
            );
        }
        if routing == RoutingStyle::Bundled {
            assert!(
                g.edges.iter().any(|e| e.route.len() > 3),
                "{label}: bundled routes should be sampled curves"
            );
        }
    }

    // Node labels: horizontal, ray-like at leaves, consider position.
    let mut labelled = base.clone();
    for i in 0..n {
        labelled.nodes[i]
            .labels
            .push(NodeLabel::new(format!("L{i}"), 24.0, 14.0).with_offset(5.0, -7.0));
    }
    for (style, kind) in [
        (raphit::NodeLabelingStyle::Horizontal, "horizontal"),
        (raphit::NodeLabelingStyle::RayLikeLeaves, "ray"),
        (raphit::NodeLabelingStyle::ConsiderPosition, "consider"),
    ] {
        let mut opts = LayoutOptions::default();
        opts.balloon.node_labeling = style;
        opts.balloon.from_sketch = false;
        opts.balloon.routing = RoutingStyle::Straight;
        let g = apply(&labelled, LayoutKind::TreeBalloon, &opts);
        let label = format!("balloon labels {kind}");
        assert_structural(&g, &label);
        match style {
            raphit::NodeLabelingStyle::Horizontal => {
                for node in &g.nodes {
                    let l = &node.labels[0];
                    assert!(
                        (l.dx).abs() < 1e-9 && (l.dy).abs() < 1e-9,
                        "{label}: label not centred"
                    );
                }
            }
            raphit::NodeLabelingStyle::ConsiderPosition => {
                for node in &g.nodes {
                    let l = &node.labels[0];
                    assert!(
                        (l.dx - 5.0).abs() < 1e-9 && (l.dy + 7.0).abs() < 1e-9,
                        "{label}: position should be preserved"
                    );
                }
            }
            raphit::NodeLabelingStyle::RayLikeLeaves => {
                // At least some leaf labels must be placed outside their node.
                let mut outside = 0;
                for node in &g.nodes {
                    let l = &node.labels[0];
                    let lr = l.rect(node.center);
                    let nr = node.rect();
                    if !lr.overlaps(&nr) {
                        outside += 1;
                    }
                }
                assert!(
                    outside > 0,
                    "{label}: ray-like labels should be outside leaf nodes"
                );
            }
            _ => {}
        }
    }

    // Edge labels can be placed explicitly.
    let mut label_base = base.clone();
    for e in &mut label_base.edges {
        e.labels.push(raphit::EdgeLabel::new("el", 20.0, 12.0));
    }
    let mut opts = LayoutOptions::default();
    opts.balloon.place_edge_labels = true;
    let g = apply(&label_base, LayoutKind::TreeBalloon, &opts);
    assert_structural(&g, "balloon edge labels");
    for e in &g.edges {
        let l = e.labels.first().expect("edge label kept");
        let p = l.position.expect("edge label position must be set");
        assert!(p.is_finite());
    }
}

// ---------------------------------------------------------------------------
// Radial
// ---------------------------------------------------------------------------

#[test]
fn radial_center_policies() {
    // Directed path 0 -> 1 -> ... -> 6.
    let n = 7;
    let edges = path_edges(n);
    let base = make_graph(n, &edges, false);

    let mut opts = LayoutOptions::default();
    opts.radial.center_policy = CenterPolicy::Directed;
    let g = apply(&base, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial directed center");
    let origin: Vec<usize> = (0..n).filter(|&i| radius(&g, i) < 1e-6).collect();
    assert_eq!(
        origin,
        vec![0],
        "Directed policy should choose the indegree-zero node"
    );

    for policy in [CenterPolicy::Centrality, CenterPolicy::WeightedCentrality] {
        let mut opts = LayoutOptions::default();
        opts.radial.center_policy = policy;
        let g = apply(&base, LayoutKind::Radial, &opts);
        assert_structural(&g, &format!("radial center {policy:?}"));
        let origin: Vec<usize> = (0..n).filter(|&i| radius(&g, i) < 1e-6).collect();
        assert_eq!(
            origin,
            vec![3],
            "{policy:?} should choose the middle of the path"
        );
    }

    // Selected single node.
    let mut opts = LayoutOptions::default();
    opts.radial.center_policy = CenterPolicy::SelectedNodes;
    opts.selected_nodes = vec![2];
    let g = apply(&base, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial selected center");
    let origin: Vec<usize> = (0..n).filter(|&i| radius(&g, i) < 1e-6).collect();
    assert_eq!(origin, vec![2]);

    // Multiple selected nodes: all on the innermost circle.
    let mut opts = LayoutOptions::default();
    opts.radial.center_policy = CenterPolicy::SelectedNodes;
    opts.selected_nodes = vec![1, 4];
    let g = apply(&base, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial multi selected center");
    let r1 = radius(&g, 1);
    let r4 = radius(&g, 4);
    assert!(
        (r1 - r4).abs() < 1e-6 && r1 > 1e-3,
        "selected nodes share the innermost circle: {r1} {r4}"
    );
    for i in 0..n {
        assert!(
            radius(&g, i) >= r1 - 1e-6,
            "node {i} lies inside the innermost circle"
        );
    }
    assert!(g.nodes[1].center.distance(g.nodes[4].center) > 0.0);

    // A star: centrality and weighted centrality choose the hub.
    let star = make_graph(7, &star_edges(6), false);
    for policy in [CenterPolicy::Centrality, CenterPolicy::WeightedCentrality] {
        let mut opts = LayoutOptions::default();
        opts.radial.center_policy = policy;
        let g = apply(&star, LayoutKind::Radial, &opts);
        assert_structural(&g, &format!("star center {policy:?}"));
        assert!(
            radius(&g, 0) < 1e-6,
            "{policy:?}: hub should be at origin for a star"
        );
    }
}

#[test]
fn radial_bfs_circle_assignment_and_spacing() {
    let n = 14;
    let mut edges = binary_edges(4)
        .into_iter()
        .filter(|&(_, b)| b < n)
        .collect::<Vec<_>>();
    // Add same-layer chords to exercise general graphs (BFS distances remain).
    edges.push((3, 5));
    edges.push((4, 6));
    edges.push((7, 9));
    edges.sort_unstable();
    edges.dedup();
    let base = make_graph(n, &edges, true);

    let mut opts = LayoutOptions::default();
    opts.radial.circle_assignment = RadialCircleAssignment::DistanceFromCenter;
    opts.radial.min_circle_distance = 90.0;
    opts.radial.min_node_distance = 18.0;
    let g = apply(&base, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial BFS");
    assert_boundary_routes(&g, "radial BFS");

    // Find the innermost node (center) and group nodes by BFS distance from it.
    let center = (0..n)
        .min_by(|&a, &b| radius(&g, a).partial_cmp(&radius(&g, b)).unwrap())
        .unwrap();
    assert!(
        radius(&g, center) < 1e-6,
        "single center node must be at the origin"
    );
    let dist = graph_bfs(&g, center);
    for i in 0..n {
        for j in 0..n {
            if dist[i] == dist[j] {
                assert!(
                    (radius(&g, i) - radius(&g, j)).abs() < 1e-6,
                    "BFS distance {i},{j}: radii differ"
                );
            }
        }
    }
    let mut max_dist = 0usize;
    for i in 0..n {
        max_dist = max_dist.max(dist[i]);
    }
    let mut ring_r = vec![f64::NAN; max_dist + 1];
    for i in 0..n {
        ring_r[dist[i]] = radius(&g, i);
    }
    for l in 1..ring_r.len() {
        assert!(ring_r[l].is_finite() && ring_r[l - 1].is_finite());
        assert!(
            ring_r[l] - ring_r[l - 1] >= 90.0 - 1e-6,
            "circle {l} too close to previous: {} vs {}",
            ring_r[l],
            ring_r[l - 1]
        );
    }
    // Nodes on the same circle respect min_node_distance (centre distance is at
    // least the node radii + gap, certainly at least the gap).
    for i in 0..n {
        for j in (i + 1)..n {
            if dist[i] == dist[j] && dist[i] > 0 {
                let d = g.nodes[i].center.distance(g.nodes[j].center);
                assert!(d >= 18.0 - 1e-6, "same-ring nodes {i},{j} too close: {d}");
            }
        }
    }
}

#[test]
fn radial_hierarchic_and_dendrogram_circle_assignment() {
    // A K4-like graph: BFS would put several neighbours on the same ring, but
    // Hierarchic must place every edge between different circles.
    let k4 = make_graph(4, &[(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)], false);
    let mut opts = LayoutOptions::default();
    opts.radial.circle_assignment = RadialCircleAssignment::Hierarchic;
    let g = apply(&k4, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial hierarchic K4");
    for e in &g.edges {
        let (ra, rb) = (radius(&g, e.source), radius(&g, e.target));
        assert!(
            (ra - rb).abs() > 1e-6,
            "Hierarchic must not connect nodes on the same circle: {ra} vs {rb} for edge {}->{}",
            e.source,
            e.target
        );
    }

    // Tree: Hierarchic gives the same layering as BFS (parent before child).
    let tree_edges = vec![(0, 1), (0, 2), (2, 3), (2, 4), (4, 5)];
    let tree = make_graph(6, &tree_edges, false);
    let g = apply(&tree, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial hierarchic tree");
    for &(p, c) in &tree_edges {
        assert!(
            radius(&g, c) > radius(&g, p) + 1e-6,
            "parent {p} must be inside child {c}"
        );
    }

    // Dendrogram: all leaves sit on the outermost circle and every internal
    // node is inside all of its children.
    let mut dopts = LayoutOptions::default();
    dopts.radial.circle_assignment = RadialCircleAssignment::Dendrogram;
    let dg = apply(&tree, LayoutKind::Radial, &dopts);
    assert_structural(&dg, "radial dendrogram tree");
    let r = root_tree(6, &tree_edges, 0);
    let max_r = (0..6).map(|i| radius(&dg, i)).fold(0.0, f64::max);
    for i in 0..6 {
        if r.children[i].is_empty() {
            assert!(
                (radius(&dg, i) - max_r).abs() < 1e-6,
                "leaf {i} must be on outermost circle"
            );
        } else {
            assert!(
                radius(&dg, i) < max_r - 1e-6,
                "internal node {i} must be inside the leaves"
            );
            for &c in &r.children[i] {
                assert!(
                    radius(&dg, c) > radius(&dg, i) + 1e-6,
                    "internal {i} before child {c}"
                );
            }
        }
    }
}

#[test]
fn radial_sectors_ordering_and_max_child_sector() {
    // Balanced tree with root 0 at origin (Directed policy).
    let n = 15;
    let edges = binary_edges(4);
    let base = make_graph(n, &edges, true);
    let r = root_tree(n, &edges, 0);

    let mut opts = LayoutOptions::default();
    opts.radial.center_policy = CenterPolicy::Directed;
    opts.radial.max_child_sector_degrees = 180.0;
    let g = apply(&base, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial sectors");
    assert!(radius(&g, 0) < 1e-6, "root 0 must be at origin");
    let root_angle = -PI * 0.5;
    let half = 90.0_f64.to_radians();
    for v in 0..n {
        let pa = if v == 0 { root_angle } else { angle(&g, v) };
        let mut prev = f64::NEG_INFINITY;
        for &c in &r.children[v] {
            let ca = angle(&g, c);
            let delta = norm_angle(ca - pa);
            assert!(
                delta.abs() <= half + 1e-6,
                "child {c} of {v} outside max child sector: {delta}"
            );
            if v != 0 {
                assert!(
                    ca >= prev - 1e-9,
                    "children of {v} should keep BFS order by angle"
                );
                prev = ca;
            }
        }
    }
    // Root children with from_sketch=false follow BFS order (left to right by angle).
    let ch = &r.children[0];
    for w in ch.windows(2) {
        assert!(angle(&g, w[0]) <= angle(&g, w[1]) + 1e-9);
    }

    // A narrower maximal sector shrinks each node's child fan.
    let mut narrow = LayoutOptions::default();
    narrow.radial.max_child_sector_degrees = 90.0;
    let gn = apply(&base, LayoutKind::Radial, &narrow);
    assert_structural(&gn, "radial narrow sector");
    for v in 0..n {
        let kids = &r.children[v];
        if kids.len() < 2 {
            continue;
        }
        let pa = if v == 0 { root_angle } else { angle(&gn, v) };
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &c in kids {
            let d = norm_angle(angle(&gn, c) - pa);
            lo = lo.min(d);
            hi = hi.max(d);
        }
        assert!(
            hi - lo <= 90.0_f64.to_radians() + 1e-6,
            "node {v} child fan exceeds 90 degrees: {}",
            (hi - lo).to_degrees()
        );
    }

    // from_sketch determines the angular order of root children.
    let mut star = Graph::new();
    star.add_node(node("root", 0.0, 0.0, 50.0, 30.0));
    for (i, deg) in [-30.0_f64, -80.0, -130.0, -160.0].iter().enumerate() {
        let a = deg.to_radians();
        star.add_node(node(
            &format!("n{}", i + 1),
            100.0 * a.cos(),
            100.0 * a.sin(),
            50.0,
            28.0,
        ));
    }
    for i in 1..5 {
        star.add_edge(0, i);
    }
    let mut opts = LayoutOptions::default();
    opts.radial.from_sketch = true;
    opts.radial.max_child_sector_degrees = 180.0;
    let gs = apply(&star, LayoutKind::Radial, &opts);
    assert_structural(&gs, "radial sketch star");
    let mut order: Vec<usize> = (1..5).collect();
    order.sort_by(|&a, &b| angle(&gs, a).partial_cmp(&angle(&gs, b)).unwrap());
    assert_eq!(
        order,
        vec![4, 3, 2, 1],
        "from_sketch radial should use initial angle order"
    );

    let mut opts = LayoutOptions::default();
    opts.radial.from_sketch = false;
    opts.radial.max_child_sector_degrees = 180.0;
    let gf = apply(&star, LayoutKind::Radial, &opts);
    let mut order: Vec<usize> = (1..5).collect();
    order.sort_by(|&a, &b| angle(&gf, a).partial_cmp(&angle(&gf, b)).unwrap());
    assert_eq!(
        order,
        vec![1, 2, 3, 4],
        "without sketch radial uses BFS order"
    );
}

#[test]
fn radial_routing_styles_and_smoothness() {
    let n = 14;
    let edges = general_edges(n);
    let base = make_graph(n, &edges, true);

    let mut straight_opts = LayoutOptions::default();
    straight_opts.radial.routing = RadialRouting::Straight;
    let g_straight = apply(&base, LayoutKind::Radial, &straight_opts);
    assert_structural(&g_straight, "radial straight");
    assert_boundary_routes(&g_straight, "radial straight");
    assert!(
        g_straight.edges.iter().all(|e| e.route.len() == 2),
        "straight routes must be 2-point polylines"
    );

    for routing in [
        RadialRouting::Arc,
        RadialRouting::Curved,
        RadialRouting::RadialPolyline,
        RadialRouting::Bundled,
    ] {
        let mut opts = LayoutOptions::default();
        opts.radial.routing = routing;
        opts.radial.edge_smoothness = 0.5;
        opts.radial.bundling_strength = 0.8;
        let g = apply(&base, LayoutKind::Radial, &opts);
        let label = format!("radial routing {routing:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        let g2 = apply(&base, LayoutKind::Radial, &opts);
        assert_same_layout(&g, &g2, &label);
        if routing != RadialRouting::Bundled {
            for (i, e) in g.edges.iter().enumerate() {
                assert!(
                    e.route.len() > g_straight.edges[i].route.len(),
                    "{label}: edge {i} {} routing should have more segments than straight ({} vs {})",
                    routing as u8,
                    e.route.len(),
                    g_straight.edges[i].route.len()
                );
            }
        } else {
            assert!(
                g.edges.iter().any(|e| e.route.len() > 2),
                "{label}: bundled routes should be curves"
            );
        }
    }

    // Higher smoothness -> more points in arc routes.
    let mut low = LayoutOptions::default();
    low.radial.routing = RadialRouting::Arc;
    low.radial.edge_smoothness = 0.1;
    let g_low = apply(&base, LayoutKind::Radial, &low);
    let mut high = LayoutOptions::default();
    high.radial.routing = RadialRouting::Arc;
    high.radial.edge_smoothness = 1.0;
    let g_high = apply(&base, LayoutKind::Radial, &high);
    for i in 0..g_low.edges.len() {
        assert!(
            g_high.edges[i].route.len() > g_low.edges[i].route.len(),
            "edge {i}: smoothness should increase bend count"
        );
    }

    // Bundling strength pulls routes closer to the component center.
    let mut b0 = LayoutOptions::default();
    b0.radial.routing = RadialRouting::Bundled;
    b0.radial.bundling_strength = 0.0;
    let g_b0 = apply(&base, LayoutKind::Radial, &b0);
    let mut b1 = LayoutOptions::default();
    b1.radial.routing = RadialRouting::Bundled;
    b1.radial.bundling_strength = 1.0;
    let g_b1 = apply(&base, LayoutKind::Radial, &b1);
    let mut d0 = 0.0;
    let mut d1 = 0.0;
    for (e0, e1) in g_b0.edges.iter().zip(g_b1.edges.iter()) {
        // Only edges with both endpoints away from the centre.
        let a = g_b0.nodes[e0.source].center;
        let b = g_b0.nodes[e0.target].center;
        if a.length() < 10.0 || b.length() < 10.0 {
            continue;
        }
        for p in e0
            .route
            .iter()
            .skip(1)
            .take(e0.route.len().saturating_sub(2))
        {
            d0 += p.length();
        }
        for p in e1
            .route
            .iter()
            .skip(1)
            .take(e1.route.len().saturating_sub(2))
        {
            d1 += p.length();
        }
    }
    assert!(
        d1 < d0,
        "bundling strength should pull routes toward the center: {d1} vs {d0}"
    );
}

#[test]
fn radial_degenerate_forest_and_selection() {
    // Empty graph for all three layouts.
    let empty = Graph::new();
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let mut g = empty.clone();
        let rep = apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert_eq!(rep.effective, kind);
        assert!(g.nodes.is_empty());
    }

    // Singleton.
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let mut g = Graph::new();
        g.add_node(node("only", 123.0, -45.0, 80.0, 40.0));
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert_structural(&g, &format!("singleton {kind:?}"));
        if kind == LayoutKind::TreeBalloon || kind == LayoutKind::Radial {
            assert!(
                radius(&g, 0) < 1e-6,
                "{kind:?}: single node must be at the origin"
            );
        }
    }

    // Two nodes with one edge.
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let base = make_graph(2, &[(0, 1)], true);
        let mut g = base.clone();
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert_structural(&g, &format!("two nodes {kind:?}"));
        assert_boundary_routes(&g, &format!("two nodes {kind:?}"));
    }

    // Parallel edges and a self-loop.
    let mut weird = Graph::new();
    weird.add_node(node("a", 0.0, 0.0, 70.0, 36.0));
    weird.add_node(node("b", 100.0, 0.0, 70.0, 36.0));
    weird.add_node(node("c", 200.0, 0.0, 70.0, 36.0));
    weird.add_edge(0, 1);
    weird.add_edge(0, 1);
    weird.add_edge(1, 2);
    weird.add_edge(0, 0);
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let mut g = weird.clone();
        apply_layout(&mut g, kind, &LayoutOptions::default())
            .unwrap_or_else(|e| panic!("{kind:?} on parallel/self-loop failed: {e}"));
        assert_structural(&g, &format!("parallel/self-loop {kind:?}"));
        assert_boundary_routes(&g, &format!("parallel/self-loop {kind:?}"));
    }

    // Forest with three components of different sizes.
    let mut forest = Graph::new();
    let mut offset = 0usize;
    let specs: [&[(usize, usize)]; 3] = [&[(0, 1), (1, 2), (0, 3)], &[(0, 1), (1, 2)], &[(0, 1)]];
    for (ci, spec) in specs.iter().enumerate() {
        let base = make_graph(spec.len() + 1, spec, true);
        for i in 0..base.nodes.len() {
            let mut n = base.nodes[i].clone();
            n.id = format!("c{ci}n{i}");
            n.center = Point::new(1000.0 * ci as f64 + i as f64 * 25.0, i as f64 * 17.0);
            forest.add_node(n);
        }
        for e in &base.edges {
            forest.add_edge(offset + e.source, offset + e.target);
        }
        offset += base.nodes.len();
    }
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let g = apply(&forest, kind, &LayoutOptions::default());
        let label = format!("forest {kind:?}");
        assert_structural(&g, &label);
        assert_boundary_routes(&g, &label);
        // Every component must occupy its own region: no overlaps are already
        // checked, but verify the drawings are not stacked on top of each other.
        let bounds0 = g.bounds_of(&(0..4).collect::<Vec<_>>());
        let bounds1 = g.bounds_of(&(4..7).collect::<Vec<_>>());
        let bounds2 = g.bounds_of(&(7..9).collect::<Vec<_>>());
        assert!(
            !bounds0.overlaps(&bounds1)
                && !bounds0.overlaps(&bounds2)
                && !bounds1.overlaps(&bounds2)
        );
    }

    // Radial Selected Nodes policy + selected_only subset layout.
    let mut selected_graph = Graph::new();
    for i in 0..4 {
        selected_graph.add_node(node(&format!("s{i}"), 60.0 * i as f64, 0.0, 70.0, 36.0));
    }
    selected_graph.add_edge(0, 1);
    selected_graph.add_edge(1, 2);
    selected_graph.add_edge(2, 3);
    selected_graph.add_edge(3, 0);
    for i in 0..3 {
        selected_graph.add_node(node(
            &format!("u{i}"),
            1000.0 + 100.0 * i as f64,
            300.0,
            70.0,
            36.0,
        ));
    }
    selected_graph.add_edge(4, 5);
    selected_graph.add_edge(5, 6);

    let mut opts = LayoutOptions::default();
    opts.radial.selected_only = true;
    opts.selected_nodes = vec![0, 1, 2, 3];
    let g = apply(&selected_graph, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial selected_only");
    for ei in 0..4 {
        assert!(
            g.edges[ei].route.len() >= 2,
            "selected edge {ei} should be routed"
        );
    }
    for ei in 4..6 {
        assert!(
            g.edges[ei].route.is_empty(),
            "unselected edge {ei} should stay untouched"
        );
    }
    for i in 4..7 {
        assert_eq!(
            g.nodes[i].center, selected_graph.nodes[i].center,
            "unselected node {i} must stay fixed"
        );
    }
    assert!(
        g.nodes[0].center.distance(selected_graph.nodes[0].center) > 1.0,
        "selected nodes should be laid out"
    );

    // Orientation is ignored by balloon and radial regardless of the request.
    let base = make_graph(7, &path_edges(7), false);
    for kind in [LayoutKind::TreeBalloon, LayoutKind::Radial] {
        let mut first: Option<String> = None;
        for orientation in raphit::Orientation::ALL {
            let mut opts = LayoutOptions::default();
            opts.orientation = orientation;
            let g = apply(&base, kind, &opts);
            let json = serde_json::to_string(&g).unwrap();
            if let Some(ref f) = first {
                assert_eq!(f, &json, "{kind:?} must ignore orientation {orientation:?}");
            } else {
                first = Some(json);
            }
        }
    }
}

#[test]
fn all_layouts_general_graph_determinism_and_bounds() {
    let n = 16;
    let edges = general_edges(n);
    let base = make_graph(n, &edges, true);
    let kinds = [
        (LayoutKind::TreeDirected, "tree"),
        (LayoutKind::TreeBalloon, "balloon"),
        (LayoutKind::Radial, "radial"),
    ];
    for (kind, name) in kinds {
        let mut opts = LayoutOptions::default();
        if kind == LayoutKind::TreeDirected {
            opts.tree.routing = RoutingStyle::Organic;
        }
        if kind == LayoutKind::TreeBalloon {
            opts.balloon.routing = RoutingStyle::Organic;
        }
        let g = apply(&base, kind, &opts);
        assert_structural(&g, &format!("general {name}"));
        assert_boundary_routes(&g, &format!("general {name}"));
        let g2 = apply(&base, kind, &opts);
        assert_same_layout(&g, &g2, &format!("general {name}"));
        // Every edge receives an explicit route; node count/order preserved.
        assert_eq!(g.nodes.len(), n);
        assert_eq!(g.edges.len(), edges.len());
        assert!(g.edges.iter().all(|e| e.route.len() >= 2));
        for (i, e) in g.edges.iter().enumerate() {
            assert_eq!(e.source, base.edges[i].source);
            assert_eq!(e.target, base.edges[i].target);
            assert_eq!(e.id, base.edges[i].id);
        }
        // Nothing gets lost: node ids and sizes unchanged.
        for i in 0..n {
            assert_eq!(g.nodes[i].id, base.nodes[i].id);
            assert_eq!(g.nodes[i].width, base.nodes[i].width);
            assert_eq!(g.nodes[i].height, base.nodes[i].height);
        }
    }
}

#[test]
fn radial_center_node_at_origin_and_smallest_ring() {
    // Star directed: center policy Centrality picks the hub; all leaves share
    // the next ring, have equal radii >= min_circle_distance.
    let star = make_graph(7, &star_edges(6), false);
    let mut opts = LayoutOptions::default();
    opts.radial.center_policy = CenterPolicy::Centrality;
    opts.radial.min_circle_distance = 120.0;
    let g = apply(&star, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial star origin");
    assert!(radius(&g, 0) < 1e-6, "hub should be at the origin");
    let leaf_r: Vec<f64> = (1..7).map(|i| radius(&g, i)).collect();
    for r in &leaf_r {
        assert!((r - leaf_r[0]).abs() < 1e-6, "all leaves on the same ring");
        assert!(
            *r >= 120.0 - 1e-6,
            "leaf ring respects min circle distance: {r}"
        );
    }
    // Leaves on the same circle are non-overlapping and separated.
    for i in 1..7 {
        for j in (i + 1)..7 {
            assert!(!g.nodes[i].rect().overlaps(&g.nodes[j].rect()));
        }
    }
    // The radial layout ignores the orientation option.
    let mut ltr = LayoutOptions::default();
    ltr.orientation = raphit::Orientation::LeftToRight;
    let g_ltr = apply(&star, LayoutKind::Radial, &ltr);
    let g_ttb = apply(&star, LayoutKind::Radial, &LayoutOptions::default());
    assert_eq!(
        serde_json::to_string(&g_ltr).unwrap(),
        serde_json::to_string(&g_ttb).unwrap()
    );
}

#[test]
fn node_types_grouping_is_accepted_and_deterministic() {
    // Nodes of the same colour should be placed consecutively where possible.
    let mut base = Graph::new();
    base.add_node(node("root", 0.0, 0.0, 60.0, 30.0).with_color("#111111"));
    let colors = [
        "#ff0000", "#00ff00", "#ff0000", "#00ff00", "#ff0000", "#00ff00",
    ];
    for (i, c) in colors.iter().enumerate() {
        base.add_node(
            node(&format!("n{}", i + 1), i as f64 * 30.0, 80.0, 60.0, 30.0).with_color(*c),
        );
        base.add_edge(0, i + 1);
    }
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let mut opts = LayoutOptions::default();
        opts.node_types = raphit::NodeTypePolicy::DefinedByColor;
        opts.tree.from_sketch = false;
        opts.balloon.from_sketch = false;
        opts.radial.from_sketch = false;
        let g = apply(&base, kind, &opts);
        assert_structural(&g, &format!("node types {kind:?}"));
        assert_boundary_routes(&g, &format!("node types {kind:?}"));
        let g2 = apply(&base, kind, &opts);
        assert_same_layout(&g, &g2, &format!("node types {kind:?}"));
        // Children of the same colour must be consecutive in the placement order.
        let mut order: Vec<usize> = (1..7).collect();
        match kind {
            LayoutKind::TreeDirected => order.sort_by(|&a, &b| {
                g.nodes[a]
                    .center
                    .x
                    .partial_cmp(&g.nodes[b].center.x)
                    .unwrap()
            }),
            LayoutKind::TreeBalloon => {
                let start = -PI * 0.5 - PI;
                order.sort_by(|&a, &b| {
                    (angle(&g, a) - start)
                        .rem_euclid(TAU)
                        .partial_cmp(&(angle(&g, b) - start).rem_euclid(TAU))
                        .unwrap()
                });
            }
            _ => order.sort_by(|&a, &b| angle(&g, a).partial_cmp(&angle(&g, b)).unwrap()),
        }
        let colors: Vec<&str> = order
            .iter()
            .map(|&i| base.nodes[i].color.as_deref().unwrap())
            .collect();
        let runs = 1 + colors.windows(2).filter(|w| w[0] != w[1]).count();
        assert_eq!(
            runs, 2,
            "same-colour children should be grouped for {kind:?}: {colors:?}"
        );
    }
}

// ---------------------------------------------------------------------------
// Extra option coverage
// ---------------------------------------------------------------------------

#[test]
fn radial_min_sector_distance_and_labels_stay_finite() {
    let n = 11;
    let edges = binary_edges(4)
        .into_iter()
        .filter(|&(_, b)| b < n)
        .collect::<Vec<_>>();
    let base = make_graph(n, &edges, true);
    let mut opts = LayoutOptions::default();
    opts.radial.circle_assignment = RadialCircleAssignment::Dendrogram;
    opts.radial.min_sector_distance = 60.0;
    opts.radial.min_node_distance = 10.0;
    let g = apply(&base, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial min sector distance");
    assert_boundary_routes(&g, "radial min sector distance");

    // Labels are preserved; RadialOptions does not expose a labeling policy.
    let mut labelled = base.clone();
    for (i, node) in labelled.nodes.iter_mut().enumerate() {
        node.labels
            .push(NodeLabel::new(format!("label{i}"), 30.0, 12.0).with_offset(0.0, 0.0));
    }
    let g = apply(&labelled, LayoutKind::Radial, &opts);
    assert_structural(&g, "radial labels preserved");
    for i in 0..n {
        assert_eq!(g.nodes[i].labels.len(), 1);
        assert_eq!(g.nodes[i].labels[0].text, format!("label{i}"));
    }
}

#[test]
fn tree_and_balloon_node_labels_survive_layout() {
    let mut base = make_graph(7, &path_edges(7), true);
    for (i, node) in base.nodes.iter_mut().enumerate() {
        node.labels
            .push(NodeLabel::new(format!("N{i}"), 20.0, 12.0));
    }
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let g = apply(&base, kind, &LayoutOptions::default());
        assert_structural(&g, &format!("labels survive {kind:?}"));
        for i in 0..7 {
            assert_eq!(g.nodes[i].labels.len(), 1);
            assert_eq!(g.nodes[i].labels[0].text, format!("N{i}"));
        }
    }
}

#[test]
fn selected_only_tree_and_balloon_keep_unselected_fixed() {
    let mut g = Graph::new();
    for i in 0..4 {
        g.add_node(node(&format!("s{i}"), 50.0 * i as f64, 0.0, 70.0, 36.0));
    }
    g.add_edge(0, 1);
    g.add_edge(1, 2);
    g.add_edge(2, 3);
    for i in 0..3 {
        g.add_node(node(
            &format!("u{i}"),
            1200.0 + 100.0 * i as f64,
            400.0,
            70.0,
            36.0,
        ));
    }
    g.add_edge(4, 5);
    g.add_edge(5, 6);

    let mut opts = LayoutOptions::default();
    opts.selected_nodes = vec![0, 1, 2, 3];
    opts.tree.act_on_selection_only = true;
    let gt = apply(&g, LayoutKind::TreeDirected, &opts);
    assert_eq!(gt.nodes[4].center, g.nodes[4].center);
    assert_eq!(gt.nodes[6].center, g.nodes[6].center);
    assert_structural(&gt, "tree selected only");

    let mut opts = LayoutOptions::default();
    opts.selected_nodes = vec![0, 1, 2, 3];
    opts.balloon.act_on_selection_only = true;
    let gb = apply(&g, LayoutKind::TreeBalloon, &opts);
    assert_eq!(gb.nodes[4].center, g.nodes[4].center);
    assert_eq!(gb.nodes[5].center, g.nodes[5].center);
    assert_structural(&gb, "balloon selected only");
}

#[test]
fn radial_edge_routes_have_border_endpoints_and_finite_geometry_all_assignments() {
    let n = 12;
    let edges = general_edges(n);
    let base = make_graph(n, &edges, true);
    for assignment in [
        RadialCircleAssignment::DistanceFromCenter,
        RadialCircleAssignment::Hierarchic,
        RadialCircleAssignment::Dendrogram,
    ] {
        for policy in [
            CenterPolicy::Directed,
            CenterPolicy::Centrality,
            CenterPolicy::WeightedCentrality,
        ] {
            let mut opts = LayoutOptions::default();
            opts.radial.circle_assignment = assignment;
            opts.radial.center_policy = policy;
            let g = apply(&base, LayoutKind::Radial, &opts);
            let label = format!("radial {assignment:?}/{policy:?}");
            assert_structural(&g, &label);
            assert_boundary_routes(&g, &label);
            let g2 = apply(&base, LayoutKind::Radial, &opts);
            assert_same_layout(&g, &g2, &label);
        }
    }
}

#[test]
fn grouped_tree_balloon_radial_are_contained() {
    let mut g = Graph::new();
    let group = g.add_node(Node::group("grp", Point::new(0.0, 0.0), 200.0, 150.0));
    let a = g.add_child(group, Node::at("a", 0.0, 0.0));
    let b = g.add_child(group, Node::at("b", 60.0, 0.0));
    let c = g.add_node(Node::at("c", 400.0, 0.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    for kind in [
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
    ] {
        let mut copy = g.clone();
        apply_layout(&mut copy, kind, &LayoutOptions::default())
            .unwrap_or_else(|e| panic!("grouped {kind:?} failed: {e}"));
        let issues = structural_issues(&copy, 0.75);
        assert!(issues.is_empty(), "grouped {kind:?}: {issues:#?}");
        assert!(
            group_containment_violations(&copy, 0.75).is_empty(),
            "grouped {kind:?}: containment"
        );
        let gr = copy.nodes[group].rect();
        assert!(gr.contains_rect_with_tolerance(&copy.nodes[a].rect(), 0.75));
        assert!(gr.contains_rect_with_tolerance(&copy.nodes[b].rect(), 0.75));
        assert_eq!(copy.nodes.len(), 4);
        assert_eq!(copy.edges.len(), 2);
    }
}
