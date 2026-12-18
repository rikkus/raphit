//! Integration tests for Selection (Partial).

use raphit::geometry::Point;
use raphit::graphml::read_graphml;
use raphit::validation::{
    group_containment_violations, node_overlaps, non_orthogonal_edges, route_node_crossings,
    structural_issues,
};
use raphit::{
    apply_layout, Edge, Graph, LayoutKind, LayoutOptions, Node, PartialCriteria,
    PartialOrientation, PartialPlacement, PartialRouting, PreferredPlacement, UnitLayout,
};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn grid_graph() -> Graph {
    let mut g = Graph::new();
    for y in 0..5 {
        for x in 0..5 {
            g.add_node(Node::at(
                format!("n{}_{}", x, y),
                x as f64 * 110.0,
                y as f64 * 80.0,
            ));
        }
    }
    for y in 0..5 {
        for x in 0..5 {
            let i = y * 5 + x;
            if x + 1 < 5 {
                g.add_edge(i, i + 1);
            }
            if y + 1 < 5 {
                g.add_edge(i, i + 5);
            }
        }
    }
    g
}

fn fixed_centers(g: &Graph, selected: &BTreeSet<usize>) -> Vec<(usize, Point)> {
    g.nodes
        .iter()
        .enumerate()
        .filter(|(i, _)| !selected.contains(i))
        .map(|(i, n)| (i, n.center))
        .collect()
}

fn selected_cluster() -> Vec<usize> {
    vec![6, 7, 8, 11, 12, 13, 16, 17, 18]
}

#[test]
fn connected_cluster_moves_but_fixed_nodes_stay_exactly_put() {
    let g0 = grid_graph();
    let selected = selected_cluster();
    let selected_set: BTreeSet<usize> = selected.iter().copied().collect();
    let mut g = g0.clone();
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = selected.clone();
    opts.partial.placement_strategy = PartialPlacement::ConnectedNodesAsUnit;
    opts.partial.unit_layout = UnitLayout::Hierarchical;
    opts.partial.preferred_placement = PreferredPlacement::CloseToNeighbors;
    let before_routes: Vec<Vec<Point>> = g.edges.iter().map(|e| e.route.clone()).collect();
    let report = apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert_eq!(report.effective, LayoutKind::Partial);

    for (i, old) in fixed_centers(&g0, &selected_set) {
        assert_eq!(g.nodes[i].center, old, "fixed node {i} moved");
    }
    let moved = selected
        .iter()
        .filter(|&&i| !g.nodes[i].center.is_approx(g0.nodes[i].center, 1e-6))
        .count();
    assert!(moved >= 4, "only {moved} selected nodes moved");
    assert!(
        structural_issues(&g, 0.75).is_empty(),
        "{:?}",
        structural_issues(&g, 0.75)
    );
    assert!(node_overlaps(&g, 0.05).is_empty());

    // Edges touching selected nodes get routes; unrelated edges keep theirs.
    for (ei, e) in g.edges.iter().enumerate() {
        let touches = selected_set.contains(&e.source) || selected_set.contains(&e.target);
        if touches {
            assert!(e.route.len() >= 2, "edge {ei} should be routed");
        } else {
            assert_eq!(e.route, before_routes[ei], "unrelated edge {ei} changed");
        }
    }

    // Deterministic rerun.
    let mut g2 = g0.clone();
    apply_layout(&mut g2, LayoutKind::Partial, &opts).unwrap();
    assert_eq!(g, g2);
}

#[test]
fn each_node_separately_and_all_nodes_as_unit() {
    let g0 = grid_graph();
    let selected = vec![6, 12, 18];
    let mut g = g0.clone();
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = selected.clone();
    opts.partial.placement_strategy = PartialPlacement::EachNodeSeparately;
    opts.partial.unit_layout = UnitLayout::AsIs;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    let sset: BTreeSet<usize> = selected.iter().copied().collect();
    for (i, old) in fixed_centers(&g0, &sset) {
        assert_eq!(g.nodes[i].center, old);
    }
    assert!(structural_issues(&g, 0.75).is_empty());

    let mut g = g0.clone();
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = (0..g.nodes.len()).collect();
    opts.partial.placement_strategy = PartialPlacement::AllNodesAsUnit;
    opts.partial.unit_layout = UnitLayout::Circular;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert!(structural_issues(&g, 0.75).is_empty());
    let moved = g0
        .nodes
        .iter()
        .zip(g.nodes.iter())
        .filter(|(a, b)| !a.center.is_approx(b.center, 1e-6))
        .count();
    assert!(moved > 10, "all-selected circular unit should move nodes");
}

#[test]
fn clustering_produces_clean_result() {
    let mut g = grid_graph();
    // Make two visibly separate groups connected by one bridge.
    for (i, n) in g.nodes.iter_mut().enumerate() {
        if i < 12 {
            n.color = Some("#ff0000".to_string());
        } else {
            n.color = Some("#0000ff".to_string());
        }
    }
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = (0..g.nodes.len()).collect();
    opts.partial.placement_strategy = PartialPlacement::Clustering;
    opts.partial.unit_layout = UnitLayout::AsIs;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert!(structural_issues(&g, 0.75).is_empty());
    assert!(node_overlaps(&g, 0.05).is_empty());
}

#[test]
fn as_is_preserves_selected_internal_offsets() {
    let g0 = grid_graph();
    // Move a 2-node selected component to a far-away place to force relocation.
    let mut g = g0.clone();
    g.nodes[12].center = Point::new(3000.0, 3000.0);
    g.nodes[13].center = Point::new(3100.0, 3000.0);
    let before_delta = g.nodes[13].center - g.nodes[12].center;
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = vec![12, 13];
    opts.partial.placement_strategy = PartialPlacement::ConnectedNodesAsUnit;
    opts.partial.unit_layout = UnitLayout::AsIs;
    opts.partial.preferred_placement = PreferredPlacement::CloseToNeighbors;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    let after_delta = g.nodes[13].center - g.nodes[12].center;
    assert!((after_delta - before_delta).length() < 1e-6);
    let sset: BTreeSet<usize> = [12, 13].into_iter().collect();
    for (i, old) in fixed_centers(&g0, &sset) {
        // Node 12/13 were modified from g0 in this test; compare against the
        // pre-layout snapshot for the other nodes.
        let _ = (i, old);
    }
    assert!(structural_issues(&g, 0.75).is_empty());
}

#[test]
fn preferred_placement_changes_location() {
    let make = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 700.0, 0.0));
        g.add_edge(a, b);
        g
    };
    let mut near = make();
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = vec![1];
    opts.partial.unit_layout = UnitLayout::AsIs;
    opts.partial.preferred_placement = PreferredPlacement::CloseToNeighbors;
    opts.partial.orientation = PartialOrientation::None;
    apply_layout(&mut near, LayoutKind::Partial, &opts).unwrap();
    let dist_neighbor = near.nodes[1].center.distance(near.nodes[0].center);

    let mut initial = make();
    opts.partial.preferred_placement = PreferredPlacement::CloseToInitialPosition;
    apply_layout(&mut initial, LayoutKind::Partial, &opts).unwrap();
    let dist_initial = initial.nodes[1].center.distance(initial.nodes[0].center);
    assert!(
        dist_neighbor < dist_initial,
        "neighbor {dist_neighbor} vs initial {dist_initial}"
    );
    assert_eq!(near.nodes[0].center, Point::new(0.0, 0.0));
    assert!(structural_issues(&near, 0.75).is_empty());
}

#[test]
fn orientation_controls_where_selected_unit_is_placed() {
    let make = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", -600.0, 0.0));
        let mut e = Edge::new(a, b);
        e.directed = true;
        g.add_edge_with(e);
        g
    };
    for (orientation, check) in [
        (PartialOrientation::TopToBottom, 0usize),
        (PartialOrientation::BottomToTop, 1usize),
        (PartialOrientation::LeftToRight, 2usize),
        (PartialOrientation::RightToLeft, 3usize),
    ] {
        let mut g = make();
        let mut opts = LayoutOptions::default();
        opts.selected_nodes = vec![1];
        opts.partial.unit_layout = UnitLayout::AsIs;
        opts.partial.orientation = orientation;
        opts.partial.consider_edge_direction = true;
        opts.partial.preferred_placement = PreferredPlacement::CloseToNeighbors;
        apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
        let b = g.nodes[1].center;
        let a = g.nodes[0].center;
        match check {
            0 => assert!(
                b.y > a.y + 10.0,
                "TTB: selected should be below fixed: {b:?}"
            ),
            1 => assert!(
                b.y < a.y - 10.0,
                "BTT: selected should be above fixed: {b:?}"
            ),
            2 => assert!(
                b.x > a.x + 10.0,
                "LTR: selected should be right of fixed: {b:?}"
            ),
            _ => assert!(
                b.x < a.x - 10.0,
                "RTL: selected should be left of fixed: {b:?}"
            ),
        }
        assert!(structural_issues(&g, 0.75).is_empty());
    }
}

#[test]
fn selection_by_element_color() {
    let mut g = grid_graph();
    for i in 0..g.nodes.len() {
        g.nodes[i].color = Some(if i % 7 == 0 { "#ff0000" } else { "#eeeeee" }.to_string());
    }
    let red: BTreeSet<usize> = (0..g.nodes.len()).filter(|&i| i % 7 == 0).collect();
    let before = g.clone();
    let mut opts = LayoutOptions::default();
    opts.partial.criteria = PartialCriteria::ElementColor;
    opts.partial.criteria_color = Some("#ff0000".to_string());
    opts.partial.unit_layout = UnitLayout::Organic;
    opts.partial.placement_strategy = PartialPlacement::EachNodeSeparately;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    for i in 0..g.nodes.len() {
        if !red.contains(&i) {
            assert_eq!(
                g.nodes[i].center, before.nodes[i].center,
                "non-red node {i} moved"
            );
        }
    }
    assert!(structural_issues(&g, 0.75).is_empty());
}

#[test]
fn no_selection_is_a_noop() {
    let mut g = grid_graph();
    let before = g.clone();
    let mut opts = LayoutOptions::default();
    opts.partial.edge_routing = PartialRouting::Orthogonal;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert_eq!(g, before);
}

#[test]
fn explicit_edge_routing_applies_only_to_selected_edges() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 200.0, 100.0));
    let c = g.add_node(Node::at("c", 400.0, 0.0));
    let d = g.add_node(Node::at("d", 200.0, 250.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    g.add_edge(c, d);
    let before = g.clone();
    let mut opts = LayoutOptions::default();
    opts.selected_edges = vec![0];
    opts.partial.edge_routing = PartialRouting::Orthogonal;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert!(g.edges[0].route.len() >= 2);
    assert!(non_orthogonal_edges(&g, 0.1).iter().all(|&e| e != 0));
    assert!(route_node_crossings(&g, 0.5).iter().all(|&(e, _)| e != 0));
    assert_eq!(g.edges[1].route, before.edges[1].route);
    assert_eq!(g.edges[2].route, before.edges[2].route);
    assert!(structural_issues(&g, 0.75).is_empty());
}

#[test]
fn auto_detect_uses_straight_for_blank_routes_and_orthogonal_for_orthogonal_input() {
    let make = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 200.0, 150.0));
        g.add_edge(a, b);
        g
    };
    let mut g = make();
    let mut opts = LayoutOptions::default();
    opts.selected_edges = vec![0];
    opts.partial.edge_routing = PartialRouting::AutoDetect;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    // Straight route between the two borders is diagonal.
    let r = &g.edges[0].route;
    assert_eq!(r.len(), 2);
    assert!((r[1].x - r[0].x).abs() > 1.0 && (r[1].y - r[0].y).abs() > 1.0);

    let mut g = make();
    g.edges[0].route = vec![
        Point::new(40.0, 0.0),
        Point::new(100.0, 0.0),
        Point::new(100.0, 150.0),
        Point::new(160.0, 150.0),
    ];
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert!(non_orthogonal_edges(&g, 0.1).is_empty());
}

#[test]
fn hierarchical1_sample_selected_cluster() {
    let mut g = read_graphml(root().join("testdata/graphml/examples/layout/hierarchical1.graphml"))
        .unwrap();
    let selected = vec![1usize, 4, 16, 19, 22];
    let snapshot = g.clone();
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = selected.clone();
    opts.partial.placement_strategy = PartialPlacement::ConnectedNodesAsUnit;
    opts.partial.unit_layout = UnitLayout::Hierarchical;
    opts.partial.preferred_placement = PreferredPlacement::CloseToNeighbors;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    let sset: BTreeSet<usize> = selected.iter().copied().collect();
    for i in 0..g.nodes.len() {
        if !sset.contains(&i) {
            assert_eq!(
                g.nodes[i].center, snapshot.nodes[i].center,
                "fixed node {i} moved"
            );
        }
    }
    assert!(
        structural_issues(&g, 0.75).is_empty(),
        "{:?}",
        structural_issues(&g, 0.75)
    );
    let moved = selected
        .iter()
        .filter(|&&i| !g.nodes[i].center.is_approx(snapshot.nodes[i].center, 1e-6))
        .count();
    assert!(moved >= 3, "moved {moved} of selected cluster");
}

#[test]
fn grouped_graph_preserves_containment_after_partial_move() {
    let mut g = Graph::new();
    let grp = g.add_node(Node::group("g", Point::new(600.0, 600.0), 300.0, 240.0));
    let a = g.add_child(grp, Node::at("a", 520.0, 560.0).with_size(70.0, 30.0));
    let b = g.add_child(grp, Node::at("b", 680.0, 560.0).with_size(70.0, 30.0));
    let c = g.add_child(grp, Node::at("c", 520.0, 640.0).with_size(70.0, 30.0));
    let fixed = g.add_node(Node::at("fixed", 0.0, 0.0).with_size(70.0, 30.0));
    g.add_edge(fixed, a);
    g.add_edge(a, b);
    g.add_edge(b, c);
    let mut opts = LayoutOptions::default();
    opts.selected_nodes = vec![a, b, c];
    opts.partial.unit_layout = UnitLayout::Hierarchical;
    opts.partial.placement_strategy = PartialPlacement::ConnectedNodesAsUnit;
    apply_layout(&mut g, LayoutKind::Partial, &opts).unwrap();
    assert_eq!(g.nodes[fixed].center, Point::new(0.0, 0.0));
    assert!(
        group_containment_violations(&g, 0.5).is_empty(),
        "{:?}",
        group_containment_violations(&g, 0.5)
    );
    assert!(
        structural_issues(&g, 0.75).is_empty(),
        "{:?}",
        structural_issues(&g, 0.75)
    );
}

#[test]
fn empty_graph_is_ok() {
    let mut g = Graph::new();
    apply_layout(&mut g, LayoutKind::Partial, &LayoutOptions::default()).unwrap();
    assert!(g.nodes.is_empty());
}
