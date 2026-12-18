//! Cross-cutting tests for the generic recursive group wrapper.
//!
//! The wrapper runs the selected flat algorithm at every group level, treats
//! nested groups as single items, recomputes group bounds, and routes
//! cross-group edges with the matching router.  These tests exercise nested
//! groups, group endpoints and mixed leaf/group edge patterns.

use raphit::geometry::Point;
use raphit::validation::{
    audit_orthogonal, group_containment_violations, node_overlaps, structural_issues,
};
use raphit::{apply_layout, Graph, LayoutKind, LayoutOptions, Node, Orientation};

fn grouped_graph() -> Graph {
    let mut g = Graph::new();
    let outer = g.add_node(Node::group("outer", Point::new(100.0, 100.0), 420.0, 320.0));
    let inner = g.add_child(
        outer,
        Node::group("inner", Point::new(10.0, 10.0), 190.0, 150.0).with_size(190.0, 150.0),
    );
    let h0 = g.add_child(inner, Node::at("h0", -20.0, 0.0).with_size(60.0, 34.0));
    let h1 = g.add_child(inner, Node::at("h1", 70.0, 0.0).with_size(60.0, 34.0));
    let h2 = g.add_child(inner, Node::at("h2", 25.0, 80.0).with_size(60.0, 34.0));
    let g0 = g.add_child(outer, Node::at("g0", 150.0, 220.0).with_size(64.0, 34.0));
    let g1 = g.add_child(outer, Node::at("g1", 20.0, 220.0).with_size(64.0, 34.0));
    let other = g.add_node(Node::group("other", Point::new(800.0, 120.0), 260.0, 200.0));
    let k0 = g.add_child(other, Node::at("k0", 740.0, 80.0).with_size(64.0, 34.0));
    let k1 = g.add_child(other, Node::at("k1", 860.0, 80.0).with_size(64.0, 34.0));
    let k2 = g.add_child(other, Node::at("k2", 800.0, 160.0).with_size(64.0, 34.0));
    let x = g.add_node(Node::at("x", 300.0, 520.0).with_size(64.0, 34.0));
    let y = g.add_node(Node::at("y", 1000.0, 420.0).with_size(64.0, 34.0));

    // Internal edges, edges to group endpoints, and edges crossing one or two
    // group boundaries.
    g.add_edge(h0, h1);
    g.add_edge(h1, h2);
    g.add_edge(h0, g0);
    g.add_edge(g0, g1);
    g.add_edge(h2, g1);
    g.add_edge(outer, other); // group -> group
    g.add_edge(h1, k0); // nested leaf -> other group's leaf
    g.add_edge(g1, x); // outer leaf -> top-level leaf
    g.add_edge(x, outer); // top-level leaf -> group
    g.add_edge(k0, k1);
    g.add_edge(k1, k2);
    g.add_edge(k2, y);
    g.add_edge(other, y); // group -> top-level
    g.add_edge(inner, k2); // nested group -> other group's leaf
    g
}

fn all_container_ids(g: &Graph) -> Vec<usize> {
    (0..g.nodes.len())
        .filter(|&i| !g.direct_children(i).is_empty())
        .collect()
}

#[test]
fn generic_group_wrapper_handles_nested_groups_for_all_node_families() {
    let kinds = [
        LayoutKind::Hierarchical,
        LayoutKind::Organic,
        LayoutKind::OrthogonalClassic,
        LayoutKind::OrthogonalUml,
        LayoutKind::OrthogonalCompact,
        LayoutKind::Circular,
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
        LayoutKind::CompactDisk,
        LayoutKind::Components,
        LayoutKind::Random,
    ];
    for kind in kinds {
        let mut g = grouped_graph();
        let before_edges = g.edges.len();
        let mut opts = LayoutOptions::default();
        opts.seed = 23;
        if kind == LayoutKind::Random {
            opts.random.allow_overlaps = false;
            opts.random.width = Some(1200.0);
            opts.random.height = Some(800.0);
        }
        if kind == LayoutKind::TreeDirected
            || kind == LayoutKind::TreeBalloon
            || kind == LayoutKind::Radial
        {
            // These read general graphs via a spanning tree fallback; keep the
            // default options for everything else.
        }
        let report = apply_layout(&mut g, kind, &opts)
            .unwrap_or_else(|e| panic!("{kind:?} failed on grouped graph: {e}"));
        assert_eq!(report.effective, kind);
        assert_eq!(g.nodes.len(), 13);
        assert_eq!(g.edges.len(), before_edges);
        let issues = structural_issues(&g, 1.0);
        assert!(issues.is_empty(), "{kind:?}: {}", issues.join("; "));
        assert!(node_overlaps(&g, 0.25).is_empty(), "{kind:?}: node overlap");
        let cont = group_containment_violations(&g, 1.0);
        assert!(cont.is_empty(), "{kind:?}: containment violations {cont:?}");

        // Every group is still a non-degenerate container enclosing children.
        for c in all_container_ids(&g) {
            let n = &g.nodes[c];
            assert!(n.width > 0.0 && n.height > 0.0);
            for child in g.direct_children(c) {
                assert!(n
                    .rect()
                    .contains_rect_with_tolerance(&g.nodes[child].rect(), 1.0));
            }
        }
        // Determinism.
        let mut g2 = grouped_graph();
        apply_layout(&mut g2, kind, &opts).unwrap();
        assert_eq!(g, g2, "{kind:?} not deterministic");
    }
}

#[test]
fn hierarchical_and_orthogonal_grouped_routes_are_clean() {
    for kind in [
        LayoutKind::Hierarchical,
        LayoutKind::OrthogonalClassic,
        LayoutKind::OrthogonalUml,
        LayoutKind::OrthogonalCompact,
    ] {
        let mut g = grouped_graph();
        let mut opts = LayoutOptions::default();
        opts.seed = 5;
        apply_layout(&mut g, kind, &opts).unwrap();
        let a = audit_orthogonal(&g, 0.1);
        assert!(
            a.is_clean(),
            "{kind:?}: non-orthogonal={:?} endpoint={:?} node-crossings={:?}",
            a.non_orthogonal_edges,
            a.route_endpoint_issues,
            a.route_node_crossings
        );
    }
}

#[test]
fn grouped_orientation_is_applied_to_the_whole_hierarchy() {
    for kind in [
        LayoutKind::Hierarchical,
        LayoutKind::Organic,
        LayoutKind::OrthogonalClassic,
        LayoutKind::OrthogonalUml,
        LayoutKind::OrthogonalCompact,
        LayoutKind::TreeDirected,
    ] {
        for orientation in Orientation::ALL {
            let mut g = grouped_graph();
            let mut opts = LayoutOptions::default();
            opts.seed = 9;
            opts.orientation = orientation;
            let report = apply_layout(&mut g, kind, &opts).unwrap();
            assert_eq!(report.effective, kind);
            let issues = structural_issues(&g, 1.0);
            assert!(
                issues.is_empty(),
                "{kind:?} {orientation:?}: {}",
                issues.join("; ")
            );
            assert!(group_containment_violations(&g, 1.0).is_empty());
        }
    }
}

#[test]
fn grouped_cross_edges_have_explicit_border_routes() {
    let mut g = grouped_graph();
    let mut opts = LayoutOptions::default();
    opts.seed = 12;
    apply_layout(&mut g, LayoutKind::Hierarchical, &opts).unwrap();
    // Every edge, including the group->group and nested-leaf->other-group
    // edges, is routed explicitly after the recursive passes.
    for (i, e) in g.edges.iter().enumerate() {
        assert!(e.route.len() >= 2, "edge {i} {} has no route", e.id);
        // The same route endpoint must stay on/inside the real endpoint node
        // (for group endpoints, on the group border).
        let s = &g.nodes[e.source];
        let t = &g.nodes[e.target];
        let first = e.route[0];
        let last = *e.route.last().unwrap();
        assert!(
            s.rect().inflate(2.0).contains_point(first),
            "edge {i} start off source"
        );
        assert!(
            t.rect().inflate(2.0).contains_point(last),
            "edge {i} end off target"
        );
    }
}
