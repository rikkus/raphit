//! Integration tests for the Label Placement entry.

use raphit::geometry::{Point, Rect};
use raphit::graph::{point_at_fraction, Edge, Graph, Node, NodeLabel};
use raphit::validation::{node_overlaps, structural_issues};
use raphit::{apply_layout, EdgeLabelModel, LabelOptimizationStrategy, LayoutKind, LayoutOptions};
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn load_fixture() -> Graph {
    let text = std::fs::read_to_string(root().join("gallery/fixtures/labels.json")).unwrap();
    serde_json::from_str(&text).unwrap()
}

#[derive(Clone, Debug)]
struct LabelBox {
    rect: Rect,
}

fn label_boxes(g: &Graph) -> Vec<LabelBox> {
    let mut out = Vec::new();
    for n in &g.nodes {
        for l in &n.labels {
            out.push(LabelBox {
                rect: l.rect(n.center),
            });
        }
    }
    for e in &g.edges {
        let route = e.effective_straight_route(g);
        for l in &e.labels {
            out.push(LabelBox {
                rect: l.rect(&route),
            });
        }
    }
    out
}

fn label_label_overlaps(g: &Graph) -> usize {
    let b = label_boxes(g);
    let mut n = 0;
    for i in 0..b.len() {
        for j in (i + 1)..b.len() {
            if b[i].rect.overlaps_with_tolerance(&b[j].rect, 0.05) {
                n += 1;
            }
        }
    }
    n
}

/// External labels overlapping any node other than their owner.
fn external_label_node_overlaps(g: &Graph) -> usize {
    let mut n = 0;
    for (ni, node) in g.nodes.iter().enumerate() {
        for l in &node.labels {
            let r = l.rect(node.center);
            if node.rect().contains_rect_with_tolerance(&r, 0.5) {
                continue; // internal label
            }
            for (oj, other) in g.nodes.iter().enumerate() {
                if oj == ni {
                    continue;
                }
                if r.overlaps_with_tolerance(&other.rect(), 0.05) {
                    n += 1;
                }
            }
        }
    }
    n
}

#[test]
fn fixture_reduces_label_overlaps_without_moving_graph_elements() {
    let mut g = load_fixture();
    let before = g.clone();
    let before_ll = label_label_overlaps(&g);
    let before_ln = external_label_node_overlaps(&g);
    assert!(
        before_ll > 0,
        "fixture should contain initial label overlaps"
    );

    let report = apply_layout(
        &mut g,
        LayoutKind::LabelPlacement,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert_eq!(report.effective, LayoutKind::LabelPlacement);
    let after_ll = label_label_overlaps(&g);
    let after_ln = external_label_node_overlaps(&g);
    assert!(
        after_ll < before_ll,
        "label-label overlaps {before_ll} -> {after_ll}"
    );
    assert!(
        after_ln <= before_ln,
        "external label-node overlaps {before_ln} -> {after_ln}"
    );
    assert!(
        after_ll <= 2,
        "expected almost no label-label overlaps, got {after_ll}"
    );
    assert!(
        after_ln <= 2,
        "expected almost no external label-node overlaps, got {after_ln}"
    );

    // The label layout must never move graph elements or rewrite routes.
    assert_eq!(before.nodes.len(), g.nodes.len());
    for (a, b) in before.nodes.iter().zip(g.nodes.iter()) {
        assert_eq!(a.center, b.center, "node {} moved", a.id);
        assert_eq!((a.width, a.height), (b.width, b.height));
    }
    for (a, b) in before.edges.iter().zip(g.edges.iter()) {
        assert_eq!(a.route, b.route, "edge {} route changed", a.id);
    }
    assert!(structural_issues(&g, 0.1).is_empty());

    // Most external node labels should actually have moved.
    let moved_labels = before
        .nodes
        .iter()
        .zip(g.nodes.iter())
        .flat_map(|(a, b)| a.labels.iter().zip(b.labels.iter()))
        .filter(|(a, b)| (a.dx - b.dx).abs() > 1e-6 || (a.dy - b.dy).abs() > 1e-6)
        .count();
    assert!(moved_labels >= 12, "only {moved_labels} node labels moved");
    let placed_edges = before
        .edges
        .iter()
        .zip(g.edges.iter())
        .flat_map(|(a, b)| a.labels.iter().zip(b.labels.iter()))
        .filter(|(a, b)| a.position != b.position)
        .count();
    assert!(placed_edges >= 20, "only {placed_edges} edge labels placed");
}

#[test]
fn determinism_and_optimization() {
    let g0 = load_fixture();
    let mut a = g0.clone();
    let mut b = g0.clone();
    apply_layout(
        &mut a,
        LayoutKind::LabelPlacement,
        &LayoutOptions::default(),
    )
    .unwrap();
    apply_layout(
        &mut b,
        LayoutKind::LabelPlacement,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert_eq!(a, b);

    let mut opt = LayoutOptions::default();
    opt.label.use_optimization = true;
    let mut c = g0.clone();
    let mut d = g0.clone();
    apply_layout(&mut c, LayoutKind::LabelPlacement, &opt).unwrap();
    apply_layout(&mut d, LayoutKind::LabelPlacement, &opt).unwrap();
    assert_eq!(c, d, "optimized label placement must be deterministic");
    assert!(label_label_overlaps(&c) <= label_label_overlaps(&a));

    let mut strategy = LayoutOptions::default();
    strategy.label.use_optimization = true;
    strategy.label.optimization_strategy = LabelOptimizationStrategy::NodeOverlap;
    let mut e = g0.clone();
    apply_layout(&mut e, LayoutKind::LabelPlacement, &strategy).unwrap();
    assert!(label_label_overlaps(&e) <= 2);
}

#[test]
fn selected_only_leaves_other_labels_untouched() {
    let mut g = load_fixture();
    let before = g.clone();
    let mut opts = LayoutOptions::default();
    opts.label.selected_only = true;
    opts.selected_nodes = vec![0, 1];
    opts.selected_edges = vec![0, 1, 2];
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    for (ni, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
        if ![0usize, 1].contains(&ni) {
            assert_eq!(a.labels, b.labels, "unselected node {ni} labels changed");
        }
    }
    for (ei, (a, b)) in before.edges.iter().zip(g.edges.iter()).enumerate() {
        if ![0usize, 1, 2].contains(&ei) {
            assert_eq!(a.labels, b.labels, "unselected edge {ei} labels changed");
        }
    }
    assert_ne!(before.nodes[0].labels, g.nodes[0].labels);
}

#[test]
fn internal_node_labels_stay_inside_and_as_is_edge_labels_stay() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0).with_label("inside"));
    let b = g.add_node(Node::at("b", 300.0, 0.0).with_label("inside b"));
    let mut e = Edge::new(a, b).with_label("fixed edge label");
    e.labels[0].position = Some(Point::new(150.0, 20.0));
    g.add_edge_with(e);
    let before = g.clone();
    let mut opts = LayoutOptions::default();
    opts.label.edge_label_model = EdgeLabelModel::AsIs;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    assert_eq!(g.nodes[a].labels, before.nodes[a].labels);
    assert_eq!(g.nodes[b].labels, before.nodes[b].labels);
    assert_eq!(g.edges[0].labels[0].position, Some(Point::new(150.0, 20.0)));
}

#[test]
fn edge_label_models_produce_expected_regions() {
    let make = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 360.0, 0.0));
        let mut e = Edge::new(a, b).with_label("label");
        e.route = vec![Point::new(40.0, 0.0), Point::new(320.0, 0.0)];
        g.add_edge_with(e);
        g
    };
    let route = vec![Point::new(40.0, 0.0), Point::new(320.0, 0.0)];
    let midpoint = point_at_fraction(&route, 0.5);
    let mut g = make();
    let mut opts = LayoutOptions::default();
    opts.label.edge_label_model = EdgeLabelModel::Centered;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    let p = g.edges[0].labels[0].position.unwrap();
    assert!((p.x - midpoint.x).abs() <= 25.0, "centered label x={}", p.x);
    assert!(
        p.y.abs() <= 30.0,
        "centered label should stay near edge, y={}",
        p.y
    );

    let mut g = make();
    opts.label.edge_label_model = EdgeLabelModel::SideSlider;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    let p = g.edges[0].labels[0].position.unwrap();
    assert!(
        p.y.abs() >= 8.0,
        "side slider label should sit next to edge, y={}",
        p.y
    );
    assert!((40.0..=320.0).contains(&p.x));

    let mut g = make();
    opts.label.edge_label_model = EdgeLabelModel::TwoPos;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    let p = g.edges[0].labels[0].position.unwrap();
    let src = point_at_fraction(&route, 0.25);
    let tgt = point_at_fraction(&route, 0.75);
    assert!(
        (p.x - src.x).abs() < 25.0 || (p.x - tgt.x).abs() < 25.0,
        "two-pos label x={}",
        p.x
    );
}

#[test]
fn empty_and_no_labels_are_noops() {
    let mut g = Graph::new();
    let before = g.clone();
    apply_layout(
        &mut g,
        LayoutKind::LabelPlacement,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert_eq!(g, before);
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 100.0, 0.0));
    g.add_edge(a, b);
    let before = g.clone();
    let mut opts = LayoutOptions::default();
    opts.label.place_node_labels = false;
    opts.label.place_edge_labels = false;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    assert_eq!(g, before);
}

#[test]
fn multiple_labels_on_a_short_edge_do_not_all_overlap() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 140.0, 0.0));
    let mut e = Edge::new(a, b);
    e.labels
        .push(raphit::EdgeLabel::new("first long name", 90.0, 16.0));
    e.labels
        .push(raphit::EdgeLabel::new("second long name", 95.0, 16.0));
    e.labels.push(raphit::EdgeLabel::new("third", 40.0, 16.0));
    g.add_edge_with(e);
    let mut opts = LayoutOptions::default();
    opts.label.use_optimization = true;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    let route = g.edges[0].effective_straight_route(&g);
    let rects: Vec<Rect> = g.edges[0].labels.iter().map(|l| l.rect(&route)).collect();
    let mut overlaps = 0;
    for i in 0..rects.len() {
        for j in (i + 1)..rects.len() {
            if rects[i].overlaps_with_tolerance(&rects[j], 0.05) {
                overlaps += 1;
            }
        }
    }
    assert_eq!(
        overlaps, 0,
        "three labels on a short edge should be spread apart"
    );
    assert!(rects.iter().all(|r| r.width >= 39.0));
}

#[test]
fn external_labels_avoid_other_nodes_on_small_graph() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 160.0, 0.0));
    let c = g.add_node(Node::at("c", 80.0, 100.0));
    g.nodes[a]
        .labels
        .push(NodeLabel::new("alpha long external", 150.0, 20.0).with_offset(0.0, 25.0));
    g.nodes[b]
        .labels
        .push(NodeLabel::new("beta long external", 150.0, 20.0).with_offset(0.0, 25.0));
    g.add_edge(a, b);
    g.add_edge(a, c);
    g.add_edge(b, c);
    let mut opts = LayoutOptions::default();
    opts.label.use_optimization = true;
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    assert!(node_overlaps(&g, 0.1).is_empty());
    let a_lbl = g.nodes[a].labels[0].rect(g.nodes[a].center);
    let b_lbl = g.nodes[b].labels[0].rect(g.nodes[b].center);
    assert!(!a_lbl.overlaps_with_tolerance(&g.nodes[b].rect(), 0.05));
    assert!(!b_lbl.overlaps_with_tolerance(&g.nodes[a].rect(), 0.05));
    assert!(!a_lbl.overlaps_with_tolerance(&b_lbl, 0.05));
}

#[test]
fn allow_node_overlaps_flag_is_accepted_and_bounds_respected() {
    // A huge label and tightly spaced nodes make a zero-overlap solution
    // impossible; make sure the algorithm still terminates deterministically
    // and keeps the label near its owner.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 100.0, 0.0));
    g.nodes[a]
        .labels
        .push(NodeLabel::new("enormous label text", 260.0, 50.0).with_offset(0.0, 0.0));
    g.add_edge(a, b);
    let mut opts = LayoutOptions::default();
    opts.label.allow_node_overlaps = true;
    let mut g2 = g.clone();
    apply_layout(&mut g, LayoutKind::LabelPlacement, &opts).unwrap();
    apply_layout(&mut g2, LayoutKind::LabelPlacement, &opts).unwrap();
    assert_eq!(g, g2);
    assert!(g.nodes[a].labels[0].rect(g.nodes[a].center).width >= 259.0);
}
