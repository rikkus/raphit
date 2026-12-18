//! Independent, cross-cutting QA suite for **all 32** `LayoutKind` entries.
//!
//! This file is owned by the QA verifier and is deliberately self-contained:
//! every fixture and assertion helper lives here rather than being imported
//! from a family suite, so a regression in one family file cannot silently
//! remove coverage from this suite.  All layouts are driven through the public
//! `raphit::apply_layout` dispatcher (never a module function directly),
//! so orientation handling, validation and one-click dispatch are exercised.
//!
//! What is covered:
//! * every entry runs on a compact representative input, returns `Ok`, keeps
//!   counts/ids and is structurally clean (`structural_issues(_, 1.0)` empty,
//!   `node_overlaps` empty);
//! * determinism on fresh clones (equal `Graph`, byte-identical JSON);
//! * post-processors (8 routers + label placement) do not move/resize nodes;
//! * one-click reports a non-meta effective family, including the documented
//!   family recognitions on the real samples;
//! * family invariants: route audits, orthogonal styles, circular rings, tree
//!   layers, balloon/radial radii, compact-disk packing, family generations,
//!   treemap containment/area, label-overlap reduction, partial fixed nodes,
//!   component rigidity, random area, table cells, tabular modes;
//! * typed precondition errors (non-SP, invalid family structure, invalid
//!   table requests, tree map without hierarchy) and degenerate inputs
//!   (empty, singleton, no edges, self-loop, parallel edges, disconnected);
//! * catalog metadata against the README table.
//!
//! The heavy all-32 gallery-manifest run lives in `gallery_manifest.rs` and is
//! `#[ignore]`d by default.

use std::fs;
use std::path::{Path, PathBuf};

use raphit::geometry::{Insets, Point, Rect};
use raphit::graphml::read_graphml;
use raphit::validation::{
    audit_orthogonal, boundary_endpoint_issues, inside_disk, node_overlaps, structural_issues,
};
use raphit::{
    apply_layout, Band, Edge, Graph, LayoutError, LayoutKind, LayoutOptions, Node, Table,
    TabularMode, TreeMapWeight,
};

// ---------------------------------------------------------------------------
// Generic helpers
// ---------------------------------------------------------------------------

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn sample_graph(rel: &str) -> Graph {
    read_graphml(root().join("testdata/graphml").join(rel))
        .unwrap_or_else(|e| panic!("cannot read sample {rel}: {e}"))
}

fn labels_fixture() -> Graph {
    let text = fs::read_to_string(root().join("gallery/fixtures/labels.json"))
        .expect("gallery/fixtures/labels.json must exist");
    serde_json::from_str(&text).expect("label fixture must be Graph JSON")
}

fn assert_structurally_clean(g: &Graph, label: &str) {
    let issues = structural_issues(g, 1.0);
    assert!(
        issues.is_empty(),
        "{label}: {} structural issue(s):\n  {}",
        issues.len(),
        issues
            .iter()
            .take(20)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n  ")
    );
    let overlaps = node_overlaps(g, 1.0);
    assert!(
        overlaps.is_empty(),
        "{label}: overlapping node pairs {overlaps:?}"
    );
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(
            n.center.is_finite() && n.width.is_finite() && n.height.is_finite(),
            "{label}: node {i} ({}) has non-finite geometry",
            n.id
        );
        assert!(
            n.width > 0.0 && n.height > 0.0,
            "{label}: node {i} ({}) has non-positive size {}x{}",
            n.id,
            n.width,
            n.height
        );
    }
    for (i, e) in g.edges.iter().enumerate() {
        assert!(
            e.route.iter().all(|p| p.is_finite()),
            "{label}: edge {i} has a non-finite route point"
        );
    }
}

fn node_ids(g: &Graph) -> Vec<&str> {
    g.nodes.iter().map(|n| n.id.as_str()).collect()
}

fn edge_keys(g: &Graph) -> Vec<(&str, usize, usize)> {
    g.edges
        .iter()
        .map(|e| (e.id.as_str(), e.source, e.target))
        .collect()
}

/// Byte-for-byte equality of the geometry that node-preserving entries must
/// never touch (centres + sizes).
fn assert_node_geometry_bits_equal(before: &Node, after: &Node, label: &str, index: usize) {
    assert_eq!(
        before.center.x.to_bits(),
        after.center.x.to_bits(),
        "{label}: node {index} ({}) center.x changed ({} -> {})",
        before.id,
        before.center.x,
        after.center.x
    );
    assert_eq!(
        before.center.y.to_bits(),
        after.center.y.to_bits(),
        "{label}: node {index} ({}) center.y changed ({} -> {})",
        before.id,
        before.center.y,
        after.center.y
    );
    assert_eq!(
        before.width.to_bits(),
        after.width.to_bits(),
        "{label}: node {index} ({}) width changed",
        before.id
    );
    assert_eq!(
        before.height.to_bits(),
        after.height.to_bits(),
        "{label}: node {index} ({}) height changed",
        before.id
    );
}

fn run_ok(
    g: &mut Graph,
    kind: LayoutKind,
    options: &LayoutOptions,
    label: &str,
) -> raphit::LayoutReport {
    apply_layout(g, kind, options).unwrap_or_else(|e| panic!("{label}: {kind:?} failed: {e}"))
}

/// One-Click is the only entry whose `effective` field may differ from the
/// requested kind; every other entry must report itself.
fn assert_effective(report: &raphit::LayoutReport, kind: LayoutKind, label: &str) {
    assert_eq!(report.requested, kind, "{label}: requested");
    if kind == LayoutKind::OneClick {
        assert_ne!(
            report.effective,
            LayoutKind::OneClick,
            "{label}: one_click must resolve to a family"
        );
        assert!(
            LayoutKind::ALL.contains(&report.effective),
            "{label}: one_click effective {:?} is not a catalog entry",
            report.effective
        );
    } else {
        assert_eq!(report.effective, kind, "{label}: effective");
    }
}

fn bounding_area(g: &Graph) -> f64 {
    let b = g.all_bounds();
    b.width * b.height
}

// ---------------------------------------------------------------------------
// Compact fixtures
// ---------------------------------------------------------------------------

const DAG_EDGES: [(usize, usize); 10] = [
    (0, 1),
    (0, 2),
    (1, 3),
    (2, 3),
    (3, 4),
    (1, 4),
    (2, 5),
    (4, 6),
    (5, 6),
    (6, 7),
];

const TREE_EDGES: [(usize, usize); 7] = [(0, 1), (0, 2), (1, 3), (1, 4), (2, 5), (2, 6), (3, 7)];

/// Eight-node acyclic directed graph, initial positions spread on a 4x2 grid
/// (no pre-existing overlaps, safe for routers).
fn dag8() -> Graph {
    let mut g = Graph::new();
    for i in 0..8 {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(40.0 + (i % 4) as f64 * 140.0, 40.0 + (i / 4) as f64 * 110.0),
            80.0,
            40.0,
        ));
    }
    for (s, t) in DAG_EDGES {
        g.add_edge(s, t);
    }
    g
}

/// Eight-node rooted binary tree (0 is the root), spread initial positions.
fn tree8() -> Graph {
    let mut g = Graph::new();
    for i in 0..8 {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(40.0 + (i % 4) as f64 * 140.0, 40.0 + (i / 4) as f64 * 110.0),
            80.0,
            40.0,
        ));
    }
    for (s, t) in TREE_EDGES {
        g.add_edge(s, t);
    }
    g
}

fn cycle_graph(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(format!("c{i}"), 40.0 + i as f64 * 100.0, 40.0));
    }
    for i in 0..n {
        g.add_edge(i, (i + 1) % n);
    }
    g
}

fn isolated_nodes(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(format!("iso{i}"), 20.0 + i as f64 * 140.0, 20.0));
    }
    g
}

/// 4x4 grid, 16 nodes, with a 2x2 selected cluster (indices 5, 6, 9, 10).
fn grid4x4() -> Graph {
    let mut g = Graph::new();
    for y in 0..4 {
        for x in 0..4 {
            g.add_node(Node::at(
                format!("g{x}_{y}"),
                20.0 + x as f64 * 130.0,
                20.0 + y as f64 * 100.0,
            ));
        }
    }
    for y in 0..4 {
        for x in 0..4 {
            let i = y * 4 + x;
            if x + 1 < 4 {
                g.add_edge(i, i + 1);
            }
            if y + 1 < 4 {
                g.add_edge(i, i + 4);
            }
        }
    }
    g
}

/// Simple two-terminal series-parallel graph: s -> a,b -> t.
fn sp_diamond() -> Graph {
    let mut g = Graph::new();
    for i in 0..4 {
        g.add_node(Node::new(
            format!("s{i}"),
            Point::new(40.0 + (i % 2) as f64 * 150.0, 40.0 + (i / 2) as f64 * 120.0),
            80.0,
            40.0,
        ));
    }
    for (s, t) in [(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
        g.add_edge(s, t);
    }
    g
}

/// Five-node flowchart with decision styles and Yes/No edge labels.
fn flowchart5() -> Graph {
    let mut g = Graph::new();
    let start = g.add_node(
        Node::new("start", Point::new(40.0, 40.0), 100.0, 40.0)
            .with_style("com.raphit.flowchart.start1"),
    );
    let decision = g.add_node(
        Node::new("decision", Point::new(200.0, 140.0), 120.0, 60.0)
            .with_style("com.raphit.flowchart.decision"),
    );
    let yes = g.add_node(
        Node::new("yes", Point::new(40.0, 260.0), 100.0, 40.0)
            .with_style("com.raphit.flowchart.process"),
    );
    let no = g.add_node(
        Node::new("no", Point::new(360.0, 140.0), 100.0, 40.0)
            .with_style("com.raphit.flowchart.process"),
    );
    let end = g.add_node(
        Node::new("end", Point::new(200.0, 380.0), 100.0, 40.0)
            .with_style("com.raphit.flowchart.terminator"),
    );
    g.add_edge(start, decision);
    g.add_edge_with(Edge::new(decision, yes).with_label("Yes"));
    g.add_edge_with(Edge::new(decision, no).with_label("No"));
    g.add_edge(yes, end);
    g.add_edge(no, end);
    g
}

/// Tiny BPMN process (events + activity + gateway) without pools/lanes.
fn bpmn4() -> Graph {
    let mut g = Graph::new();
    let start = g.add_node(
        Node::new("start", Point::new(20.0, 20.0), 36.0, 36.0)
            .with_style("com.raphit.bpmn.Event.withShadow"),
    );
    let task = g.add_node(
        Node::new("task", Point::new(140.0, 20.0), 100.0, 60.0)
            .with_style("com.raphit.bpmn.Activity.withShadow"),
    );
    let gw = g.add_node(
        Node::new("gateway", Point::new(300.0, 20.0), 40.0, 40.0)
            .with_style("com.raphit.bpmn.Gateway.withShadow"),
    );
    let end = g.add_node(
        Node::new("end", Point::new(420.0, 20.0), 36.0, 36.0)
            .with_style("com.raphit.bpmn.Event.withShadow"),
    );
    g.add_edge(start, task);
    g.add_edge(task, gw);
    g.add_edge(gw, end);
    g
}

/// Three-node SBGN process chain: macromolecule -> process -> simple chemical.
fn sbgn3() -> Graph {
    let mut g = Graph::new();
    let s1 = g.add_node(
        Node::new("s1", Point::new(40.0, 40.0), 80.0, 40.0)
            .with_style("com.raphit.sbgn.Macromolecule"),
    );
    let p = g.add_node(
        Node::new("p", Point::new(180.0, 120.0), 30.0, 30.0).with_style("com.raphit.sbgn.Process"),
    );
    let s2 = g.add_node(
        Node::new("s2", Point::new(320.0, 40.0), 60.0, 30.0)
            .with_style("com.raphit.sbgn.SimpleChemical"),
    );
    g.add_edge(s1, p);
    g.add_edge(p, s2);
    g
}

/// Minimal valid family tree: dad + mom -> family node -> two children.
fn family5() -> Graph {
    let mut g = Graph::new();
    let person = |id: &str, color: &str| Node::at(id, 0.0, 0.0).with_color(color);
    let dad = g.add_node(person("dad", "#ffcc99"));
    let mom = g.add_node(person("mom", "#ccccff"));
    let fam = g.add_node(
        Node::at("family", 0.0, 0.0)
            .with_size(10.0, 10.0)
            .with_color("#000000"),
    );
    let kid0 = g.add_node(person("kid0", "#ffcc99"));
    let kid1 = g.add_node(person("kid1", "#ccccff"));
    g.add_edge(dad, fam);
    g.add_edge(mom, fam);
    g.add_edge(fam, kid0);
    g.add_edge(fam, kid1);
    g
}

/// Group root with three leaves; used for the tree-map containment/area test.
fn treemap_group() -> Graph {
    let mut g = Graph::new();
    let root_node =
        g.add_node(Node::group("root", Point::ZERO, 80.0, 40.0).with_insets(Insets::ZERO));
    for (i, &(w, h)) in [(100.0_f64, 100.0_f64), (50.0, 100.0), (20.0, 100.0)]
        .iter()
        .enumerate()
    {
        let n = Node::new(format!("leaf{i}"), Point::ZERO, w, h).with_parent(root_node);
        g.add_node(n);
    }
    g
}

fn treemap_options() -> LayoutOptions {
    let mut o = LayoutOptions::default();
    o.tree_map.weight_mode = TreeMapWeight::FromCurrentNodeSize;
    o.tree_map.preferred_width = 600.0;
    o.tree_map.preferred_height = 600.0;
    o.tree_map.spacing = 0.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    o
}

/// Six nodes in a 3x2 sketch grid with chain edges; used for tabular modes.
fn tabular_fixture() -> Graph {
    let mut g = Graph::new();
    for i in 0..6 {
        g.add_node(Node::at(
            format!("t{i}"),
            20.0 + (i % 3) as f64 * 160.0,
            20.0 + (i / 3) as f64 * 100.0,
        ));
    }
    for i in 0..5 {
        g.add_edge(i, i + 1);
    }
    // Pre-existing bends must be removed by the tabular layout (it only places
    // nodes and resets all routes).
    g.edges[0].route = vec![
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        Point::new(10.0, 50.0),
    ];
    g.edges[1].route = vec![Point::new(0.0, 0.0), Point::new(0.0, 30.0)];
    g
}

/// Five nodes in two components (a->b->c and d->e), spread initial positions.
fn disconnected_graph() -> Graph {
    let mut g = Graph::new();
    for i in 0..5 {
        g.add_node(Node::at(
            format!("d{i}"),
            40.0 + (i % 3) as f64 * 150.0,
            40.0 + (i / 3) as f64 * 140.0,
        ));
    }
    for (s, t) in [(0usize, 1usize), (1, 2), (3, 4)] {
        g.add_edge(s, t);
    }
    g
}

/// Degenerate but structurally clean input: parallel edges, a self-loop and a
/// disconnected two-node component.  Routers/label/partial must not introduce
/// structural problems; SP / family tree / tree map reject it by contract.
fn selfloop_parallel_graph() -> Graph {
    let mut g = Graph::new();
    for (i, (x, y)) in [
        (0.0, 0.0),
        (150.0, 0.0),
        (300.0, 0.0),
        (0.0, 150.0),
        (150.0, 150.0),
    ]
    .into_iter()
    .enumerate()
    {
        g.add_node(Node::at(format!("s{i}"), x, y));
    }
    g.add_edge(0, 1);
    g.add_edge(0, 1); // parallel
    g.add_edge(1, 2);
    g.add_edge(1, 1); // self-loop
    g.add_edge(3, 4); // disconnected component
    g
}

fn compact_disk_fixture() -> Graph {
    let mut g = Graph::new();
    for i in 0..12usize {
        let w = 40.0 + (i % 5) as f64 * 18.0;
        let h = 30.0 + (i % 4) as f64 * 14.0;
        g.add_node(Node::new(
            format!("disk{i}"),
            Point::new((i % 4) as f64 * 140.0 + 40.0, (i / 4) as f64 * 110.0 + 40.0),
            w,
            h,
        ));
    }
    g.add_edge(0, 1);
    g.add_edge(3, 7);
    g.add_edge(5, 11);
    g
}

/// Three connected components: 2-node edge, 3-node path and an isolated node.
fn components_graph() -> Graph {
    let mut g = Graph::new();
    let a0 = g.add_node(Node::at("a0", 40.0, 40.0));
    let a1 = g.add_node(Node::at("a1", 180.0, 40.0));
    let b0 = g.add_node(Node::at("b0", 40.0, 160.0));
    let b1 = g.add_node(Node::at("b1", 180.0, 160.0));
    let b2 = g.add_node(Node::at("b2", 320.0, 160.0));
    let _c0 = g.add_node(Node::at("c0", 480.0, 40.0));
    g.add_edge(a0, a1);
    g.add_edge(b0, b1);
    g.add_edge(b1, b2);
    g
}

// ---------------------------------------------------------------------------
// Representative input for every one of the 32 entries
// ---------------------------------------------------------------------------

fn representative(kind: LayoutKind) -> (Graph, LayoutOptions) {
    let mut o = LayoutOptions::for_kind(kind);
    let g = match kind {
        LayoutKind::Hierarchical => dag8(),
        LayoutKind::Organic => dag8(),
        LayoutKind::OrthogonalClassic
        | LayoutKind::OrthogonalUml
        | LayoutKind::OrthogonalCompact => dag8(),
        LayoutKind::Circular => cycle_graph(8),
        LayoutKind::TreeDirected | LayoutKind::TreeBalloon | LayoutKind::Radial => tree8(),
        LayoutKind::CompactDisk => compact_disk_fixture(),
        LayoutKind::SeriesParallel => sp_diamond(),
        LayoutKind::RoutePolyline
        | LayoutKind::RouteChannel
        | LayoutKind::RouteBus
        | LayoutKind::RouteOrthogonal
        | LayoutKind::RouteOrganic
        | LayoutKind::RouteStraightLine
        | LayoutKind::RouteEdgeBundling
        | LayoutKind::RouteCurved => dag8(),
        LayoutKind::LabelPlacement => labels_fixture(),
        LayoutKind::Partial => {
            o.selected_nodes = vec![5, 6, 9, 10];
            grid4x4()
        }
        LayoutKind::Components => components_graph(),
        LayoutKind::Random => {
            o.random.allow_overlaps = false;
            o.random.width = Some(800.0);
            o.random.height = Some(600.0);
            o.random.origin = Some(Point::ZERO);
            dag8()
        }
        LayoutKind::SwimlaneHierarchic | LayoutKind::SwimlaneOrganic => {
            sample_graph("examples/swimlanes.graphml")
        }
        LayoutKind::Tabular => tabular_fixture(),
        LayoutKind::Flowchart => flowchart5(),
        LayoutKind::Bpmn => bpmn4(),
        LayoutKind::Sbgn => sbgn3(),
        LayoutKind::FamilyTree => family5(),
        LayoutKind::TreeMap => {
            o = treemap_options();
            treemap_group()
        }
        LayoutKind::OneClick => dag8(),
    };
    (g, o)
}

/// Options that keep structurally-clean initial geometry clean for degenerate
/// inputs, regardless of the entry.
fn safe_options(kind: LayoutKind) -> LayoutOptions {
    let mut o = LayoutOptions::for_kind(kind);
    if kind == LayoutKind::Random {
        o.random.allow_overlaps = false;
        o.random.width = Some(800.0);
        o.random.height = Some(600.0);
        o.random.origin = Some(Point::ZERO);
    }
    o
}

// ===========================================================================
// 1. All 32 entries: run, counts, cleanliness, node immutability
// ===========================================================================

#[test]
fn all_32_entries_run_clean_on_compact_representatives() {
    let mut seen: Vec<&str> = Vec::new();
    for kind in LayoutKind::ALL {
        let id = kind.id();
        seen.push(id);
        let (input, options) = representative(kind);
        assert!(
            !input.nodes.is_empty(),
            "{id}: representative input is empty"
        );
        let before = input.clone();
        let mut g = input.clone();

        let report = apply_layout(&mut g, kind, &options)
            .unwrap_or_else(|e| panic!("{id}: layout failed on its representative: {e}"));
        assert_eq!(report.requested, kind, "{id}: requested report field");
        if kind == LayoutKind::OneClick {
            assert_ne!(
                report.effective,
                LayoutKind::OneClick,
                "one_click must resolve to a family"
            );
            assert!(
                LayoutKind::ALL.contains(&report.effective),
                "one_click effective {:?} is not a catalog entry",
                report.effective
            );
        } else {
            assert_eq!(report.effective, kind, "{id}: effective report field");
        }

        assert_structurally_clean(&g, id);

        // No layout may add, remove or reorder nodes/edges; only TreeMap and
        // the table/pool-aware layouts may resize nodes.
        assert_eq!(
            g.nodes.len(),
            before.nodes.len(),
            "{id}: node count changed"
        );
        assert_eq!(
            g.edges.len(),
            before.edges.len(),
            "{id}: edge count changed"
        );
        assert_eq!(
            g.tables.len(),
            before.tables.len(),
            "{id}: table count changed"
        );
        assert_eq!(
            node_ids(&g),
            node_ids(&before),
            "{id}: node ids/order changed"
        );
        assert_eq!(
            edge_keys(&g),
            edge_keys(&before),
            "{id}: edge ids/endpoints changed"
        );

        let may_resize = matches!(
            kind,
            LayoutKind::TreeMap
                | LayoutKind::SwimlaneHierarchic
                | LayoutKind::SwimlaneOrganic
                | LayoutKind::Bpmn
        );
        if !may_resize {
            for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
                assert_eq!(
                    (a.width, a.height),
                    (b.width, b.height),
                    "{id}: node {i} ({}) was resized ({}x{} -> {}x{})",
                    a.id,
                    a.width,
                    a.height,
                    b.width,
                    b.height
                );
            }
        }

        // The 8 routers and label placement are node-preserving post-processors.
        if kind.is_postprocessor() {
            for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
                assert_node_geometry_bits_equal(a, b, id, i);
            }
        }
    }
    let expected: Vec<&str> = LayoutKind::ALL.iter().map(|k| k.id()).collect();
    assert_eq!(
        seen, expected,
        "the loop must visit ALL 32 entries in catalog order"
    );
    assert_eq!(seen.len(), 32);
}

#[test]
fn all_32_entries_are_deterministic_on_fresh_clones() {
    for kind in LayoutKind::ALL {
        let id = kind.id();
        let (input, options) = representative(kind);
        let mut a = input.clone();
        let mut b = input;

        let ra = apply_layout(&mut a, kind, &options)
            .unwrap_or_else(|e| panic!("{id}: first run failed: {e}"));
        let rb = apply_layout(&mut b, kind, &options)
            .unwrap_or_else(|e| panic!("{id}: second run failed: {e}"));
        assert_eq!(
            ra.requested, rb.requested,
            "{id}: requested differs between runs"
        );
        assert_eq!(
            ra.effective, rb.effective,
            "{id}: effective differs between runs"
        );
        assert_eq!(a, b, "{id}: fresh-clone rerun produced a different Graph");

        let ja = serde_json::to_string(&a).expect("serialize first result");
        let jb = serde_json::to_string(&b).expect("serialize second result");
        assert_eq!(ja, jb, "{id}: rerun JSON is not byte-identical");
    }
}

#[test]
fn routers_and_label_placement_leave_node_geometry_byte_identical() {
    let routers = LayoutKind::ALL
        .iter()
        .copied()
        .filter(|k| k.is_edge_router());
    for kind in routers {
        let mut g = dag8();
        let before = g.clone();
        let options = LayoutOptions::for_kind(kind);
        let report = run_ok(&mut g, kind, &options, "router node immutability");
        assert_eq!(report.effective, kind, "{}", kind.id());
        assert_structurally_clean(&g, kind.id());
        for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
            assert_node_geometry_bits_equal(a, b, kind.id(), i);
        }
        for (ei, e) in g.edges.iter().enumerate() {
            assert!(
                e.route.len() >= 2,
                "{}: edge {ei} must get an explicit route from a router",
                kind.id()
            );
        }
    }

    // Label placement must not move nodes or rewrite routes either.
    let mut g = labels_fixture();
    let before = g.clone();
    let report = run_ok(
        &mut g,
        LayoutKind::LabelPlacement,
        &LayoutOptions::default(),
        "label",
    );
    assert_eq!(report.effective, LayoutKind::LabelPlacement);
    assert_structurally_clean(&g, "label_placement fixture");
    for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
        assert_node_geometry_bits_equal(a, b, "label_placement", i);
    }
    for (ei, (a, b)) in before.edges.iter().zip(g.edges.iter()).enumerate() {
        assert_eq!(a.route, b.route, "label_placement rewrote edge {ei} route");
        assert_eq!(a.source, b.source);
        assert_eq!(a.target, b.target);
    }
}

// ===========================================================================
// 2. One-Click Layout effective-family reporting
// ===========================================================================

#[test]
fn one_click_reports_expected_effective_family_for_known_inputs() {
    let cases: [(&str, &str, LayoutKind); 8] = [
        (
            "flowchart sample",
            "examples/flowchart/ProblemSolving.graphml",
            LayoutKind::Flowchart,
        ),
        (
            "family sample",
            "examples/layout/familytree.graphml",
            LayoutKind::FamilyTree,
        ),
        (
            "bpmn sample",
            "examples/bpmn/business.graphml",
            LayoutKind::Bpmn,
        ),
        (
            "swimlane sample",
            "examples/swimlanes.graphml",
            LayoutKind::SwimlaneHierarchic,
        ),
        (
            "treemap demo",
            "demos/layout/treemap/treemap.graphml",
            LayoutKind::TreeMap,
        ),
        (
            "tree sample",
            "examples/layout/tree1.graphml",
            LayoutKind::TreeDirected,
        ),
        (
            "dag sample",
            "examples/layout/hierarchical1.graphml",
            LayoutKind::Hierarchical,
        ),
        (
            "compactdisk sample",
            "examples/layout/compactdisk.graphml",
            LayoutKind::CompactDisk,
        ),
    ];
    for (name, rel, expected) in cases {
        let before = sample_graph(rel);
        let mut g = before.clone();
        let report = apply_layout(&mut g, LayoutKind::OneClick, &LayoutOptions::default())
            .unwrap_or_else(|e| panic!("{name}: one-click failed: {e}"));
        assert_eq!(report.requested, LayoutKind::OneClick, "{name}: requested");
        assert_eq!(
            report.effective,
            expected,
            "{name}: one-click chose {} instead of {}",
            report.effective.id(),
            expected.id()
        );
        assert_ne!(
            report.effective,
            LayoutKind::OneClick,
            "{name}: effective must not be meta"
        );
        assert_structurally_clean(&g, name);
        assert_eq!(
            g.nodes.len(),
            before.nodes.len(),
            "{name}: node count changed"
        );
        assert_eq!(
            g.edges.len(),
            before.edges.len(),
            "{name}: edge count changed"
        );
    }
}

#[test]
fn one_click_effective_kind_is_never_the_meta_entry() {
    let cases: Vec<(&str, Graph, Option<LayoutKind>)> = vec![
        ("dag8", dag8(), Some(LayoutKind::Hierarchical)),
        ("tree8", tree8(), Some(LayoutKind::TreeDirected)),
        ("cycle12", cycle_graph(12), Some(LayoutKind::Circular)),
        (
            "isolated5",
            isolated_nodes(5),
            Some(LayoutKind::CompactDisk),
        ),
        ("components", components_graph(), None),
    ];
    for (name, mut g, expected) in cases {
        let before = g.clone();
        let report = apply_layout(&mut g, LayoutKind::OneClick, &LayoutOptions::default())
            .unwrap_or_else(|e| panic!("one_click on {name}: {e}"));
        assert_eq!(report.requested, LayoutKind::OneClick, "{name}");
        assert_ne!(
            report.effective,
            LayoutKind::OneClick,
            "{name}: effective is the meta entry"
        );
        assert!(
            LayoutKind::ALL.contains(&report.effective),
            "{name}: unknown effective kind"
        );
        if let Some(expected) = expected {
            assert_eq!(
                report.effective,
                expected,
                "{name}: expected {}, got {}",
                expected.id(),
                report.effective.id()
            );
        }
        assert_structurally_clean(&g, &format!("one_click({name})"));
        assert_eq!(
            g.nodes.len(),
            before.nodes.len(),
            "{name}: node count changed"
        );
        assert_eq!(
            g.edges.len(),
            before.edges.len(),
            "{name}: edge count changed"
        );
    }
}

// ===========================================================================
// 3. Route audits for orthogonal / routed families
// ===========================================================================

#[test]
fn orthogonal_and_routed_family_audits_are_clean() {
    let kinds = [
        LayoutKind::OrthogonalClassic,
        LayoutKind::OrthogonalUml,
        LayoutKind::OrthogonalCompact,
        LayoutKind::Hierarchical,
        LayoutKind::Flowchart,
        LayoutKind::Bpmn,
        LayoutKind::SeriesParallel,
        LayoutKind::SwimlaneHierarchic,
    ];
    for kind in kinds {
        let (mut g, options) = representative(kind);
        let report = run_ok(&mut g, kind, &options, "orthogonal route audit");
        assert_eq!(report.effective, kind);
        assert_structurally_clean(&g, kind.id());

        let audit = audit_orthogonal(&g, 0.75);
        assert!(
            audit.non_orthogonal_edges.is_empty(),
            "{}: non-orthogonal edges {:?}",
            kind.id(),
            audit.non_orthogonal_edges
        );
        assert!(
            audit.route_node_crossings.is_empty(),
            "{}: route/node crossings {:?}",
            kind.id(),
            audit.route_node_crossings
        );
        assert!(
            audit.route_endpoint_issues.is_empty(),
            "{}: endpoint issues {:?}",
            kind.id(),
            audit.route_endpoint_issues
        );
        assert_eq!(
            audit.explicit_route_edges,
            audit.total_edges,
            "{}: not every edge has an explicit route",
            kind.id()
        );
        let boundary = boundary_endpoint_issues(&g, 1.0);
        assert!(
            boundary.is_empty(),
            "{}: explicit route endpoints not on the node border: {:?}",
            kind.id(),
            boundary
        );
    }
}

#[test]
fn orthogonal_styles_are_distinct_and_compact_is_compact() {
    let kinds = [
        LayoutKind::OrthogonalClassic,
        LayoutKind::OrthogonalUml,
        LayoutKind::OrthogonalCompact,
    ];
    let mut results: Vec<(LayoutKind, Graph)> = Vec::new();
    for kind in kinds {
        let (mut g, options) = representative(kind);
        run_ok(&mut g, kind, &options, "orthogonal style test");
        assert_structurally_clean(&g, kind.id());
        results.push((kind, g));
    }
    let signature = |g: &Graph| -> Vec<(f64, f64)> {
        g.nodes.iter().map(|n| (n.center.x, n.center.y)).collect()
    };
    for i in 0..results.len() {
        for j in (i + 1)..results.len() {
            assert_ne!(
                signature(&results[i].1),
                signature(&results[j].1),
                "{} and {} produced identical node placements; the styles must be distinct",
                results[i].0.id(),
                results[j].0.id()
            );
        }
    }
    // On the same DAG the compact style must occupy less area than Classic
    // (and fit in a shallower bounding box than UML, which is tall).
    let classic_area = bounding_area(&results[0].1);
    let compact_area = bounding_area(&results[2].1);
    assert!(
        compact_area < classic_area,
        "compact orthogonal area {compact_area} should be smaller than classic {classic_area}"
    );
}

#[test]
fn orthogonal_edge_routers_pass_the_route_audit() {
    // These routers promise orthogonal, obstacle-avoiding routes on a clean
    // ordinary graph.  (Polyline is run in its orthogonal mode; the organic,
    // straight, bundling and curved routers are intentionally non-orthogonal
    // and are only covered by the structural/count/determinism checks.)
    for kind in [
        LayoutKind::RouteChannel,
        LayoutKind::RouteBus,
        LayoutKind::RouteOrthogonal,
    ] {
        let mut g = dag8();
        let before = g.clone();
        let options = LayoutOptions::for_kind(kind);
        run_ok(&mut g, kind, &options, "orthogonal router audit");
        assert_structurally_clean(&g, kind.id());
        let audit = audit_orthogonal(&g, 0.75);
        assert!(
            audit.non_orthogonal_edges.is_empty(),
            "{}: non-orthogonal edges {:?}",
            kind.id(),
            audit.non_orthogonal_edges
        );
        assert!(
            audit.route_node_crossings.is_empty(),
            "{}: route/node crossings {:?}",
            kind.id(),
            audit.route_node_crossings
        );
        assert!(
            audit.route_endpoint_issues.is_empty(),
            "{}: endpoint issues {:?}",
            kind.id(),
            audit.route_endpoint_issues
        );
        assert_eq!(
            audit.explicit_route_edges,
            audit.total_edges,
            "{}",
            kind.id()
        );
        for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
            assert_node_geometry_bits_equal(a, b, kind.id(), i);
        }
    }

    // Polyline router in explicit orthogonal mode must also be orthogonal.
    let mut g = dag8();
    let mut o = LayoutOptions::for_kind(LayoutKind::RoutePolyline);
    o.routing.polyline_routing = raphit::PolylineRouting::Orthogonal;
    run_ok(
        &mut g,
        LayoutKind::RoutePolyline,
        &o,
        "polyline orthogonal audit",
    );
    assert_structurally_clean(&g, "route_polyline(orthogonal)");
    let audit = audit_orthogonal(&g, 0.75);
    assert!(
        audit.non_orthogonal_edges.is_empty(),
        "route_polyline(orthogonal): non-orthogonal edges {:?}",
        audit.non_orthogonal_edges
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "route_polyline(orthogonal): crossings {:?}",
        audit.route_node_crossings
    );
}

// ===========================================================================
// 4. Family-specific invariants
// ===========================================================================

fn centroid(g: &Graph) -> Point {
    let mut sum = Point::ZERO;
    for n in &g.nodes {
        sum += n.center;
    }
    sum / (g.nodes.len().max(1) as f64)
}

#[test]
fn circular_places_cycle_nodes_on_one_circle() {
    let mut g = cycle_graph(8);
    let report = run_ok(
        &mut g,
        LayoutKind::Circular,
        &LayoutOptions::default(),
        "circular cycle",
    );
    assert_eq!(report.effective, LayoutKind::Circular);
    assert_structurally_clean(&g, "circular cycle8");
    assert_eq!(g.nodes.len(), 8);
    assert_eq!(g.edges.len(), 8);

    let center = centroid(&g);
    let radii: Vec<f64> = g.nodes.iter().map(|n| n.center.distance(center)).collect();
    let r0 = radii[0];
    assert!(r0 > 1.0, "cycle radius must be positive, got {r0}");
    for (i, r) in radii.iter().enumerate() {
        assert!(
            (r - r0).abs() <= 1e-3,
            "circular node {i} is not on the common circle: radius {r} vs {r0}"
        );
    }
    // No node may sit at the centre of a single-cycle partition.
    assert!(radii.iter().all(|r| *r > 1.0));

    // Angular order around the circle follows the cycle order (up to rotation
    // and direction).
    let mut by_angle: Vec<(f64, usize)> = g
        .nodes
        .iter()
        .enumerate()
        .map(|(i, n)| {
            let d = n.center - center;
            (d.y.atan2(d.x).rem_euclid(std::f64::consts::TAU), i)
        })
        .collect();
    by_angle.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let order: Vec<usize> = by_angle.into_iter().map(|(_, i)| i).collect();
    let is_rotation = |candidate: &[usize], expected: &[usize]| -> bool {
        (0..expected.len()).any(|shift| {
            (0..expected.len()).all(|k| candidate[k] == expected[(k + shift) % expected.len()])
        })
    };
    let forward: Vec<usize> = (0..8).collect();
    let mut reversed = forward.clone();
    reversed.reverse();
    assert!(
        is_rotation(&order, &forward) || is_rotation(&order, &reversed),
        "cycle nodes are not in cyclic order around the circle: {order:?}"
    );
}

#[test]
fn tree_directed_places_parents_above_children() {
    let mut g = tree8();
    let options = LayoutOptions::for_kind(LayoutKind::TreeDirected);
    run_ok(
        &mut g,
        LayoutKind::TreeDirected,
        &options,
        "tree directed order",
    );
    assert_structurally_clean(&g, "tree_directed tree8");
    for (s, t) in TREE_EDGES {
        assert!(
            g.nodes[s].center.y < g.nodes[t].center.y,
            "tree edge {s} -> {t} does not point down: parent y {}, child y {}",
            g.nodes[s].center.y,
            g.nodes[t].center.y
        );
    }
    assert_eq!(g.nodes.len(), 8);
    assert_eq!(g.edges.len(), 7);
}

#[test]
fn balloon_and_radial_place_children_farther_from_root() {
    for kind in [LayoutKind::TreeBalloon, LayoutKind::Radial] {
        let mut g = tree8();
        let options = LayoutOptions::for_kind(kind);
        run_ok(&mut g, kind, &options, "balloon/radial radii");
        assert_structurally_clean(&g, kind.id());

        let root = 0usize;
        let root_center = g.nodes[root].center;
        let dist = |i: usize| g.nodes[i].center.distance(root_center);
        assert!(
            root_center.distance(Point::ZERO) <= 1e-6,
            "{}: root is not at the origin ({:?})",
            kind.id(),
            root_center
        );
        for (p, c) in TREE_EDGES {
            assert!(
                dist(c) > dist(p) + 1e-6,
                "{}: child {c} (r={}) is not farther from the root than parent {p} (r={})",
                kind.id(),
                dist(c),
                dist(p)
            );
        }
    }
}

fn max_corner_distance(g: &Graph, center: Point) -> f64 {
    let mut r = 0.0_f64;
    for n in &g.nodes {
        let rect = n.rect();
        for p in [
            Point::new(rect.left(), rect.top()),
            Point::new(rect.right(), rect.top()),
            Point::new(rect.left(), rect.bottom()),
            Point::new(rect.right(), rect.bottom()),
        ] {
            r = r.max(p.distance(center));
        }
    }
    r
}

#[test]
fn compact_disk_packs_inside_a_disk_without_overlaps() {
    let mut g = compact_disk_fixture();
    let mut options = LayoutOptions::default();
    options.compact_disk.min_node_distance = 20.0;
    run_ok(&mut g, LayoutKind::CompactDisk, &options, "compact disk");
    assert_structurally_clean(&g, "compact_disk 12 nodes");
    assert!(
        node_overlaps(&g, 0.0).is_empty(),
        "compact disk nodes overlap exactly"
    );
    assert_eq!(g.nodes.len(), 12);

    let center = g.all_bounds().center();
    let radius = max_corner_distance(&g, center);
    assert!(
        inside_disk(&g, center, radius, 1e-6),
        "every node corner must be inside the bounding disk by construction"
    );
    // Each node centre is inside the disk, and the packing is roughly round:
    // a thin strip/rectangle would have a very large aspect ratio.
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(
            n.center.distance(center) < radius,
            "node {i} centre lies outside the disk radius"
        );
    }
    let b = g.all_bounds();
    let aspect = b.width.max(b.height) / b.width.min(b.height).max(1e-9);
    assert!(
        aspect <= 2.2,
        "compact disk bounding box looks like a strip (aspect {aspect}): {:?}",
        b
    );
    // Minimum border-to-border distance must be honoured.
    for i in 0..g.nodes.len() {
        for j in (i + 1)..g.nodes.len() {
            let gap = g.nodes[i].rect().gap_to(&g.nodes[j].rect());
            assert!(
                gap >= 20.0 - 1e-6,
                "compact disk nodes {i}/{j} are closer than min_node_distance 20: gap {gap}"
            );
        }
    }
}

#[test]
fn family_tree_generations_run_parents_family_children() {
    let mut g = family5();
    let before = g.clone();
    run_ok(
        &mut g,
        LayoutKind::FamilyTree,
        &LayoutOptions::default(),
        "family tree",
    );
    assert_structurally_clean(&g, "family_tree couple");
    // With the default `families_always_below=false`, the (small) family node
    // is inline on the parents' generation band; generations are compared by
    // top edge because nodes in one band have different heights.
    let top = |i: usize| g.nodes[i].rect().top();
    for parent in [0usize, 1] {
        assert!(
            top(parent) <= top(2) + 1e-6,
            "parent {parent} (top={}) must not be below the family node (top={})",
            top(parent),
            top(2)
        );
    }
    for child in [3usize, 4] {
        assert!(
            top(child) > top(2) + 1.0,
            "child {child} (top={}) must be one generation below the family node (top={})",
            top(child),
            top(2)
        );
        assert!(
            top(child) > top(0) + 1.0,
            "child {child} (top={}) must be below the parents (top={})",
            top(child),
            top(0)
        );
    }
    // Family tree never resizes its nodes.
    for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
        assert_eq!(
            (a.width, a.height),
            (b.width, b.height),
            "family_tree resized node {i}"
        );
    }
}

#[test]
fn tree_map_children_inside_parents_with_proportional_areas() {
    let mut g = treemap_group();
    let options = treemap_options();
    run_ok(&mut g, LayoutKind::TreeMap, &options, "tree map");
    assert_structurally_clean(&g, "tree_map 3:1 group");

    let root = &g.nodes[0];
    assert!(
        (root.rect().area() - 360_000.0).abs() <= 1.0,
        "tree map root area {} != 600x600",
        root.rect().area()
    );
    assert!((root.width - 600.0).abs() <= 1e-6 && (root.height - 600.0).abs() <= 1e-6);

    let weights = [10000.0_f64, 5000.0, 2000.0];
    let total: f64 = weights.iter().sum();
    for (i, w) in weights.iter().enumerate() {
        let leaf = &g.nodes[1 + i];
        let area = leaf.rect().area();
        let expected = 360_000.0 * w / total;
        assert!(
            (area - expected).abs() <= 1e-4 * expected,
            "tree map leaf {i} area {area} != expected {expected} (weights 10:5:2)"
        );
        assert!(
            root.rect().contains_rect_with_tolerance(&leaf.rect(), 1e-6),
            "tree map child {} is not contained in the root: {:?} vs {:?}",
            leaf.id,
            leaf.rect(),
            root.rect()
        );
    }
    // The parent's area is exactly the sum of its children (no gaps at
    // spacing 0, insets 0).
    let sum_children: f64 = g.nodes[1..].iter().map(|n| n.rect().area()).sum();
    assert!(
        (sum_children - root.rect().area()).abs() <= 1.0,
        "children area {sum_children} != parent area {}",
        root.rect().area()
    );
}

// --- Label placement -------------------------------------------------------

fn label_boxes(g: &Graph) -> Vec<Rect> {
    let mut out = Vec::new();
    for n in &g.nodes {
        for l in &n.labels {
            out.push(l.rect(n.center));
        }
    }
    for e in &g.edges {
        let route = e.effective_straight_route(g);
        for l in &e.labels {
            out.push(l.rect(&route));
        }
    }
    out
}

fn label_label_overlaps(g: &Graph) -> usize {
    let b = label_boxes(g);
    let mut n = 0;
    for i in 0..b.len() {
        for j in (i + 1)..b.len() {
            if b[i].overlaps_with_tolerance(&b[j], 0.05) {
                n += 1;
            }
        }
    }
    n
}

fn external_label_node_overlaps(g: &Graph) -> usize {
    let mut n = 0;
    for (ni, node) in g.nodes.iter().enumerate() {
        for l in &node.labels {
            let r = l.rect(node.center);
            if node.rect().contains_rect_with_tolerance(&r, 0.5) {
                continue; // internal label
            }
            for (oj, other) in g.nodes.iter().enumerate() {
                if oj != ni && r.overlaps_with_tolerance(&other.rect(), 0.05) {
                    n += 1;
                }
            }
        }
    }
    n
}

#[test]
fn label_placement_fixture_reduces_label_overlaps() {
    let mut g = labels_fixture();
    let before = g.clone();
    let before_ll = label_label_overlaps(&g);
    let before_ln = external_label_node_overlaps(&g);
    assert!(
        before_ll > 0,
        "gallery label fixture should contain initial overlaps"
    );

    let report = run_ok(
        &mut g,
        LayoutKind::LabelPlacement,
        &LayoutOptions::default(),
        "label fixture",
    );
    assert_eq!(report.effective, LayoutKind::LabelPlacement);
    let after_ll = label_label_overlaps(&g);
    let after_ln = external_label_node_overlaps(&g);
    assert!(
        after_ll < before_ll,
        "label placement must reduce label-label overlaps: {before_ll} -> {after_ll}"
    );
    assert!(
        after_ln <= before_ln,
        "label placement must not add external label-node overlaps: {before_ln} -> {after_ln}"
    );
    assert!(
        after_ll <= 2,
        "expected almost no residual label-label overlaps, got {after_ll}"
    );
    assert!(
        after_ln <= 2,
        "expected almost no residual external label-node overlaps, got {after_ln}"
    );
    assert_structurally_clean(&g, "label fixture after placement");
    // Graph elements must not move or be rerouted by label placement.
    for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
        assert_eq!(a.center, b.center, "label placement moved node {i}");
        assert_eq!(
            (a.width, a.height),
            (b.width, b.height),
            "label placement resized node {i}"
        );
    }
    for (ei, (a, b)) in before.edges.iter().zip(g.edges.iter()).enumerate() {
        assert_eq!(a.route, b.route, "label placement rewrote edge {ei} route");
    }
}

// --- Partial layout --------------------------------------------------------

#[test]
fn partial_keeps_unselected_nodes_exactly_fixed() {
    let mut g = grid4x4();
    let before = g.clone();
    let selected = [5usize, 6, 9, 10];
    let selected_set: std::collections::BTreeSet<usize> = selected.iter().copied().collect();
    let mut options = LayoutOptions::default();
    options.selected_nodes = selected.to_vec();
    options.partial.placement_strategy = raphit::PartialPlacement::ConnectedNodesAsUnit;
    options.partial.unit_layout = raphit::UnitLayout::Hierarchical;
    options.partial.preferred_placement = raphit::PreferredPlacement::CloseToNeighbors;

    let report = run_ok(&mut g, LayoutKind::Partial, &options, "partial fixed nodes");
    assert_eq!(report.effective, LayoutKind::Partial);
    assert_structurally_clean(&g, "partial 4x4 grid");

    for (i, old) in before.nodes.iter().enumerate() {
        if !selected_set.contains(&i) {
            assert_eq!(
                g.nodes[i].center, old.center,
                "partial layout moved fixed node {i} ({})",
                old.id
            );
            assert_eq!(
                (g.nodes[i].width, g.nodes[i].height),
                (old.width, old.height),
                "partial layout resized fixed node {i}"
            );
        }
    }
    let moved = selected
        .iter()
        .filter(|&&i| !g.nodes[i].center.is_approx(before.nodes[i].center, 1e-6))
        .count();
    assert!(
        moved >= 2,
        "partial layout should move the selected cluster (moved {moved})"
    );

    // Unrelated edges keep their original (possibly empty) routes.
    let touched = |e: &Edge| selected_set.contains(&e.source) || selected_set.contains(&e.target);
    for (ei, (old, new)) in before.edges.iter().zip(g.edges.iter()).enumerate() {
        if !touched(old) {
            assert_eq!(
                new.route, old.route,
                "partial layout rewrote unrelated edge {ei}"
            );
        }
    }
}

// --- Components ------------------------------------------------------------

#[test]
fn components_keep_internal_offsets_rigid() {
    let mut g = components_graph();
    let before = g.clone();
    let report = run_ok(
        &mut g,
        LayoutKind::Components,
        &LayoutOptions::default(),
        "components",
    );
    assert_eq!(report.effective, LayoutKind::Components);
    assert_structurally_clean(&g, "components 3 comps");

    let comps = before.connected_components();
    assert_eq!(comps.len(), 3);
    for comp in &comps {
        let first = comp[0];
        let delta = g.nodes[first].center - before.nodes[first].center;
        for &n in comp {
            let dn = g.nodes[n].center - before.nodes[n].center;
            assert!(
                (dn.x - delta.x).abs() <= 1e-9 && (dn.y - delta.y).abs() <= 1e-9,
                "components layout did not translate component rigidly: node {n} delta {:?} vs {:?}",
                dn,
                delta
            );
        }
    }
    // Components must be arranged so their bounding boxes do not overlap.
    let boxes: Vec<Rect> = comps.iter().map(|c| g.bounds_of(c)).collect();
    for i in 0..boxes.len() {
        for j in (i + 1)..boxes.len() {
            assert!(
                !boxes[i].overlaps_with_tolerance(&boxes[j], 1.0),
                "components layout left component boxes {i}/{j} overlapping: {:?} vs {:?}",
                boxes[i],
                boxes[j]
            );
        }
    }
}

// --- Random ----------------------------------------------------------------

#[test]
fn random_places_nodes_inside_requested_area_without_overlaps() {
    let mut g = Graph::new();
    for i in 0..10usize {
        let w = 50.0 + (i % 3) as f64 * 20.0;
        let h = 30.0 + (i % 4) as f64 * 10.0;
        g.add_node(Node::new(format!("r{i}"), Point::new(0.0, 0.0), w, h));
    }
    let mut options = LayoutOptions::default();
    options.random.allow_overlaps = false;
    options.random.width = Some(800.0);
    options.random.height = Some(600.0);
    options.random.origin = Some(Point::ZERO);
    let report = run_ok(&mut g, LayoutKind::Random, &options, "random in area");
    assert_eq!(report.effective, LayoutKind::Random);
    assert_structurally_clean(&g, "random 10 nodes");
    assert!(
        node_overlaps(&g, 0.0).is_empty(),
        "random(allow_overlaps=false) produced overlaps"
    );

    for (i, n) in g.nodes.iter().enumerate() {
        let r = n.rect();
        assert!(
            r.left() >= -1e-6
                && r.top() >= -1e-6
                && r.right() <= 800.0 + 1e-6
                && r.bottom() <= 600.0 + 1e-6,
            "random node {i} lies outside the requested 800x600 area: {:?}",
            r
        );
    }

    // A different seed must change the placement (the seed is honoured).
    let mut other = g.clone();
    let mut o2 = options.clone();
    o2.seed = 987_654_321;
    run_ok(&mut other, LayoutKind::Random, &o2, "random other seed");
    assert_structurally_clean(&other, "random other seed");
    let sig = |g: &Graph| g.nodes.iter().map(|n| n.center).collect::<Vec<_>>();
    assert_ne!(
        sig(&g),
        sig(&other),
        "random layout ignored the seed change"
    );
}

// ===========================================================================
// 5. Tables, BPMN, tabular modes
// ===========================================================================

/// Assert that every node that belongs to a table lies inside its row band
/// (y range) and column band (x range) for the default top-to-bottom layout,
/// and that the band sizes add up to the table's inner rectangle.
fn assert_cells_inside_bands(g: &Graph, label: &str) {
    for (ti, t) in g.tables.iter().enumerate() {
        let owner = t.node;
        let inner = g.nodes[owner].rect().shrink_by(t.insets);
        let mut row_ranges = Vec::new();
        let mut y = inner.top();
        for b in &t.rows {
            row_ranges.push((y, y + b.size));
            y += b.size;
        }
        let mut col_ranges = Vec::new();
        let mut x = inner.left();
        for b in &t.columns {
            col_ranges.push((x, x + b.size));
            x += b.size;
        }
        if !t.rows.is_empty() {
            let sum: f64 = t.rows.iter().map(|b| b.size).sum();
            assert!(
                (sum - inner.height).abs() <= 0.75,
                "{label}: table {ti} row sizes sum {sum} != inner height {}",
                inner.height
            );
        }
        if !t.columns.is_empty() {
            let sum: f64 = t.columns.iter().map(|b| b.size).sum();
            assert!(
                (sum - inner.width).abs() <= 0.75,
                "{label}: table {ti} column sizes sum {sum} != inner width {}",
                inner.width
            );
        }
        for (i, n) in g.nodes.iter().enumerate() {
            if i == owner || n.table != Some(ti) {
                continue;
            }
            let r = n.rect();
            if let Some(row) = n.row {
                let (top, bottom) = row_ranges[row];
                assert!(
                    r.top() >= top - 0.75 && r.bottom() <= bottom + 0.75,
                    "{label}: node {i} ({}) outside row band {row} [{top}, {bottom}]: y [{}, {}]",
                    n.id,
                    r.top(),
                    r.bottom()
                );
            }
            if let Some(col) = n.column {
                let (left, right) = col_ranges[col];
                assert!(
                    r.left() >= left - 0.75 && r.right() <= right + 0.75,
                    "{label}: node {i} ({}) outside column band {col} [{left}, {right}]: x [{}, {}]",
                    n.id,
                    r.left(),
                    r.right()
                );
            }
        }
    }
}

#[test]
fn swimlane_layouts_preserve_table_cells_and_bands() {
    for kind in [LayoutKind::SwimlaneHierarchic, LayoutKind::SwimlaneOrganic] {
        let original = sample_graph("examples/swimlanes.graphml");
        let mut g = original.clone();
        let options = LayoutOptions::for_kind(kind);
        let report = run_ok(&mut g, kind, &options, "swimlane cell preservation");
        assert_eq!(report.effective, kind);
        assert_structurally_clean(&g, kind.id());

        assert_eq!(
            g.tables.len(),
            original.tables.len(),
            "{}: table count changed",
            kind.id()
        );
        for (ti, (before, after)) in original.tables.iter().zip(g.tables.iter()).enumerate() {
            assert_eq!(
                before.node,
                after.node,
                "{}: table {ti} owner changed",
                kind.id()
            );
            assert_eq!(
                before.rows.len(),
                after.rows.len(),
                "{}: table {ti} row count changed",
                kind.id()
            );
            assert_eq!(
                before.columns.len(),
                after.columns.len(),
                "{}: table {ti} column count changed",
                kind.id()
            );
        }
        for (i, (a, b)) in original.nodes.iter().zip(g.nodes.iter()).enumerate() {
            assert_eq!(
                a.table,
                b.table,
                "{}: node {i} table membership changed",
                kind.id()
            );
            assert_eq!(a.row, b.row, "{}: node {i} row changed", kind.id());
            assert_eq!(a.column, b.column, "{}: node {i} column changed", kind.id());
        }
        assert_cells_inside_bands(&g, kind.id());
        // The table node must contain every child cell.
        for (ti, t) in g.tables.iter().enumerate() {
            let owner_rect = g.nodes[t.node].rect();
            for (i, n) in g.nodes.iter().enumerate() {
                if i != t.node && n.table == Some(ti) {
                    assert!(
                        owner_rect.contains_rect_with_tolerance(&n.rect(), 0.75),
                        "{}: table {ti} does not contain node {i}",
                        kind.id()
                    );
                }
            }
        }
    }
}

#[test]
fn bpmn_sample_preserves_pools_lanes_and_routes() {
    let original = sample_graph("examples/bpmn/business.graphml");
    let mut g = original.clone();
    let options = LayoutOptions::for_kind(LayoutKind::Bpmn);
    let report = run_ok(&mut g, LayoutKind::Bpmn, &options, "bpmn sample");
    assert_eq!(report.effective, LayoutKind::Bpmn);
    assert_structurally_clean(&g, "bpmn business sample");

    assert_eq!(g.tables.len(), original.tables.len());
    for (ti, (a, b)) in original.tables.iter().zip(g.tables.iter()).enumerate() {
        assert_eq!(a.node, b.node, "bpmn: table {ti} owner changed");
        assert_eq!(
            a.rows.len(),
            b.rows.len(),
            "bpmn: table {ti} row count changed"
        );
        assert_eq!(
            a.columns.len(),
            b.columns.len(),
            "bpmn: table {ti} column count changed"
        );
    }
    for (i, (a, b)) in original.nodes.iter().zip(g.nodes.iter()).enumerate() {
        assert_eq!(a.table, b.table, "bpmn: node {i} table membership changed");
        assert_eq!(a.row, b.row, "bpmn: node {i} row changed");
        assert_eq!(a.column, b.column, "bpmn: node {i} column changed");
        assert_eq!(a.style, b.style, "bpmn: node {i} style changed");
    }
    assert_cells_inside_bands(&g, "bpmn sample");

    // BPMN is an orthogonal routed entry: audit the real sample's routes.
    let audit = audit_orthogonal(&g, 0.75);
    assert!(
        audit.non_orthogonal_edges.is_empty(),
        "bpmn: non-orthogonal {:?}",
        audit.non_orthogonal_edges
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "bpmn: crossings {:?}",
        audit.route_node_crossings
    );
    assert!(
        audit.route_endpoint_issues.is_empty(),
        "bpmn: endpoints {:?}",
        audit.route_endpoint_issues
    );
    assert_eq!(
        audit.explicit_route_edges, audit.total_edges,
        "bpmn: not all edges routed"
    );
}

fn centre_lines(
    g: &Graph,
) -> (
    std::collections::BTreeSet<String>,
    std::collections::BTreeSet<String>,
) {
    let round = |v: f64| format!("{:.3}", v);
    let xs = g.nodes.iter().map(|n| round(n.center.x)).collect();
    let ys = g.nodes.iter().map(|n| round(n.center.y)).collect();
    (xs, ys)
}

#[test]
fn tabular_modes_place_items_on_the_expected_grid_and_clear_routes() {
    struct Case {
        name: &'static str,
        mode: TabularMode,
        rows: usize,
        cols: usize,
        use_fixed: bool,
        use_sketch: bool,
    }
    let cases = [
        Case {
            name: "auto_size",
            mode: TabularMode::AutoSize,
            rows: 2,
            cols: 3,
            use_fixed: false,
            use_sketch: false,
        },
        Case {
            name: "single_row",
            mode: TabularMode::SingleRow,
            rows: 1,
            cols: 6,
            use_fixed: false,
            use_sketch: false,
        },
        Case {
            name: "single_column",
            mode: TabularMode::SingleColumn,
            rows: 6,
            cols: 1,
            use_fixed: false,
            use_sketch: false,
        },
        Case {
            name: "fixed_size 2x3",
            mode: TabularMode::FixedSize,
            rows: 2,
            cols: 3,
            use_fixed: true,
            use_sketch: false,
        },
        Case {
            name: "from_sketch",
            mode: TabularMode::FromSketch,
            rows: 2,
            cols: 3,
            use_fixed: false,
            use_sketch: true,
        },
    ];
    for case in cases {
        let mut g = tabular_fixture();
        let before = g.clone();
        let mut options = LayoutOptions::default();
        options.tabular.mode = case.mode;
        if case.use_fixed {
            options.tabular.row_count = case.rows;
            options.tabular.column_count = case.cols;
        }
        let _ = case.use_sketch;

        let report = run_ok(&mut g, LayoutKind::Tabular, &options, case.name);
        assert_eq!(report.effective, LayoutKind::Tabular, "{}", case.name);
        assert_structurally_clean(&g, &format!("tabular {}", case.name));
        assert_eq!(
            g.nodes.len(),
            before.nodes.len(),
            "{}: node count",
            case.name
        );
        assert_eq!(
            g.edges.len(),
            before.edges.len(),
            "{}: edge count",
            case.name
        );
        assert_eq!(node_ids(&g), node_ids(&before), "{}: ids/order", case.name);

        let (xs, ys) = centre_lines(&g);
        assert_eq!(
            ys.len(),
            case.rows,
            "tabular {}: expected {} distinct row centres, got {} ({:?})",
            case.name,
            case.rows,
            ys.len(),
            ys
        );
        assert_eq!(
            xs.len(),
            case.cols,
            "tabular {}: expected {} distinct column centres, got {} ({:?})",
            case.name,
            case.cols,
            xs.len(),
            xs
        );
        // Tabular layout only places nodes: all edge routes must be reset.
        for (ei, e) in g.edges.iter().enumerate() {
            assert!(
                e.route.is_empty(),
                "tabular {}: edge {ei} still has a route of {} points",
                case.name,
                e.route.len()
            );
        }
        // Node sizes are not changed by tabular placement.
        for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
            assert_eq!(
                (a.width, a.height),
                (b.width, b.height),
                "{}: node {i} resized",
                case.name
            );
        }
    }
}

/// A 2x2 table with exactly one node per cell, valid for tabular ExistingTable.
fn existing_table_graph() -> Graph {
    let mut g = Graph::new();
    let owner = g.add_node(Node::group("table", Point::new(0.0, 0.0), 420.0, 260.0));
    let mut table = Table::new(owner);
    table.rows = vec![Band::new("r0", 120.0), Band::new("r1", 120.0)];
    table.columns = vec![Band::new("c0", 200.0), Band::new("c1", 200.0)];
    table.insets = Insets::uniform(10.0);
    let t = g.add_table(table);
    g.nodes[owner].table = Some(t);
    for (i, (r, c)) in [(0usize, 0usize), (0, 1), (1, 0), (1, 1)]
        .into_iter()
        .enumerate()
    {
        let mut n = Node::new(
            format!("cell{i}"),
            Point::new(50.0 + c as f64 * 100.0, 60.0 + r as f64 * 80.0),
            80.0,
            40.0,
        )
        .with_parent(owner);
        n.table = Some(t);
        n.row = Some(r);
        n.column = Some(c);
        g.add_node(n);
    }
    g
}

#[test]
fn tabular_existing_table_reuses_rows_columns_and_cells() {
    let mut g = existing_table_graph();
    let before = g.clone();
    let mut options = LayoutOptions::default();
    options.tabular.mode = TabularMode::ExistingTable;
    let report = run_ok(&mut g, LayoutKind::Tabular, &options, "existing table");
    assert_eq!(report.effective, LayoutKind::Tabular);
    assert_structurally_clean(&g, "tabular ExistingTable");
    assert_eq!(g.nodes.len(), before.nodes.len());
    assert_eq!(g.tables.len(), 1);
    let t = &g.tables[0];
    assert_eq!(t.node, 0);
    assert_eq!((t.rows.len(), t.columns.len()), (2, 2));

    for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
        assert_eq!(a.table, b.table, "existing table: node {i} table changed");
        assert_eq!(a.row, b.row, "existing table: node {i} row changed");
        assert_eq!(
            a.column, b.column,
            "existing table: node {i} column changed"
        );
    }
    assert_cells_inside_bands(&g, "tabular ExistingTable");
    // Table node must still enclose its content.
    let owner_rect = g.nodes[t.node].rect();
    for (i, n) in g.nodes.iter().enumerate() {
        if i != t.node {
            assert!(
                owner_rect.contains_rect_with_tolerance(&n.rect(), 0.75),
                "existing table: node {i} is outside the table node"
            );
        }
    }
}

#[test]
fn series_parallel_diamond_is_clean_and_non_sp_inputs_are_typed_errors() {
    let mut g = sp_diamond();
    let report = run_ok(
        &mut g,
        LayoutKind::SeriesParallel,
        &LayoutOptions::for_kind(LayoutKind::SeriesParallel),
        "sp diamond",
    );
    assert_eq!(report.effective, LayoutKind::SeriesParallel);
    assert_structurally_clean(&g, "series_parallel diamond");
    // s above the two branches, both above t; flow follows TopToBottom.
    assert!(g.nodes[0].center.y < g.nodes[1].center.y && g.nodes[0].center.y < g.nodes[2].center.y);
    assert!(g.nodes[1].center.y < g.nodes[3].center.y && g.nodes[2].center.y < g.nodes[3].center.y);

    // Wheatstone bridge: not series-parallel -> typed error, clean fallback.
    let wheatstone = || {
        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("w{i}"), 0.0, 0.0));
        }
        for (s, t) in [(0usize, 1usize), (0, 2), (1, 2), (1, 3), (2, 3)] {
            g.add_edge(s, t);
        }
        g
    };
    let mut g = wheatstone();
    let err = apply_layout(
        &mut g,
        LayoutKind::SeriesParallel,
        &LayoutOptions::for_kind(LayoutKind::SeriesParallel),
    )
    .expect_err("Wheatstone bridge is not series-parallel");
    assert!(
        matches!(err, LayoutError::NotSeriesParallel(_)),
        "expected NotSeriesParallel, got {err:?}"
    );
    assert_eq!(err.kind_str(), "not_series_parallel");

    let mut fb = wheatstone();
    let mut o = LayoutOptions::for_kind(LayoutKind::SeriesParallel);
    o.series_parallel.fallback_to_hierarchical = true;
    let report = run_ok(&mut fb, LayoutKind::SeriesParallel, &o, "sp fallback");
    assert_eq!(report.effective, LayoutKind::SeriesParallel);
    assert_structurally_clean(&fb, "series_parallel fallback");
}

#[test]
fn invalid_table_requests_and_family_preconditions_are_typed_errors() {
    // ExistingTable mode without a table.
    let mut g = tabular_fixture();
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::ExistingTable;
    let err =
        apply_layout(&mut g, LayoutKind::Tabular, &o).expect_err("no table for ExistingTable");
    assert!(
        matches!(err, LayoutError::InvalidTable(_)),
        "expected InvalidTable, got {err:?}"
    );

    // Non-ExistingTable modes must refuse to rearrange a graph with tables.
    let mut g = sample_graph("examples/swimlanes.graphml");
    let err = apply_layout(&mut g, LayoutKind::Tabular, &LayoutOptions::default())
        .expect_err("tabular AutoSize on a table graph must be rejected");
    assert!(
        matches!(err, LayoutError::InvalidTable(_)),
        "expected InvalidTable, got {err:?}"
    );
    assert_eq!(err.kind_str(), "invalid_table");

    // FixedSize cannot overflow its declared grid.
    let mut g = tabular_fixture();
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::FixedSize;
    o.tabular.row_count = 1;
    o.tabular.column_count = 2;
    let err = apply_layout(&mut g, LayoutKind::Tabular, &o).expect_err("1x2 cannot hold 6 nodes");
    assert!(
        matches!(err, LayoutError::InvalidTable(_)),
        "expected InvalidTable, got {err:?}"
    );
    assert!(
        err.to_string().contains("cannot hold 6 nodes"),
        "unhelpful error text: {err}"
    );

    // FamilyTree requires the parent -> family -> child convention.
    let mut g = dag8();
    let err = apply_layout(&mut g, LayoutKind::FamilyTree, &LayoutOptions::default())
        .expect_err("dag8 is not a family tree");
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "expected InvalidInput, got {err:?}"
    );

    // TreeMap requires nested groups or a directed rooted tree.
    let mut g = cycle_graph(6);
    let err = apply_layout(&mut g, LayoutKind::TreeMap, &LayoutOptions::default())
        .expect_err("a directed cycle has no tree hierarchy");
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "expected InvalidInput, got {err:?}"
    );
}

// ===========================================================================
// 6. Degenerate inputs
// ===========================================================================

#[test]
fn empty_and_singleton_graphs_are_safe_for_all_32() {
    for kind in LayoutKind::ALL {
        let id = kind.id();
        let options = safe_options(kind);

        let mut empty = Graph::new();
        let report = apply_layout(&mut empty, kind, &options)
            .unwrap_or_else(|e| panic!("{id} on empty graph: {e}"));
        assert_effective(&report, kind, &format!("{id} empty"));
        assert!(
            empty.nodes.is_empty() && empty.edges.is_empty(),
            "{id}: empty graph gained data"
        );

        let mut single = Graph::new();
        single.add_node(Node::at("solo", 0.0, 0.0));
        let report = apply_layout(&mut single, kind, &options)
            .unwrap_or_else(|e| panic!("{id} on singleton graph: {e}"));
        assert_effective(&report, kind, &format!("{id} singleton"));
        assert_eq!(single.nodes.len(), 1, "{id}: singleton node count changed");
        assert_eq!(single.edges.len(), 0, "{id}: singleton edge count changed");
        assert_structurally_clean(&single, &format!("{id} singleton"));
    }
}

#[test]
fn no_edge_graphs_are_safe_for_all_32() {
    for kind in LayoutKind::ALL {
        let id = kind.id();
        let mut g = isolated_nodes(4);
        let before = g.clone();
        let options = safe_options(kind);
        let report = apply_layout(&mut g, kind, &options)
            .unwrap_or_else(|e| panic!("{id} on a no-edge graph: {e}"));
        assert_effective(&report, kind, &format!("{id} no-edges"));
        assert_structurally_clean(&g, &format!("{id} no-edges"));
        assert_eq!(
            g.nodes.len(),
            before.nodes.len(),
            "{id}: node count changed"
        );
        assert_eq!(g.edges.len(), 0, "{id}: edgeless graph gained edges");
        assert_eq!(node_ids(&g), node_ids(&before), "{id}: ids/order changed");
        if kind.is_postprocessor() {
            for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
                assert_node_geometry_bits_equal(a, b, id, i);
            }
        }
    }
}

#[test]
fn self_loops_parallel_edges_and_disconnected_components() {
    // All 32 entries see the same degenerate input.  Three entries reject it
    // by documented precondition; every other entry must produce a clean graph
    // without changing counts.  Routers/label/partial must not move nodes.
    for kind in LayoutKind::ALL {
        let id = kind.id();
        let mut g = selfloop_parallel_graph();
        let before = g.clone();
        let options = safe_options(kind);
        let result = apply_layout(&mut g, kind, &options);
        match result {
            Ok(report) => {
                assert_effective(&report, kind, &format!("{id} degenerate"));
                assert_structurally_clean(&g, &format!("{id} on degenerate graph"));
                assert_eq!(
                    g.nodes.len(),
                    before.nodes.len(),
                    "{id}: node count changed"
                );
                assert_eq!(
                    g.edges.len(),
                    before.edges.len(),
                    "{id}: edge count changed"
                );
                assert_eq!(node_ids(&g), node_ids(&before), "{id}: ids/order changed");
                assert_eq!(
                    edge_keys(&g),
                    edge_keys(&before),
                    "{id}: edge ids/endpoints changed"
                );
                if kind.is_postprocessor() {
                    for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
                        assert_node_geometry_bits_equal(a, b, id, i);
                    }
                }
            }
            Err(err) => {
                let expected = match kind {
                    LayoutKind::SeriesParallel => "not_series_parallel",
                    LayoutKind::FamilyTree | LayoutKind::TreeMap => "invalid_input",
                    other => panic!("{other:?}: unexpected error on degenerate graph: {err}"),
                };
                assert_eq!(
                    err.kind_str(),
                    expected,
                    "{id}: unexpected error kind: {err}"
                );
            }
        }
    }
}

#[test]
fn disconnected_components_are_handled_by_relevant_families() {
    // Two disconnected components (a 3-node chain and a 2-node edge).  Every
    // family that accepts general / rooted-forest input must not fail or
    // overlap nodes just because the graph is disconnected.  (FamilyTree
    // rejects this shape by contract and is covered above.)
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
        LayoutKind::SeriesParallel,
        LayoutKind::RouteChannel,
        LayoutKind::RouteOrthogonal,
        LayoutKind::RouteOrganic,
        LayoutKind::RouteStraightLine,
        LayoutKind::LabelPlacement,
        LayoutKind::Components,
        LayoutKind::Random,
        LayoutKind::SwimlaneHierarchic,
        LayoutKind::SwimlaneOrganic,
        LayoutKind::Tabular,
        LayoutKind::Flowchart,
        LayoutKind::Bpmn,
        LayoutKind::Sbgn,
        LayoutKind::TreeMap,
        LayoutKind::OneClick,
    ];
    for kind in kinds {
        let id = kind.id();
        let mut g = disconnected_graph();
        let before = g.clone();
        let options = safe_options(kind);
        let report = apply_layout(&mut g, kind, &options)
            .unwrap_or_else(|e| panic!("{id} on a disconnected graph: {e}"));
        assert_effective(&report, kind, &format!("{id} disconnected"));
        assert_structurally_clean(&g, &format!("{id} disconnected"));
        assert_eq!(
            g.nodes.len(),
            before.nodes.len(),
            "{id}: node count changed"
        );
        assert_eq!(
            g.edges.len(),
            before.edges.len(),
            "{id}: edge count changed"
        );
        assert_eq!(node_ids(&g), node_ids(&before), "{id}: ids/order changed");
        if kind.is_postprocessor() {
            for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
                assert_node_geometry_bits_equal(a, b, id, i);
            }
        }
    }
}

// ===========================================================================
// 7. Catalog / documentation metadata consistency
// ===========================================================================

fn markdown_table_rows(text: &str) -> Vec<Vec<String>> {
    let mut rows = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim();
        if !trimmed.starts_with('|') {
            continue;
        }
        let cells: Vec<String> = trimmed
            .trim_matches('|')
            .split('|')
            .map(|c| c.trim().to_string())
            .collect();
        if cells.first().is_some_and(|c| c.parse::<usize>().is_ok()) {
            rows.push(cells);
        }
    }
    rows
}

fn strip_backticks(s: &str) -> &str {
    s.trim().trim_matches('`')
}

#[test]
fn catalog_matches_readme_table() {
    let catalog = raphit::catalog();
    assert_eq!(catalog.len(), 32);
    assert_eq!(LayoutKind::ALL.len(), 32);
    for (i, (info, kind)) in catalog.iter().zip(LayoutKind::ALL.iter()).enumerate() {
        assert_eq!(info.id, kind.id(), "catalog row {i} id");
        assert_eq!(
            LayoutKind::from_id(info.id),
            Some(*kind),
            "from_id round-trip for {}",
            info.id
        );
        assert_eq!(info.name, kind.display_name());
        assert_eq!(info.family, kind.family());
        assert!(!info.summary.is_empty());
    }

    // The README's catalog table must match the public catalog metadata.
    let readme = fs::read_to_string(root().join("README.md")).expect("README.md");
    let rows = markdown_table_rows(&readme);
    assert!(
        rows.len() >= 32,
        "README should contain the 32-row layout table, found {} numbered rows",
        rows.len()
    );
    for (i, kind) in LayoutKind::ALL.iter().enumerate() {
        let cells = &rows[i];
        assert!(cells.len() >= 5, "README row {i} has {} cells", cells.len());
        assert_eq!(
            cells[0].parse::<usize>().unwrap(),
            i + 1,
            "README row order"
        );
        assert_eq!(
            strip_backticks(&cells[1]),
            kind.id(),
            "README id for row {i}"
        );
        assert_eq!(
            cells[2],
            kind.display_name(),
            "README name for {}",
            kind.id()
        );
        assert_eq!(
            strip_backticks(&cells[3]),
            kind.family(),
            "README family for {}",
            kind.id()
        );
        assert!(!cells[4].is_empty(), "README summary for {}", kind.id());
    }
}
