//! Integration tests for the three orthogonally laid-out entries:
//! `orthogonal_classic`, `orthogonal_uml` and `orthogonal_compact`.
//!
//! The central invariant is a clean `validation::audit_orthogonal`: every edge
//! is an explicit axis-aligned polyline with border endpoints and no route
//! passes through an unrelated node.  On top of that the tests cover the
//! entry-specific behaviour (UML flow, Classic styles/substructures/options,
//! Compact packing/aspect ratio/costs), orientation handling, determinism and
//! degenerate inputs.

use std::collections::BTreeSet;
use std::time::Instant;

use raphit::validation::{
    audit_orthogonal, boundary_endpoint_issues, flow_violations, structural_issues,
};
use raphit::{
    apply_layout, CompactPlacement, Edge, Graph, LayoutKind, LayoutOptions, Node, Orientation,
    OrthogonalLayoutStyle, Point, Rect, Rng, SubstructureStyle,
};

const KINDS: [LayoutKind; 3] = [
    LayoutKind::OrthogonalClassic,
    LayoutKind::OrthogonalUml,
    LayoutKind::OrthogonalCompact,
];

fn options_for(kind: LayoutKind) -> LayoutOptions {
    LayoutOptions::for_kind(kind)
}

// ---------------------------------------------------------------------------
// Graph builders
// ---------------------------------------------------------------------------

fn make_path(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(format!("n{i}"), i as f64 * 100.0, 0.0));
    }
    for i in 0..n.saturating_sub(1) {
        g.add_edge(i, i + 1);
    }
    g
}

fn make_tree(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(
            format!("n{i}"),
            (i % 3) as f64 * 120.0,
            (i / 3) as f64 * 80.0,
        ));
    }
    for i in 1..n {
        g.add_edge((i - 1) / 2, i);
    }
    g
}

fn make_dag(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(
            format!("n{i}"),
            (i % 4) as f64 * 110.0,
            (i / 4) as f64 * 90.0,
        ));
    }
    for i in 0..n {
        if i + 1 < n {
            g.add_edge(i, i + 1);
        }
        if i + 3 < n {
            g.add_edge(i, i + 3);
        }
    }
    g
}

fn make_cycle(n: usize) -> Graph {
    let mut g = make_path(n);
    if n >= 2 {
        g.add_edge(n - 1, 0);
    }
    g
}

/// Undirected grid (all edges explicitly `directed(false)`).
fn make_grid(rows: usize, cols: usize) -> Graph {
    let mut g = Graph::new();
    for r in 0..rows {
        for c in 0..cols {
            g.add_node(Node::at(
                format!("g{r}_{c}"),
                c as f64 * 120.0,
                r as f64 * 90.0,
            ));
        }
    }
    let id = |r: usize, c: usize| r * cols + c;
    for r in 0..rows {
        for c in 0..cols {
            if c + 1 < cols {
                g.add_edge_with(Edge::new(id(r, c), id(r, c + 1)).directed(false));
            }
            if r + 1 < rows {
                g.add_edge_with(Edge::new(id(r, c), id(r + 1, c)).directed(false));
            }
        }
    }
    g
}

/// Connected random graph with varied node sizes: a random spanning tree plus
/// `extra` random edges (directed by default).
fn make_random(n: usize, extra: usize, seed: u64) -> Graph {
    let mut rng = Rng::new(seed);
    let mut g = Graph::new();
    for i in 0..n {
        let w = rng.range_f64(30.0, 120.0);
        let h = rng.range_f64(24.0, 70.0);
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h));
    }
    for i in 1..n {
        let p = rng.below(i);
        g.add_edge(p, i);
    }
    for _ in 0..extra {
        let a = rng.below(n);
        let b = rng.below(n);
        if a != b {
            g.add_edge(a, b);
        }
    }
    g
}

fn make_star(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(format!("s{i}"), 0.0, 0.0));
    }
    for i in 1..n {
        g.add_edge(0, i);
    }
    g
}

/// Tree with deliberately varied widths and heights.
fn make_varied_tree(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        let w = 40.0 + (i * 17 % 90) as f64;
        let h = 24.0 + (i * 11 % 50) as f64;
        g.add_node(Node::new(
            format!("v{i}"),
            Point::new((i * 13 % 7) as f64 * 9.0, (i * 5 % 4) as f64 * 11.0),
            w,
            h,
        ));
    }
    for i in 1..n {
        g.add_edge((i - 1) / 2, i);
    }
    g
}

/// h0 - a - b - c - h1 with two leaves at each hub.  Nodes 1, 2, 3 are the
/// degree-two chain between the two branching hubs.
fn make_embedded_chain() -> Graph {
    let mut g = Graph::new();
    for name in ["h0", "a", "b", "c", "h1", "l1", "l2", "l3", "l4"] {
        g.add_node(Node::at(name, 0.0, 0.0));
    }
    for (a, b) in [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 4),
        (0, 5),
        (0, 6),
        (4, 7),
        (4, 8),
    ] {
        g.add_edge(a, b);
    }
    g
}

/// Parallel edges, self-loops (on a leaf and on a node with a loop only) and a
/// disconnected component.
fn make_degenerate() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::new("b", Point::new(200.0, 120.0), 120.0, 50.0));
    let c = g.add_node(Node::at("c", 350.0, 30.0));
    g.add_edge(a, b);
    g.add_edge(a, b);
    g.add_edge(b, a);
    g.add_edge(a, a);
    g.add_edge(c, c);
    let d = g.add_node(Node::at("d", 500.0, 300.0));
    let e = g.add_node(Node::at("e", 620.0, 300.0));
    g.add_edge(d, e);
    g
}

/// Two disconnected path components with mixed node sizes (used for grid
/// snapping across packed component blocks).
fn make_disconnected_mixed() -> Graph {
    let mut g = Graph::new();
    for i in 0..5 {
        g.add_node(
            Node::at(format!("c0_{i}"), 0.0, 0.0)
                .with_size(40.0 + i as f64 * 17.0, 26.0 + i as f64 * 7.0),
        );
    }
    for i in 0..5 {
        g.add_node(
            Node::at(format!("c1_{i}"), 0.0, 0.0)
                .with_size(40.0 + i as f64 * 17.0, 26.0 + i as f64 * 7.0),
        );
    }
    for i in 0..4 {
        g.add_edge(i, i + 1);
        g.add_edge(5 + i, 5 + i + 1);
    }
    g
}

// ---------------------------------------------------------------------------
// Assertions / small helpers
// ---------------------------------------------------------------------------

fn assert_clean(kind: LayoutKind, g: &Graph, label: &str) {
    let structural = structural_issues(g, 0.75);
    assert!(
        structural.is_empty(),
        "{label} {kind:?}: structural issues: {structural:#?}"
    );
    let audit = audit_orthogonal(g, 0.75);
    assert!(
        audit.non_orthogonal_edges.is_empty(),
        "{label} {kind:?}: non-orthogonal edges {:?}",
        audit.non_orthogonal_edges
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "{label} {kind:?}: route-node crossings {:?}",
        audit.route_node_crossings
    );
    assert!(
        audit.route_endpoint_issues.is_empty(),
        "{label} {kind:?}: endpoint issues {:?}",
        audit.route_endpoint_issues
    );
    assert_eq!(
        audit.explicit_route_edges, audit.total_edges,
        "{label} {kind:?}: not every edge has an explicit route"
    );
    let boundary = boundary_endpoint_issues(g, 1.0);
    assert!(
        boundary.is_empty(),
        "{label} {kind:?}: endpoints not on the node border for edges {boundary:?}"
    );
    assert!(
        g.edges.iter().all(|e| e.route.len() >= 2),
        "{label} {kind:?}: route too short"
    );
}

fn run(kind: LayoutKind, g: &Graph, o: &LayoutOptions) -> Graph {
    let mut out = g.clone();
    apply_layout(&mut out, kind, o).unwrap_or_else(|e| panic!("{kind:?} failed: {e}"));
    assert_clean(kind, &out, "run");
    out
}

fn bounds(g: &Graph) -> Rect {
    let mut b = g.nodes[0].rect();
    for n in &g.nodes[1..] {
        b = b.union(&n.rect());
    }
    b
}

fn area(g: &Graph) -> f64 {
    let b = bounds(g);
    b.width * b.height
}

fn aspect(g: &Graph) -> f64 {
    let b = bounds(g);
    b.width / b.height.max(1e-9)
}

fn json(g: &Graph) -> String {
    serde_json::to_string(g).expect("graph serializes")
}

fn bends(g: &Graph) -> usize {
    audit_orthogonal(g, 0.75).bends
}

fn crossings(g: &Graph) -> usize {
    audit_orthogonal(g, 0.75).crossings
}

fn on_grid(g: &Graph, gs: f64) -> bool {
    g.nodes.iter().all(|n| {
        ((n.center.x / gs).round() * gs - n.center.x).abs() < 1e-6
            && ((n.center.y / gs).round() * gs - n.center.y).abs() < 1e-6
    })
}

fn on_bbox_boundary(g: &Graph) -> bool {
    let b = bounds(g);
    g.nodes.iter().all(|n| {
        let r = n.rect();
        (r.left() - b.left()).abs() < 1e-6
            || (r.right() - b.right()).abs() < 1e-6
            || (r.top() - b.top()).abs() < 1e-6
            || (r.bottom() - b.bottom()).abs() < 1e-6
    })
}

fn first_last_segment(route: &[Point]) -> (f64, f64) {
    assert!(route.len() >= 2);
    let first = route[0].distance(route[1]);
    let last = route[route.len() - 1].distance(route[route.len() - 2]);
    (first, last)
}

// ---------------------------------------------------------------------------
// 1. Structural validity and the orthogonal route audit
// ---------------------------------------------------------------------------

#[test]
fn all_entries_clean_on_representative_graph_families() {
    let graphs: Vec<(&str, Graph)> = vec![
        ("path6", make_path(6)),
        ("tree9", make_tree(9)),
        ("dag8", make_dag(8)),
        ("cycle5", make_cycle(5)),
        ("grid4x4", make_grid(4, 4)),
        ("random26", make_random(26, 18, 7)),
        ("degenerate", make_degenerate()),
        ("star12", make_star(12)),
        ("embedded_chain", make_embedded_chain()),
    ];
    for kind in KINDS {
        for (name, base) in &graphs {
            let g = run(kind, base, &options_for(kind));
            assert_clean(kind, &g, name);
        }
    }
}

#[test]
fn orientation_variants_are_clean_for_every_entry() {
    let base = make_random(14, 8, 31);
    for kind in KINDS {
        for orientation in Orientation::ALL {
            let mut o = options_for(kind);
            o.orientation = orientation;
            let g = run(kind, &base, &o);
            assert_clean(kind, &g, &format!("random14 {orientation:?}"));
        }
    }
}

// ---------------------------------------------------------------------------
// 2. UML Style: directed layering and flow
// ---------------------------------------------------------------------------

#[test]
fn uml_dag_flow_respects_every_orientation() {
    for orientation in Orientation::ALL {
        let mut o = options_for(LayoutKind::OrthogonalUml);
        o.orientation = orientation;
        let g = run(LayoutKind::OrthogonalUml, &make_dag(9), &o);
        let violations = flow_violations(&g, orientation, 1.0);
        assert!(
            violations.is_empty(),
            "UML flow violated for {orientation:?}: {violations:?}"
        );
    }
    // In canonical top-to-bottom coordinates every DAG edge must point down.
    let g = run(
        LayoutKind::OrthogonalUml,
        &make_dag(9),
        &options_for(LayoutKind::OrthogonalUml),
    );
    for e in &g.edges {
        assert!(e.directed);
        assert!(
            g.nodes[e.source].center.y < g.nodes[e.target].center.y - 1.0,
            "UML edge {} -> {} does not flow downward",
            e.source,
            e.target
        );
    }
}

#[test]
fn uml_directed_only_controls_which_edges_drive_ranks() {
    // An acyclic "grid DAG" whose edges are all marked undirected.
    let base = make_grid(3, 3);
    let mut default_opts = options_for(LayoutKind::OrthogonalUml);
    default_opts.orthogonal.directed_only = true;
    let g_default = run(LayoutKind::OrthogonalUml, &base, &default_opts);

    let mut all_directed = options_for(LayoutKind::OrthogonalUml);
    all_directed.orthogonal.directed_only = false;
    let g_all = run(LayoutKind::OrthogonalUml, &base, &all_directed);

    // With directed_only=false every edge participates in ranking, so the
    // grid's right/down edges must flow downward.
    for e in &g_all.edges {
        assert!(
            g_all.nodes[e.source].center.y < g_all.nodes[e.target].center.y - 1.0,
            "directed_only=false: edge {} -> {} not ranked",
            e.source,
            e.target
        );
    }
    assert_ne!(json(&g_default), json(&g_all));
}

#[test]
fn uml_feedback_edges_do_not_break_forward_flow() {
    let mut base = make_dag(6);
    base.add_edge(5, 0);
    base.add_edge(4, 1);
    let g = run(
        LayoutKind::OrthogonalUml,
        &base,
        &options_for(LayoutKind::OrthogonalUml),
    );
    // The forward chain of the DAG must still point downward.
    for i in 0..5 {
        assert!(
            g.nodes[i].center.y + 1.0 < g.nodes[i + 1].center.y,
            "forward chain edge {i} -> {} broke flow",
            i + 1
        );
    }
}

#[test]
fn uml_automatic_edge_grouping_shares_source_ports() {
    let mut base = Graph::new();
    for i in 0..4 {
        base.add_node(Node::at(format!("b{i}"), 0.0, 0.0));
    }
    base.add_edge(0, 1);
    base.add_edge(0, 2);
    base.add_edge(0, 3);
    base.add_edge(1, 3);

    let mut grouped_opts = options_for(LayoutKind::OrthogonalUml);
    grouped_opts.orthogonal.automatic_edge_grouping = true;
    let grouped = run(LayoutKind::OrthogonalUml, &base, &grouped_opts);
    let plain = run(
        LayoutKind::OrthogonalUml,
        &base,
        &options_for(LayoutKind::OrthogonalUml),
    );

    let starts = |g: &Graph| -> Vec<Point> { (0..3).map(|i| g.edges[i].route[0]).collect() };
    let gs = starts(&grouped);
    assert!(
        gs[0] == gs[1] && gs[1] == gs[2],
        "grouped outgoing edges should share their source port: {gs:?}"
    );
    let ps = starts(&plain);
    assert!(
        ps[0] != ps[1] || ps[1] != ps[2],
        "without grouping outgoing edges should get distinct ports: {ps:?}"
    );
    assert_ne!(json(&grouped), json(&plain));
    assert_clean(LayoutKind::OrthogonalUml, &grouped, "grouped");
    assert_clean(LayoutKind::OrthogonalUml, &plain, "plain");
}

// ---------------------------------------------------------------------------
// 3. Classic: layout styles, grid, alignment, sketch, substructures
// ---------------------------------------------------------------------------

#[test]
fn classic_layout_styles_size_and_place_differently() {
    let base = make_varied_tree(8);
    let orig_sizes: Vec<(f64, f64)> = base.nodes.iter().map(|n| (n.width, n.height)).collect();
    let styles = [
        ("Normal", OrthogonalLayoutStyle::Normal),
        ("UniformNodes", OrthogonalLayoutStyle::UniformNodes),
        ("BoxNodes", OrthogonalLayoutStyle::BoxNodes),
        ("Mixed", OrthogonalLayoutStyle::Mixed),
        ("FixedBoxNodes", OrthogonalLayoutStyle::FixedBoxNodes),
        ("FixedMixed", OrthogonalLayoutStyle::FixedMixed),
    ];
    let mut outs: Vec<Graph> = Vec::new();
    for (name, style) in styles {
        let mut o = options_for(LayoutKind::OrthogonalClassic);
        o.orthogonal.style = style;
        let g = run(LayoutKind::OrthogonalClassic, &base, &o);
        assert_clean(LayoutKind::OrthogonalClassic, &g, name);
        let sizes: Vec<(f64, f64)> = g.nodes.iter().map(|n| (n.width, n.height)).collect();
        let all_equal = sizes.iter().all(|s| *s == sizes[0]);
        match style {
            OrthogonalLayoutStyle::Normal => assert_eq!(sizes, orig_sizes, "Normal keeps sizes"),
            OrthogonalLayoutStyle::UniformNodes => {
                assert!(all_equal, "UniformNodes must make all nodes equally sized");
                assert_ne!(sizes, orig_sizes);
            }
            OrthogonalLayoutStyle::BoxNodes => {
                assert_ne!(sizes, orig_sizes, "BoxNodes resizes nodes by degree");
                assert!(!all_equal, "BoxNodes is degree-dependent, not uniform");
            }
            OrthogonalLayoutStyle::Mixed => {
                assert!(all_equal, "Mixed resizes all nodes to an equal box size");
                assert_ne!(sizes, orig_sizes);
            }
            OrthogonalLayoutStyle::FixedBoxNodes | OrthogonalLayoutStyle::FixedMixed => {
                assert_eq!(sizes, orig_sizes, "{name} keeps the original sizes");
            }
        }
        outs.push(g);
    }
    // All six styles must produce different drawings.
    for i in 0..outs.len() {
        for j in (i + 1)..outs.len() {
            assert_ne!(
                json(&outs[i]),
                json(&outs[j]),
                "styles {} and {} gave identical output",
                styles[i].0,
                styles[j].0
            );
        }
    }
}

#[test]
fn classic_grid_alignment_works_for_all_entries_and_disconnected_blocks() {
    let base = make_disconnected_mixed();
    for kind in KINDS {
        let mut o = options_for(kind);
        o.orthogonal.grid = true;
        o.orthogonal.grid_spacing = 25.0;
        let g_on = run(kind, &base, &o);
        assert!(
            on_grid(&g_on, 25.0),
            "{kind:?}: not all node centres lie on the 25 px grid: {:?}",
            g_on.nodes
                .iter()
                .map(|n| (n.center.x, n.center.y))
                .collect::<Vec<_>>()
        );
        assert_clean(kind, &g_on, "grid on");

        let mut o_off = options_for(kind);
        o_off.orthogonal.grid = false;
        let g_off = run(kind, &base, &o_off);
        assert_ne!(
            json(&g_on),
            json(&g_off),
            "{kind:?}: grid option had no effect"
        );
        assert!(
            !on_grid(&g_off, 25.0),
            "{kind:?}: grid=false unexpectedly snapped every centre"
        );
    }

    // Compact's `for_kind` default turns grid snapping on (spacing 20).
    let compact = run(
        LayoutKind::OrthogonalCompact,
        &make_varied_tree(12),
        &options_for(LayoutKind::OrthogonalCompact),
    );
    assert!(
        on_grid(&compact, 20.0),
        "compact default should snap centres to the grid"
    );
}

#[test]
fn classic_degree_one_alignment_and_from_sketch() {
    // Degree-one alignment: on a path, `align_degree_one_nodes` aligns at
    // least one leaf with its neighbour; without it no leaf is aligned.
    let aligned = |g: &Graph| -> bool {
        (0..g.nodes.len()).any(|i| {
            let nbrs = g.neighbors(i);
            nbrs.len() == 1 && (g.nodes[i].center.x - g.nodes[nbrs[0]].center.x).abs() < 1e-6
        })
    };
    let mut on_opts = options_for(LayoutKind::OrthogonalClassic);
    on_opts.orthogonal.use_substructures = false;
    on_opts.orthogonal.align_degree_one_nodes = true;
    let g_on = run(LayoutKind::OrthogonalClassic, &make_path(5), &on_opts);
    let mut off_opts = on_opts.clone();
    off_opts.orthogonal.align_degree_one_nodes = false;
    let g_off = run(LayoutKind::OrthogonalClassic, &make_path(5), &off_opts);
    assert!(
        aligned(&g_on),
        "align=true should align at least one degree-one node"
    );
    assert!(
        !aligned(&g_off),
        "align=false should not align degree-one nodes"
    );
    assert_ne!(json(&g_on), json(&g_off));

    // From sketch: the input y positions determine the layer order.
    let sketch_input = || {
        let mut g = Graph::new();
        g.add_node(Node::at("n0", 0.0, 0.0));
        g.add_node(Node::at("n1", 0.0, 300.0));
        g.add_node(Node::at("n2", 0.0, 100.0));
        g.add_node(Node::at("n3", 0.0, 200.0));
        for i in 0..3 {
            g.add_edge(i, i + 1);
        }
        g
    };
    let mut normal_opts = options_for(LayoutKind::OrthogonalClassic);
    normal_opts.orthogonal.use_substructures = false;
    let normal = run(LayoutKind::OrthogonalClassic, &sketch_input(), &normal_opts);
    let mut sketch_opts = normal_opts.clone();
    sketch_opts.orthogonal.from_sketch = true;
    let sketched = run(LayoutKind::OrthogonalClassic, &sketch_input(), &sketch_opts);
    assert!(
        normal.nodes[1].center.y < normal.nodes[2].center.y,
        "without from_sketch the path is layered in path order"
    );
    assert!(
        sketched.nodes[2].center.y < sketched.nodes[1].center.y,
        "from_sketch should follow the input y ordering"
    );
    assert_ne!(json(&normal), json(&sketched));

    // UML keeps the directed flow in sketch mode.
    let mut uml_opts = options_for(LayoutKind::OrthogonalUml);
    uml_opts.orthogonal.from_sketch = true;
    let uml = run(LayoutKind::OrthogonalUml, &make_dag(8), &uml_opts);
    assert!(flow_violations(&uml, Orientation::TopToBottom, 1.0).is_empty());
}

#[test]
fn classic_cycle_tree_and_chain_substructures() {
    // --- cycle ring --------------------------------------------------------
    let ring = run(
        LayoutKind::OrthogonalClassic,
        &make_cycle(6),
        &options_for(LayoutKind::OrthogonalClassic),
    );
    assert!(
        on_bbox_boundary(&ring),
        "cycle ring nodes should lie on the bounding rectangle"
    );
    let xs: BTreeSet<i64> = ring
        .nodes
        .iter()
        .map(|n| (n.center.x * 10.0).round() as i64)
        .collect();
    let ys: BTreeSet<i64> = ring
        .nodes
        .iter()
        .map(|n| (n.center.y * 10.0).round() as i64)
        .collect();
    assert!(
        xs.len() <= 3 && ys.len() <= 3,
        "cycle ring should be a rectangle (xs={xs:?}, ys={ys:?})"
    );

    let mut bends_opts = options_for(LayoutKind::OrthogonalClassic);
    bends_opts.orthogonal.cycle_style = SubstructureStyle::CircularBendsAtCorners;
    let bends_ring = run(LayoutKind::OrthogonalClassic, &make_cycle(6), &bends_opts);
    assert!(on_bbox_boundary(&bends_ring));
    assert_ne!(json(&ring), json(&bends_ring));

    let mut none_opts = options_for(LayoutKind::OrthogonalClassic);
    none_opts.orthogonal.cycle_style = SubstructureStyle::None;
    let no_ring = run(LayoutKind::OrthogonalClassic, &make_cycle(6), &none_opts);
    assert!(
        !on_bbox_boundary(&no_ring),
        "cycle_style=None should use general layered placement"
    );
    assert_ne!(json(&ring), json(&no_ring));

    // --- path / chain straightening ---------------------------------------
    let path = run(
        LayoutKind::OrthogonalClassic,
        &make_path(6),
        &options_for(LayoutKind::OrthogonalClassic),
    );
    assert!(
        path.nodes
            .iter()
            .all(|n| (n.center.x - path.nodes[0].center.x).abs() < 1e-6),
        "a path substructure is straightened into one column"
    );
    let mut nosub_opts = options_for(LayoutKind::OrthogonalClassic);
    nosub_opts.orthogonal.use_substructures = false;
    let path_general = run(LayoutKind::OrthogonalClassic, &make_path(6), &nosub_opts);
    assert!(!path_general
        .nodes
        .iter()
        .all(|n| (n.center.x - path_general.nodes[0].center.x).abs() < 1e-6));
    assert_ne!(json(&path), json(&path_general));

    // --- embedded degree-two chain -----------------------------------------
    let chain = run(
        LayoutKind::OrthogonalClassic,
        &make_embedded_chain(),
        &options_for(LayoutKind::OrthogonalClassic),
    );
    let chain_general = run(
        LayoutKind::OrthogonalClassic,
        &make_embedded_chain(),
        &nosub_opts,
    );
    let (b, c) = (&chain.nodes[2], &chain.nodes[3]);
    assert!(
        (b.center.x - c.center.x).abs() < 1e-6,
        "embedded chain nodes should be aligned"
    );
    let (gb, gc) = (&chain_general.nodes[2], &chain_general.nodes[3]);
    assert!(
        (gb.center.x - gc.center.x).abs() > 1e-3,
        "chain straightening should change the layout"
    );
    assert_ne!(json(&chain), json(&chain_general));

    // --- tree style Layered vs Compact -------------------------------------
    let mut layered_opts = options_for(LayoutKind::OrthogonalClassic);
    layered_opts.orthogonal.tree_style = SubstructureStyle::Layered;
    let layered = run(LayoutKind::OrthogonalClassic, &make_tree(16), &layered_opts);
    let mut compact_opts = options_for(LayoutKind::OrthogonalClassic);
    compact_opts.orthogonal.tree_style = SubstructureStyle::Compact;
    let compact = run(LayoutKind::OrthogonalClassic, &make_tree(16), &compact_opts);
    assert!(
        area(&compact) < area(&layered),
        "Compact tree style should tighten the drawing"
    );
}

#[test]
fn classic_uniform_port_assignment_changes_routing() {
    let base = make_star(6);
    let mut uniform_opts = options_for(LayoutKind::OrthogonalClassic);
    uniform_opts.orthogonal.uniform_port_assignment = true;
    let uniform = run(LayoutKind::OrthogonalClassic, &base, &uniform_opts);
    let mut directional_opts = uniform_opts.clone();
    directional_opts.orthogonal.uniform_port_assignment = false;
    let directional = run(LayoutKind::OrthogonalClassic, &base, &directional_opts);
    assert_ne!(json(&uniform), json(&directional));
    assert_clean(LayoutKind::OrthogonalClassic, &uniform, "uniform ports");
    assert_clean(
        LayoutKind::OrthogonalClassic,
        &directional,
        "directional ports",
    );
}

#[test]
fn minimum_first_and_last_segment_lengths_are_respected() {
    for kind in KINDS {
        for base in [make_tree(8), make_grid(3, 3)] {
            let mut o = options_for(kind);
            o.orthogonal.min_first_segment_length = 25.0;
            o.orthogonal.min_last_segment_length = 20.0;
            o.orthogonal.min_segment_length = 18.0;
            let g = run(kind, &base, &o);
            assert_clean(kind, &g, "min segments");
            for (ei, e) in g.edges.iter().enumerate() {
                let (first, last) = first_last_segment(&e.route);
                assert!(
                    first >= 25.0 - 1e-6,
                    "{kind:?}: edge {ei} first segment {first} < 25"
                );
                assert!(
                    last >= 20.0 - 1e-6,
                    "{kind:?}: edge {ei} last segment {last} < 20"
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 4. Compact: packing, aspect ratio, compactness, cost options
// ---------------------------------------------------------------------------

#[test]
fn compact_placement_strategies_aspect_ratio_and_compactness() {
    // Rows vs PackedCompactRectangle.
    let base = make_varied_tree(16);
    let mut rows_opts = options_for(LayoutKind::OrthogonalCompact);
    rows_opts.orthogonal.compact_placement = CompactPlacement::Rows;
    let rows = run(LayoutKind::OrthogonalCompact, &base, &rows_opts);
    let mut packed_opts = options_for(LayoutKind::OrthogonalCompact);
    packed_opts.orthogonal.compact_placement = CompactPlacement::PackedCompactRectangle;
    let packed = run(LayoutKind::OrthogonalCompact, &base, &packed_opts);
    assert_ne!(
        json(&rows),
        json(&packed),
        "Rows and PackedCompactRectangle should differ"
    );
    assert!(
        area(&packed) <= area(&rows) * 1.001,
        "packed rectangle should not be larger than rows"
    );

    // Aspect ratio drives the drawing shape.
    let aspect_base = make_tree(16);
    let mut aspects = Vec::new();
    for ar in [0.5_f64, 1.5, 2.5] {
        let mut o = options_for(LayoutKind::OrthogonalCompact);
        o.orthogonal.compact_placement = CompactPlacement::Rows;
        o.orthogonal.aspect_ratio = ar;
        let g = run(LayoutKind::OrthogonalCompact, &aspect_base, &o);
        aspects.push(aspect(&g));
    }
    assert!(
        aspects[0] < aspects[1] && aspects[1] < aspects[2],
        "aspect ratio option should change the drawing aspect: {aspects:?}"
    );

    // Compactness: on a star the packed layout must be much smaller than the
    // layered Classic drawing.
    let classic = run(
        LayoutKind::OrthogonalClassic,
        &make_star(30),
        &options_for(LayoutKind::OrthogonalClassic),
    );
    let compact = run(
        LayoutKind::OrthogonalCompact,
        &make_star(30),
        &options_for(LayoutKind::OrthogonalCompact),
    );
    assert!(
        area(&compact) < area(&classic) * 0.7,
        "compact area {:.0} should be materially smaller than classic area {:.0}",
        area(&compact),
        area(&classic)
    );
}

#[test]
fn compact_cost_and_router_options_change_routing() {
    let base = make_tree(12);
    let run_with = |f: &dyn Fn(&mut LayoutOptions)| -> Graph {
        let mut g = base.clone();
        let mut o = options_for(LayoutKind::OrthogonalCompact);
        f(&mut o);
        apply_layout(&mut g, LayoutKind::OrthogonalCompact, &o).unwrap();
        assert_clean(LayoutKind::OrthogonalCompact, &g, "compact option");
        g
    };

    let hq = run_with(&|_| {});
    let pattern = run_with(&|o| o.orthogonal.path_finding_high_quality = false);
    assert_ne!(
        json(&hq),
        json(&pattern),
        "high-quality vs pattern router should differ"
    );

    let bend_low = run_with(&|o| o.orthogonal.bend_cost = 0.0);
    let bend_high = run_with(&|o| o.orthogonal.bend_cost = 10.0);
    assert!(
        bends(&bend_high) <= bends(&bend_low),
        "higher bend cost should not increase bends ({} vs {})",
        bends(&bend_high),
        bends(&bend_low)
    );
    assert_ne!(json(&bend_low), json(&bend_high));

    let cross_low = run_with(&|o| o.orthogonal.edge_crossing_cost = 0.0);
    let cross_high = run_with(&|o| o.orthogonal.edge_crossing_cost = 20.0);
    assert!(
        crossings(&cross_high) <= crossings(&cross_low),
        "higher crossing cost should not increase crossings ({} vs {})",
        crossings(&cross_high),
        crossings(&cross_low)
    );
    assert_ne!(json(&cross_low), json(&cross_high));

    let space0 = run_with(&|o| o.orthogonal.space_driven_ratio = 0.0);
    let space1 = run_with(&|o| o.orthogonal.space_driven_ratio = 1.0);
    assert_ne!(
        json(&space0),
        json(&space1),
        "space_driven_ratio should affect routing"
    );

    let overlap_low = run_with(&|o| o.orthogonal.node_overlap_cost = 1.0);
    let overlap_high = run_with(&|o| o.orthogonal.node_overlap_cost = 1000.0);
    assert_ne!(
        json(&overlap_low),
        json(&overlap_high),
        "node_overlap_cost should affect routing"
    );
}

// ---------------------------------------------------------------------------
// 5. Parallel edges, self-loops, degenerate inputs
// ---------------------------------------------------------------------------

#[test]
fn parallel_edges_receive_distinct_orthogonal_routes() {
    for kind in KINDS {
        let mut g = Graph::new();
        g.add_node(Node::at("a", 0.0, 0.0));
        g.add_node(Node::at("b", 200.0, 100.0));
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        let g = run(kind, &g, &options_for(kind));
        assert_clean(kind, &g, "parallel edges");
        let routes: Vec<&Vec<Point>> = g.edges.iter().map(|e| &e.route).collect();
        for i in 0..routes.len() {
            for j in (i + 1)..routes.len() {
                assert_ne!(
                    routes[i], routes[j],
                    "{kind:?}: parallel edges {i} and {j} share the same route"
                );
            }
        }
    }
}

#[test]
fn self_loops_are_small_orthogonal_loops_outside_the_node() {
    for kind in KINDS {
        let g = run(kind, &make_degenerate(), &options_for(kind));
        assert_clean(kind, &g, "degenerate");
        let mut loop_count = 0;
        for e in &g.edges {
            if e.source != e.target {
                continue;
            }
            loop_count += 1;
            assert!(
                e.route.len() >= 4,
                "{kind:?}: self-loop route is not a loop: {:?}",
                e.route
            );
            let node = &g.nodes[e.source];
            let inner = node.rect().inflate(-0.25);
            for p in &e.route {
                assert!(
                    !inner.contains_point(*p),
                    "{kind:?}: self-loop point {p:?} lies inside its node"
                );
            }
            let outer = node.rect().inflate(0.5);
            assert!(
                e.route.iter().any(|p| !outer.contains_point(*p)),
                "{kind:?}: self-loop does not leave the node: {:?}",
                e.route
            );
        }
        assert!(loop_count >= 2, "the degenerate graph has two self-loops");

        // Tiny nodes (1x1, 2x2, 3x1) with a self-loop must still work.
        let mut tiny = Graph::new();
        tiny.add_node(Node::new("t0", Point::ZERO, 1.0, 1.0));
        tiny.add_node(Node::new("t1", Point::new(100.0, 50.0), 2.0, 2.0));
        tiny.add_node(Node::new("t2", Point::new(30.0, 110.0), 3.0, 1.0));
        tiny.add_edge(0, 1);
        tiny.add_edge(1, 2);
        tiny.add_edge(2, 0);
        tiny.add_edge(1, 1);
        let tg = run(kind, &tiny, &options_for(kind));
        assert_clean(kind, &tg, "tiny nodes");
    }
}

#[test]
fn deterministic_output_and_degenerate_inputs() {
    for kind in KINDS {
        // Empty graph.
        let mut empty = Graph::new();
        assert!(apply_layout(&mut empty, kind, &options_for(kind)).is_ok());
        assert!(empty.nodes.is_empty() && empty.edges.is_empty());
        assert_clean(kind, &empty, "empty");

        // Singleton.
        let mut one = Graph::new();
        one.add_node(Node::at("solo", 0.0, 0.0));
        let one = run(kind, &one, &options_for(kind));
        assert_clean(kind, &one, "singleton");

        // Two nodes / one edge.
        let mut two = Graph::new();
        two.add_node(Node::at("a", 0.0, 0.0));
        two.add_node(Node::at("b", 40.0, 10.0));
        two.add_edge(0, 1);
        let two = run(kind, &two, &options_for(kind));
        assert_clean(kind, &two, "two nodes");
        assert!(two.edges[0].route.len() >= 2);

        // Disconnected isolated nodes.
        let mut iso = Graph::new();
        for i in 0..5 {
            iso.add_node(Node::at(format!("i{i}"), i as f64 * 30.0, 0.0));
        }
        let iso = run(kind, &iso, &options_for(kind));
        assert_clean(kind, &iso, "isolated nodes");

        // Deterministic rerun: byte-identical JSON for the same input/options.
        let base = make_random(20, 12, 3);
        let mut a = base.clone();
        let mut b = base.clone();
        let o = options_for(kind);
        apply_layout(&mut a, kind, &o).unwrap();
        apply_layout(&mut b, kind, &o).unwrap();
        assert_eq!(json(&a), json(&b), "{kind:?}: rerun is not deterministic");
        assert_clean(kind, &a, "deterministic rerun");
    }
}

// ---------------------------------------------------------------------------
// 6. Modest performance guard
// ---------------------------------------------------------------------------

#[test]
fn sixty_node_random_graphs_finish_promptly() {
    let base = make_random(60, 40, 77);
    let mut total = 0.0_f64;
    for kind in KINDS {
        let mut g = base.clone();
        let start = Instant::now();
        apply_layout(&mut g, kind, &options_for(kind)).unwrap();
        let secs = start.elapsed().as_secs_f64();
        assert_clean(kind, &g, "random60");
        assert!(
            secs < 10.0,
            "{kind:?} took {secs:.2}s on a 60-node random graph (debug build)"
        );
        total += secs;
    }
    assert!(
        total < 15.0,
        "all three layouts took {total:.2}s together on the 60-node graph"
    );
}
