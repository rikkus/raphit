//! Integration tests for the Family Tree and Tree Map layouts.

use std::collections::BTreeMap;
use std::path::PathBuf;

use raphit::geometry::{Insets, Point, Rect};
use raphit::graphml::read_graphml;
use raphit::validation::{
    audit_orthogonal, group_containment_violations, node_overlaps, route_endpoint_issues,
    route_node_crossings, structural_issues,
};
use raphit::{
    apply_layout, Alignment, ComponentStyle, Edge, FamilySortOrder, Graph, LayoutError, LayoutKind,
    LayoutOptions, Node, Orientation, TreeMapLeafOrder, TreeMapOrder, TreeMapTiling, TreeMapWeight,
};

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn sample(rel: &str) -> Graph {
    read_graphml(root().join("testdata/graphml").join(rel)).unwrap()
}

fn assert_clean(g: &Graph, label: &str) {
    let issues = structural_issues(g, 0.75);
    assert!(issues.is_empty(), "{label}: structural issues: {issues:#?}");
    assert!(node_overlaps(g, 0.75).is_empty(), "{label}: node overlaps");
}

fn assert_routes_clean(g: &Graph, label: &str) {
    let audit = audit_orthogonal(g, 0.75);
    assert_eq!(
        audit.explicit_route_edges,
        g.edges.len(),
        "{label}: not every edge has an explicit route: {audit:#?}"
    );
    assert!(audit.is_clean(), "{label}: route audit failed: {audit:#?}");
    let boundary = route_endpoint_issues(g, 1.0, true);
    assert!(
        boundary.is_empty(),
        "{label}: route endpoints not on borders: {boundary:?}"
    );
    assert!(
        route_node_crossings(g, 0.5).is_empty(),
        "{label}: routes cross unrelated nodes"
    );
}

fn band_order(g: &Graph, nodes: &[usize]) -> Vec<usize> {
    let mut v = nodes.to_vec();
    v.sort_by(|&a, &b| {
        g.nodes[a]
            .center
            .x
            .partial_cmp(&g.nodes[b].center.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.cmp(&b))
    });
    v
}

fn adjacent(order: &[usize], a: usize, b: usize) -> bool {
    match (
        order.iter().position(|&x| x == a),
        order.iter().position(|&x| x == b),
    ) {
        (Some(pa), Some(pb)) => pa.abs_diff(pb) == 1,
        _ => false,
    }
}

/// True when `btn` sits strictly between `a` and `b` in the band order and the
/// three items are consecutive.
fn between_consecutive(order: &[usize], a: usize, btn: usize, b: usize) -> bool {
    let pos = |x: usize| order.iter().position(|&y| y == x);
    match (pos(a), pos(btn), pos(b)) {
        (Some(pa), Some(pm), Some(pb)) => {
            let (lo, hi) = if pa < pb { (pa, pb) } else { (pb, pa) };
            hi - lo == 2 && pa.min(pb) + 1 == pm
        }
        _ => false,
    }
}

fn route_between(g: &Graph, from: usize, to: usize) -> Vec<Point> {
    g.edges
        .iter()
        .find(|e| e.source == from && e.target == to)
        .unwrap_or_else(|| panic!("missing edge {from} -> {to}"))
        .route
        .clone()
}

// ---------------------------------------------------------------------------
// Family tree builders
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
enum S {
    M,
    F,
    U,
}

fn person(g: &mut Graph, id: &str, sex: S) -> usize {
    let color = match sex {
        S::M => Some("#ffcc99"),
        S::F => Some("#ccccff"),
        S::U => None,
    };
    let mut n = Node::at(id, 0.0, 0.0);
    if let Some(c) = color {
        n.color = Some(c.to_string());
    }
    g.add_node(n)
}

fn family(g: &mut Graph, id: &str) -> usize {
    let mut n = Node::at(id, 0.0, 0.0);
    n.color = Some("#000000".to_string());
    n.width = 10.0;
    n.height = 10.0;
    g.add_node(n)
}

fn parent_edge(g: &mut Graph, parent: usize, family: usize) {
    g.add_edge(parent, family);
}

fn child_edge(g: &mut Graph, family: usize, child: usize) {
    g.add_edge(family, child);
}

fn family_defaults() -> LayoutOptions {
    LayoutOptions::default()
}

fn run_family(g: &mut Graph, options: &LayoutOptions) -> Result<(), LayoutError> {
    apply_layout(g, LayoutKind::FamilyTree, options).map(|_| ())
}

/// Two parents (male then female), one family node and `children` in the given
/// order.  Returns (parents, family, children).
fn basic_couple(children: &[S]) -> (Graph, [usize; 2], usize, Vec<usize>) {
    let mut g = Graph::new();
    let p0 = person(&mut g, "dad", S::M);
    let p1 = person(&mut g, "mom", S::F);
    let f = family(&mut g, "marriage");
    parent_edge(&mut g, p0, f);
    parent_edge(&mut g, p1, f);
    let mut kids = Vec::new();
    for (i, &s) in children.iter().enumerate() {
        let c = person(&mut g, &format!("kid{i}"), s);
        child_edge(&mut g, f, c);
        kids.push(c);
    }
    (g, [p0, p1], f, kids)
}

// ---------------------------------------------------------------------------
// Family tree: sample graph
// ---------------------------------------------------------------------------

#[test]
fn family_tree_sample_is_clean_and_generation_ordered() {
    let mut g = sample("examples/layout/familytree.graphml");
    assert_eq!((g.nodes.len(), g.edges.len()), (20, 19));
    let original_sizes: Vec<(f64, f64)> = g.nodes.iter().map(|n| (n.width, n.height)).collect();

    let options = family_defaults();
    let report = apply_layout(&mut g, LayoutKind::FamilyTree, &options).unwrap();
    assert_eq!(report.effective, LayoutKind::FamilyTree);
    assert!(report.warnings.is_empty());
    assert_clean(&g, "familytree sample");
    assert_routes_clean(&g, "familytree sample");

    // Family tree never resizes nodes.
    for (i, n) in g.nodes.iter().enumerate() {
        assert_eq!(
            (n.width, n.height),
            original_sizes[i],
            "node {i} was resized"
        );
    }

    // Top alignment: every node in a generation shares its top coordinate.
    let band0 = [2usize, 3, 7, 8, 13, 14, 16, 18];
    let band1 = [0usize, 1, 9, 10, 11, 12, 15, 17, 19];
    let band2 = [4usize, 5, 6];
    let mut tops = Vec::new();
    for nodes in [&band0[..], &band1[..], &band2[..]] {
        let top = g.nodes[nodes[0]].rect().top();
        for &i in nodes {
            assert!(
                (g.nodes[i].rect().top() - top).abs() < 1e-6,
                "node {i} top {} differs from its band top {top}",
                g.nodes[i].rect().top()
            );
        }
        tops.push(top);
    }
    assert!(
        tops[0] < tops[1] && tops[1] < tops[2],
        "generation bands must increase downward: {tops:?}"
    );

    // The five family nodes live in the expected bands.
    for &(f, band) in &[(16usize, 0usize), (18, 0), (15, 1), (17, 1), (19, 1)] {
        assert!(
            (g.nodes[f].rect().top() - tops[band]).abs() < 1e-6,
            "family {f} not in band {band}"
        );
    }

    // Inline families sit between their partners.
    let b0 = band_order(&g, &band0);
    assert!(
        between_consecutive(&b0, 7, 16, 8),
        "family 16 is not between 7 and 8: {b0:?}"
    );
    assert!(
        between_consecutive(&b0, 2, 18, 3),
        "family 18 is not between 2 and 3: {b0:?}"
    );
    let b1 = band_order(&g, &band1);
    assert!(
        between_consecutive(&b1, 0, 15, 1),
        "family 15 is not between 0 and 1: {b1:?}"
    );
    // Attached families (parents in different generations) sit next to the
    // younger parent.
    assert!(
        adjacent(&b1, 17, 1),
        "family 17 not adjacent to its younger parent 1: {b1:?}"
    );
    assert!(
        adjacent(&b1, 19, 12),
        "family 19 not adjacent to its younger parent 12: {b1:?}"
    );

    // Children are below their family, grouped under it in input edge order.
    let expected: [(&[usize], usize, &[usize]); 3] = [
        (&[4, 5, 6], 15, &band2),
        (&[9, 0, 10, 11, 12], 16, &band1),
        (&[1], 18, &band1),
    ];
    for (kids, f, band_nodes) in expected {
        for &c in kids {
            assert!(
                g.nodes[c].rect().top() > g.nodes[f].rect().bottom() - 1e-9,
                "child {c} not below family {f}"
            );
        }
        let seq: Vec<usize> = band_order(&g, band_nodes)
            .into_iter()
            .filter(|c| kids.contains(c))
            .collect();
        assert_eq!(
            seq, kids,
            "children of family {f} not grouped in input order"
        );
    }

    // The two foreign-parent families have no children; both parent edges are
    // routed orthogonally to the attached family node.
    for &(p, f) in &[(14usize, 17usize), (13, 19)] {
        let r = route_between(&g, p, f);
        assert!(r.len() >= 2);
        assert!((r[0].y - g.nodes[p].rect().bottom()).abs() < 1e-6);
        assert!((r.last().unwrap().y - g.nodes[f].rect().top()).abs() < 1e-6);
    }

    // Determinism.
    let mut again = sample("examples/layout/familytree.graphml");
    apply_layout(&mut again, LayoutKind::FamilyTree, &options).unwrap();
    assert_eq!(
        g.nodes, again.nodes,
        "family tree layout is not deterministic"
    );
    assert_eq!(
        g.edges, again.edges,
        "family tree routes are not deterministic"
    );
}

// ---------------------------------------------------------------------------
// Family tree: classification and validation
// ---------------------------------------------------------------------------

#[test]
fn family_tree_classifies_by_fill_color_lowercased_and_customizable() {
    // Custom family colour, supplied with different case than the node fill.
    let mut g = Graph::new();
    let a = person(&mut g, "a", S::U);
    let b = person(&mut g, "b", S::U);
    let mut fnode = Node::at("fam", 0.0, 0.0);
    fnode.color = Some("#00AA00".into());
    fnode.width = 10.0;
    fnode.height = 10.0;
    let f = g.add_node(fnode);
    let c = person(&mut g, "c", S::U);
    g.add_edge(a, f);
    g.add_edge(b, f);
    g.add_edge(f, c);

    let mut options = family_defaults();
    options.family_tree.family_color = "#00aa00".to_string();
    run_family(&mut g, &options).expect("custom family colour should classify the family node");
    assert_clean(&g, "custom colour family");
    assert_routes_clean(&g, "custom colour family");

    // With the default (black) family colour that same node is an individual,
    // so its edges become individual-individual edges and are rejected.
    let mut g2 = Graph::new();
    let a = person(&mut g2, "a", S::U);
    let b = person(&mut g2, "b", S::U);
    let mut fnode = Node::at("fam", 0.0, 0.0);
    fnode.color = Some("#00AA00".into());
    let f = g2.add_node(fnode);
    let c = person(&mut g2, "c", S::U);
    g2.add_edge(a, f);
    g2.add_edge(b, f);
    g2.add_edge(f, c);
    let err = run_family(&mut g2, &family_defaults()).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "expected invalid input, got {err:?}"
    );
    let msg = err.to_string();
    assert!(
        msg.to_lowercase().contains("individual"),
        "message should explain the edge type: {msg}"
    );
}

#[test]
fn family_tree_rejects_invalid_structures() {
    // Three parents for one family.
    let mut g = Graph::new();
    let p0 = person(&mut g, "p0", S::M);
    let p1 = person(&mut g, "p1", S::F);
    let p2 = person(&mut g, "p2", S::M);
    let f = family(&mut g, "fam");
    let c = person(&mut g, "child", S::F);
    parent_edge(&mut g, p0, f);
    parent_edge(&mut g, p1, f);
    parent_edge(&mut g, p2, f);
    child_edge(&mut g, f, c);
    let err = run_family(&mut g, &family_defaults()).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "three parents: {err:?}"
    );
    let msg = err.to_string().to_lowercase();
    assert!(
        msg.contains("parent") && msg.contains("two"),
        "message should mention the two-parent limit: {msg}"
    );

    // Family-family edge.
    let mut g = Graph::new();
    let p = person(&mut g, "p", S::M);
    let f1 = family(&mut g, "f1");
    let f2 = family(&mut g, "f2");
    let c = person(&mut g, "c", S::F);
    g.add_edge(p, f1);
    g.add_edge(f1, c);
    g.add_edge(f1, f2);
    let err = run_family(&mut g, &family_defaults()).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "family-family edge: {err:?}"
    );
    assert!(err.to_string().to_lowercase().contains("family-family"));

    // Individual-individual edge.
    let mut g = Graph::new();
    let p = person(&mut g, "p", S::M);
    let q = person(&mut g, "q", S::F);
    g.add_edge(p, q);
    let err = run_family(&mut g, &family_defaults()).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "individual-individual edge: {err:?}"
    );
    assert!(err
        .to_string()
        .to_lowercase()
        .contains("individual-individual"));

    // Individual self-loop is an individual-individual edge.
    let mut g = Graph::new();
    let p = person(&mut g, "p", S::M);
    g.add_edge(p, p);
    let err = run_family(&mut g, &family_defaults()).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "self-loop: {err:?}"
    );

    // Directed cycle parent -> family -> child -> family -> parent.
    let mut g = Graph::new();
    let a = person(&mut g, "a", S::M);
    let b = person(&mut g, "b", S::F);
    let fa = family(&mut g, "fa");
    let fb = family(&mut g, "fb");
    g.add_edge(a, fa);
    g.add_edge(fa, b);
    g.add_edge(b, fb);
    g.add_edge(fb, a);
    let err = run_family(&mut g, &family_defaults()).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "cycle: {err:?}"
    );
    assert!(
        err.to_string().to_lowercase().contains("cycle"),
        "cycle message: {err}"
    );
}

#[test]
fn family_tree_allows_one_parent_childless_families_and_isolated_nodes() {
    // p0 + p1 -> fam0 -> kid0; single parent p2 -> fam1 -> kids; a childless
    // couple p3 + p4 -> fam2; an isolated family node and an isolated person.
    let mut g = Graph::new();
    let p0 = person(&mut g, "p0", S::M);
    let p1 = person(&mut g, "p1", S::F);
    let fam0 = family(&mut g, "fam0");
    let kid0 = person(&mut g, "kid0", S::M);
    parent_edge(&mut g, p0, fam0);
    parent_edge(&mut g, p1, fam0);
    child_edge(&mut g, fam0, kid0);

    let p2 = person(&mut g, "p2", S::F);
    let fam1 = family(&mut g, "fam1");
    let k1 = person(&mut g, "k1", S::M);
    let k2 = person(&mut g, "k2", S::F);
    parent_edge(&mut g, p2, fam1);
    child_edge(&mut g, fam1, k1);
    child_edge(&mut g, fam1, k2);

    let p3 = person(&mut g, "p3", S::M);
    let p4 = person(&mut g, "p4", S::F);
    let fam2 = family(&mut g, "fam2");
    parent_edge(&mut g, p3, fam2);
    parent_edge(&mut g, p4, fam2);

    let _lonely = person(&mut g, "lonely", S::U);
    let _empty_family = family(&mut g, "empty_family");

    let mut options = family_defaults();
    options.family_tree.separate_components = false;
    run_family(&mut g, &options).expect("one-parent, childless and isolated nodes must be allowed");
    assert_clean(&g, "one-parent + childless + isolated");
    assert_routes_clean(&g, "one-parent + childless + isolated");
}

// ---------------------------------------------------------------------------
// Family tree: single parent, always-below, alignment and distances
// ---------------------------------------------------------------------------

#[test]
fn family_tree_single_parent_is_centered_below_by_default_and_beside_otherwise() {
    let mut g = Graph::new();
    let p = person(&mut g, "p", S::M);
    let f = family(&mut g, "fam");
    let c0 = person(&mut g, "c0", S::F);
    let c1 = person(&mut g, "c1", S::M);
    parent_edge(&mut g, p, f);
    child_edge(&mut g, f, c0);
    child_edge(&mut g, f, c1);

    // Default: single_direct_below == true -> family centred under the parent.
    let mut g_default = g.clone();
    let options = family_defaults();
    assert!(options.family_tree.single_direct_below);
    run_family(&mut g_default, &options).unwrap();
    assert_clean(&g_default, "single parent below");
    assert_routes_clean(&g_default, "single parent below");
    let fam = &g_default.nodes[f];
    let par = &g_default.nodes[p];
    assert!(
        fam.rect().top() > par.rect().bottom(),
        "family node should be below the single parent"
    );
    assert!(
        (fam.center.x - par.center.x).abs() < 0.05,
        "family node not centred under parent: {} vs {}",
        fam.center.x,
        par.center.x
    );
    for &c in &[c0, c1] {
        assert!(g_default.nodes[c].rect().top() > fam.rect().bottom());
    }
    let mean_child_x = (g_default.nodes[c0].center.x + g_default.nodes[c1].center.x) * 0.5;
    assert!(
        (mean_child_x - fam.center.x).abs() < 0.25,
        "children not centred below family: {mean_child_x} vs {}",
        fam.center.x
    );
    // The parent->family edge is a straight vertical drop.
    let r = route_between(&g_default, p, f);
    assert_eq!(r.len(), 2);
    assert!((r[0].x - r[1].x).abs() < 1e-6);

    // single_direct_below = false -> family sits next to the parent in the same band.
    let mut options2 = family_defaults();
    options2.family_tree.single_direct_below = false;
    let mut g_beside = g.clone();
    run_family(&mut g_beside, &options2).unwrap();
    assert_clean(&g_beside, "single parent beside");
    assert_routes_clean(&g_beside, "single parent beside");
    let fam2 = &g_beside.nodes[f];
    let par2 = &g_beside.nodes[p];
    assert!(
        (fam2.rect().top() - par2.rect().top()).abs() < 1e-6,
        "family should share the parent's band"
    );
    assert!(
        fam2.center.x > par2.center.x,
        "family should sit beside (right of) the parent"
    );
    assert!(
        (fam2.rect().left() - par2.rect().right()).abs()
            <= options2.family_tree.family_offset.max(4.0) + 1e-6
    );
    assert!(
        g_beside.nodes[c0].rect().top() > fam2.rect().bottom(),
        "children must be below the family"
    );
    let mean_beside = (g_beside.nodes[c0].center.x + g_beside.nodes[c1].center.x) * 0.5;
    assert!(
        (mean_beside - fam2.center.x).abs() < 0.25,
        "children not centred below beside-family"
    );
}

#[test]
fn family_tree_families_always_below_moves_family_between_generations() {
    let (g, [p0, p1], f, kids) = basic_couple(&[S::M, S::F, S::M]);

    // Default: family inline between the parents in their band.
    let mut g_inline = g.clone();
    run_family(&mut g_inline, &family_defaults()).unwrap();
    assert_clean(&g_inline, "inline couple");
    let top0 = g_inline.nodes[p0].rect().top();
    assert!((g_inline.nodes[f].rect().top() - top0).abs() < 1e-6);
    assert!(
        g_inline.nodes[f].center.x > g_inline.nodes[p0].center.x
            && g_inline.nodes[f].center.x < g_inline.nodes[p1].center.x
    );
    let inline_partner_gap = g_inline.nodes[p1].rect().left() - g_inline.nodes[p0].rect().right();
    assert!(
        inline_partner_gap > 2.0 * 40.0,
        "inline family should widen the partner gap"
    );

    // families_always_below: family is in a row below both parents, above children.
    let mut options = family_defaults();
    options.family_tree.families_always_below = true;
    let mut g_below = g.clone();
    run_family(&mut g_below, &options).unwrap();
    assert_clean(&g_below, "families always below");
    assert_routes_clean(&g_below, "families always below");
    let b0 = band_order(&g_below, &[p0, p1, f, kids[0], kids[1], kids[2]]);
    // Both parents share a band above the family.
    assert!((g_below.nodes[p0].rect().top() - g_below.nodes[p1].rect().top()).abs() < 1e-6);
    assert!(
        g_below.nodes[f].rect().top() > g_below.nodes[p0].rect().bottom(),
        "family should be below parents"
    );
    for &c in &kids {
        assert!(
            g_below.nodes[c].rect().top() > g_below.nodes[f].rect().bottom(),
            "child should be below family"
        );
    }
    // Parents are adjacent with the partner distance; family is centred between them.
    let parents = [p0, p1];
    let parent_order: Vec<usize> = b0.iter().copied().filter(|x| parents.contains(x)).collect();
    assert_eq!(parent_order.len(), 2);
    let partner_gap = g_below.nodes[p1].rect().left() - g_below.nodes[p0].rect().right();
    assert!(
        (partner_gap - options.family_tree.distance_between_partners).abs() < 1e-3,
        "partner gap {partner_gap} != {}",
        options.family_tree.distance_between_partners
    );
    let mid = (g_below.nodes[p0].center.x + g_below.nodes[p1].center.x) * 0.5;
    assert!(
        (g_below.nodes[f].center.x - mid).abs() < 0.25,
        "below family not centred between parents"
    );
    // family_offset controls the parent-band -> family gap.
    assert!(
        (g_below.nodes[f].rect().top()
            - g_below.nodes[p0].rect().bottom()
            - options.family_tree.family_offset)
            .abs()
            < 1e-6,
        "family_offset not applied"
    );

    // Custom family_offset shifts the row further.
    let mut options2 = options.clone();
    options2.family_tree.family_offset = 27.0;
    let mut g2 = g.clone();
    run_family(&mut g2, &options2).unwrap();
    let gap2 = g2.nodes[f].rect().top() - g2.nodes[p0].rect().bottom();
    assert!(
        (gap2 - 27.0).abs() < 1e-6,
        "custom family_offset not applied: {gap2}"
    );
}

#[test]
fn family_tree_vertical_alignment_options() {
    for alignment in [Alignment::Top, Alignment::Center, Alignment::Bottom] {
        let mut g = Graph::new();
        let p0 = person(&mut g, "p0", S::M);
        let p1 = person(&mut g, "p1", S::F);
        g.nodes[p0].height = 60.0;
        g.nodes[p1].height = 35.0;
        let f = family(&mut g, "fam");
        parent_edge(&mut g, p0, f);
        parent_edge(&mut g, p1, f);
        let c0 = person(&mut g, "c0", S::M);
        let c1 = person(&mut g, "c1", S::F);
        g.nodes[c0].height = 50.0;
        g.nodes[c1].height = 20.0;
        child_edge(&mut g, f, c0);
        child_edge(&mut g, f, c1);

        let mut options = family_defaults();
        options.family_tree.node_alignment = alignment;
        run_family(&mut g, &options).unwrap();
        assert_clean(&g, "alignment");
        assert_routes_clean(&g, "alignment");

        let b0 = [p0, p1, f];
        for (label, vals) in [
            (
                "top",
                b0.iter()
                    .map(|&i| g.nodes[i].rect().top())
                    .collect::<Vec<_>>(),
            ),
            (
                "center",
                b0.iter().map(|&i| g.nodes[i].center.y).collect::<Vec<_>>(),
            ),
            (
                "bottom",
                b0.iter()
                    .map(|&i| g.nodes[i].rect().bottom())
                    .collect::<Vec<_>>(),
            ),
        ] {
            let spread = vals.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                - vals.iter().cloned().fold(f64::INFINITY, f64::min);
            match (alignment, label) {
                (Alignment::Top, "top")
                | (Alignment::Center, "center")
                | (Alignment::Bottom, "bottom") => {
                    assert!(
                        spread < 1e-6,
                        "{label} alignment: {label} spread {spread} for band 0"
                    );
                }
                _ => {}
            }
        }
        let b1 = [c0, c1];
        for (label, vals) in [
            (
                "top",
                b1.iter()
                    .map(|&i| g.nodes[i].rect().top())
                    .collect::<Vec<_>>(),
            ),
            (
                "center",
                b1.iter().map(|&i| g.nodes[i].center.y).collect::<Vec<_>>(),
            ),
            (
                "bottom",
                b1.iter()
                    .map(|&i| g.nodes[i].rect().bottom())
                    .collect::<Vec<_>>(),
            ),
        ] {
            let spread = vals.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                - vals.iter().cloned().fold(f64::INFINITY, f64::min);
            match (alignment, label) {
                (Alignment::Top, "top")
                | (Alignment::Center, "center")
                | (Alignment::Bottom, "bottom") => {
                    assert!(
                        spread < 1e-6,
                        "{label} alignment: {label} spread {spread} for band 1"
                    );
                }
                _ => {}
            }
        }
        // A short node really is offset relative to a tall one according to the option.
        let dy_p1 = g.nodes[p1].center.y - g.nodes[p0].center.y;
        match alignment {
            Alignment::Top => assert!(
                dy_p1 < -1.0,
                "top alignment should place the short node's centre higher"
            ),
            Alignment::Center => assert!(dy_p1.abs() < 1e-6),
            Alignment::Bottom => assert!(
                dy_p1 > 1.0,
                "bottom alignment should place the short node's centre lower"
            ),
        }
    }
}

#[test]
fn family_tree_distances_and_segment_lengths() {
    // Partner / sibling / generation distances.
    let (mut g, [p0, p1], f, kids) = basic_couple(&[S::M, S::F, S::M]);
    let mut options = family_defaults();
    options.family_tree.distance_between_partners = 33.0;
    options.family_tree.distance_between_siblings = 29.0;
    options.family_tree.distance_between_generations = 37.0;
    options.family_tree.segment_before_branch = 0.0;
    options.family_tree.segment_after_branch = 0.0;
    run_family(&mut g, &options).unwrap();
    assert_clean(&g, "distances");
    assert_routes_clean(&g, "distances");

    // Inline family: gap partner<->family equals distance_between_partners.
    let gpf = g.nodes[f].rect().left() - g.nodes[p0].rect().right();
    let gfp = g.nodes[p1].rect().left() - g.nodes[f].rect().right();
    assert!((gpf - 33.0).abs() < 1e-6, "partner-family gap {gpf}");
    assert!((gfp - 33.0).abs() < 1e-6, "family-partner gap {gfp}");
    // Sibling gaps equal distance_between_siblings.
    let mut sibs = band_order(&g, &kids);
    sibs.sort_by(|&a, &b| {
        g.nodes[a]
            .center
            .x
            .partial_cmp(&g.nodes[b].center.x)
            .unwrap()
    });
    for w in sibs.windows(2) {
        let gap = g.nodes[w[1]].rect().left() - g.nodes[w[0]].rect().right();
        assert!((gap - 29.0).abs() < 1e-5, "sibling gap {gap}");
    }
    // Generation distance: child band top - parent band bottom >= option.
    let parent_bottom = g.nodes[p0].rect().bottom();
    let child_top = g.nodes[kids[0]].rect().top();
    assert!(
        child_top - parent_bottom >= 37.0 - 1e-6,
        "generation gap {} < 37",
        child_top - parent_bottom
    );

    // Segment before/after branch: children of the family share the trunk.
    let (mut g2, [_, _], f2, kids2) = basic_couple(&[S::M, S::F, S::M]);
    let mut options2 = family_defaults();
    options2.family_tree.segment_before_branch = 55.0;
    options2.family_tree.segment_after_branch = 25.0;
    run_family(&mut g2, &options2).unwrap();
    assert_clean(&g2, "segment lengths");
    assert_routes_clean(&g2, "segment lengths");
    let fam_bottom = g2.nodes[f2].rect().bottom();
    let branch_y = fam_bottom + 55.0;
    let mut saw_branch = false;
    for &c in &kids2 {
        let cr = g2.nodes[c].rect();
        assert!(
            cr.top() >= branch_y + 25.0 - 1e-6,
            "child {c} drop shorter than segment_after_branch"
        );
        let r = route_between(&g2, f2, c);
        assert!((r[0].x - g2.nodes[f2].center.x).abs() < 1e-6);
        assert!((r[0].y - fam_bottom).abs() < 1e-6);
        assert!((r[r.len() - 1].x - cr.center().x).abs() < 1e-6);
        assert!((r[r.len() - 1].y - cr.top()).abs() < 1e-6);
        // Non-centred children must have a horizontal branch at branch_y.
        if (cr.center().x - g2.nodes[f2].center.x).abs() > 1e-3 {
            let has_branch = r.windows(2).any(|w| {
                (w[0].y - branch_y).abs() < 1e-6
                    && (w[1].y - branch_y).abs() < 1e-6
                    && (w[1].x - w[0].x).abs() > 1e-6
            });
            assert!(
                has_branch,
                "child {c} route lacks the common branch at {branch_y}: {r:?}"
            );
            saw_branch = true;
        }
    }
    assert!(
        saw_branch,
        "expected at least one non-centred child for the branch test"
    );
}

// ---------------------------------------------------------------------------
// Family tree: sex sorting
// ---------------------------------------------------------------------------

fn sex_graph() -> (Graph, [usize; 2], usize, Vec<usize>) {
    // Parents input order: male, female.  Children input order:
    // male, unknown, female, male, female.
    let mut g = Graph::new();
    let p0 = person(&mut g, "dad", S::M);
    let p1 = person(&mut g, "mom", S::F);
    let f = family(&mut g, "marriage");
    parent_edge(&mut g, p0, f);
    parent_edge(&mut g, p1, f);
    let sexes = [S::M, S::U, S::F, S::M, S::F];
    let mut kids = Vec::new();
    for (i, &s) in sexes.iter().enumerate() {
        let c = person(&mut g, &format!("kid{i}"), s);
        child_edge(&mut g, f, c);
        kids.push(c);
    }
    (g, [p0, p1], f, kids)
}

#[test]
fn family_tree_sex_sorting_modes() {
    let (base, [dad, mom], f, kids) = sex_graph();
    let input_children = kids.clone(); // [m, u, f, m, f]
    let female_first = vec![kids[2], kids[4], kids[0], kids[1], kids[3]];
    let male_first = vec![kids[0], kids[3], kids[1], kids[2], kids[4]];

    let cases: [(FamilySortOrder, bool, &[usize]); 5] = [
        (FamilySortOrder::DoNotSort, false, &input_children),
        (FamilySortOrder::FemalePreferLeft, true, &female_first),
        (FamilySortOrder::FemaleAlwaysLeft, true, &female_first),
        (FamilySortOrder::MalePreferLeft, false, &male_first),
        (FamilySortOrder::MaleAlwaysLeft, false, &male_first),
    ];
    for (mode, female_left, expected_children) in cases {
        let mut g = base.clone();
        let mut options = family_defaults();
        options.family_tree.sort_by_sex = mode;
        run_family(&mut g, &options).unwrap();
        assert_clean(&g, &format!("sex sort {mode:?}"));
        assert_routes_clean(&g, &format!("sex sort {mode:?}"));

        let b0 = band_order(&g, &[dad, mom, f]);
        let expected_parents = if female_left {
            vec![mom, f, dad]
        } else {
            vec![dad, f, mom]
        };
        assert_eq!(b0, expected_parents, "parent order for {mode:?}: {b0:?}");

        let b1 = band_order(&g, &kids);
        assert_eq!(
            b1,
            expected_children.to_vec(),
            "child order for {mode:?}: {b1:?}"
        );
    }
}

#[test]
fn family_tree_prefer_sex_sorting_keeps_parent_order_when_sorting_would_cross() {
    // Two families in band 0 whose children marry in a crossed pattern, so
    // sorting some parents by sex would introduce extra edge crossings.
    // "Prefer ... first" must keep the input parent orientation then, while
    // "Force/Always" reorders the parents anyway.
    let build = || {
        let mut g = Graph::new();
        let a0 = person(&mut g, "a0", S::M);
        let a1 = person(&mut g, "a1", S::F);
        let fa = family(&mut g, "fa");
        parent_edge(&mut g, a0, fa);
        parent_edge(&mut g, a1, fa);
        let am = person(&mut g, "am", S::M);
        let af = person(&mut g, "af", S::F);
        child_edge(&mut g, fa, am);
        child_edge(&mut g, fa, af);
        let b0 = person(&mut g, "b0", S::M);
        let b1 = person(&mut g, "b1", S::F);
        let fb = family(&mut g, "fb");
        parent_edge(&mut g, b0, fb);
        parent_edge(&mut g, b1, fb);
        let bm = person(&mut g, "bm", S::M);
        let bf = person(&mut g, "bf", S::F);
        child_edge(&mut g, fb, bm);
        child_edge(&mut g, fb, bf);
        // Band 1: the children marry in a crossed pattern: am-bf and af-bm.
        let f1 = family(&mut g, "f1");
        parent_edge(&mut g, am, f1);
        parent_edge(&mut g, bf, f1);
        let f2 = family(&mut g, "f2");
        parent_edge(&mut g, af, f2);
        parent_edge(&mut g, bm, f2);
        (g, am, af, bm, bf, f1, f2)
    };
    let run = |mode: FamilySortOrder| -> (Graph, usize) {
        let (mut g, ..) = build();
        let mut options = family_defaults();
        options.family_tree.sort_by_sex = mode;
        run_family(&mut g, &options).unwrap();
        assert_clean(&g, &format!("prefer crossings {mode:?}"));
        let crossings = raphit::validation::count_edge_crossings(&g);
        (g, crossings)
    };
    let (g_input, cross_input) = run(FamilySortOrder::DoNotSort);
    let (g_pref, cross_pref) = run(FamilySortOrder::FemalePreferLeft);
    let (g_force, cross_force) = run(FamilySortOrder::FemaleAlwaysLeft);
    assert!(
        cross_pref <= cross_input && cross_pref <= cross_force,
        "prefer sex sorting must not add crossings: input={cross_input} prefer={cross_pref} force={cross_force}"
    );

    let (_, am, af, bm, bf, f1, f2) = build();
    let left_of = |g: &Graph, left: usize, right: usize| -> bool {
        g.nodes[left].center.x < g.nodes[right].center.x
    };
    // Input order: f1 has am (male) before bf (female); f2 has af (female) before bm (male).
    assert!(
        left_of(&g_input, am, bf),
        "DoNotSort must keep input order in f1"
    );
    assert!(
        left_of(&g_input, af, bm),
        "DoNotSort must keep input order in f2"
    );
    // Prefer keeps the input orientation because sorting would cross edges.
    assert!(
        left_of(&g_pref, am, bf),
        "prefer must keep input parent order in f1"
    );
    assert!(
        left_of(&g_pref, af, bm),
        "prefer must keep input parent order in f2"
    );
    // Force puts the female first in both couples.
    assert!(
        left_of(&g_force, bf, am),
        "force female first must reorder f1"
    );
    assert!(
        left_of(&g_force, af, bm),
        "force female first must keep f2 female-first"
    );
    // Both parents stay in the same band as their inline family in every mode.
    for g in [&g_input, &g_pref, &g_force] {
        for f in [f1, f2] {
            let fw = g.nodes[f].center.x;
            let (pa, pb) = if f == f1 { (am, bf) } else { (af, bm) };
            let (lo, hi) = if g.nodes[pa].center.x < g.nodes[pb].center.x {
                (pa, pb)
            } else {
                (pb, pa)
            };
            assert!(
                g.nodes[lo].center.x < fw && fw < g.nodes[hi].center.x,
                "family {f} not between its parents"
            );
        }
    }
}

#[test]
fn family_tree_multi_family_individual_places_all_partners_and_families_once() {
    // Person p has two partners q and r and two children families f1, f2.
    let mut g = Graph::new();
    let p = person(&mut g, "p", S::M);
    let q = person(&mut g, "q", S::F);
    let r = person(&mut g, "r", S::F);
    let f1 = family(&mut g, "f1");
    let f2 = family(&mut g, "f2");
    parent_edge(&mut g, p, f1);
    parent_edge(&mut g, q, f1);
    parent_edge(&mut g, p, f2);
    parent_edge(&mut g, r, f2);
    let c1 = person(&mut g, "c1", S::M);
    let c2 = person(&mut g, "c2", S::F);
    child_edge(&mut g, f1, c1);
    child_edge(&mut g, f2, c2);

    let mut g_inline = g.clone();
    run_family(&mut g_inline, &family_defaults()).unwrap();
    assert_clean(&g_inline, "multi-family inline");
    assert_routes_clean(&g_inline, "multi-family inline");
    assert_eq!(
        g_inline.nodes.len(),
        7,
        "no duplicate placement of the shared person"
    );
    let b0 = band_order(&g_inline, &[p, q, r, f1, f2]);
    // Both families are in the parents' band and both partners are adjacent to p.
    assert!(adjacent(&b0, p, f1) || adjacent(&b0, p, f2));
    assert!(adjacent(&b0, q, f1), "q and f1 must be adjacent: {b0:?}");
    assert!(adjacent(&b0, r, f2), "r and f2 must be adjacent: {b0:?}");
    for f in [f1, f2] {
        let pos = b0.iter().position(|&x| x == f).unwrap();
        assert!(
            pos > 0 && pos + 1 < b0.len(),
            "family {f} must sit between partners"
        );
        let nb = [b0[pos - 1], b0[pos + 1]];
        assert!(nb.contains(&p) || nb.contains(&q) || nb.contains(&r));
    }
    assert!((g_inline.nodes[f1].rect().top() - g_inline.nodes[p].rect().top()).abs() < 1e-6);
    assert!((g_inline.nodes[f2].rect().top() - g_inline.nodes[p].rect().top()).abs() < 1e-6);

    // families_always_below variant: both families are below, partners cluster.
    let mut options = family_defaults();
    options.family_tree.families_always_below = true;
    let mut g_below = g.clone();
    run_family(&mut g_below, &options).unwrap();
    assert_clean(&g_below, "multi-family below");
    assert_routes_clean(&g_below, "multi-family below");
    let b0b = band_order(&g_below, &[p, q, r]);
    assert!(
        adjacent(&b0b, p, q) && adjacent(&b0b, p, r),
        "shared person should sit between both partners: {b0b:?}"
    );
    for f in [f1, f2] {
        assert!(g_below.nodes[f].rect().top() > g_below.nodes[p].rect().bottom());
    }
    assert!((g_below.nodes[f1].rect().top() - g_below.nodes[f2].rect().top()).abs() < 1e-6);
}

#[test]
fn family_tree_components_are_separated_and_arranged_by_style() {
    let build = || {
        let mut g = Graph::new();
        // Component A: couple + one child.
        let a0 = person(&mut g, "a0", S::M);
        let a1 = person(&mut g, "a1", S::F);
        let fa = family(&mut g, "fa");
        parent_edge(&mut g, a0, fa);
        parent_edge(&mut g, a1, fa);
        let ac = person(&mut g, "ac", S::M);
        child_edge(&mut g, fa, ac);
        // Component B: single parent family with two children.
        let b0 = person(&mut g, "b0", S::F);
        let fb = family(&mut g, "fb");
        parent_edge(&mut g, b0, fb);
        let bc0 = person(&mut g, "bc0", S::M);
        let bc1 = person(&mut g, "bc1", S::F);
        child_edge(&mut g, fb, bc0);
        child_edge(&mut g, fb, bc1);
        // Component C: isolated individual.
        let _iso = person(&mut g, "iso", S::U);
        // Component D: isolated family node.
        let _iso_fam = family(&mut g, "iso_fam");
        g
    };
    let styles = [
        ComponentStyle::MultipleRows,
        ComponentStyle::SingleRow,
        ComponentStyle::SingleColumn,
        ComponentStyle::PackedRectangle,
        ComponentStyle::CompactRectangle,
        ComponentStyle::PackedCircle,
        ComponentStyle::CompactCircle,
        ComponentStyle::NoArrangement,
    ];
    let mut single_row_geo: Option<Vec<(f64, f64)>> = None;
    for style in styles {
        let mut g = build();
        let mut options = family_defaults();
        options.family_tree.separate_components = true;
        options.family_tree.component_style = style;
        options.family_tree.component_distance = 30.0;
        run_family(&mut g, &options)
            .unwrap_or_else(|e| panic!("component style {style:?} failed: {e}"));
        assert_clean(&g, &format!("components {style:?}"));
        assert_routes_clean(&g, &format!("components {style:?}"));

        let comps = g.connected_components();
        assert_eq!(comps.len(), 4, "expected four components");
        let bboxes: Vec<Rect> = comps.iter().map(|c| g.bounds_of(c)).collect();
        for i in 0..bboxes.len() {
            for j in (i + 1)..bboxes.len() {
                let a = &bboxes[i];
                let b = &bboxes[j];
                let dx = (b.left() - a.right()).max(a.left() - b.right());
                let dy = (b.top() - a.bottom()).max(a.top() - b.bottom());
                assert!(
                    dx.max(dy) >= 30.0 - 1e-6,
                    "components {i}/{j} closer than component_distance for {style:?}: dx={dx} dy={dy}"
                );
            }
        }
        match style {
            ComponentStyle::SingleRow => {
                let top = bboxes[0].top();
                for b in &bboxes {
                    assert!(
                        (b.top() - top).abs() < 1e-6,
                        "SingleRow must align component tops"
                    );
                }
                for w in bboxes.windows(2) {
                    assert!(
                        w[0].right() < w[1].left(),
                        "SingleRow must order components left to right"
                    );
                }
                single_row_geo = Some(bboxes.iter().map(|b| (b.left(), b.top())).collect());
            }
            ComponentStyle::SingleColumn => {
                let left = bboxes[0].left();
                for b in &bboxes {
                    assert!(
                        (b.left() - left).abs() < 1e-6,
                        "SingleColumn must align component lefts"
                    );
                }
                for w in bboxes.windows(2) {
                    assert!(
                        w[0].bottom() < w[1].top(),
                        "SingleColumn must stack components top to bottom"
                    );
                }
            }
            _ => {}
        }
    }
    assert!(single_row_geo.is_some());

    // separate_components = false keeps everything in one band structure.
    let mut g = build();
    let mut options = family_defaults();
    options.family_tree.separate_components = false;
    run_family(&mut g, &options).unwrap();
    assert_clean(&g, "components not separated");
    assert_routes_clean(&g, "components not separated");
    // Still one visual root band: both root couples share the top y.
    let a0 = 0usize;
    let b0 = 4usize;
    assert!((g.nodes[a0].rect().top() - g.nodes[b0].rect().top()).abs() < 1e-6);
}

#[test]
fn family_tree_all_four_orientations_through_dispatcher() {
    let build = || {
        let mut g = Graph::new();
        let p0 = person(&mut g, "p0", S::M);
        let p1 = person(&mut g, "p1", S::F);
        let f0 = family(&mut g, "f0");
        parent_edge(&mut g, p0, f0);
        parent_edge(&mut g, p1, f0);
        let c0 = person(&mut g, "c0", S::M);
        let c1 = person(&mut g, "c1", S::F);
        child_edge(&mut g, f0, c0);
        child_edge(&mut g, f0, c1);
        let d0 = person(&mut g, "d0", S::F);
        let f1 = family(&mut g, "f1");
        parent_edge(&mut g, c0, f1);
        parent_edge(&mut g, d0, f1);
        let g0 = person(&mut g, "g0", S::M);
        child_edge(&mut g, f1, g0);
        let g1 = person(&mut g, "g1", S::F);
        child_edge(&mut g, f1, g1);
        (g, p0, g0)
    };
    for orientation in [
        Orientation::TopToBottom,
        Orientation::BottomToTop,
        Orientation::LeftToRight,
        Orientation::RightToLeft,
    ] {
        let (mut g, p0, g0) = build();
        let original_sizes: Vec<(f64, f64)> = g.nodes.iter().map(|n| (n.width, n.height)).collect();
        let mut options = family_defaults();
        options.orientation = orientation;
        run_family(&mut g, &options)
            .unwrap_or_else(|e| panic!("orientation {orientation:?} failed: {e}"));
        assert_clean(&g, &format!("orientation {orientation:?}"));
        assert_routes_clean(&g, &format!("orientation {orientation:?}"));
        // Node sizes are preserved through the canonical round trip.
        for (i, n) in g.nodes.iter().enumerate() {
            assert_eq!(
                (n.width, n.height),
                original_sizes[i],
                "orientation {orientation:?} changed node {i} size"
            );
        }
        let (pr, gr) = (&g.nodes[p0], &g.nodes[g0]);
        let forward = match orientation {
            Orientation::TopToBottom => gr.center.y > pr.center.y,
            Orientation::BottomToTop => gr.center.y < pr.center.y,
            Orientation::LeftToRight => gr.center.x > pr.center.x,
            Orientation::RightToLeft => gr.center.x < pr.center.x,
        };
        assert!(
            forward,
            "oldest -> youngest direction violated for {orientation:?}"
        );
        // Every family -> child edge runs from an older to a younger coordinate.
        // (Parent -> family edges may be horizontal inside one band when the
        // family node sits between the partners, so they are not checked here.)
        for e in &g.edges {
            let (s, t) = (&g.nodes[e.source], &g.nodes[e.target]);
            if !(s.color.as_deref() == Some("#000000") && t.color.as_deref() != Some("#000000")) {
                continue;
            }
            let (a, b) = match orientation {
                Orientation::TopToBottom => (s.center.y, t.center.y),
                Orientation::BottomToTop => (-s.center.y, -t.center.y),
                Orientation::LeftToRight => (s.center.x, t.center.x),
                Orientation::RightToLeft => (-s.center.x, -t.center.x),
            };
            assert!(
                b > a,
                "edge {} -> {} does not point youngest-ward for {orientation:?}",
                e.source,
                e.target
            );
        }
    }
}

#[test]
fn family_tree_empty_singleton_and_isolated_degenerates() {
    // Empty.
    let mut g = Graph::new();
    run_family(&mut g, &family_defaults()).unwrap();
    assert!(g.nodes.is_empty());

    // Singleton individual.
    let mut g = Graph::new();
    let p = person(&mut g, "only", S::U);
    run_family(&mut g, &family_defaults()).unwrap();
    assert_eq!(g.nodes.len(), 1);
    assert_clean(&g, "singleton individual");
    assert!(g.nodes[p].center.is_finite());
    assert_eq!((g.nodes[p].width, g.nodes[p].height), (80.0, 40.0));

    // Singleton family node (no edges).
    let mut g = Graph::new();
    let f = family(&mut g, "only_family");
    run_family(&mut g, &family_defaults()).unwrap();
    assert_eq!(g.nodes.len(), 1);
    assert_clean(&g, "singleton family");
    assert!(g.nodes[f].center.is_finite());

    // Several isolated individuals: all placed, no overlap, deterministic.
    for style in [
        ComponentStyle::SingleRow,
        ComponentStyle::SingleColumn,
        ComponentStyle::PackedCircle,
    ] {
        let mut g = Graph::new();
        for i in 0..5 {
            person(
                &mut g,
                &format!("iso{i}"),
                if i % 2 == 0 { S::M } else { S::F },
            );
        }
        let mut options = family_defaults();
        options.family_tree.component_style = style;
        run_family(&mut g, &options).unwrap();
        assert_clean(&g, &format!("isolated individuals {style:?}"));
        for i in 0..5 {
            assert!(g.nodes[i].center.is_finite());
        }
    }

    // All individuals with no family nodes and no edges is valid...
    let mut g = Graph::new();
    for i in 0..3 {
        person(&mut g, &format!("p{i}"), S::U);
    }
    run_family(&mut g, &family_defaults()).unwrap();
    assert_clean(&g, "individuals only, no edges");
    // ...but an edge between individuals is not.
    let mut g = Graph::new();
    let a = person(&mut g, "a", S::U);
    let b = person(&mut g, "b", S::U);
    g.add_edge(a, b);
    assert!(matches!(
        run_family(&mut g, &family_defaults()),
        Err(LayoutError::InvalidInput(_))
    ));

    // Single parent, no children: family is below the parent, still clean.
    let mut g = Graph::new();
    let p = person(&mut g, "p", S::M);
    let f = family(&mut g, "f");
    parent_edge(&mut g, p, f);
    run_family(&mut g, &family_defaults()).unwrap();
    assert_clean(&g, "childless single-parent family");
    assert_routes_clean(&g, "childless single-parent family");

    // Couple with no children and no ancestors: two parents + inline family.
    let mut g = Graph::new();
    let p0 = person(&mut g, "p0", S::M);
    let p1 = person(&mut g, "p1", S::F);
    let f = family(&mut g, "f");
    parent_edge(&mut g, p0, f);
    parent_edge(&mut g, p1, f);
    run_family(&mut g, &family_defaults()).unwrap();
    assert_clean(&g, "childless couple");
    assert_routes_clean(&g, "childless couple");
    let order = band_order(&g, &[p0, p1, f]);
    assert!(between_consecutive(&order, p0, f, p1) || between_consecutive(&order, p1, f, p0));
}

// ---------------------------------------------------------------------------
// Tree map helpers
// ---------------------------------------------------------------------------

fn tm_defaults() -> LayoutOptions {
    LayoutOptions::default()
}

fn run_tm(g: &mut Graph, options: &LayoutOptions) {
    apply_layout(g, LayoutKind::TreeMap, options).expect("tree map layout failed");
}

fn flat_label_group(weights: &[&str], insets: Insets) -> (Graph, usize) {
    let mut g = Graph::new();
    let root = g.add_node(
        Node::group("root", Point::ZERO, 80.0, 40.0)
            .with_insets(insets)
            .with_label("root"),
    );
    for (i, w) in weights.iter().enumerate() {
        let n = Node::new(format!("leaf{i}"), Point::ZERO, 80.0, 40.0)
            .with_parent(root)
            .with_label(*w);
        g.add_node(n);
    }
    (g, root)
}

fn sized_flat_group(sizes: &[(f64, f64)]) -> (Graph, usize) {
    let mut g = Graph::new();
    let root = g.add_node(Node::group("root", Point::ZERO, 80.0, 40.0).with_insets(Insets::ZERO));
    for (i, &(w, h)) in sizes.iter().enumerate() {
        let n = Node::new(format!("leaf{i}"), Point::ZERO, w, h).with_parent(root);
        g.add_node(n);
    }
    (g, root)
}

fn tagged_group(g: &mut Graph, parent: Option<usize>, id: &str) -> usize {
    let mut n = Node::group(id, Point::ZERO, 80.0, 40.0)
        .with_insets(Insets::ZERO)
        .with_label(id);
    if let Some(p) = parent {
        n = n.with_parent(p);
    }
    g.add_node(n)
}

fn tagged_leaf(g: &mut Graph, parent: usize, id: &str, weight: &str) -> usize {
    let n = Node::new(id, Point::ZERO, 80.0, 40.0)
        .with_parent(parent)
        .with_label(weight);
    g.add_node(n)
}

fn approx_eq(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn assert_area_close(actual: f64, expected: f64, label: &str) {
    let tol = 1e-5 * expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: area {actual} differs from expected {expected}"
    );
}

fn leaf_nodes(g: &Graph) -> Vec<usize> {
    let children = g.child_lists();
    (0..g.nodes.len())
        .filter(|&i| children[i].is_empty())
        .collect()
}

fn bbox_of(g: &Graph, nodes: &[usize]) -> Rect {
    let mut it = nodes.iter().map(|&i| g.nodes[i].rect());
    let first = it.next().expect("non-empty node set");
    it.fold(first, |acc, r| acc.union(&r))
}

fn tm_area_proportionality_check(
    g: &Graph,
    leaves: &[usize],
    weights: &BTreeMap<usize, f64>,
    label: &str,
) -> f64 {
    let total_w: f64 = leaves.iter().map(|i| weights[i]).sum();
    let total_area: f64 = leaves.iter().map(|&i| g.nodes[i].rect().area()).sum();
    let mut worst = 0.0f64;
    for &i in leaves {
        let expected = total_area * weights[&i] / total_w;
        let got = g.nodes[i].rect().area();
        let rel = (got - expected).abs() / expected.max(1e-9);
        worst = worst.max(rel);
    }
    assert!(
        worst <= 0.35,
        "{label}: leaf area ratios deviate from weights by up to {:.1}%",
        worst * 100.0
    );
    worst
}

// ---------------------------------------------------------------------------
// Tree map: area / weight modes
// ---------------------------------------------------------------------------

#[test]
fn tree_map_flat_areas_are_proportional_to_label_weights_both_tilings() {
    for tiling in [TreeMapTiling::Squarified, TreeMapTiling::SliceAndDice] {
        let (mut g, root) = flat_label_group(&["1", "2", "3", "4"], Insets::ZERO);
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
        o.tree_map.tiling = tiling;
        o.tree_map.spacing = 0.0;
        o.tree_map.minimum_node_width = 1.0;
        o.tree_map.minimum_node_height = 1.0;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("flat label weights {tiling:?}"));
        let bbox = g.all_bounds();
        assert!((bbox.x).abs() < 1e-6 && (bbox.y).abs() < 1e-6);
        assert!(
            approx_eq(bbox.width, 600.0, 1e-6) && approx_eq(bbox.height, 600.0, 1e-6),
            "bbox {bbox:?}"
        );
        assert_area_close(g.nodes[root].rect().area(), 360_000.0, "root area");
        let total = 360_000.0;
        for (i, w) in [(1usize, 1.0), (2, 2.0), (3, 3.0), (4, 4.0)] {
            assert_area_close(
                g.nodes[i].rect().area(),
                total * w / 10.0,
                &format!("leaf {i} area"),
            );
        }
        // The root container contains every child.
        for i in 1..=4 {
            assert!(
                g.nodes[root]
                    .rect()
                    .contains_rect_with_tolerance(&g.nodes[i].rect(), 1e-5),
                "leaf {i} not inside root"
            );
        }
    }
}

#[test]
fn tree_map_weight_modes_current_size_uniform_and_label_text() {
    // FromCurrentNodeSize: area 100*100 : 50*100 : 20*100 = 10 : 5 : 2.
    for tiling in [TreeMapTiling::Squarified, TreeMapTiling::SliceAndDice] {
        let (mut g, _root) = sized_flat_group(&[(100.0, 100.0), (50.0, 100.0), (20.0, 100.0)]);
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::FromCurrentNodeSize;
        o.tree_map.tiling = tiling;
        o.tree_map.spacing = 0.0;
        o.tree_map.minimum_node_width = 1.0;
        o.tree_map.minimum_node_height = 1.0;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("size weights {tiling:?}"));
        let total_w = 17000.0;
        for (i, w) in [(1usize, 10000.0), (2, 5000.0), (3, 2000.0)] {
            assert_area_close(
                g.nodes[i].rect().area(),
                360_000.0 * w / total_w,
                &format!("size leaf {i}"),
            );
        }
    }

    // Uniform: every leaf gets the same area, regardless of the old size.
    for tiling in [TreeMapTiling::Squarified, TreeMapTiling::SliceAndDice] {
        let (mut g, _root) = sized_flat_group(&[(300.0, 100.0), (20.0, 20.0), (100.0, 80.0)]);
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::Uniform;
        o.tree_map.tiling = tiling;
        o.tree_map.spacing = 0.0;
        o.tree_map.minimum_node_width = 1.0;
        o.tree_map.minimum_node_height = 1.0;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("uniform weights {tiling:?}"));
        for i in 1..=3 {
            assert_area_close(
                g.nodes[i].rect().area(),
                120_000.0,
                &format!("uniform leaf {i}"),
            );
        }
    }

    // FromLabelText: numeric labels are parsed (including the first numeric
    // label when earlier labels are text); non-numeric, zero and negative
    // labels fall back to the current node area (or 1.0 if that is unusable).
    let mut g = Graph::new();
    let root = g.add_node(Node::group("root", Point::ZERO, 80.0, 40.0).with_insets(Insets::ZERO));
    let add = |g: &mut Graph, id: &str, labels: &[&str], w: f64, h: f64| -> usize {
        let mut n = Node::new(id, Point::ZERO, w, h).with_parent(root);
        for l in labels {
            n = n.with_label(*l);
        }
        g.add_node(n)
    };
    let l_ten = add(&mut g, "ten", &["10"], 80.0, 40.0);
    let l_twenty = add(&mut g, "twenty", &["20"], 80.0, 40.0);
    let l_text = add(&mut g, "text", &["abc"], 100.0, 50.0); // 5000 area fallback
    let l_zero = add(&mut g, "zero", &["0"], 80.0, 40.0); // 3200 area fallback
    let l_neg = add(&mut g, "neg", &["-5"], 80.0, 40.0); // 3200 area fallback
    let l_second = add(&mut g, "second", &["name", "7"], 80.0, 40.0); // 7 (first numeric label)
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
    o.tree_map.tiling = TreeMapTiling::Squarified;
    o.tree_map.spacing = 0.0;
    o.tree_map.preferred_width = 1000.0;
    o.tree_map.preferred_height = 1000.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "label fallbacks");
    let weights: Vec<(usize, f64)> = vec![
        (l_ten, 10.0),
        (l_twenty, 20.0),
        (l_text, 5000.0),
        (l_zero, 3200.0),
        (l_neg, 3200.0),
        (l_second, 7.0),
    ];
    let total: f64 = weights.iter().map(|(_, w)| w).sum();
    let total_area = 1_000_000.0;
    for (i, w) in &weights {
        assert_area_close(
            g.nodes[*i].rect().area(),
            total_area * w / total,
            &format!("label weight leaf {i}"),
        );
    }

    // A numeric label on an internal node is irrelevant: its weight is the
    // sum of its children (labels "1" and "3" -> areas 1:3, not 999999).
    let mut g = Graph::new();
    let root = g.add_node(
        Node::group("root", Point::ZERO, 80.0, 40.0)
            .with_insets(Insets::ZERO)
            .with_label("999999"),
    );
    let c1 = g.add_node(
        Node::new("c1", Point::ZERO, 80.0, 40.0)
            .with_parent(root)
            .with_label("1"),
    );
    let c3 = g.add_node(
        Node::new("c3", Point::ZERO, 80.0, 40.0)
            .with_parent(root)
            .with_label("3"),
    );
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
    o.tree_map.spacing = 0.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "internal weights ignore own label");
    assert_area_close(
        g.nodes[c1].rect().area(),
        360_000.0 * 0.25,
        "internal sum leaf 1",
    );
    assert_area_close(
        g.nodes[c3].rect().area(),
        360_000.0 * 0.75,
        "internal sum leaf 3",
    );
}

// ---------------------------------------------------------------------------
// Tree map: tiling, order policies, preferred size, spacing, insets, minimums
// ---------------------------------------------------------------------------

#[test]
fn tree_map_slice_and_dice_alternates_and_honours_order() {
    let mut g = Graph::new();
    let root = tagged_group(&mut g, None, "root");
    let g1 = tagged_group(&mut g, Some(root), "g1");
    let g2 = tagged_group(&mut g, Some(root), "g2");
    let a = tagged_leaf(&mut g, g1, "a", "1");
    let b = tagged_leaf(&mut g, g1, "b", "1"); // g1 weight = 2
    let c = tagged_leaf(&mut g, g2, "c", "2");
    let d = tagged_leaf(&mut g, g2, "d", "4"); // g2 weight = 6
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
    o.tree_map.tiling = TreeMapTiling::SliceAndDice;
    o.tree_map.spacing = 0.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "slice and dice alternation");
    let r = |i: usize| g.nodes[i].rect();

    // Level 0 (root's children): slice => stacked vertically, width = root width.
    assert_eq!(r(root), Rect::new(0.0, 0.0, 600.0, 600.0));
    // Descending weights: g2 (6) above g1 (2).
    assert!(
        r(g2).top() < r(g1).top(),
        "heavier group should come first (top)"
    );
    assert_area_close(r(g2).area(), 600.0 * 600.0 * 6.0 / 8.0, "g2 area");
    assert_area_close(r(g1).area(), 600.0 * 600.0 * 2.0 / 8.0, "g1 area");
    assert!(approx_eq(r(g2).width, 600.0, 1e-6) && approx_eq(r(g1).width, 600.0, 1e-6));
    assert!(approx_eq(r(g2).bottom(), r(g1).top(), 1e-6));

    // Level 1 (g2's children): dice => side by side, height = g2 height.
    assert!(approx_eq(r(c).top(), r(d).top(), 1e-6));
    assert!(
        approx_eq(r(c).height, r(g2).height, 1e-6) && approx_eq(r(d).height, r(g2).height, 1e-6)
    );
    // Descending weights inside g2: d (4) before c (2) => d on the left.
    assert!(r(d).left() < r(c).left(), "heavier leaf should be left");
    assert_area_close(r(d).area(), r(g2).area() * 4.0 / 6.0, "d area");
    assert_area_close(r(c).area(), r(g2).area() * 2.0 / 6.0, "c area");
    assert!(approx_eq(r(d).right(), r(c).left(), 1e-6));
    // g1's children (dice at depth 1 too) share g1's height and split its width.
    assert!(approx_eq(r(a).top(), r(b).top(), 1e-6));
    assert_area_close(r(a).area(), r(g1).area() * 0.5, "a area");
    assert_area_close(r(b).area(), r(g1).area() * 0.5, "b area");
    for (child, parent) in [(a, g1), (b, g1), (c, g2), (d, g2), (g1, root), (g2, root)] {
        assert!(
            r(parent).contains_rect_with_tolerance(&r(child), 1e-6),
            "child {child} not inside {parent}"
        );
    }
}

#[test]
fn tree_map_order_policy_and_leaf_order() {
    struct Case {
        leaf_order: TreeMapLeafOrder,
        order: TreeMapOrder,
        expected: [&'static str; 3],
    }
    let cases = [
        Case {
            leaf_order: TreeMapLeafOrder::Trailing,
            order: TreeMapOrder::DescendingByWeight,
            expected: ["g", "a", "b"],
        },
        Case {
            leaf_order: TreeMapLeafOrder::Trailing,
            order: TreeMapOrder::AscendingByWeight,
            expected: ["g", "b", "a"],
        },
        Case {
            leaf_order: TreeMapLeafOrder::Leading,
            order: TreeMapOrder::DescendingByWeight,
            expected: ["a", "b", "g"],
        },
        Case {
            leaf_order: TreeMapLeafOrder::Leading,
            order: TreeMapOrder::AscendingByWeight,
            expected: ["b", "a", "g"],
        },
        Case {
            leaf_order: TreeMapLeafOrder::Mixed,
            order: TreeMapOrder::DescendingByWeight,
            expected: ["a", "g", "b"],
        },
        Case {
            leaf_order: TreeMapLeafOrder::Mixed,
            order: TreeMapOrder::AscendingByWeight,
            expected: ["b", "g", "a"],
        },
    ];
    for case in cases {
        let mut g = Graph::new();
        let root = tagged_group(&mut g, None, "root");
        let grp = tagged_group(&mut g, Some(root), "g");
        let gx = tagged_leaf(&mut g, grp, "gx", "2");
        let gy = tagged_leaf(&mut g, grp, "gy", "3"); // group weight = 5
        let a = tagged_leaf(&mut g, root, "a", "10");
        let b = tagged_leaf(&mut g, root, "b", "1");
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
        o.tree_map.tiling = TreeMapTiling::SliceAndDice;
        o.tree_map.spacing = 0.0;
        o.tree_map.minimum_node_width = 1.0;
        o.tree_map.minimum_node_height = 1.0;
        o.tree_map.leaf_order = case.leaf_order;
        o.tree_map.order_policy = case.order;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("order {:?}/{:?}", case.leaf_order, case.order));
        // The root's children are stacked top-to-bottom in slice-and-dice order.
        let mut children = vec![("g", grp), ("a", a), ("b", b)];
        children.sort_by(|x, y| {
            g.nodes[x.1]
                .rect()
                .top()
                .partial_cmp(&g.nodes[y.1].rect().top())
                .unwrap()
        });
        let got: Vec<&str> = children.iter().map(|x| x.0).collect();
        assert_eq!(
            got,
            case.expected.to_vec(),
            "order {:?}/{:?}",
            case.leaf_order,
            case.order
        );
        assert!(g.nodes[root]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[grp].rect(), 1e-6));
        assert!(g.nodes[root]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[a].rect(), 1e-6));
        assert!(g.nodes[root]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[b].rect(), 1e-6));
        assert!(g.nodes[grp]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[gx].rect(), 1e-6));
        assert!(g.nodes[grp]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[gy].rect(), 1e-6));
    }
}

#[test]
fn tree_map_preferred_size_is_exact_when_feasible_and_min_sizes_expand_it() {
    for tiling in [TreeMapTiling::Squarified, TreeMapTiling::SliceAndDice] {
        // Feasible preferred size: the whole drawing is exactly 800 x 400.
        let (mut g, _root) = flat_label_group(&["1", "2", "3"], Insets::ZERO);
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
        o.tree_map.tiling = tiling;
        o.tree_map.preferred_width = 800.0;
        o.tree_map.preferred_height = 400.0;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("preferred {tiling:?}"));
        let b = g.all_bounds();
        assert!(
            approx_eq(b.width, 800.0, 1e-6) && approx_eq(b.height, 400.0, 1e-6),
            "preferred bbox {b:?}"
        );
        assert!(approx_eq(b.x, 0.0, 1e-9) && approx_eq(b.y, 0.0, 1e-9));

        // Too many small cells for the minimums: the outer rectangle grows.
        let labels: Vec<String> = (0..30).map(|_| "1".to_string()).collect();
        let refs: Vec<&str> = labels.iter().map(|s| s.as_str()).collect();
        let (mut g2, root2) = flat_label_group(&refs, Insets::ZERO);
        let mut o2 = tm_defaults();
        o2.tree_map.weight_mode = TreeMapWeight::FromLabelText;
        o2.tree_map.tiling = tiling;
        o2.tree_map.preferred_width = 220.0;
        o2.tree_map.preferred_height = 120.0;
        o2.tree_map.minimum_node_width = 40.0;
        o2.tree_map.minimum_node_height = 30.0;
        o2.tree_map.spacing = 0.0;
        run_tm(&mut g2, &o2);
        assert_clean(&g2, &format!("min expansion {tiling:?}"));
        assert!(group_containment_violations(&g2, 0.75).is_empty());
        for (i, n) in g2.nodes.iter().enumerate() {
            assert!(
                n.width >= 40.0 - 1e-6,
                "{tiling:?} node {i} width {} < 40",
                n.width
            );
            assert!(
                n.height >= 30.0 - 1e-6,
                "{tiling:?} node {i} height {} < 30",
                n.height
            );
        }
        let b2 = g2.all_bounds();
        assert!(
            b2.width >= 220.0 - 1e-6 && b2.height >= 120.0 - 1e-6,
            "smaller than preferred: {b2:?}"
        );
        assert!(
            b2.width > 220.0 + 1e-6 || b2.height > 120.0 + 1e-6,
            "expected expansion beyond preferred: {b2:?}"
        );
        assert!(
            g2.nodes[root2]
                .rect()
                .contains_rect_with_tolerance(&b2, 1e-6)
                || approx_eq(g2.nodes[root2].width, b2.width, 1e-6)
        );

        // With a large preferred size the same minimums fit exactly.
        let (mut g3, _root3) = flat_label_group(&refs, Insets::ZERO);
        let mut o3 = o2.clone();
        o3.tree_map.preferred_width = 1600.0;
        o3.tree_map.preferred_height = 1600.0;
        run_tm(&mut g3, &o3);
        assert_clean(&g3, &format!("min fit {tiling:?}"));
        for n in &g3.nodes {
            assert!(n.width >= 40.0 - 1e-6 && n.height >= 30.0 - 1e-6);
        }
        let b3 = g3.all_bounds();
        assert!(
            approx_eq(b3.width, 1600.0, 1e-6) && approx_eq(b3.height, 1600.0, 1e-6),
            "min fit bbox {b3:?}"
        );
    }
}

#[test]
fn tree_map_spacing_gives_gutters_and_padding() {
    let (mut g, _root) = flat_label_group(&["1", "2", "3", "4", "5"], Insets::ZERO);
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
    o.tree_map.tiling = TreeMapTiling::Squarified;
    o.tree_map.spacing = 20.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "spacing 20");
    let leaves: Vec<usize> = (1..=5).collect();
    // Sibling gaps are at least `spacing` along one axis.
    for i in 0..leaves.len() {
        for j in (i + 1)..leaves.len() {
            let a = g.nodes[leaves[i]].rect();
            let b = g.nodes[leaves[j]].rect();
            let dx = (a.left() - b.right()).max(b.left() - a.right());
            let dy = (a.top() - b.bottom()).max(b.top() - a.bottom());
            assert!(
                dx.max(dy) >= 20.0 - 1e-6,
                "leaves {i}/{j} closer than spacing: dx={dx} dy={dy}"
            );
        }
    }
    // half the spacing is kept as boundary padding inside the root.
    let b = bbox_of(&g, &leaves);
    assert!(approx_eq(b.left(), 10.0, 1e-5), "left padding {}", b.left());
    assert!(approx_eq(b.top(), 10.0, 1e-5), "top padding {}", b.top());
    assert!(
        approx_eq(b.right(), 590.0, 1e-5),
        "right padding {}",
        b.right()
    );
    assert!(
        approx_eq(b.bottom(), 590.0, 1e-5),
        "bottom padding {}",
        b.bottom()
    );
    // Area ratios stay roughly proportional to weights despite the gutters.
    let mut weights = BTreeMap::new();
    for (k, &leaf) in leaves.iter().enumerate() {
        weights.insert(leaf, (k + 1) as f64);
    }
    let worst = tm_area_proportionality_check(&g, &leaves, &weights, "spacing 20");
    assert!(
        worst < 0.20,
        "spacing distorts leaf areas too much: {:.1}%",
        worst * 100.0
    );

    // Without spacing the children fill the root's inner rectangle again.
    let (mut g0, _root0) = flat_label_group(&["1", "2", "3", "4", "5"], Insets::ZERO);
    let mut o0 = o.clone();
    o0.tree_map.spacing = 0.0;
    run_tm(&mut g0, &o0);
    assert_clean(&g0, "spacing 0");
    let b0 = bbox_of(&g0, &leaves);
    assert!(approx_eq(b0.left(), 0.0, 1e-6) && approx_eq(b0.top(), 0.0, 1e-6));
    assert!(approx_eq(b0.right(), 600.0, 1e-6) && approx_eq(b0.bottom(), 600.0, 1e-6));

    // Spacing has priority over the preferred size: when the requested
    // spacing cannot fit, the outer rectangle grows instead of squeezing it.
    let (mut g_sp, _root_sp) = flat_label_group(&["1", "1", "1"], Insets::ZERO);
    let mut o_sp = o.clone();
    o_sp.tree_map.spacing = 120.0;
    o_sp.tree_map.preferred_width = 200.0;
    o_sp.tree_map.preferred_height = 200.0;
    run_tm(&mut g_sp, &o_sp);
    assert_clean(&g_sp, "spacing expansion");
    for i in 1..=3usize {
        for j in (i + 1)..=3usize {
            let a = g_sp.nodes[i].rect();
            let b = g_sp.nodes[j].rect();
            let dx = (a.left() - b.right()).max(b.left() - a.right());
            let dy = (a.top() - b.bottom()).max(b.top() - a.bottom());
            assert!(
                dx.max(dy) >= 120.0 - 1e-6,
                "spacing expansion leaves {i}/{j} too close"
            );
        }
    }
    let bb = g_sp.all_bounds();
    assert!(
        bb.width > 200.0 + 1e-6 || bb.height > 200.0 + 1e-6,
        "spacing should force expansion beyond preferred size: {bb:?}"
    );
}

#[test]
fn tree_map_group_insets_are_obeyed_only_when_requested() {
    let insets = Insets::new(40.0, 30.0, 20.0, 10.0); // top, left, bottom, right
    for obey in [true, false] {
        let (mut g, root) = flat_label_group(&["1", "1"], insets);
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
        o.tree_map.spacing = 0.0;
        o.tree_map.obey_insets = obey;
        o.tree_map.minimum_node_width = 1.0;
        o.tree_map.minimum_node_height = 1.0;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("insets obey={obey}"));
        assert!(group_containment_violations(&g, 0.75).is_empty());
        let rc = g.nodes[root].rect();
        assert!(approx_eq(rc.width, 600.0, 1e-6) && approx_eq(rc.height, 600.0, 1e-6));
        let b = bbox_of(&g, &[1, 2]);
        if obey {
            let inner = rc.shrink_by(insets);
            assert!(
                approx_eq(b.left(), inner.left(), 1e-5),
                "left inset: {} vs {}",
                b.left(),
                inner.left()
            );
            assert!(
                approx_eq(b.top(), inner.top(), 1e-5),
                "top inset: {} vs {}",
                b.top(),
                inner.top()
            );
            assert!(
                approx_eq(b.right(), inner.right(), 1e-5),
                "right inset: {} vs {}",
                b.right(),
                inner.right()
            );
            assert!(
                approx_eq(b.bottom(), inner.bottom(), 1e-5),
                "bottom inset: {} vs {}",
                b.bottom(),
                inner.bottom()
            );
            for i in 1..=2 {
                assert!(
                    inner.contains_rect_with_tolerance(&g.nodes[i].rect(), 1e-5),
                    "child {i} violates insets"
                );
            }
        } else {
            assert!(approx_eq(b.left(), rc.left(), 1e-5) && approx_eq(b.top(), rc.top(), 1e-5));
            assert!(
                approx_eq(b.right(), rc.right(), 1e-5) && approx_eq(b.bottom(), rc.bottom(), 1e-5)
            );
        }
    }
}

#[test]
fn tree_map_squarified_aspect_ratio_changes_cell_shapes() {
    let build = || {
        let labels: Vec<String> = (0..8).map(|_| "1".to_string()).collect();
        let refs: Vec<&str> = labels.iter().map(|s| s.as_str()).collect();
        flat_label_group(&refs, Insets::ZERO)
    };
    let mean_aspect = |aspect: f64| -> f64 {
        let (mut g, _root) = build();
        let mut o = tm_defaults();
        o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
        o.tree_map.tiling = TreeMapTiling::Squarified;
        o.tree_map.spacing = 0.0;
        o.tree_map.aspect_ratio = aspect;
        o.tree_map.minimum_node_width = 1.0;
        o.tree_map.minimum_node_height = 1.0;
        run_tm(&mut g, &o);
        assert_clean(&g, &format!("aspect {aspect}"));
        let leaves: Vec<usize> = (1..=8).collect();
        leaves
            .iter()
            .map(|&i| {
                let r = g.nodes[i].rect();
                r.width / r.height
            })
            .sum::<f64>()
            / 8.0
    };
    let m1 = mean_aspect(1.0);
    let m4 = mean_aspect(4.0);
    assert!(
        m4 > m1 * 1.3,
        "aspect 4.0 should yield wider cells: mean {m4} vs {m1}"
    );
}

// ---------------------------------------------------------------------------
// Tree map: hierarchies from directed trees, forests, both sources, errors
// ---------------------------------------------------------------------------

fn directed_tree_graph() -> (Graph, usize, [usize; 2], [usize; 4]) {
    let mut g = Graph::new();
    let r = g.add_node(Node::at("r", 0.0, 0.0).with_label("root"));
    let a = g.add_node(Node::at("a", 0.0, 0.0).with_label("a"));
    let b = g.add_node(Node::at("b", 0.0, 0.0).with_label("b"));
    let c = g.add_node(Node::new("c", Point::ZERO, 100.0, 100.0).with_label("c"));
    let d = g.add_node(Node::new("d", Point::ZERO, 50.0, 100.0).with_label("d"));
    let e = g.add_node(Node::new("e", Point::ZERO, 20.0, 100.0).with_label("e"));
    let f = g.add_node(Node::new("f", Point::ZERO, 80.0, 100.0).with_label("f"));
    g.add_edge(r, a);
    g.add_edge(r, b);
    g.add_edge(a, c);
    g.add_edge(a, d);
    g.add_edge(b, e);
    g.add_edge(b, f);
    (g, r, [a, b], [c, d, e, f])
}

#[test]
fn tree_map_derives_hierarchy_from_directed_rooted_tree_and_clears_edges() {
    let (mut g, r, [a, b], [c, d, e, f]) = directed_tree_graph();
    assert_eq!(g.nodes.len(), 7);
    let before_nodes: Vec<usize> = (0..7).collect();
    let _ = before_nodes;
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::FromCurrentNodeSize;
    o.tree_map.spacing = 0.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "directed tree hierarchy");
    assert!(group_containment_violations(&g, 0.75).is_empty());
    assert!(
        g.edges.iter().all(|e| e.route.is_empty()),
        "tree map must clear edge routes"
    );
    // Parent links are materialised from the edge hierarchy.
    assert_eq!(g.nodes[r].parent, None);
    assert_eq!(g.nodes[a].parent, Some(r));
    assert_eq!(g.nodes[b].parent, Some(r));
    for &x in &[c, d, e, f] {
        assert_eq!(
            g.nodes[x].parent,
            Some(if [c, d].contains(&x) { a } else { b })
        );
    }
    // Every edge's child rectangle is contained in its parent rectangle.
    for e in &g.edges {
        assert!(
            g.nodes[e.source]
                .rect()
                .contains_rect_with_tolerance(&g.nodes[e.target].rect(), 1e-5),
            "child {} not inside parent {}",
            e.target,
            e.source
        );
    }
    // Root is the whole preferred rectangle.
    assert_eq!(g.nodes[r].rect(), Rect::new(0.0, 0.0, 600.0, 600.0));
    // Leaf areas: 10000, 5000, 2000, 8000; total 25000.
    let total = 25_000.0;
    for (i, w) in [(c, 10_000.0), (d, 5_000.0), (e, 2_000.0), (f, 8_000.0)] {
        assert_area_close(
            g.nodes[i].rect().area(),
            360_000.0 * w / total,
            &format!("leaf {i}"),
        );
    }
    // Internal weights are subtree sums: a = 15000, b = 10000.
    assert_area_close(
        g.nodes[a].rect().area(),
        360_000.0 * 15_000.0 / total,
        "a subtree area",
    );
    assert_area_close(
        g.nodes[b].rect().area(),
        360_000.0 * 10_000.0 / total,
        "b subtree area",
    );
    // Sibling rectangles are disjoint.
    let sa = bbox_of(&g, &[c, d]);
    let sb = bbox_of(&g, &[e, f]);
    assert!(sa.overlap_area(&sb) == 0.0 || !sa.overlaps(&sb));
}

#[test]
fn tree_map_forest_uses_a_synthetic_root() {
    let mut g = Graph::new();
    let r1 = g.add_node(Node::at("r1", 0.0, 0.0).with_label("r1"));
    let r2 = g.add_node(Node::at("r2", 0.0, 0.0).with_label("r2"));
    let a = g.add_node(Node::at("a", 0.0, 0.0).with_label("1"));
    let b = g.add_node(Node::at("b", 0.0, 0.0).with_label("3"));
    g.add_edge(r1, a);
    g.add_edge(r2, b);
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::FromLabelText;
    o.tree_map.spacing = 0.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "forest synthetic root");
    assert_eq!(g.nodes[r1].parent, None);
    assert_eq!(g.nodes[r2].parent, None);
    assert_eq!(g.nodes[a].parent, Some(r1));
    assert_eq!(g.nodes[b].parent, Some(r2));
    // The two roots share the outer rectangle, r2 (heavier) first/top-left.
    let outer = Rect::new(0.0, 0.0, 600.0, 600.0);
    assert!(outer.contains_rect_with_tolerance(&g.nodes[r1].rect(), 1e-6));
    assert!(outer.contains_rect_with_tolerance(&g.nodes[r2].rect(), 1e-6));
    assert!(!g.nodes[r1].rect().overlaps(&g.nodes[r2].rect()));
    assert_area_close(
        g.nodes[r2].rect().area(),
        360_000.0 * 0.75,
        "r2 subtree area",
    );
    assert_area_close(
        g.nodes[r1].rect().area(),
        360_000.0 * 0.25,
        "r1 subtree area",
    );
    assert!(g.nodes[r1]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[a].rect(), 1e-6));
    assert!(g.nodes[r2]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[b].rect(), 1e-6));
    let bbox = g.all_bounds();
    assert!(approx_eq(bbox.width, 600.0, 1e-6) && approx_eq(bbox.height, 600.0, 1e-6));
}

#[test]
fn tree_map_prefers_edges_for_pure_directed_tree_and_groups_otherwise() {
    // Both groups and a pure directed tree: the tree structure wins,
    // grouping is ignored.  The edge tree is G -> B -> A.
    let mut g = Graph::new();
    let grp = g.add_node(Node::group("G", Point::ZERO, 80.0, 40.0).with_label("G"));
    let a = g.add_node(Node::at("A", 0.0, 0.0).with_parent(grp).with_label("A"));
    let b = g.add_node(Node::at("B", 0.0, 0.0).with_parent(grp).with_label("B"));
    g.add_edge(grp, b);
    g.add_edge(b, a);
    let mut o = tm_defaults();
    o.tree_map.spacing = 5.0;
    o.tree_map.minimum_node_width = 1.0;
    o.tree_map.minimum_node_height = 1.0;
    run_tm(&mut g, &o);
    assert_clean(&g, "edge hierarchy wins over grouping");
    assert_eq!(g.nodes[grp].parent, None);
    assert_eq!(g.nodes[b].parent, Some(grp));
    assert_eq!(
        g.nodes[a].parent,
        Some(b),
        "A must be nested in B via the edge tree, not a sibling"
    );
    assert!(g.nodes[grp]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[b].rect(), 1e-6));
    assert!(g.nodes[b]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[a].rect(), 1e-6));
    assert!(
        g.nodes[a].rect().area() < g.nodes[b].rect().area(),
        "nested leaf should be smaller than the intermediate container"
    );

    // Groups with non-tree edges: grouping is used; the edges are ignored
    // (and cleared).
    let mut g = Graph::new();
    let grp = g.add_node(Node::group("G", Point::ZERO, 80.0, 40.0).with_insets(Insets::ZERO));
    let a = g.add_node(Node::at("A", 0.0, 0.0).with_parent(grp));
    let b = g.add_node(Node::at("B", 0.0, 0.0).with_parent(grp));
    g.add_edge(a, b);
    g.add_edge(b, a);
    run_tm(&mut g, &o);
    assert_clean(&g, "group hierarchy with non-tree edges");
    assert_eq!(g.nodes[a].parent, Some(grp));
    assert_eq!(g.nodes[b].parent, Some(grp));
    assert!(
        !g.nodes[a].rect().overlaps(&g.nodes[b].rect()),
        "grouped siblings must not overlap"
    );
    assert!(g.nodes[grp]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[a].rect(), 1e-6));
    assert!(g.nodes[grp]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[b].rect(), 1e-6));
    assert!(g.edges.iter().all(|e| e.route.is_empty()));
}

#[test]
fn tree_map_rejects_graphs_without_a_hierarchy() {
    // No groups, diamond: c has two incoming edges.
    let mut g = Graph::new();
    let r = g.add_node(Node::at("r", 0.0, 0.0));
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    g.add_edge(r, a);
    g.add_edge(r, b);
    g.add_edge(a, c);
    g.add_edge(b, c);
    let err = run_tm_err(&mut g);
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "diamond: {err:?}"
    );
    let msg = err.to_string().to_lowercase();
    assert!(
        msg.contains("tree") && (msg.contains("rooted") || msg.contains("incoming")),
        "diamond message: {msg}"
    );

    // Directed cycle, no groups.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    g.add_edge(a, b);
    g.add_edge(b, a);
    let err = run_tm_err(&mut g);
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "cycle: {err:?}"
    );
    assert!(
        err.to_string().to_lowercase().contains("cycle"),
        "cycle message: {err}"
    );

    // Undirected edge, no groups.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 0.0));
    g.add_edge_with(Edge::new(a, b).directed(false));
    let err = run_tm_err(&mut g);
    assert!(
        matches!(err, LayoutError::InvalidInput(_)),
        "undirected: {err:?}"
    );
    assert!(
        err.to_string().to_lowercase().contains("undirected"),
        "undirected message: {err}"
    );

    // A graph with no edges and no groups is accepted as a forest of
    // singletons (multiple roots under a synthetic root).
    let mut g = Graph::new();
    for i in 0..3 {
        g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
    }
    run_tm(&mut g, &tm_defaults());
    assert_clean(&g, "edgeless forest");
}

fn run_tm_err(g: &mut Graph) -> LayoutError {
    apply_layout(g, LayoutKind::TreeMap, &tm_defaults()).unwrap_err()
}

// ---------------------------------------------------------------------------
// Tree map: samples, determinism, degenerates
// ---------------------------------------------------------------------------

#[test]
fn tree_map_hierarchy1_group_sample() {
    let mut g = sample("examples/hierarchy/hierarchy1.graphml");
    assert_eq!(g.nodes.len(), 119);
    assert_eq!(g.edges.len(), 110);
    assert_eq!(g.nodes.iter().filter(|n| n.group).count(), 8);
    let original: Vec<(f64, f64)> = g.nodes.iter().map(|n| (n.width, n.height)).collect();
    let children_before = g.child_lists();
    let leaves_before: Vec<usize> = (0..g.nodes.len())
        .filter(|&i| children_before[i].is_empty())
        .collect();

    let o = tm_defaults();
    apply_layout(&mut g, LayoutKind::TreeMap, &o).unwrap();
    assert_clean(&g, "hierarchy1 tree map");
    assert!(group_containment_violations(&g, 0.75).is_empty());
    assert!(node_overlaps(&g, 0.75).is_empty());
    assert!(g.edges.iter().all(|e| e.route.is_empty()));
    assert!(g
        .edges
        .iter()
        .all(|e| e.labels.iter().all(|l| l.position.is_none())));

    let resized = g
        .nodes
        .iter()
        .zip(original.iter())
        .filter(|(n, (w, h))| (n.width - w).abs() > 1e-6 || (n.height - h).abs() > 1e-6)
        .count();
    assert!(
        resized >= 100,
        "expected the tree map to resize the graph, only {resized} changed"
    );
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(
            n.width >= o.tree_map.minimum_node_width - 1e-6,
            "node {i} width {}",
            n.width
        );
        assert!(
            n.height >= o.tree_map.minimum_node_height - 1e-6,
            "node {i} height {}",
            n.height
        );
        assert!(n.center.is_finite());
    }
    let bbox = g.all_bounds();
    assert!(
        bbox.width >= 600.0 - 1e-6 && bbox.height >= 600.0 - 1e-6,
        "bbox smaller than preferred: {bbox:?}"
    );

    // Area proportionality: leaves with larger original area should receive
    // larger rectangles; the (spacing + group inset) overhead distorts exact
    // ratios at deeper nesting levels, so we compare rank/ratio coarsely.
    let children = g.child_lists();
    let leaves: Vec<usize> = (0..g.nodes.len())
        .filter(|&i| children[i].is_empty())
        .collect();
    assert_eq!(leaves, leaves_before);
    let weights: Vec<f64> = leaves
        .iter()
        .map(|&i| original[i].0 * original[i].1)
        .collect();
    let areas: Vec<f64> = leaves.iter().map(|&i| g.nodes[i].rect().area()).collect();
    // Spearman rank correlation between weights and leaf areas.
    let rank = |vals: &[f64]| -> Vec<f64> {
        let mut idx: Vec<usize> = (0..vals.len()).collect();
        idx.sort_by(|&a, &b| vals[a].partial_cmp(&vals[b]).unwrap().then(a.cmp(&b)));
        let mut r = vec![0.0; vals.len()];
        for (pos, &i) in idx.iter().enumerate() {
            r[i] = pos as f64;
        }
        r
    };
    let rw = rank(&weights);
    let ra = rank(&areas);
    let n = leaves.len() as f64;
    let mean = (n - 1.0) / 2.0;
    let cov: f64 = rw
        .iter()
        .zip(ra.iter())
        .map(|(a, b)| (a - mean) * (b - mean))
        .sum();
    let var_w: f64 = rw.iter().map(|a| (a - mean).powi(2)).sum();
    let var_a: f64 = ra.iter().map(|a| (a - mean).powi(2)).sum();
    let rho = cov / (var_w * var_a).sqrt();
    assert!(
        rho > 0.80,
        "leaf area ranking should follow area weights, rho = {rho}"
    );

    // Determinism.
    let mut again = sample("examples/hierarchy/hierarchy1.graphml");
    apply_layout(&mut again, LayoutKind::TreeMap, &o).unwrap();
    assert_eq!(
        g.nodes, again.nodes,
        "tree map hierarchy1 is not deterministic"
    );
}

#[test]
fn tree_map_demo_sample() {
    let mut g = sample("demos/layout/treemap/treemap.graphml");
    assert_eq!((g.nodes.len(), g.edges.len()), (22, 0));
    assert_eq!(g.nodes.iter().filter(|n| n.group).count(), 5);
    let original: Vec<(f64, f64)> = g.nodes.iter().map(|n| (n.width, n.height)).collect();
    apply_layout(&mut g, LayoutKind::TreeMap, &tm_defaults()).unwrap();
    assert_clean(&g, "treemap demo");
    assert!(group_containment_violations(&g, 0.75).is_empty());
    assert!(node_overlaps(&g, 0.75).is_empty());
    assert_eq!(
        g.nodes[0].rect(),
        Rect::new(0.0, 0.0, 600.0, 600.0),
        "root group should fill the outer rect"
    );
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(
            n.width >= 10.0 - 1e-6 && n.height >= 10.0 - 1e-6,
            "demo node {i} below minimum: {}x{}",
            n.width,
            n.height
        );
        assert!(
            (n.width - original[i].0).abs() > 1e-6 || (n.height - original[i].1).abs() > 1e-6,
            "demo node {i} not resized"
        );
    }
    // All 17 leaves have equal initial area (80x40) so they get equal-ish
    // cells; the 7-leaf group must be larger than the 1-leaf group.
    let g_lib = 1usize; // n0::n0
    let g_demos = 3usize; // n0::n1
    assert!(g_demos != g_lib);
    assert!(g.nodes[g_demos].rect().area() > g.nodes[g_lib].rect().area());
    assert!(g.nodes[0]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[g_demos].rect(), 1e-5));
    assert!(g.nodes[0]
        .rect()
        .contains_rect_with_tolerance(&g.nodes[g_lib].rect(), 1e-5));
    // Resized leaf cells still sum to a sensible fraction of the root.
    let leaf_area: f64 = leaf_nodes(&g)
        .iter()
        .map(|&i| g.nodes[i].rect().area())
        .sum();
    let root_area = g.nodes[0].rect().area();
    assert!(
        leaf_area > root_area * 0.55,
        "leaf area {leaf_area} should form most of root area {root_area}"
    );

    // Determinism.
    let mut again = sample("demos/layout/treemap/treemap.graphml");
    apply_layout(&mut again, LayoutKind::TreeMap, &tm_defaults()).unwrap();
    assert_eq!(g.nodes, again.nodes, "tree map demo is not deterministic");
}

#[test]
fn tree_map_empty_singleton_and_two_isolated_nodes() {
    // Empty.
    let mut g = Graph::new();
    run_tm(&mut g, &tm_defaults());
    assert!(g.nodes.is_empty());

    // Singleton: the single node fills the preferred outer rectangle.
    let mut g = Graph::new();
    let only = g.add_node(Node::at("only", 0.0, 0.0));
    run_tm(&mut g, &tm_defaults());
    assert_clean(&g, "tree map singleton");
    assert_eq!(g.nodes[only].rect(), Rect::new(0.0, 0.0, 600.0, 600.0));
    assert_eq!(g.nodes[only].center, Point::new(300.0, 300.0));

    // Two edgeless ungrouped nodes: accepted as a forest of singletons.
    let mut g = Graph::new();
    g.add_node(Node::new("a", Point::ZERO, 100.0, 100.0));
    g.add_node(Node::new("b", Point::ZERO, 100.0, 100.0));
    let mut o = tm_defaults();
    o.tree_map.weight_mode = TreeMapWeight::Uniform;
    run_tm(&mut g, &o);
    assert_clean(&g, "two isolated nodes");
    let b = g.all_bounds();
    assert!(approx_eq(b.width, 600.0, 1e-6) && approx_eq(b.height, 600.0, 1e-6));
    // Equal weight: each gets half the outer area (modulo spacing).  With
    // spacing 5 they are separated by a 5px gutter and padded by 2.5px.
    assert!((g.nodes[0].width * g.nodes[0].height - 360_000.0 * 0.5).abs() < 360_000.0 * 0.05);
    assert!((g.nodes[1].width * g.nodes[1].height - 360_000.0 * 0.5).abs() < 360_000.0 * 0.05);
    assert!(!g.nodes[0].rect().overlaps(&g.nodes[1].rect()));

    // Deterministic across seeds (no randomness is used by this layout).
    let mut o2 = tm_defaults();
    o2.seed = 12345;
    let mut g1 = sample("demos/layout/treemap/treemap.graphml");
    let mut g2 = sample("demos/layout/treemap/treemap.graphml");
    apply_layout(&mut g1, LayoutKind::TreeMap, &tm_defaults()).unwrap();
    apply_layout(&mut g2, LayoutKind::TreeMap, &o2).unwrap();
    assert_eq!(
        g1.nodes, g2.nodes,
        "tree map output must not depend on the seed"
    );
}
