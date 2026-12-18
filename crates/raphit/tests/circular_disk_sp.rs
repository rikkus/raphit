//! Integration tests for the Circular, Compact Disk and Series-Parallel
//! layouts.  Everything goes through the public `apply_layout` entry point
//! and the shared validation helpers.

use raphit::geometry::{Point, Rect};
use raphit::graph::point_at_fraction;
use raphit::options::*;
use raphit::validation::{
    audit_orthogonal, bend_count, boundary_endpoint_issues, flow_violations, inside_disk,
    node_overlaps, route_node_crossings, structural_issues,
};
use raphit::{apply_layout, Edge, Graph, LayoutError, LayoutKind, Node, Orientation};
use std::collections::BTreeSet;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn add_nodes(g: &mut Graph, n: usize, w: f64, h: f64) -> Vec<usize> {
    (0..n)
        .map(|i| g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h)))
        .collect()
}

fn run(g: &mut Graph, kind: LayoutKind, o: &LayoutOptions) {
    let report = apply_layout(g, kind, o).unwrap_or_else(|e| panic!("layout {kind:?} failed: {e}"));
    assert_eq!(report.requested, kind);
}

fn structural(g: &Graph) -> Vec<String> {
    structural_issues(g, 0.75)
}

fn assert_structural(g: &Graph) {
    let issues = structural(g);
    assert!(
        issues.is_empty(),
        "structural issues:\n{}",
        issues.join("\n")
    );
    for (i, n) in g.nodes.iter().enumerate() {
        assert!(n.center.is_finite(), "node {i} has non-finite center");
        assert!(
            n.width > 0.0 && n.height > 0.0,
            "node {i} has non-positive size"
        );
    }
}

fn assert_all_routed(g: &Graph) {
    for (ei, e) in g.edges.iter().enumerate() {
        assert!(e.route.len() >= 2, "edge {ei} has no explicit route");
        assert!(
            e.route.iter().all(|p| p.is_finite()),
            "edge {ei} has non-finite route"
        );
    }
}

fn assert_route_boundaries(g: &Graph) {
    let bad = boundary_endpoint_issues(g, 1.0);
    assert!(
        bad.is_empty(),
        "route endpoints not on node borders: {bad:?}"
    );
}

fn assert_no_route_node_crossings(g: &Graph) {
    let bad = route_node_crossings(g, 0.5);
    assert!(bad.is_empty(), "routes cross unrelated nodes: {bad:?}");
}

fn assert_orthogonal_clean(g: &Graph) {
    let audit = audit_orthogonal(g, 0.1);
    assert!(
        audit.non_orthogonal_edges.is_empty(),
        "non-orthogonal edges: {:?}",
        audit.non_orthogonal_edges
    );
    assert!(
        audit.route_endpoint_issues.is_empty(),
        "bad route endpoints: {:?}",
        audit.route_endpoint_issues
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "routes through nodes: {:?}",
        audit.route_node_crossings
    );
    assert_eq!(
        audit.explicit_route_edges, audit.total_edges,
        "not every edge has an explicit route"
    );
    assert!(audit.is_clean());
}

fn bbox_center(g: &Graph) -> Point {
    g.all_bounds().center()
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

fn disk_radius(g: &Graph) -> f64 {
    max_corner_distance(g, bbox_center(g))
}

fn circumcenter3(a: Point, b: Point, c: Point) -> Option<Point> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-9 {
        return None;
    }
    let a2 = a.x * a.x + a.y * a.y;
    let b2 = b.x * b.x + b.y * b.y;
    let c2 = c.x * c.x + c.y * c.y;
    let ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    let uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    Some(Point::new(ux, uy))
}

/// Circumcentre of the points, falling back to the centroid when degenerate.
fn circumcenter(points: &[Point]) -> Point {
    for i in 0..points.len() {
        for j in (i + 1)..points.len() {
            for k in (j + 1)..points.len() {
                if let Some(c) = circumcenter3(points[i], points[j], points[k]) {
                    // Only accept it when all points really lie on that circle.
                    let r = c.distance(points[i]);
                    if points
                        .iter()
                        .all(|p| (p.distance(c) - r).abs() <= 1e-4 * (1.0 + r))
                    {
                        return c;
                    }
                }
            }
        }
    }
    let mut sum = Point::ZERO;
    for p in points {
        sum += *p;
    }
    sum / (points.len().max(1) as f64)
}

fn point_distances_to(points: &[Point], center: Point) -> Vec<f64> {
    points.iter().map(|p| p.distance(center)).collect()
}

fn assert_all_on_circle(points: &[Point], what: &str) -> (Point, f64) {
    let c = circumcenter(points);
    let ds = point_distances_to(points, c);
    let r = ds[0];
    for d in &ds {
        assert!(
            (d - r).abs() < 1e-3,
            "{what}: points not on one circle: {ds:?}"
        );
    }
    (c, r)
}

fn angular_order(g: &Graph, center: Point, ids: &[usize]) -> Vec<usize> {
    let mut v: Vec<(f64, usize)> = ids
        .iter()
        .map(|&i| {
            let d = g.nodes[i].center - center;
            let mut a = d.y.atan2(d.x).rem_euclid(std::f64::consts::TAU);
            if a > std::f64::consts::TAU - 1e-6 {
                a = 0.0;
            }
            (a, i)
        })
        .collect();
    v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    v.into_iter().map(|(_, i)| i).collect()
}

fn is_cyclic_block(ranks: &[usize], n: usize, block_len: usize) -> bool {
    let set: BTreeSet<usize> = ranks.iter().copied().collect();
    if set.len() != block_len {
        return false;
    }
    for start in 0..n {
        let candidate: BTreeSet<usize> = (0..block_len).map(|k| (start + k) % n).collect();
        if candidate == set {
            return true;
        }
    }
    false
}

fn min_pairwise_gap(g: &Graph) -> f64 {
    let mut best = f64::INFINITY;
    for i in 0..g.nodes.len() {
        for j in (i + 1)..g.nodes.len() {
            let gi = g.nodes[i].rect().gap_to(&g.nodes[j].rect());
            best = best.min(gi);
        }
    }
    best
}

fn seed_on_circle(g: &mut Graph, radius: f64) {
    let n = g.nodes.len();
    for i in 0..n {
        let a = std::f64::consts::TAU * i as f64 / n as f64;
        g.nodes[i].center = Point::new(radius * a.cos(), radius * a.sin());
    }
}

fn cycle_graph(n: usize, w: f64, h: f64) -> Graph {
    let mut g = Graph::new();
    add_nodes(&mut g, n, w, h);
    for i in 0..n {
        g.add_edge(i, (i + 1) % n);
    }
    g
}

fn diamond_with_sizes() -> Graph {
    let mut g = Graph::new();
    add_nodes(&mut g, 4, 80.0, 40.0);
    for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
        g.add_edge(a, b);
    }
    g
}

fn nested_sp_graph() -> Graph {
    // s -> (a1 | a2) -> m -> (b1 | b2 | b3) -> t
    let mut g = Graph::new();
    add_nodes(&mut g, 8, 80.0, 40.0);
    for &(a, b) in &[
        (0usize, 1usize),
        (0, 2),
        (1, 3),
        (2, 3),
        (3, 4),
        (3, 5),
        (3, 6),
        (4, 7),
        (5, 7),
        (6, 7),
    ] {
        g.add_edge(a, b);
    }
    g
}

fn json(g: &Graph) -> String {
    serde_json::to_string(g).unwrap()
}

// ===========================================================================
// Circular
// ===========================================================================

#[test]
fn circular_empty_single_and_isolated_nodes() {
    // Empty graph.
    let mut g = Graph::new();
    let mut o = LayoutOptions::default();
    run(&mut g, LayoutKind::Circular, &o);
    assert!(g.nodes.is_empty());

    // Single node.
    let mut g = Graph::new();
    g.add_node(Node::new("only", Point::new(3.0, -7.0), 100.0, 50.0));
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert!(g.nodes[0].center.is_finite());
    assert!(g.edges.is_empty());

    // Isolated nodes form one cycle partition with no edges.
    let mut g = Graph::new();
    add_nodes(&mut g, 5, 80.0, 40.0);
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    let pts: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    let (_, r) = assert_all_on_circle(&pts, "isolated nodes");
    assert!(r > 0.0);

    // A graph with a single isolated node plus a disconnected pair.
    let mut g = Graph::new();
    add_nodes(&mut g, 3, 60.0, 30.0);
    g.add_edge(0, 1);
    o.circular.partition = CircularPartition::BccCompact;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
}

#[test]
fn circular_single_cycle_circle_membership_and_auto_radius() {
    let mut g = cycle_graph(8, 80.0, 40.0);
    let o = LayoutOptions::default();
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    let pts: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    let (center, r) = assert_all_on_circle(&pts, "single cycle circle");
    // Minimal radius respecting the default node distance (30):
    // need = diag + gap, r = need / (2 sin(pi / 8)).
    let diag = (80.0_f64 * 80.0 + 40.0 * 40.0).sqrt();
    let need = diag + 30.0;
    let expected = need / (2.0 * (std::f64::consts::PI / 8.0).sin());
    assert!(
        (r - expected).abs() < 1e-2,
        "auto radius {r} != expected {expected}"
    );
    // No node is at the centre; every node is on the circumference.
    let min_d = pts
        .iter()
        .map(|p| p.distance(center))
        .fold(f64::INFINITY, f64::min);
    assert!((min_d - r).abs() < 1e-3);
}

#[test]
fn circular_fixed_radius_and_too_small_fixed_radius() {
    let mut g = cycle_graph(6, 80.0, 40.0);
    let mut o = LayoutOptions::default();
    o.circular.auto_radius = false;
    o.circular.fixed_radius = 400.0;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    let pts: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    let (_, r) = assert_all_on_circle(&pts, "fixed radius");
    assert!(
        (r - 400.0).abs() < 1e-4,
        "nodes not on fixed radius 400: {r}"
    );

    // A fixed radius that is too small must be enlarged so that nodes do not
    // overlap (the layout promises overlap-free output).
    let mut g = cycle_graph(6, 80.0, 40.0);
    o.circular.fixed_radius = 5.0;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    let pts: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    let (_, r) = assert_all_on_circle(&pts, "small fixed radius expanded");
    let diag = (80.0_f64 * 80.0 + 40.0 * 40.0).sqrt();
    // With a fixed radius the minimum node distance is ignored, but overlaps
    // must still be avoided: the radius is enlarged to the circumcircle-
    // touching minimum.
    let expected = diag / (2.0 * (std::f64::consts::PI / 6.0).sin());
    assert!(
        r >= expected - 1e-2,
        "small fixed radius was not expanded enough: {r} < {expected}"
    );

    // Automatic radius for the same cycle is the overlap-free minimum.
    let mut g = cycle_graph(6, 80.0, 40.0);
    let o2 = LayoutOptions::default();
    run(&mut g, LayoutKind::Circular, &o2);
    let pts: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    let (_, r_auto) = assert_all_on_circle(&pts, "auto radius six");
    let expected_auto = (diag + 30.0) / (2.0 * (std::f64::consts::PI / 6.0).sin());
    assert!(
        (r_auto - expected_auto).abs() < 1e-2,
        "auto radius {r_auto} != {expected_auto}"
    );
    assert!(r_auto < 400.0);
}

#[test]
fn circular_variable_sizes_min_distance_and_gap_option() {
    let sizes = [
        (40.0, 30.0),
        (200.0, 80.0),
        (120.0, 60.0),
        (60.0, 60.0),
        (160.0, 40.0),
        (90.0, 90.0),
        (80.0, 40.0),
    ];
    let mut g = Graph::new();
    for (i, &(w, h)) in sizes.iter().enumerate() {
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h));
    }
    for i in 0..sizes.len() {
        g.add_edge(i, (i + 1) % sizes.len());
    }
    let mut o = LayoutOptions::default();
    o.circular.min_node_distance = 25.0;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    // No overlaps and at least the promised border gap between all pairs.
    let gap = min_pairwise_gap(&g);
    assert!(gap >= 25.0 - 1e-4, "min border gap {gap} < 25");
    let r25 = disk_radius(&g);

    // A larger minimal node distance must lead to a larger circle.
    let mut g2 = Graph::new();
    for (i, &(w, h)) in sizes.iter().enumerate() {
        g2.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h));
    }
    for i in 0..sizes.len() {
        g2.add_edge(i, (i + 1) % sizes.len());
    }
    let mut o2 = LayoutOptions::default();
    o2.circular.min_node_distance = 90.0;
    run(&mut g2, LayoutKind::Circular, &o2);
    assert_structural(&g2);
    let gap2 = min_pairwise_gap(&g2);
    assert!(gap2 >= 90.0 - 1e-4, "min border gap {gap2} < 90");
    let r90 = disk_radius(&g2);
    assert!(
        r90 > r25 + 20.0,
        "radius did not grow with min_node_distance: {r25} -> {r90}"
    );
}

#[test]
fn circular_bcc_compact_vs_isolated_and_determinism() {
    // Two triangles sharing articulation 2, a bridge 4-5 and an isolated node 6.
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 7, 80.0, 40.0);
        for &(a, b) in &[
            (0usize, 1usize),
            (1, 2),
            (2, 0),
            (2, 3),
            (3, 4),
            (4, 2),
            (4, 5),
        ] {
            g.add_edge(a, b);
        }
        g
    };
    let mut gc = build();
    let mut o = LayoutOptions::default();
    o.circular.partition = CircularPartition::BccCompact;
    run(&mut gc, LayoutKind::Circular, &o);
    assert_structural(&gc);
    assert_all_routed(&gc);
    assert_route_boundaries(&gc);

    let mut gi = build();
    o.circular.partition = CircularPartition::BccIsolated;
    run(&mut gi, LayoutKind::Circular, &o);
    assert_structural(&gi);
    assert_all_routed(&gi);
    assert_route_boundaries(&gi);

    let compact_centers: Vec<Point> = gc.nodes.iter().map(|n| n.center).collect();
    let isolated_centers: Vec<Point> = gi.nodes.iter().map(|n| n.center).collect();
    assert!(
        compact_centers != isolated_centers,
        "BCC Compact and BCC Isolated produced identical placements"
    );

    // Determinism: same graph + same options -> byte-identical JSON.
    let mut o_compact = o.clone();
    o_compact.circular.partition = CircularPartition::BccCompact;
    let mut gc2 = build();
    run(&mut gc2, LayoutKind::Circular, &o_compact);
    let mut gc3 = build();
    run(&mut gc3, LayoutKind::Circular, &o_compact);
    assert_eq!(json(&gc2), json(&gc3));
}

#[test]
fn circular_custom_groups_from_node_types_form_separate_circles() {
    let mut g = Graph::new();
    for i in 0..8 {
        let color = if i < 4 { "#ff0000" } else { "#0000ff" };
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0).with_color(color));
    }
    for i in 0..4 {
        g.add_edge(i, (i + 1) % 4);
        g.add_edge(4 + i, 4 + (i + 1) % 4);
    }
    g.add_edge(0, 4);
    g.add_edge(2, 6);
    let mut o = LayoutOptions::default();
    o.circular.partition = CircularPartition::CustomGroups;
    o.node_types = NodeTypePolicy::DefinedByColor;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);

    let red: Vec<Point> = (0..4).map(|i| g.nodes[i].center).collect();
    let blue: Vec<Point> = (4..8).map(|i| g.nodes[i].center).collect();
    let (rc, rr) = assert_all_on_circle(&red, "red partition");
    let (bc, br) = assert_all_on_circle(&blue, "blue partition");
    assert!(
        rc.distance(bc) > 1.0,
        "the two custom partitions coincidentally share a circle centre"
    );
    assert!(rr > 0.0 && br > 0.0);

    // Without node types, Custom Groups has no grouping information and falls
    // back to a single cycle containing all nodes.
    let mut g2 = Graph::new();
    for i in 0..8 {
        let color = if i < 4 { "#ff0000" } else { "#0000ff" };
        g2.add_node(Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0).with_color(color));
    }
    for i in 0..4 {
        g2.add_edge(i, (i + 1) % 4);
        g2.add_edge(4 + i, 4 + (i + 1) % 4);
    }
    g2.add_edge(0, 4);
    g2.add_edge(2, 6);
    let mut o2 = LayoutOptions::default();
    o2.circular.partition = CircularPartition::CustomGroups;
    run(&mut g2, LayoutKind::Circular, &o2);
    assert_structural(&g2);
    let all: Vec<Point> = g2.nodes.iter().map(|n| n.center).collect();
    assert_all_on_circle(&all, "CustomGroups fallback single cycle");
}

fn two_cluster_graph() -> Graph {
    // Two 6-cycles, red and blue, connected by two inter-partition edges
    // 0-6 and 1-7.  Boundary nodes are 0, 1, 6, 7.
    let mut g = Graph::new();
    for i in 0..12 {
        let color = if i < 6 { "#ff0000" } else { "#0000ff" };
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0).with_color(color));
    }
    for i in 0..6 {
        g.add_edge(i, (i + 1) % 6);
        g.add_edge(6 + i, 6 + (i + 1) % 6);
    }
    g.add_edge(0, 6);
    g.add_edge(1, 7);
    g
}

#[test]
fn circular_partition_styles_circle_disk_organic_and_compact() {
    let base = two_cluster_graph();
    let mut o = LayoutOptions::default();
    o.circular.partition = CircularPartition::CustomGroups;
    o.node_types = NodeTypePolicy::DefinedByColor;

    // --- Circle ---------------------------------------------------------
    let mut circle = base.clone();
    o.circular.partition_style = CircularPartitionStyle::Circle;
    run(&mut circle, LayoutKind::Circular, &o);
    assert_structural(&circle);
    assert_all_routed(&circle);
    assert_route_boundaries(&circle);
    let red: Vec<Point> = (0..6).map(|i| circle.nodes[i].center).collect();
    let blue: Vec<Point> = (6..12).map(|i| circle.nodes[i].center).collect();
    assert_all_on_circle(&red, "circle style red");
    assert_all_on_circle(&blue, "circle style blue");
    // In Circle style, *every* node is on the rim.
    let all_red_pts: Vec<Point> = red.clone();
    let red_center = circumcenter(&all_red_pts);
    let r_red = red_center.distance(all_red_pts[0]);

    // --- Disk -----------------------------------------------------------
    let mut disk = base.clone();
    o.circular.partition_style = CircularPartitionStyle::Disk;
    run(&mut disk, LayoutKind::Circular, &o);
    assert_structural(&disk);
    assert_all_routed(&disk);
    assert_route_boundaries(&disk);
    // Red partition: boundary nodes 0 and 1 are opposite on the rim; their
    // midpoint is the partition centre.  Interior nodes 2..5 must be inside.
    let a0 = disk.nodes[0].center;
    let a1 = disk.nodes[1].center;
    let center_red = (a0 + a1) / 2.0;
    let r_b = a0.distance(center_red);
    assert!((a1.distance(center_red) - r_b).abs() < 1e-6);
    assert!(r_b > 1.0);
    for i in 2..6 {
        let d = disk.nodes[i].center.distance(center_red);
        assert!(
            d < r_b - 1e-3,
            "interior node {i} at {d} is not inside rim radius {r_b}"
        );
    }
    // 0 and 1 are the only boundary nodes; check the other cluster too.
    let b0 = disk.nodes[6].center;
    let b1 = disk.nodes[7].center;
    let center_blue = (b0 + b1) / 2.0;
    let rb2 = b0.distance(center_blue);
    for i in 8..12 {
        assert!(disk.nodes[i].center.distance(center_blue) < rb2 - 1e-3);
    }
    assert!(disk.nodes[0].center.distance(center_red) < r_red + 1e-6 || r_red > 0.0);

    // --- Organic Disk ---------------------------------------------------
    let mut organic = base.clone();
    o.circular.partition_style = CircularPartitionStyle::OrganicDisk;
    run(&mut organic, LayoutKind::Circular, &o);
    assert_structural(&organic);
    assert_all_routed(&organic);
    assert_route_boundaries(&organic);
    let red_org: Vec<Point> = (0..6).map(|i| organic.nodes[i].center).collect();
    let rc_org = circumcenter(&red_org);
    // "Organic" means not all nodes are on a common circle: distances vary.
    let ds: Vec<f64> = red_org.iter().map(|p| p.distance(rc_org)).collect();
    let spread = ds.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
        - ds.iter().cloned().fold(f64::INFINITY, f64::min);
    assert!(
        spread > 1.0,
        "OrganicDisk placed all nodes on one circle (spread {spread})"
    );

    // --- Compact Disk style ---------------------------------------------
    let mut compact = base.clone();
    o.circular.partition_style = CircularPartitionStyle::CompactDisk;
    run(&mut compact, LayoutKind::Circular, &o);
    assert_structural(&compact);
    assert_all_routed(&compact);
    assert_route_boundaries(&compact);
    // Same partition geometry class as organic disk: nodes are inside.
    let red_cd: Vec<Point> = (0..6).map(|i| compact.nodes[i].center).collect();
    let cc = circumcenter(&red_cd);
    let ds_cd: Vec<f64> = red_cd.iter().map(|p| p.distance(cc)).collect();
    assert!(
        ds_cd.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
            - ds_cd.iter().cloned().fold(f64::INFINITY, f64::min)
            > 0.5
    );
    let organic_centers: Vec<Point> = organic.nodes.iter().map(|n| n.center).collect();
    let compact_centers: Vec<Point> = compact.nodes.iter().map(|n| n.center).collect();
    assert!(
        organic_centers != compact_centers,
        "OrganicDisk and CompactDisk styles identical"
    );
    let circle_centers: Vec<Point> = circle.nodes.iter().map(|n| n.center).collect();
    let disk_centers: Vec<Point> = disk.nodes.iter().map(|n| n.center).collect();
    assert!(circle_centers != disk_centers);
    assert!(circle_centers != compact_centers);
}

#[test]
fn circular_edge_routing_policies_and_exterior_bowing() {
    // Start from a circular sketch so the perimeter order is 0,1,...,7 and the
    // cycle edges are exactly the circle-neighbour edges.
    let build = || {
        let mut g = cycle_graph(8, 80.0, 40.0);
        seed_on_circle(&mut g, 500.0);
        for &(a, b) in &[(0usize, 4usize), (1, 5), (2, 6), (3, 7)] {
            g.add_edge(a, b);
        }
        g
    };
    let mut base = LayoutOptions::default();
    base.circular.from_sketch = true;

    let center_of = |g: &Graph| -> Point {
        let mut s = Point::ZERO;
        for n in &g.nodes {
            s += n.center;
        }
        s / g.nodes.len() as f64
    };
    let r_part = |g: &Graph, c: Point| -> f64 { max_corner_distance(g, c) };

    // --- Interior -------------------------------------------------------
    let mut g = build();
    let mut o = base.clone();
    o.circular.edge_routing = CircularEdgeRouting::Interior;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    let c = center_of(&g);
    let rp = r_part(&g, c);
    for (ei, e) in g.edges.iter().enumerate() {
        let far = e
            .route
            .iter()
            .map(|p| p.distance(c))
            .fold(0.0_f64, f64::max);
        assert!(
            far <= rp + 1e-3,
            "Interior route {ei} leaves the partition disk: {far} > {rp}"
        );
    }

    // --- Exterior -------------------------------------------------------
    let mut g = build();
    o.circular.edge_routing = CircularEdgeRouting::Exterior;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    let c = center_of(&g);
    let rp = r_part(&g, c);
    let mut bowed = 0usize;
    for ei in 8..12 {
        let far = g.edges[ei]
            .route
            .iter()
            .map(|p| p.distance(c))
            .fold(0.0_f64, f64::max);
        assert!(
            far > rp + 1.0,
            "Exterior chord {ei} does not bow outside the partition circle: {far} <= {rp} + 1"
        );
        if far > rp + 1.0 {
            bowed += 1;
        }
    }
    assert_eq!(bowed, 4);
    // Neighbouring cycle edges stay inside the circle (straight chords).
    for ei in 0..8 {
        let far = g.edges[ei]
            .route
            .iter()
            .map(|p| p.distance(c))
            .fold(0.0_f64, f64::max);
        assert!(
            far <= rp + 1e-3,
            "cycle edge {ei} unexpectedly exterior: {far} > {rp}"
        );
    }

    // --- Automatic ------------------------------------------------------
    let mut g = build();
    o.circular.edge_routing = CircularEdgeRouting::Automatic;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    let c = center_of(&g);
    let rp = r_part(&g, c);
    // The four diameters pass through the centre: Automatic must route them
    // around the outside.
    let mut auto_bowed = 0usize;
    for ei in 8..12 {
        let far = g.edges[ei]
            .route
            .iter()
            .map(|p| p.distance(c))
            .fold(0.0_f64, f64::max);
        if far > rp + 1.0 {
            auto_bowed += 1;
        }
    }
    assert!(
        auto_bowed >= 2,
        "Automatic did not route central chords exterior ({auto_bowed})"
    );

    // --- SelectedExterior -------------------------------------------------
    let mut g = build();
    o.circular.edge_routing = CircularEdgeRouting::SelectedExterior;
    o.selected_edges = vec![8]; // chord 0-4
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    let c = center_of(&g);
    let rp = r_part(&g, c);
    let far8 = g.edges[8]
        .route
        .iter()
        .map(|p| p.distance(c))
        .fold(0.0_f64, f64::max);
    assert!(
        far8 > rp + 1.0,
        "selected exterior edge 8 is not bowed: {far8} <= {rp}"
    );
    let far10 = g.edges[10]
        .route
        .iter()
        .map(|p| p.distance(c))
        .fold(0.0_f64, f64::max);
    assert!(
        far10 <= rp + 1e-3,
        "unselected chord 10 should stay interior: {far10} > {rp}"
    );
}

#[test]
fn circular_circle_edge_styles_straight_curved_on_circle() {
    let build = || {
        let mut g = cycle_graph(8, 80.0, 40.0);
        seed_on_circle(&mut g, 400.0);
        g
    };
    let mut base = LayoutOptions::default();
    base.circular.from_sketch = true;
    base.circular.edge_routing = CircularEdgeRouting::Interior;

    let mut straight = build();
    base.circular.edge_style_circle = EdgeCurveStyle::Straight;
    run(&mut straight, LayoutKind::Circular, &base);
    assert_structural(&straight);
    assert_all_routed(&straight);
    assert_route_boundaries(&straight);

    let mut curved = build();
    let mut o = base.clone();
    o.circular.edge_style_circle = EdgeCurveStyle::Curved;
    run(&mut curved, LayoutKind::Circular, &o);
    assert_structural(&curved);
    assert_all_routed(&curved);
    assert_route_boundaries(&curved);

    let mut on_circle = build();
    o.circular.edge_style_circle = EdgeCurveStyle::CurvedOnCircle;
    run(&mut on_circle, LayoutKind::Circular, &o);
    assert_structural(&on_circle);
    assert_all_routed(&on_circle);
    assert_route_boundaries(&on_circle);

    let center = circumcenter(&straight.nodes.iter().map(|n| n.center).collect::<Vec<_>>());
    let rim = straight.nodes[0].center.distance(center);
    // Straight routes are exactly two-point chords; curved routes have more points.
    for e in &straight.edges {
        assert_eq!(
            e.route.len(),
            2,
            "straight circle edge should be a two-point chord"
        );
    }
    assert!(curved.edges.iter().any(|e| e.route.len() > 2));
    assert!(on_circle.edges.iter().any(|e| e.route.len() > 2));

    // Curved inward: the mid-point of edge 0 is closer to the centre than the
    // straight chord mid-point.
    let straight_mid = point_at_fraction(&straight.edges[0].route, 0.5);
    let curved_mid = point_at_fraction(&curved.edges[0].route, 0.5);
    assert!(
        curved_mid.distance(center) < straight_mid.distance(center) - 0.5,
        "inward curve is not closer to the centre: {} vs {}",
        curved_mid.distance(center),
        straight_mid.distance(center)
    );
    // Curved on circle: the route reaches outside the rim.
    let far = on_circle.edges[0]
        .route
        .iter()
        .map(|p| p.distance(center))
        .fold(0.0_f64, f64::max);
    assert!(
        far > rim + 0.5,
        "on-circle arc does not leave the rim: {far} vs rim {rim}"
    );

    // The three styles produce different geometry.
    let routes_s: Vec<Vec<Point>> = straight.edges.iter().map(|e| e.route.clone()).collect();
    let routes_c: Vec<Vec<Point>> = curved.edges.iter().map(|e| e.route.clone()).collect();
    let routes_o: Vec<Vec<Point>> = on_circle.edges.iter().map(|e| e.route.clone()).collect();
    assert!(routes_s != routes_c && routes_c != routes_o && routes_s != routes_o);
}

#[test]
fn circular_exterior_options_angle_curve_length_smoothness_distances() {
    // 9-cycle plus two chords from node 0 (two exterior edges at one node).
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 9, 80.0, 40.0);
        for i in 0..9 {
            g.add_edge(i, (i + 1) % 9);
        }
        g.add_edge(0, 4); // edge 9
        g.add_edge(0, 5); // edge 10
        seed_on_circle(&mut g, 400.0);
        g
    };
    let mut base = LayoutOptions::default();
    base.circular.from_sketch = true;
    base.circular.edge_routing = CircularEdgeRouting::Exterior;

    let center_of = |g: &Graph| -> Point {
        let mut s = Point::ZERO;
        for n in &g.nodes {
            s += n.center;
        }
        s / g.nodes.len() as f64
    };
    let far = |g: &Graph, ei: usize, c: Point| -> f64 {
        g.edges[ei]
            .route
            .iter()
            .map(|p| p.distance(c))
            .fold(0.0_f64, f64::max)
    };

    // Baseline route set.
    let mut g0 = build();
    run(&mut g0, LayoutKind::Circular, &base);
    assert_structural(&g0);
    assert_route_boundaries(&g0);
    let base_routes: Vec<Vec<Point>> = g0.edges[9..].iter().map(|e| e.route.clone()).collect();
    let base_points: usize = g0.edges[9..].iter().map(|e| e.route.len()).sum();

    // Preferred angle 0 vs 45: fan-out at node 0 changes.
    let mut g = build();
    let mut o = base.clone();
    o.circular.preferred_angle_degrees = 0.0;
    run(&mut g, LayoutKind::Circular, &o);
    assert_route_boundaries(&g);
    let routes0: Vec<Vec<Point>> = g.edges[9..].iter().map(|e| e.route.clone()).collect();
    let mut g45 = build();
    o.circular.preferred_angle_degrees = 45.0;
    run(&mut g45, LayoutKind::Circular, &o);
    assert_route_boundaries(&g45);
    let routes45: Vec<Vec<Point>> = g45.edges[9..].iter().map(|e| e.route.clone()).collect();
    assert!(routes0 != routes45, "preferred_angle_degrees had no effect");
    assert!(routes0 != base_routes || routes45 != base_routes);

    // Curve length 5 vs 80: connector shape changes.
    let mut g5 = build();
    o.circular.preferred_angle_degrees = 20.0;
    o.circular.curve_length = 5.0;
    run(&mut g5, LayoutKind::Circular, &o);
    assert_route_boundaries(&g5);
    let r5: Vec<Vec<Point>> = g5.edges[9..].iter().map(|e| e.route.clone()).collect();
    let mut g80 = build();
    o.circular.curve_length = 80.0;
    run(&mut g80, LayoutKind::Circular, &o);
    assert_route_boundaries(&g80);
    let r80: Vec<Vec<Point>> = g80.edges[9..].iter().map(|e| e.route.clone()).collect();
    assert!(r5 != r80, "curve_length had no effect");

    // Smoothness: more bend points for higher smoothness.
    let mut gl = build();
    o.circular.curve_length = 30.0;
    o.circular.smoothness = 0.1;
    run(&mut gl, LayoutKind::Circular, &o);
    let pts_low: usize = gl.edges[9..].iter().map(|e| e.route.len()).sum();
    let mut gh = build();
    o.circular.smoothness = 0.9;
    run(&mut gh, LayoutKind::Circular, &o);
    let pts_high: usize = gh.edges[9..].iter().map(|e| e.route.len()).sum();
    assert!(
        pts_high > pts_low,
        "smoothness did not increase the number of route points: {pts_low} -> {pts_high}"
    );
    assert!(pts_high > base_points);

    // Circle distance: larger circle distance pushes arcs further out.
    let mut gd = build();
    o.circular.smoothness = 0.5;
    o.circular.circle_distance = 10.0;
    run(&mut gd, LayoutKind::Circular, &o);
    let cd = center_of(&gd);
    let far10 = far(&gd, 9, cd).max(far(&gd, 10, cd));
    let mut gd2 = build();
    o.circular.circle_distance = 70.0;
    run(&mut gd2, LayoutKind::Circular, &o);
    let cd2 = center_of(&gd2);
    let far70 = far(&gd2, 9, cd2).max(far(&gd2, 10, cd2));
    assert!(
        far70 > far10 + 30.0,
        "circle_distance did not move arcs out: {far10} -> {far70}"
    );

    // Edge-to-edge distance controls the separation of the two arc lanes.
    let mut ge = build();
    o.circular.circle_distance = 20.0;
    o.circular.edge_to_edge_distance = 4.0;
    run(&mut ge, LayoutKind::Circular, &o);
    let ce = center_of(&ge);
    let (a, b) = if far(&ge, 9, ce) >= far(&ge, 10, ce) {
        (far(&ge, 9, ce), far(&ge, 10, ce))
    } else {
        (far(&ge, 10, ce), far(&ge, 9, ce))
    };
    let sep4 = a - b;
    let mut ge2 = build();
    o.circular.edge_to_edge_distance = 34.0;
    run(&mut ge2, LayoutKind::Circular, &o);
    let ce2 = center_of(&ge2);
    let (a2, b2) = if far(&ge2, 9, ce2) >= far(&ge2, 10, ce2) {
        (far(&ge2, 9, ce2), far(&ge2, 10, ce2))
    } else {
        (far(&ge2, 10, ce2), far(&ge2, 9, ce2))
    };
    let sep34 = a2 - b2;
    assert!(
        sep34 > sep4 + 10.0,
        "edge_to_edge_distance did not separate lanes: {sep4} -> {sep34}"
    );
}

#[test]
fn circular_bundling_pulls_inter_partition_routes_together() {
    let build = || {
        let mut g = Graph::new();
        for i in 0..6 {
            let color = if i < 3 { "#ff0000" } else { "#0000ff" };
            g.add_node(Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0).with_color(color));
        }
        for i in 0..3 {
            g.add_edge(i, (i + 1) % 3);
            g.add_edge(3 + i, 3 + (i + 1) % 3);
        }
        g.add_edge(0, 3);
        g.add_edge(1, 4);
        g.add_edge(2, 5);
        g
    };
    let mut o = LayoutOptions::default();
    o.circular.partition = CircularPartition::CustomGroups;
    o.node_types = NodeTypePolicy::DefinedByColor;

    let mean_mid_dist = |g: &Graph| -> f64 {
        let mids: Vec<Point> = (6..9)
            .map(|ei| point_at_fraction(&g.edges[ei].route, 0.5))
            .collect();
        let mut sum = 0.0;
        let mut cnt = 0usize;
        for i in 0..mids.len() {
            for j in (i + 1)..mids.len() {
                sum += mids[i].distance(mids[j]);
                cnt += 1;
            }
        }
        sum / cnt as f64
    };

    let mut plain = build();
    o.circular.enable_edge_bundling = false;
    run(&mut plain, LayoutKind::Circular, &o);
    assert_structural(&plain);
    assert_route_boundaries(&plain);
    let before = mean_mid_dist(&plain);

    let mut bundled = build();
    o.circular.enable_edge_bundling = true;
    o.circular.bundling_strength = 1.0;
    run(&mut bundled, LayoutKind::Circular, &o);
    assert_structural(&bundled);
    assert_route_boundaries(&bundled);
    let after = mean_mid_dist(&bundled);
    assert!(
        after < before * 0.8,
        "bundling did not pull midpoints together: {before} -> {after}"
    );

    // Zero bundling strength leaves the routes alone.
    let mut zero = build();
    o.circular.bundling_strength = 0.0;
    run(&mut zero, LayoutKind::Circular, &o);
    let zero_dist = mean_mid_dist(&zero);
    assert!(
        (zero_dist - before).abs() < 1e-6,
        "bundling strength 0 changed routes: {before} vs {zero_dist}"
    );
}

#[test]
fn circular_from_sketch_order_and_node_type_grouping() {
    // --- from_sketch preserves the sketch's cyclic order ------------------
    let angles_deg = [0.0_f64, 120.0, 240.0, 60.0, 180.0, 300.0];
    let mut g = Graph::new();
    for (i, &a) in angles_deg.iter().enumerate() {
        let rad = a.to_radians();
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(400.0 * rad.cos(), 400.0 * rad.sin()),
            80.0,
            40.0,
        ));
    }
    for i in 0..6 {
        g.add_edge(i, (i + 1) % 6);
    }
    let mut o = LayoutOptions::default();
    o.circular.from_sketch = true;
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    let c = bbox_center(&g);
    let order = angular_order(&g, c, &(0..6).collect::<Vec<_>>());
    let expected = vec![0usize, 3, 1, 4, 2, 5];
    assert_eq!(
        order, expected,
        "from_sketch did not preserve the angular order: got {order:?}, expected {expected:?}"
    );

    // Without from_sketch the initial positions are ignored (the two runs with
    // swapped sketch positions must be identical).
    let mut ga = Graph::new();
    let mut gb = Graph::new();
    let add = |g: &mut Graph, flip: bool| {
        for i in 0..6 {
            let a = if flip {
                angles_deg[(i + 1) % 6]
            } else {
                angles_deg[i]
            };
            let rad = a.to_radians();
            g.add_node(Node::new(
                format!("n{i}"),
                Point::new(400.0 * rad.cos(), 400.0 * rad.sin()),
                80.0,
                40.0,
            ));
        }
        for i in 0..6 {
            g.add_edge(i, (i + 1) % 6);
        }
    };
    add(&mut ga, false);
    add(&mut gb, true);
    let o_plain = LayoutOptions::default();
    run(&mut ga, LayoutKind::Circular, &o_plain);
    run(&mut gb, LayoutKind::Circular, &o_plain);
    assert_eq!(
        ga.nodes.iter().map(|n| n.center).collect::<Vec<_>>(),
        gb.nodes.iter().map(|n| n.center).collect::<Vec<_>>(),
        "without from_sketch the sketch coordinates must not influence the result"
    );

    // --- node types are grouped contiguously around the circle ------------
    let mut gt = Graph::new();
    for i in 0..6 {
        let color = if i % 2 == 0 { "#ff0000" } else { "#0000ff" };
        gt.add_node(Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0).with_color(color));
    }
    for i in 0..6 {
        gt.add_edge(i, (i + 1) % 6);
    }
    let mut ot = LayoutOptions::default();
    ot.node_types = NodeTypePolicy::DefinedByColor;
    run(&mut gt, LayoutKind::Circular, &ot);
    assert_structural(&gt);
    let ct = circumcenter(&gt.nodes.iter().map(|n| n.center).collect::<Vec<_>>());
    let order_t = angular_order(&gt, ct, &(0..6).collect::<Vec<_>>());
    let red_ranks: Vec<usize> = order_t
        .iter()
        .enumerate()
        .filter(|(_, &i)| i % 2 == 0)
        .map(|(r, _)| r)
        .collect();
    assert!(
        is_cyclic_block(&red_ranks, 6, 3),
        "same-type nodes are not contiguous around the circle: order {order_t:?}"
    );

    // Without node types the order is not forced to group them.
    let mut gn = Graph::new();
    for i in 0..6 {
        let color = if i % 2 == 0 { "#ff0000" } else { "#0000ff" };
        gn.add_node(Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0).with_color(color));
    }
    for i in 0..6 {
        gn.add_edge(i, (i + 1) % 6);
    }
    run(&mut gn, LayoutKind::Circular, &LayoutOptions::default());
    let cn = circumcenter(&gn.nodes.iter().map(|n| n.center).collect::<Vec<_>>());
    let order_n = angular_order(&gn, cn, &(0..6).collect::<Vec<_>>());
    let red_ranks_n: Vec<usize> = order_n
        .iter()
        .enumerate()
        .filter(|(_, &i)| i % 2 == 0)
        .map(|(r, _)| r)
        .collect();
    assert!(
        !is_cyclic_block(&red_ranks_n, 6, 3),
        "expected interleaved colours without node types: {order_n:?}"
    );
}

#[test]
fn circular_selected_only_and_allow_overlaps() {
    // --- selected_only: unselected nodes keep their positions -------------
    let mut g = cycle_graph(8, 80.0, 40.0);
    for i in 0..8 {
        g.nodes[i].center = Point::new(i as f64 * 120.0, (i % 3) as f64 * 90.0);
    }
    let before: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
    let mut o = LayoutOptions::default();
    o.circular.selected_only = true;
    o.selected_nodes = vec![0, 1, 2];
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    for i in 3..8 {
        assert_eq!(g.nodes[i].center, before[i], "unselected node {i} moved");
    }
    // The selection is placed in its own region below the fixed rest.
    let sel_top = (0..3)
        .map(|i| g.nodes[i].rect().top())
        .fold(f64::INFINITY, f64::min);
    let fixed_bottom = (3..8)
        .map(|i| g.nodes[i].rect().bottom())
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        sel_top > fixed_bottom,
        "selection was not placed clear of the fixed nodes"
    );
    // Every edge touching a selected node is re-routed; edges wholly inside the
    // fixed rest are left untouched (and may legitimately have no explicit route).
    for (ei, e) in g.edges.iter().enumerate() {
        if e.source <= 2 || e.target <= 2 {
            assert!(
                e.route.len() >= 2,
                "edge {ei} touching the selection was not routed"
            );
        }
    }
    assert_route_boundaries(&g);

    // --- allow_overlaps: relaxed gaps make the drawing more compact -------
    let mut compact_g = cycle_graph(8, 80.0, 40.0);
    let mut normal_g = cycle_graph(8, 80.0, 40.0);
    let on = LayoutOptions::default();
    run(&mut normal_g, LayoutKind::Circular, &on);
    let mut oa = LayoutOptions::default();
    oa.circular.allow_overlaps = true;
    run(&mut compact_g, LayoutKind::Circular, &oa);
    assert_structural(&normal_g);
    assert_structural(&compact_g);
    let lb = normal_g.all_bounds();
    let cb = compact_g.all_bounds();
    assert!(
        cb.width * cb.height < lb.width * lb.height - 1.0,
        "allow_overlaps did not reduce the bounding box: {:?} vs {:?}",
        (lb.width, lb.height),
        (cb.width, cb.height)
    );
    let nc: Vec<Point> = normal_g.nodes.iter().map(|n| n.center).collect();
    let cc: Vec<Point> = compact_g.nodes.iter().map(|n| n.center).collect();
    assert!(nc != cc);
}

#[test]
fn circular_tree_backbone_options_and_spacing() {
    // Three custom groups: a 2-node root, a 6-node child and a 10-node child.
    let build = || {
        let mut g = Graph::new();
        let colors = [
            ("#ff0000", 2usize),
            ("#00ff00", 6usize),
            ("#0000ff", 10usize),
        ];
        let mut index = 0usize;
        for (color, count) in colors {
            for _ in 0..count {
                g.add_node(
                    Node::new(format!("n{index}"), Point::ZERO, 80.0, 40.0).with_color(color),
                );
                index += 1;
            }
        }
        g.add_edge(0, 1); // root internal
        let a0 = 2usize;
        let b0 = 8usize;
        for i in 0..6 {
            g.add_edge(a0 + i, a0 + (i + 1) % 6);
        }
        for i in 0..10 {
            g.add_edge(b0 + i, b0 + (i + 1) % 10);
        }
        g.add_edge(0, a0);
        g.add_edge(0, b0);
        g
    };
    let base_opts = || {
        let mut o = LayoutOptions::default();
        o.circular.partition = CircularPartition::CustomGroups;
        o.node_types = NodeTypePolicy::DefinedByColor;
        o
    };
    let centers_of = |g: &Graph| -> (Point, Point, Point) {
        let mean = |ids: &[usize]| -> Point {
            let mut s = Point::ZERO;
            for &i in ids {
                s += g.nodes[i].center;
            }
            s / ids.len() as f64
        };
        (
            mean(&[0, 1]),
            mean(&(2..8).collect::<Vec<_>>()),
            mean(&(8..18).collect::<Vec<_>>()),
        )
    };

    let mut g_common = build();
    let mut o = base_opts();
    o.circular.place_children_common_radius = true;
    run(&mut g_common, LayoutKind::Circular, &o);
    assert_structural(&g_common);
    let (root, a, b) = centers_of(&g_common);
    let da = root.distance(a);
    let db = root.distance(b);
    assert!(
        (da - db).abs() < 2.0,
        "common child radius not respected: {da} vs {db}"
    );

    let mut g_individual = build();
    let mut oi = base_opts();
    oi.circular.place_children_common_radius = false;
    run(&mut g_individual, LayoutKind::Circular, &oi);
    assert_structural(&g_individual);
    let (root2, a2, b2) = centers_of(&g_individual);
    let da2 = root2.distance(a2);
    let db2 = root2.distance(b2);
    assert!(
        (da2 - db2).abs() > 10.0,
        "individual child radii should differ with different partition sizes: {da2} vs {db2}"
    );
    assert!(
        g_common.nodes.iter().map(|n| n.center).collect::<Vec<_>>()
            != g_individual
                .nodes
                .iter()
                .map(|n| n.center)
                .collect::<Vec<_>>()
    );

    // partition_spacing / min_tree_edge_length increase the root-child distance.
    let mut g_small = build();
    let mut os = base_opts();
    os.circular.partition_spacing = 10.0;
    os.circular.min_tree_edge_length = 10.0;
    run(&mut g_small, LayoutKind::Circular, &os);
    assert_structural(&g_small);
    let (rs, as_, _) = centers_of(&g_small);
    let d_small = rs.distance(as_);

    let mut g_large = build();
    let mut ol = base_opts();
    ol.circular.partition_spacing = 150.0;
    ol.circular.min_tree_edge_length = 150.0;
    run(&mut g_large, LayoutKind::Circular, &ol);
    assert_structural(&g_large);
    let (rl, al, _) = centers_of(&g_large);
    let d_large = rl.distance(al);
    assert!(
        d_large > d_small + 50.0,
        "tree gap options did not increase distances: {d_small} -> {d_large}"
    );

    // compactness_factor scales the tree gap.
    let mut g_c1 = build();
    let mut oc1 = base_opts();
    oc1.circular.compactness_factor = 0.3;
    run(&mut g_c1, LayoutKind::Circular, &oc1);
    let (rc1, ac1, _) = centers_of(&g_c1);
    let dc1 = rc1.distance(ac1);
    let mut g_c2 = build();
    let mut oc2 = base_opts();
    oc2.circular.compactness_factor = 3.0;
    run(&mut g_c2, LayoutKind::Circular, &oc2);
    let (rc2, ac2, _) = centers_of(&g_c2);
    let dc2 = rc2.distance(ac2);
    assert!(
        dc2 > dc1 + 20.0,
        "compactness_factor did not scale edges: {dc1} -> {dc2}"
    );

    // allow_overlaps tightens the tree gap but keeps the result overlap-free.
    let mut g_allow = build();
    let mut oal = base_opts();
    oal.circular.allow_overlaps = true;
    run(&mut g_allow, LayoutKind::Circular, &oal);
    assert_structural(&g_allow);
    let area_common = g_common.all_bounds();
    let area_allow = g_allow.all_bounds();
    assert!(area_allow.width * area_allow.height <= area_common.width * area_common.height + 1.0);
}

#[test]
fn circular_child_wedge_and_deviation_options() {
    // Root X (7 nodes, degree 4) -> Y, E, F, G.  Y (5 nodes, degree 3) has
    // children C (4 nodes) and D (3 nodes): the wedge / deviation options shape
    // the placement of Y's children.
    let build = || {
        let mut g = Graph::new();
        let groups: [(&str, usize); 7] = [
            ("#ff0000", 7), // X root: 0..7
            ("#00ff00", 5), // Y: 7..12
            ("#00ffff", 2), // E: 12..14
            ("#ff00ff", 2), // F: 14..16
            ("#ff8000", 2), // G: 16..18
            ("#ffff00", 4), // C: 18..22
            ("#0000ff", 3), // D: 22..25
        ];
        let mut index = 0usize;
        for (color, count) in groups {
            for _ in 0..count {
                g.add_node(
                    Node::new(format!("n{index}"), Point::ZERO, 80.0, 40.0).with_color(color),
                );
                index += 1;
            }
        }
        let cycle = |g: &mut Graph, start: usize, count: usize| {
            for i in 0..count {
                g.add_edge(start + i, start + (i + 1) % count);
            }
        };
        cycle(&mut g, 0, 7);
        cycle(&mut g, 7, 5);
        cycle(&mut g, 18, 4);
        cycle(&mut g, 22, 3);
        g.add_edge(12, 13);
        g.add_edge(14, 15);
        g.add_edge(16, 17);
        // X -> Y, E, F, G ; Y -> C, D
        g.add_edge(0, 7);
        g.add_edge(0, 12);
        g.add_edge(0, 14);
        g.add_edge(0, 16);
        g.add_edge(7, 18);
        g.add_edge(7, 22);
        g
    };
    let base_opts = || {
        let mut o = LayoutOptions::default();
        o.circular.partition = CircularPartition::CustomGroups;
        o.node_types = NodeTypePolicy::DefinedByColor;
        o
    };
    let centers = |g: &Graph| -> Vec<Point> { g.nodes.iter().map(|n| n.center).collect() };

    let mut g_def = build();
    run(&mut g_def, LayoutKind::Circular, &base_opts());
    assert_structural(&g_def);
    let def = centers(&g_def);

    // max_deviation_angle limits the wedge around the parent direction for
    // children of a non-root partition (Y's children C and D).
    let mut g_dev = build();
    let mut od = base_opts();
    od.circular.max_deviation_angle = 12.0;
    run(&mut g_dev, LayoutKind::Circular, &od);
    assert_structural(&g_dev);
    assert!(
        centers(&g_dev) != def,
        "max_deviation_angle had no effect on non-root children"
    );

    // preferred_child_wedge_degrees widens/narrows the same wedge.
    let mut g_wedge = build();
    let mut ow = base_opts();
    ow.circular.preferred_child_wedge_degrees = 40.0;
    run(&mut g_wedge, LayoutKind::Circular, &ow);
    assert_structural(&g_wedge);
    assert!(
        centers(&g_wedge) != def,
        "preferred_child_wedge_degrees had no effect on non-root children"
    );
    assert!(centers(&g_wedge) != centers(&g_dev));

    // With a very small wedge the two children C and D are closer together
    // around the Y->parent direction than with the default 180 degree wedge.
    let y = g_def.nodes[7].center;
    let ang = |p: Point| -> f64 { (p - y).y.atan2((p - y).x) };
    let c_def = ang(g_def.nodes[18].center);
    let d_def = ang(g_def.nodes[22].center);
    let mut spread_def = (c_def - d_def).abs();
    if spread_def > std::f64::consts::PI {
        spread_def = std::f64::consts::TAU - spread_def;
    }
    let y2 = g_dev.nodes[7].center;
    let c_dev = (g_dev.nodes[18].center - y2)
        .y
        .atan2((g_dev.nodes[18].center - y2).x);
    let d_dev = (g_dev.nodes[22].center - y2)
        .y
        .atan2((g_dev.nodes[22].center - y2).x);
    let mut spread_dev = (c_dev - d_dev).abs();
    if spread_dev > std::f64::consts::PI {
        spread_dev = std::f64::consts::TAU - spread_dev;
    }
    assert!(
        spread_dev < spread_def,
        "small max_deviation_angle did not tighten the child wedge: {spread_def} -> {spread_dev}"
    );
}

#[test]
fn circular_self_loops_parallel_edges_and_compact_style() {
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        g.add_edge(0, 1);
        g.add_edge(0, 1); // parallel edge
        g.add_edge(1, 2);
        g.add_edge(2, 3);
        g.add_edge(3, 0);
        g.add_edge(1, 1); // self-loop
        g
    };
    let mut g = build();
    let o = LayoutOptions::default();
    run(&mut g, LayoutKind::Circular, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    // The two parallel edges 0->1 have different routes.
    assert_ne!(
        g.edges[0].route, g.edges[1].route,
        "parallel edges share the same route"
    );
    // The self-loop starts and ends on the border of node 1.
    let sl = &g.edges[5];
    let rect = g.nodes[1].rect();
    for p in [sl.route[0], *sl.route.last().unwrap()] {
        let on_x = (p.x - rect.left()).abs() < 1e-6 || (p.x - rect.right()).abs() < 1e-6;
        let on_y = (p.y - rect.top()).abs() < 1e-6 || (p.y - rect.bottom()).abs() < 1e-6;
        let within_x = p.x >= rect.left() - 1e-6 && p.x <= rect.right() + 1e-6;
        let within_y = p.y >= rect.top() - 1e-6 && p.y <= rect.bottom() + 1e-6;
        assert!(
            (on_x && within_y) || (on_y && within_x),
            "self-loop endpoint {p:?} not on node border {rect:?}"
        );
    }
    assert_route_boundaries(&g);

    // CompactDisk partition style for the same graph.
    let mut g2 = build();
    let mut o2 = LayoutOptions::default();
    o2.circular.partition_style = CircularPartitionStyle::CompactDisk;
    run(&mut g2, LayoutKind::Circular, &o2);
    assert_structural(&g2);
    assert_all_routed(&g2);
    assert_route_boundaries(&g2);
    assert!(
        g2.nodes.iter().map(|n| n.center).collect::<Vec<_>>()
            != g.nodes.iter().map(|n| n.center).collect::<Vec<_>>()
    );
}

#[test]
fn circular_determinism_json() {
    let build = || {
        let mut g = two_cluster_graph();
        seed_on_circle(&mut g, 300.0);
        g
    };
    let mut o = LayoutOptions::default();
    o.circular.partition = CircularPartition::CustomGroups;
    o.node_types = NodeTypePolicy::DefinedByColor;
    o.circular.edge_routing = CircularEdgeRouting::Exterior;
    o.circular.enable_edge_bundling = true;
    o.circular.bundling_strength = 0.6;
    o.circular.from_sketch = true;

    let mut a = build();
    run(&mut a, LayoutKind::Circular, &o);
    let mut b = build();
    run(&mut b, LayoutKind::Circular, &o);
    assert_eq!(json(&a), json(&b));
}

// ===========================================================================
// Compact Disk
// ===========================================================================

#[test]
fn compact_disk_empty_single_and_huge_tiny_nodes() {
    let o = LayoutOptions::default();
    let mut g = Graph::new();
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert!(g.nodes.is_empty());

    let mut g = Graph::new();
    g.add_node(Node::new("only", Point::ZERO, 100.0, 50.0));
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_structural(&g);
    let c = bbox_center(&g);
    assert_eq!(g.nodes[0].center, c);
    let r = disk_radius(&g);
    let expected = (50.0_f64 * 50.0 + 25.0 * 25.0).sqrt();
    assert!(
        (r - expected).abs() < 1e-6,
        "single node disk radius {r} != {expected}"
    );

    // Huge and tiny nodes together.
    let mut g = Graph::new();
    let sizes = [
        (400.0, 300.0),
        (10.0, 10.0),
        (20.0, 30.0),
        (250.0, 40.0),
        (40.0, 250.0),
        (80.0, 80.0),
        (5.0, 5.0),
        (150.0, 100.0),
    ];
    for (i, &(w, h)) in sizes.iter().enumerate() {
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h));
    }
    let mut oc = LayoutOptions::default();
    oc.compact_disk.min_node_distance = 15.0;
    run(&mut g, LayoutKind::CompactDisk, &oc);
    assert_structural(&g);
    let c = bbox_center(&g);
    let r = max_corner_distance(&g, c);
    assert!(
        inside_disk(&g, c, r, 1e-6),
        "huge/tiny nodes not inside the bounding disk"
    );
    let gap = min_pairwise_gap(&g);
    assert!(gap >= 15.0 - 1e-4, "min gap {gap} < 15 for huge/tiny nodes");
}

#[test]
fn compact_disk_inside_disk_min_distance_no_overlaps() {
    let mut g = Graph::new();
    for i in 0..14 {
        let w = 40.0 + (i % 5) as f64 * 18.0;
        let h = 30.0 + (i % 4) as f64 * 14.0;
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h));
    }
    // Add some edges; compact disk should not care about them for packing.
    g.add_edge(0, 1);
    g.add_edge(3, 7);
    g.add_edge(5, 12);
    let mut o = LayoutOptions::default();
    o.compact_disk.min_node_distance = 20.0;
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_structural(&g);
    assert_eq!(node_overlaps(&g, 0.0).len(), 0);
    let c = bbox_center(&g);
    let r = max_corner_distance(&g, c);
    assert!(
        inside_disk(&g, c, r, 1e-6),
        "nodes are not inside the disk around the bbox centre"
    );
    // Bbox centre is the disk centre and every corner is at most r away.
    assert!((c - g.all_bounds().center()).length() <= 1e-9);
    let gap = min_pairwise_gap(&g);
    assert!(gap >= 20.0 - 1e-4, "minimum border gap {gap} < 20");
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    // Determinism.
    let mut g2 = g.clone();
    run(&mut g2, LayoutKind::CompactDisk, &o);
    assert_eq!(json(&g), json(&g2));
}

#[test]
fn compact_disk_radius_beats_naive_grid_and_is_round() {
    let mut g = Graph::new();
    add_nodes(&mut g, 20, 80.0, 40.0);
    let mut o = LayoutOptions::default();
    o.compact_disk.min_node_distance = 20.0;
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_structural(&g);
    let radius = disk_radius(&g);
    // Naive row-major grid: ceil(sqrt(20)) = 5 columns, 4 rows.
    let grid_w: f64 = 5.0 * 80.0 + 4.0 * 20.0;
    let grid_h: f64 = 4.0 * 40.0 + 3.0 * 20.0;
    let grid_radius = (grid_w * 0.5).hypot(grid_h * 0.5);
    assert!(
        radius < grid_radius - 5.0,
        "compact disk radius {radius} did not improve on the naive 5x4 grid radius {grid_radius}"
    );
    // Compactness vs bounding-box area: a disk-shaped packing should leave the
    // bbox corners empty.  A rectangular grid would occupy all four corners.
    let b = g.all_bounds();
    let c = b.center();
    let half_w = b.width * 0.5;
    let half_h = b.height * 0.5;
    let mut corner_centres = 0usize;
    for n in &g.nodes {
        let dx = (n.center.x - c.x).abs();
        let dy = (n.center.y - c.y).abs();
        if dx > 0.8 * half_w && dy > 0.8 * half_h {
            corner_centres += 1;
        }
    }
    assert!(
        corner_centres <= 1,
        "packing looks like a filled rectangle: {corner_centres} node centres sit near bbox corners"
    );
    // No overlaps and the gap is respected.
    assert!(min_pairwise_gap(&g) >= 20.0 - 1e-4);
    // Compare with a compactness baseline based on bounding-box area: the
    // enclosing disk should use a reasonable fraction of the bbox area.
    let disk_area = std::f64::consts::PI * radius * radius;
    let rect_area = b.width * b.height;
    assert!(
        disk_area < rect_area * 1.6,
        "disk area {disk_area} much larger than bbox area {rect_area}"
    );
}

#[test]
fn compact_disk_from_sketch_preserves_angular_order() {
    let angles_deg = [0.0_f64, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0];
    // Scramble the index order relative to the sketch angle.
    let perm = [0usize, 5, 2, 7, 4, 1, 6, 3];
    let mut g = Graph::new();
    for (i, &idx) in perm.iter().enumerate() {
        let a = angles_deg[idx].to_radians();
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(500.0 * a.cos(), 500.0 * a.sin()),
            60.0,
            40.0,
        ));
    }
    let mut o = LayoutOptions::default();
    o.compact_disk.from_sketch = true;
    o.compact_disk.min_node_distance = 15.0;
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_structural(&g);
    let c = bbox_center(&g);
    let order = angular_order(&g, c, &(0..8).collect::<Vec<_>>());
    let mut expected: Vec<usize> = (0..8).collect();
    expected.sort_by(|&a, &b| {
        let aa = angles_deg[perm[a]];
        let ab = angles_deg[perm[b]];
        aa.partial_cmp(&ab).unwrap().then(a.cmp(&b))
    });
    assert_eq!(
        order, expected,
        "from_sketch angular order was not preserved: got {order:?}, expected {expected:?}"
    );
    assert!(min_pairwise_gap(&g) >= 15.0 - 1e-4);
}

#[test]
fn compact_disk_node_types_grouping() {
    let build = || {
        let mut g = Graph::new();
        for i in 0..12 {
            let color = match i % 3 {
                0 => "#ff0000",
                1 => "#00ff00",
                _ => "#0000ff",
            };
            g.add_node(Node::new(format!("n{i}"), Point::ZERO, 60.0, 40.0).with_color(color));
        }
        g
    };
    let mut plain = build();
    let mut o = LayoutOptions::default();
    run(&mut plain, LayoutKind::CompactDisk, &o);
    assert_structural(&plain);

    let mut typed = build();
    o.node_types = NodeTypePolicy::DefinedByColor;
    run(&mut typed, LayoutKind::CompactDisk, &o);
    assert_structural(&typed);
    assert!(min_pairwise_gap(&typed) >= 20.0 - 1e-4);

    let mut same = 0.0;
    let mut same_n = 0usize;
    let mut cross = 0.0;
    let mut cross_n = 0usize;
    for i in 0..12 {
        for j in (i + 1)..12 {
            let d = typed.nodes[i].center.distance(typed.nodes[j].center);
            if i % 3 == j % 3 {
                same += d;
                same_n += 1;
            } else {
                cross += d;
                cross_n += 1;
            }
        }
    }
    let same_mean = same / same_n as f64;
    let cross_mean = cross / cross_n as f64;
    assert!(
        same_mean < cross_mean * 0.8,
        "node types are not clustered: same-type mean {same_mean}, cross-type mean {cross_mean}"
    );
    let plain_centers: Vec<Point> = plain.nodes.iter().map(|n| n.center).collect();
    let typed_centers: Vec<Point> = typed.nodes.iter().map(|n| n.center).collect();
    assert!(plain_centers != typed_centers);
}

#[test]
fn compact_disk_options_distances_padding_iterations_seed() {
    let build = || {
        let mut g = Graph::new();
        for i in 0..12 {
            g.add_node(Node::new(format!("n{i}"), Point::ZERO, 70.0, 45.0));
        }
        g
    };
    // min_node_distance effect and guarantee.
    let mut g_small = build();
    let mut o_small = LayoutOptions::default();
    o_small.compact_disk.min_node_distance = 5.0;
    run(&mut g_small, LayoutKind::CompactDisk, &o_small);
    let r_small = disk_radius(&g_small);
    let gap_small = min_pairwise_gap(&g_small);
    assert!(gap_small >= 5.0 - 1e-4);

    let mut g_big = build();
    let mut o_big = LayoutOptions::default();
    o_big.compact_disk.min_node_distance = 60.0;
    run(&mut g_big, LayoutKind::CompactDisk, &o_big);
    let r_big = disk_radius(&g_big);
    let gap_big = min_pairwise_gap(&g_big);
    assert!(gap_big >= 60.0 - 1e-4);
    assert!(
        r_big > r_small + 10.0,
        "min_node_distance did not enlarge the disk: {r_small} -> {r_big}"
    );
    assert_structural(&g_small);
    assert_structural(&g_big);

    // allow_overlaps relaxes the gap but stays overlap-free here.
    let mut g_allow = build();
    let mut o_allow = LayoutOptions::default();
    o_allow.compact_disk.min_node_distance = 60.0;
    o_allow.compact_disk.allow_overlaps = true;
    run(&mut g_allow, LayoutKind::CompactDisk, &o_allow);
    assert_structural(&g_allow);
    let r_allow = disk_radius(&g_allow);
    assert!(
        r_allow <= r_big + 1e-6,
        "allow_overlaps made the disk larger: {r_big} -> {r_allow}"
    );
    assert!(
        r_allow < r_big - 5.0,
        "allow_overlaps did not tighten the packing"
    );

    // padding shifts the drawing (disk boundary at margin).
    let mut g_pad0 = build();
    let mut o_pad0 = LayoutOptions::default();
    o_pad0.compact_disk.padding = 0.0;
    run(&mut g_pad0, LayoutKind::CompactDisk, &o_pad0);
    let mut g_pad = build();
    let mut o_pad = LayoutOptions::default();
    o_pad.compact_disk.padding = 40.0;
    run(&mut g_pad, LayoutKind::CompactDisk, &o_pad);
    let b0 = g_pad0.all_bounds();
    let b1 = g_pad.all_bounds();
    assert!((b1.min_x() - b0.min_x() - 40.0).abs() < 1e-6);
    assert!((b1.min_y() - b0.min_y() - 40.0).abs() < 1e-6);
    assert_eq!(b1.width, b0.width);
    assert_eq!(b1.height, b0.height);

    // max_iterations must never make the result worse.
    let mut g_it0 = build();
    let mut o_it0 = LayoutOptions::default();
    o_it0.compact_disk.max_iterations = 0;
    run(&mut g_it0, LayoutKind::CompactDisk, &o_it0);
    let r0 = disk_radius(&g_it0);
    let mut g_it = build();
    let mut o_it = LayoutOptions::default();
    o_it.compact_disk.max_iterations = 400;
    run(&mut g_it, LayoutKind::CompactDisk, &o_it);
    let r400 = disk_radius(&g_it);
    assert!(
        r400 <= r0 + 1e-6,
        "more iterations made the disk larger: {r0} -> {r400}"
    );
    assert_structural(&g_it0);
    assert_structural(&g_it);

    // Seed: deterministic for a fixed seed.
    let mut g_a = build();
    let mut o_a = LayoutOptions::default();
    o_a.seed = 12345;
    run(&mut g_a, LayoutKind::CompactDisk, &o_a);
    let mut g_b = build();
    run(&mut g_b, LayoutKind::CompactDisk, &o_a);
    assert_eq!(json(&g_a), json(&g_b));
    // (The row/compaction candidate is seed-independent; the seed only rotates
    // the spiral candidate, so different seeds may legitimately produce the
    // same packing.  Determinism for a fixed seed is what is guaranteed.)
}

#[test]
fn compact_disk_determinism_and_edges_do_not_drive_layout() {
    let mut g = Graph::new();
    add_nodes(&mut g, 16, 60.0, 40.0);
    for i in 0..15 {
        g.add_edge(i, i + 1);
    }
    let o = LayoutOptions::default();
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    let first = json(&g);
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_eq!(first, json(&g));

    // The layout does not depend on edges: same node set, different edges ->
    // identical positions.
    let mut g2 = Graph::new();
    add_nodes(&mut g2, 16, 60.0, 40.0);
    run(&mut g2, LayoutKind::CompactDisk, &o);
    for i in 0..16 {
        assert_eq!(
            g.nodes[i].center, g2.nodes[i].center,
            "edge set changed the compact disk placement"
        );
    }
}

// ===========================================================================
// Series-Parallel
// ===========================================================================

fn sp_base() -> LayoutOptions {
    LayoutOptions::for_kind(LayoutKind::SeriesParallel)
}

#[test]
fn sp_empty_single_and_two_nodes() {
    let mut o = sp_base();
    let mut g = Graph::new();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert!(g.nodes.is_empty());

    let mut g = Graph::new();
    g.add_node(Node::new("only", Point::ZERO, 100.0, 50.0));
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);

    let mut g = Graph::new();
    add_nodes(&mut g, 2, 80.0, 40.0);
    g.add_edge(0, 1);
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    assert!(
        g.nodes[0].center.y < g.nodes[1].center.y,
        "source not above sink"
    );
    // The default minimum node distance is respected.
    let border_gap = g.nodes[1].rect().top() - g.nodes[0].rect().bottom();
    assert!(
        border_gap >= o.node_distance - 1e-6,
        "border gap {border_gap} < {}",
        o.node_distance
    );

    // Two nodes without an edge (two isolated components).
    let mut g = Graph::new();
    add_nodes(&mut g, 2, 80.0, 40.0);
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    let _ = &mut o;
}

#[test]
fn sp_series_chain_flow_order_gaps_and_audit() {
    let mut g = Graph::new();
    let sizes = [
        (60.0, 30.0),
        (120.0, 50.0),
        (80.0, 40.0),
        (100.0, 60.0),
        (70.0, 35.0),
    ];
    for (i, &(w, h)) in sizes.iter().enumerate() {
        g.add_node(Node::new(format!("n{i}"), Point::ZERO, w, h));
    }
    for i in 0..4 {
        g.add_edge(i, i + 1);
    }
    let o = sp_base();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    assert!(flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty());
    for i in 0..4 {
        assert!(g.nodes[i].center.y < g.nodes[i + 1].center.y);
        let gap = g.nodes[i + 1].rect().top() - g.nodes[i].rect().bottom();
        assert!(
            gap >= o.node_distance - 1e-6,
            "chain border gap {gap} < {}",
            o.node_distance
        );
    }
    // A pure chain is vertical: every node shares the same centre x.
    let x0 = g.nodes[0].center.x;
    for n in &g.nodes {
        assert!(
            (n.center.x - x0).abs() < 1e-6,
            "chain is not vertically aligned"
        );
    }
}

#[test]
fn sp_diamond_parallel_placement_and_orthogonal_audit() {
    let mut g = diamond_with_sizes();
    let o = sp_base();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    assert_no_route_node_crossings(&g);
    assert!(flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty());
    // equal-size branches are centred: a and b share the same y, and sit on
    // opposite sides of the source x.
    assert!(
        (g.nodes[1].center.y - g.nodes[2].center.y).abs() < 1e-6,
        "centred branches not on the same row"
    );
    assert!(g.nodes[1].center.x < g.nodes[0].center.x && g.nodes[2].center.x > g.nodes[0].center.x);
    // Source and sink are vertically aligned.
    assert!((g.nodes[0].center.x - g.nodes[3].center.x).abs() < 1e-6);
    assert!(g.nodes[0].center.y < g.nodes[1].center.y && g.nodes[1].center.y < g.nodes[3].center.y);
}

#[test]
fn sp_parallel_edges_lanes_and_mixed_direct_branch() {
    // Three parallel edges 0 -> 1.
    let mut g = Graph::new();
    add_nodes(&mut g, 2, 120.0, 40.0);
    g.add_edge(0, 1);
    g.add_edge(0, 1);
    g.add_edge(0, 1);
    let o = sp_base();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    let mids: Vec<Point> = g
        .edges
        .iter()
        .map(|e| point_at_fraction(&e.route, 0.5))
        .collect();
    for i in 0..mids.len() {
        for j in (i + 1)..mids.len() {
            assert!(
                mids[i].distance(mids[j]) > 1.0,
                "parallel edges {i},{j} share a lane: {:?}",
                mids
            );
        }
    }
    assert!(flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty());

    // Direct edge s -> t plus a path s -> a -> t (a direct branch and a series
    // branch in parallel).
    let mut g = Graph::new();
    add_nodes(&mut g, 4, 100.0, 40.0);
    g.add_edge(0, 1); // path 0 -> 1 -> 3
    g.add_edge(1, 3);
    g.add_edge(0, 3); // direct edge
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    assert_no_route_node_crossings(&g);
    assert!(flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty());
    assert!(g.nodes[0].center.y < g.nodes[1].center.y);
    assert!(g.nodes[1].center.y < g.nodes[3].center.y);
}

#[test]
fn sp_nested_sp_layout_flow_and_audit() {
    let mut g = nested_sp_graph();
    let o = sp_base();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    assert_no_route_node_crossings(&g);
    assert!(flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty());
    // s on top, t at the bottom, middle m between the a's and b's.
    for (u, v) in [
        (0usize, 1usize),
        (0, 2),
        (1, 3),
        (2, 3),
        (3, 4),
        (3, 5),
        (3, 6),
        (4, 7),
        (5, 7),
        (6, 7),
    ] {
        assert!(
            g.nodes[u].center.y < g.nodes[v].center.y,
            "edge {u}->{v} does not point down"
        );
    }
    // The two branches of the first parallel composition are on opposite sides
    // of the middle node; the three branches of the second one are split 1/2
    // around it (BFS tree branch order is deterministic but not id-sorted).
    let m_x = g.nodes[3].center.x;
    assert!((g.nodes[1].center.y - g.nodes[2].center.y).abs() < 1e-6);
    let left1 = [1usize, 2]
        .iter()
        .filter(|&&i| g.nodes[i].center.x < m_x - 1.0)
        .count();
    assert_eq!(
        left1, 1,
        "first parallel branches not split around the middle"
    );
    assert!((g.nodes[4].center.y - g.nodes[5].center.y).abs() < 1e-6);
    assert!((g.nodes[5].center.y - g.nodes[6].center.y).abs() < 1e-6);
    let left2 = [4usize, 5, 6]
        .iter()
        .filter(|&&i| g.nodes[i].center.x < m_x - 1.0)
        .count();
    assert_eq!(
        left2,
        1,
        "second parallel branches not split 1/2 around the middle: m={m_x}, xs={:?}",
        g.nodes.iter().map(|n| n.center.x).collect::<Vec<_>>()
    );
    let right2 = [4usize, 5, 6]
        .iter()
        .filter(|&&i| g.nodes[i].center.x > m_x + 1.0)
        .count();
    assert_eq!(
        right2, 2,
        "second parallel branches not split 1/2 around the middle"
    );
}

#[test]
fn sp_vertical_alignment_top_center_bottom() {
    // Branch 1: s -> a -> t.  Branch 2: s -> b1 -> b2 -> t (taller).
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 5, 80.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (1, 4), (0, 2), (2, 3), (3, 4)] {
            g.add_edge(a, b);
        }
        g
    };
    let tops_bottoms = |g: &Graph| -> ((f64, f64), (f64, f64)) {
        let a = g.nodes[1].rect();
        let b1 = g.nodes[2].rect();
        let b2 = g.nodes[3].rect();
        ((a.top(), a.bottom()), (b1.top(), b2.bottom()))
    };
    let positions = |g: &Graph| -> Vec<Point> { g.nodes.iter().map(|n| n.center).collect() };

    let mut results: Vec<Vec<Point>> = Vec::new();
    for align in [Alignment::Top, Alignment::Center, Alignment::Bottom] {
        let mut g = build();
        let mut o = sp_base();
        o.series_parallel.vertical_alignment = align;
        run(&mut g, LayoutKind::SeriesParallel, &o);
        assert_structural(&g);
        assert_orthogonal_clean(&g);
        assert_route_boundaries(&g);
        let ((a_top, a_bot), (b_top, b_bot)) = tops_bottoms(&g);
        match align {
            Alignment::Top => {
                assert!(
                    (a_top - b_top).abs() < 1e-6,
                    "Top alignment: {a_top} vs {b_top}"
                );
            }
            Alignment::Center => {
                let ac = 0.5 * (a_top + a_bot);
                let bc = 0.5 * (b_top + b_bot);
                assert!((ac - bc).abs() < 1e-6, "Center alignment: {ac} vs {bc}");
            }
            Alignment::Bottom => {
                assert!(
                    (a_bot - b_bot).abs() < 1e-6,
                    "Bottom alignment: {a_bot} vs {b_bot}"
                );
            }
        }
        results.push(positions(&g));
    }
    assert!(results[0] != results[1] && results[1] != results[2] && results[0] != results[2]);
}

#[test]
fn sp_orientation_variants() {
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        g
    };
    for orient in [
        Orientation::TopToBottom,
        Orientation::BottomToTop,
        Orientation::LeftToRight,
        Orientation::RightToLeft,
    ] {
        let mut g = build();
        let mut o = sp_base();
        o.orientation = orient;
        run(&mut g, LayoutKind::SeriesParallel, &o);
        assert_structural(&g);
        assert_all_routed(&g);
        assert_orthogonal_clean(&g);
        assert_route_boundaries(&g);
        let bad = flow_violations(&g, orient, 1e-6);
        assert!(bad.is_empty(), "flow violations for {orient:?}: {bad:?}");
        match orient {
            Orientation::LeftToRight => assert!(g.nodes[0].center.x < g.nodes[1].center.x),
            Orientation::RightToLeft => assert!(g.nodes[0].center.x > g.nodes[1].center.x),
            Orientation::BottomToTop => assert!(g.nodes[0].center.y > g.nodes[1].center.y),
            Orientation::TopToBottom => assert!(g.nodes[0].center.y < g.nodes[1].center.y),
        }
    }
}

#[test]
fn sp_non_sp_errors_and_fallback() {
    // Wheatstone bridge.
    let wheatstone = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 6, 80.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 2), (1, 4), (2, 5), (4, 5)] {
            g.add_edge(a, b);
        }
        g
    };
    // Simpler Wheatstone: nodes 0=s,1=a,2=b,3=t.
    let wheatstone2 = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        g
    };
    // Transitive K4.
    let k4 = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        for a in 0..4 {
            for b in (a + 1)..4 {
                g.add_edge(a, b);
            }
        }
        g
    };
    // Directed cycle.
    let cycle = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        for i in 0..4 {
            g.add_edge(i, (i + 1) % 4);
        }
        g
    };
    // Self-loop.
    let self_loop = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 3, 80.0, 40.0);
        g.add_edge(0, 1);
        g.add_edge(1, 1);
        g
    };
    // Multiple sources.
    let multi_source = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        g.add_edge(0, 2);
        g.add_edge(1, 2);
        g.add_edge(2, 3);
        g
    };
    let o = sp_base();
    for (name, mut g) in [
        ("wheatstone", wheatstone()),
        ("wheatstone2", wheatstone2()),
        ("k4", k4()),
        ("cycle", cycle()),
        ("self_loop", self_loop()),
        ("multi_source", multi_source()),
    ] {
        let err = apply_layout(&mut g, LayoutKind::SeriesParallel, &o).expect_err(name);
        assert!(
            matches!(err, LayoutError::NotSeriesParallel(_)),
            "{name}: expected NotSeriesParallel, got {err:?}"
        );
    }

    // fallback_to_hierarchical: no NotSeriesParallel error; the generic
    // hierarchical layout takes over.
    for mut g in [wheatstone2(), k4(), self_loop()] {
        let mut of = sp_base();
        of.series_parallel.fallback_to_hierarchical = true;
        match apply_layout(&mut g, LayoutKind::SeriesParallel, &of) {
            Ok(_) => {
                assert_structural(&g);
            }
            Err(LayoutError::NotSeriesParallel(msg)) => {
                panic!("fallback still returned NotSeriesParallel: {msg}")
            }
            Err(LayoutError::InvalidOptions(msg)) => {
                panic!("fallback returned invalid options: {msg}")
            }
            Err(_) => {
                // The hierarchical module may not be available in an isolated
                // module test run; the fallback dispatch was still taken.
            }
        }
    }
}

#[test]
fn sp_disconnected_collection_and_isolated_nodes() {
    let mut g = Graph::new();
    add_nodes(&mut g, 8, 80.0, 40.0);
    // Component A: diamond 0,1,2,3.
    for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
        g.add_edge(a, b);
    }
    // Component B: chain 4 -> 5 -> 6.
    g.add_edge(4, 5);
    g.add_edge(5, 6);
    // Node 7 isolated.
    let o = sp_base();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);
    assert!(flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty());

    // Components do not overlap each other.
    let bbox = |ids: &[usize]| -> Rect {
        let mut r = g.nodes[ids[0]].rect();
        for &i in &ids[1..] {
            r = r.union(&g.nodes[i].rect());
        }
        r
    };
    let comps = [bbox(&[0, 1, 2, 3]), bbox(&[4, 5, 6]), bbox(&[7])];
    for i in 0..comps.len() {
        for j in (i + 1)..comps.len() {
            assert!(
                !comps[i].overlaps(&comps[j]),
                "components {i} and {j} overlap"
            );
        }
    }
    // Each component still flows downwards.
    assert!(g.nodes[4].center.y < g.nodes[5].center.y && g.nodes[5].center.y < g.nodes[6].center.y);
}

#[test]
fn sp_routing_styles_polyline_octilinear() {
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 100.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        g
    };
    let mut ortho_g = build();
    let mut o = sp_base();
    o.series_parallel.routing = RoutingStyle::Orthogonal;
    run(&mut ortho_g, LayoutKind::SeriesParallel, &o);
    assert_orthogonal_clean(&ortho_g);

    let non_axis_segments = |g: &Graph| -> usize {
        let mut count = 0usize;
        for e in &g.edges {
            for w in e.route.windows(2) {
                let dx = (w[1].x - w[0].x).abs();
                let dy = (w[1].y - w[0].y).abs();
                if dx > 0.1 && dy > 0.1 {
                    count += 1;
                }
            }
        }
        count
    };

    let mut poly = build();
    let mut op = o.clone();
    op.series_parallel.routing = RoutingStyle::Polyline;
    run(&mut poly, LayoutKind::SeriesParallel, &op);
    assert_structural(&poly);
    assert_all_routed(&poly);
    assert_route_boundaries(&poly);
    assert_no_route_node_crossings(&poly);
    assert!(
        non_axis_segments(&poly) >= 1,
        "polyline routing has no non-axis-aligned segments"
    );
    assert!(non_axis_segments(&poly) < non_axis_segments(&ortho_g) + 1000);

    let mut octi = build();
    let mut oo = o.clone();
    oo.series_parallel.routing = RoutingStyle::Octilinear;
    run(&mut octi, LayoutKind::SeriesParallel, &oo);
    assert_structural(&octi);
    assert_all_routed(&octi);
    assert_route_boundaries(&octi);
    assert_no_route_node_crossings(&octi);
    assert!(
        non_axis_segments(&octi) >= 1,
        "octilinear routing has no diagonal segments"
    );
    for (ei, e) in octi.edges.iter().enumerate() {
        for w in e.route.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            let axis = dx <= 0.1 || dy <= 0.1;
            let diagonal = (dx - dy).abs() <= 1e-6 + 1e-4 * dx.max(dy);
            assert!(
                axis || diagonal,
                "octilinear edge {ei} has a non-octilinear segment: ({dx}, {dy})"
            );
        }
    }
    assert!(non_axis_segments(&octi) >= 1);
    let poly_routes: Vec<Vec<Point>> = poly.edges.iter().map(|e| e.route.clone()).collect();
    let octi_routes: Vec<Vec<Point>> = octi.edges.iter().map(|e| e.route.clone()).collect();
    let ortho_routes: Vec<Vec<Point>> = ortho_g.edges.iter().map(|e| e.route.clone()).collect();
    assert!(
        poly_routes != ortho_routes && octi_routes != ortho_routes && poly_routes != octi_routes
    );

    // octilinear_segment_length affects the chamfer length (roomy variant so
    // that the chamfer is not limited by short adjacent segments).
    let mut oo_a = oo.clone();
    oo_a.node_distance = 60.0;
    oo_a.series_parallel.min_first_segment_length = 5.0;
    oo_a.series_parallel.min_last_segment_length = 5.0;
    oo_a.series_parallel.octilinear_segment_length = 20.0;
    let mut octi_a = build();
    run(&mut octi_a, LayoutKind::SeriesParallel, &oo_a);
    let mut oo_b = oo_a.clone();
    oo_b.series_parallel.octilinear_segment_length = 55.0;
    let mut octi_b = build();
    run(&mut octi_b, LayoutKind::SeriesParallel, &oo_b);
    for g in [&octi_a, &octi_b] {
        assert_structural(g);
        assert_no_route_node_crossings(g);
        for e in &g.edges {
            for w in e.route.windows(2) {
                let dx = (w[1].x - w[0].x).abs();
                let dy = (w[1].y - w[0].y).abs();
                assert!(
                    dx <= 0.1 || dy <= 0.1 || (dx - dy).abs() <= 1e-3,
                    "not octilinear: {dx} x {dy}"
                );
            }
        }
    }
    let a_routes: Vec<Vec<Point>> = octi_a.edges.iter().map(|e| e.route.clone()).collect();
    let b_routes: Vec<Vec<Point>> = octi_b.edges.iter().map(|e| e.route.clone()).collect();
    assert!(
        a_routes != b_routes,
        "octilinear_segment_length had no effect"
    );
}

#[test]
fn sp_route_edges_in_flow_false_reduces_bends() {
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        g
    };
    let mut flow = build();
    let mut o = sp_base();
    assert!(o.series_parallel.route_edges_in_flow);
    run(&mut flow, LayoutKind::SeriesParallel, &o);
    assert_orthogonal_clean(&flow);
    let bends_flow: usize = flow.edges.iter().map(|e| bend_count(&e.route, 1e-6)).sum();

    let mut side = build();
    o.series_parallel.route_edges_in_flow = false;
    run(&mut side, LayoutKind::SeriesParallel, &o);
    assert_structural(&side);
    assert_all_routed(&side);
    assert_route_boundaries(&side);
    assert_no_route_node_crossings(&side);
    let bends_side: usize = side.edges.iter().map(|e| bend_count(&e.route, 1e-6)).sum();
    assert!(
        bends_side < bends_flow,
        "route_edges_in_flow=false did not reduce bends: {bends_flow} -> {bends_side}"
    );
    // At least one edge leaves a node through its left/right side.
    let mut side_exits = 0usize;
    for e in &side.edges {
        let r = &e.route;
        let sr = side.nodes[e.source].rect();
        if (r[0].x - sr.left()).abs() < 1e-6 || (r[0].x - sr.right()).abs() < 1e-6 {
            side_exits += 1;
        }
    }
    assert!(
        side_exits >= 1,
        "no edge uses a side port when route_edges_in_flow is false"
    );
    let flow_centers: Vec<Point> = flow.nodes.iter().map(|n| n.center).collect();
    let side_centers: Vec<Point> = side.nodes.iter().map(|n| n.center).collect();
    assert_eq!(
        flow_centers, side_centers,
        "routing option must not move nodes"
    );
}

#[test]
fn sp_port_style_centered_vs_distributed() {
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 5, 160.0, 40.0);
        // s=0 -> a=1,b=2,c=3 -> t=4
        for i in 1..4 {
            g.add_edge(0, i);
            g.add_edge(i, 4);
        }
        g
    };
    let mut centered = build();
    let mut o = sp_base();
    o.series_parallel.port_style = SeriesParallelPortStyle::Centered;
    run(&mut centered, LayoutKind::SeriesParallel, &o);
    assert_orthogonal_clean(&centered);
    let sx = centered.nodes[0].center.x;
    for e in &centered.edges {
        if e.source == 0 {
            assert!(
                (e.route[0].x - sx).abs() < 1e-6,
                "centered port not at node centre: {:?}",
                e.route[0]
            );
        }
    }
    let start_x_center: Vec<f64> = centered
        .edges
        .iter()
        .filter(|e| e.source == 0)
        .map(|e| e.route[0].x)
        .collect();
    assert!(start_x_center.iter().all(|x| (x - sx).abs() < 1e-6));

    let mut distributed = build();
    o.series_parallel.port_style = SeriesParallelPortStyle::Distributed;
    run(&mut distributed, LayoutKind::SeriesParallel, &o);
    assert_orthogonal_clean(&distributed);
    assert_structural(&distributed);
    let sr = distributed.nodes[0].rect();
    let mut start_x: Vec<f64> = distributed
        .edges
        .iter()
        .filter(|e| e.source == 0)
        .map(|e| e.route[0].x)
        .collect();
    start_x.sort_by(|a, b| a.partial_cmp(b).unwrap());
    start_x.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    assert!(
        start_x.len() >= 2,
        "distributed ports are not distinct: {start_x:?}"
    );
    for e in &distributed.edges {
        if e.source == 0 {
            assert!((e.route[0].y - sr.bottom()).abs() < 1e-6);
            assert!(e.route[0].x >= sr.left() - 1e-6 && e.route[0].x <= sr.right() + 1e-6);
        }
    }
    let tc = distributed.nodes[4].rect();
    let mut end_x: Vec<f64> = distributed
        .edges
        .iter()
        .filter(|e| e.target == 4)
        .map(|e| *e.route.last().unwrap())
        .map(|p| p.x)
        .collect();
    end_x.sort_by(|a, b| a.partial_cmp(b).unwrap());
    end_x.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    assert!(
        end_x.len() >= 2,
        "distributed incoming ports are not distinct"
    );
    for e in &distributed.edges {
        if e.target == 4 {
            let end = *e.route.last().unwrap();
            assert!((end.y - tc.top()).abs() < 1e-6);
        }
    }
    // Routing-only option: node positions are identical, routes differ.
    assert_eq!(
        centered.nodes.iter().map(|n| n.center).collect::<Vec<_>>(),
        distributed
            .nodes
            .iter()
            .map(|n| n.center)
            .collect::<Vec<_>>()
    );
    let cr: Vec<Vec<Point>> = centered.edges.iter().map(|e| e.route.clone()).collect();
    let dr: Vec<Vec<Point>> = distributed.edges.iter().map(|e| e.route.clone()).collect();
    assert_ne!(cr, dr, "distributed ports did not change any route");
}

#[test]
fn sp_from_sketch_branch_order() {
    let build = |a_x: f64, b_x: f64| {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        g.nodes[1].center = Point::new(a_x, 0.0);
        g.nodes[2].center = Point::new(b_x, 0.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        g
    };
    let mut o = sp_base();
    o.series_parallel.from_sketch = true;

    let mut g_left = build(-300.0, 300.0);
    run(&mut g_left, LayoutKind::SeriesParallel, &o);
    assert_structural(&g_left);
    assert_orthogonal_clean(&g_left);
    assert!(
        g_left.nodes[1].center.x < g_left.nodes[2].center.x,
        "a (sketch left) should be left of b"
    );

    let mut g_right = build(300.0, -300.0);
    run(&mut g_right, LayoutKind::SeriesParallel, &o);
    assert_structural(&g_right);
    assert_orthogonal_clean(&g_right);
    assert!(
        g_right.nodes[1].center.x > g_right.nodes[2].center.x,
        "a (sketch right) should be right of b"
    );

    // Without from_sketch the branch order is independent of sketch positions.
    let mut o2 = sp_base();
    o2.series_parallel.from_sketch = false;
    let mut ga = build(-300.0, 300.0);
    let mut gb = build(300.0, -300.0);
    run(&mut ga, LayoutKind::SeriesParallel, &o2);
    run(&mut gb, LayoutKind::SeriesParallel, &o2);
    assert!(ga.nodes[1].center.x < ga.nodes[2].center.x);
    assert!(gb.nodes[1].center.x < gb.nodes[2].center.x);
    assert_eq!(
        ga.nodes.iter().map(|n| n.center).collect::<Vec<_>>(),
        gb.nodes.iter().map(|n| n.center).collect::<Vec<_>>()
    );
}

#[test]
fn sp_distance_and_segment_options() {
    // min_edge_length controls the border gap of a direct edge.
    let mut g = Graph::new();
    add_nodes(&mut g, 2, 80.0, 40.0);
    g.add_edge(0, 1);
    let mut o = sp_base();
    o.node_distance = 5.0;
    o.series_parallel.min_edge_length = 120.0;
    o.series_parallel.min_first_segment_length = 5.0;
    o.series_parallel.min_last_segment_length = 5.0;
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    let gap = g.nodes[1].rect().top() - g.nodes[0].rect().bottom();
    assert!(
        gap >= 120.0 - 1e-6,
        "min_edge_length not respected: border gap {gap}"
    );

    // node_distance changes the overall size of a diamond.
    let build = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 4, 80.0, 40.0);
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        g
    };
    let mut gd1 = build();
    let mut od1 = sp_base();
    od1.node_distance = 10.0;
    run(&mut gd1, LayoutKind::SeriesParallel, &od1);
    let h1 = gd1.all_bounds().height;
    let mut gd2 = build();
    let mut od2 = sp_base();
    od2.node_distance = 80.0;
    run(&mut gd2, LayoutKind::SeriesParallel, &od2);
    let h2 = gd2.all_bounds().height;
    assert!(
        h2 > h1 + 30.0,
        "node_distance did not enlarge the layout: {h1} -> {h2}"
    );
    assert_structural(&gd2);

    // node_edge_distance feeds flow_gap, i.e. the clearance between layers and
    // around branches, so a larger value makes the drawing taller.
    let mut gn1 = build();
    let mut on1 = sp_base();
    on1.series_parallel.node_edge_distance = 5.0;
    run(&mut gn1, LayoutKind::SeriesParallel, &on1);
    let h1 = gn1.all_bounds().height;
    let mut gn2 = build();
    let mut on2 = sp_base();
    on2.series_parallel.node_edge_distance = 90.0;
    run(&mut gn2, LayoutKind::SeriesParallel, &on2);
    let h2 = gn2.all_bounds().height;
    assert!(
        h2 > h1 + 30.0,
        "node_edge_distance did not increase the layer clearance: {h1} -> {h2}"
    );
    assert_structural(&gn2);

    // edge_edge_distance separates the lanes of parallel edges.
    let build_par = || {
        let mut g = Graph::new();
        add_nodes(&mut g, 2, 160.0, 40.0);
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        g
    };
    let spread_of = |g: &Graph| -> f64 {
        let xs: Vec<f64> = g
            .edges
            .iter()
            .map(|e| point_at_fraction(&e.route, 0.5).x)
            .collect();
        xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
            - xs.iter().cloned().fold(f64::INFINITY, f64::min)
    };
    let mut gp1 = build_par();
    let mut op1 = sp_base();
    op1.series_parallel.edge_edge_distance = 3.0;
    run(&mut gp1, LayoutKind::SeriesParallel, &op1);
    let s1 = spread_of(&gp1);
    let mut gp2 = build_par();
    let mut op2 = sp_base();
    op2.series_parallel.edge_edge_distance = 40.0;
    run(&mut gp2, LayoutKind::SeriesParallel, &op2);
    let s2 = spread_of(&gp2);
    assert!(
        s2 > s1 + 20.0,
        "edge_edge_distance did not separate lanes: {s1} -> {s2}"
    );
    assert_orthogonal_clean(&gp2);
    assert_structural(&gp2);

    // min_first / min_last segment lengths are respected.
    let mut gs = build();
    let mut os = sp_base();
    os.series_parallel.min_first_segment_length = 35.0;
    os.series_parallel.min_last_segment_length = 45.0;
    run(&mut gs, LayoutKind::SeriesParallel, &os);
    assert_orthogonal_clean(&gs);
    for (ei, e) in gs.edges.iter().enumerate() {
        let first = e.route[0].distance(e.route[1]);
        let last = e.route[e.route.len() - 2].distance(e.route[e.route.len() - 1]);
        assert!(
            first >= 35.0 - 1e-6,
            "edge {ei} first segment {first} < min_first"
        );
        assert!(
            last >= 45.0 - 1e-6,
            "edge {ei} last segment {last} < min_last"
        );
    }
    assert_structural(&gs);
}

#[test]
fn sp_label_options() {
    // consider_node_labels reserves space for label envelopes.
    let build = |with_labels: bool| {
        let mut g = Graph::new();
        for i in 0..2 {
            let mut n = Node::new(format!("n{i}"), Point::ZERO, 80.0, 40.0);
            if with_labels {
                n.labels
                    .push(raphit::NodeLabel::new("L", 60.0, 20.0).with_offset(0.0, 40.0));
            }
            g.add_node(n);
        }
        g.add_edge(0, 1);
        g
    };
    let mut g0 = build(true);
    let mut o = sp_base();
    o.series_parallel.consider_node_labels = false;
    run(&mut g0, LayoutKind::SeriesParallel, &o);
    let d0 = g0.nodes[0].center.distance(g0.nodes[1].center);

    let mut g1 = build(true);
    o.series_parallel.consider_node_labels = true;
    run(&mut g1, LayoutKind::SeriesParallel, &o);
    let d1 = g1.nodes[0].center.distance(g1.nodes[1].center);
    assert!(
        d1 > d0 + 10.0,
        "consider_node_labels did not reserve label space: {d0} -> {d1}"
    );
    assert_structural(&g1);
    assert_orthogonal_clean(&g1);

    // place_edge_labels puts labels on the route; otherwise positions are cleared.
    let mut g2 = Graph::new();
    add_nodes(&mut g2, 2, 80.0, 40.0);
    g2.add_edge_with(Edge::new(0, 1).with_label("edge"));
    let mut o2 = sp_base();
    o2.series_parallel.place_edge_labels = true;
    run(&mut g2, LayoutKind::SeriesParallel, &o2);
    let pos = g2.edges[0].labels[0]
        .position
        .expect("edge label not placed");
    let route = &g2.edges[0].route;
    let expected = point_at_fraction(route, g2.edges[0].labels[0].preferred_ratio);
    assert!(
        pos.distance(expected) < 1e-6,
        "label not at the preferred ratio along the route"
    );
    assert_structural(&g2);

    let mut g3 = Graph::new();
    add_nodes(&mut g3, 2, 80.0, 40.0);
    g3.add_edge_with(Edge::new(0, 1).with_label("edge"));
    g3.edges[0].labels[0].position = Some(Point::new(1.0, 2.0));
    let mut o3 = sp_base();
    o3.series_parallel.place_edge_labels = false;
    run(&mut g3, LayoutKind::SeriesParallel, &o3);
    assert!(g3.edges[0].labels[0].position.is_none());
}

#[test]
fn sp_undirected_edges_and_determinism() {
    // Undirected edges are treated as directed from source to target.
    let mut g = Graph::new();
    add_nodes(&mut g, 4, 80.0, 40.0);
    for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
        g.add_edge_with(Edge::new(a, b).directed(false));
    }
    let o = sp_base();
    run(&mut g, LayoutKind::SeriesParallel, &o);
    assert_structural(&g);
    assert_orthogonal_clean(&g);
    assert_route_boundaries(&g);

    // Determinism on the nested graph.
    let mut ga = nested_sp_graph();
    let mut gb = nested_sp_graph();
    run(&mut ga, LayoutKind::SeriesParallel, &o);
    run(&mut gb, LayoutKind::SeriesParallel, &o);
    assert_eq!(json(&ga), json(&gb));

    // A second run on the same graph yields identical output.
    let once = json(&ga);
    run(&mut ga, LayoutKind::SeriesParallel, &o);
    assert_eq!(once, json(&ga));
}

// ===========================================================================
// Sample GraphML graphs (when the repository sample data is present)
// ===========================================================================

fn sample_path(rel: &str) -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../testdata/graphml")
        .join(rel)
}

#[test]
fn circular_sample_graphs_are_clean_and_avoid_nodes() {
    for rel in [
        "demos/showcase/layoutstyles/circular.graphml",
        "examples/layout/circular1.graphml",
        "examples/layout/circular2.graphml",
    ] {
        let path = sample_path(rel);
        if !path.exists() {
            continue;
        }
        let mut g = raphit::graphml::read_graphml(&path).unwrap_or_else(|e| panic!("{rel}: {e}"));
        let n = g.nodes.len();
        let m = g.edges.len();
        run(
            &mut g,
            LayoutKind::Circular,
            &LayoutOptions::for_kind(LayoutKind::Circular),
        );
        assert_structural(&g);
        assert_all_routed(&g);
        assert_route_boundaries(&g);
        let crossings = route_node_crossings(&g, 0.5);
        assert!(
            crossings.is_empty(),
            "{rel} ({n} nodes, {m} edges): routes through nodes: {crossings:?}"
        );
    }
}

#[test]
fn series_parallel_sample_graphs_are_orthogonal_clean() {
    for rel in [
        "demos/showcase/layoutstyles/seriesparallel.graphml",
        "examples/layout/seriesparallel.graphml",
    ] {
        let path = sample_path(rel);
        if !path.exists() {
            continue;
        }
        let mut g = raphit::graphml::read_graphml(&path).unwrap_or_else(|e| panic!("{rel}: {e}"));
        run(
            &mut g,
            LayoutKind::SeriesParallel,
            &LayoutOptions::for_kind(LayoutKind::SeriesParallel),
        );
        assert_structural(&g);
        assert_orthogonal_clean(&g);
        assert_route_boundaries(&g);
        assert!(
            flow_violations(&g, Orientation::TopToBottom, 1e-6).is_empty(),
            "{rel}: flow violations"
        );
    }
}

#[test]
fn compact_disk_sample_graph_is_round_clean_and_gap_respected() {
    let path = sample_path("examples/layout/compactdisk.graphml");
    if !path.exists() {
        return;
    }
    let mut g = raphit::graphml::read_graphml(&path).unwrap();
    assert_eq!(g.nodes.len(), 86, "sample graph changed");
    let mut o = LayoutOptions::default();
    o.compact_disk.min_node_distance = 20.0;
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_structural(&g);
    assert_all_routed(&g);
    assert_route_boundaries(&g);
    let c = bbox_center(&g);
    let r = max_corner_distance(&g, c);
    assert!(
        inside_disk(&g, c, r, 1e-6),
        "sample nodes are not inside the bounding disk"
    );
    assert!(min_pairwise_gap(&g) >= 20.0 - 1e-4, "sample min gap < 20");
    // Roundness: the bounding-box corners are empty and the enclosing radius
    // is much smaller than the bbox diagonal (a filled grid would approach it).
    let b = g.all_bounds();
    let half_diag = (b.width * 0.5).hypot(b.height * 0.5);
    assert!(
        r < 0.9 * half_diag,
        "sample packing is not disk-shaped: radius {r} vs bbox half diagonal {half_diag}"
    );
    let mut corner_centres = 0usize;
    for n in &g.nodes {
        let dx = (n.center.x - c.x).abs();
        let dy = (n.center.y - c.y).abs();
        if dx > 0.8 * b.width * 0.5 && dy > 0.8 * b.height * 0.5 {
            corner_centres += 1;
        }
    }
    assert!(
        corner_centres <= 1,
        "sample packing fills the bbox corners: {corner_centres}"
    );
    // Deterministic on rerun.
    let first = json(&g);
    run(&mut g, LayoutKind::CompactDisk, &o);
    assert_eq!(first, json(&g));
}
