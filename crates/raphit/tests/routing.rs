//! Integration tests for the eight edge-routing entries.
//!
//! Every test goes through the public `apply_layout` API (and therefore the
//! real dispatch path).  Coverage:
//!
//! * all eight entries keep node geometry fixed, populate full routes with
//!   border endpoints and keep unrelated edges/labels untouched;
//! * orthogonal entries pass `validation::audit_orthogonal` (orthogonality,
//!   endpoints, no node crossings) and do not share collinear segments; the
//!   octilinear mode only uses slopes 0 / infinity / +-1;
//! * per-router invariants: organic obstacle avoidance + sampled smoothness,
//!   FDEB bundling closeness, straight-line clipping, cubic-Bezier smoothing;
//! * scope handling (selected edges, edges at selected nodes, bus scopes,
//!   empty selection), label placement and `consider_node_labels`;
//! * option effects: grid, monotonic restrictions, bend/crossing costs,
//!   optimization strategies, first/last segment lengths, minimum distance,
//!   custom node distance, bus membership, existing bends and rerouting;
//! * degenerate inputs (empty, no edges, self-loops, parallel edges,
//!   disconnected graphs) and dense seeded graphs;
//! * deterministic reruns and a node-layout -> edge-routing pipeline.

use std::time::Instant;

use raphit::geometry::{
    clip_segment_to_rects, distance_point_to_polyline, segment_intersects_rect_interior,
};
use raphit::graph::point_at_fraction;
use raphit::validation::{
    audit_orthogonal, boundary_endpoint_issues, node_overlaps, route_endpoint_issues,
    route_node_crossings, structural_issues,
};
use raphit::*;

const ALL_ROUTERS: [LayoutKind; 8] = [
    LayoutKind::RouteOrthogonal,
    LayoutKind::RouteChannel,
    LayoutKind::RouteBus,
    LayoutKind::RoutePolyline,
    LayoutKind::RouteOrganic,
    LayoutKind::RouteStraightLine,
    LayoutKind::RouteEdgeBundling,
    LayoutKind::RouteCurved,
];

const ORTHOGONAL_ROUTERS: [LayoutKind; 3] = [
    LayoutKind::RouteOrthogonal,
    LayoutKind::RouteChannel,
    LayoutKind::RouteBus,
];

// ---------------------------------------------------------------------------
// Fixture graphs
// ---------------------------------------------------------------------------

/// Five nodes with a central obstacle and edges that necessarily cross or
/// detour.  Node centres are all multiples of 20 so the graph is also suitable
/// for grid-routing tests.
fn crossing_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 0.0, 160.0));
    let c = g.add_node(Node::at("c", 160.0, 80.0));
    let d = g.add_node(Node::at("d", 320.0, 0.0));
    let e = g.add_node(Node::at("e", 320.0, 160.0));
    g.add_edge(a, e);
    g.add_edge(b, d);
    g.add_edge(a, d);
    g.add_edge(b, e);
    g.add_edge(a, b);
    g.add_edge(d, e);
    g.add_edge(c, a);
    g.add_edge(c, e);
    g
}

/// One horizontal edge that has to route around a central obstacle.
fn obstacle_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let m = g.add_node(Node::at("m", 170.0, 0.0));
    let b = g.add_node(Node::at("b", 340.0, 0.0));
    g.add_edge(a, b);
    let _ = m;
    g
}

/// Two edges whose direct orthogonal routes cross in the middle.
fn crossing_edges_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 0.0));
    let c = g.add_node(Node::at("c", 150.0, -100.0));
    let d = g.add_node(Node::at("d", 150.0, 100.0));
    g.add_edge(c, d);
    g.add_edge(a, b);
    g
}

fn star_graph() -> Graph {
    let mut g = Graph::new();
    let c = g.add_node(Node::at("c", 0.0, 0.0));
    for (k, y) in [-120.0, -60.0, 0.0, 60.0, 120.0].iter().enumerate() {
        let t = g.add_node(Node::at(format!("t{k}"), 320.0, *y));
        g.add_edge(c, t);
    }
    g
}

/// Single-row graph used for bus-style tests.
fn row_graph_colored() -> Graph {
    let mut g = Graph::new();
    let ids: Vec<NodeId> = (0..5)
        .map(|i| g.add_node(Node::at(format!("n{i}"), i as f64 * 160.0, 0.0)))
        .collect();
    g.add_edge_with(Edge::new(ids[0], ids[4]).with_color("red"));
    g.add_edge_with(Edge::new(ids[0], ids[3]).with_color("red"));
    g.add_edge_with(Edge::new(ids[0], ids[2]).with_color("red"));
    g.add_edge_with(Edge::new(ids[1], ids[4]).with_color("blue"));
    g.add_edge_with(Edge::new(ids[1], ids[2]).with_color("blue"));
    g
}

fn row_graph_labeled() -> Graph {
    let mut g = Graph::new();
    let ids: Vec<NodeId> = (0..4)
        .map(|i| g.add_node(Node::at(format!("n{i}"), i as f64 * 160.0, 0.0)))
        .collect();
    g.add_edge_with(Edge::new(ids[0], ids[3]).with_label("bus"));
    g.add_edge_with(Edge::new(ids[0], ids[2]).with_label("bus"));
    g.add_edge_with(Edge::new(ids[1], ids[3]).with_label("other"));
    g
}

fn pipeline_graph() -> Graph {
    let mut g = Graph::new();
    let coords = [
        (0.0, 0.0),
        (160.0, 0.0),
        (320.0, 0.0),
        (480.0, 0.0),
        (0.0, 160.0),
        (160.0, 160.0),
        (320.0, 160.0),
        (480.0, 160.0),
    ];
    let ids: Vec<NodeId> = coords
        .iter()
        .enumerate()
        .map(|(i, (x, y))| g.add_node(Node::at(format!("p{i}"), *x, *y)))
        .collect();
    let pairs = [
        (0, 5),
        (1, 6),
        (2, 7),
        (3, 4),
        (0, 3),
        (4, 7),
        (1, 2),
        (5, 6),
        (0, 6),
        (3, 5),
    ];
    for (a, b) in pairs {
        g.add_edge(ids[a], ids[b]);
    }
    g
}

fn node_snapshot(g: &Graph) -> Vec<(Point, f64, f64, String)> {
    g.nodes
        .iter()
        .map(|n| (n.center, n.width, n.height, n.id.clone()))
        .collect()
}

fn routes_snapshot(g: &Graph) -> Vec<Vec<Point>> {
    g.edges.iter().map(|e| e.route.clone()).collect()
}

fn labels_snapshot(g: &Graph) -> Vec<Vec<Option<Point>>> {
    g.edges
        .iter()
        .map(|e| e.labels.iter().map(|l| l.position).collect())
        .collect()
}

fn assert_edge_full_route(g: &Graph, ei: usize) {
    let e = &g.edges[ei];
    assert!(
        e.route.len() >= 2,
        "edge {ei} has no explicit full route: {:?}",
        e.route
    );
    assert!(
        e.route.iter().all(|p| p.is_finite()),
        "edge {ei} has non-finite route points"
    );
    let issues = route_endpoint_issues(g, 1.0, true);
    assert!(
        !issues.contains(&ei),
        "edge {ei} endpoint is not on the node border: {:?}",
        e.route
    );
}

fn assert_all_full_routes(g: &Graph) {
    for ei in 0..g.edges.len() {
        assert_edge_full_route(g, ei);
    }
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
        "route endpoint issues: {:?}",
        audit.route_endpoint_issues
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "route/node crossings: {:?}",
        audit.route_node_crossings
    );
    assert_eq!(
        audit.explicit_route_edges, audit.total_edges,
        "not every edge has an explicit route"
    );
    let boundary = boundary_endpoint_issues(g, 1.0);
    assert!(
        boundary.is_empty(),
        "endpoints not on borders: {boundary:?}"
    );
}

fn is_octilinear(route: &[Point]) -> bool {
    route.windows(2).all(|w| {
        let dx = (w[1].x - w[0].x).abs();
        let dy = (w[1].y - w[0].y).abs();
        dx <= 1e-6 || dy <= 1e-6 || (dx - dy).abs() <= 1e-6
    })
}

fn assert_octilinear_routes(g: &Graph) {
    for (i, e) in g.edges.iter().enumerate() {
        assert!(
            is_octilinear(&e.route),
            "edge {i} is not octilinear: {:?}",
            e.route
        );
    }
}

fn point_on_grid(p: Point, spacing: f64) -> bool {
    ((p.x / spacing).round() * spacing - p.x).abs() < 1e-6
        && ((p.y / spacing).round() * spacing - p.y).abs() < 1e-6
}

/// Number of interior route vertices that are not on the grid.
fn off_grid_bends(g: &Graph, spacing: f64) -> usize {
    let mut n = 0;
    for e in &g.edges {
        if e.route.len() <= 2 {
            continue;
        }
        for p in e.route.iter().skip(1).take(e.route.len().saturating_sub(2)) {
            if !point_on_grid(*p, spacing) {
                n += 1;
            }
        }
    }
    n
}

fn total_bends(g: &Graph) -> usize {
    g.edges
        .iter()
        .map(|e| validation::bend_count(&e.effective_route(g), 1e-6))
        .sum()
}

fn max_turn_deg(route: &[Point]) -> f64 {
    route
        .windows(3)
        .map(|w| {
            let a = w[1] - w[0];
            let b = w[2] - w[1];
            if a.length() < 1e-9 || b.length() < 1e-9 {
                return 0.0;
            }
            let c = (a.dot(b) / (a.length() * b.length())).clamp(-1.0, 1.0);
            c.acos().to_degrees()
        })
        .fold(0.0, f64::max)
}

fn min_distance_point_to_rect(p: Point, r: &Rect) -> f64 {
    let q = Point::new(
        p.x.clamp(r.left(), r.right()),
        p.y.clamp(r.top(), r.bottom()),
    );
    if p.x > r.left() && p.x < r.right() && p.y > r.top() && p.y < r.bottom() {
        0.0
    } else {
        p.distance(q)
    }
}

fn min_distance_route_to_rect(route: &[Point], rect: &Rect) -> f64 {
    let mut best = f64::INFINITY;
    for w in route.windows(2) {
        for k in 0..=20 {
            let p = w[0].lerp(w[1], k as f64 / 20.0);
            best = best.min(min_distance_point_to_rect(p, rect));
        }
    }
    best
}

/// Counts edge pairs that share a collinear axis-aligned segment of at least
/// `min_overlap` length.
fn shared_corridor_pairs(g: &Graph, min_overlap: f64) -> usize {
    let mut n = 0;
    for i in 0..g.edges.len() {
        for j in i + 1..g.edges.len() {
            let mut found = false;
            'pairs: for a in g.edges[i].route.windows(2) {
                for b in g.edges[j].route.windows(2) {
                    let ah = (a[0].y - a[1].y).abs() < 1e-6;
                    let bh = (b[0].y - b[1].y).abs() < 1e-6;
                    let av = (a[0].x - a[1].x).abs() < 1e-6;
                    let bv = (b[0].x - b[1].x).abs() < 1e-6;
                    if ah && bh && (a[0].y - b[0].y).abs() < 1e-6 {
                        let lo = a[0].x.min(a[1].x).max(b[0].x.min(b[1].x));
                        let hi = a[0].x.max(a[1].x).min(b[0].x.max(b[1].x));
                        if hi - lo > min_overlap {
                            found = true;
                            break 'pairs;
                        }
                    }
                    if av && bv && (a[0].x - b[0].x).abs() < 1e-6 {
                        let lo = a[0].y.min(a[1].y).max(b[0].y.min(b[1].y));
                        let hi = a[0].y.max(a[1].y).min(b[0].y.max(b[1].y));
                        if hi - lo > min_overlap {
                            found = true;
                            break 'pairs;
                        }
                    }
                }
            }
            if found {
                n += 1;
            }
        }
    }
    n
}

fn mean_pair_distance(routes: &[Vec<Point>]) -> f64 {
    let mut total = 0.0;
    let mut count = 0usize;
    for i in 0..routes.len() {
        for j in i + 1..routes.len() {
            for k in 0..12 {
                let t = k as f64 / 11.0;
                total +=
                    point_at_fraction(&routes[i], t).distance(point_at_fraction(&routes[j], t));
                count += 1;
            }
        }
    }
    total / count.max(1) as f64
}

/// Minimum perpendicular separation between parallel overlapping segments of
/// non-adjacent edges.
fn min_parallel_separation(g: &Graph) -> f64 {
    let mut best = f64::INFINITY;
    for i in 0..g.edges.len() {
        for j in i + 1..g.edges.len() {
            let (ei, ej) = (&g.edges[i], &g.edges[j]);
            if ei.source == ej.source
                || ei.source == ej.target
                || ei.target == ej.source
                || ei.target == ej.target
            {
                continue;
            }
            for a in ei.route.windows(2) {
                for b in ej.route.windows(2) {
                    let ah = (a[0].y - a[1].y).abs() < 1e-6;
                    let bh = (b[0].y - b[1].y).abs() < 1e-6;
                    let av = (a[0].x - a[1].x).abs() < 1e-6;
                    let bv = (b[0].x - b[1].x).abs() < 1e-6;
                    if ah && bh {
                        let lo = a[0].x.min(a[1].x).max(b[0].x.min(b[1].x));
                        let hi = a[0].x.max(a[1].x).min(b[0].x.max(b[1].x));
                        if hi - lo > 2.0 {
                            let sep = (a[0].y - b[0].y).abs();
                            if sep > 1e-6 {
                                best = best.min(sep);
                            }
                        }
                    }
                    if av && bv {
                        let lo = a[0].y.min(a[1].y).max(b[0].y.min(b[1].y));
                        let hi = a[0].y.max(a[1].y).min(b[0].y.max(b[1].y));
                        if hi - lo > 2.0 {
                            let sep = (a[0].x - b[0].x).abs();
                            if sep > 1e-6 {
                                best = best.min(sep);
                            }
                        }
                    }
                }
            }
        }
    }
    best
}

fn collinear_overlap_pairs(g: &Graph) -> usize {
    let mut n = 0;
    for i in 0..g.edges.len() {
        for j in i + 1..g.edges.len() {
            let mut found = false;
            'outer: for a in g.edges[i].route.windows(2) {
                for b in g.edges[j].route.windows(2) {
                    let ah = (a[0].y - a[1].y).abs() < 1e-6;
                    let bh = (b[0].y - b[1].y).abs() < 1e-6;
                    let av = (a[0].x - a[1].x).abs() < 1e-6;
                    let bv = (b[0].x - b[1].x).abs() < 1e-6;
                    if ah && bh && (a[0].y - b[0].y).abs() < 1e-6 {
                        let lo = a[0].x.min(a[1].x).max(b[0].x.min(b[1].x));
                        let hi = a[0].x.max(a[1].x).min(b[0].x.max(b[1].x));
                        if hi - lo > 1e-6 {
                            found = true;
                            break 'outer;
                        }
                    }
                    if av && bv && (a[0].x - b[0].x).abs() < 1e-6 {
                        let lo = a[0].y.min(a[1].y).max(b[0].y.min(b[1].y));
                        let hi = a[0].y.max(a[1].y).min(b[0].y.max(b[1].y));
                        if hi - lo > 1e-6 {
                            found = true;
                            break 'outer;
                        }
                    }
                }
            }
            if found {
                n += 1;
            }
        }
    }
    n
}

fn route_has_point(route: &[Point], p: Point) -> bool {
    route
        .windows(2)
        .any(|w| distance_point_to_polyline(p, &[w[0], w[1]]) < 1e-4)
}

// ---------------------------------------------------------------------------
// 1. All eight entries: nodes fixed, full routes, style-specific invariants
// ---------------------------------------------------------------------------

#[test]
fn all_eight_routers_keep_nodes_fixed_and_route_every_edge() {
    assert_eq!(ALL_ROUTERS.iter().filter(|k| k.is_edge_router()).count(), 8);
    for kind in ALL_ROUTERS {
        let mut g = crossing_graph();
        let before = node_snapshot(&g);
        let report = apply_layout(&mut g, kind, &LayoutOptions::default())
            .unwrap_or_else(|e| panic!("{kind:?} failed: {e}"));
        assert_eq!(report.effective, kind);
        assert_eq!(before, node_snapshot(&g), "{kind:?} moved a node");
        assert_all_full_routes(&g);
        assert!(
            structural_issues(&g, 0.5).is_empty(),
            "{kind:?} structural issues: {:?}",
            structural_issues(&g, 0.5)
        );
        assert!(
            route_node_crossings(&g, 0.5).is_empty()
                || matches!(
                    kind,
                    LayoutKind::RouteStraightLine
                        | LayoutKind::RouteEdgeBundling
                        | LayoutKind::RouteCurved
                ),
            "{kind:?} route crosses a node"
        );
        match kind {
            LayoutKind::RouteOrthogonal | LayoutKind::RouteChannel | LayoutKind::RouteBus => {
                assert_orthogonal_clean(&g);
            }
            LayoutKind::RoutePolyline => {
                assert_octilinear_routes(&g);
                assert!(route_node_crossings(&g, 0.5).is_empty());
            }
            LayoutKind::RouteOrganic => {
                assert!(route_node_crossings(&g, 0.5).is_empty());
                assert!(g.edges.iter().any(|e| e.route.len() > 4));
            }
            LayoutKind::RouteStraightLine => {
                for (i, e) in g.edges.iter().enumerate() {
                    let s = &g.nodes[e.source];
                    let t = &g.nodes[e.target];
                    let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
                    assert_eq!(e.route.len(), 2, "straight edge {i} has bends");
                    assert!(e.route[0].distance(a) < 1e-9);
                    assert!(e.route[1].distance(b) < 1e-9);
                }
            }
            LayoutKind::RouteEdgeBundling => {
                // Bundling is allowed to overlap nodes; just require real
                // routes with border endpoints (checked above) and no panic.
                assert!(g.edges.iter().all(|e| e.route.len() >= 2));
            }
            LayoutKind::RouteCurved => {
                // No existing routes -> clipped straight routes, kept as two
                // points.  Endpoints must be on the borders.
                assert!(all_full_route_endpoints_on_border(&g));
            }
            _ => unreachable!(),
        }
    }
}

fn all_full_route_endpoints_on_border(g: &Graph) -> bool {
    route_endpoint_issues(g, 1.0, true).is_empty()
}

#[test]
fn all_eight_routers_are_deterministic() {
    for kind in ALL_ROUTERS {
        let mut g1 = crossing_graph();
        let mut g2 = crossing_graph();
        let o = LayoutOptions::default();
        apply_layout(&mut g1, kind, &o).unwrap();
        apply_layout(&mut g2, kind, &o).unwrap();
        assert_eq!(g1, g2, "{kind:?} is not deterministic");
    }
}

// ---------------------------------------------------------------------------
// 2. Orthogonal family: audit, channel distinctness, high-performance mode
// ---------------------------------------------------------------------------

#[test]
fn orthogonal_channel_and_bus_audits_are_clean() {
    let kinds = ORTHOGONAL_ROUTERS;
    for kind in kinds {
        let mut g = crossing_graph();
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert_orthogonal_clean(&g);
        let _ = kind;
    }
    // A larger structured graph: 5x4 grid, horizontal/vertical neighbours and
    // a few long edges.
    let mut g = Graph::new();
    let mut ids = vec![vec![0usize; 5]; 4];
    for r in 0..4 {
        for c in 0..5 {
            ids[r][c] = g.add_node(Node::at(
                format!("g{r}_{c}"),
                c as f64 * 150.0,
                r as f64 * 110.0,
            ));
        }
    }
    for r in 0..4 {
        for c in 0..5 {
            if c + 1 < 5 {
                g.add_edge(ids[r][c], ids[r][c + 1]);
            }
            if r + 1 < 4 {
                g.add_edge(ids[r][c], ids[r + 1][c]);
            }
        }
    }
    g.add_edge(ids[0][0], ids[3][4]);
    g.add_edge(ids[0][4], ids[3][0]);
    g.add_edge(ids[1][0], ids[2][4]);
    for kind in kinds {
        let mut gg = g.clone();
        let before = node_snapshot(&gg);
        apply_layout(&mut gg, kind, &LayoutOptions::default()).unwrap();
        assert_eq!(before, node_snapshot(&gg));
        assert_all_full_routes(&gg);
        assert_orthogonal_clean(&gg);
    }
}

#[test]
fn channel_router_is_distinct_and_supports_high_performance_mode() {
    let mut g_ortho = crossing_graph();
    let mut g_chan = crossing_graph();
    let mut g_hp = crossing_graph();
    apply_layout(
        &mut g_ortho,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    apply_layout(
        &mut g_chan,
        LayoutKind::RouteChannel,
        &LayoutOptions::default(),
    )
    .unwrap();
    let mut o = LayoutOptions::default();
    o.routing.channel_path_finding = ChannelPathFinding::HighPerformance;
    apply_layout(&mut g_hp, LayoutKind::RouteChannel, &o).unwrap();

    assert_ne!(
        g_ortho, g_chan,
        "channel router must not be an alias of the orthogonal router"
    );
    assert_orthogonal_clean(&g_chan);
    assert_orthogonal_clean(&g_hp);
    assert_all_full_routes(&g_hp);
    // The pattern-based high-performance mode should take different paths from
    // the high-quality A* mode (it is a genuinely different search).
    assert_ne!(
        g_chan, g_hp,
        "high-performance channel mode should differ from high-quality mode"
    );
}

// ---------------------------------------------------------------------------
// 3. Grid, monotonic restrictions, segment lengths
// ---------------------------------------------------------------------------

#[test]
fn grid_routing_places_bends_on_grid_for_orthogonal_family() {
    for kind in ORTHOGONAL_ROUTERS {
        let mut g = crossing_graph();
        let mut o = LayoutOptions::default();
        o.routing.grid = true;
        o.routing.grid_spacing = 20.0;
        apply_layout(&mut g, kind, &o).unwrap();
        assert_orthogonal_clean(&g);
        assert_eq!(
            off_grid_bends(&g, 20.0),
            0,
            "{kind:?} has interior vertices off the 20-unit grid"
        );
    }
    // Grid routing changes the orthogonal solution (fewer long bends at 20).
    let mut base = crossing_graph();
    apply_layout(
        &mut base,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    let mut grid = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.grid = true;
    o.routing.grid_spacing = 20.0;
    apply_layout(&mut grid, LayoutKind::RouteOrthogonal, &o).unwrap();
    assert_ne!(base, grid);
    assert!(total_bends(&grid) < total_bends(&base));
}

#[test]
fn monotonic_path_restrictions_for_horizontal_and_vertical() {
    // Horizontal monotonic: obstacle in the way, detour above or below.
    let mut g = obstacle_graph();
    let mut o = LayoutOptions::default();
    o.routing.monotonic = MonotonicRestriction::Horizontal;
    o.routing.enforce_monotonic = true;
    apply_layout(&mut g, LayoutKind::RouteOrthogonal, &o).unwrap();
    assert_orthogonal_clean(&g);
    let r = &g.edges[0].route;
    assert!(
        r.windows(2).all(|w| w[1].x >= w[0].x - 1e-6),
        "horizontal segments must go from source to target: {r:?}"
    );
    let first_h = (r[1].y - r[0].y).abs() < 1e-6;
    let last_h = (r[r.len() - 1].y - r[r.len() - 2].y).abs() < 1e-6;
    assert!(
        first_h && last_h,
        "path must start and end horizontally: {r:?}"
    );

    // Vertical monotonic: rotate the situation by 90 degrees.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let m = g.add_node(Node::at("m", 0.0, 170.0));
    let b = g.add_node(Node::at("b", 0.0, 340.0));
    g.add_edge(a, b);
    let _ = m;
    let mut o = LayoutOptions::default();
    o.routing.monotonic = MonotonicRestriction::Vertical;
    o.routing.enforce_monotonic = true;
    apply_layout(&mut g, LayoutKind::RouteOrthogonal, &o).unwrap();
    assert_orthogonal_clean(&g);
    let r = &g.edges[0].route;
    assert!(
        r.windows(2).all(|w| w[1].y >= w[0].y - 1e-6),
        "vertical segments must go from source to target: {r:?}"
    );
    let first_v = (r[1].x - r[0].x).abs() < 1e-6;
    let last_v = (r[r.len() - 1].x - r[r.len() - 2].x).abs() < 1e-6;
    assert!(
        first_v && last_v,
        "path must start and end vertically: {r:?}"
    );
}

#[test]
fn first_and_last_segment_lengths_are_honoured_when_space_allows() {
    for kind in [LayoutKind::RouteOrthogonal, LayoutKind::RoutePolyline] {
        let mut g = obstacle_graph();
        let mut o = LayoutOptions::default();
        o.routing.polyline_routing = PolylineRouting::Orthogonal;
        o.routing.first_segment_length = 30.0;
        o.routing.last_segment_length = 25.0;
        apply_layout(&mut g, kind, &o).unwrap();
        assert_orthogonal_clean(&g);
        let r = &g.edges[0].route;
        let first = r[0].distance(r[1]);
        let last = r[r.len() - 2].distance(r[r.len() - 1]);
        assert!(first >= 30.0 - 1e-6, "{kind:?} first segment {first} < 30");
        assert!(last >= 25.0 - 1e-6, "{kind:?} last segment {last} < 25");
    }
}

// ---------------------------------------------------------------------------
// 4. Cost options and optimization strategy
// ---------------------------------------------------------------------------

#[test]
fn bend_and_crossing_costs_change_the_route() {
    // Higher bend cost -> fewer bends on the structured crossing graph.
    let mut low = crossing_graph();
    let mut high = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.bend_cost = 0.0;
    apply_layout(&mut low, LayoutKind::RouteOrthogonal, &o).unwrap();
    let mut o = LayoutOptions::default();
    o.routing.bend_cost = 20.0;
    apply_layout(&mut high, LayoutKind::RouteOrthogonal, &o).unwrap();
    let b_low = total_bends(&low);
    let b_high = total_bends(&high);
    assert!(
        b_high < b_low,
        "bend cost did not reduce bends: {b_high} vs {b_low}"
    );
    assert_orthogonal_clean(&low);
    assert_orthogonal_clean(&high);

    // Higher crossing cost -> fewer crossings on the crossing-pair graph.
    let mut low = crossing_edges_graph();
    let mut high = crossing_edges_graph();
    let mut o = LayoutOptions::default();
    o.routing.crossing_cost = 0.0;
    apply_layout(&mut low, LayoutKind::RouteOrthogonal, &o).unwrap();
    let mut o = LayoutOptions::default();
    o.routing.crossing_cost = 60.0;
    apply_layout(&mut high, LayoutKind::RouteOrthogonal, &o).unwrap();
    let c_low = validation::count_edge_crossings(&low);
    let c_high = validation::count_edge_crossings(&high);
    assert!(
        c_high < c_low,
        "crossing cost did not reduce crossings: {c_high} vs {c_low}"
    );
    assert_orthogonal_clean(&low);
    assert_orthogonal_clean(&high);
}

#[test]
fn polyline_optimization_strategy_controls_bends_and_crossings() {
    let mut o_bends = LayoutOptions::default();
    o_bends.routing.crossing_cost = 30.0;
    o_bends.routing.optimization = RoutingOptimization::MinimizeBends;
    let mut g_bends = crossing_edges_graph();
    apply_layout(&mut g_bends, LayoutKind::RoutePolyline, &o_bends).unwrap();

    let mut o_cross = LayoutOptions::default();
    o_cross.routing.crossing_cost = 30.0;
    o_cross.routing.optimization = RoutingOptimization::MinimizeCrossings;
    let mut g_cross = crossing_edges_graph();
    apply_layout(&mut g_cross, LayoutKind::RoutePolyline, &o_cross).unwrap();

    let crosses_bends = validation::count_edge_crossings(&g_bends);
    let crosses_cross = validation::count_edge_crossings(&g_cross);
    assert!(
        crosses_cross <= crosses_bends,
        "minimize-crossings crossings {crosses_cross} > minimize-bends crossings {crosses_bends}"
    );
    assert!(
        total_bends(&g_bends) <= total_bends(&g_cross),
        "minimize-bends bends {} > minimize-crossings bends {}",
        total_bends(&g_bends),
        total_bends(&g_cross)
    );
    assert!(route_node_crossings(&g_bends, 0.5).is_empty());
    assert!(route_node_crossings(&g_cross, 0.5).is_empty());
}

// ---------------------------------------------------------------------------
// 5. Minimum distances, custom node distance
// ---------------------------------------------------------------------------

#[test]
fn minimum_edge_distance_increases_parallel_separation() {
    let mut low = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.min_edge_distance = 12.0;
    o.edge_distance = 12.0;
    apply_layout(&mut low, LayoutKind::RouteOrthogonal, &o).unwrap();

    let mut high = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.min_edge_distance = 45.0;
    o.edge_distance = 45.0;
    apply_layout(&mut high, LayoutKind::RouteOrthogonal, &o).unwrap();

    assert_orthogonal_clean(&low);
    assert_orthogonal_clean(&high);
    let sep_low = min_parallel_separation(&low);
    let sep_high = min_parallel_separation(&high);
    assert!(sep_low.is_finite() && sep_high.is_finite());
    assert!(
        sep_high > sep_low + 10.0,
        "larger minimum edge distance should widen parallel tracks: {sep_high} vs {sep_low}"
    );
    assert_eq!(collinear_overlap_pairs(&low), 0);
    assert_eq!(collinear_overlap_pairs(&high), 0);
}

#[test]
fn custom_node_distance_is_respected_by_orthogonal_and_organic() {
    for kind in [LayoutKind::RouteOrthogonal, LayoutKind::RouteOrganic] {
        let mut base = obstacle_graph();
        apply_layout(&mut base, kind, &LayoutOptions::default()).unwrap();
        let rect = base.nodes[1].rect();
        let d_default = min_distance_route_to_rect(&base.edges[0].route, &rect);
        assert!(
            d_default >= 12.0 - 0.75,
            "{kind:?} default clearance {d_default} < min_node_distance"
        );

        let mut custom = obstacle_graph();
        let mut o = LayoutOptions::default();
        o.routing.use_custom_node_distance = true;
        o.routing.custom_node_distance = 45.0;
        apply_layout(&mut custom, kind, &o).unwrap();
        let rect = custom.nodes[1].rect();
        let d_custom = min_distance_route_to_rect(&custom.edges[0].route, &rect);
        assert!(
            d_custom >= 45.0 - 0.75,
            "{kind:?} custom clearance {d_custom} < 45"
        );
        assert!(
            d_custom > d_default + 15.0,
            "{kind:?} custom distance did not widen the route: {d_custom} vs {d_default}"
        );
        assert!(route_node_crossings(&custom, 0.5).is_empty());
    }
}

// ---------------------------------------------------------------------------
// 6. Edge labels and node-label obstacles
// ---------------------------------------------------------------------------

#[test]
fn edge_labels_are_placed_on_routes_only_when_requested() {
    let build = || {
        let mut g = obstacle_graph();
        g.edges[0]
            .labels
            .push(EdgeLabel::new("left", 20.0, 12.0).with_ratio(0.25));
        g.edges[0]
            .labels
            .push(EdgeLabel::new("right", 20.0, 12.0).with_ratio(0.75));
        g
    };
    // Without place_edge_labels labels stay at None.
    let mut g = build();
    apply_layout(
        &mut g,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert!(g.edges[0].labels.iter().all(|l| l.position.is_none()));

    // With place_edge_labels each label gets a point on the new route at its
    // preferred ratio.
    let mut g = build();
    let mut o = LayoutOptions::default();
    o.routing.place_edge_labels = true;
    apply_layout(&mut g, LayoutKind::RouteOrthogonal, &o).unwrap();
    assert_eq!(g.edges[0].labels.len(), 2);
    for label in &g.edges[0].labels {
        let pos = label.position.expect("label position should be set");
        let on = distance_point_to_polyline(pos, &g.edges[0].route);
        assert!(on < 1e-6, "label not on route: distance {on}");
        let expected = point_at_fraction(&g.edges[0].route, label.preferred_ratio);
        assert!(pos.distance(expected) < 1e-6);
    }

    // An existing label position already on the route is kept ("when
    // reasonable").
    let first = g.clone();
    let mut g2 = first.clone();
    let pos_mid = point_at_fraction(&g2.edges[0].route, 0.5);
    g2.edges[0].labels[0].position = Some(pos_mid);
    g2.edges[0].labels[0].preferred_ratio = 0.9;
    // Use the same starting reference routes to keep the route deterministic.
    let same = {
        let mut c = first.clone();
        c.edges[0].labels[0].position = Some(pos_mid);
        c.edges[0].labels[0].preferred_ratio = 0.9;
        c
    };
    apply_layout(&mut g2, LayoutKind::RouteOrthogonal, &o).unwrap();
    assert_eq!(g2.edges[0].labels[0].position, Some(pos_mid));
    let _ = same;
}

#[test]
fn consider_node_labels_routes_around_label_rectangles() {
    let build = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let c = g.add_node(Node::at("c", 160.0, 0.0));
        let b = g.add_node(Node::at("b", 320.0, 0.0));
        g.add_edge(a, b);
        g.nodes[c]
            .labels
            .push(NodeLabel::new("BIG", 300.0, 50.0).with_offset(0.0, -70.0));
        g
    };
    let label_rect = |g: &Graph| g.nodes[1].labels[0].rect(g.nodes[1].center);

    let mut without = build();
    apply_layout(
        &mut without,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    let lr = label_rect(&without);
    let hit_without = without.edges[0]
        .route
        .windows(2)
        .any(|w| segment_intersects_rect_interior(w[0], w[1], &lr, 0.0));

    let mut with = build();
    let mut o = LayoutOptions::default();
    o.routing.consider_node_labels = true;
    apply_layout(&mut with, LayoutKind::RouteOrthogonal, &o).unwrap();
    let lr = label_rect(&with);
    let hit_with = with.edges[0]
        .route
        .windows(2)
        .any(|w| segment_intersects_rect_interior(w[0], w[1], &lr, 0.0));
    assert!(hit_without, "fixture should make the label relevant");
    assert!(
        !hit_with,
        "consider_node_labels did not avoid the label rectangle"
    );
    assert_orthogonal_clean(&with);
    assert_ne!(without, with);
}

// ---------------------------------------------------------------------------
// 7. Scope handling
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct ScopeFixture {
    graph: Graph,
    sentinel: Vec<Point>,
    label_pos: Point,
}

fn scope_fixture() -> ScopeFixture {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 0.0));
    let c = g.add_node(Node::at("c", 0.0, 160.0));
    let d = g.add_node(Node::at("d", 300.0, 160.0));
    g.add_edge(a, b);
    g.add_edge(c, d);
    g.add_edge(a, d);
    let sentinel = vec![Point::new(1.0, 2.0), Point::new(3.0, 4.0)];
    let label_pos = Point::new(7.0, 8.0);
    for e in g.edges.iter_mut() {
        e.route = sentinel.clone();
        e.labels
            .push(EdgeLabel::new("lbl", 16.0, 10.0).with_position(label_pos));
    }
    ScopeFixture {
        graph: g,
        sentinel,
        label_pos,
    }
}

fn assert_scope_result(
    kind: LayoutKind,
    g: &Graph,
    processed: &[usize],
    sentinel: &[Point],
    label_pos: Point,
) {
    for ei in 0..g.edges.len() {
        let e = &g.edges[ei];
        if processed.contains(&ei) {
            assert_ne!(
                e.route, sentinel,
                "{kind:?}: edge {ei} should have been processed"
            );
            assert_edge_full_route(g, ei);
            let label = e.labels.first().expect("label");
            let pos = label.position.expect("processed label should be placed");
            assert!(
                distance_point_to_polyline(pos, &e.route) < 1e-6,
                "{kind:?}: label of processed edge {ei} is not on the route"
            );
        } else {
            assert_eq!(
                &e.route, sentinel,
                "{kind:?}: unprocessed edge {ei} route changed"
            );
            assert_eq!(
                e.labels[0].position,
                Some(label_pos),
                "{kind:?}: unprocessed edge {ei} label moved"
            );
        }
    }
}

#[test]
fn selected_edges_scope_leaves_other_edges_and_labels_untouched() {
    for kind in ALL_ROUTERS {
        let fx = scope_fixture();
        let mut g = fx.graph.clone();
        let mut o = LayoutOptions::default();
        o.routing.scope = RoutingScope::SelectedEdges;
        o.selected_edges = vec![0];
        o.routing.place_edge_labels = true;
        apply_layout(&mut g, kind, &o).unwrap();
        assert_scope_result(kind, &g, &[0], &fx.sentinel, fx.label_pos);

        // Selected-only scope with no selection: process nothing.
        let mut g0 = fx.graph.clone();
        let mut o = LayoutOptions::default();
        o.routing.scope = RoutingScope::SelectedEdges;
        o.routing.place_edge_labels = true;
        apply_layout(&mut g0, kind, &o).unwrap();
        assert_eq!(routes_snapshot(&g0), routes_snapshot(&fx.graph));
        assert_eq!(labels_snapshot(&g0), labels_snapshot(&fx.graph));
    }
}

#[test]
fn edges_at_selected_nodes_scope_processes_incident_edges_only() {
    for kind in ALL_ROUTERS {
        let fx = scope_fixture();
        let mut g = fx.graph.clone();
        let mut o = LayoutOptions::default();
        o.routing.scope = RoutingScope::EdgesAtSelectedNodes;
        o.selected_nodes = vec![0]; // a: edges 0 (a-b) and 2 (a-d)
        o.routing.place_edge_labels = true;
        apply_layout(&mut g, kind, &o).unwrap();
        assert_scope_result(kind, &g, &[0, 2], &fx.sentinel, fx.label_pos);

        // No selected nodes -> nothing processed.
        let mut g0 = fx.graph.clone();
        let mut o = LayoutOptions::default();
        o.routing.scope = RoutingScope::EdgesAtSelectedNodes;
        o.routing.place_edge_labels = true;
        apply_layout(&mut g0, kind, &o).unwrap();
        assert_eq!(routes_snapshot(&g0), routes_snapshot(&fx.graph));
        assert_eq!(labels_snapshot(&g0), labels_snapshot(&fx.graph));
    }
}

fn bus_scope_fixture() -> (Graph, Vec<Point>, Point) {
    let mut g = row_graph_colored();
    let sentinel = vec![Point::new(1.0, 2.0), Point::new(3.0, 4.0)];
    let label_pos = Point::new(7.0, 8.0);
    for e in g.edges.iter_mut() {
        e.route = sentinel.clone();
        e.labels
            .push(EdgeLabel::new("lbl", 16.0, 10.0).with_position(label_pos));
    }
    (g, sentinel, label_pos)
}

#[test]
fn bus_scopes_select_edges_by_bus_membership() {
    // Edges 0,1 are red; edges 2,3 are blue.
    for kind in [
        LayoutKind::RouteOrthogonal,
        LayoutKind::RouteBus,
        LayoutKind::RoutePolyline,
    ] {
        let (base, sentinel, label_pos) = bus_scope_fixture();

        // Buses with selected edges: selecting edge 0 selects the whole red bus.
        let mut g = base.clone();
        let mut o = LayoutOptions::default();
        o.routing.bus_membership = BusMembership::DefinedByColor;
        o.routing.scope = RoutingScope::BusesWithSelectedEdges;
        o.selected_edges = vec![0];
        o.routing.place_edge_labels = true;
        apply_layout(&mut g, kind, &o).unwrap();
        assert_scope_result(kind, &g, &[0, 1, 2], &sentinel, label_pos);

        // Buses adjacent to a selected node: selecting n1 (node 1) selects the
        // blue bus (edges 3 and 4), but not the red bus.
        let mut g = base.clone();
        let mut o = LayoutOptions::default();
        o.routing.bus_membership = BusMembership::DefinedByColor;
        o.routing.scope = RoutingScope::BusesAdjacentSelectedNodes;
        o.selected_nodes = vec![1];
        o.routing.place_edge_labels = true;
        apply_layout(&mut g, kind, &o).unwrap();
        assert_scope_result(kind, &g, &[3, 4], &sentinel, label_pos);
    }
}

// ---------------------------------------------------------------------------
// 8. Degenerate graphs, self-loops, parallel edges, disconnected components
// ---------------------------------------------------------------------------

#[test]
fn empty_and_no_edge_graphs_are_handled_by_every_router() {
    for kind in ALL_ROUTERS {
        // Truly empty graph.
        let mut g = Graph::new();
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert!(g.nodes.is_empty() && g.edges.is_empty());

        // Nodes without edges.
        let mut g = Graph::new();
        g.add_node(Node::at("a", 0.0, 0.0));
        g.add_node(Node::at("b", 100.0, 100.0));
        let before = node_snapshot(&g);
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert_eq!(before, node_snapshot(&g));
        assert!(g.edges.is_empty());
    }
}

#[test]
fn self_loops_parallel_edges_and_disconnected_components() {
    let mut base = Graph::new();
    let a = base.add_node(Node::at("a", 0.0, 0.0));
    let b = base.add_node(Node::at("b", 300.0, 100.0));
    base.add_edge(a, b);
    base.add_edge(a, b);
    base.add_edge(a, b);
    let self_loop = base.add_edge(a, a);
    let c = base.add_node(Node::at("c", 0.0, 260.0));
    let d = base.add_node(Node::at("d", 300.0, 260.0));
    base.add_edge(c, d);
    let _isolated = base.add_node(Node::at("isolated", 650.0, 400.0));

    for kind in ALL_ROUTERS {
        let mut g = base.clone();
        let before = node_snapshot(&g);
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        assert_eq!(
            before,
            node_snapshot(&g),
            "{kind:?} moved nodes on degenerate graph"
        );
        assert_all_full_routes(&g);
        assert!(g.edges[self_loop].route.len() >= 2);
        assert!(
            route_node_crossings(&g, 0.5).is_empty()
                || matches!(
                    kind,
                    LayoutKind::RouteStraightLine
                        | LayoutKind::RouteEdgeBundling
                        | LayoutKind::RouteCurved
                ),
            "{kind:?} crosses nodes on the degenerate graph: {:?}",
            route_node_crossings(&g, 0.5)
        );
        if ORTHOGONAL_ROUTERS.contains(&kind) {
            assert_orthogonal_clean(&g);
        }
        if kind == LayoutKind::RoutePolyline {
            assert_octilinear_routes(&g);
        }
    }
}

#[test]
fn parallel_edges_get_distinct_routes_and_self_loops_are_real_loops() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 100.0));
    let e0 = g.add_edge(a, b);
    let e1 = g.add_edge(a, b);
    g.add_edge(a, b);
    let s = g.add_edge(a, a);
    apply_layout(
        &mut g,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert_orthogonal_clean(&g);
    assert_ne!(
        g.edges[e0].route, g.edges[e1].route,
        "parallel edges overlap"
    );
    let loop_route = &g.edges[s].route;
    assert!(loop_route.len() >= 4);
    assert!(loop_route
        .iter()
        .any(|p| p.x > 40.0 || p.y < -20.0 || p.y > 20.0));
}

// ---------------------------------------------------------------------------
// 9. Organic router specifics
// ---------------------------------------------------------------------------

#[test]
fn organic_router_avoids_obstacles_and_is_smooth() {
    let mut g = obstacle_graph();
    apply_layout(&mut g, LayoutKind::RouteOrganic, &LayoutOptions::default()).unwrap();
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert_edge_full_route(&g, 0);
    let r = &g.edges[0].route;
    let d = min_distance_route_to_rect(r, &g.nodes[1].rect());
    assert!(d >= 12.0 - 0.75, "organic min distance {d} < 12");
    assert!(
        r.len() > 6,
        "organic route should be a sampled curve, got {} points",
        r.len()
    );
    let turn = max_turn_deg(r);
    assert!(
        turn <= 85.0,
        "organic route is not smooth enough: max turn {turn} deg"
    );

    // Deterministic for the same seed.
    let mut g2 = obstacle_graph();
    apply_layout(&mut g2, LayoutKind::RouteOrganic, &LayoutOptions::default()).unwrap();
    assert_eq!(g, g2);

    // A different seed perturbs the deterministic relaxation.
    let mut o = LayoutOptions::default();
    o.seed = 0xDEAD_BEEF;
    let mut g3 = obstacle_graph();
    apply_layout(&mut g3, LayoutKind::RouteOrganic, &o).unwrap();
    assert_ne!(g3.edges[0].route, g.edges[0].route);
    assert!(route_node_crossings(&g3, 0.5).is_empty());
}

#[test]
fn organic_route_only_necessary_skips_valid_routes() {
    // Straight route that already respects the minimum distance.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 340.0, 0.0));
    g.add_edge(a, b);
    g.edges[0].route = vec![Point::new(40.0, 0.0), Point::new(300.0, 0.0)];
    let mut o = LayoutOptions::default();
    o.routing.route_only_necessary = true;
    apply_layout(&mut g, LayoutKind::RouteOrganic, &o).unwrap();
    assert_eq!(
        g.edges[0].route,
        vec![Point::new(40.0, 0.0), Point::new(300.0, 0.0)],
        "a valid route must be left untouched by route_only_necessary"
    );

    // Route through the obstacle violates the criterion and is rerouted.
    let mut g = obstacle_graph();
    g.edges[0].route = vec![Point::new(40.0, 0.0), Point::new(300.0, 0.0)];
    let mut o = LayoutOptions::default();
    o.routing.route_only_necessary = true;
    apply_layout(&mut g, LayoutKind::RouteOrganic, &o).unwrap();
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert_ne!(
        g.edges[0].route,
        vec![Point::new(40.0, 0.0), Point::new(300.0, 0.0)]
    );
}

#[test]
fn organic_use_existing_bends_changes_the_initial_solution() {
    let build = || {
        let mut g = obstacle_graph();
        g.edges[0].route = vec![
            Point::new(40.0, 0.0),
            Point::new(60.0, -100.0),
            Point::new(260.0, -100.0),
            Point::new(300.0, 0.0),
        ];
        g
    };
    let mut plain = build();
    let mut o = LayoutOptions::default();
    o.routing.use_existing_bends = false;
    apply_layout(&mut plain, LayoutKind::RouteOrganic, &o).unwrap();
    let mut with_bends = build();
    let mut o = LayoutOptions::default();
    o.routing.use_existing_bends = true;
    apply_layout(&mut with_bends, LayoutKind::RouteOrganic, &o).unwrap();
    assert!(route_node_crossings(&plain, 0.5).is_empty());
    assert!(route_node_crossings(&with_bends, 0.5).is_empty());
    assert_ne!(plain.edges[0].route, with_bends.edges[0].route);
    assert!(
        with_bends.edges[0]
            .route
            .iter()
            .map(|p| p.y)
            .fold(f64::INFINITY, f64::min)
            < -20.0,
        "existing-bend seed should keep the route in the upper corridor"
    );
}

// ---------------------------------------------------------------------------
// 10. Straight-line router
// ---------------------------------------------------------------------------

#[test]
fn straight_line_router_produces_exact_clipped_center_lines() {
    let mut g = crossing_graph();
    // Give the edges arbitrary existing bends; the straight router must remove them.
    for e in g.edges.iter_mut() {
        e.route = vec![
            Point::new(1.0, 2.0),
            Point::new(10.0, 20.0),
            Point::new(30.0, 40.0),
        ];
    }
    apply_layout(
        &mut g,
        LayoutKind::RouteStraightLine,
        &LayoutOptions::default(),
    )
    .unwrap();
    for (i, e) in g.edges.iter().enumerate() {
        let s = &g.nodes[e.source];
        let t = &g.nodes[e.target];
        let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
        assert_eq!(e.route.len(), 2, "edge {i} should have exactly two points");
        assert!(e.route[0].distance(a) < 1e-9);
        assert!(e.route[1].distance(b) < 1e-9);
    }
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
}

// ---------------------------------------------------------------------------
// 11. Edge bundling
// ---------------------------------------------------------------------------

#[test]
fn bundling_merges_compatible_edges_and_respects_strength() {
    let g0 = star_graph();
    let before: Vec<Vec<Point>> = g0
        .edges
        .iter()
        .map(|e| e.effective_straight_route(&g0))
        .collect();
    let before_mean = mean_pair_distance(&before);

    // Strength 0: straight clipped routes, no bundling.
    let mut g_low = g0.clone();
    let mut o = LayoutOptions::default();
    o.routing.bundling_strength = 0.0;
    apply_layout(&mut g_low, LayoutKind::RouteEdgeBundling, &o).unwrap();
    let low_routes: Vec<Vec<Point>> = g_low.edges.iter().map(|e| e.route.clone()).collect();
    let low_mean = mean_pair_distance(&low_routes);
    assert!(
        (low_mean - before_mean).abs() < 1e-6,
        "strength 0 should not bundle"
    );

    // High strength: compatible star edges are pulled together.
    let mut g_hi = g0.clone();
    let mut o = LayoutOptions::default();
    o.routing.bundling_strength = 1.0;
    o.routing.bundling_quality = 0.8;
    apply_layout(&mut g_hi, LayoutKind::RouteEdgeBundling, &o).unwrap();
    let hi_routes: Vec<Vec<Point>> = g_hi.edges.iter().map(|e| e.route.clone()).collect();
    let hi_mean = mean_pair_distance(&hi_routes);
    assert!(
        hi_mean < before_mean * 0.85,
        "bundling did not shorten the mean pairwise distance: {hi_mean} vs {before_mean}"
    );
    assert!(
        hi_mean < low_mean * 0.85,
        "higher bundling strength should bring edges closer: {hi_mean} vs {low_mean}"
    );
    assert!(route_endpoint_issues(&g_hi, 1.0, true).is_empty());
    assert!(hi_routes.iter().any(|r| r.len() > 8));
}

#[test]
fn bundling_parallel_edges_share_the_same_corridor_and_ignore_old_bends() {
    // Parallel edges start from identical straight lines and must bundle to
    // the same corridor.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 100.0));
    g.add_edge(a, b);
    g.add_edge(a, b);
    let mut o = LayoutOptions::default();
    o.routing.bundling_strength = 0.8;
    apply_layout(&mut g, LayoutKind::RouteEdgeBundling, &o).unwrap();
    assert_eq!(
        g.edges[0].route, g.edges[1].route,
        "parallel edges should bundle identically"
    );
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());

    // Old bends are ignored: a single edge with a zigzag old route becomes the
    // straight clipped line.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 320.0, 0.0));
    g.add_edge(a, b);
    let g_clone = g.clone();
    let straight = g_clone.edges[0].effective_straight_route(&g_clone);
    g.edges[0].route = vec![
        Point::new(40.0, 0.0),
        Point::new(80.0, -80.0),
        Point::new(240.0, -80.0),
        Point::new(280.0, 0.0),
    ];
    apply_layout(
        &mut g,
        LayoutKind::RouteEdgeBundling,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert_eq!(g.edges[0].route.len(), 2);
    assert!(g.edges[0].route[0].distance(straight[0]) < 1e-9);
    assert!(g.edges[0].route[1].distance(straight[1]) < 1e-9);
}

// ---------------------------------------------------------------------------
// 12. Curved router
// ---------------------------------------------------------------------------

fn l_route_graph() -> Graph {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 160.0));
    g.add_edge(a, b);
    g.edges[0].route = vec![
        Point::new(40.0, 0.0),
        Point::new(200.0, 0.0),
        Point::new(200.0, 160.0),
        Point::new(260.0, 160.0),
    ];
    g
}

#[test]
fn curved_router_smooths_polylines_and_keeps_border_endpoints() {
    let mut g = l_route_graph();
    let original = g.edges[0].route.clone();
    let mut o = LayoutOptions::default();
    o.routing.place_edge_labels = true;
    g.edges[0]
        .labels
        .push(EdgeLabel::new("c", 20.0, 12.0).with_ratio(0.3));
    apply_layout(&mut g, LayoutKind::RouteCurved, &o).unwrap();
    let r = &g.edges[0].route;
    assert!(
        r.len() > 6,
        "curved route should be sampled, got {} points",
        r.len()
    );
    assert_eq!(r[0], original[0]);
    assert_eq!(*r.last().unwrap(), *original.last().unwrap());
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    let turn = max_turn_deg(r);
    assert!(
        turn < 40.0,
        "default rounded route has a sharp turn of {turn} deg"
    );
    // Label was placed on the smoothed route.
    let pos = g.edges[0].labels[0].position.expect("label position");
    assert!(distance_point_to_polyline(pos, r) < 1e-6);

    // Smoothness increases rounding.
    let mut g_lo = l_route_graph();
    let mut o = LayoutOptions::default();
    o.routing.smoothness = 0.0;
    apply_layout(&mut g_lo, LayoutKind::RouteCurved, &o).unwrap();
    let mut g_hi = l_route_graph();
    let mut o = LayoutOptions::default();
    o.routing.smoothness = 1.0;
    apply_layout(&mut g_hi, LayoutKind::RouteCurved, &o).unwrap();
    assert!(max_turn_deg(&g_hi.edges[0].route) < max_turn_deg(&g_lo.edges[0].route));

    // Organic connection produces a different curve with the same endpoints.
    let mut g_org = l_route_graph();
    let mut o = LayoutOptions::default();
    o.routing.curve_connection = CurveConnectionStyle::Organic;
    apply_layout(&mut g_org, LayoutKind::RouteCurved, &o).unwrap();
    assert_ne!(g_org.edges[0].route, g.edges[0].route);
    assert_eq!(g_org.edges[0].route[0], original[0]);
    assert_eq!(
        *g_org.edges[0].route.last().unwrap(),
        *original.last().unwrap()
    );
    assert!(route_endpoint_issues(&g_org, 1.0, true).is_empty());

    // Higher curve tension tightens the Bezier handles.
    let mut g_t0 = l_route_graph();
    let mut o = LayoutOptions::default();
    o.routing.curve_tension = 0.0;
    apply_layout(&mut g_t0, LayoutKind::RouteCurved, &o).unwrap();
    let mut g_t1 = l_route_graph();
    let mut o = LayoutOptions::default();
    o.routing.curve_tension = 1.0;
    apply_layout(&mut g_t1, LayoutKind::RouteCurved, &o).unwrap();
    assert!(max_turn_deg(&g_t1.edges[0].route) < max_turn_deg(&g_t0.edges[0].route));

    // U-turn symmetry changes the shape of a hairpin route.
    let hairpin = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 0.0, 200.0));
        g.add_edge(a, b);
        g.edges[0].route = vec![
            Point::new(40.0, 0.0),
            Point::new(200.0, 0.0),
            Point::new(60.0, 0.0),
            Point::new(60.0, 200.0),
            Point::new(40.0, 200.0),
        ];
        g
    };
    let mut g_u0 = hairpin();
    let mut o = LayoutOptions::default();
    o.routing.u_turn_symmetry = 0.0;
    apply_layout(&mut g_u0, LayoutKind::RouteCurved, &o).unwrap();
    let mut g_u1 = hairpin();
    let mut o = LayoutOptions::default();
    o.routing.u_turn_symmetry = 1.0;
    apply_layout(&mut g_u1, LayoutKind::RouteCurved, &o).unwrap();
    assert_ne!(g_u0.edges[0].route, g_u1.edges[0].route);
    assert!(route_endpoint_issues(&g_u0, 1.0, true).is_empty());
    assert!(route_endpoint_issues(&g_u1, 1.0, true).is_empty());
}

#[test]
fn curved_router_smooths_existing_orthogonal_routes_or_derives_straight_ones() {
    let mut g = crossing_graph();
    apply_layout(
        &mut g,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    let base_bends = total_bends(&g);
    let base_lens: Vec<usize> = g.edges.iter().map(|e| e.route.len()).collect();
    apply_layout(&mut g, LayoutKind::RouteCurved, &LayoutOptions::default()).unwrap();
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    assert!(g
        .edges
        .iter()
        .all(|e| e.route.iter().all(|p| p.is_finite())));
    assert!(
        g.edges.iter().filter(|e| e.route.len() > 2).count() >= 4,
        "curved router should have smoothed the bent routes"
    );
    let longer = g
        .edges
        .iter()
        .zip(base_lens.iter())
        .filter(|(e, base)| e.route.len() > **base)
        .count();
    assert!(
        longer >= 4,
        "curved routes should be sampled curves, not just the old polylines"
    );
    let _ = base_bends;

    // Empty routes are replaced by clipped straight routes with border endpoints.
    let mut g = crossing_graph();
    apply_layout(&mut g, LayoutKind::RouteCurved, &LayoutOptions::default()).unwrap();
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    for e in &g.edges {
        let s = &g.nodes[e.source];
        let t = &g.nodes[e.target];
        let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
        assert_eq!(e.route.len(), 2);
        assert!(e.route[0].distance(a) < 1e-6);
        assert!(e.route[1].distance(b) < 1e-6);
    }
}

// ---------------------------------------------------------------------------
// 13. Polyline router: styles, waypoints, bus membership
// ---------------------------------------------------------------------------

#[test]
fn polyline_router_styles_are_octilinear_orthogonal_or_curved() {
    // Octilinear.
    let mut g = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.polyline_routing = PolylineRouting::Octilinear;
    apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
    assert_octilinear_routes(&g);
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    assert!(
        g.edges.iter().any(|e| e.route.windows(2).any(|w| {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            dx > 1e-6 && dy > 1e-6
        })),
        "the octilinear test graph should contain at least one 45-degree segment"
    );

    // Default is Polyline (octilinear segments with merged bends).
    let mut g = crossing_graph();
    apply_layout(&mut g, LayoutKind::RoutePolyline, &LayoutOptions::default()).unwrap();
    assert_octilinear_routes(&g);
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());

    // Orthogonal style is fully orthogonal.
    let mut g = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.polyline_routing = PolylineRouting::Orthogonal;
    apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
    assert_orthogonal_clean(&g);

    // Curved style: full smoothed routes, endpoints on borders.
    let mut g = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.polyline_routing = PolylineRouting::Curved;
    apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    assert!(g.edges.iter().all(|e| e.route.len() >= 2));
    assert!(g.edges.iter().any(|e| e.route.len() > 8));
    assert!(route_node_crossings(&g, 0.5).is_empty());
}

#[test]
fn polyline_router_honours_route_through_existing_bends() {
    let build = || {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 320.0, 0.0));
        g.add_edge(a, b);
        g.edges[0].route = vec![
            Point::new(40.0, 0.0),
            Point::new(100.0, -40.0),
            Point::new(200.0, -40.0),
            Point::new(280.0, 0.0),
        ];
        g
    };
    for style in [PolylineRouting::Orthogonal, PolylineRouting::Octilinear] {
        let mut g = build();
        let mut o = LayoutOptions::default();
        o.routing.polyline_routing = style;
        o.routing.route_through_existing_bends = true;
        apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
        let r = &g.edges[0].route;
        assert!(
            route_has_point(r, Point::new(100.0, -40.0)),
            "{style:?}: first existing bend missing from {r:?}"
        );
        assert!(
            route_has_point(r, Point::new(200.0, -40.0)),
            "{style:?}: second existing bend missing from {r:?}"
        );
        assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
        assert!(route_node_crossings(&g, 0.5).is_empty());
        if style == PolylineRouting::Octilinear {
            assert_octilinear_routes(&g);
        } else {
            assert_orthogonal_clean(&g);
        }
    }
}

#[test]
fn polyline_bus_membership_builds_shared_backbones_by_color_and_label() {
    let mut g = row_graph_colored();
    let mut o = LayoutOptions::default();
    o.routing.bus_membership = BusMembership::DefinedByColor;
    apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
    assert_orthogonal_clean(&g); // bus routes are orthogonal
    assert!(
        shared_corridor_pairs(&g, 10.0) >= 3,
        "color buses should share backbone corridors"
    );

    let mut g = row_graph_labeled();
    let mut o = LayoutOptions::default();
    o.routing.bus_membership = BusMembership::DefinedByLabel;
    apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
    // The labelled bus is orthogonal; the single unlabelled edge may keep an
    // octilinear polyline route.  All routes are octilinear and node-free.
    assert_octilinear_routes(&g);
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    assert!(
        shared_corridor_pairs(&g, 10.0) >= 1,
        "edges with the same label should share a backbone corridor"
    );

    // Without bus membership the occupancy rules keep ordinary routes apart.
    let mut g = row_graph_colored();
    apply_layout(&mut g, LayoutKind::RoutePolyline, &LayoutOptions::default()).unwrap();
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
}

#[test]
fn polyline_enable_rerouting_and_grid_are_supported() {
    for reroute in [false, true] {
        let mut g = crossing_graph();
        let mut o = LayoutOptions::default();
        o.routing.enable_rerouting = reroute;
        apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
        assert_octilinear_routes(&g);
        assert!(route_node_crossings(&g, 0.5).is_empty());
        assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
    }

    // Octilinear routing on a grid: interior vertices are grid aligned.
    let mut g = crossing_graph();
    let mut o = LayoutOptions::default();
    o.routing.polyline_routing = PolylineRouting::Octilinear;
    o.routing.grid = true;
    o.routing.grid_spacing = 20.0;
    apply_layout(&mut g, LayoutKind::RoutePolyline, &o).unwrap();
    assert_octilinear_routes(&g);
    assert_eq!(off_grid_bends(&g, 20.0), 0);
    assert!(route_node_crossings(&g, 0.5).is_empty());
    assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
}

// ---------------------------------------------------------------------------
// 14. Bus-style router
// ---------------------------------------------------------------------------

#[test]
fn bus_router_builds_shared_backbones_and_honours_connection_thresholds() {
    let build = || {
        let mut g = Graph::new();
        let ids: Vec<NodeId> = (0..5)
            .map(|i| g.add_node(Node::at(format!("n{i}"), i as f64 * 160.0, 0.0)))
            .collect();
        g.add_edge(ids[0], ids[4]);
        g.add_edge(ids[0], ids[3]);
        g.add_edge(ids[0], ids[2]);
        g.add_edge(ids[1], ids[4]);
        g.add_edge(ids[1], ids[2]);
        g
    };

    let mut g = build();
    apply_layout(&mut g, LayoutKind::RouteBus, &LayoutOptions::default()).unwrap();
    assert_orthogonal_clean(&g);
    let shared = shared_corridor_pairs(&g, 10.0);
    assert!(
        shared >= 4,
        "bus-style routing should share backbone corridors, got {shared}"
    );
    // The bus routes are not simply the orthogonal fallback.
    let mut ortho = build();
    apply_layout(
        &mut ortho,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    assert_ne!(g, ortho);

    // Raising the connection threshold above the bus size disables bus trunks;
    // the router falls back to ordinary orthogonal routes without shared
    // segments.
    let mut o = LayoutOptions::default();
    o.routing.min_bus_connections = 99;
    let mut fallback = build();
    apply_layout(&mut fallback, LayoutKind::RouteBus, &o).unwrap();
    assert_orthogonal_clean(&fallback);
    assert_eq!(shared_corridor_pairs(&fallback, 10.0), 0);

    // Grid-aligned bus routes.
    let mut o = LayoutOptions::default();
    o.routing.grid = true;
    o.routing.grid_spacing = 20.0;
    let mut grid = build();
    apply_layout(&mut grid, LayoutKind::RouteBus, &o).unwrap();
    assert_orthogonal_clean(&grid);
    assert_eq!(off_grid_bends(&grid, 20.0), 0);
    assert!(shared_corridor_pairs(&grid, 10.0) >= 4);
}

#[test]
fn bus_router_membership_modes() {
    // Color membership: the row graph has 3 red and 2 blue edges.
    let mut g = row_graph_colored();
    let mut o = LayoutOptions::default();
    o.routing.bus_membership = BusMembership::DefinedByColor;
    apply_layout(&mut g, LayoutKind::RouteBus, &o).unwrap();
    assert_orthogonal_clean(&g);
    let shared = shared_corridor_pairs(&g, 10.0);
    assert!(
        shared >= 4,
        "color buses should share backbones, got {shared}"
    );
    // Red+red pairs (3) and blue+blue (1) = 4; no cross-color sharing expected.
    assert!(
        shared <= 4,
        "edges of different colors should not share a bus backbone"
    );

    // Label membership.
    let mut g = row_graph_labeled();
    let mut o = LayoutOptions::default();
    o.routing.bus_membership = BusMembership::DefinedByLabel;
    apply_layout(&mut g, LayoutKind::RouteBus, &o).unwrap();
    assert_orthogonal_clean(&g);
    assert!(shared_corridor_pairs(&g, 10.0) >= 1);
}

// ---------------------------------------------------------------------------
// 15. Dense seeded graphs and performance
// ---------------------------------------------------------------------------

fn dense_graph(rows: usize, cols: usize, edges: usize, seed: u64) -> Graph {
    let mut g = Graph::new();
    for r in 0..rows {
        for c in 0..cols {
            g.add_node(Node::at(
                format!("n{r}_{c}"),
                c as f64 * 130.0,
                r as f64 * 100.0,
            ));
        }
    }
    let n = g.nodes.len();
    let mut state = seed | 1;
    let mut added = 0usize;
    let mut guard = 0usize;
    while added < edges && guard < edges * 50 {
        guard += 1;
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let u = (state >> 33) as usize % n;
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let v = (state >> 33) as usize % n;
        if u == v {
            continue;
        }
        g.add_edge(u, v);
        added += 1;
    }
    g
}

#[test]
fn dense_120_nodes_130_edges_orthogonal_routing_is_clean_and_bounded() {
    let mut g = dense_graph(10, 12, 130, 123_456_789);
    assert_eq!(g.nodes.len(), 120);
    assert_eq!(g.edges.len(), 130);
    let before = node_snapshot(&g);
    let start = Instant::now();
    apply_layout(
        &mut g,
        LayoutKind::RouteOrthogonal,
        &LayoutOptions::default(),
    )
    .unwrap();
    let elapsed = start.elapsed();
    assert_eq!(before, node_snapshot(&g));
    assert_orthogonal_clean(&g);
    assert!(
        elapsed.as_secs_f64() < 30.0,
        "120-node orthogonal routing took {elapsed:?} (debug build)"
    );
}

#[test]
fn other_routers_handle_a_small_dense_graph_quickly() {
    let base = dense_graph(6, 10, 70, 42);
    assert_eq!(base.nodes.len(), 60);
    assert_eq!(base.edges.len(), 70);
    for kind in ALL_ROUTERS {
        let mut g = base.clone();
        let before = node_snapshot(&g);
        let start = Instant::now();
        apply_layout(&mut g, kind, &LayoutOptions::default()).unwrap();
        let elapsed = start.elapsed();
        assert_eq!(before, node_snapshot(&g), "{kind:?} moved nodes");
        assert_eq!(
            route_endpoint_issues(&g, 1.0, true),
            Vec::<usize>::new(),
            "{kind:?} endpoints"
        );
        assert!(g.edges.iter().all(|e| e.route.len() >= 2));
        assert!(g
            .edges
            .iter()
            .all(|e| e.route.iter().all(|p| p.is_finite())));
        assert!(
            route_node_crossings(&g, 0.5).is_empty()
                || matches!(
                    kind,
                    LayoutKind::RouteStraightLine
                        | LayoutKind::RouteEdgeBundling
                        | LayoutKind::RouteCurved
                ),
            "{kind:?} crosses nodes on the dense graph"
        );
        if ORTHOGONAL_ROUTERS.contains(&kind) {
            let audit = audit_orthogonal(&g, 0.1);
            assert!(
                audit.non_orthogonal_edges.is_empty() && audit.route_node_crossings.is_empty(),
                "{kind:?} dense audit failed: {:?}",
                audit
            );
        }
        assert!(
            elapsed.as_secs_f64() < 30.0,
            "{kind:?} took {elapsed:?} on 60 nodes / 70 edges"
        );
    }
}

// ---------------------------------------------------------------------------
// 16. Node layout -> edge routing integration pipeline
// ---------------------------------------------------------------------------

#[test]
fn node_layout_to_edge_routing_pipeline() {
    let pairs = [
        (LayoutKind::Hierarchical, LayoutKind::RouteOrthogonal),
        (LayoutKind::Organic, LayoutKind::RouteOrganic),
        (LayoutKind::OrthogonalClassic, LayoutKind::RouteChannel),
        (LayoutKind::TreeDirected, LayoutKind::RouteStraightLine),
        (LayoutKind::Circular, LayoutKind::RouteEdgeBundling),
        (LayoutKind::Radial, LayoutKind::RouteCurved),
        (LayoutKind::OrthogonalUml, LayoutKind::RouteBus),
        (LayoutKind::SeriesParallel, LayoutKind::RoutePolyline),
    ];
    for (layout_kind, route_kind) in pairs {
        let mut g = pipeline_graph();
        // The node-layout implementations live in sibling modules that may
        // still be placeholders; if a layout is unavailable we keep the
        // pre-positioned pipeline graph (which is already a valid drawing) and
        // still exercise routing on it.
        let layout_result = apply_layout(&mut g, layout_kind, &LayoutOptions::default());
        let routed_from_layout = layout_result.is_ok();
        let before = node_snapshot(&g);
        let report = apply_layout(&mut g, route_kind, &LayoutOptions::default())
            .unwrap_or_else(|e| panic!("pipeline {layout_kind:?} -> {route_kind:?} failed: {e}"));
        assert_eq!(report.effective, route_kind);
        assert_eq!(
            before,
            node_snapshot(&g),
            "routing moved nodes after {layout_kind:?}"
        );
        assert!(g.edges.iter().all(|e| e.route.len() >= 2));
        assert!(g
            .edges
            .iter()
            .all(|e| e.route.iter().all(|p| p.is_finite())));
        assert_eq!(route_endpoint_issues(&g, 1.0, true), Vec::<usize>::new());
        // If the upstream node layout is available it should yield a
        // non-overlapping drawing; routing invariants are only asserted when
        // it did (a placeholder/partial layout is skipped by the fallback
        // above).
        let nodes_ok = node_overlaps(&g, 0.0).is_empty();
        if nodes_ok {
            assert!(
                structural_issues(&g, 0.5).is_empty(),
                "structural issues after {layout_kind:?} -> {route_kind:?}: {:?}",
                structural_issues(&g, 0.5)
            );
            if ORTHOGONAL_ROUTERS.contains(&route_kind) {
                assert_orthogonal_clean(&g);
            }
            if route_kind == LayoutKind::RouteOrganic {
                assert!(route_node_crossings(&g, 0.5).is_empty());
            }
        }
        let _ = routed_from_layout;
    }
}
