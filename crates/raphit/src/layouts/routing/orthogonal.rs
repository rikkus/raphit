//! Orthogonal edge router.
//!
//! The router keeps all node geometry fixed and rewrites the routes of the
//! edges selected by `routing.scope`.  It runs an A* search over a sparse
//! uniform orthogonal lattice (`routing/grid.rs`):
//!
//! * obstacles are node rectangles inflated by the effective node clearance
//!   (`min_node_distance` or `custom_node_distance` when
//!   `use_custom_node_distance` is set); labels of obstacle nodes are added
//!   when `consider_node_labels` is enabled;
//! * the lattice spacing is `grid_spacing` in grid mode, otherwise the
//!   effective edge clearance (`max(min_edge_distance, edge_distance)`).
//!   Forbidding shared lattice edges therefore guarantees that parallel
//!   interior tracks are at least one grid cell apart;
//! * every edge endpoint is attached with a short border stub chosen from
//!   port candidates; endpoints always lie exactly on the source/target
//!   border;
//! * bends, proper crossings, overlap penalties (soft fallback), center
//!   attraction (`prefer_center`) and monotonic path restrictions are part of
//!   the cost model;
//! * self-loops are routed as small orthogonal loops around the node;
//! * a bounded crossing-reduction reroute pass runs when
//!   `reroute_crossing_edges` is enabled.
//!
//! The same driver provides initial feasible routes to the organic router and
//! a single-edge fallback to the channel router.

use crate::errors::LayoutResult;
use crate::geometry::{segments_intersect, Point, Rect};
use crate::graph::{EdgeId, Graph};
use crate::options::{LayoutOptions, RoutingScope};

use super::common::{
    clean_route, clipped_straight_route, obstacle_exempt, obstacles_for_edge, orthogonal_self_loop,
    place_edge_labels, polyline_hits_obstacles, scope_edges, self_loop_slot, Distances, Side,
};
use super::grid::{
    astar_search, build_blocked, generate_connectors, prepare_connectors, Connector, Coords,
    CostModel, MonotonicRules, Occupancy, RouteSolution, RoutedPathData, SearchConfig,
};
use super::ports::PortAssignments;

/// Upper bound on lattice cells.  Larger coordinate ranges automatically
/// coarsen the lattice spacing so A* stays fast on very wide graphs.
const MAX_CELLS: usize = 60_000;

/// Build the uniform orthogonal lattice coordinates for a graph.
pub(crate) fn build_lattice_coords(
    graph: &Graph,
    _options: &LayoutOptions,
    d: &Distances,
) -> Coords {
    if graph.nodes.is_empty() {
        return Coords::default();
    }
    let mut bbox = graph.all_bounds();
    if d.use_labels {
        for node in &graph.nodes {
            for label in &node.labels {
                bbox = bbox.union(&label.rect(node.center));
            }
        }
    }
    if !bbox.is_finite() || bbox.width <= 0.0 || bbox.height <= 0.0 {
        bbox = Rect::new(-50.0, -50.0, 100.0, 100.0);
    }
    let mut spacing = if d.grid {
        d.grid_spacing.max(2.0)
    } else {
        d.edge_clearance.max(8.0)
    };
    let margin = d
        .outer_margin
        .max(2.0 * spacing + d.node_clearance)
        .max(24.0);
    let span_x = bbox.width + 2.0 * margin;
    let span_y = bbox.height + 2.0 * margin;
    for _ in 0..8 {
        let nx = (span_x / spacing).ceil() as usize + 2;
        let ny = (span_y / spacing).ceil() as usize + 2;
        if nx.saturating_mul(ny) <= MAX_CELLS {
            break;
        }
        let area = (nx as f64) * (ny as f64);
        let factor = (area / MAX_CELLS as f64).sqrt().max(1.05);
        let mut next = spacing * factor;
        if d.grid {
            // Keep lattice points on multiples of the requested grid spacing.
            let k = (next / d.grid_spacing.max(0.5)).ceil().max(1.0);
            next = k * d.grid_spacing.max(0.5);
        }
        spacing = next;
    }
    let xmin = bbox.left() - margin;
    let xmax = bbox.right() + margin;
    let ymin = bbox.top() - margin;
    let ymax = bbox.bottom() + margin;
    // Snap the lattice origin to a multiple of the spacing (grid coordinates
    // start at (0, 0)).
    let x0 = (xmin / spacing).floor() * spacing;
    let y0 = (ymin / spacing).floor() * spacing;
    let nx = ((xmax - x0) / spacing).ceil() as usize + 1;
    let ny = ((ymax - y0) / spacing).ceil() as usize + 1;
    let nx = nx.max(2);
    let ny = ny.max(2);
    let xs: Vec<f64> = (0..nx).map(|i| x0 + i as f64 * spacing).collect();
    let ys: Vec<f64> = (0..ny).map(|j| y0 + j as f64 * spacing).collect();
    Coords::new(xs, ys)
}

/// Generate the candidate endpoint connectors for one edge end.
#[allow(clippy::too_many_arguments)]
pub(crate) fn endpoint_connectors(
    graph: &Graph,
    options: &LayoutOptions,
    d: &Distances,
    cost: &CostModel,
    coords: &Coords,
    assignments: &PortAssignments,
    occ: &Occupancy,
    edge: usize,
    end: usize,
    obstacles: &[Rect],
    blocked: Option<&super::grid::Blocked>,
    mono: &MonotonicRules,
    soft: bool,
    ignore_occ: bool,
) -> Vec<Connector> {
    let Some(e) = graph.edges.get(edge) else {
        return Vec::new();
    };
    let node = if end == 0 { e.source } else { e.target };
    let Some(node_ref) = graph.nodes.get(node) else {
        return Vec::new();
    };
    let node_rect = node_ref.rect();
    let choices = assignments.candidates(graph, options, d, edge, end, &coords.xs, &coords.ys);
    let is_start = end == 0;
    let desired = d.stub_for(is_start);
    let minimal = d.minimal_stub();
    let mut variants: Vec<(f64, f64)> = vec![(desired, 0.0)];
    if desired > minimal + 1e-9 {
        let missing = desired - minimal;
        variants.push((minimal, missing * 2.0 + 0.5));
    }

    let mut all: Vec<Connector> = Vec::new();
    for choice in &choices {
        if is_start {
            if !mono.start_allowed[choice.side.index()] {
                continue;
            }
        } else if !mono.end_allowed[choice.side.index()] {
            continue;
        }
        for &(stub, extra) in &variants {
            let req = super::grid::ConnectorRequest {
                coords,
                blocked,
                obstacles,
                distances: d,
                cost,
                node,
                side: choice.side,
                port: choice.point,
                port_penalty: choice.penalty,
                extra_penalty: extra,
                stub,
                node_rect,
            };
            for c in generate_connectors(&req) {
                let ok = if is_start {
                    mono.source_connector_allowed(&c)
                } else {
                    mono.target_connector_allowed(&c)
                };
                if ok {
                    all.push(c);
                }
            }
        }
    }
    prepare_connectors(all, occ, soft, !ignore_occ)
}

/// Build the fallback route used when every search attempt failed (for
/// example when port candidates are completely blocked).  The route is
/// orthogonal and has border endpoints, but may cross unrelated nodes.
pub(crate) fn fallback_orthogonal_route(graph: &Graph, edge: usize, d: &Distances) -> Vec<Point> {
    let Some(e) = graph.edges.get(edge) else {
        return Vec::new();
    };
    let Some(s) = graph.nodes.get(e.source) else {
        return Vec::new();
    };
    let Some(t) = graph.nodes.get(e.target) else {
        return Vec::new();
    };
    if e.source == e.target {
        let obs = obstacles_for_edge(graph, edge, d, false);
        return orthogonal_self_loop(s.rect(), 0, d.node_clearance, d.edge_clearance, &obs);
    }
    let sr = s.rect();
    let tr = t.rect();
    let side_s = Side::facing(s.center, t.center);
    let side_t = Side::facing(t.center, s.center);
    let p0 = match side_s {
        Side::Right => Point::new(sr.right(), s.center.y),
        Side::Left => Point::new(sr.left(), s.center.y),
        Side::Top => Point::new(s.center.x, sr.top()),
        Side::Bottom => Point::new(s.center.x, sr.bottom()),
    };
    let p1 = match side_t {
        Side::Right => Point::new(tr.right(), t.center.y),
        Side::Left => Point::new(tr.left(), t.center.y),
        Side::Top => Point::new(t.center.x, tr.top()),
        Side::Bottom => Point::new(t.center.x, tr.bottom()),
    };
    let stub = d.stub_for(true).max(4.0);
    let (sx, sy) = side_s.outward();
    let q0 = Point::new(p0.x + sx * stub, p0.y + sy * stub);
    let stub2 = d.stub_for(false).max(4.0);
    let (tx, ty) = side_t.outward();
    let q1 = Point::new(p1.x + tx * stub2, p1.y + ty * stub2);
    // Manhattan connection between the two stubs via one elbow.
    let elbow_a = Point::new(q0.x, q1.y);
    let elbow_b = Point::new(q1.x, q0.y);
    let mut route = vec![p0, q0];
    if side_s.is_horizontal() {
        route.push(Point::new(q1.x, q0.y));
    } else {
        route.push(Point::new(q0.x, q1.y));
    }
    let _ = (elbow_a, elbow_b);
    route.push(q1);
    route.push(p1);
    clean_route(&route)
}

/// A single routing attempt with explicit search settings.
#[allow(clippy::too_many_arguments)]
fn attempt_edge(
    graph: &Graph,
    options: &LayoutOptions,
    d: &Distances,
    cost: &CostModel,
    coords: &Coords,
    assignments: &PortAssignments,
    occ: &Occupancy,
    edge: usize,
    mono: &MonotonicRules,
    soft: bool,
    ignore_occ: bool,
    ignore_obstacles: bool,
    use_labels: bool,
) -> Option<RouteSolution> {
    let e = graph.edges.get(edge)?;
    let obstacles_owned: Vec<Rect> = if ignore_obstacles {
        Vec::new()
    } else {
        obstacles_for_edge(graph, edge, d, use_labels)
    };
    let blocked = if ignore_obstacles {
        None
    } else {
        Some(build_blocked(coords, &obstacles_owned, false))
    };
    let starts = endpoint_connectors(
        graph,
        options,
        d,
        cost,
        coords,
        assignments,
        occ,
        edge,
        0,
        &obstacles_owned,
        blocked.as_ref(),
        mono,
        soft,
        ignore_occ,
    );
    if starts.is_empty() {
        return None;
    }
    let goals = endpoint_connectors(
        graph,
        options,
        d,
        cost,
        coords,
        assignments,
        occ,
        edge,
        1,
        &obstacles_owned,
        blocked.as_ref(),
        mono,
        soft,
        ignore_occ,
    );
    if goals.is_empty() {
        return None;
    }
    let empty_occ;
    let occ_ref: &Occupancy = if ignore_occ {
        empty_occ = Occupancy::new(coords);
        &empty_occ
    } else {
        occ
    };
    let cfg = SearchConfig {
        coords,
        blocked: blocked.as_ref(),
        occ: occ_ref,
        cost,
        mono,
        octilinear: false,
        soft,
        center_line: Some((graph.nodes[e.source].center, graph.nodes[e.target].center)),
        max_expansions: 400_000,
    };
    let sol = astar_search(&cfg, &starts, &goals)?;
    if !soft && !ignore_obstacles && polyline_hits_obstacles(&sol.route, &obstacles_owned, 1e-6) {
        return None;
    }
    Some(sol)
}

/// Run the full attempt cascade for one edge.
#[allow(clippy::too_many_arguments)]
pub(crate) fn route_edge_attempts(
    graph: &Graph,
    options: &LayoutOptions,
    d: &Distances,
    cost: &CostModel,
    coords: &Coords,
    assignments: &PortAssignments,
    occ: &Occupancy,
    edge: usize,
) -> Option<RouteSolution> {
    let e = graph.edges.get(edge)?;
    let s_center = graph.nodes.get(e.source)?.center;
    let t_center = graph.nodes.get(e.target)?.center;
    let mono = MonotonicRules::from_options(options, s_center, t_center);
    let active = !mono.inactive();
    let enforce = options.routing.enforce_monotonic;
    let label_variants: [bool; 2] = [d.use_labels, false];

    let run = |m: &MonotonicRules,
               soft: bool,
               ignore_occ: bool,
               ignore_obstacles: bool,
               labels: bool|
     -> Option<RouteSolution> {
        attempt_edge(
            graph,
            options,
            d,
            cost,
            coords,
            assignments,
            occ,
            edge,
            m,
            soft,
            ignore_occ,
            ignore_obstacles,
            labels,
        )
    };

    // 1. Strict monotonic path (hard obstacles) is always tried first.
    if active {
        for &labels in &label_variants {
            if let Some(sol) = run(&mono, false, false, false, labels) {
                return Some(sol);
            }
        }
    }

    // 2. Unrestricted hard routing.
    if !active || (!enforce && active) {
        for &labels in &label_variants {
            if let Some(sol) = run(&MonotonicRules::unrestricted(), false, false, false, labels) {
                return Some(sol);
            }
        }
    }

    if active && enforce {
        // Guarantee a monotonic path even if it has to overlap nodes or other
        // edges: soft obstacles first, then relax the side requirement while
        // keeping the direction restriction, finally ignore occupancy.
        let relaxed = MonotonicRules {
            horizontal: mono.horizontal,
            vertical: mono.vertical,
            start_allowed: [true; 4],
            end_allowed: [true; 4],
        };
        let unrestricted = MonotonicRules::unrestricted();
        let attempts: Vec<(&MonotonicRules, bool, bool, bool)> = vec![
            (&mono, false, true, false),
            (&mono, true, false, false),
            (&relaxed, false, true, false),
            (&relaxed, true, false, false),
            (&mono, true, true, false),
            (&relaxed, true, true, false),
            (&mono, true, true, true),
            (&relaxed, true, true, true),
        ];
        for (m, soft, ignore_occ, ignore_obs) in attempts {
            for labels in [false, d.use_labels] {
                if let Some(sol) = run(m, soft, ignore_occ, ignore_obs, labels) {
                    return Some(sol);
                }
            }
        }
        // Last resort: best-effort unrestricted route.
        for (soft, io, iob) in [
            (false, true, false),
            (true, false, false),
            (true, true, false),
            (true, true, true),
        ] {
            for labels in [false, d.use_labels] {
                if let Some(sol) = run(&unrestricted, soft, io, iob, labels) {
                    return Some(sol);
                }
            }
        }
        return None;
    }

    // 3. Obstacle-avoiding routing without occupancy (all ports/lanes free).
    //    This is tried before soft obstacle mode so a crowded graph never
    //    starts cutting through nodes just because the occupancy is dense.
    if let Some(sol) = run(&MonotonicRules::unrestricted(), false, true, false, false) {
        return Some(sol);
    }
    // 4. Soft obstacles (node overlap cost) without monotonic restrictions.
    if let Some(sol) = run(&MonotonicRules::unrestricted(), true, false, false, false) {
        return Some(sol);
    }
    // 5. Soft with occupancy ignored (dense graphs where every port is used).
    if let Some(sol) = run(&MonotonicRules::unrestricted(), true, true, false, false) {
        return Some(sol);
    }
    // 6. Ignore obstacles as well.
    run(&MonotonicRules::unrestricted(), true, true, true, false)
}

fn straight_len(graph: &Graph, edge: usize) -> f64 {
    graph
        .edges
        .get(edge)
        .and_then(|e| {
            let a = graph.nodes.get(e.source)?;
            let b = graph.nodes.get(e.target)?;
            Some(a.center.distance(b.center))
        })
        .unwrap_or(0.0)
}

/// Crossing counts per edge for reroute bookkeeping.
fn crossing_counts(graph: &Graph, routes: &[Vec<Point>]) -> Vec<usize> {
    let n = routes.len();
    let mut counts = vec![0usize; n];
    for i in 0..n {
        for j in i + 1..n {
            if routes[i].len() < 2 || routes[j].len() < 2 {
                continue;
            }
            let (ei, ej) = (&graph.edges[i], &graph.edges[j]);
            if ei.source == ej.source
                || ei.source == ej.target
                || ei.target == ej.source
                || ei.target == ej.target
            {
                continue;
            }
            let mut crosses = false;
            'outer: for wa in routes[i].windows(2) {
                for wb in routes[j].windows(2) {
                    if segments_intersect(wa[0], wa[1], wb[0], wb[1]) {
                        crosses = true;
                        break 'outer;
                    }
                }
            }
            if crosses {
                counts[i] += 1;
                counts[j] += 1;
            }
        }
    }
    counts
}

/// Compute routes for `processed` edges without modifying the graph.
///
/// Returns `(edge_id, route)` in ascending edge order.  Every processed edge
/// gets a route; failed searches fall back to a best-effort orthogonal path.
pub(crate) fn compute_orthogonal_routes(
    graph: &Graph,
    options: &LayoutOptions,
    processed: &[usize],
    allow_reroute: bool,
) -> Vec<(usize, Vec<Point>)> {
    if processed.is_empty() || graph.edges.is_empty() {
        return Vec::new();
    }
    let d = Distances::from_options(options);
    let cost = CostModel::from_options(options);
    let coords = build_lattice_coords(graph, options, &d);
    if coords.nx() < 2 || coords.ny() < 2 {
        return processed
            .iter()
            .map(|&e| (e, fallback_orthogonal_route(graph, e, &d)))
            .collect();
    }
    let assignments = PortAssignments::build(graph, options, &d, processed);
    let mut routed: Vec<Option<RoutedPathData>> = vec![None; graph.edges.len()];
    let mut routes: Vec<Option<Vec<Point>>> = vec![None; graph.edges.len()];
    let mut occ = Occupancy::new(&coords);
    let mut order: Vec<usize> = processed.to_vec();
    order.sort_by(|&a, &b| {
        straight_len(graph, a)
            .total_cmp(&straight_len(graph, b))
            .then(a.cmp(&b))
    });

    // Self-loops first (they do not participate in lattice occupancy).
    for &ei in &order {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        if e.source != e.target {
            continue;
        }
        let Some(node) = graph.nodes.get(e.source) else {
            continue;
        };
        let obs = obstacles_for_edge(graph, ei, &d, d.use_labels);
        let slot = self_loop_slot(graph, ei);
        let route = orthogonal_self_loop(
            node.rect(),
            slot,
            d.node_clearance,
            d.edge_clearance.max(8.0),
            &obs,
        );
        routes[ei] = Some(route);
    }

    for &ei in &order {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        if e.source == e.target {
            continue;
        }
        if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        let sol = route_edge_attempts(graph, options, &d, &cost, &coords, &assignments, &occ, ei);
        match sol {
            Some(sol) => {
                occ.mark_path(&coords, &sol.data);
                routed[ei] = Some(sol.data);
                routes[ei] = Some(sol.route);
            }
            None => {
                routes[ei] = Some(fallback_orthogonal_route(graph, ei, &d));
            }
        }
    }

    // Bounded crossing-reduction pass.
    if allow_reroute && options.routing.reroute_crossing_edges {
        let mut all_routes: Vec<Vec<Point>> = (0..graph.edges.len())
            .map(|i| {
                routes[i]
                    .clone()
                    .unwrap_or_else(|| graph.edges[i].effective_route(graph))
            })
            .collect();
        let mut candidates: Vec<(usize, usize)> = processed
            .iter()
            .filter_map(|&ei| {
                let e = graph.edges.get(ei)?;
                if e.source == e.target || routes[ei].is_none() {
                    return None;
                }
                Some((ei, 0usize))
            })
            .collect();
        let counts = crossing_counts(graph, &all_routes);
        for c in candidates.iter_mut() {
            c.1 = counts[c.0];
        }
        candidates.retain(|(_, c)| *c > 0);
        candidates.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        candidates.truncate(10);
        for (ei, _) in candidates {
            let old_route = all_routes[ei].clone();
            let old_here: usize = (0..all_routes.len())
                .filter(|&j| j != ei)
                .filter(|&j| {
                    let a = &graph.edges[ei];
                    let b = &graph.edges[j];
                    if a.source == b.source
                        || a.source == b.target
                        || a.target == b.source
                        || a.target == b.target
                    {
                        return false;
                    }
                    old_route.windows(2).any(|wa| {
                        all_routes[j]
                            .windows(2)
                            .any(|wb| segments_intersect(wa[0], wa[1], wb[0], wb[1]))
                    })
                })
                .count();
            // Rebuild occupancy without this edge.
            let mut others: Vec<Option<RoutedPathData>> = routed.clone();
            others[ei] = None;
            let occ_excl = Occupancy::rebuild(&coords, &others);
            let Some(sol) = route_edge_attempts(
                graph,
                options,
                &d,
                &cost,
                &coords,
                &assignments,
                &occ_excl,
                ei,
            ) else {
                continue;
            };
            let new_here: usize = (0..all_routes.len())
                .filter(|&j| j != ei)
                .filter(|&j| {
                    let a = &graph.edges[ei];
                    let b = &graph.edges[j];
                    if a.source == b.source
                        || a.source == b.target
                        || a.target == b.source
                        || a.target == b.target
                    {
                        return false;
                    }
                    sol.route.windows(2).any(|wa| {
                        all_routes[j]
                            .windows(2)
                            .any(|wb| segments_intersect(wa[0], wa[1], wb[0], wb[1]))
                    })
                })
                .count();
            if new_here < old_here {
                all_routes[ei] = sol.route.clone();
                routes[ei] = Some(sol.route);
                routed[ei] = Some(sol.data);
            }
        }
        // Rebuild full occupancy (not strictly needed after the pass).
        let _ = occ;
    }

    processed
        .iter()
        .filter_map(|&ei| routes[ei].clone().map(|r| (ei, r)))
        .collect()
}

/// Orthogonal router entry point.
pub fn route_orthogonal(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() || graph.nodes.is_empty() {
        return Ok(());
    }
    let routes = compute_orthogonal_routes(graph, options, &processed, true);
    for (ei, route) in &routes {
        if *ei < graph.edges.len() && route.len() >= 2 {
            graph.edges[*ei].route = route.clone();
        }
    }
    place_edge_labels(graph, &processed, options);
    Ok(())
}

/// Compute a single fallback route with an otherwise empty occupancy; used by
/// the channel router when its channel graph cannot connect an edge.
pub(crate) fn route_edge_fallback(
    graph: &Graph,
    options: &LayoutOptions,
    processed: &[usize],
    edge: usize,
) -> Option<Vec<Point>> {
    let routes = compute_orthogonal_routes(graph, options, &[edge], false);
    let _ = processed;
    routes.into_iter().find(|(e, _)| *e == edge).map(|(_, r)| r)
}

/// Initial feasible routes for the organic router.  The graph is not modified.
pub(crate) fn initial_routes(
    graph: &Graph,
    options: &LayoutOptions,
    processed: &[usize],
) -> Vec<Option<Vec<Point>>> {
    let mut init = options.clone();
    init.routing.reroute_crossing_edges = false;
    init.routing.enable_rerouting = false;
    init.routing.scope = RoutingScope::AllEdges;
    let routes = compute_orthogonal_routes(graph, &init, processed, false);
    let mut out = vec![None; graph.edges.len()];
    for (ei, r) in routes {
        if ei < out.len() {
            out[ei] = Some(r);
        }
    }
    out
}

/// Best-effort clipped straight route for algorithms that need a seed route
/// without running A* (e.g. degenerate organic inputs).
#[allow(dead_code)]
pub(crate) fn seed_straight_route(graph: &Graph, edge: usize) -> Vec<Point> {
    clipped_straight_route(graph, edge).unwrap_or_default()
}

/// Expose whether an obstacle is relevant to an edge (diagnostics/tests).
#[allow(dead_code)]
pub(crate) fn is_obstacle_for(graph: &Graph, node: usize, edge: usize) -> bool {
    match graph.edges.get(edge) {
        Some(e) => !obstacle_exempt(graph, node, e.source, e.target),
        None => false,
    }
}

/// Marker to keep the `EdgeId` import used on all feature sets.
#[allow(dead_code)]
fn _edge_id_marker(_: EdgeId) {}
