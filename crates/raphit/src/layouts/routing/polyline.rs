//! Orthogonal / polyline edge router.
//!
//! `routing.polyline_routing` selects the path style:
//!
//! * `Orthogonal` -- the shared orthogonal lattice router (bends only 90
//!   degrees; all orthogonal options apply);
//! * `Octilinear` -- an 8-direction A* over the same lattice, where diagonal
//!   moves follow 45-degree lines and are checked against obstacle rectangles
//!   (including a corner-cut rule).  Every produced segment therefore has
//!   slope 0, infinity, +1 or -1;
//! * `Polyline` (the default) -- octilinear A*; orthogonal and 45-degree
//!   segments with merged bends;
//! * `Curved` -- an orthogonal base route is smoothed with the shared cubic
//!   Bezier/rounded-corner stage of the curved router.
//!
//! Cross-cutting options supported here: optimization strategy
//! (`balanced` / `minimize_bends` / `minimize_crossings` inflates the bend or
//! crossing weights), monotonic restrictions, minimum distances, first/last
//! segment lengths, grid routing, `route_through_existing_bends`, enable
//! rerouting, `consider_node_labels`, bus membership (`none`, `single_bus`,
//! `defined_by_color`, `defined_by_label`) and edge-label placement.
//!
//! Bus membership reuses the bus-style backbone builder (`bus.rs`): all edges
//! of a bus are rerouted through a shared orthogonal backbone with short
//! branches whenever a valid trunk can be constructed.

use std::collections::BTreeSet;

use crate::errors::LayoutResult;
use crate::geometry::{segments_intersect, Point, Rect};
use crate::graph::Graph;
use crate::options::{BusMembership, LayoutOptions, PolylineRouting};

use super::bus;
use super::common::{
    clean_route, obstacles_for_edge, orthogonal_self_loop, place_edge_labels,
    polyline_hits_obstacles, scope_edges, self_loop_slot, Distances,
};
use super::curved;
use super::grid::{
    astar_search, build_blocked, free_point_connectors, prepare_connectors, Connector, Coords,
    CostModel, MonotonicRules, Occupancy, RouteSolution, RoutedPathData, SearchConfig,
};
use super::orthogonal;
use super::ports::PortAssignments;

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

#[allow(clippy::too_many_arguments)]
fn attempt_octilinear_edge(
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
        Some(build_blocked(coords, &obstacles_owned, true))
    };
    let starts = orthogonal::endpoint_connectors(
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
    let goals = orthogonal::endpoint_connectors(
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
        octilinear: true,
        soft,
        center_line: Some((graph.nodes[e.source].center, graph.nodes[e.target].center)),
        max_expansions: 450_000,
    };
    let sol = astar_search(&cfg, &starts, &goals)?;
    if !soft && !ignore_obstacles && polyline_hits_obstacles(&sol.route, &obstacles_owned, 1e-6) {
        return None;
    }
    Some(sol)
}

fn octilinear_edge_attempts(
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
    let label_variants = [d.use_labels, false];
    let run = |m: &MonotonicRules,
               soft: bool,
               ignore_occ: bool,
               ignore_obs: bool,
               labels: bool|
     -> Option<RouteSolution> {
        attempt_octilinear_edge(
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
            ignore_obs,
            labels,
        )
    };

    if active {
        for &labels in &label_variants {
            if let Some(sol) = run(&mono, false, false, false, labels) {
                return Some(sol);
            }
        }
    }
    if !active || !enforce {
        for &labels in &label_variants {
            if let Some(sol) = run(&MonotonicRules::unrestricted(), false, false, false, labels) {
                return Some(sol);
            }
        }
    }
    if active && enforce {
        let relaxed = MonotonicRules {
            horizontal: mono.horizontal,
            vertical: mono.vertical,
            start_allowed: [true; 4],
            end_allowed: [true; 4],
        };
        let unrestricted = MonotonicRules::unrestricted();
        for (m, soft, io, iob) in [
            (&mono, false, true, false),
            (&mono, true, false, false),
            (&relaxed, false, true, false),
            (&relaxed, true, false, false),
            (&mono, true, true, false),
            (&relaxed, true, true, false),
            (&mono, true, true, true),
            (&relaxed, true, true, true),
        ] {
            for labels in [false, d.use_labels] {
                if let Some(sol) = run(m, soft, io, iob, labels) {
                    return Some(sol);
                }
            }
        }
        for (soft, io, iob) in [
            (false, true, false),
            (true, false, false),
            (true, true, false),
            (true, true, true),
        ] {
            if let Some(sol) = run(&unrestricted, soft, io, iob, false) {
                return Some(sol);
            }
        }
        return None;
    }
    if let Some(sol) = run(&MonotonicRules::unrestricted(), false, true, false, false) {
        return Some(sol);
    }
    if let Some(sol) = run(&MonotonicRules::unrestricted(), true, false, false, false) {
        return Some(sol);
    }
    if let Some(sol) = run(&MonotonicRules::unrestricted(), true, true, false, false) {
        return Some(sol);
    }
    run(&MonotonicRules::unrestricted(), true, true, true, false)
}

fn crossing_counts_polyline(graph: &Graph, routes: &[Vec<Point>]) -> Vec<usize> {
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
            let crosses = routes[i].windows(2).any(|wa| {
                routes[j]
                    .windows(2)
                    .any(|wb| segments_intersect(wa[0], wa[1], wb[0], wb[1]))
            });
            if crosses {
                counts[i] += 1;
                counts[j] += 1;
            }
        }
    }
    counts
}

fn count_crossings_with(
    graph: &Graph,
    edge: usize,
    route: &[Point],
    routes: &[Vec<Point>],
) -> usize {
    let a = &graph.edges[edge];
    (0..routes.len())
        .filter(|&j| j != edge)
        .filter(|&j| {
            let b = &graph.edges[j];
            if a.source == b.source
                || a.source == b.target
                || a.target == b.source
                || a.target == b.target
            {
                return false;
            }
            route.windows(2).any(|wa| {
                routes[j]
                    .windows(2)
                    .any(|wb| segments_intersect(wa[0], wa[1], wb[0], wb[1]))
            })
        })
        .count()
}

/// Octilinear 8-direction routing for the given processed edges.
fn compute_octilinear_routes(
    graph: &Graph,
    options: &LayoutOptions,
    processed: &[usize],
) -> Vec<(usize, Vec<Point>)> {
    if processed.is_empty() || graph.edges.is_empty() {
        return Vec::new();
    }
    let d = Distances::from_options(options);
    let cost = CostModel::from_options(options);
    let coords = orthogonal::build_lattice_coords(graph, options, &d);
    if coords.nx() < 2 || coords.ny() < 2 {
        return processed
            .iter()
            .map(|&e| (e, orthogonal::fallback_orthogonal_route(graph, e, &d)))
            .collect();
    }
    let assignments = PortAssignments::build(graph, options, &d, processed);
    let mut occ = Occupancy::new(&coords);
    let mut routed: Vec<Option<RoutedPathData>> = vec![None; graph.edges.len()];
    let mut routes: Vec<Option<Vec<Point>>> = vec![None; graph.edges.len()];
    let mut order: Vec<usize> = processed.to_vec();
    order.sort_by(|&a, &b| {
        straight_len(graph, a)
            .total_cmp(&straight_len(graph, b))
            .then(a.cmp(&b))
    });

    for &ei in &order {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        if e.source == e.target {
            let Some(node) = graph.nodes.get(e.source) else {
                continue;
            };
            let obs = obstacles_for_edge(graph, ei, &d, d.use_labels);
            routes[ei] = Some(orthogonal_self_loop(
                node.rect(),
                self_loop_slot(graph, ei),
                d.node_clearance,
                d.edge_clearance.max(8.0),
                &obs,
            ));
            continue;
        }
        if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        match octilinear_edge_attempts(graph, options, &d, &cost, &coords, &assignments, &occ, ei) {
            Some(sol) => {
                occ.mark_path(&coords, &sol.data);
                routed[ei] = Some(sol.data);
                routes[ei] = Some(sol.route);
            }
            None => {
                routes[ei] = Some(orthogonal::fallback_orthogonal_route(graph, ei, &d));
            }
        }
    }

    // Rerouting optimization: retry the most crossed edges against the
    // occupancy of the other edges and keep the result if it lowers their
    // crossing count.
    if options.routing.enable_rerouting {
        let mut all_routes: Vec<Vec<Point>> = (0..graph.edges.len())
            .map(|i| {
                routes[i]
                    .clone()
                    .unwrap_or_else(|| graph.edges[i].effective_route(graph))
            })
            .collect();
        let counts = crossing_counts_polyline(graph, &all_routes);
        let mut cands: Vec<(usize, usize)> = processed
            .iter()
            .filter_map(|&ei| {
                let e = graph.edges.get(ei)?;
                if e.source == e.target || routes[ei].is_none() || routed[ei].is_none() {
                    return None;
                }
                Some((ei, counts[ei]))
            })
            .filter(|(_, c)| *c > 0)
            .collect();
        cands.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        cands.truncate(6);
        for (ei, _) in cands {
            let old_here = count_crossings_with(graph, ei, &all_routes[ei], &all_routes);
            let mut others = routed.clone();
            others[ei] = None;
            let occ_excl = Occupancy::rebuild(&coords, &others);
            let Some(sol) = octilinear_edge_attempts(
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
            let new_here = count_crossings_with(graph, ei, &sol.route, &all_routes);
            if new_here < old_here {
                all_routes[ei] = sol.route.clone();
                routes[ei] = Some(sol.route);
                routed[ei] = Some(sol.data);
            }
        }
        let _ = occ;
    }

    processed
        .iter()
        .filter_map(|&ei| routes[ei].clone().map(|r| (ei, r)))
        .collect()
}

/// Route one edge through an ordered list of mandatory waypoints (the existing
/// bend points).  Each leg is an independent A* search on the same lattice;
/// the waypoint itself is connected with free-point L-connectors so it is
/// guaranteed to appear in the final route.
fn route_via_waypoints(
    graph: &Graph,
    options: &LayoutOptions,
    d: &Distances,
    cost: &CostModel,
    edge: usize,
    waypoints: &[Point],
    octilinear: bool,
) -> Option<Vec<Point>> {
    let e = graph.edges.get(edge)?;
    if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
        return None;
    }
    let coords = orthogonal::build_lattice_coords(graph, options, d);
    if coords.nx() < 2 || coords.ny() < 2 {
        return None;
    }
    let obstacles = obstacles_for_edge(graph, edge, d, false);
    let blocked = build_blocked(&coords, &obstacles, octilinear);
    let assignments = PortAssignments::build(graph, options, d, &[edge]);
    let empty_occ = Occupancy::new(&coords);
    let mono = MonotonicRules::unrestricted();
    let mut combined: Vec<Point> = Vec::new();
    let legs = waypoints.len() + 1;
    for leg in 0..legs {
        let first_leg = leg == 0;
        let last_leg = leg + 1 == legs;
        let start_point = if first_leg {
            None
        } else {
            Some(waypoints[leg - 1])
        };
        let goal_point = if last_leg { None } else { Some(waypoints[leg]) };
        let mut leg_sol: Option<RouteSolution> = None;
        for &soft in &[false, true] {
            let starts: Vec<Connector> = if first_leg {
                orthogonal::endpoint_connectors(
                    graph,
                    options,
                    d,
                    cost,
                    &coords,
                    &assignments,
                    &empty_occ,
                    edge,
                    0,
                    &obstacles,
                    Some(&blocked),
                    &mono,
                    soft,
                    false,
                )
            } else {
                let raw = free_point_connectors(
                    &coords,
                    Some(&blocked),
                    &obstacles,
                    d,
                    cost,
                    start_point.unwrap(),
                );
                prepare_connectors(raw, &empty_occ, soft, false)
            };
            if starts.is_empty() {
                continue;
            }
            let goals: Vec<Connector> = if last_leg {
                orthogonal::endpoint_connectors(
                    graph,
                    options,
                    d,
                    cost,
                    &coords,
                    &assignments,
                    &empty_occ,
                    edge,
                    1,
                    &obstacles,
                    Some(&blocked),
                    &mono,
                    soft,
                    false,
                )
            } else {
                let raw = free_point_connectors(
                    &coords,
                    Some(&blocked),
                    &obstacles,
                    d,
                    cost,
                    goal_point.unwrap(),
                );
                prepare_connectors(raw, &empty_occ, soft, false)
            };
            if goals.is_empty() {
                continue;
            }
            let cfg = SearchConfig {
                coords: &coords,
                blocked: Some(&blocked),
                occ: &empty_occ,
                cost,
                mono: &mono,
                octilinear,
                soft,
                center_line: None,
                max_expansions: 350_000,
            };
            if let Some(sol) = astar_search(&cfg, &starts, &goals) {
                leg_sol = Some(sol);
                break;
            }
        }
        let sol = leg_sol?;
        if combined.is_empty() {
            combined = sol.route;
        } else {
            combined.extend(sol.route.into_iter().skip(1));
        }
    }
    let cleaned = clean_route(&combined);
    if cleaned.len() >= 2 {
        Some(cleaned)
    } else {
        None
    }
}

fn is_bus_member(options: &LayoutOptions) -> bool {
    !matches!(options.routing.bus_membership, BusMembership::None)
}

/// Apply bus membership routing on top of already computed routes.
fn apply_bus_membership(
    graph: &Graph,
    options: &LayoutOptions,
    d: &Distances,
    cost: &CostModel,
    processed: &[usize],
    routes: &mut [Option<Vec<Point>>],
) {
    if !is_bus_member(options) {
        return;
    }
    let processed_set: BTreeSet<usize> = processed.iter().copied().collect();
    let groups = super::common::bus_groups(graph, options, false);
    for group in groups {
        let g: Vec<usize> = group
            .into_iter()
            .filter(|e| processed_set.contains(e) && routes.get(*e).is_some())
            .collect();
        if g.len() < 2 {
            continue;
        }
        let existing: Vec<Vec<Point>> = (0..graph.edges.len())
            .map(|i| {
                routes
                    .get(i)
                    .and_then(|r| r.clone())
                    .unwrap_or_else(|| graph.edges[i].effective_route(graph))
            })
            .collect();
        if let Some(new_routes) =
            bus::try_bus_routes_for_group(graph, options, &g, &existing, d, cost)
        {
            for (ei, r) in new_routes {
                if ei < routes.len() {
                    routes[ei] = Some(r);
                }
            }
        }
    }
}

/// Orthogonal / Polyline router entry point.
pub fn route_polyline(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() || graph.nodes.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    let cost = CostModel::from_options(options);
    let style = options.routing.polyline_routing;
    let old_bends: Vec<Vec<Point>> = graph
        .edges
        .iter()
        .map(|e| {
            if e.route.len() > 2 {
                e.route[1..e.route.len() - 1].to_vec()
            } else {
                Vec::new()
            }
        })
        .collect();

    let mut routes: Vec<Option<Vec<Point>>> = vec![None; graph.edges.len()];

    match style {
        PolylineRouting::Orthogonal => {
            let mut ortho_opts = options.clone();
            if ortho_opts.routing.enable_rerouting {
                ortho_opts.routing.reroute_crossing_edges = true;
            }
            let allow = ortho_opts.routing.reroute_crossing_edges;
            let computed =
                orthogonal::compute_orthogonal_routes(graph, &ortho_opts, &processed, allow);
            for (ei, r) in computed {
                if ei < routes.len() {
                    routes[ei] = Some(r);
                }
            }
        }
        PolylineRouting::Octilinear | PolylineRouting::Polyline => {
            let computed = compute_octilinear_routes(graph, options, &processed);
            for (ei, r) in computed {
                if ei < routes.len() {
                    routes[ei] = Some(r);
                }
            }
        }
        PolylineRouting::Curved => {
            // Base routes via the orthogonal lattice; smoothing happens after
            // the bus / waypoint passes below.
            let mut base_opts = options.clone();
            base_opts.routing.reroute_crossing_edges = false;
            let computed =
                orthogonal::compute_orthogonal_routes(graph, &base_opts, &processed, false);
            for (ei, r) in computed {
                if ei < routes.len() {
                    routes[ei] = Some(r);
                }
            }
        }
    }

    // Forced waypoints from existing bends (not meaningful for curved styles:
    // smoothing intentionally rounds the bends away).
    if options.routing.route_through_existing_bends && style != PolylineRouting::Curved {
        let octi = matches!(
            style,
            PolylineRouting::Octilinear | PolylineRouting::Polyline
        );
        for &ei in &processed {
            if old_bends.get(ei).map(|b| b.is_empty()).unwrap_or(true) {
                continue;
            }
            if let Some(r) =
                route_via_waypoints(graph, options, &d, &cost, ei, &old_bends[ei], octi)
            {
                routes[ei] = Some(r);
            }
        }
    }

    apply_bus_membership(graph, options, &d, &cost, &processed, &mut routes);

    if style == PolylineRouting::Curved {
        let obstacles_cache: Vec<Vec<Rect>> = processed
            .iter()
            .map(|&ei| obstacles_for_edge(graph, ei, &d, false))
            .collect();
        for (idx, &ei) in processed.iter().enumerate() {
            let Some(base) = routes[ei].clone() else {
                continue;
            };
            let smoothed = curved::smooth_route(&base, options);
            let ok = smoothed.len() >= 2
                && smoothed.iter().all(|p| p.is_finite())
                && !polyline_hits_obstacles(&smoothed, &obstacles_cache[idx], 1e-6);
            if ok {
                routes[ei] = Some(smoothed);
            } else {
                routes[ei] = Some(base);
            }
        }
    }

    for &ei in &processed {
        if let Some(r) = routes.get(ei).and_then(|r| r.clone()) {
            if r.len() >= 2 && r.iter().all(|p| p.is_finite()) {
                graph.edges[ei].route = r;
            }
        }
    }
    place_edge_labels(graph, &processed, options);
    Ok(())
}

/// True when every segment of a route has slope 0, infinity, +1 or -1.
pub fn is_octilinear_route(route: &[Point], tolerance: f64) -> bool {
    if route.len() < 2 {
        return false;
    }
    route.windows(2).all(|w| {
        let dx = (w[1].x - w[0].x).abs();
        let dy = (w[1].y - w[0].y).abs();
        dx <= tolerance || dy <= tolerance || (dx - dy).abs() <= tolerance
    })
}

/// Marker to keep `Coords` used in public diagnostics.
#[allow(dead_code)]
fn _coords_marker(_: &Coords) {}
