//! Orthogonal channel router.
//!
//! # Algorithm
//!
//! 1. **Channel decomposition.**  Node rectangles inflated by the node
//!    clearance are projected onto the x and y axes.  The gaps between the
//!    merged projections are the vertical and horizontal *channels* of the
//!    drawing; the outer margins form the outer channels.  Every lane inside a
//!    channel is completely free of nodes, so any path that stays on lanes is
//!    automatically obstacle-free.
//! 2. **Channel lanes.**  A channel gets several parallel lanes (up to four)
//!    spaced at least one edge clearance apart, or grid-aligned lanes when
//!    grid routing is enabled.  These lanes are the `x` / `y` coordinates of a
//!    sparse channel grid; its vertices are lane intersections.
//! 3. **Port attachment.**  Each endpoint port is connected to the closest
//!    channel lane by a short orthogonal stub/connector (validated against
//!    obstacles), giving a start/goal vertex in the channel graph.
//! 4. **Path finding.**
//!    * `channel_path_finding = HighQuality`: A* over the channel grid with
//!      bend, crossing, minimum-distance and occupancy costs (the shared
//!      `grid::astar_search`).
//!    * `channel_path_finding = HighPerformance`: a pattern search that
//!      enumerates straight / L / Z / U channel patterns (through every
//!      horizontal and vertical channel) and picks the cheapest conflict-free
//!      one, optionally falling back to A* when no pattern fits.
//! 5. **Lane occupancy.**  Later edges may not share channel lanes or turn at
//!    occupied lane intersections; perpendicular crossings are allowed and
//!    charged `crossing_cost`.
//!
//! Edges that cannot be connected through channels (for example because a
//! node is completely surrounded by other nodes) fall back to the robust
//! orthogonal lattice router (`orthogonal::route_edge_fallback`).

use crate::errors::LayoutResult;
use crate::geometry::{Point, Rect};
use crate::graph::Graph;
use crate::options::{ChannelPathFinding, LayoutOptions};

use super::common::{
    obstacles_for_edge, orthogonal_self_loop, place_edge_labels, polyline_hits_obstacles,
    scope_edges, self_loop_slot, Distances, Side,
};
use super::grid::{
    astar_search, pattern_search, Connector, Coords, CostModel, MonotonicRules, Occupancy,
    RouteSolution, RoutedPathData, SearchConfig,
};
use super::orthogonal::{endpoint_connectors, fallback_orthogonal_route};
use super::ports::PortAssignments;

const MAX_CHANNEL_CELLS: usize = 40_000;
const MAX_LANES_PER_GAP: usize = 4;

fn merge_intervals(intervals: &mut Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    intervals.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut merged: Vec<(f64, f64)> = Vec::new();
    for &(a, b) in intervals.iter() {
        if a >= b {
            continue;
        }
        if let Some(last) = merged.last_mut() {
            if a <= last.1 + 1e-7 {
                last.1 = last.1.max(b);
                continue;
            }
        }
        merged.push((a, b));
    }
    merged
}

fn grid_lanes_in_gap(g0: f64, g1: f64, sp: f64) -> Vec<f64> {
    let mut vals = Vec::new();
    if g1 - g0 <= 1e-6 {
        return vals;
    }
    let k0 = (g0 / sp).ceil() as i64;
    let k1 = (g1 / sp).floor() as i64;
    // Strictly inside the gap (a lane on the inflated boundary is allowed but
    // choosing interior multiples gives a little extra safety margin).
    let mut candidates: Vec<f64> = Vec::new();
    for k in k0..=k1 {
        let x = k as f64 * sp;
        if x > g0 + 1e-6 && x < g1 - 1e-6 {
            candidates.push(x);
        }
    }
    if candidates.is_empty() {
        // A lane exactly on the boundary is legal (clearance == minimum).
        for k in k0..=k1 {
            let x = k as f64 * sp;
            if x >= g0 - 1e-6 && x <= g1 + 1e-6 {
                candidates.push(x);
            }
        }
    }
    if candidates.len() <= MAX_LANES_PER_GAP {
        return candidates;
    }
    let center = (g0 + g1) * 0.5;
    candidates.sort_by(|a, b| (a - center).abs().total_cmp(&(b - center).abs()));
    candidates.truncate(MAX_LANES_PER_GAP);
    candidates.sort_by(|a, b| a.total_cmp(b));
    vals.extend(candidates);
    vals
}

/// Compute all lanes for one axis.
fn axis_lanes(
    intervals: &mut Vec<(f64, f64)>,
    edge_clearance: f64,
    grid: bool,
    spacing: f64,
) -> Vec<f64> {
    let merged = merge_intervals(intervals);
    if merged.is_empty() {
        return Vec::new();
    }
    let min_start = merged.first().unwrap().0;
    let max_end = merged.last().unwrap().1;
    let clear = edge_clearance.max(8.0);
    let mut lanes: Vec<f64> = Vec::new();
    // Outer channels.
    if grid {
        let left = ((min_start - clear) / spacing).floor() * spacing;
        lanes.push(left);
        lanes.push(left - spacing);
        let right = ((max_end + clear) / spacing).ceil() * spacing;
        lanes.push(right);
        lanes.push(right + spacing);
    } else {
        lanes.push(min_start - clear);
        lanes.push(min_start - 2.0 * clear);
        lanes.push(max_end + clear);
        lanes.push(max_end + 2.0 * clear);
    }
    // Interior channels.
    for w in merged.windows(2) {
        let g0 = w[0].1;
        let g1 = w[1].0;
        let width = g1 - g0;
        if width <= 1e-6 {
            continue;
        }
        if grid {
            lanes.extend(grid_lanes_in_gap(g0, g1, spacing));
        } else {
            let margin = (width * 0.1).min(2.0);
            let usable = width - 2.0 * margin;
            let count = if usable < clear {
                1
            } else {
                ((usable / clear).floor() as usize).clamp(1, MAX_LANES_PER_GAP)
            };
            if count == 1 {
                lanes.push((g0 + g1) * 0.5);
            } else {
                let step = usable / (count - 1) as f64;
                for k in 0..count {
                    lanes.push(g0 + margin + k as f64 * step);
                }
            }
        }
    }
    lanes.sort_by(|a, b| a.total_cmp(b));
    lanes.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    lanes
}

fn thin_axis(lanes: Vec<f64>, keep: usize) -> Vec<f64> {
    if lanes.len() <= keep || keep < 4 {
        return lanes;
    }
    let n = lanes.len();
    let mut out = Vec::with_capacity(keep);
    out.push(lanes[0]);
    out.push(lanes[1]);
    let inner = n - 4;
    let target_inner = keep - 4;
    for k in 0..target_inner {
        let idx = 2 + (k * inner) / target_inner.max(1);
        out.push(lanes[idx.min(n - 3)]);
    }
    out.push(lanes[n - 2]);
    out.push(lanes[n - 1]);
    out.sort_by(|a, b| a.total_cmp(b));
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    out
}

/// Build the channel lane coordinates for a graph.
pub(crate) fn build_channel_coords(
    graph: &Graph,
    _options: &LayoutOptions,
    d: &Distances,
) -> Coords {
    if graph.nodes.is_empty() {
        return Coords::default();
    }
    let mut xints: Vec<(f64, f64)> = Vec::new();
    let mut yints: Vec<(f64, f64)> = Vec::new();
    for node in &graph.nodes {
        let r = node.rect().inflate(d.node_clearance);
        if r.width <= 0.0 || r.height <= 0.0 || !r.is_finite() {
            continue;
        }
        xints.push((r.left(), r.right()));
        yints.push((r.top(), r.bottom()));
        if d.use_labels {
            for label in &node.labels {
                let lr = label
                    .rect(node.center)
                    .inflate((d.node_clearance * 0.5).max(2.0));
                if lr.width > 0.0 && lr.height > 0.0 {
                    xints.push((lr.left(), lr.right()));
                    yints.push((lr.top(), lr.bottom()));
                }
            }
        }
    }
    let clear = d.edge_clearance.max(8.0);
    let mut xs = axis_lanes(&mut xints, clear, d.grid, d.grid_spacing.max(2.0));
    let mut ys = axis_lanes(&mut yints, clear, d.grid, d.grid_spacing.max(2.0));
    if xs.len() < 2 || ys.len() < 2 {
        return Coords::default();
    }
    // Thin lanes if the channel product would be too large.
    let mut guard = 0;
    while xs.len().saturating_mul(ys.len()) > MAX_CHANNEL_CELLS && guard < 12 {
        guard += 1;
        let area = (xs.len() * ys.len()) as f64;
        let factor = (area / MAX_CHANNEL_CELLS as f64).sqrt().max(1.05);
        let keep_x = ((xs.len() as f64) / factor).ceil().max(4.0) as usize;
        let keep_y = ((ys.len() as f64) / factor).ceil().max(4.0) as usize;
        xs = thin_axis(xs, keep_x);
        ys = thin_axis(ys, keep_y);
        if xs.len() <= 4 && ys.len() <= 4 {
            break;
        }
    }
    Coords::new(xs, ys)
}

#[allow(clippy::too_many_arguments)]
fn attempt_channel_edge(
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
        None,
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
        None,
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
        blocked: None,
        occ: occ_ref,
        cost,
        mono,
        octilinear: false,
        soft,
        center_line: Some((graph.nodes[e.source].center, graph.nodes[e.target].center)),
        max_expansions: 450_000,
    };
    let high_perf = options.routing.channel_path_finding == ChannelPathFinding::HighPerformance;
    let mut sol = None;
    if !soft && high_perf {
        sol = pattern_search(&cfg, &starts, &goals);
    }
    if sol.is_none() {
        sol = astar_search(&cfg, &starts, &goals);
    }
    let sol = sol?;
    if !soft && !ignore_obstacles && polyline_hits_obstacles(&sol.route, &obstacles_owned, 1e-6) {
        return None;
    }
    Some(sol)
}

fn route_channel_edge_attempts(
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
        attempt_channel_edge(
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

/// Orthogonal channel router entry point.
pub fn route_channel(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() || graph.nodes.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    let cost = CostModel::from_options(options);
    let coords = build_channel_coords(graph, options, &d);
    if coords.nx() < 2 || coords.ny() < 2 {
        // No usable channel decomposition: fall back to the robust lattice
        // router per edge.
        let mut new_routes: Vec<(usize, Vec<Point>)> = Vec::new();
        for &ei in &processed {
            let Some(e) = graph.edges.get(ei) else {
                continue;
            };
            let r = if e.source == e.target {
                match graph.nodes.get(e.source) {
                    Some(node) => {
                        let obs = obstacles_for_edge(graph, ei, &d, d.use_labels);
                        orthogonal_self_loop(
                            node.rect(),
                            self_loop_slot(graph, ei),
                            d.node_clearance,
                            d.edge_clearance.max(8.0),
                            &obs,
                        )
                    }
                    None => continue,
                }
            } else {
                super::orthogonal::route_edge_fallback(graph, options, &processed, ei)
                    .unwrap_or_else(|| fallback_orthogonal_route(graph, ei, &d))
            };
            if r.len() >= 2 {
                new_routes.push((ei, r));
            }
        }
        for (ei, r) in new_routes {
            graph.edges[ei].route = r;
        }
        place_edge_labels(graph, &processed, options);
        return Ok(());
    }
    let assignments = PortAssignments::build(graph, options, &d, &processed);
    let mut occ = Occupancy::new(&coords);
    let mut routed: Vec<Option<RoutedPathData>> = vec![None; graph.edges.len()];
    let mut routes: Vec<Option<Vec<Point>>> = vec![None; graph.edges.len()];
    let mut order: Vec<usize> = processed.clone();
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
            let route = orthogonal_self_loop(
                node.rect(),
                self_loop_slot(graph, ei),
                d.node_clearance,
                d.edge_clearance.max(8.0),
                &obs,
            );
            routes[ei] = Some(route);
            continue;
        }
        if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        match route_channel_edge_attempts(
            graph,
            options,
            &d,
            &cost,
            &coords,
            &assignments,
            &occ,
            ei,
        ) {
            Some(sol) => {
                occ.mark_path(&coords, &sol.data);
                routed[ei] = Some(sol.data);
                routes[ei] = Some(sol.route);
            }
            None => {
                let r = super::orthogonal::route_edge_fallback(graph, options, &processed, ei)
                    .unwrap_or_else(|| fallback_orthogonal_route(graph, ei, &d));
                routes[ei] = Some(r);
            }
        }
    }
    let _ = routed;
    for &ei in &processed {
        if let Some(r) = routes.get(ei).and_then(|r| r.clone()) {
            if r.len() >= 2 {
                graph.edges[ei].route = r;
            }
        }
    }
    place_edge_labels(graph, &processed, options);
    Ok(())
}

/// Expose channel coordinates for diagnostics/tests.
pub fn channel_lane_coords(graph: &Graph, options: &LayoutOptions) -> Coords {
    let d = Distances::from_options(options);
    build_channel_coords(graph, options, &d)
}

/// Marker to keep `Connector` import used.
#[allow(dead_code)]
fn _connector_marker(_: &Connector, _: Side) {}
