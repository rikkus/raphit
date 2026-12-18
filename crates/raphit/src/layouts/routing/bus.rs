//! Orthogonal bus-style edge router.
//!
//! The router first computes a robust orthogonal A* route for every processed
//! edge, then replaces as many edges as possible with genuine bus routes:
//!
//! 1. **Backbone selection.**  Edges are partitioned into buses
//!    (`single_bus` is the default for this router; `defined_by_color`,
//!    `defined_by_label` and `defined_by_connected_components` are also
//!    supported).  For each bus, candidate trunks are horizontal/vertical free
//!    channels between rows/columns of inflated node rectangles (including the
//!    outer channels).  `preferred_segment_count` bounds how many parallel
//!    trunks are selected; `min_segment_length` filters short trunks.
//! 2. **Routing and recombination.**  Every bus edge leaves its source with a
//!    short perpendicular branch, travels along the trunk through a shared hub
//!    point (so all routes of a bus have a common corridor), and branches off
//!    to the target border.  Branch ports on a node side are ordered by the
//!    coordinate of the other endpoint (local crossing minimisation).
//!    `min_bus_connections` drops trunks that carry too few edges;
//!    `crossing_cost` biases trunk selection against routes that cross other
//!    edges.  When grid routing is enabled, trunks and branch ports are
//!    restricted to grid coordinates.
//! 3. **Validation / fallback.**  A bus route is only accepted if it avoids
//!    all inflated node obstacles and does not collide collinearly with the
//!    routes of other edges.  Edges for which no valid trunk route exists keep
//!    their robust orthogonal A* route as a fallback.
//!
//! The same `try_bus_routes_for_group` helper powers the bus-membership modes
//! of the polyline router.

use std::collections::BTreeMap;

use crate::errors::LayoutResult;
use crate::geometry::{segments_intersect, Point, Rect};
use crate::graph::Graph;
use crate::options::{BusMembership, LayoutOptions};

use super::common::{
    bus_groups, clean_route, obstacles_for_edge, place_edge_labels, polyline_hits_obstacles,
    scope_edges, Distances, Side,
};
use super::grid::CostModel;
use super::orthogonal;

const MAX_TRUNK_CANDIDATES: usize = 18;

fn merge_intervals(mut intervals: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    intervals.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut merged: Vec<(f64, f64)> = Vec::new();
    for (a, b) in intervals {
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

fn lane_multiples(g0: f64, g1: f64, sp: f64) -> Vec<f64> {
    let mut out = Vec::new();
    if g1 - g0 <= 1e-6 {
        return out;
    }
    let k0 = (g0 / sp).ceil() as i64;
    let k1 = (g1 / sp).floor() as i64;
    for k in k0..=k1 {
        let v = k as f64 * sp;
        if v >= g0 - 1e-6 && v <= g1 + 1e-6 {
            out.push(v);
        }
    }
    out
}

/// Candidate trunk coordinates for one orientation.
fn trunk_candidates(
    graph: &Graph,
    _options: &LayoutOptions,
    d: &Distances,
    horizontal: bool,
    target: f64,
) -> Vec<f64> {
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    for node in &graph.nodes {
        let r = node.rect().inflate(d.node_clearance);
        if !r.is_finite() || r.width <= 0.0 || r.height <= 0.0 {
            continue;
        }
        if horizontal {
            intervals.push((r.top(), r.bottom()));
        } else {
            intervals.push((r.left(), r.right()));
        }
        if d.use_labels {
            for label in &node.labels {
                let lr = label
                    .rect(node.center)
                    .inflate((d.node_clearance * 0.5).max(2.0));
                if lr.width > 0.0 && lr.height > 0.0 {
                    if horizontal {
                        intervals.push((lr.top(), lr.bottom()));
                    } else {
                        intervals.push((lr.left(), lr.right()));
                    }
                }
            }
        }
    }
    let merged = merge_intervals(intervals);
    if merged.is_empty() {
        return Vec::new();
    }
    let min_start = merged.first().unwrap().0;
    let max_end = merged.last().unwrap().1;
    let clear = d.edge_clearance.max(8.0);
    let grid = d.grid;
    let sp = d.grid_spacing.max(2.0);
    let mut lanes: Vec<f64> = Vec::new();
    if grid {
        let left = ((min_start - clear) / sp).floor() * sp;
        lanes.push(left);
        lanes.push(left - sp);
        lanes.push(left - 2.0 * sp);
        let right = ((max_end + clear) / sp).ceil() * sp;
        lanes.push(right);
        lanes.push(right + sp);
        lanes.push(right + 2.0 * sp);
    } else {
        for k in 0..3 {
            lanes.push(min_start - clear - k as f64 * clear);
            lanes.push(max_end + clear + k as f64 * clear);
        }
    }
    for w in merged.windows(2) {
        let g0 = w[0].1;
        let g1 = w[1].0;
        let width = g1 - g0;
        if width <= 1e-6 {
            continue;
        }
        if grid {
            let vals = lane_multiples(g0, g1, sp);
            if vals.len() <= 3 {
                lanes.extend(vals);
            } else {
                let center = (g0 + g1) * 0.5;
                let mut sorted = vals;
                sorted.sort_by(|a, b| (a - center).abs().total_cmp(&(b - center).abs()));
                sorted.truncate(3);
                lanes.extend(sorted);
            }
        } else {
            lanes.push((g0 + g1) * 0.5);
            if width > 3.0 * clear {
                lanes.push(g0 + width * 0.25);
                lanes.push(g0 + width * 0.75);
            }
        }
    }
    lanes.sort_by(|a, b| a.total_cmp(b));
    lanes.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    lanes.sort_by(|a, b| {
        (a - target)
            .abs()
            .total_cmp(&(b - target).abs())
            .then(a.total_cmp(b))
    });
    lanes.truncate(MAX_TRUNK_CANDIDATES);
    lanes
}

fn side_span(node: &crate::graph::Node, side: Side) -> (f64, f64) {
    let r = node.rect();
    if side.is_horizontal() {
        (r.top(), r.height)
    } else {
        (r.left(), r.width)
    }
}

fn side_border_point(node: &crate::graph::Node, side: Side, tangent: f64) -> Point {
    let r = node.rect();
    match side {
        Side::Left => Point::new(r.left(), tangent),
        Side::Right => Point::new(r.right(), tangent),
        Side::Top => Point::new(tangent, r.top()),
        Side::Bottom => Point::new(tangent, r.bottom()),
    }
}

fn polyline_length(route: &[Point]) -> f64 {
    route.windows(2).map(|w| w[0].distance(w[1])).sum()
}

fn polyline_bends(route: &[Point]) -> usize {
    let mut prev: Option<(i8, i8)> = None;
    let mut bends = 0usize;
    for w in route.windows(2) {
        let dx = w[1].x - w[0].x;
        let dy = w[1].y - w[0].y;
        if dx.abs() <= 1e-9 && dy.abs() <= 1e-9 {
            continue;
        }
        let sx = if dx.abs() <= 1e-9 {
            0
        } else if dx > 0.0 {
            1
        } else {
            -1
        };
        let sy = if dy.abs() <= 1e-9 {
            0
        } else if dy > 0.0 {
            1
        } else {
            -1
        };
        let d = (sx, sy);
        if let Some(p) = prev {
            if p != d {
                bends += 1;
            }
        }
        prev = Some(d);
    }
    bends
}

fn collinear_overlap_any(route: &[Point], other: &[(usize, Point, Point)], eps: f64) -> bool {
    for w in route.windows(2) {
        for &(_, a, b) in other {
            let a_h = (a.y - b.y).abs() <= eps;
            let b_h = (w[0].y - w[1].y).abs() <= eps;
            let a_v = (a.x - b.x).abs() <= eps;
            let b_v = (w[0].x - w[1].x).abs() <= eps;
            if a_h && b_h && (a.y - w[0].y).abs() <= eps {
                let (alo, ahi) = (a.x.min(b.x), a.x.max(b.x));
                let (blo, bhi) = (w[0].x.min(w[1].x), w[0].x.max(w[1].x));
                if ahi - alo > eps && bhi - blo > eps && ahi.min(bhi) - alo.max(blo) > eps {
                    return true;
                }
            }
            if a_v && b_v && (a.x - w[0].x).abs() <= eps {
                let (alo, ahi) = (a.y.min(b.y), a.y.max(b.y));
                let (blo, bhi) = (w[0].y.min(w[1].y), w[0].y.max(w[1].y));
                if ahi - alo > eps && bhi - blo > eps && ahi.min(bhi) - alo.max(blo) > eps {
                    return true;
                }
            }
        }
    }
    false
}

fn crossings_with_others(
    graph: &Graph,
    edge: usize,
    route: &[Point],
    other: &[(usize, Point, Point)],
) -> usize {
    let a = &graph.edges[edge];
    let mut n = 0usize;
    for &(j, p, q) in other {
        if j >= graph.edges.len() {
            continue;
        }
        let b = &graph.edges[j];
        if a.source == b.source
            || a.source == b.target
            || a.target == b.source
            || a.target == b.target
        {
            continue;
        }
        if route
            .windows(2)
            .any(|w| segments_intersect(w[0], w[1], p, q))
        {
            n += 1;
        }
    }
    n
}

struct LanePlan {
    routes: Vec<(usize, Vec<Point>)>,
    score: f64,
}

/// Build and validate the bus routes for one candidate trunk.
fn evaluate_trunk(
    graph: &Graph,
    options: &LayoutOptions,
    d: &Distances,
    cost: &CostModel,
    group: &[usize],
    horizontal: bool,
    lane: f64,
    obstacles: &[Vec<Rect>],
    other_segments: &[(usize, Point, Point)],
    other_by_edge: &[Vec<(usize, Point, Point)>],
) -> Option<LanePlan> {
    let min_conn = options.routing.min_bus_connections.max(2);
    if group.len() < min_conn {
        return None;
    }
    let grid = d.grid;
    let spacing = d.grid_spacing.max(2.0);
    let is_grid = |v: f64| -> bool {
        !grid || ((v / spacing).round() * spacing - v).abs() <= 1e-5 * spacing.max(1.0)
    };

    // Determine the branch side for each endpoint.
    let mut s_sides: Vec<Side> = Vec::with_capacity(group.len());
    let mut t_sides: Vec<Side> = Vec::with_capacity(group.len());
    for &ei in group {
        let e = graph.edges.get(ei)?;
        let s = graph.nodes.get(e.source)?;
        let t = graph.nodes.get(e.target)?;
        let (ss, ts) = if horizontal {
            (
                if lane >= s.center.y {
                    Side::Bottom
                } else {
                    Side::Top
                },
                if lane >= t.center.y {
                    Side::Bottom
                } else {
                    Side::Top
                },
            )
        } else {
            (
                if lane >= s.center.x {
                    Side::Right
                } else {
                    Side::Left
                },
                if lane >= t.center.x {
                    Side::Right
                } else {
                    Side::Left
                },
            )
        };
        s_sides.push(ss);
        t_sides.push(ts);
    }

    // Collect endpoints per (node, side) and assign ordered port offsets.
    let mut per_side: BTreeMap<(usize, usize), Vec<(usize, usize)>> = BTreeMap::new(); // (node, side) -> (group index, end)
    for k in 0..group.len() {
        let e = &graph.edges[group[k]];
        per_side
            .entry((e.source, s_sides[k].index()))
            .or_default()
            .push((k, 0));
        per_side
            .entry((e.target, t_sides[k].index()))
            .or_default()
            .push((k, 1));
    }
    // (group index, end) -> tangent coordinate.
    let mut tangent: Vec<[f64; 2]> = vec![[0.0; 2]; group.len()];
    for ((node, side_idx), mut endpoints) in per_side {
        let node_ref = graph.nodes.get(node)?;
        let side = Side::ALL[side_idx];
        let (origin, len) = side_span(node_ref, side);
        let margin = (len * 0.2).min(d.endpoint_border.max(2.0)).min(len * 0.25);
        let lo = origin + margin;
        let hi = origin + len - margin;
        if hi - lo <= 1e-6 {
            tangent[endpoints[0].0][endpoints[0].1] = origin + len * 0.5;
            continue;
        }
        let other_coord = |(k, end): (usize, usize)| -> f64 {
            let e = &graph.edges[group[k]];
            let other = if end == 0 { e.target } else { e.source };
            let p = graph
                .nodes
                .get(other)
                .map(|n| n.center)
                .unwrap_or(node_ref.center);
            if horizontal {
                p.x
            } else {
                p.y
            }
        };
        endpoints.sort_by(|a, b| {
            other_coord(*a)
                .total_cmp(&other_coord(*b))
                .then(a.0.cmp(&b.0))
        });
        let count = endpoints.len();
        let mut vals: Vec<f64> = Vec::new();
        if grid {
            let mut gvals = Vec::new();
            let k0 = (lo / spacing).ceil() as i64;
            let k1 = (hi / spacing).floor() as i64;
            for k in k0..=k1 {
                let v = k as f64 * spacing;
                if v >= lo - 1e-6 && v <= hi + 1e-6 {
                    gvals.push(v);
                }
            }
            if gvals.is_empty() {
                // No grid tangent on this side: the bus cannot honour grid
                // alignment for these branch ports.
                return None;
            }
            let kk = gvals.len();
            for rank in 0..count {
                let idx = if count <= kk {
                    (kk - count) / 2 + rank
                } else {
                    rank * (kk - 1) / (count - 1).max(1)
                };
                vals.push(gvals[idx.min(kk - 1)]);
            }
        } else {
            let kk = count.clamp(3, 7);
            for rank in 0..count {
                let idx = if count <= kk {
                    (kk - count) / 2 + rank
                } else {
                    rank * (kk - 1) / (count - 1).max(1)
                };
                let idx = idx.min(kk - 1);
                if kk <= 1 {
                    vals.push((lo + hi) * 0.5);
                } else {
                    vals.push(lo + (hi - lo) * idx as f64 / (kk - 1) as f64);
                }
            }
        }
        for (rank, &(k, end)) in endpoints.iter().enumerate() {
            tangent[k][end] = vals[rank.min(vals.len() - 1)];
        }
    }
    let branch_coord = |k: usize, end: usize| -> f64 {
        if horizontal {
            tangent[k][end]
        } else {
            tangent[k][end]
        }
    };
    let coords: Vec<f64> = (0..group.len())
        .flat_map(|k| [branch_coord(k, 0), branch_coord(k, 1)])
        .collect();
    if coords.is_empty() {
        return None;
    }
    // Shared backbone span: all branch attachment coordinates (the trunk is a
    // single straight line, so consecutive edges travel along the same lane
    // and overlap wherever their intervals intersect).
    let mut span_min = coords[0];
    let mut span_max = coords[0];
    for &c in &coords {
        span_min = span_min.min(c);
        span_max = span_max.max(c);
    }
    let min_seg = options.routing.min_segment_length.max(0.0);
    if span_max - span_min + 1e-9 < min_seg {
        return None;
    }
    // Every branch coordinate must be grid aligned in grid mode.
    if grid && coords.iter().any(|c| !is_grid(*c)) {
        return None;
    }

    let mut routes: Vec<(usize, Vec<Point>)> = Vec::new();
    let mut score = 0.0;
    let mut valid_count = 0usize;
    for (k, &ei) in group.iter().enumerate() {
        let e = graph.edges.get(ei)?;
        let s = graph.nodes.get(e.source)?;
        let t = graph.nodes.get(e.target)?;
        let s_side = s_sides[k];
        let t_side = t_sides[k];
        let sx = tangent[k][0];
        let tx = tangent[k][1];
        let s_port = side_border_point(s, s_side, sx);
        let t_port = side_border_point(t, t_side, tx);
        let route: Vec<Point> = if horizontal {
            clean_route(&[s_port, Point::new(sx, lane), Point::new(tx, lane), t_port])
        } else {
            clean_route(&[s_port, Point::new(lane, sx), Point::new(lane, tx), t_port])
        };
        if route.len() < 2 || route.iter().any(|p| !p.is_finite()) {
            continue;
        }
        if polyline_hits_obstacles(&route, &obstacles[k], 1e-6) {
            continue;
        }
        if collinear_overlap_any(&route, other_segments, 1e-6) {
            continue;
        }
        let bends = polyline_bends(&route);
        let crosses = crossings_with_others(graph, ei, &route, &other_by_edge[k]);
        let length = polyline_length(&route);
        score += length + bends as f64 * cost.bend + crosses as f64 * cost.crossing;
        routes.push((ei, route));
        valid_count += 1;
    }
    if valid_count < min_conn {
        return None;
    }
    Some(LanePlan { routes, score })
}

/// Try to construct bus-style routes for one bus group.
///
/// `existing_routes` holds the current route of every edge (used only to check
/// collisions with edges *outside* `group`).  Returns only the edges for which
/// a valid bus route was produced; other edges keep their existing route.
pub(crate) fn try_bus_routes_for_group(
    graph: &Graph,
    options: &LayoutOptions,
    group: &[usize],
    existing_routes: &[Vec<Point>],
    d: &Distances,
    cost: &CostModel,
) -> Option<Vec<(usize, Vec<Point>)>> {
    let group: Vec<usize> = group
        .iter()
        .copied()
        .filter(|&ei| {
            graph
                .edges
                .get(ei)
                .map(|e| {
                    e.source != e.target
                        && e.source < graph.nodes.len()
                        && e.target < graph.nodes.len()
                })
                .unwrap_or(false)
        })
        .collect();
    let min_conn = options.routing.min_bus_connections.max(2);
    if group.len() < min_conn {
        return None;
    }
    let in_group: std::collections::BTreeSet<usize> = group.iter().copied().collect();
    let mut other_segments: Vec<(usize, Point, Point)> = Vec::new();
    let mut other_by_edge: Vec<Vec<(usize, Point, Point)>> = vec![Vec::new(); group.len()];
    let mut all_other: Vec<(usize, Point, Point)> = Vec::new();
    for (j, r) in existing_routes.iter().enumerate() {
        if in_group.contains(&j) || r.len() < 2 {
            continue;
        }
        for w in r.windows(2) {
            all_other.push((j, w[0], w[1]));
            other_segments.push((j, w[0], w[1]));
        }
    }
    for (k, &ei) in group.iter().enumerate() {
        // For crossing counting we could pre-filter by adjacency, but the
        // helper already ignores shared-endpoint edges; keep all segments.
        other_by_edge[k] = all_other.clone();
        let _ = ei;
    }
    let obstacles: Vec<Vec<Rect>> = group
        .iter()
        .map(|&ei| obstacles_for_edge(graph, ei, d, d.use_labels))
        .collect();

    let mut plans: Vec<LanePlan> = Vec::new();
    for horizontal in [true, false] {
        let target = if horizontal {
            let c: f64 = group
                .iter()
                .filter_map(|&ei| graph.nodes.get(graph.edges[ei].source).map(|n| n.center.y))
                .sum::<f64>();
            c / group.len().max(1) as f64
        } else {
            let c: f64 = group
                .iter()
                .filter_map(|&ei| graph.nodes.get(graph.edges[ei].source).map(|n| n.center.x))
                .sum::<f64>();
            c / group.len().max(1) as f64
        };
        let lanes = trunk_candidates(graph, options, d, horizontal, target);
        for lane in lanes {
            if let Some(plan) = evaluate_trunk(
                graph,
                options,
                d,
                cost,
                &group,
                horizontal,
                lane,
                &obstacles,
                &other_segments,
                &other_by_edge,
            ) {
                plans.push(plan);
            }
        }
    }
    if plans.is_empty() {
        return None;
    }
    // Prefer plans covering more edges, then lower cost.
    plans.sort_by(|a, b| {
        b.routes
            .len()
            .cmp(&a.routes.len())
            .then(a.score.total_cmp(&b.score))
    });
    let wanted = options.routing.preferred_segment_count.clamp(1, 4);
    let mut covered: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
    let mut result: Vec<(usize, Vec<Point>)> = Vec::new();
    let mut used = vec![false; plans.len()];
    for _ in 0..wanted {
        let mut best_idx: Option<usize> = None;
        let mut best_new = 0usize;
        let mut best_score = f64::INFINITY;
        for (pi, plan) in plans.iter().enumerate() {
            if used[pi] {
                continue;
            }
            let new_cov = plan
                .routes
                .iter()
                .filter(|(ei, _)| !covered.contains(ei))
                .count();
            if new_cov < min_conn {
                continue;
            }
            let sc = plan.score / (new_cov.max(1) as f64);
            if new_cov > best_new || (new_cov == best_new && sc < best_score) {
                best_new = new_cov;
                best_score = sc;
                best_idx = Some(pi);
            }
        }
        let Some(pi) = best_idx else { break };
        used[pi] = true;
        for (ei, r) in &plans[pi].routes {
            if covered.insert(*ei) {
                result.push((*ei, r.clone()));
            }
        }
    }
    if result.is_empty() {
        None
    } else {
        Some(result)
    }
}

/// Orthogonal bus-style router entry point.
pub fn route_bus(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() || graph.nodes.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    let cost = CostModel::from_options(options);
    // For this entry an undefined bus membership means a single bus.
    let mut opts = options.clone();
    if opts.routing.bus_membership == BusMembership::None {
        opts.routing.bus_membership = BusMembership::SingleBus;
    }
    // Robust orthogonal A* routes first (also the fallback for edges that do
    // not fit a trunk).
    let base = orthogonal::compute_orthogonal_routes(graph, &opts, &processed, false);
    let mut routes: Vec<Option<Vec<Point>>> = vec![None; graph.edges.len()];
    for (ei, r) in base {
        if ei < routes.len() {
            routes[ei] = Some(r);
        }
    }
    let processed_set: std::collections::BTreeSet<usize> = processed.iter().copied().collect();
    let groups = bus_groups(graph, options, true);
    for group in groups {
        let g: Vec<usize> = group
            .into_iter()
            .filter(|e| processed_set.contains(e))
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
        if let Some(new_routes) = try_bus_routes_for_group(graph, &opts, &g, &existing, &d, &cost) {
            for (ei, r) in new_routes {
                if ei < routes.len() {
                    routes[ei] = Some(r);
                }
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
