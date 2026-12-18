//! Organic edge router.
//!
//! The router follows a force-directed paradigm: nodes repel edges, edges
//! contract, and each edge's route is relaxed separately under a deterministic
//! schedule:
//!
//! 1. A feasible initial path is computed for the edge.  If
//!    `use_existing_bends` is set and the edge already has a route, that route
//!    (with border endpoints) is used as the initial polyline; otherwise a
//!    robust orthogonal A* route (`orthogonal::initial_routes`) seeds the
//!    relaxation so that even crowded graphs start from an obstacle-free path.
//!    A straight clipped route is the fallback seed.
//! 2. The initial polyline is resampled into a chain of fixed endpoints and
//!    interior samples.  For a bounded number of deterministic iterations the
//!    interior samples are relaxed under:
//!    * a contractive force towards the straight chord between the border
//!      endpoints,
//!    * a Laplacian smoothing force,
//!    * repulsion from every node rectangle inflated by the minimum distance
//!      (samples inside an inflated rectangle are pushed out; nearby samples
//!      feel a short-range repulsion).
//!    A tiny deterministic jitter derived from `options.seed` breaks exact
//!    symmetries.
//! 3. Samples are projected out of inflated obstacles, segments that still cut
//!    an obstacle are repaired by inserting pushed-out points, and the result
//!    is smoothed once more.
//! 4. The relaxed samples are converted to a smooth polyline with a
//!    centripetal Catmull-Rom spline.  Every candidate output is validated
//!    against the inflated obstacles; if smoothing overshoots into a node the
//!    relaxed samples (or finally the obstacle-free seed route) are used
//!    instead.
//!
//! `route_only_necessary` skips edges whose existing (or implicit straight)
//! route already respects the minimum distance to all unrelated nodes; those
//! edges and their labels stay byte-identical.  Self-loops become smooth
//! rounded loops.  Edge labels are placed when `place_edge_labels` is set.

use crate::errors::LayoutResult;
use crate::geometry::{distance_point_to_polyline, Point, Rect};
use crate::graph::Graph;
use crate::options::LayoutOptions;
use crate::rng::Rng;

use super::common::{
    clean_route, clipped_straight_route, obstacles_for_edge, orthogonal_self_loop,
    place_edge_labels, polyline_hits_obstacles, scope_edges, self_loop_slot, Distances,
};
use super::orthogonal;
use super::smooth;

fn point_inside(p: Point, r: &Rect) -> bool {
    p.x > r.left() && p.x < r.right() && p.y > r.top() && p.y < r.bottom()
}

/// Push a point just outside the nearest side of every inflated rectangle it
/// is inside.
fn project_out(mut p: Point, obstacles: &[Rect], push: f64) -> Point {
    for _ in 0..4 {
        let mut moved = false;
        for r in obstacles {
            if point_inside(p, r) {
                let dl = p.x - r.left();
                let dr = r.right() - p.x;
                let dt = p.y - r.top();
                let db = r.bottom() - p.y;
                let m = dl.min(dr).min(dt).min(db);
                if m == dl {
                    p.x = r.left() - push;
                } else if m == dr {
                    p.x = r.right() + push;
                } else if m == dt {
                    p.y = r.top() - push;
                } else {
                    p.y = r.bottom() + push;
                }
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    p
}

/// Push a point just outside the rectangle via its nearest side (used for
/// midpoint repair).
fn push_out_of(p: Point, r: &Rect, push: f64) -> Point {
    let dl = (p.x - r.left()).abs();
    let dr = (r.right() - p.x).abs();
    let dt = (p.y - r.top()).abs();
    let db = (r.bottom() - p.y).abs();
    let m = dl.min(dr).min(dt).min(db);
    let mut q = p;
    if m == dl {
        q.x = r.left() - push;
    } else if m == dr {
        q.x = r.right() + push;
    } else if m == dt {
        q.y = r.top() - push;
    } else {
        q.y = r.bottom() + push;
    }
    q
}

/// Insert a pushed-out midpoint into any segment that still cuts an inflated
/// obstacle.  Returns the repaired polyline and whether any repair happened.
fn repair_samples(
    mut samples: Vec<Point>,
    obstacles: &[Rect],
    max_points: usize,
) -> (Vec<Point>, bool) {
    let mut repaired_any = false;
    for _round in 0..4 {
        if samples.len() >= max_points {
            break;
        }
        let mut out: Vec<Point> = Vec::with_capacity(samples.len() + 4);
        out.push(samples[0]);
        let mut changed = false;
        for i in 0..samples.len().saturating_sub(1) {
            let a = samples[i];
            let b = samples[i + 1];
            if b.distance(a) > 1e-9 {
                if let Some(r) = obstacles
                    .iter()
                    .find(|r| crate::geometry::segment_intersects_rect_interior(a, b, r, 0.0))
                {
                    let mid = a.lerp(b, 0.5);
                    let target = push_out_of(mid, r, 1.0);
                    if target.distance(mid) > 1e-6 {
                        out.push(target);
                        changed = true;
                        repaired_any = true;
                    }
                }
            }
            out.push(b);
        }
        samples = out;
        if !changed {
            break;
        }
    }
    (samples, repaired_any)
}

fn route_satisfies_min_distance(graph: &Graph, edge: usize, d: &Distances) -> bool {
    let Some(e) = graph.edges.get(edge) else {
        return false;
    };
    let route: Vec<Point> = if e.route.len() >= 2 {
        e.route.clone()
    } else {
        match clipped_straight_route(graph, edge) {
            Some(r) => r,
            None => return false,
        }
    };
    if route.len() < 2 || route.iter().any(|p| !p.is_finite()) {
        return false;
    }
    let Some(s) = graph.nodes.get(e.source) else {
        return false;
    };
    let Some(t) = graph.nodes.get(e.target) else {
        return false;
    };
    // Endpoints should lie on the endpoint borders (tolerance 1.0).
    let sr = s.rect().inflate(1.0);
    let tr = t.rect().inflate(1.0);
    if !sr.contains_point(route[0]) || !tr.contains_point(*route.last().unwrap()) {
        return false;
    }
    if e.source == e.target {
        return true;
    }
    let obstacles = obstacles_for_edge(graph, edge, d, d.use_labels);
    !polyline_hits_obstacles(&route, &obstacles, 1e-6)
}

/// Relax one edge route.  Returns the final polyline (always at least two
/// points when the seed is valid).
fn relax_edge_route(
    seed: &[Point],
    obstacles: &[Rect],
    clearance: f64,
    seed_jitter: f64,
    rng: &mut Rng,
) -> Vec<Point> {
    let base = clean_route(seed);
    if base.len() < 2 {
        return base;
    }
    if base.len() == 2 || base.iter().any(|p| !p.is_finite()) {
        // Still allow a tiny deterministic bow for straight seeds with an
        // obstacle nearby so the route is organic rather than a rigid line.
        if base.len() != 2 {
            return base;
        }
    }
    let a = base[0];
    let b = *base.last().unwrap();
    let length = a.distance(b);
    let spacing = (clearance * 0.8).clamp(6.0, 18.0);
    let mut samples = smooth::resample_adaptive(&base, spacing, 8, 36);
    // If the seed is a straight segment, a resample yields collinear points;
    // the relaxation below is still meaningful (obstacles push them apart).
    let n = samples.len();
    if n < 3 {
        return base;
    }
    // Relevant obstacles: those close to the seed bounding box.
    let mut bbox = Rect::from_points(&samples).unwrap_or(Rect::new(a.x, a.y, 1.0, 1.0));
    bbox = bbox.inflate(clearance + 40.0);
    let obs: Vec<Rect> = obstacles
        .iter()
        .filter(|r| r.overlaps(&bbox))
        .cloned()
        .collect();
    // During relaxation we push samples away from slightly padded obstacles so
    // that the final Catmull-Rom curve cannot cut an obstacle corner even
    // though its control points stay outside the exact clearance rectangle.
    let pad = (spacing * 0.8).max(4.0);
    let relax_obs: Vec<Rect> = obs.iter().map(|r| r.inflate(pad)).collect();

    // Deterministic tiny lateral jitter (breaks exact symmetry, seed dependent).
    let chord = b - a;
    let clen = chord.length().max(1e-9);
    let perp = Point::new(-chord.y / clen, chord.x / clen);
    for i in 1..n - 1 {
        let j = rng.range_f64(-1.0, 1.0) * seed_jitter;
        samples[i] = samples[i] + perp * j;
    }
    let _ = length;

    let iterations = 42usize;
    let influence = (clearance * 0.6).max(4.0);
    for _it in 0..iterations {
        let prev = samples.clone();
        for i in 1..n - 1 {
            let p = prev[i];
            let t = i as f64 / (n - 1) as f64;
            let line = a.lerp(b, t);
            let mut force = (line - p) * 0.075;
            force += ((prev[i - 1] + prev[i + 1]) * 0.5 - p) * 0.48;
            for r in &relax_obs {
                let inside = point_inside(p, r);
                if inside {
                    // Push out through the nearest side.
                    let target = push_out_of(p, r, 2.0);
                    let delta = target - p;
                    let dl = delta.length();
                    if dl > 1e-9 {
                        let strength = (dl * 1.6).min(clearance * 1.5 + 8.0);
                        force += delta / dl * strength;
                    }
                } else {
                    let q = Point::new(
                        p.x.clamp(r.left(), r.right()),
                        p.y.clamp(r.top(), r.bottom()),
                    );
                    let dist = p.distance(q);
                    if dist < influence && dist > 1e-9 {
                        force += (p - q) / dist * ((influence - dist) / influence) * 1.1;
                    }
                }
            }
            // Keep displacement bounded per iteration so the relaxation is
            // stable for long edges and tight corridors.
            let fl = force.length();
            let max_step = spacing * 1.5;
            let step = if fl > max_step {
                force * (max_step / fl)
            } else {
                force
            };
            samples[i] = p + step * 0.85;
        }
        for i in 1..n - 1 {
            samples[i] = project_out(samples[i], &relax_obs, 1.0);
        }
        samples[0] = a;
        samples[n - 1] = b;
    }

    // Final light smoothing with projection.
    for _ in 0..5 {
        let prev = samples.clone();
        for i in 1..n - 1 {
            let p = (prev[i - 1] + prev[i + 1] + prev[i] * 2.0) * 0.25;
            samples[i] = project_out(p, &relax_obs, 0.75);
        }
        samples[0] = a;
        samples[n - 1] = b;
    }

    let (repaired, _) = repair_samples(samples.clone(), &relax_obs, 72);
    samples = repaired;

    let seed_valid = |route: &[Point]| -> bool {
        route.len() >= 2
            && route.iter().all(|p| p.is_finite())
            && !polyline_hits_obstacles(route, &obs, 1e-6)
    };
    let fallback_seed = clean_route(&base);
    let fallback_valid = seed_valid(&fallback_seed);

    // Smooth Catmull-Rom through the relaxed samples.
    let smooth_route = smooth::catmull_rom_polyline(&samples, 3.5, 0.35, false);
    let mut smooth_clean = clean_route(&smooth_route);
    if smooth_clean.len() > 80 {
        let resampled = smooth::resample(&smooth_clean, 80);
        smooth_clean = clean_route(&resampled);
    }
    if seed_valid(&smooth_clean) {
        // A route that barely deviates from its straight chord is returned as
        // a clean two-point line (avoids microscopic relaxation ripples).
        let max_dev = smooth_clean
            .iter()
            .map(|p| {
                let ab = b - a;
                let l2 = ab.length_squared();
                if l2 <= 1e-12 {
                    p.distance(a)
                } else {
                    let t = ((*p - a).dot(ab) / l2).clamp(0.0, 1.0);
                    p.distance(a + ab * t)
                }
            })
            .fold(0.0f64, f64::max);
        if max_dev < 0.5 {
            return vec![a, b];
        }
        return smooth_clean;
    }
    if seed_valid(&samples) {
        return samples;
    }
    if fallback_valid {
        return fallback_seed;
    }
    // Last resort: straight clip (still has border endpoints; obstacle
    // avoidance may be impossible in degenerate crowded inputs).
    base
}

/// Organic edge router entry point.
pub fn route_organic(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() || graph.nodes.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    let clearance = d.node_clearance.max(2.0);
    let route_only = options.routing.route_only_necessary;

    let mut targets: Vec<usize> = Vec::new();
    for &ei in &processed {
        if route_only && route_satisfies_min_distance(graph, ei, &d) {
            continue;
        }
        targets.push(ei);
    }
    if targets.is_empty() {
        return Ok(());
    }

    let old_routes: Vec<Vec<Point>> = graph.edges.iter().map(|e| e.route.clone()).collect();
    // Feasible obstacle-avoiding seeds for all target edges.
    let seeds = orthogonal::initial_routes(graph, options, &targets);
    let mut rng = Rng::for_domain(options.seed, 0x6f_72_67_61_6e_69_63);

    let mut new_routes: Vec<(usize, Vec<Point>)> = Vec::new();
    for &ei in &targets {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        if e.source == e.target {
            let Some(node) = graph.nodes.get(e.source) else {
                continue;
            };
            let obs = obstacles_for_edge(graph, ei, &d, d.use_labels);
            let loop_route = orthogonal_self_loop(
                node.rect(),
                self_loop_slot(graph, ei),
                clearance,
                d.edge_clearance.max(8.0),
                &obs,
            );
            let rounded = smooth::round_corners(&loop_route, 0.8, 0.5, 0.5, false, 4.0);
            let route = if rounded.len() >= 2 && !polyline_hits_obstacles(&rounded, &obs, 1e-6) {
                rounded
            } else {
                loop_route
            };
            new_routes.push((ei, route));
            continue;
        }
        let obstacles = obstacles_for_edge(graph, ei, &d, d.use_labels);
        let mut seed: Option<Vec<Point>> = None;
        if options.routing.use_existing_bends && old_routes[ei].len() >= 2 {
            let old = clean_route(&old_routes[ei]);
            if old.len() >= 2 && old.iter().all(|p| p.is_finite()) {
                // Re-anchor endpoints to the border if the stored route starts
                // or ends somewhere else (e.g. at node centres).
                let mut s = old.clone();
                if let Some(clip) = clipped_straight_route(graph, ei) {
                    let s_node = &graph.nodes[e.source];
                    let t_node = &graph.nodes[e.target];
                    if !s_node.rect().inflate(1.0).contains_point(s[0]) {
                        s[0] = clip[0];
                    }
                    if !t_node
                        .rect()
                        .inflate(1.0)
                        .contains_point(*s.last().unwrap())
                    {
                        let last = s.len() - 1;
                        s[last] = clip[1];
                    }
                }
                seed = Some(s);
            }
        }
        if seed.is_none() {
            if let Some(r) = seeds.get(ei).and_then(|r| r.clone()) {
                if r.len() >= 2 && r.iter().all(|p| p.is_finite()) {
                    seed = Some(r);
                }
            }
        }
        if seed.is_none() {
            seed = clipped_straight_route(graph, ei);
        }
        let Some(seed) = seed else { continue };
        let jitter = 0.2 + 0.3 * ((ei as f64 * 0.6180339887).fract());
        let route = relax_edge_route(&seed, &obstacles, clearance, jitter, &mut rng);
        if route.len() >= 2 && route.iter().all(|p| p.is_finite()) {
            new_routes.push((ei, route));
        }
    }

    for (ei, route) in new_routes {
        if ei < graph.edges.len() {
            graph.edges[ei].route = route;
        }
    }
    place_edge_labels(graph, &targets, options);
    Ok(())
}

/// Diagnostic helper: minimum distance from a route to every unrelated node
/// (used by the organic tests to validate the minimum-distance guarantee).
pub fn min_node_distance_of_route(graph: &Graph, edge: usize, route: &[Point]) -> f64 {
    let Some(e) = graph.edges.get(edge) else {
        return 0.0;
    };
    let mut best = f64::INFINITY;
    for (ni, n) in graph.nodes.iter().enumerate() {
        if ni == e.source || ni == e.target {
            continue;
        }
        let r = n.rect().inflate(0.0);
        // Distance from the route to the rectangle.
        for w in route.windows(2) {
            for k in 0..=8 {
                let p = w[0].lerp(w[1], k as f64 / 8.0);
                let q = Point::new(
                    p.x.clamp(r.left(), r.right()),
                    p.y.clamp(r.top(), r.bottom()),
                );
                let dist = if point_inside(p, &r) {
                    0.0
                } else {
                    p.distance(q)
                };
                if dist < best {
                    best = dist;
                }
            }
        }
    }
    if best.is_finite() {
        best
    } else {
        f64::INFINITY
    }
}

/// Marker to keep the diagnostic import used.
#[allow(dead_code)]
fn _diag_marker(p: Point, route: &[Point]) -> f64 {
    distance_point_to_polyline(p, route)
}
