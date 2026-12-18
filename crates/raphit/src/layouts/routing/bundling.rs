//! Edge bundling router.
//!
//! A deterministic, force-directed edge bundling (FDEB, Holten 2009)
//! implementation:
//!
//! 1. Every processed non-loop edge is reduced to the straight line between
//!    its clipped source/target border endpoints.  Existing bends are ignored
//!    and no obstacle avoidance is attempted: bundled routes may overlap
//!    nodes.
//! 2. Each edge is sampled into `N` control points (N grows with
//!    `bundling_quality`).
//! 3. All edge pairs receive a compatibility measure from angle, scale,
//!    position and length similarity.  Edges sharing an endpoint get a small
//!    bonus.  Compatible edges attract their corresponding control points;
//!    a Laplacian spring preserves spacing and a light chord pull keeps the
//!    bundle from flapping.  `bundling_strength` scales the attraction step
//!    and weakens the spring, so 0 reproduces straight lines and 1 produces
//!    tightly merged corridors.  `bundling_quality` controls the sample count
//!    and number of iterations (and therefore runtime and smoothness).
//! 4. Control points are reparameterised uniformly, lightly smoothed and
//!    converted to a smooth polyline with a centripetal Catmull-Rom spline.
//!    The first/last points stay exactly on the node borders.
//!
//! Self-loops are excluded from the bundling simulation and become small
//! rounded loops.  Unprocessed edges are never modified.  `options.seed`
//! shuffles the edge order inside each iteration so results are deterministic
//! but seed-dependent only through floating-point accumulation order.

use crate::errors::LayoutResult;
use crate::geometry::Point;
use crate::graph::Graph;
use crate::options::LayoutOptions;
use crate::rng::{Rng, DEFAULT_SEED};

use super::common::{
    clean_route, clipped_straight_route, obstacles_for_edge, orthogonal_self_loop,
    place_edge_labels, scope_edges, self_loop_slot, Distances,
};
use super::smooth;

struct BEdge {
    edge: usize,
    a: Point,
    b: Point,
    dir: Point,
    len: f64,
    mid: Point,
    samples: Vec<Point>,
}

fn compatibility(a: &BEdge, b: &BEdge) -> f64 {
    if a.len < 1e-6 || b.len < 1e-6 {
        return 0.0;
    }
    let dot = a.dir.dot(b.dir).clamp(-1.0, 1.0).abs();
    let angle = dot * dot;
    let avg = 0.5 * (a.len + b.len);
    let (lo, hi) = if a.len <= b.len {
        (a.len, b.len)
    } else {
        (b.len, a.len)
    };
    let scale = 2.0 / (avg / lo + hi / avg);
    let mid_d = a.mid.distance(b.mid);
    let position = 1.0 / (1.0 + mid_d / (avg * 0.65 + 1e-6));
    let length = avg / hi;
    let c = angle * scale * position * length;
    if a.edge != b.edge {
        // Shared endpoint bonus for star-like connectivity.
        // (The caller only uses this for different edges.)
    }
    c.clamp(0.0, 1.0)
}

/// Straight clipped route for an edge, or `None` when the edge is a loop or
/// has degenerate geometry (handled separately).
fn edge_clipped(graph: &Graph, edge: usize) -> Option<(Point, Point)> {
    let r = clipped_straight_route(graph, edge)?;
    if r.len() < 2 {
        return None;
    }
    let a = r[0];
    let b = *r.last().unwrap();
    if !a.is_finite() || !b.is_finite() || a.distance(b) <= 1e-6 {
        return None;
    }
    Some((a, b))
}

pub fn route_edge_bundling(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() || graph.nodes.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    let strength = if options.routing.bundling_strength.is_finite() {
        options.routing.bundling_strength.clamp(0.0, 1.0)
    } else {
        0.5
    };
    let quality = if options.routing.bundling_quality.is_finite() {
        options.routing.bundling_quality.clamp(0.0, 1.0)
    } else {
        0.5
    };
    let mut rng = Rng::for_domain(
        if options.seed == DEFAULT_SEED {
            options.seed
        } else {
            options.seed
        },
        0x62_75_6e_64_6c_65,
    );

    let mut new_routes: Vec<(usize, Vec<Point>)> = Vec::new();
    let mut bedges: Vec<BEdge> = Vec::new();
    let mut edge_to_b: Vec<Option<usize>> = vec![None; graph.edges.len()];

    let n_samples = (12.0 + 18.0 * quality).round() as usize;
    let n_samples = n_samples.clamp(12, 30);

    for &ei in &processed {
        let Some(e) = graph.edges.get(ei) else {
            continue;
        };
        if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        if e.source == e.target || edge_clipped(graph, ei).is_none() {
            // Self-loops and degenerate coincident-endpoint edges: small
            // rounded loop around the source node.
            let Some(node) = graph.nodes.get(e.source) else {
                continue;
            };
            let obs = obstacles_for_edge(graph, ei, &d, false);
            let loop_route = orthogonal_self_loop(
                node.rect(),
                self_loop_slot(graph, ei),
                d.node_clearance.max(4.0),
                d.edge_clearance.max(8.0),
                &obs,
            );
            let rounded = smooth::round_corners(&loop_route, 0.8, 0.5, 0.5, false, 4.0);
            let route = if rounded.len() >= 2 && rounded.iter().all(|p| p.is_finite()) {
                rounded
            } else {
                loop_route
            };
            new_routes.push((ei, route));
            continue;
        }
        let (a, b) = edge_clipped(graph, ei).unwrap();
        let len = a.distance(b);
        let dir = (b - a) / len.max(1e-9);
        let mid = (a + b) * 0.5;
        let samples = smooth::resample(&[a, b], n_samples);
        edge_to_b[ei] = Some(bedges.len());
        bedges.push(BEdge {
            edge: ei,
            a,
            b,
            dir,
            len,
            mid,
            samples,
        });
    }

    if !bedges.is_empty() {
        if strength <= 1e-9 || bedges.len() < 2 {
            // No bundling: straight clipped lines (or lightly subdivided).
            for be in &bedges {
                new_routes.push((be.edge, vec![be.a, be.b]));
            }
        } else {
            let m = bedges.len();
            let n = n_samples;
            // Pairwise compatibility.
            let mut compat: Vec<f64> = vec![0.0; m * m];
            let mut adjacent: Vec<bool> = vec![false; m * m];
            for i in 0..m {
                let ei = &graph.edges[bedges[i].edge];
                for j in i + 1..m {
                    let ej = &graph.edges[bedges[j].edge];
                    let mut c = compatibility(&bedges[i], &bedges[j]);
                    let share = ei.source == ej.source
                        || ei.source == ej.target
                        || ei.target == ej.source
                        || ei.target == ej.target;
                    adjacent[i * m + j] = share;
                    adjacent[j * m + i] = share;
                    if share {
                        c = (c * 1.2 + 0.05).min(1.0);
                    }
                    compat[i * m + j] = c;
                    compat[j * m + i] = c;
                }
            }
            let iterations = ((14.0 + 30.0 * quality).round() as usize).clamp(14, 46);
            let mut pts: Vec<Vec<Point>> = bedges.iter().map(|b| b.samples.clone()).collect();
            let avg_len = bedges.iter().map(|b| b.len).sum::<f64>() / m as f64;
            let base_step = (0.35 + 1.45 * strength) * (avg_len / 55.0).clamp(0.8, 7.0);
            let spring = 0.30 - 0.18 * strength;
            let chord_pull = 0.035 + 0.03 * strength;
            let max_force = 1.5 + 3.0 * strength;
            let mut order: Vec<usize> = (0..m).collect();
            for _it in 0..iterations {
                rng.shuffle(&mut order);
                let prev = pts.clone();
                let mut forces: Vec<Vec<(f64, f64)>> = vec![vec![(0.0, 0.0); n]; m];
                for &i in &order {
                    let a = bedges[i].a;
                    let b = bedges[i].b;
                    for k in 1..n - 1 {
                        let p = prev[i][k];
                        let t = k as f64 / (n - 1) as f64;
                        let chord = a.lerp(b, t);
                        let mut fx = (chord.x - p.x) * chord_pull;
                        let mut fy = (chord.y - p.y) * chord_pull;
                        // Laplacian spring.
                        let sx = (prev[i][k - 1].x + prev[i][k + 1].x) * 0.5 - p.x;
                        let sy = (prev[i][k - 1].y + prev[i][k + 1].y) * 0.5 - p.y;
                        fx += sx * spring;
                        fy += sy * spring;
                        // Attraction from compatible edges (corresponding point).
                        for j in 0..m {
                            if j == i {
                                continue;
                            }
                            let c = compat[i * m + j];
                            if c < 0.015 {
                                continue;
                            }
                            let q = prev[j][k];
                            let dx = q.x - p.x;
                            let dy = q.y - p.y;
                            let dist = (dx * dx + dy * dy).sqrt();
                            if dist < 1e-6 {
                                continue;
                            }
                            let gain = c * 1.0;
                            fx += dx / dist * gain;
                            fy += dy / dist * gain;
                        }
                        // Clamp force magnitude.
                        let mag = (fx * fx + fy * fy).sqrt();
                        if mag > max_force {
                            let s = max_force / mag;
                            fx *= s;
                            fy *= s;
                        }
                        forces[i][k] = (fx, fy);
                    }
                }
                // Apply simultaneously; endpoints stay fixed.
                for i in 0..m {
                    for k in 1..n - 1 {
                        let p = prev[i][k];
                        let (fx, fy) = forces[i][k];
                        pts[i][k] = Point::new(p.x + fx * base_step, p.y + fy * base_step);
                    }
                    pts[i][0] = bedges[i].a;
                    pts[i][n - 1] = bedges[i].b;
                }
            }
            // Reparameterise, lightly smooth, and sample with Catmull-Rom.
            for (i, be) in bedges.iter().enumerate() {
                let sampled = smooth::resample(&pts[i], n);
                let smoothed = smooth::smooth_polyline(&sampled, 2, 0.22, |p, _| p);
                let smooth_route = smooth::catmull_rom_polyline(&smoothed, 3.5, 0.25, false);
                let mut route = clean_route(&smooth_route);
                if route.len() < 2 || route.iter().any(|p| !p.is_finite()) {
                    route = vec![be.a, be.b];
                }
                if let Some(first) = route.first_mut() {
                    *first = be.a;
                }
                if let Some(last) = route.last_mut() {
                    *last = be.b;
                }
                new_routes.push((be.edge, route));
            }
        }
    }

    for (ei, route) in new_routes {
        if ei < graph.edges.len() && route.len() >= 2 {
            graph.edges[ei].route = route;
        }
    }
    place_edge_labels(graph, &processed, options);
    Ok(())
}
