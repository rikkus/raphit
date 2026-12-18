//! Generic curve routing stage.
//!
//! This is a *post-processing* router: it takes the existing polyline routes
//! (or derives clipped straight routes for edges that do not have one yet) and
//! replaces them with smooth cubic Bezier splines sampled back to polylines.
//! Unlike the organic router it performs no obstacle avoidance -- routes keep
//! the corridor of the input polyline.
//!
//! Two connection styles are supported:
//!
//! * `Default`: bends are rounded with cubic Bezier arcs and the first/last
//!   polyline segment direction is preserved (the curve leaves the border in
//!   the same direction as the original route);
//! * `Organic`: a centripetal Catmull-Rom spline is fitted through all route
//!   points, with chord-based end tangents so the route starts/ends more
//!   organically instead of following the first/last segment.
//!
//! `smoothness` controls how much of the adjacent segments the rounding
//! consumes, `curve_tension` controls the Bezier handle length, and
//! `u_turn_symmetry` equalises the two rounding radii of 180-degree turns.

use crate::errors::LayoutResult;
use crate::graph::Graph;
use crate::options::{CurveConnectionStyle, LayoutOptions};

use super::common::{
    clean_route, clipped_straight_route, obstacles_for_edge, orthogonal_self_loop,
    place_edge_labels, scope_edges, self_loop_slot, Distances,
};
use crate::geometry::clip_endpoint_to_rect;

fn near_border(p: crate::geometry::Point, r: &crate::geometry::Rect, tol: f64) -> bool {
    if p.x >= r.left() - tol
        && p.x <= r.right() + tol
        && p.y >= r.top() - tol
        && p.y <= r.bottom() + tol
    {
        let d = (p.x - r.left())
            .abs()
            .min((r.right() - p.x).abs())
            .min((p.y - r.top()).abs())
            .min((r.bottom() - p.y).abs());
        d <= tol
    } else {
        r.distance_to_point(p) <= tol
    }
}

/// Ensure the first/last points of a route sit on the endpoint borders (the
/// curved router is also applied to centre-to-centre seed routes).
fn border_toward(
    center: crate::geometry::Point,
    rect: &crate::geometry::Rect,
    toward: crate::geometry::Point,
) -> crate::geometry::Point {
    let mut bp = clip_endpoint_to_rect(center, toward, rect);
    if !near_border(bp, rect, 1.0) {
        // `toward` was inside the rectangle: pick the centre of the facing
        // side instead so the endpoint still lies exactly on the border.
        let side = super::common::Side::facing(center, toward);
        bp = match side {
            super::common::Side::Right => crate::geometry::Point::new(rect.right(), center.y),
            super::common::Side::Left => crate::geometry::Point::new(rect.left(), center.y),
            super::common::Side::Bottom => crate::geometry::Point::new(center.x, rect.bottom()),
            super::common::Side::Top => crate::geometry::Point::new(center.x, rect.top()),
        };
    }
    bp
}

fn anchor_endpoints(graph: &Graph, edge: usize, base: &mut Vec<crate::geometry::Point>) {
    let Some(e) = graph.edges.get(edge) else {
        return;
    };
    if e.source == e.target || base.len() < 2 {
        return;
    }
    let (Some(s), Some(t)) = (graph.nodes.get(e.source), graph.nodes.get(e.target)) else {
        return;
    };
    if !near_border(base[0], &s.rect(), 1.0) {
        let mut toward = base[1];
        if s.rect().inflate(1.0).contains_point(toward) {
            toward = t.center;
        }
        base[0] = border_toward(s.center, &s.rect(), toward);
    }
    let last = base.len() - 1;
    if !near_border(base[last], &t.rect(), 1.0) {
        let mut toward = base[last - 1];
        if t.rect().inflate(1.0).contains_point(toward) {
            toward = s.center;
        }
        base[last] = border_toward(t.center, &t.rect(), toward);
    }
}
use super::smooth;

fn base_route(graph: &Graph, edge: usize, d: &Distances) -> Option<Vec<crate::geometry::Point>> {
    let e = graph.edges.get(edge)?;
    let mut base = if e.route.len() >= 2 {
        e.route.clone()
    } else if e.source == e.target {
        let node = graph.nodes.get(e.source)?;
        let obs = obstacles_for_edge(graph, edge, d, d.use_labels);
        orthogonal_self_loop(
            node.rect(),
            self_loop_slot(graph, edge),
            d.node_clearance,
            d.edge_clearance.max(8.0),
            &obs,
        )
    } else {
        clipped_straight_route(graph, edge)?
    };
    base = clean_route(&base);
    if base.len() < 2 {
        return None;
    }
    anchor_endpoints(graph, edge, &mut base);
    Some(base)
}

/// Smooth one existing polyline using the curve-routing options.
pub(crate) fn smooth_route(
    base: &[crate::geometry::Point],
    options: &LayoutOptions,
) -> Vec<crate::geometry::Point> {
    if base.len() < 3 {
        return base.to_vec();
    }
    let r = &options.routing;
    let smoothness = if r.smoothness.is_finite() {
        r.smoothness.clamp(0.0, 1.0)
    } else {
        0.5
    };
    let tension = if r.curve_tension.is_finite() {
        r.curve_tension.clamp(0.0, 1.0)
    } else {
        0.5
    };
    let uturn = if r.u_turn_symmetry.is_finite() {
        r.u_turn_symmetry.clamp(0.0, 1.0)
    } else {
        0.5
    };
    let organic = r.curve_connection == CurveConnectionStyle::Organic;
    let spacing = 2.5 + 5.5 * smoothness;
    let out = smooth::round_corners(base, smoothness, tension, uturn, organic, spacing);
    let cleaned = clean_route(&out);
    if cleaned.len() >= 2 && cleaned.iter().all(|p| p.is_finite()) {
        // Keep exact border endpoints.
        let mut cleaned = cleaned;
        cleaned[0] = base[0];
        if let Some(last) = cleaned.last_mut() {
            *last = *base.last().unwrap();
        }
        cleaned
    } else {
        base.to_vec()
    }
}

pub fn route_curved(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let processed = scope_edges(graph, options);
    if processed.is_empty() || graph.edges.is_empty() {
        return Ok(());
    }
    let d = Distances::from_options(options);
    let mut new_routes: Vec<(usize, Vec<crate::geometry::Point>)> = Vec::new();
    for &ei in &processed {
        let Some(base) = base_route(graph, ei, &d) else {
            continue;
        };
        let route = smooth_route(&base, options);
        if route.len() >= 2 && route.iter().all(|p| p.is_finite()) {
            new_routes.push((ei, route));
        }
    }
    for (ei, route) in new_routes {
        if let Some(edge) = graph.edges.get_mut(ei) {
            edge.route = route;
        }
    }
    place_edge_labels(graph, &processed, options);
    Ok(())
}
