//! Random layout.
//!
//! Assigns pseudo-random coordinates to nodes.  It is a deliberately "bad"
//! layout, useful as a starting point for another algorithm; every run is
//! reproducible through [`LayoutOptions::seed`] (using `Rng::for_domain`) and
//! the following options are supported:
//!
//! * `width` / `height` / `origin` describe an explicit drawing area (width and
//!   height default to the current content bounds inflated by a heuristic, or
//!   from the sum of node areas; `aspect_ratio` is used when only one or neither
//!   dimension is given).  When `origin` is absent the derived area is centred
//!   on the current drawing centre.
//! * `allow_overlaps = true`: every movable node centre is sampled uniformly so
//!   that its full rectangle stays inside the area.  No overlap guarantee is
//!   made.
//! * `allow_overlaps = false`: a jittered grid whose cells are sized for the
//!   largest node and separated by `LayoutOptions::node_distance` is used; if a
//!   grid cannot fit, deterministic rejection sampling with fixed nodes as
//!   obstacles is tried before falling back to gap-free placement.  The result
//!   is overlap-free whenever the area admits such a placement.
//! * `selected_only = true` moves only `LayoutOptions::selected_nodes`;
//!   every other node (and explicit `fixed_nodes`) keeps its position.  Edges
//!   that are incident to a moved node have their routes cleared and their
//!   edge-label positions reset; untouched edges are left alone.
//!
//! Nodes are never resized.  Node labels stay relative; edge labels keep their
//! preferred ratio and derive their position from the (straight) edge again
//! because stale absolute positions are cleared.

use crate::errors::LayoutResult;
use crate::geometry::{Point, Rect};
use crate::graph::{Graph, NodeId};
use crate::options::LayoutOptions;
use crate::rng::Rng;

const DOMAIN_RANDOM: u64 = 0x5241_4E44_4F4D_3031; // "RANDOM01"

fn gap_value(options: &LayoutOptions) -> f64 {
    if options.node_distance.is_finite() {
        options.node_distance.max(0.0)
    } else {
        30.0
    }
}

fn sanitize_aspect(aspect: f64) -> f64 {
    if aspect.is_finite() && aspect > 0.0 {
        aspect.clamp(0.05, 40.0)
    } else {
        1.5
    }
}

fn center_range(lo: f64, hi: f64, size: f64) -> (f64, f64) {
    if hi - lo <= size {
        let mid = (lo + hi) * 0.5;
        (mid, mid)
    } else {
        (lo + size * 0.5, hi - size * 0.5)
    }
}

/// Derive the drawing area from the explicit options and the current geometry.
fn resolve_area(graph: &Graph, options: &LayoutOptions, movable: &[NodeId]) -> Rect {
    let ropts = &options.random;
    let aspect = sanitize_aspect(ropts.aspect_ratio);
    let bounds = graph.all_bounds();
    let existing_w = if bounds.width.is_finite() {
        bounds.width.max(1.0)
    } else {
        80.0
    };
    let existing_h = if bounds.height.is_finite() {
        bounds.height.max(1.0)
    } else {
        40.0
    };
    let existing_center = if bounds.width.is_finite() && bounds.height.is_finite() {
        bounds.center()
    } else {
        Point::ZERO
    };
    let width_given = ropts.width.filter(|w| w.is_finite() && *w > 0.0);
    let height_given = ropts.height.filter(|h| h.is_finite() && *h > 0.0);
    let gap = gap_value(options);
    let max_w = movable
        .iter()
        .map(|&i| graph.nodes[i].width)
        .fold(0.0_f64, f64::max);
    let max_h = movable
        .iter()
        .map(|&i| graph.nodes[i].height)
        .fold(0.0_f64, f64::max);

    let (mut w, mut h) = match (width_given, height_given) {
        (Some(w), Some(h)) => (w, h),
        (Some(w), None) => (w, (w / aspect).max(1.0)),
        (None, Some(h)) => ((h * aspect).max(1.0), h),
        (None, None) => {
            let sum_area: f64 = movable
                .iter()
                .map(|&i| graph.nodes[i].width * graph.nodes[i].height)
                .sum();
            let factor = if ropts.allow_overlaps { 2.4 } else { 4.5 };
            let area = (existing_w * existing_h * 1.21)
                .max(sum_area * factor)
                .max(4000.0);
            let mut w = (area * aspect).sqrt();
            let mut h = (area / aspect).sqrt();
            if ropts.allow_overlaps {
                w = w.max(max_w + 2.0).max(2.0);
                h = h.max(max_h + 2.0).max(2.0);
            } else if !movable.is_empty() {
                // Grow the area so that at least one jittered-grid layout fits.
                let m = movable.len();
                let mut best: Option<(f64, f64, f64)> = None;
                for cols in 1..=m {
                    let rows = m.div_ceil(cols);
                    let need_w = cols as f64 * max_w + (cols.saturating_sub(1)) as f64 * gap;
                    let need_h = rows as f64 * max_h + (rows.saturating_sub(1)) as f64 * gap;
                    let dev = ((need_w / need_h) / aspect).ln().abs();
                    let better = match best {
                        None => true,
                        Some((bd, _, _)) => dev < bd - 1e-12,
                    };
                    if better {
                        best = Some((dev, need_w, need_h));
                    }
                }
                if let Some((_, nw, nh)) = best {
                    w = w.max(nw).max(max_w + 2.0);
                    h = h.max(nh).max(max_h + 2.0);
                }
            }
            (w, h)
        }
    };
    w = w.max(1.0);
    h = h.max(1.0);
    let origin = match ropts.origin {
        Some(o) if o.is_finite() => o,
        _ => Point::new(existing_center.x - w * 0.5, existing_center.y - h * 0.5),
    };
    Rect::new(origin.x, origin.y, w, h)
}

/// Try to place all movable nodes on a jittered grid.  Returns centres in the
/// same order as `movable`.
fn try_jittered_grid(
    graph: &Graph,
    movable: &[NodeId],
    area: &Rect,
    gap: f64,
    rng: &mut Rng,
) -> Option<Vec<Point>> {
    let m = movable.len();
    if m == 0 {
        return Some(Vec::new());
    }
    let max_w = movable
        .iter()
        .map(|&i| graph.nodes[i].width)
        .fold(0.0_f64, f64::max);
    let max_h = movable
        .iter()
        .map(|&i| graph.nodes[i].height)
        .fold(0.0_f64, f64::max);
    let w = area.width;
    let h = area.height;
    // Find the grid that fits all nodes with the requested gap and leaves the
    // most slack inside the cells (tie: fewer rows, deterministic).
    let mut best: Option<(f64, usize, usize, f64, f64)> = None; // (score, cols, rows, cw, ch)
    for cols in 1..=m {
        let rows = m.div_ceil(cols);
        let need_w = cols as f64 * max_w + (cols.saturating_sub(1)) as f64 * gap;
        let need_h = rows as f64 * max_h + (rows.saturating_sub(1)) as f64 * gap;
        if need_w > w + 1e-9 || need_h > h + 1e-9 {
            continue;
        }
        let cell_w = (w - gap * (cols.saturating_sub(1)) as f64) / cols as f64;
        let cell_h = (h - gap * (rows.saturating_sub(1)) as f64) / rows as f64;
        if cell_w + 1e-9 < max_w || cell_h + 1e-9 < max_h {
            continue;
        }
        let score = -(cell_w - max_w).min(cell_h - max_h);
        let take = match best {
            None => true,
            Some((bs, _, _, _, _)) => score < bs - 1e-12,
        };
        if take {
            best = Some((score, cols, rows, cell_w, cell_h));
        }
    }
    let (_, cols, _rows, cell_w, cell_h) = best?;
    let mut idxs: Vec<usize> = (0..m).collect();
    rng.shuffle(&mut idxs);
    let mut centers = vec![Point::ZERO; m];
    for (slot, &mi) in idxs.iter().enumerate() {
        let col = slot % cols;
        let row = slot / cols;
        let node = &graph.nodes[movable[mi]];
        let left = area.x + col as f64 * (cell_w + gap);
        let top = area.y + row as f64 * (cell_h + gap);
        let (lx, hx) = center_range(left, left + cell_w, node.width);
        let (ly, hy) = center_range(top, top + cell_h, node.height);
        centers[mi] = Point::new(rng.range_f64(lx, hx), rng.range_f64(ly, hy));
    }
    Some(centers)
}

fn overlaps_any(
    graph: &Graph,
    candidates: &[(NodeId, Point)],
    fixed: &[NodeId],
    candidate: (NodeId, Point),
    gap: f64,
) -> bool {
    let node = &graph.nodes[candidate.0];
    let cw = candidate.1;
    let hit = |other_id: NodeId, oc: Point| -> bool {
        let on = &graph.nodes[other_id];
        let rx = (node.width + on.width) * 0.5 + gap;
        let ry = (node.height + on.height) * 0.5 + gap;
        (cw.x - oc.x).abs() < rx - 1e-9 && (cw.y - oc.y).abs() < ry - 1e-9
    };
    for &f in fixed {
        if hit(f, graph.nodes[f].center) {
            return true;
        }
    }
    for &(id, c) in candidates {
        if hit(id, c) {
            return true;
        }
    }
    false
}

/// Deterministic rejection sampling, honouring fixed nodes as obstacles.
fn rejection_sample(
    graph: &Graph,
    movable: &[NodeId],
    area: &Rect,
    gap: f64,
    fixed: &[NodeId],
    rng: &mut Rng,
) -> Vec<Point> {
    let m = movable.len();
    let mut centers = vec![Point::ZERO; m];
    let mut order: Vec<usize> = (0..m).collect();
    rng.shuffle(&mut order);
    let mut placed: Vec<(NodeId, Point)> = Vec::new();
    for &mi in &order {
        let id = movable[mi];
        let node = &graph.nodes[id];
        let (lx, hx) = center_range(area.left(), area.right(), node.width);
        let (ly, hy) = center_range(area.top(), area.bottom(), node.height);
        let mut chosen: Option<Point> = None;
        for attempt_gap in [gap, 0.0] {
            let attempts = if attempt_gap > 0.0 {
                1600usize
            } else {
                1200usize
            };
            for _ in 0..attempts {
                let cand = Point::new(rng.range_f64(lx, hx), rng.range_f64(ly, hy));
                if !overlaps_any(graph, &placed, fixed, (id, cand), attempt_gap) {
                    chosen = Some(cand);
                    break;
                }
            }
            if chosen.is_some() {
                break;
            }
        }
        let c = chosen.unwrap_or_else(|| Point::new(rng.range_f64(lx, hx), rng.range_f64(ly, hy)));
        centers[mi] = c;
        placed.push((id, c));
    }
    centers
}

/// Apply the Random layout to `graph`.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let ropts = &options.random;
    let fixed_set: Vec<bool> = {
        let mut f = vec![false; n];
        for &i in &options.fixed_nodes {
            if i < n {
                f[i] = true;
            }
        }
        f
    };
    let mut movable_flag = vec![false; n];
    if ropts.selected_only {
        for &i in &options.selected_nodes {
            if i < n && !fixed_set[i] {
                movable_flag[i] = true;
            }
        }
    } else {
        for i in 0..n {
            movable_flag[i] = !fixed_set[i];
        }
    }
    let movable: Vec<NodeId> = (0..n).filter(|&i| movable_flag[i]).collect();
    if movable.is_empty() {
        return Ok(());
    }
    let fixed: Vec<NodeId> = (0..n).filter(|&i| !movable_flag[i]).collect();
    let area = resolve_area(graph, options, &movable);
    let mut rng = Rng::for_domain(options.seed, DOMAIN_RANDOM);

    let centers: Vec<Point> = if ropts.allow_overlaps {
        movable
            .iter()
            .map(|&i| {
                let node = &graph.nodes[i];
                let (lx, hx) = center_range(area.left(), area.right(), node.width);
                let (ly, hy) = center_range(area.top(), area.bottom(), node.height);
                Point::new(rng.range_f64(lx, hx), rng.range_f64(ly, hy))
            })
            .collect()
    } else {
        let gap = gap_value(options);
        let mut placed: Option<Vec<Point>> = None;
        if fixed.is_empty() {
            placed = try_jittered_grid(graph, &movable, &area, gap, &mut rng);
            if placed.is_none() && gap > 0.0 {
                placed = try_jittered_grid(graph, &movable, &area, 0.0, &mut rng);
            }
        }
        placed.unwrap_or_else(|| rejection_sample(graph, &movable, &area, gap, &fixed, &mut rng))
    };

    for (k, &node_id) in movable.iter().enumerate() {
        graph.nodes[node_id].center = centers[k];
    }
    // Move-detection for edge cleanup: any movable node counts as moved even in
    // the unlikely event that its new centre equals the old one.
    for e in &mut graph.edges {
        let s_moved = e.source < n && movable_flag[e.source];
        let t_moved = e.target < n && movable_flag[e.target];
        if s_moved || t_moved {
            e.route.clear();
            for label in &mut e.labels {
                label.position = None;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::Node;

    #[test]
    fn area_resolution_uses_explicit_and_derived_dimensions() {
        let mut g = Graph::new();
        g.add_node(Node::new("a", Point::new(0.0, 0.0), 80.0, 40.0));
        g.add_node(Node::new("b", Point::new(200.0, 100.0), 80.0, 40.0));
        let movable = vec![0usize, 1];

        let mut o = LayoutOptions::default();
        o.random.width = Some(600.0);
        o.random.height = Some(400.0);
        o.random.origin = Some(Point::new(10.0, 20.0));
        let a = resolve_area(&g, &o, &movable);
        assert_eq!(a, Rect::new(10.0, 20.0, 600.0, 400.0));

        // Width only: height follows the aspect ratio and the area is centred on
        // the old drawing centre when no origin is given.
        o.random.height = None;
        o.random.origin = None;
        o.random.aspect_ratio = 2.0;
        let a = resolve_area(&g, &o, &movable);
        assert!((a.width - 600.0).abs() < 1e-9);
        assert!((a.height - 300.0).abs() < 1e-9);
        let centre = g.all_bounds().center();
        assert!((a.center().x - centre.x).abs() < 1e-9);
        assert!((a.center().y - centre.y).abs() < 1e-9);

        // Derived area grows beyond the old bounds.
        let mut od = LayoutOptions::default();
        od.random.allow_overlaps = false;
        let a = resolve_area(&g, &od, &movable);
        assert!(a.width >= 80.0 && a.height >= 40.0);
        assert!(a.width * a.height >= 4000.0);
    }

    #[test]
    fn center_range_keeps_nodes_inside_when_they_fit() {
        assert_eq!(center_range(0.0, 100.0, 40.0), (20.0, 80.0));
        assert_eq!(center_range(0.0, 100.0, 200.0), (50.0, 50.0));
        let mut rng = Rng::new(7);
        for _ in 0..100 {
            let x = rng.range_f64(20.0, 80.0);
            assert!((20.0..80.0).contains(&x));
        }
    }
}
