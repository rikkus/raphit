//! Component arrangement.
//!
//! The algorithm arranges the connected components of a graph as rigid
//! rectangular blocks.  It never changes the geometry *inside* a component:
//! every node of a component is translated by the same delta so that the
//! component's bounding box moves as one body.  All eight [`ComponentStyle`]
//! variants are implemented:
//!
//! | style | geometry |
//! |---|---|
//! | `NoArrangement` | keep positions; with `remove_overlaps` overlapping component boxes are separated minimally |
//! | `MultipleRows` | shelf rows, target width chosen to approximate `aspect_ratio` |
//! | `SingleRow` / `SingleColumn` | one row / one column |
//! | `PackedRectangle` | shelf packing with an optimised target width |
//! | `CompactRectangle` | skyline (bottom-left) packing that fills holes; never larger than `PackedRectangle` |
//! | `PackedCircle` | greedy tangent placement of bounding circles on rings |
//! | `CompactCircle` | like `PackedCircle`, trying size-sorted orders and keeping the tightest result |
//!
//! `from_sketch` makes the ordering (or, for circles, the angular order) follow
//! the current component centres.  `grid` snaps component top-left corners to
//! multiples of `grid_spacing`; the row/shelf/skyline packers integrate the
//! grid into their footprints, while circle packing snaps and repairs.
//!
//! Edge routes are not re-routed (Components is a pure arrangement stage).
//! Routes of edges whose endpoints moved by the same translation are shifted
//! together with the nodes; routes whose endpoints received different deltas
//! (edges between components, or internal overlap repairs) are cleared so that
//! exporters fall back to straight center-to-center lines.  Edge-label
//! positions follow the same rule.

use crate::errors::LayoutResult;
use crate::geometry::{Point, Rect};
use crate::graph::{Graph, NodeId};
use crate::options::{ComponentStyle, LayoutOptions};

/// Target aspect ratio used when a caller does not specify one.
const DEFAULT_ASPECT: f64 = 1.5;

/// A rectangular component block seen by the packers.
#[derive(Clone, Debug)]
pub(crate) struct PackBlock {
    pub width: f64,
    pub height: f64,
    /// Centre of the component in the input drawing (used by `from_sketch`).
    pub orig_center: Point,
}

/// Result of a packing run.  `pos[i]` is the top-left corner of block `i`.
#[derive(Clone, Debug, Default)]
pub(crate) struct Placement {
    pub pos: Vec<Point>,
    pub width: f64,
    pub height: f64,
}

impl Placement {
    fn area(&self) -> f64 {
        self.width * self.height
    }
}

fn sanitize_spacing(spacing: f64) -> f64 {
    if spacing.is_finite() {
        spacing.max(0.0)
    } else {
        0.0
    }
}

fn sanitize_aspect(aspect: f64) -> f64 {
    if aspect.is_finite() && aspect > 0.0 {
        aspect.clamp(0.05, 40.0)
    } else {
        DEFAULT_ASPECT
    }
}

/// Spacing between component blocks.  `inter_component_spacing` is the
/// documented option; when it is left at its default (40) the older top-level
/// `component_spacing` value is honoured as a fallback so that callers using
/// either field get the expected gap.
pub(crate) fn effective_spacing(options: &LayoutOptions) -> f64 {
    let specific = options.components.inter_component_spacing;
    if specific.is_finite() && (specific - 40.0).abs() > 1e-9 {
        specific.max(0.0)
    } else {
        sanitize_spacing(options.component_spacing.max(0.0))
    }
}

/// Width/height of a block's packing footprint.  Without a grid the footprint
/// is `size + spacing`; with a grid it is rounded up to a multiple of the grid
/// spacing so that every placement coordinate stays on the grid and gaps never
/// shrink below `spacing`.
fn slot(size: f64, spacing: f64, grid: Option<f64>) -> f64 {
    match grid {
        Some(g) if g > 0.0 && g.is_finite() => ((size + spacing) / g).ceil() * g,
        _ => size + spacing,
    }
}

fn slot_w(block: &PackBlock, spacing: f64, grid: Option<f64>) -> f64 {
    slot(block.width, spacing, grid)
}

fn slot_h(block: &PackBlock, spacing: f64, grid: Option<f64>) -> f64 {
    slot(block.height, spacing, grid)
}

fn bbox_of(pos: &[Point], blocks: &[PackBlock]) -> (f64, f64) {
    let mut w = 0.0_f64;
    let mut h = 0.0_f64;
    for (i, p) in pos.iter().enumerate() {
        w = w.max(p.x + blocks[i].width);
        h = h.max(p.y + blocks[i].height);
    }
    (w.max(0.0), h.max(0.0))
}

fn normalize(pos: &mut [Point]) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    for p in pos.iter() {
        min_x = min_x.min(p.x);
        min_y = min_y.min(p.y);
    }
    if min_x.is_finite() && min_y.is_finite() && (min_x != 0.0 || min_y != 0.0) {
        for p in pos.iter_mut() {
            p.x -= min_x;
            p.y -= min_y;
        }
    }
}

fn aspect_score(width: f64, height: f64, target_aspect: f64, total_area: f64) -> f64 {
    if !width.is_finite() || !height.is_finite() || width <= 0.0 || height <= 0.0 {
        return f64::INFINITY;
    }
    let dev = ((width / height) / target_aspect).ln().abs();
    let fill = if total_area > 0.0 {
        width * height / total_area
    } else {
        1.0
    };
    dev + 0.02 * fill
}

fn total_slot_area(blocks: &[PackBlock], spacing: f64, grid: Option<f64>) -> f64 {
    blocks
        .iter()
        .map(|b| slot_w(b, spacing, grid) * slot_h(b, spacing, grid))
        .sum()
}

/// Deterministic candidate row/skyline widths for a given order.
fn candidate_widths(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    aspect: f64,
    grid: Option<f64>,
) -> Vec<f64> {
    if blocks.is_empty() {
        return Vec::new();
    }
    let max_w = blocks
        .iter()
        .map(|b| slot_w(b, spacing, grid))
        .fold(0.0_f64, f64::max);
    let total = total_slot_area(blocks, spacing, grid);
    let base = (total * sanitize_aspect(aspect)).sqrt().max(max_w);
    let mut widths = Vec::new();
    widths.push(max_w);
    let mut acc = 0.0;
    for &b in order {
        acc += slot_w(&blocks[b], spacing, grid);
        widths.push(acc);
    }
    for k in 0..=32 {
        widths.push(base * (0.45 + 0.04 * k as f64));
    }
    // A few common aspect ratios around the target.
    widths.push(base * 0.5);
    widths.push(base * 0.75);
    widths.push(base * 1.25);
    widths.push(base * 1.5);
    widths.sort_by(f64::total_cmp);
    widths.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
    widths.retain(|w| *w >= max_w - 1e-9);
    widths
}

// ---------------------------------------------------------------------------
// Shelf / row packers
// ---------------------------------------------------------------------------

/// Shelf pack with a fixed target width.  `None` puts everything in one row.
fn shelf_pack(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    grid: Option<f64>,
    target_width: Option<f64>,
) -> Placement {
    let n = blocks.len();
    let mut pos = vec![Point::ZERO; n];
    let mut x = 0.0_f64;
    let mut y = 0.0_f64;
    let mut row_h = 0.0_f64;
    let mut row_empty = true;
    for &b in order {
        let block = &blocks[b];
        if let Some(target) = target_width {
            if !row_empty && x + block.width > target + 1e-9 {
                y += slot(row_h, spacing, grid);
                x = 0.0;
                row_h = 0.0;
            }
        }
        pos[b] = Point::new(x, y);
        x += slot_w(block, spacing, grid);
        row_h = row_h.max(block.height);
        row_empty = false;
    }
    let (width, height) = bbox_of(&pos, blocks);
    Placement { pos, width, height }
}

fn shelf_best(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    aspect: f64,
    grid: Option<f64>,
) -> Placement {
    if blocks.is_empty() {
        return Placement::default();
    }
    let total = total_slot_area(blocks, spacing, grid);
    let mut best: Option<(f64, f64, Placement)> = None;
    let mut consider = |p: Placement| {
        let area = p.area();
        let score = aspect_score(p.width, p.height, aspect, total);
        let take = match &best {
            None => true,
            Some((bs, ba, _)) => {
                score < *bs - 1e-12 || ((score - *bs).abs() <= 1e-12 && area < *ba - 1e-12)
            }
        };
        if take {
            best = Some((score, area, p));
        }
    };
    for w in candidate_widths(blocks, order, spacing, aspect, grid) {
        consider(shelf_pack(blocks, order, spacing, grid, Some(w)));
    }
    consider(shelf_pack(blocks, order, spacing, grid, None));
    best.map(|(_, _, p)| p).unwrap_or_default()
}

fn single_row(blocks: &[PackBlock], order: &[usize], spacing: f64, grid: Option<f64>) -> Placement {
    let n = blocks.len();
    let mut pos = vec![Point::ZERO; n];
    let mut x = 0.0_f64;
    for &b in order {
        pos[b] = Point::new(x, 0.0);
        x += slot_w(&blocks[b], spacing, grid);
    }
    let (width, height) = bbox_of(&pos, blocks);
    Placement { pos, width, height }
}

fn single_column(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    grid: Option<f64>,
) -> Placement {
    let n = blocks.len();
    let mut pos = vec![Point::ZERO; n];
    let mut y = 0.0_f64;
    for &b in order {
        pos[b] = Point::new(0.0, y);
        y += slot_h(&blocks[b], spacing, grid);
    }
    let (width, height) = bbox_of(&pos, blocks);
    Placement { pos, width, height }
}

/// Public (crate) shelf arrangement used by the organic layout to pack its
/// disconnected components.  The caller supplies the order; the target width
/// is chosen to approximate `aspect_ratio`.
pub(crate) fn shelf_arrange(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    aspect_ratio: f64,
) -> Vec<Point> {
    if blocks.is_empty() {
        return Vec::new();
    }
    shelf_best(
        blocks,
        order,
        sanitize_spacing(spacing),
        sanitize_aspect(aspect_ratio),
        None,
    )
    .pos
}

// ---------------------------------------------------------------------------
// Skyline packer (CompactRectangle)
// ---------------------------------------------------------------------------

fn skyline_pack(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    grid: Option<f64>,
    target_width: f64,
) -> Placement {
    let n = blocks.len();
    let max_slot = blocks
        .iter()
        .map(|b| slot_w(b, spacing, grid))
        .fold(0.0_f64, f64::max);
    let target = target_width.max(max_slot).max(1e-9);
    let mut pos = vec![Point::ZERO; n];
    // Segments (x, y, width) partition [0, target] and describe the current top
    // profile of the packed area.
    let mut sky: Vec<(f64, f64, f64)> = vec![(0.0, 0.0, target)];
    for &b in order {
        let fw = slot_w(&blocks[b], spacing, grid);
        let fh = slot_h(&blocks[b], spacing, grid);
        let mut best: Option<(f64, f64)> = None;
        for seg in &sky {
            let x = seg.0;
            if x + fw > target + 1e-9 {
                continue;
            }
            let mut y = 0.0_f64;
            for s in &sky {
                if s.0 < x + fw - 1e-9 && s.0 + s.2 > x + 1e-9 {
                    y = y.max(s.1);
                }
            }
            let better = match best {
                None => true,
                Some((by, bx)) => y < by - 1e-9 || ((y - by).abs() <= 1e-9 && x < bx),
            };
            if better {
                best = Some((y, x));
            }
        }
        let (y, x) = best.unwrap_or((0.0, 0.0));
        pos[b] = Point::new(x, y);
        let ny = y + fh;
        let mut next: Vec<(f64, f64, f64)> = Vec::new();
        let mut inserted = false;
        for &(sx, sy, sw) in &sky {
            if sx + sw <= x + 1e-9 {
                next.push((sx, sy, sw));
                continue;
            }
            if sx >= x + fw - 1e-9 {
                if !inserted {
                    next.push((x, ny, fw));
                    inserted = true;
                }
                next.push((sx, sy, sw));
                continue;
            }
            if sx < x - 1e-9 {
                next.push((sx, sy, x - sx));
            }
            if !inserted {
                next.push((x, ny, fw));
                inserted = true;
            }
            let right = sx + sw;
            if right > x + fw + 1e-9 {
                next.push((x + fw, sy, right - (x + fw)));
            }
        }
        if !inserted {
            next.push((x, ny, fw));
        }
        // Merge adjacent segments with the same height to keep the skyline small.
        let mut merged: Vec<(f64, f64, f64)> = Vec::new();
        for seg in next {
            if let Some(last) = merged.last_mut() {
                if (last.1 - seg.1).abs() <= 1e-9 && (last.0 + last.2 - seg.0).abs() <= 1e-9 {
                    last.2 += seg.2;
                    continue;
                }
            }
            merged.push(seg);
        }
        sky = merged;
    }
    let (width, height) = bbox_of(&pos, blocks);
    Placement { pos, width, height }
}

fn skyline_best(
    blocks: &[PackBlock],
    order: &[usize],
    spacing: f64,
    aspect: f64,
    grid: Option<f64>,
) -> Placement {
    if blocks.is_empty() {
        return Placement::default();
    }
    let total = total_slot_area(blocks, spacing, grid);
    let mut best: Option<(f64, f64, Placement)> = None;
    for w in candidate_widths(blocks, order, spacing, aspect, grid) {
        let p = skyline_pack(blocks, order, spacing, grid, w);
        let area = p.area();
        let score = aspect_score(p.width, p.height, aspect, total);
        let take = match &best {
            None => true,
            Some((bs, ba, _)) => {
                score < *bs - 1e-12 || ((score - *bs).abs() <= 1e-12 && area < *ba - 1e-12)
            }
        };
        if take {
            best = Some((score, area, p));
        }
    }
    best.map(|(_, _, p)| p).unwrap_or_default()
}

// ---------------------------------------------------------------------------
// Circle packing
// ---------------------------------------------------------------------------

fn block_radius(block: &PackBlock) -> f64 {
    0.5 * block.width.hypot(block.height)
}

/// Greedy tangent circle packing.  The first block goes to the origin; every
/// following block is put on the ray that gives the smallest valid distance
/// from the origin while keeping all circle distances at least
/// `r_i + r_j + spacing`.  Because the bounding circle radius is half the block
/// diagonal, this guarantees that component bounding boxes are at least
/// `spacing` apart.
fn circle_pack(blocks: &[PackBlock], order: &[usize], spacing: f64) -> Placement {
    let n = blocks.len();
    let mut centers = vec![Point::ZERO; n];
    let mut placed: Vec<(usize, f64, f64, f64)> = Vec::new();
    let steps = 64usize;
    for (k, &b) in order.iter().enumerate() {
        let r = block_radius(&blocks[b]);
        if k == 0 {
            centers[b] = Point::ZERO;
            placed.push((b, 0.0, 0.0, r));
            continue;
        }
        let mut best: Option<(f64, f64, f64, f64)> = None; // (distance, angle, x, y)
        for s in 0..steps {
            let ang =
                -std::f64::consts::FRAC_PI_2 + s as f64 * std::f64::consts::TAU / steps as f64;
            let (dx, dy) = (ang.cos(), ang.sin());
            let mut dist = 0.0_f64;
            for &(_, cx, cy, rj) in &placed {
                let req = r + rj + spacing;
                let proj = cx * dx + cy * dy;
                let perp = dx * cy - dy * cx;
                if perp.abs() < req {
                    let disc = req * req - perp * perp;
                    if disc > 0.0 {
                        let t = proj + disc.sqrt();
                        if t > dist {
                            dist = t;
                        }
                    }
                }
            }
            let dist = dist.max(0.0);
            let better = match best {
                None => true,
                Some((bd, _, _, _)) => dist < bd - 1e-9,
            };
            if better {
                best = Some((dist, ang, dist * dx, dist * dy));
            }
        }
        let (_, _, cx, cy) = best.unwrap_or((0.0, 0.0, 0.0, 0.0));
        centers[b] = Point::new(cx, cy);
        placed.push((b, cx, cy, r));
    }
    let mut pos = vec![Point::ZERO; n];
    for (i, b) in blocks.iter().enumerate() {
        pos[i] = Point::new(centers[i].x - b.width * 0.5, centers[i].y - b.height * 0.5);
    }
    normalize(&mut pos);
    let (width, height) = bbox_of(&pos, blocks);
    Placement { pos, width, height }
}

fn angular_order(blocks: &[PackBlock]) -> Vec<usize> {
    let n = blocks.len();
    if n == 0 {
        return Vec::new();
    }
    let mut cx = 0.0;
    let mut cy = 0.0;
    for b in blocks {
        cx += b.orig_center.x;
        cy += b.orig_center.y;
    }
    cx /= n as f64;
    cy /= n as f64;
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        let pa = blocks[a].orig_center;
        let pb = blocks[b].orig_center;
        let aa = (pa.y - cy).atan2(pa.x - cx);
        let ab = (pb.y - cy).atan2(pb.x - cx);
        aa.total_cmp(&ab)
            .then_with(|| {
                let da = (pa.x - cx).hypot(pa.y - cy);
                let db = (pb.x - cx).hypot(pb.y - cy);
                da.total_cmp(&db)
            })
            .then(a.cmp(&b))
    });
    order
}

fn radius_order(blocks: &[PackBlock], first: Option<usize>) -> Vec<usize> {
    let n = blocks.len();
    let mut order: Vec<usize> = (0..n).filter(|&i| Some(i) != first).collect();
    order.sort_by(|&a, &b| {
        block_radius(&blocks[b])
            .total_cmp(&block_radius(&blocks[a]))
            .then_with(|| {
                (blocks[b].width * blocks[b].height)
                    .total_cmp(&(blocks[a].width * blocks[a].height))
            })
            .then(a.cmp(&b))
    });
    if let Some(f) = first {
        order.insert(0, f);
    }
    order
}

fn circle_arrange(
    blocks: &[PackBlock],
    spacing: f64,
    from_sketch: bool,
    compact: bool,
    grid: Option<f64>,
) -> Placement {
    let n = blocks.len();
    let mut orders: Vec<Vec<usize>> = Vec::new();
    if from_sketch {
        orders.push(angular_order(blocks));
    } else {
        let by_radius = radius_order(blocks, None);
        orders.push(by_radius.clone());
        if compact {
            // Tighter candidates: input order, size variants, and every block as
            // the centre circle followed by the remaining blocks largest-first.
            orders.push((0..n).collect());
            let mut by_area: Vec<usize> = (0..n).collect();
            by_area.sort_by(|&a, &b| {
                (blocks[b].width * blocks[b].height)
                    .total_cmp(&(blocks[a].width * blocks[a].height))
                    .then(a.cmp(&b))
            });
            orders.push(by_area);
            let mut by_height: Vec<usize> = (0..n).collect();
            by_height.sort_by(|&a, &b| {
                blocks[b]
                    .height
                    .total_cmp(&blocks[a].height)
                    .then(a.cmp(&b))
            });
            orders.push(by_height);
            let mut by_width: Vec<usize> = (0..n).collect();
            by_width.sort_by(|&a, &b| blocks[b].width.total_cmp(&blocks[a].width).then(a.cmp(&b)));
            orders.push(by_width);
            for first in 0..n {
                orders.push(radius_order(blocks, Some(first)));
            }
        }
    }
    let mut best: Option<Placement> = None;
    for order in &orders {
        let p = circle_pack(blocks, order, spacing);
        let take = match &best {
            None => true,
            Some(b) => p.area() < b.area() - 1e-9,
        };
        if take {
            best = Some(p);
        }
    }
    let mut placement = best.unwrap_or_default();
    if let Some(g) = grid {
        placement = snap_and_repair_grid(blocks, &placement, spacing, g);
    }
    placement
}

// ---------------------------------------------------------------------------
// Grid snapping and deterministic separation
// ---------------------------------------------------------------------------

/// Sweep that moves blocks only to the right (in `x`) by whole grid steps until
/// every pair is at least `spacing` apart.  The input x coordinates must
/// already be multiples of `g`; the output stays on that grid and is guaranteed
/// overlap-free with the requested gap (or as close as the grid permits).
fn grid_sweep_rects(rects: &mut [Rect], spacing: f64, g: f64) {
    let n = rects.len();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        rects[a]
            .x
            .total_cmp(&rects[b].x)
            .then_with(|| rects[a].y.total_cmp(&rects[b].y))
            .then(a.cmp(&b))
    });
    for k in 0..n {
        let i = order[k];
        loop {
            let mut moved = false;
            for &j in &order[..k] {
                let rx = (rects[i].width + rects[j].width) * 0.5 + spacing;
                let ry = (rects[i].height + rects[j].height) * 0.5 + spacing;
                let dx = (rects[i].center().x - rects[j].center().x).abs();
                let dy = (rects[i].center().y - rects[j].center().y).abs();
                if dx < rx - 1e-9 && dy < ry - 1e-9 {
                    let target = rects[j].x + rects[j].width + spacing;
                    let q = (target / g).ceil() * g;
                    if q > rects[i].x {
                        rects[i].x = q;
                    } else {
                        rects[i].x += g;
                    }
                    moved = true;
                    break;
                }
            }
            if !moved {
                break;
            }
        }
    }
}

fn snap_and_repair_grid(
    blocks: &[PackBlock],
    placement: &Placement,
    spacing: f64,
    g: f64,
) -> Placement {
    let n = blocks.len();
    let mut rects: Vec<Rect> = (0..n)
        .map(|i| {
            Rect::new(
                placement.pos[i].x,
                placement.pos[i].y,
                blocks[i].width,
                blocks[i].height,
            )
        })
        .collect();
    for r in &mut rects {
        r.x = (r.x / g).round() * g;
        r.y = (r.y / g).round() * g;
    }
    grid_sweep_rects(&mut rects, spacing, g);
    let pos: Vec<Point> = rects.iter().map(|r| Point::new(r.x, r.y)).collect();
    let (width, height) = bbox_of(&pos, blocks);
    Placement { pos, width, height }
}

fn has_overlapping_pair(rects: &[Rect]) -> bool {
    for i in 0..rects.len() {
        for j in (i + 1)..rects.len() {
            if rects[i].overlaps(&rects[j]) {
                return true;
            }
        }
    }
    false
}

/// One-sided sweep fallback: every pair ends separated either along x or y by
/// at least `gap`.
fn sweep_separate_rects(rects: &mut [Rect], gap: f64) {
    let n = rects.len();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        rects[a]
            .x
            .total_cmp(&rects[b].x)
            .then_with(|| rects[a].y.total_cmp(&rects[b].y))
            .then(a.cmp(&b))
    });
    for k in 0..n {
        let i = order[k];
        loop {
            let mut moved = false;
            for &j in &order[..k] {
                let rx = (rects[i].width + rects[j].width) * 0.5 + gap;
                let ry = (rects[i].height + rects[j].height) * 0.5 + gap;
                let dx = (rects[i].center().x - rects[j].center().x).abs();
                let dy = (rects[i].center().y - rects[j].center().y).abs();
                if dx < rx - 1e-9 && dy < ry - 1e-9 {
                    let target = rects[j].x + rects[j].width + gap + 1e-3;
                    if target > rects[i].x {
                        rects[i].x = target;
                    } else {
                        rects[i].x += 1e-3;
                    }
                    moved = true;
                    break;
                }
            }
            if !moved {
                break;
            }
        }
    }
}

/// Iterative pairwise minimum-translation separation with a guaranteed sweep
/// fallback.  Both rectangles move by half of the overlap (so the relative
/// layout is preserved as much as possible).  Only used for small sets of
/// rectangles (components or nodes inside one component).
fn separate_rects(rects: &mut [Rect], gap: f64) {
    let n = rects.len();
    if n < 2 {
        return;
    }
    let gap = sanitize_spacing(gap);
    let mut converged = false;
    for _pass in 0..400 {
        let mut any = false;
        for i in 0..n {
            for j in (i + 1)..n {
                let dx = rects[j].center().x - rects[i].center().x;
                let dy = rects[j].center().y - rects[i].center().y;
                let rx = (rects[i].width + rects[j].width) * 0.5 + gap;
                let ry = (rects[i].height + rects[j].height) * 0.5 + gap;
                if dx.abs() < rx - 1e-9 && dy.abs() < ry - 1e-9 {
                    any = true;
                    let ox = rx - dx.abs();
                    let oy = ry - dy.abs();
                    if ox <= oy {
                        let sign = if dx >= 0.0 { -1.0 } else { 1.0 };
                        let amount = (ox + 0.02) * 0.5;
                        rects[i].x += sign * amount;
                        rects[j].x -= sign * amount;
                    } else {
                        let sign = if dy >= 0.0 { -1.0 } else { 1.0 };
                        let amount = (oy + 0.02) * 0.5;
                        rects[i].y += sign * amount;
                        rects[j].y -= sign * amount;
                    }
                }
            }
        }
        if !any {
            converged = true;
            break;
        }
    }
    if !converged {
        sweep_separate_rects(rects, gap);
    }
}

// ---------------------------------------------------------------------------
// Ordering
// ---------------------------------------------------------------------------

fn area_of(block: &PackBlock) -> f64 {
    block.width * block.height
}

fn order_for_style(blocks: &[PackBlock], style: ComponentStyle, from_sketch: bool) -> Vec<usize> {
    let n = blocks.len();
    let mut order: Vec<usize> = (0..n).collect();
    let by_x = |a: &usize, b: &usize| {
        blocks[*a]
            .orig_center
            .x
            .total_cmp(&blocks[*b].orig_center.x)
            .then_with(|| {
                blocks[*a]
                    .orig_center
                    .y
                    .total_cmp(&blocks[*b].orig_center.y)
            })
            .then(a.cmp(b))
    };
    let by_y = |a: &usize, b: &usize| {
        blocks[*a]
            .orig_center
            .y
            .total_cmp(&blocks[*b].orig_center.y)
            .then_with(|| {
                blocks[*a]
                    .orig_center
                    .x
                    .total_cmp(&blocks[*b].orig_center.x)
            })
            .then(a.cmp(b))
    };
    match style {
        ComponentStyle::NoArrangement => {}
        ComponentStyle::MultipleRows => {
            if from_sketch {
                order.sort_by(by_y);
            } else {
                order.sort_by(|&a, &b| {
                    blocks[b]
                        .height
                        .total_cmp(&blocks[a].height)
                        .then_with(|| area_of(&blocks[b]).total_cmp(&area_of(&blocks[a])))
                        .then(a.cmp(&b))
                });
            }
        }
        ComponentStyle::SingleRow => {
            if from_sketch {
                order.sort_by(by_x);
            }
        }
        ComponentStyle::SingleColumn => {
            if from_sketch {
                order.sort_by(by_y);
            }
        }
        ComponentStyle::PackedRectangle => {
            if from_sketch {
                order.sort_by(by_y);
            } else {
                order.sort_by(|&a, &b| {
                    area_of(&blocks[b])
                        .total_cmp(&area_of(&blocks[a]))
                        .then_with(|| blocks[b].height.total_cmp(&blocks[a].height))
                        .then(a.cmp(&b))
                });
            }
        }
        ComponentStyle::CompactRectangle => {
            if from_sketch {
                order.sort_by(by_y);
            } else {
                order.sort_by(|&a, &b| {
                    blocks[b]
                        .height
                        .total_cmp(&blocks[a].height)
                        .then_with(|| area_of(&blocks[b]).total_cmp(&area_of(&blocks[a])))
                        .then(a.cmp(&b))
                });
            }
        }
        ComponentStyle::PackedCircle | ComponentStyle::CompactCircle => {
            if from_sketch {
                order = angular_order(blocks);
            }
        }
    }
    order
}

fn arrange_style(
    blocks: &[PackBlock],
    style: ComponentStyle,
    spacing: f64,
    aspect: f64,
    from_sketch: bool,
    grid: Option<f64>,
) -> Placement {
    let order = order_for_style(blocks, style, from_sketch);
    match style {
        ComponentStyle::NoArrangement => Placement::default(),
        ComponentStyle::MultipleRows | ComponentStyle::PackedRectangle => {
            shelf_best(blocks, &order, spacing, aspect, grid)
        }
        ComponentStyle::SingleRow => single_row(blocks, &order, spacing, grid),
        ComponentStyle::SingleColumn => single_column(blocks, &order, spacing, grid),
        ComponentStyle::CompactRectangle => {
            let shelf = shelf_best(blocks, &order, spacing, aspect, grid);
            let sky = skyline_best(blocks, &order, spacing, aspect, grid);
            if sky.area() < shelf.area() - 1e-6 {
                sky
            } else {
                shelf
            }
        }
        ComponentStyle::PackedCircle => circle_arrange(blocks, spacing, from_sketch, false, grid),
        ComponentStyle::CompactCircle => circle_arrange(blocks, spacing, from_sketch, true, grid),
    }
}

// ---------------------------------------------------------------------------
// Layout entry point
// ---------------------------------------------------------------------------

fn mean_center(centers: &[Point], nodes: &[NodeId]) -> Point {
    if nodes.is_empty() {
        return Point::ZERO;
    }
    let mut x = 0.0;
    let mut y = 0.0;
    for &n in nodes {
        if let Some(p) = centers.get(n) {
            x += p.x;
            y += p.y;
        }
    }
    Point::new(x / nodes.len() as f64, y / nodes.len() as f64)
}

/// Apply the Components layout to `graph`.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let copts = &options.components;
    let style = copts.style;
    let spacing = effective_spacing(options);
    let aspect = sanitize_aspect(copts.aspect_ratio);
    let grid = if copts.grid && copts.grid_spacing.is_finite() && copts.grid_spacing > 0.0 {
        Some(copts.grid_spacing)
    } else {
        None
    };
    let old_centers: Vec<Point> = graph.nodes.iter().map(|node| node.center).collect();

    // With `remove_overlaps` enabled we also clear node-level overlaps inside a
    // component before treating the component as a rigid body.  This is a
    // no-op for well-formed input, so relative offsets are preserved exactly
    // whenever the input has no overlapping nodes.
    if copts.remove_overlaps {
        let initial = graph.connected_components();
        for comp in &initial {
            if comp.len() < 2 {
                continue;
            }
            let mut rects: Vec<Rect> = comp.iter().map(|&i| graph.nodes[i].rect()).collect();
            if has_overlapping_pair(&rects) {
                separate_rects(&mut rects, 0.5);
                for (k, &node) in comp.iter().enumerate() {
                    graph.nodes[node].center = rects[k].center();
                }
            }
        }
    }

    let comps = graph.connected_components();
    let m = comps.len();
    let rects: Vec<Rect> = comps.iter().map(|comp| graph.bounds_of(comp)).collect();
    let orig_centers: Vec<Point> = comps
        .iter()
        .map(|comp| mean_center(&old_centers, comp))
        .collect();
    let blocks: Vec<PackBlock> = (0..m)
        .map(|i| PackBlock {
            width: rects[i].width.max(0.0),
            height: rects[i].height.max(0.0),
            orig_center: orig_centers[i],
        })
        .collect();

    let target: Vec<Point> = match style {
        ComponentStyle::NoArrangement => {
            if !copts.remove_overlaps {
                // Nothing to do: preserve positions and routes bit-for-bit.
                return Ok(());
            }
            let mut rs = rects.clone();
            if m > 1 {
                separate_rects(&mut rs, spacing);
                if let Some(g) = grid {
                    for r in &mut rs {
                        r.x = (r.x / g).round() * g;
                        r.y = (r.y / g).round() * g;
                    }
                    grid_sweep_rects(&mut rs, spacing, g);
                }
            }
            rs.iter().map(|r| Point::new(r.x, r.y)).collect()
        }
        _ if m <= 1 => rects.iter().map(|r| Point::new(r.x, r.y)).collect(),
        _ => {
            let placement = arrange_style(&blocks, style, spacing, aspect, copts.from_sketch, grid);
            if placement.pos.len() == m {
                placement.pos
            } else {
                rects.iter().map(|r| Point::new(r.x, r.y)).collect()
            }
        }
    };

    // Translate every component as a rigid body.
    for (ci, comp) in comps.iter().enumerate() {
        let delta = Point::new(target[ci].x - rects[ci].x, target[ci].y - rects[ci].y);
        if delta.x != 0.0 || delta.y != 0.0 {
            for &node in comp {
                graph.nodes[node].center += delta;
            }
        }
    }

    // Keep edge geometry consistent with the new node positions.
    let deltas: Vec<Point> = (0..n)
        .map(|i| graph.nodes[i].center - old_centers[i])
        .collect();
    for e in &mut graph.edges {
        let ds = deltas.get(e.source).copied().unwrap_or(Point::ZERO);
        let dt = deltas.get(e.target).copied().unwrap_or(Point::ZERO);
        if ds.is_approx(dt, 1e-9) {
            if ds.x != 0.0 || ds.y != 0.0 {
                for p in &mut e.route {
                    *p += ds;
                }
                for label in &mut e.labels {
                    if let Some(p) = &mut label.position {
                        *p += ds;
                    }
                }
            }
        } else {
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

    fn blocks(sizes: &[(f64, f64)]) -> Vec<PackBlock> {
        sizes
            .iter()
            .map(|&(w, h)| PackBlock {
                width: w,
                height: h,
                orig_center: Point::ZERO,
            })
            .collect()
    }

    fn assert_box_gaps(pos: &[Point], blocks: &[PackBlock], spacing: f64) {
        let rects: Vec<Rect> = pos
            .iter()
            .zip(blocks.iter())
            .map(|(p, b)| Rect::new(p.x, p.y, b.width, b.height))
            .collect();
        for i in 0..rects.len() {
            for j in (i + 1)..rects.len() {
                let gap = rects[i].gap_to(&rects[j]);
                assert!(
                    gap >= spacing - 1e-6,
                    "blocks {i} and {j} gap {gap} < {spacing}"
                );
            }
        }
    }

    #[test]
    fn shelf_skyline_and_circles_respect_spacing_and_compactness() {
        let bl = blocks(&[
            (180.0, 40.0),
            (280.0, 40.0),
            (70.0, 50.0),
            (160.0, 140.0),
            (220.0, 50.0),
            (50.0, 50.0),
        ]);
        let order: Vec<usize> = (0..bl.len()).collect();
        let spacing = 25.0;

        let shelf = shelf_arrange(&bl, &order, spacing, 1.5);
        assert_box_gaps(&shelf, &bl, spacing);
        let sky = skyline_best(&bl, &order, spacing, 1.5, None);
        assert_box_gaps(&sky.pos, &bl, spacing);
        assert!(
            sky.area() < shelf_bbox_area(&shelf, &bl),
            "skyline should fill holes"
        );

        let packed = circle_arrange(&bl, spacing, false, false, None);
        let compact = circle_arrange(&bl, spacing, false, true, None);
        assert_box_gaps(&packed.pos, &bl, spacing);
        assert_box_gaps(&compact.pos, &bl, spacing);
        assert!(
            compact.area() <= packed.area() + 1e-6,
            "compact circle should not be larger"
        );

        // From-sketch circles keep the angular order around the original centre.
        let mut angle_blocks = bl.clone();
        for (i, b) in angle_blocks.iter_mut().enumerate() {
            b.orig_center = Point::from_polar(100.0, i as f64 * std::f64::consts::TAU / 6.0);
        }
        let sketch = circle_arrange(&angle_blocks, spacing, true, true, None);
        assert_box_gaps(&sketch.pos, &angle_blocks, spacing);
    }

    fn shelf_bbox_area(pos: &[Point], blocks: &[PackBlock]) -> f64 {
        let (w, h) = bbox_of(pos, blocks);
        w * h
    }

    #[test]
    fn grid_sweep_keeps_grid_alignment_and_gaps() {
        let g = 20.0;
        let spacing = 40.0;
        let mut rects = vec![
            Rect::new(0.0, 0.0, 83.0, 47.0),
            Rect::new(20.0, 0.0, 83.0, 47.0),
            Rect::new(0.0, 20.0, 90.0, 33.0),
            Rect::new(40.0, 40.0, 70.0, 80.0),
        ];
        for r in &mut rects {
            r.x = (r.x / g).round() * g;
            r.y = (r.y / g).round() * g;
        }
        grid_sweep_rects(&mut rects, spacing, g);
        for r in &rects {
            assert_eq!(r.x % g, 0.0);
            assert_eq!(r.y % g, 0.0);
        }
        for i in 0..rects.len() {
            for j in (i + 1)..rects.len() {
                let gap = rects[i].gap_to(&rects[j]);
                assert!(gap >= spacing - 1e-6, "gap {gap} < {spacing}");
            }
        }
    }
}
