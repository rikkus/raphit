//! Compact Disk layout.
//!
//! The nodes are packed into a disk of (near-)minimal radius.  Edges play a
//! minor role: this layout performs no edge routing, so after the packing it
//! only installs clipped straight routes; exporters never draw stale routes,
//! but the routes are not obstacle-avoiding.
//!
//! # Algorithm
//!
//! 1. Every rectangle is represented by an axis-aligned *inflated* box of
//!    size `(w + gap, h + gap)`.  Two such boxes do not overlap iff the
//!    border-to-border distance of the original rectangles is at least
//!    `gap` (either the x or the y gap is sufficient for axis-aligned
//!    rectangles).
//! 2. **Seed.**  For a normal run the nodes are sorted by decreasing
//!    circumscribed radius and placed greedily on an expanding
//!    golden-angle spiral: each node takes the first position (smallest
//!    ring, then first free angle) at which its inflated box is disjoint
//!    from all previously placed boxes.  Large nodes therefore end up near
//!    the centre.  If `from_sketch` is enabled the nodes are instead put on
//!    a ring in the angular order of the drawing (a *ring seed*), which
//!    keeps the cyclic order and the rotation of the sketch.
//! 3. **Radial contraction.**  For spiral seeds a deterministic local search
//!    repeatedly moves each node towards the centre along its own radial
//!    line as far as all inflated-box constraints allow (an analytic
//!    ray/slab intersection gives the exact maximal step).  Every
//!    intermediate position is overlap-free, and the pass is repeated until
//!    no node can move or `max_iterations` passes have been made.  The
//!    contraction decreases the enclosing radius; the ring seed is not
//!    contracted so that the sketch order is preserved exactly.
//! 4. **Node types.**  With `options.node_types != None`, nodes of the same
//!    type are packed as a cluster first; the clusters (bounding discs) are
//!    then packed with the same machinery and their contents are translated
//!    to the cluster centre.  This makes equal-type nodes visibly adjacent
//!    while still being overlap-free.
//! 5. The packed drawing is centred on its bounding-box centre and the
//!    bounding-box centre is used as the disk centre: every node corner is
//!    at most `R` away from it, where `R` is the maximum corner distance.
//!    The drawing is then shifted so that `margin + padding` is kept between
//!    the outermost node border and the implied disk boundary at `margin`.
//!
//! All decisions use index order (and a seed-derived start angle), never
//! hash-map iteration order, so the result is deterministic for a fixed
//! option set.

use crate::errors::LayoutResult;
use crate::geometry::Point;
use crate::graph::{point_at_fraction, Graph};
use crate::options::{LayoutOptions, NodeTypePolicy};
use crate::rng::Rng;

const TAU: f64 = std::f64::consts::TAU;
const GOLDEN_ANGLE: f64 = 2.399_963_229_728_653;
/// Domain separator for the compact-disk start-angle jitter.
const PACK_DOMAIN: u64 = 0x4344_4953_4B;

/// How the initial placement is seeded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PackMode {
    /// Size-aware greedy golden-angle spiral + disk-row candidates followed by
    /// radial contraction and shrink-and-repair compaction.
    Spiral,
    /// Spiral seed only (no disk-row candidate): the "organic" disk style.
    Organic,
    /// Ring in the order supplied by the caller (used for `from_sketch`).
    Ring,
}

/// Result of packing a set of rectangles around the origin.
#[derive(Clone, Debug)]
pub(crate) struct Packed {
    /// Node centres; the bounding box of the rectangles is centred at (0, 0).
    pub positions: Vec<Point>,
    /// Maximum distance from the origin to any rectangle corner.
    pub radius: f64,
}

#[inline]
pub(crate) fn circumradius(w: f64, h: f64) -> f64 {
    0.5 * (w * w + h * h).sqrt()
}

fn sanitize_order(order: &[usize], n: usize) -> Vec<usize> {
    let mut seen = vec![false; n];
    let mut out = Vec::with_capacity(n);
    for &i in order {
        if i < n && !seen[i] {
            seen[i] = true;
            out.push(i);
        }
    }
    for (i, flag) in seen.iter().enumerate() {
        if !flag {
            out.push(i);
        }
    }
    out
}

/// True when the inflated boxes of nodes `i` and `j` (centres `p`, `q`) are
/// disjoint, i.e. the border-to-border distance is at least `gap`.
#[inline]
fn rects_disjoint(p: Point, i: usize, q: Point, j: usize, sizes: &[(f64, f64)], gap: f64) -> bool {
    let hx = 0.5 * (sizes[i].0 + sizes[j].0) + gap;
    let hy = 0.5 * (sizes[i].1 + sizes[j].1) + gap;
    (p.x - q.x).abs() >= hx - 1e-9 || (p.y - q.y).abs() >= hy - 1e-9
}

/// Slab interval for the line `c + t*d` w.r.t. `|x| < h`.  `None` means the
/// line never enters the slab.
fn slab_interval(c: f64, d: f64, h: f64) -> Option<(f64, f64)> {
    if d.abs() < 1e-13 {
        if c.abs() < h {
            Some((f64::NEG_INFINITY, f64::INFINITY))
        } else {
            None
        }
    } else {
        let t1 = (-h - c) / d;
        let t2 = (h - c) / d;
        Some((t1.min(t2), t1.max(t2)))
    }
}

// ---------------------------------------------------------------------------
// Rectangle seeds and contraction
// ---------------------------------------------------------------------------

fn spiral_rect_positions(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    start_angle: f64,
) -> Vec<Point> {
    let n = sizes.len();
    let mut pos = vec![Point::ZERO; n];
    for (k, &i) in order.iter().enumerate() {
        if k == 0 {
            pos[i] = Point::ZERO;
            continue;
        }
        let m = k as f64;
        let mut sum = 0.0;
        for &j in &order[..k] {
            sum += circumradius(sizes[j].0 + gap, sizes[j].1 + gap);
        }
        let radial_step = ((sum / m) * 0.55).max(6.0);
        let mut found = false;
        let mut ring = 1usize;
        let mut checks = 0usize;
        'rings: while ring <= 1500 && checks < 24_000 {
            let r = ring as f64 * radial_step;
            let samples = ((TAU * r) / (radial_step * 0.5)).ceil().clamp(8.0, 360.0) as usize;
            for s in 0..samples {
                checks += 1;
                let angle =
                    start_angle + (k as f64) * GOLDEN_ANGLE + (s as f64) * TAU / (samples as f64);
                let p = Point::from_polar(r, angle);
                if order[..k]
                    .iter()
                    .all(|&j| rects_disjoint(p, i, pos[j], j, sizes, gap))
                {
                    pos[i] = p;
                    found = true;
                    break 'rings;
                }
            }
            ring += 1;
        }
        if !found {
            // Guaranteed fallback: far enough to the right that the x-gap holds
            // against every already placed box.
            let mut far = 1.0_f64;
            for &j in &order[..k] {
                let hx = 0.5 * (sizes[i].0 + sizes[j].0) + gap;
                far = far.max(pos[j].x + hx + 1.0);
            }
            pos[i] = Point::new(far, 0.0);
        }
    }
    pos
}

/// Ring seed for rectangles: place the nodes at equal angular steps in the
/// supplied order and binary-search the smallest ring radius at which all
/// inflated boxes are disjoint.  This keeps the cyclic order of the sketch.
fn ring_rect_positions(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    start_angle: f64,
) -> Vec<Point> {
    let n = sizes.len();
    let mut pos = vec![Point::ZERO; n];
    if n <= 1 {
        return pos;
    }
    let mut angles = vec![0.0; n];
    for (rank, &i) in order.iter().enumerate() {
        angles[i] = start_angle + TAU * rank as f64 / n as f64;
    }
    let disjoint_at = |r: f64| -> bool {
        for a in 0..n {
            let pa = Point::from_polar(r, angles[a]);
            for b in (a + 1)..n {
                let pb = Point::from_polar(r, angles[b]);
                if !rects_disjoint(pa, a, pb, b, sizes, gap) {
                    return false;
                }
            }
        }
        true
    };
    let mut hi = 1.0_f64.max(gap.max(1.0));
    let mut tries = 0;
    while !disjoint_at(hi) && tries < 80 {
        hi *= 2.0;
        tries += 1;
    }
    let mut lo = 0.0_f64;
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if disjoint_at(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    for i in 0..n {
        pos[i] = Point::from_polar(hi, angles[i]);
    }
    pos
}

/// Fill the disk with horizontal rows whose widths follow the circular
/// chord at their vertical position.  For a given radius `r` this either
/// produces an overlap-free, fully contained arrangement or returns `None`.
/// The result is a genuinely round (disk-shaped) seed rather than a
/// rectangle with filled corners.
fn disk_rows_at_radius(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    r: f64,
) -> Option<Vec<Point>> {
    let n = sizes.len();
    if n == 0 {
        return Some(Vec::new());
    }
    let mut pos = vec![Point::ZERO; n];
    let mut idx = 0usize;
    let mut y = -r;
    let mut guard = 0usize;
    while idx < n {
        guard += 1;
        if guard > n + 10 {
            return None;
        }
        let mut row: Vec<usize> = Vec::new();
        let mut row_w = 0.0_f64;
        let mut row_h = 0.0_f64;
        loop {
            if idx >= n {
                break;
            }
            let i = order[idx];
            let w = sizes[i].0;
            let h = sizes[i].1;
            let new_w = if row.is_empty() { w } else { row_w + gap + w };
            let new_h = row_h.max(h);
            let top = y;
            let bottom = y + new_h;
            if bottom > r + 1e-9 {
                break;
            }
            let worst = (0.5 * (top + bottom)).abs();
            if worst >= r {
                break;
            }
            let chord = 2.0 * (r * r - worst * worst).sqrt();
            if new_w <= chord + 1e-9 {
                row.push(i);
                row_w = new_w;
                row_h = new_h;
                idx += 1;
            } else {
                break;
            }
        }
        if row.is_empty() {
            return None;
        }
        let top = y;
        let bottom = top + row_h;
        let worst = (0.5 * (top + bottom)).abs();
        if worst >= r {
            return None;
        }
        let chord = 2.0 * (r * r - worst * worst).sqrt();
        if row_w > chord + 1e-9 {
            return None;
        }
        let mut x = -0.5 * row_w;
        for &i in &row {
            pos[i] = Point::new(x + sizes[i].0 * 0.5, top + 0.5 * row_h);
            x += sizes[i].0 + gap;
        }
        y = bottom + gap;
        if idx < n && y >= r {
            return None;
        }
    }
    Some(pos)
}

/// Smallest disk-row radius for which all nodes fit; the rows are filled in
/// placement order and centred horizontally, so the expected outline is a
/// disk (short rows at the top and bottom, long rows in the middle).
fn disk_rows_positions(sizes: &[(f64, f64)], gap: f64, order: &[usize]) -> Vec<Point> {
    let n = sizes.len();
    if n == 0 {
        return Vec::new();
    }
    let total_area: f64 = sizes.iter().map(|s| (s.0 + gap) * (s.1 + gap)).sum();
    let max_dim = sizes.iter().map(|s| s.0.max(s.1)).fold(0.0_f64, f64::max);
    let mut hi = (total_area.sqrt() * 1.5).max(max_dim * 2.0).max(10.0);
    let mut guard = 0;
    while disk_rows_at_radius(sizes, gap, order, hi).is_none() && guard < 60 {
        hi *= 1.5;
        guard += 1;
    }
    let mut lo = 0.0_f64;
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if disk_rows_at_radius(sizes, gap, order, mid).is_some() {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    disk_rows_at_radius(sizes, gap, order, hi).unwrap_or_else(|| vec![Point::ZERO; n])
}

/// Push overlapping inflated boxes apart along their minimum-overlap axis.
/// Returns true when all inflated boxes end up disjoint.
fn resolve_inflated_overlaps(
    pos: &mut [Point],
    sizes: &[(f64, f64)],
    gap: f64,
    passes: usize,
) -> bool {
    let n = pos.len();
    let is_clear = |pos: &[Point]| -> bool {
        for i in 0..n {
            for j in (i + 1)..n {
                let hx = 0.5 * (sizes[i].0 + sizes[j].0) + gap;
                let hy = 0.5 * (sizes[i].1 + sizes[j].1) + gap;
                if (pos[i].x - pos[j].x).abs() < hx - 1e-7
                    && (pos[i].y - pos[j].y).abs() < hy - 1e-7
                {
                    return false;
                }
            }
        }
        true
    };
    for _ in 0..passes {
        let mut moved = false;
        for i in 0..n {
            for j in (i + 1)..n {
                let hx = 0.5 * (sizes[i].0 + sizes[j].0) + gap;
                let hy = 0.5 * (sizes[i].1 + sizes[j].1) + gap;
                let dx = pos[i].x - pos[j].x;
                let dy = pos[i].y - pos[j].y;
                let ox = hx - dx.abs();
                let oy = hy - dy.abs();
                if ox > 1e-7 && oy > 1e-7 {
                    moved = true;
                    if ox <= oy {
                        let shift = 0.5 * ox + 1e-6;
                        let sgn = if dx >= 0.0 { 1.0 } else { -1.0 };
                        pos[i].x += sgn * shift;
                        pos[j].x -= sgn * shift;
                    } else {
                        let shift = 0.5 * oy + 1e-6;
                        let sgn = if dy >= 0.0 { 1.0 } else { -1.0 };
                        pos[i].y += sgn * shift;
                        pos[j].y -= sgn * shift;
                    }
                }
            }
        }
        if !moved {
            return true;
        }
    }
    is_clear(pos)
}

/// Shrink-and-repair local search: uniformly scale the arrangement towards
/// its centre and then push overlapping inflated boxes apart along their
/// minimum-overlap axis.  Accepted steps are overlap-free and reduce the
/// enclosing radius; rejected steps are retried with a smaller scale step.
/// This rounds off any remaining rectangular corners and tightens the disk.
fn compact_round(pos: &mut Vec<Point>, sizes: &[(f64, f64)], gap: f64, max_iterations: usize) {
    let n = pos.len();
    if n < 2 || max_iterations == 0 {
        return;
    }
    // Work around the bounding-box centre.
    let settled = settle_cluster(sizes, pos.clone());
    let mut cur = settled.positions;
    let mut best = cur.clone();
    let mut best_r = settled.radius;
    let mut step = 0.03_f64;
    let mut fails = 0usize;
    let iters = max_iterations.min(400);
    for _ in 0..iters {
        let mut cand = cur.clone();
        let s = 1.0 - step;
        for p in &mut cand {
            p.x *= s;
            p.y *= s;
        }
        let ok = resolve_inflated_overlaps(&mut cand, sizes, gap, 14);
        if ok {
            let settled = settle_cluster(sizes, cand);
            let r = settled.radius;
            if r < best_r - 1e-6 {
                best = settled.positions.clone();
                best_r = r;
            }
            cur = settled.positions;
            step = (step * 1.08).min(0.06);
            fails = 0;
        } else {
            step *= 0.5;
            fails += 1;
            if fails > 10 || step < 1e-4 {
                break;
            }
        }
    }
    if best_r < settle_cluster(sizes, pos.clone()).radius - 1e-6 {
        *pos = best;
    } else {
        // Keep the (possibly recentred) original arrangement.
        *pos = settle_cluster(sizes, pos.clone()).positions;
    }
}

/// Spiral seed plus radial contraction and shrink-and-repair compaction; no
/// disk-row candidate.  Used by the "organic" circular partition style so it
/// keeps a force-directed/organic character distinct from CompactDisk.
fn organic_positions(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    start_angle: f64,
    max_iterations: usize,
) -> Vec<Point> {
    let n = sizes.len();
    if n == 0 {
        return Vec::new();
    }
    let mut pos = spiral_rect_positions(sizes, gap, order, start_angle);
    shrink_rects(&mut pos, sizes, gap, max_iterations);
    compact_round(&mut pos, sizes, gap, max_iterations);
    settle_cluster(sizes, pos).positions
}

/// Produce the best initial placement for a spiral-mode run and polish it:/// Produce the best initial placement for a spiral-mode run and polish it:
/// a golden-angle spiral seed and a disk-row seed, both radially contracted
/// and then compacted by the shrink-and-repair search.  The round candidate
/// with the smallest enclosing radius wins.
fn best_spiral_positions(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    start_angle: f64,
    max_iterations: usize,
) -> Vec<Point> {
    let n = sizes.len();
    if n <= 1 {
        return vec![Point::ZERO; n];
    }
    let mut best: Option<Vec<Point>> = None;
    let mut best_r = f64::INFINITY;
    let mut consider = |mut cand: Vec<Point>| {
        let settled = settle_cluster(sizes, std::mem::take(&mut cand));
        if settled.radius < best_r - 1e-9 {
            best_r = settled.radius;
            best = Some(settled.positions);
        }
    };

    // Spiral seed.
    let mut spiral = spiral_rect_positions(sizes, gap, order, start_angle);
    shrink_rects(&mut spiral, sizes, gap, max_iterations);
    compact_round(&mut spiral, sizes, gap, max_iterations);
    consider(spiral);

    // Disk-row seed (rows follow the circular chord => genuinely round).
    let mut rows = disk_rows_positions(sizes, gap, order);
    shrink_rects(&mut rows, sizes, gap, max_iterations);
    compact_round(&mut rows, sizes, gap, max_iterations);
    consider(rows);

    best.unwrap_or_else(|| vec![Point::ZERO; n])
}

/// Deterministically move every node towards the origin along its radial line
/// as far as the inflated-box constraints allow.  The invariant "all inflated
/// boxes are disjoint" is preserved by every individual move.
fn shrink_rects(pos: &mut [Point], sizes: &[(f64, f64)], gap: f64, max_iterations: usize) {
    let n = pos.len();
    if n < 2 || max_iterations == 0 {
        return;
    }
    let mut idxs: Vec<usize> = (0..n).collect();
    for _ in 0..max_iterations {
        idxs.sort_by(|&a, &b| {
            pos[b]
                .length()
                .partial_cmp(&pos[a].length())
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
        let mut moved = false;
        for &i in &idxs {
            let len = pos[i].length();
            if len < 1e-9 {
                continue;
            }
            let d = Point::new(-pos[i].x / len, -pos[i].y / len);
            let mut t_lim = len;
            'others: for j in 0..n {
                if j == i {
                    continue;
                }
                let hx = 0.5 * (sizes[i].0 + sizes[j].0) + gap;
                let hy = 0.5 * (sizes[i].1 + sizes[j].1) + gap;
                let c = pos[i] - pos[j];
                let mut enter = f64::NEG_INFINITY;
                let mut exit = f64::INFINITY;
                match slab_interval(c.x, d.x, hx) {
                    Some((lo, hi)) => {
                        enter = enter.max(lo);
                        exit = exit.min(hi);
                    }
                    None => continue 'others,
                }
                match slab_interval(c.y, d.y, hy) {
                    Some((lo, hi)) => {
                        enter = enter.max(lo);
                        exit = exit.min(hi);
                    }
                    None => continue 'others,
                }
                if enter < exit && exit > 0.0 {
                    let hit = enter.max(0.0);
                    if hit < t_lim {
                        t_lim = hit;
                    }
                }
            }
            if t_lim < len - 1e-9 {
                if t_lim > 1e-9 {
                    pos[i] = pos[i] + d * (t_lim * (1.0 - 1e-9));
                    moved = true;
                }
            } else if len > 1e-9 {
                // Nothing blocks the path to the origin.
                pos[i] = Point::ZERO;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// Disc seeds / contraction (used for type clusters)
// ---------------------------------------------------------------------------

fn ring_disc_positions(radii: &[f64], gap: f64, order: &[usize], start_angle: f64) -> Vec<Point> {
    let n = radii.len();
    let mut pos = vec![Point::ZERO; n];
    if n <= 1 {
        return pos;
    }
    let mut angles = vec![0.0; n];
    for (rank, &i) in order.iter().enumerate() {
        angles[i] = start_angle + TAU * rank as f64 / n as f64;
    }
    let mut r = 0.0_f64;
    for a in 0..n {
        for b in (a + 1)..n {
            let mut d = (angles[a] - angles[b]).abs() % TAU;
            if d > std::f64::consts::PI {
                d = TAU - d;
            }
            let s = (0.5 * d).sin().abs();
            let need = if s > 1e-9 {
                (radii[a] + radii[b] + gap) / (2.0 * s)
            } else {
                radii[a] + radii[b] + gap
            };
            r = r.max(need);
        }
    }
    for i in 0..n {
        pos[i] = Point::from_polar(r, angles[i]);
    }
    pos
}

fn spiral_disc_positions(radii: &[f64], gap: f64, order: &[usize], start_angle: f64) -> Vec<Point> {
    let n = radii.len();
    let mut pos = vec![Point::ZERO; n];
    for (k, &i) in order.iter().enumerate() {
        if k == 0 {
            pos[i] = Point::ZERO;
            continue;
        }
        let m = k as f64;
        let sum: f64 = order[..k].iter().map(|&j| radii[j]).sum();
        let radial_step = ((sum / m) * 0.75).max(6.0);
        let mut found = false;
        let mut ring = 1usize;
        let mut checks = 0usize;
        'rings: while ring <= 1500 && checks < 24_000 {
            let r = ring as f64 * radial_step;
            let samples = ((TAU * r) / (radial_step * 0.5)).ceil().clamp(8.0, 360.0) as usize;
            for s in 0..samples {
                checks += 1;
                let angle =
                    start_angle + (k as f64) * GOLDEN_ANGLE + (s as f64) * TAU / (samples as f64);
                let p = Point::from_polar(r, angle);
                if order[..k]
                    .iter()
                    .all(|&j| p.distance(pos[j]) >= radii[i] + radii[j] + gap - 1e-9)
                {
                    pos[i] = p;
                    found = true;
                    break 'rings;
                }
            }
            ring += 1;
        }
        if !found {
            let mut far = 1.0_f64;
            for &j in &order[..k] {
                far = far.max(pos[j].length() + radii[i] + radii[j] + gap + 1.0);
            }
            pos[i] = Point::new(far, 0.0);
        }
    }
    pos
}

fn shrink_discs(pos: &mut [Point], radii: &[f64], gap: f64, max_iterations: usize) {
    let n = pos.len();
    if n < 2 || max_iterations == 0 {
        return;
    }
    let mut idxs: Vec<usize> = (0..n).collect();
    for _ in 0..max_iterations {
        idxs.sort_by(|&a, &b| {
            pos[b]
                .length()
                .partial_cmp(&pos[a].length())
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
        let mut moved = false;
        for &i in &idxs {
            let len = pos[i].length();
            if len < 1e-9 {
                continue;
            }
            let d = Point::new(-pos[i].x / len, -pos[i].y / len);
            let mut t_lim = len;
            for j in 0..n {
                if j == i {
                    continue;
                }
                let rsum = radii[i] + radii[j] + gap;
                let c = pos[i] - pos[j];
                let qv = c.dot(d);
                if qv >= 0.0 {
                    // Moving away from j.
                    continue;
                }
                let q2 = c.length_squared();
                let disc = qv * qv - (q2 - rsum * rsum);
                if disc <= 0.0 {
                    continue;
                }
                let root = -qv - disc.sqrt();
                if root > -1e-9 {
                    // root == 0 means the node already rests on the constraint:
                    // it must not move any further (otherwise it would jump to
                    // the origin and collapse the packing).
                    let hit = root.max(0.0);
                    if hit < t_lim {
                        t_lim = hit;
                    }
                }
            }
            if t_lim < len - 1e-9 {
                if t_lim > 1e-9 {
                    pos[i] = pos[i] + d * (t_lim * (1.0 - 1e-9));
                    moved = true;
                }
            } else if len > 1e-9 {
                pos[i] = Point::ZERO;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
}

fn pack_discs(
    radii: &[f64],
    gap: f64,
    order: &[usize],
    mode: PackMode,
    start_angle: f64,
    max_iterations: usize,
) -> Vec<Point> {
    let n = radii.len();
    if n <= 1 {
        return vec![Point::ZERO; n];
    }
    let order = sanitize_order(order, n);
    match mode {
        PackMode::Ring => ring_disc_positions(radii, gap, &order, start_angle),
        PackMode::Spiral | PackMode::Organic => {
            let mut pos = spiral_disc_positions(radii, gap, &order, start_angle);
            shrink_discs(&mut pos, radii, gap, max_iterations);
            pos
        }
    }
}

// ---------------------------------------------------------------------------
// Public(crate) packing API
// ---------------------------------------------------------------------------

fn settle_cluster(sizes: &[(f64, f64)], mut positions: Vec<Point>) -> Packed {
    let n = sizes.len();
    if n == 0 {
        return Packed {
            positions,
            radius: 0.0,
        };
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for (i, p) in positions.iter().enumerate() {
        min_x = min_x.min(p.x - sizes[i].0 * 0.5);
        max_x = max_x.max(p.x + sizes[i].0 * 0.5);
        min_y = min_y.min(p.y - sizes[i].1 * 0.5);
        max_y = max_y.max(p.y + sizes[i].1 * 0.5);
    }
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    for p in &mut positions {
        p.x -= cx;
        p.y -= cy;
    }
    let mut radius = 0.0_f64;
    for (i, p) in positions.iter().enumerate() {
        let hw = sizes[i].0 * 0.5;
        let hh = sizes[i].1 * 0.5;
        for &dx in &[-hw, hw] {
            for &dy in &[-hh, hh] {
                radius = radius.max((p.x + dx).hypot(p.y + dy));
            }
        }
    }
    Packed { positions, radius }
}

fn pack_one_cluster(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    mode: PackMode,
    start_angle: f64,
    max_iterations: usize,
) -> Packed {
    let n = sizes.len();
    if n == 0 {
        return Packed {
            positions: vec![],
            radius: 0.0,
        };
    }
    let order = sanitize_order(order, n);
    let positions = match mode {
        PackMode::Ring => ring_rect_positions(sizes, gap, &order, start_angle),
        PackMode::Spiral => best_spiral_positions(sizes, gap, &order, start_angle, max_iterations),
        PackMode::Organic => organic_positions(sizes, gap, &order, start_angle, max_iterations),
    };
    settle_cluster(sizes, positions)
}

/// Pack `sizes` (width, height) around the origin.
///
/// * `gap` is the minimum border-to-border distance (0 for `allow_overlaps`).
/// * `order` is a permutation of `0..sizes.len()`; for [`PackMode::Ring`] it is
///   the cyclic/angular order, for [`PackMode::Spiral`] the placement order.
/// * `start_angle` rotates the seed (radians).
/// * `type_ids` (if some) cluster equal-type nodes before packing clusters.
pub(crate) fn pack_rects(
    sizes: &[(f64, f64)],
    gap: f64,
    order: &[usize],
    mode: PackMode,
    start_angle: f64,
    type_ids: Option<&[usize]>,
    max_iterations: usize,
) -> Packed {
    let n = sizes.len();
    if n == 0 {
        return Packed {
            positions: vec![],
            radius: 0.0,
        };
    }
    let order = sanitize_order(order, n);
    let ids = type_ids.filter(|ids| ids.len() == n);
    let Some(ids) = ids else {
        return pack_one_cluster(sizes, gap, &order, mode, start_angle, max_iterations);
    };

    // Group by type id, preserving the order in which the groups first occur
    // in the placement order (not by type id!) so the seed ordering is kept.
    let mut keys: Vec<usize> = Vec::new();
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for &i in &order {
        let key = ids[i];
        match keys.iter().position(|&k| k == key) {
            Some(g) => groups[g].push(i),
            None => {
                keys.push(key);
                groups.push(vec![i]);
            }
        }
    }
    if groups.len() <= 1 {
        return pack_one_cluster(sizes, gap, &order, mode, start_angle, max_iterations);
    }

    // Pack each cluster independently.
    struct Cluster {
        nodes: Vec<usize>,
        local: Vec<Point>,
        radius: f64,
    }
    let mut clusters: Vec<Cluster> = Vec::with_capacity(groups.len());
    for nodes in &groups {
        let sub_sizes: Vec<(f64, f64)> = nodes.iter().map(|&i| sizes[i]).collect();
        let sub_order: Vec<usize> = (0..nodes.len()).collect();
        let local = pack_one_cluster(
            &sub_sizes,
            gap,
            &sub_order,
            mode,
            start_angle,
            max_iterations,
        );
        clusters.push(Cluster {
            nodes: nodes.clone(),
            local: local.positions,
            radius: local.radius,
        });
    }

    // Pack the cluster bounding discs.
    let radii: Vec<f64> = clusters.iter().map(|c| c.radius).collect();
    let group_order: Vec<usize> = (0..clusters.len()).collect();
    let super_pos = pack_discs(&radii, gap, &group_order, mode, start_angle, max_iterations);

    let mut positions = vec![Point::ZERO; n];
    for (g, cluster) in clusters.iter().enumerate() {
        for (j, &node) in cluster.nodes.iter().enumerate() {
            positions[node] = cluster.local[j] + super_pos[g];
        }
    }
    settle_cluster(sizes, positions)
}

// ---------------------------------------------------------------------------
// Edge post-pass (clipped straight routes only)
// ---------------------------------------------------------------------------

fn self_loop_route(rect: crate::geometry::Rect, offset: f64) -> Vec<Point> {
    let c = rect.center();
    let out = (18.0 + offset).max(rect.width.min(rect.height) * 0.25);
    let half = (rect.height * 0.18).clamp(4.0, 14.0);
    vec![
        Point::new(rect.right(), c.y - half),
        Point::new(rect.right() + out, c.y - half),
        Point::new(rect.right() + out, c.y + half + offset),
        Point::new(rect.right(), c.y + half + offset),
    ]
}

fn straight_routes(graph: &mut Graph) {
    use crate::geometry::clip_segment_to_rects;
    let mut seen_loops: Vec<usize> = vec![0; graph.nodes.len()];
    let n = graph.nodes.len();
    for ei in 0..graph.edges.len() {
        let (s, t) = (graph.edges[ei].source, graph.edges[ei].target);
        if s >= n || t >= n {
            continue;
        }
        let route: Vec<Point> = if s == t {
            let k = seen_loops[s];
            seen_loops[s] += 1;
            self_loop_route(graph.nodes[s].rect(), k as f64 * 8.0)
        } else {
            let sc = graph.nodes[s].center;
            let tc = graph.nodes[t].center;
            if sc.is_approx(tc, 1e-9) {
                self_loop_route(graph.nodes[s].rect(), 0.0)
            } else {
                let (a, b) =
                    clip_segment_to_rects(sc, &graph.nodes[s].rect(), tc, &graph.nodes[t].rect());
                vec![a, b]
            }
        };
        for label in &mut graph.edges[ei].labels {
            label.position = Some(point_at_fraction(&route, label.preferred_ratio));
        }
        graph.edges[ei].route = route;
    }
}

// ---------------------------------------------------------------------------
// Layout entry point
// ---------------------------------------------------------------------------

fn sketch_order_and_angles(graph: &Graph) -> (Vec<usize>, Vec<f64>) {
    let n = graph.nodes.len();
    let mut cx = 0.0;
    let mut cy = 0.0;
    for node in &graph.nodes {
        cx += node.center.x;
        cy += node.center.y;
    }
    cx /= n as f64;
    cy /= n as f64;
    let mut angles = vec![0.0_f64; n];
    let mut spread = false;
    for (i, node) in graph.nodes.iter().enumerate() {
        let dx = node.center.x - cx;
        let dy = node.center.y - cy;
        if dx * dx + dy * dy > 1e-12 {
            spread = true;
        }
        angles[i] = dy.atan2(dx);
    }
    if !spread {
        for (i, a) in angles.iter_mut().enumerate() {
            *a = TAU * i as f64 / n as f64;
        }
    }
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        angles[a]
            .partial_cmp(&angles[b])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.cmp(&b))
    });
    (order, angles)
}

fn order_by_size(sizes: &[(f64, f64)]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..sizes.len()).collect();
    order.sort_by(|&a, &b| {
        circumradius(sizes[b].0, sizes[b].1)
            .partial_cmp(&circumradius(sizes[a].0, sizes[a].1))
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.cmp(&b))
    });
    order
}

/// Apply the Compact Disk layout.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let opts = &options.compact_disk;
    let gap = if opts.allow_overlaps {
        0.0
    } else {
        opts.min_node_distance.max(0.0)
    };
    let sizes: Vec<(f64, f64)> = graph
        .nodes
        .iter()
        .map(|node| (node.width.max(0.1), node.height.max(0.1)))
        .collect();

    let from_sketch = opts.from_sketch;
    let (sketch_order, sketch_angles) = if from_sketch {
        sketch_order_and_angles(graph)
    } else {
        (Vec::new(), Vec::new())
    };

    let mut type_ids: Option<Vec<usize>> = None;
    if options.node_types != NodeTypePolicy::None {
        let ids = options.node_types.type_ids(graph, false);
        let distinct: std::collections::BTreeSet<usize> = ids.iter().copied().collect();
        if distinct.len() > 1 {
            type_ids = Some(ids);
        }
    }

    let mut rng = Rng::for_domain(options.seed, PACK_DOMAIN);
    let (order, mode, start_angle) = if from_sketch {
        let start = sketch_order
            .first()
            .map(|&i| sketch_angles.get(i).copied().unwrap_or(0.0))
            .unwrap_or(0.0);
        (sketch_order, PackMode::Ring, start)
    } else {
        (
            order_by_size(&sizes),
            PackMode::Spiral,
            rng.range_f64(0.0, TAU),
        )
    };

    let packed = pack_rects(
        &sizes,
        gap,
        &order,
        mode,
        start_angle,
        type_ids.as_deref(),
        opts.max_iterations,
    );

    let padding = opts.padding.max(0.0);
    let margin = options.margin.max(0.0);
    let shift = packed.radius + padding + margin;
    for (i, node) in graph.nodes.iter_mut().enumerate() {
        node.center = Point::new(packed.positions[i].x + shift, packed.positions[i].y + shift);
    }

    // Compact Disk performs no edge routing.  Install clipped straight routes
    // so that no route from a previous drawing remains stale.
    straight_routes(graph);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packing_keeps_gap_and_returns_sane_radius() {
        let mut sizes = Vec::new();
        for i in 0..12 {
            sizes.push((40.0 + (i % 5) as f64 * 15.0, 30.0 + (i % 3) as f64 * 10.0));
        }
        let order: Vec<usize> = (0..sizes.len()).collect();
        let packed = pack_rects(&sizes, 12.0, &order, PackMode::Spiral, 0.3, None, 120);
        for i in 0..sizes.len() {
            for j in (i + 1)..sizes.len() {
                let ri =
                    crate::geometry::Rect::from_center(packed.positions[i], sizes[i].0, sizes[i].1);
                let rj =
                    crate::geometry::Rect::from_center(packed.positions[j], sizes[j].0, sizes[j].1);
                assert!(
                    ri.gap_to(&rj) >= 12.0 - 1e-5,
                    "gap between {i} and {j} too small"
                );
            }
        }
        assert!(packed.radius > 0.0);
    }

    #[test]
    fn ring_mode_preserves_angular_order() {
        let sizes = vec![(60.0, 40.0); 10];
        let order: Vec<usize> = (0..10).collect();
        let packed = pack_rects(&sizes, 15.0, &order, PackMode::Ring, 0.7, None, 0);
        let mut angles: Vec<(usize, f64)> = packed
            .positions
            .iter()
            .enumerate()
            .map(|(i, p)| (i, p.y.atan2(p.x).rem_euclid(TAU)))
            .collect();
        angles.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
        let sorted: Vec<usize> = angles.into_iter().map(|(i, _)| i).collect();
        let mut expected: Vec<usize> = (0..10).collect();
        expected.sort_by(|&a, &b| {
            (0.7 + TAU * a as f64 / 10.0)
                .rem_euclid(TAU)
                .partial_cmp(&(0.7 + TAU * b as f64 / 10.0).rem_euclid(TAU))
                .unwrap()
        });
        assert_eq!(sorted, expected);
    }

    #[test]
    fn type_clusters_are_close() {
        let mut sizes = vec![(60.0, 40.0); 12];
        sizes[3] = (100.0, 80.0);
        let ids: Vec<usize> = (0..12).map(|i| i % 3).collect();
        let order: Vec<usize> = (0..12).collect();
        let packed = pack_rects(&sizes, 15.0, &order, PackMode::Spiral, 0.0, Some(&ids), 60);
        // Mean same-type distance should be clearly smaller than cross-type.
        let mut same = 0.0;
        let mut same_n = 0usize;
        let mut cross = 0.0;
        let mut cross_n = 0usize;
        for i in 0..12 {
            for j in (i + 1)..12 {
                let d = packed.positions[i].distance(packed.positions[j]);
                if ids[i] == ids[j] {
                    same += d;
                    same_n += 1;
                } else {
                    cross += d;
                    cross_n += 1;
                }
            }
        }
        assert!(same / (same_n as f64) < cross / (cross_n as f64));
    }
}
