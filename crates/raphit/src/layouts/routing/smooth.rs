//! Curve primitives shared by the curved, organic, bundling and bus routers.
//!
//! All helpers are deterministic and operate on plain `Point` slices.  They
//! cover arc-length resampling, centripetal Catmull-Rom -> cubic Bezier
//! conversion, rounded-corner cubic Beziers and adaptive sampling.

use crate::geometry::{closest_point_on_segment, Point};

/// Cubic Bezier point at parameter `t`.
pub fn cubic_at(p0: Point, p1: Point, p2: Point, p3: Point, t: f64) -> Point {
    let u = 1.0 - t;
    let b0 = u * u * u;
    let b1 = 3.0 * u * u * t;
    let b2 = 3.0 * u * t * t;
    let b3 = t * t * t;
    Point::new(
        b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
        b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y,
    )
}

/// Number of samples for a cubic segment based on approximate arc length.
pub fn cubic_sample_count(p0: Point, p1: Point, p2: Point, p3: Point, spacing: f64) -> usize {
    let approx = p0.distance(p1) + p1.distance(p2) + p2.distance(p3);
    let sp = spacing.max(2.0);
    ((approx / sp).ceil() as usize + 2).clamp(3, 24)
}

/// Sample a cubic Bezier, appending points (excluding `p0`, including `p3`)
/// to `out`.
pub fn sample_cubic(
    p0: Point,
    p1: Point,
    p2: Point,
    p3: Point,
    spacing: f64,
    out: &mut Vec<Point>,
) {
    let n = cubic_sample_count(p0, p1, p2, p3, spacing);
    for i in 1..=n {
        let t = i as f64 / n as f64;
        out.push(cubic_at(p0, p1, p2, p3, t));
    }
}

/// Resample a polyline to (approximately) evenly spaced points by arc length.
/// Always includes both endpoints.  A degenerate polyline returns its first
/// point repeated up to `count` (or just the available points).
pub fn resample(polyline: &[Point], count: usize) -> Vec<Point> {
    let count = count.max(2);
    if polyline.is_empty() {
        return Vec::new();
    }
    if polyline.len() == 1 {
        return vec![polyline[0]; count];
    }
    let mut total = 0.0;
    for w in polyline.windows(2) {
        total += w[0].distance(w[1]);
    }
    if total <= 1e-12 {
        return vec![polyline[0]; count];
    }
    let mut out = Vec::with_capacity(count);
    out.push(polyline[0]);
    let mut seg = 0usize;
    let mut seg_start = 0.0f64;
    let mut seg_len = polyline[0].distance(polyline[1]);
    for k in 1..count - 1 {
        let target = total * k as f64 / (count - 1) as f64;
        while seg + 2 < polyline.len() && seg_start + seg_len < target {
            seg_start += seg_len;
            seg += 1;
            seg_len = polyline[seg].distance(polyline[seg + 1]);
        }
        if seg_len <= 1e-12 {
            out.push(polyline[seg].lerp(polyline[seg + 1], 0.0));
        } else {
            let t = ((target - seg_start) / seg_len).clamp(0.0, 1.0);
            out.push(polyline[seg].lerp(polyline[seg + 1], t));
        }
    }
    out.push(*polyline.last().unwrap());
    out
}

/// Resample a polyline with at most `max_points` points and at least enough
/// points to keep the maximum sample spacing below `max_spacing`.
pub fn resample_adaptive(
    polyline: &[Point],
    max_spacing: f64,
    min_points: usize,
    max_points: usize,
) -> Vec<Point> {
    let mut total = 0.0;
    for w in polyline.windows(2) {
        total += w[0].distance(w[1]);
    }
    let by_spacing = ((total / max_spacing.max(2.0)).ceil() as usize).saturating_add(1);
    let count = by_spacing.max(min_points).min(max_points.max(2));
    resample(polyline, count)
}

/// Candidate parameter values for centripetal Catmull-Rom (alpha = 0.5).
fn knot_delta(t: f64, a: Point, b: Point) -> f64 {
    let d = a.distance(b);
    if d <= 1e-12 {
        t + 1e-6
    } else {
        t + d.sqrt()
    }
}

/// Centripetal Catmull-Rom segment between `p1` and `p2` given neighbours
/// `p0` and `p3`, converted to a cubic Bezier.
pub fn catmull_rom_to_bezier(
    p0: Point,
    p1: Point,
    p2: Point,
    p3: Point,
    tension: f64,
) -> (Point, Point, Point, Point) {
    let t0 = 0.0;
    let t1 = knot_delta(t0, p0, p1);
    let t2 = knot_delta(t1, p1, p2);
    let t3 = knot_delta(t2, p2, p3);
    let scale = (1.0 - 0.5 * tension.clamp(0.0, 1.0)).max(0.2);
    let mut c1 = p1 + ((p2 - p0) * (1.0 / (t2 - t0).max(1e-9))) * ((t2 - t1) / 3.0);
    let mut c2 = p2 - ((p3 - p1) * (1.0 / (t3 - t1).max(1e-9))) * ((t2 - t1) / 3.0);
    // Tension < 1 pulls control points towards the chord, producing a
    // straighter (less "bulgy") spline.
    let mid = p1.lerp(p2, 0.5);
    c1 = mid + (c1 - mid) * scale;
    c2 = mid + (c2 - mid) * scale;
    (p1, c1, c2, p2)
}

/// Sample a centripetal Catmull-Rom spline through all control points.
///
/// Endpoint phantom points are extrapolated along the end chords; when
/// `organic_ends` is true the endpoint tangents are taken from the chord
/// between the first/last few points, which makes the start/end straighter and
/// more organic instead of preserving the first/last polyline segment.
pub fn catmull_rom_polyline(
    points: &[Point],
    spacing: f64,
    tension: f64,
    organic_ends: bool,
) -> Vec<Point> {
    if points.len() < 2 {
        return points.to_vec();
    }
    if points.len() == 2 {
        return points.to_vec();
    }
    let n = points.len();
    let mut ext: Vec<Point> = Vec::with_capacity(n + 2);
    let first_phantom = if organic_ends && n >= 3 {
        // tangent pointing from the start towards a point ~25% along the path
        let k = ((n as f64 * 0.25).round() as usize).clamp(1, n - 1);
        points[0] + (points[0] - points[k])
    } else {
        points[0] + (points[0] - points[1])
    };
    let last_phantom = if organic_ends && n >= 3 {
        let k = (n as f64 * 0.75).round() as usize;
        let k = k.clamp(1, n - 2);
        points[n - 1] + (points[n - 1] - points[k])
    } else {
        points[n - 1] + (points[n - 1] - points[n - 2])
    };
    ext.push(first_phantom);
    ext.extend_from_slice(points);
    ext.push(last_phantom);
    let mut out = vec![points[0]];
    for i in 0..n - 1 {
        let (p0, p1, p2, p3) = (ext[i], ext[i + 1], ext[i + 2], ext[i + 3]);
        if p1.distance(p2) <= 1e-9 {
            continue;
        }
        let (a, c1, c2, b) = catmull_rom_to_bezier(p0, p1, p2, p3, tension);
        sample_cubic(a, c1, c2, b, spacing, &mut out);
    }
    if let Some(last) = points.last() {
        if out.last().is_none_or(|p| p.distance(*last) > 1e-9) {
            out.push(*last);
        } else if let Some(slot) = out.last_mut() {
            *slot = *last;
        }
    }
    out
}

/// Round the corners of a polyline with cubic Bezier arcs.
///
/// * `smoothness` in `0..1` controls how much of each adjacent segment is
///   consumed by the rounding (and therefore how gradual the curve is).
/// * `tension` in `0..1` controls the Bezier handle length (0 = almost
///   straight cut, 1 = circular-looking).
/// * `u_turn_symmetry` in `0..1` equalises the tangent lengths around 180
///   degree turns, i.e. the turn becomes symmetric around the corner.
/// * `organic_ends` chooses chord-based endpoint tangents; when false the
///   first/last segment directions are preserved (default connection style).
pub fn round_corners(
    points: &[Point],
    smoothness: f64,
    tension: f64,
    u_turn_symmetry: f64,
    organic_ends: bool,
    spacing: f64,
) -> Vec<Point> {
    if points.len() < 2 {
        return points.to_vec();
    }
    if points.len() == 2 {
        return points.to_vec();
    }
    let n = points.len();
    let smooth = smoothness.clamp(0.0, 1.0);
    let tension = tension.clamp(0.0, 1.0);
    let uturn = u_turn_symmetry.clamp(0.0, 1.0);
    let handle = 0.35 + 0.35 * tension;
    let max_frac = 0.08 + 0.38 * smooth;

    // If organic endpoint handling is requested, prepend/append virtual
    // tangent points derived from the chord so the spline leaves the border
    // with a straighter, more organic direction.  We simply fall back to the
    // Catmull-Rom spline for the whole route in that case.
    if organic_ends {
        return catmull_rom_polyline(points, spacing, 0.5 - 0.3 * tension, true);
    }

    let mut out = vec![points[0]];
    let mut current = points[0];
    for i in 1..n - 1 {
        let a = points[i - 1];
        let b = points[i];
        let c = points[i + 1];
        let ab = b - a;
        let bc = c - b;
        let lab = ab.length();
        let lbc = bc.length();
        if lab <= 1e-9 || lbc <= 1e-9 {
            continue;
        }
        let u = ab / lab; // direction a -> b
        let v = bc / lbc; // direction b -> c
        let cosang = u.dot(v).clamp(-1.0, 1.0);
        let angle = cosang.acos();
        let is_uturn = angle > std::f64::consts::PI * 0.82;
        let frac = max_frac.min(0.45);
        let mut r_in = lab * frac;
        let mut r_out = lbc * frac;
        if is_uturn && uturn > 0.0 {
            let avg = 0.5 * (r_in + r_out);
            r_in = r_in * (1.0 - uturn) + avg * uturn;
            r_out = r_out * (1.0 - uturn) + avg * uturn;
        }
        let s = b - u * r_in; // entry point on a->b
        let e = b + v * r_out; // exit point on b->c
                               // Straight segment from the previous curve end to s.
        if s.distance(current) > 1e-9 {
            out.push(s);
        }
        // Cubic from s to e with handles pointing towards the corner b.
        let h1 = s + (b - s) * handle;
        let h2 = e + (b - e) * handle;
        sample_cubic(s, h1, h2, e, spacing, &mut out);
        current = e;
        // The next straight segment starts at e; nothing else to do here.
    }
    let last = points[n - 1];
    if current.distance(last) > 1e-9 {
        out.push(last);
    } else if let Some(slot) = out.last_mut() {
        *slot = last;
    }
    // Ensure the very first/last points are exactly the original endpoints.
    if let Some(first) = out.first_mut() {
        *first = points[0];
    }
    if let Some(lastp) = out.last_mut() {
        *lastp = last;
    }
    out
}

/// Light Laplacian smoothing of a polyline with fixed endpoints and an
/// optional projection callback.  Returns the smoothed points.
pub fn smooth_polyline(
    points: &[Point],
    iterations: usize,
    weight: f64,
    mut project: impl FnMut(Point, usize) -> Point,
) -> Vec<Point> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut cur = points.to_vec();
    let w = weight.clamp(0.0, 0.5);
    for _ in 0..iterations {
        let prev = cur.clone();
        for i in 1..cur.len() - 1 {
            let avg = (prev[i - 1] + prev[i + 1]) * 0.5;
            let p = prev[i] * (1.0 - w) + avg * w;
            cur[i] = project(p, i);
        }
        cur[0] = prev[0];
        let last = prev.len() - 1;
        cur[last] = prev[last];
    }
    cur
}

/// Closest point on segment `a-b` and its distance (small local helper used by
/// organic relaxation and bundling diagnostics).
pub fn closest_on_segment(p: Point, a: Point, b: Point) -> (Point, f64) {
    let q = closest_point_on_segment(p, a, b);
    (q, q.distance(p))
}

/// Distance from a point to the closest point on a rectangle boundary
/// (zero-ish inside).  Returns the closest point on the rectangle.
pub fn closest_on_rect(p: Point, r: &crate::geometry::Rect) -> Point {
    Point::new(
        p.x.clamp(r.left(), r.right()),
        p.y.clamp(r.top(), r.bottom()),
    )
}

/// Symmetric quadratic-like smoothing used to soften a route for the curved
/// router without changing its endpoints.  Kept public for reuse/tests.
pub fn chaikin_smooth(points: &[Point], iterations: usize) -> Vec<Point> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut cur = points.to_vec();
    for _ in 0..iterations {
        let mut next = Vec::with_capacity(cur.len() * 2);
        next.push(cur[0]);
        for w in cur.windows(2) {
            next.push(w[0] * 0.75 + w[1] * 0.25);
            next.push(w[0] * 0.25 + w[1] * 0.75);
        }
        next.push(*cur.last().unwrap());
        cur = next;
    }
    cur
}
