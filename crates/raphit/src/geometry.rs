//! Small, dependency-free geometry primitives used throughout the crate.
//!
//! Coordinates follow Raphit's convention: a node's `center` is a point and its
//! axis-aligned bounds are derived from `width` and `height`.  A `Rect`'s
//! `(x, y)` is its top-left corner.  Angles are in radians unless explicitly
//! documented as degrees.

use serde::{Deserialize, Serialize};
use std::ops::{Add, AddAssign, Sub, SubAssign};

/// A 2D point / vector.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    pub const ZERO: Point = Point { x: 0.0, y: 0.0 };

    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[inline]
    pub fn from_polar(radius: f64, angle: f64) -> Self {
        Self {
            x: radius * angle.cos(),
            y: radius * angle.sin(),
        }
    }

    #[inline]
    pub fn dot(self, other: Point) -> f64 {
        self.x * other.x + self.y * other.y
    }

    #[inline]
    pub fn cross(self, other: Point) -> f64 {
        self.x * other.y - self.y * other.x
    }

    #[inline]
    pub fn length_squared(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn length(self) -> f64 {
        self.length_squared().sqrt()
    }

    #[inline]
    pub fn distance(self, other: Point) -> f64 {
        (self - other).length()
    }

    #[inline]
    pub fn distance_squared(self, other: Point) -> f64 {
        (self - other).length_squared()
    }

    #[inline]
    pub fn normalized(self) -> Point {
        let len = self.length();
        if len <= f64::EPSILON {
            Point::new(0.0, 0.0)
        } else {
            self / len
        }
    }

    /// Rotate counter-clockwise by 90 degrees (screen coordinates: y grows down).
    #[inline]
    pub fn perp(self) -> Point {
        Point::new(-self.y, self.x)
    }

    #[inline]
    pub fn lerp(self, other: Point, t: f64) -> Point {
        Point::new(
            self.x + (other.x - self.x) * t,
            self.y + (other.y - self.y) * t,
        )
    }

    #[inline]
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }

    #[inline]
    pub fn angle_degrees(self) -> f64 {
        self.angle().to_degrees()
    }

    #[inline]
    pub fn rotate(self, angle: f64) -> Point {
        let (s, c) = angle.sin_cos();
        Point::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    #[inline]
    pub fn is_approx(self, other: Point, eps: f64) -> bool {
        (self.x - other.x).abs() <= eps && (self.y - other.y).abs() <= eps
    }
}

impl Add for Point {
    type Output = Point;
    #[inline]
    fn add(self, rhs: Point) -> Point {
        Point::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl AddAssign for Point {
    #[inline]
    fn add_assign(&mut self, rhs: Point) {
        self.x += rhs.x;
        self.y += rhs.y;
    }
}

impl Sub for Point {
    type Output = Point;
    #[inline]
    fn sub(self, rhs: Point) -> Point {
        Point::new(self.x - rhs.x, self.y - rhs.y)
    }
}

impl SubAssign for Point {
    #[inline]
    fn sub_assign(&mut self, rhs: Point) {
        self.x -= rhs.x;
        self.y -= rhs.y;
    }
}

impl std::ops::Mul<f64> for Point {
    type Output = Point;
    #[inline]
    fn mul(self, rhs: f64) -> Point {
        Point::new(self.x * rhs, self.y * rhs)
    }
}

impl std::ops::Div<f64> for Point {
    type Output = Point;
    #[inline]
    fn div(self, rhs: f64) -> Point {
        Point::new(self.x / rhs, self.y / rhs)
    }
}

/// Insets of a group, table cell, or drawing border.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Insets {
    pub top: f64,
    pub left: f64,
    pub bottom: f64,
    pub right: f64,
}

impl Insets {
    pub const ZERO: Insets = Insets {
        top: 0.0,
        left: 0.0,
        bottom: 0.0,
        right: 0.0,
    };

    #[inline]
    pub const fn new(top: f64, left: f64, bottom: f64, right: f64) -> Self {
        Self {
            top,
            left,
            bottom,
            right,
        }
    }

    #[inline]
    pub const fn uniform(value: f64) -> Self {
        Self {
            top: value,
            left: value,
            bottom: value,
            right: value,
        }
    }

    #[inline]
    pub fn horizontal(&self) -> f64 {
        self.left + self.right
    }

    #[inline]
    pub fn vertical(&self) -> f64 {
        self.top + self.bottom
    }
}

/// Axis-aligned rectangle, top-left anchored.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Rect {
    pub x: f64,
    pub y: f64,
    pub width: f64,
    pub height: f64,
}

impl Rect {
    #[inline]
    pub fn new(x: f64, y: f64, width: f64, height: f64) -> Self {
        Self {
            x,
            y,
            width,
            height,
        }
    }

    #[inline]
    pub fn from_center(center: Point, width: f64, height: f64) -> Self {
        Self {
            x: center.x - width * 0.5,
            y: center.y - height * 0.5,
            width,
            height,
        }
    }

    #[inline]
    pub fn from_corners(a: Point, b: Point) -> Self {
        let x = a.x.min(b.x);
        let y = a.y.min(b.y);
        Self {
            x,
            y,
            width: (a.x - b.x).abs(),
            height: (a.y - b.y).abs(),
        }
    }

    #[inline]
    pub fn from_points(points: &[Point]) -> Option<Self> {
        let first = *points.first()?;
        let mut min_x = first.x;
        let mut max_x = first.x;
        let mut min_y = first.y;
        let mut max_y = first.y;
        for p in &points[1..] {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        Some(Self::new(min_x, min_y, max_x - min_x, max_y - min_y))
    }

    #[inline]
    pub fn center(&self) -> Point {
        Point::new(self.x + self.width * 0.5, self.y + self.height * 0.5)
    }

    #[inline]
    pub fn left(&self) -> f64 {
        self.x
    }
    #[inline]
    pub fn right(&self) -> f64 {
        self.x + self.width
    }
    #[inline]
    pub fn top(&self) -> f64 {
        self.y
    }
    #[inline]
    pub fn bottom(&self) -> f64 {
        self.y + self.height
    }
    #[inline]
    pub fn min_x(&self) -> f64 {
        self.x
    }
    #[inline]
    pub fn max_x(&self) -> f64 {
        self.x + self.width
    }
    #[inline]
    pub fn min_y(&self) -> f64 {
        self.y
    }
    #[inline]
    pub fn max_y(&self) -> f64 {
        self.y + self.height
    }
    #[inline]
    pub fn area(&self) -> f64 {
        self.width * self.height
    }
    #[inline]
    pub fn is_finite(&self) -> bool {
        self.x.is_finite()
            && self.y.is_finite()
            && self.width.is_finite()
            && self.height.is_finite()
    }

    #[inline]
    pub fn inflate(&self, amount: f64) -> Self {
        Self::new(
            self.x - amount,
            self.y - amount,
            self.width + 2.0 * amount,
            self.height + 2.0 * amount,
        )
    }

    #[inline]
    pub fn expand_by(&self, insets: Insets) -> Self {
        Self::new(
            self.x - insets.left,
            self.y - insets.top,
            self.width + insets.left + insets.right,
            self.height + insets.top + insets.bottom,
        )
    }

    #[inline]
    pub fn shrink_by(&self, insets: Insets) -> Self {
        Self::new(
            self.x + insets.left,
            self.y + insets.top,
            (self.width - insets.left - insets.right).max(0.0),
            (self.height - insets.top - insets.bottom).max(0.0),
        )
    }

    #[inline]
    pub fn translate(&self, delta: Point) -> Self {
        Self::new(self.x + delta.x, self.y + delta.y, self.width, self.height)
    }

    /// Bounding box of `self` and `other`; an empty rectangle contributes no
    /// bounds.  (Empty is represented by non-positive width or height.)
    #[inline]
    pub fn union(&self, other: &Rect) -> Rect {
        if self.width <= 0.0 || self.height <= 0.0 {
            return *other;
        }
        if other.width <= 0.0 || other.height <= 0.0 {
            return *self;
        }
        let min_x = self.x.min(other.x);
        let min_y = self.y.min(other.y);
        let max_x = self.right().max(other.right());
        let max_y = self.bottom().max(other.bottom());
        Rect::new(min_x, min_y, max_x - min_x, max_y - min_y)
    }

    /// Positive when rectangles overlap in interior (touching edges is not an overlap).
    #[inline]
    pub fn overlap_area(&self, other: &Rect) -> f64 {
        let w = self.right().min(other.right()) - self.left().max(other.left());
        let h = self.bottom().min(other.bottom()) - self.top().max(other.top());
        if w > 0.0 && h > 0.0 {
            w * h
        } else {
            0.0
        }
    }

    #[inline]
    pub fn overlaps(&self, other: &Rect) -> bool {
        self.overlaps_with_tolerance(other, 0.0)
    }

    #[inline]
    pub fn overlaps_with_tolerance(&self, other: &Rect, tolerance: f64) -> bool {
        let w = self.right().min(other.right()) - self.left().max(other.left());
        let h = self.bottom().min(other.bottom()) - self.top().max(other.top());
        w > tolerance && h > tolerance
    }

    /// True when `point` lies strictly inside the rectangle (default tolerance
    /// 1e-9 to avoid boundary flicker).
    #[inline]
    pub fn contains_point(&self, p: Point) -> bool {
        self.contains_point_with_tolerance(p, 1e-9)
    }

    #[inline]
    pub fn contains_point_with_tolerance(&self, p: Point, tolerance: f64) -> bool {
        p.x >= self.left() + tolerance
            && p.x <= self.right() - tolerance
            && p.y >= self.top() + tolerance
            && p.y <= self.bottom() - tolerance
    }

    #[inline]
    pub fn contains_rect(&self, other: &Rect) -> bool {
        self.contains_rect_with_tolerance(other, 0.0)
    }

    #[inline]
    pub fn contains_rect_with_tolerance(&self, other: &Rect, tolerance: f64) -> bool {
        other.left() >= self.left() - tolerance
            && other.right() <= self.right() + tolerance
            && other.top() >= self.top() - tolerance
            && other.bottom() <= self.bottom() + tolerance
    }

    /// Euclidean distance from a point to the rectangle (0 when inside).
    #[inline]
    pub fn distance_to_point(&self, p: Point) -> f64 {
        let dx = (self.left() - p.x).max(0.0).max(p.x - self.right());
        let dy = (self.top() - p.y).max(0.0).max(p.y - self.bottom());
        (dx * dx + dy * dy).sqrt()
    }

    /// Gap between two rectangles; negative when they overlap (approximate,
    /// separately along axes).
    #[inline]
    pub fn gap_to(&self, other: &Rect) -> f64 {
        let dx = (self.left() - other.right())
            .max(other.left() - self.right())
            .max(0.0);
        let dy = (self.top() - other.bottom())
            .max(other.top() - self.bottom())
            .max(0.0);
        (dx * dx + dy * dy).sqrt()
    }

    #[inline]
    pub fn clamp_point(&self, p: Point) -> Point {
        Point::new(
            p.x.clamp(self.left(), self.right()),
            p.y.clamp(self.top(), self.bottom()),
        )
    }
}

/// Clip segment `a -> b` to the boundary of the rectangle and return the
/// point at which it exits the rectangle when walking from an interior point
/// `from`.  This version is symmetric for center-to-border edges: it computes
/// both intersections and returns the one nearest to `toward`.
pub fn clip_endpoint_to_rect(from: Point, toward: Point, rect: &Rect) -> Point {
    let dir = toward - from;
    if dir.length_squared() <= 1e-18 {
        return from;
    }
    let mut best_t: Option<f64> = None;
    // Intersect with the four boundary lines, keep the hit strictly inside the
    // corresponding side and closest to `toward`.
    let half_w = rect.width * 0.5;
    let half_h = rect.height * 0.5;
    let c = rect.center();
    let candidates = [
        if dir.x.abs() > 1e-12 {
            Some((c.x + half_w - from.x) / dir.x)
        } else {
            None
        },
        if dir.x.abs() > 1e-12 {
            Some((c.x - half_w - from.x) / dir.x)
        } else {
            None
        },
        if dir.y.abs() > 1e-12 {
            Some((c.y + half_h - from.y) / dir.y)
        } else {
            None
        },
        if dir.y.abs() > 1e-12 {
            Some((c.y - half_h - from.y) / dir.y)
        } else {
            None
        },
    ];
    for t in candidates.into_iter().flatten() {
        if !(0.0..=1.0).contains(&t) {
            continue;
        }
        let p = from + dir * t;
        if p.x >= rect.left() - 1e-9
            && p.x <= rect.right() + 1e-9
            && p.y >= rect.top() - 1e-9
            && p.y <= rect.bottom() + 1e-9
        {
            if best_t.map(|bt| t > bt).unwrap_or(true) {
                best_t = Some(t);
            }
        }
    }
    match best_t {
        Some(t) => from + dir * t,
        None => {
            // Degenerate (e.g. point exactly on the boundary): project.
            rect.clamp_point(toward)
        }
    }
}

/// Clip the segment between two node centers to the two node boundaries.
/// Falls back to the original centers for degenerate cases.
pub fn clip_segment_to_rects(
    a_center: Point,
    a_rect: &Rect,
    b_center: Point,
    b_rect: &Rect,
) -> (Point, Point) {
    let a = clip_endpoint_to_rect(a_center, b_center, a_rect);
    let b = clip_endpoint_to_rect(b_center, a_center, b_rect);
    (a, b)
}

/// True when segments `p1p2` and `q1q2` intersect at a proper interior point.
pub fn segments_intersect(p1: Point, p2: Point, q1: Point, q2: Point) -> bool {
    let r = p2 - p1;
    let s = q2 - q1;
    let denom = r.cross(s);
    if denom.abs() < 1e-12 {
        return false;
    }
    let qp = q1 - p1;
    let t = qp.cross(s) / denom;
    let u = qp.cross(r) / denom;
    (1e-9..=1.0 - 1e-9).contains(&t) && (1e-9..=1.0 - 1e-9).contains(&u)
}

/// Closest point on segment `a-b` to point `p`.
pub fn closest_point_on_segment(p: Point, a: Point, b: Point) -> Point {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= 1e-18 {
        return a;
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    a + ab * t
}

/// Distance from a point to a polyline.
pub fn distance_point_to_polyline(p: Point, points: &[Point]) -> f64 {
    if points.is_empty() {
        return f64::INFINITY;
    }
    if points.len() == 1 {
        return p.distance(points[0]);
    }
    points
        .windows(2)
        .map(|w| p.distance(closest_point_on_segment(p, w[0], w[1])))
        .fold(f64::INFINITY, f64::min)
}

/// True when segment `a-b` passes through the interior of `rect` (shrunk by
/// `margin`).  Uses the Liang–Barsky clipping test, returning the clipped
/// interval length.
pub fn segment_intersects_rect_interior(a: Point, b: Point, rect: &Rect, margin: f64) -> bool {
    let r = rect.inflate(-margin);
    if r.width <= 0.0 || r.height <= 0.0 {
        return false;
    }
    let d = b - a;
    let mut t0: f64 = 0.0;
    let mut t1: f64 = 1.0;
    let checks = [
        (-d.x, a.x - r.left()),
        (d.x, r.right() - a.x),
        (-d.y, a.y - r.top()),
        (d.y, r.bottom() - a.y),
    ];
    for (p, q) in checks {
        if p.abs() < 1e-12 {
            if q < 0.0 {
                return false;
            }
        } else {
            let t = q / p;
            if p < 0.0 {
                if t > t1 {
                    return false;
                }
                if t > t0 {
                    t0 = t;
                }
            } else {
                if t < t0 {
                    return false;
                }
                if t < t1 {
                    t1 = t;
                }
            }
        }
    }
    t1 - t0 > 1e-9
}

/// Compute the center and size of the bounding box of a rectangle's points.
pub fn bounding_rect(points: &[Point]) -> Option<Rect> {
    Rect::from_points(points)
}

/// A conservative bounding rectangle for a circle (used by circular/disk layouts).
pub fn circle_bounding_rect(center: Point, radius: f64) -> Rect {
    Rect::from_center(center, 2.0 * radius, 2.0 * radius)
}

/// Convert degrees to radians.
#[inline]
pub fn deg_to_rad(deg: f64) -> f64 {
    deg.to_radians()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rect_basics() {
        let r = Rect::new(0.0, 0.0, 10.0, 20.0);
        assert_eq!(r.center(), Point::new(5.0, 10.0));
        assert!(r.contains_point(Point::new(5.0, 5.0)));
        assert!(!r.contains_point(Point::new(10.0, 5.0)));
        assert_eq!(
            r.union(&Rect::new(20.0, 30.0, 10.0, 10.0)),
            Rect::new(0.0, 0.0, 30.0, 40.0)
        );
        assert_eq!(r.inflate(5.0), Rect::new(-5.0, -5.0, 20.0, 30.0));
        assert!(!r.overlaps(&Rect::new(10.0, 0.0, 5.0, 5.0)));
    }

    #[test]
    fn clipping_center_to_border() {
        let r = Rect::from_center(Point::new(0.0, 0.0), 100.0, 40.0);
        let p = clip_endpoint_to_rect(Point::new(0.0, 0.0), Point::new(200.0, 0.0), &r);
        assert!(p.is_approx(Point::new(50.0, 0.0), 1e-9));
        let p2 = clip_endpoint_to_rect(Point::new(0.0, 0.0), Point::new(0.0, 200.0), &r);
        assert!(p2.is_approx(Point::new(0.0, 20.0), 1e-9));
    }

    #[test]
    fn segment_intersection() {
        assert!(segments_intersect(
            Point::new(0.0, 0.0),
            Point::new(10.0, 10.0),
            Point::new(0.0, 10.0),
            Point::new(10.0, 0.0)
        ));
        assert!(!segments_intersect(
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(0.0, 1.0),
            Point::new(10.0, 1.0)
        ));
        let r = Rect::new(2.0, 2.0, 6.0, 6.0);
        assert!(segment_intersects_rect_interior(
            Point::new(0.0, 5.0),
            Point::new(10.0, 5.0),
            &r,
            0.0
        ));
        assert!(!segment_intersects_rect_interior(
            Point::new(0.0, 0.0),
            Point::new(1.0, 1.0),
            &r,
            0.0
        ));
    }
}
