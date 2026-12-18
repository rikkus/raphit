//! Sparse orthogonal / octilinear routing grid, occupancy model and search.
//!
//! The same machinery powers the orthogonal router, the channel router and
//! the octilinear polyline mode:
//!
//! * [`Coords`] stores sorted x/y coordinates (a uniform lattice for the free
//!   orthogonal router, obstacle-free channel lanes for the channel router).
//! * [`Blocked`] holds per-vertex and per-edge obstacle masks (computed once
//!   per routed edge from inflated node rectangles).
//! * [`Occupancy`] records which lattice directions previous routes use.  It
//!   enforces the per-edge separation implied by the lattice spacing: two
//!   routes may not share a lattice edge and may not touch at a corner.  A
//!   straight pass through a vertex that is used perpendicularly by another
//!   route is a proper crossing and is charged `crossing_cost`.
//! * [`astar_search`] runs A* over `(vertex, last_direction)` states with
//!   bend, crossing and (in soft fallback mode) node-overlap costs plus
//!   monotonic path restrictions.
//! * [`pattern_search`] is the channel router's high-performance pattern
//!   search: it enumerates L / Z / U patterns over the channel grid instead of
//!   running the full A*.
//!
//! Endpoint connections are represented by [`Connector`]s: a path from a
//! border port to a grid vertex (or the reverse), clipped against obstacles
//! and annotated with direction, cost and validity.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::geometry::{Point, Rect};
use crate::options::{LayoutOptions, MonotonicRestriction, RoutingOptimization};

use super::common::{
    clean_route, is_orthogonal_route, monotonic_sign, restricts_horizontal, restricts_vertical,
    segment_hits_open_rect, Distances, Side,
};

/// 8-direction encoding: N, NE, E, SE, S, SW, W, NW.
pub const DIRS8: [(i32, i32); 8] = [
    (0, -1),
    (1, -1),
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
];

#[inline]
pub fn opp_dir(d: u8) -> u8 {
    (d + 4) % 8
}

#[inline]
pub fn dir_bit(d: u8) -> u8 {
    1u8 << d
}

#[inline]
pub fn even_dirs() -> [u8; 4] {
    [0, 2, 4, 6]
}

/// Direction of an axis-aligned or 45-degree segment (`None` otherwise).
pub fn dir8_of_delta(dx: f64, dy: f64) -> Option<u8> {
    let eps = 1e-9;
    if dx.abs() <= eps && dy.abs() <= eps {
        return None;
    }
    if dx.abs() <= eps {
        return Some(if dy > 0.0 { 4 } else { 0 });
    }
    if dy.abs() <= eps {
        return Some(if dx > 0.0 { 2 } else { 6 });
    }
    if (dx.abs() - dy.abs()).abs() <= 1e-6 * dx.abs().max(dy.abs()).max(1.0) {
        return Some(if dx > 0.0 {
            if dy > 0.0 {
                3
            } else {
                1
            }
        } else if dy > 0.0 {
            5
        } else {
            7
        });
    }
    None
}

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------

/// Sorted coordinate lists of a routing grid.
#[derive(Clone, Debug, Default)]
pub struct Coords {
    pub xs: Vec<f64>,
    pub ys: Vec<f64>,
}

impl Coords {
    pub fn new(xs: Vec<f64>, ys: Vec<f64>) -> Self {
        Self { xs, ys }
    }

    #[inline]
    pub fn nx(&self) -> usize {
        self.xs.len()
    }
    #[inline]
    pub fn ny(&self) -> usize {
        self.ys.len()
    }
    #[inline]
    pub fn vertex_count(&self) -> usize {
        self.xs.len() * self.ys.len()
    }
    #[inline]
    pub fn cell_count(&self) -> usize {
        self.xs.len().saturating_sub(1) * self.ys.len().saturating_sub(1)
    }
    #[inline]
    pub fn vertex(&self, ix: usize, iy: usize) -> usize {
        iy * self.xs.len() + ix
    }
    #[inline]
    pub fn vertex_xy(&self, v: usize) -> (usize, usize) {
        let nx = self.xs.len();
        (v % nx, v / nx)
    }
    #[inline]
    pub fn point(&self, v: usize) -> Point {
        let nx = self.xs.len();
        Point::new(self.xs[v % nx], self.ys[v / nx])
    }
    #[inline]
    pub fn point_xy(&self, ix: usize, iy: usize) -> Point {
        Point::new(self.xs[ix], self.ys[iy])
    }

    /// Index of the first x >= `x - eps`.
    pub fn x_ge(&self, x: f64, eps: f64) -> Option<usize> {
        let i = self.xs.partition_point(|c| *c < x - eps);
        if i < self.xs.len() {
            Some(i)
        } else {
            None
        }
    }
    /// Index of the last x <= `x + eps`.
    pub fn x_le(&self, x: f64, eps: f64) -> Option<usize> {
        let i = self.xs.partition_point(|c| *c <= x + eps);
        if i == 0 {
            None
        } else {
            Some(i - 1)
        }
    }
    pub fn y_ge(&self, y: f64, eps: f64) -> Option<usize> {
        let i = self.ys.partition_point(|c| *c < y - eps);
        if i < self.ys.len() {
            Some(i)
        } else {
            None
        }
    }
    pub fn y_le(&self, y: f64, eps: f64) -> Option<usize> {
        let i = self.ys.partition_point(|c| *c <= y + eps);
        if i == 0 {
            None
        } else {
            Some(i - 1)
        }
    }

    /// The `k` coordinate indices closest to `target` (sorted by distance,
    /// ties by index).
    pub fn nearest_indices(vals: &[f64], target: f64, k: usize) -> Vec<usize> {
        if vals.is_empty() || k == 0 {
            return Vec::new();
        }
        let pos = vals.partition_point(|c| *c < target);
        let mut lo = pos as isize - 1;
        let mut hi = pos as isize;
        let mut out = Vec::with_capacity(k);
        while out.len() < k && (lo >= 0 || hi < vals.len() as isize) {
            if lo < 0 {
                out.push(hi as usize);
                hi += 1;
            } else if hi >= vals.len() as isize {
                out.push(lo as usize);
                lo -= 1;
            } else {
                let dl = (target - vals[lo as usize]).abs();
                let dh = (vals[hi as usize] - target).abs();
                if dl <= dh {
                    out.push(lo as usize);
                    lo -= 1;
                } else {
                    out.push(hi as usize);
                    hi += 1;
                }
            }
        }
        out
    }

    pub fn bounds(&self) -> Rect {
        let x0 = self.xs.first().copied().unwrap_or(0.0);
        let x1 = self.xs.last().copied().unwrap_or(0.0);
        let y0 = self.ys.first().copied().unwrap_or(0.0);
        let y1 = self.ys.last().copied().unwrap_or(0.0);
        Rect::new(x0, y0, x1 - x0, y1 - y0)
    }

    pub fn contains(&self, p: Point, eps: f64) -> bool {
        let b = self.bounds();
        p.x >= b.left() - eps
            && p.x <= b.right() + eps
            && p.y >= b.top() - eps
            && p.y <= b.bottom() + eps
    }
}

// ---------------------------------------------------------------------------
// Blocked masks
// ---------------------------------------------------------------------------

/// Per-vertex / per-lattice-edge obstacle masks.
#[derive(Clone, Debug, Default)]
pub struct Blocked {
    pub nx: usize,
    pub ny: usize,
    /// `iy * nx + ix`
    pub v: Vec<bool>,
    /// Horizontal edge `(ix,iy)-(ix+1,iy)`: `iy * (nx-1) + ix`
    pub h: Vec<bool>,
    /// Vertical edge `(ix,iy)-(ix,iy+1)`: `iy * nx + ix`
    pub vert: Vec<bool>,
    /// Diagonal `\` `(ix,iy)-(ix+1,iy+1)`: `iy * (nx-1) + ix`
    pub d1: Vec<bool>,
    /// Diagonal `/` `(ix,iy+1)-(ix+1,iy)`: `iy * (nx-1) + ix`
    pub d2: Vec<bool>,
}

impl Blocked {
    pub fn none(nx: usize, ny: usize) -> Self {
        Self {
            nx,
            ny,
            v: vec![false; nx * ny],
            h: vec![false; (nx.saturating_sub(1)) * ny],
            vert: vec![false; nx * (ny.saturating_sub(1))],
            d1: vec![false; (nx.saturating_sub(1)) * (ny.saturating_sub(1))],
            d2: vec![false; (nx.saturating_sub(1)) * (ny.saturating_sub(1))],
        }
    }

    #[inline]
    pub fn vertex_blocked(&self, ix: usize, iy: usize) -> bool {
        self.v[iy * self.nx + ix]
    }
    #[inline]
    pub fn h_blocked(&self, ix: usize, iy: usize) -> bool {
        self.h[iy * (self.nx - 1) + ix]
    }
    #[inline]
    pub fn v_blocked(&self, ix: usize, iy: usize) -> bool {
        self.vert[iy * self.nx + ix]
    }
    #[inline]
    pub fn d1_blocked(&self, ix: usize, iy: usize) -> bool {
        self.d1[iy * (self.nx - 1) + ix]
    }
    #[inline]
    pub fn d2_blocked(&self, ix: usize, iy: usize) -> bool {
        self.d2[iy * (self.nx - 1) + ix]
    }
}

/// Build blocked masks for `coords` from inflated obstacle rectangles.
///
/// Boundary clearance is legal: a vertex or segment is blocked only it if
/// enters the *open* interior of an inflated rectangle.  The diagonal masks
/// additionally apply a corner-cut rule (a diagonal may not cut through a
/// cell whose adjacent orthogonal edges are blocked).
pub fn build_blocked(coords: &Coords, obstacles: &[Rect], with_diagonals: bool) -> Blocked {
    let nx = coords.nx();
    let ny = coords.ny();
    let mut b = Blocked::none(nx, ny);
    if nx < 2 || ny < 2 {
        return b;
    }
    let eps = 1e-7;
    for rect in obstacles {
        if !rect.is_finite() || rect.width <= 0.0 || rect.height <= 0.0 {
            continue;
        }
        let l = rect.left();
        let r = rect.right();
        let t = rect.top();
        let bt = rect.bottom();

        // Vertices strictly inside.
        let i0 = coords.xs.partition_point(|x| *x <= l + eps);
        let i1 = coords.xs.partition_point(|x| *x < r - eps);
        let j0 = coords.ys.partition_point(|y| *y <= t + eps);
        let j1 = coords.ys.partition_point(|y| *y < bt - eps);
        for j in j0..j1 {
            for i in i0..i1 {
                b.v[j * nx + i] = true;
            }
        }

        // Horizontal edges crossing the open rect.
        let hi0 = coords.xs.partition_point(|x| *x <= l + eps);
        let hi1 = coords.xs.partition_point(|x| *x < r - eps);
        let ei0 = hi0.saturating_sub(1);
        let ei1 = hi1.min(nx - 1);
        for j in j0..j1 {
            for i in ei0..ei1 {
                if coords.xs[i + 1] > l + eps && coords.xs[i] < r - eps {
                    b.h[j * (nx - 1) + i] = true;
                }
            }
        }

        // Vertical edges crossing the open rect.
        let vi0 = coords.xs.partition_point(|x| *x <= l + eps);
        let vi1 = coords.xs.partition_point(|x| *x < r - eps);
        let vj0 = coords.ys.partition_point(|y| *y <= t + eps);
        let vj1 = coords.ys.partition_point(|y| *y < bt - eps);
        let ej0 = vj0.saturating_sub(1);
        let ej1 = vj1.min(ny - 1);
        for i in vi0..vi1 {
            for j in ej0..ej1 {
                if coords.ys[j + 1] > t + eps && coords.ys[j] < bt - eps {
                    b.vert[j * nx + i] = true;
                }
            }
        }

        if with_diagonals && nx >= 2 && ny >= 2 {
            let ci0 = coords
                .xs
                .partition_point(|x| *x <= l + eps)
                .saturating_sub(1);
            let ci1 = coords.xs.partition_point(|x| *x < r - eps).min(nx - 1);
            let cj0 = coords
                .ys
                .partition_point(|y| *y <= t + eps)
                .saturating_sub(1);
            let cj1 = coords.ys.partition_point(|y| *y < bt - eps).min(ny - 1);
            let cw = nx - 1;
            for j in cj0..cj1 {
                for i in ci0..ci1 {
                    // cell (i,j): corners TL=(i,j), TR=(i+1,j), BL=(i,j+1), BR=(i+1,j+1)
                    let p_tl = coords.point_xy(i, j);
                    let p_tr = coords.point_xy(i + 1, j);
                    let p_bl = coords.point_xy(i, j + 1);
                    let p_br = coords.point_xy(i + 1, j + 1);
                    if segment_hits_open_rect(p_tl, p_br, rect, eps) {
                        b.d1[j * cw + i] = true;
                    }
                    if segment_hits_open_rect(p_bl, p_tr, rect, eps) {
                        b.d2[j * cw + i] = true;
                    }
                }
            }
        }
    }

    if with_diagonals && nx >= 2 && ny >= 2 {
        let cw = nx - 1;
        for j in 0..ny - 1 {
            for i in 0..nx - 1 {
                let cell = j * cw + i;
                // "\" uses top and right edges of the cell.
                if b.h[j * cw + i] || b.vert[j * nx + i + 1] {
                    b.d1[cell] = true;
                }
                // "/" uses bottom and left edges of the cell.
                if b.h[(j + 1) * cw + i] || b.vert[j * nx + i] {
                    b.d2[cell] = true;
                }
            }
        }
    }
    b
}

// ---------------------------------------------------------------------------
// Cost model and monotonic rules
// ---------------------------------------------------------------------------

/// Weights used by the path search.  The raw option values are scaled so
/// that a bend / crossing is comparable to a short detour (one bend ~ 12
/// length units by default) while `node_overlap_cost` remains dominant.
#[derive(Clone, Debug)]
pub struct CostModel {
    pub bend: f64,
    pub crossing: f64,
    pub overlap: f64,
    pub prefer_center: f64,
    pub octi_segment_length: f64,
    pub grid_penalty: f64,
    pub node_overlap_cost: f64,
}

impl CostModel {
    pub fn from_options(options: &LayoutOptions) -> Self {
        let r = &options.routing;
        let unit = 12.0;
        let mut bend = r.bend_cost.max(0.0) * unit;
        let mut crossing = r.crossing_cost.max(0.0) * unit;
        match r.optimization {
            RoutingOptimization::Balanced => {}
            RoutingOptimization::MinimizeBends => {
                bend *= 2.5;
                crossing *= 0.8;
            }
            RoutingOptimization::MinimizeCrossings => {
                bend *= 0.6;
                crossing *= 3.0;
            }
        }
        if !bend.is_finite() {
            bend = 0.0;
        }
        if !crossing.is_finite() {
            crossing = 0.0;
        }
        let node_overlap_cost = if r.node_overlap_cost.is_finite() {
            r.node_overlap_cost.max(0.0)
        } else {
            100.0
        };
        let prefer_center = if r.prefer_center.is_finite() {
            r.prefer_center.clamp(0.0, 1.0)
        } else {
            0.5
        };
        let octi = if r.octilinear_segment_length.is_finite() {
            r.octilinear_segment_length.max(0.0)
        } else {
            0.0
        };
        let grid_penalty = if r.grid { 500.0 } else { 0.0 };
        Self {
            bend,
            crossing,
            overlap: node_overlap_cost * 2.0,
            prefer_center,
            octi_segment_length: octi,
            grid_penalty,
            node_overlap_cost,
        }
    }
}

/// Monotonic path restrictions resolved against the source/target centres.
#[derive(Clone, Debug)]
pub struct MonotonicRules {
    /// Allowed horizontal sign: +1 east, -1 west, `None` unrestricted.
    pub horizontal: Option<i8>,
    /// Allowed vertical sign: +1 south, -1 north, `None` unrestricted.
    pub vertical: Option<i8>,
    pub start_allowed: [bool; 4],
    pub end_allowed: [bool; 4],
}

impl MonotonicRules {
    pub fn unrestricted() -> Self {
        Self {
            horizontal: None,
            vertical: None,
            start_allowed: [true; 4],
            end_allowed: [true; 4],
        }
    }

    pub fn from_options(options: &LayoutOptions, source: Point, target: Point) -> Self {
        let m = options.routing.monotonic;
        if m == MonotonicRestriction::None {
            return Self::unrestricted();
        }
        let dx = target.x - source.x;
        let dy = target.y - source.y;
        let h_active = restricts_horizontal(m);
        let v_active = restricts_vertical(m);
        let h_sign = monotonic_sign(h_active, dx, 1e-6);
        let v_sign = monotonic_sign(v_active, dy, 1e-6);
        let mut start = [true; 4];
        let mut end = [true; 4];
        match m {
            MonotonicRestriction::Horizontal => {
                if let Some(s) = h_sign {
                    start = [false; 4];
                    end = [false; 4];
                    if s > 0 {
                        start[Side::Right.index()] = true;
                        end[Side::Left.index()] = true;
                    } else {
                        start[Side::Left.index()] = true;
                        end[Side::Right.index()] = true;
                    }
                }
            }
            MonotonicRestriction::Vertical => {
                if let Some(s) = v_sign {
                    start = [false; 4];
                    end = [false; 4];
                    if s > 0 {
                        start[Side::Bottom.index()] = true;
                        end[Side::Top.index()] = true;
                    } else {
                        start[Side::Top.index()] = true;
                        end[Side::Bottom.index()] = true;
                    }
                }
            }
            MonotonicRestriction::Both | MonotonicRestriction::None => {}
        }
        Self {
            horizontal: if h_active { h_sign } else { None },
            vertical: if v_active { v_sign } else { None },
            start_allowed: start,
            end_allowed: end,
        }
    }

    pub fn inactive(&self) -> bool {
        self.horizontal.is_none()
            && self.vertical.is_none()
            && self.start_allowed.iter().all(|b| *b)
            && self.end_allowed.iter().all(|b| *b)
    }

    pub fn direction_allowed(&self, d: u8) -> bool {
        let (dx, dy) = DIRS8[d as usize];
        if dx > 0 && self.horizontal == Some(-1) {
            return false;
        }
        if dx < 0 && self.horizontal == Some(1) {
            return false;
        }
        if dy > 0 && self.vertical == Some(-1) {
            return false;
        }
        if dy < 0 && self.vertical == Some(1) {
            return false;
        }
        true
    }

    pub fn source_connector_allowed(&self, c: &Connector) -> bool {
        if !self.start_allowed[c.side.index()] {
            return false;
        }
        connector_dirs(c).iter().all(|d| self.direction_allowed(*d))
    }

    pub fn target_connector_allowed(&self, c: &Connector) -> bool {
        if !self.end_allowed[c.side.index()] {
            return false;
        }
        connector_dirs(c)
            .iter()
            .all(|d| self.direction_allowed(opp_dir(*d)))
    }
}

pub fn connector_dirs(c: &Connector) -> Vec<u8> {
    let mut out = Vec::new();
    for w in c.points.windows(2) {
        if let Some(d) = dir8_of_delta(w[1].x - w[0].x, w[1].y - w[0].y) {
            out.push(d);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Connectors
// ---------------------------------------------------------------------------

/// A legal connection from a border port to a grid vertex (or vice versa).
#[derive(Clone, Debug)]
pub struct Connector {
    /// Border point, intermediate bends, grid vertex.
    pub points: Vec<Point>,
    /// Grid vertex index (last point).
    pub vertex: usize,
    /// Direction of travel when coming *from* the border into the vertex.
    pub arrival: u8,
    /// Direction of travel leaving the vertex towards the border
    /// (`opp_dir(arrival)`; convenience for target connectors).
    pub leave: u8,
    /// Length + bends + port/offset/stub/grid penalties.
    pub cost: f64,
    /// Border port point.
    pub port: Point,
    pub node: usize,
    pub side: Side,
    /// Actual first-segment length (distance from border to the first bend or
    /// grid vertex).
    pub stub: f64,
    /// Whether the connector is clear of all obstacle rectangles.
    pub valid: bool,
    /// Whether all interior/bend points lie on grid coordinates.
    pub grid_aligned: bool,
}

impl Connector {
    /// Segments of the connector (border to vertex).
    pub fn segments(&self) -> impl Iterator<Item = (Point, Point)> + '_ {
        self.points.windows(2).map(|w| (w[0], w[1]))
    }

    /// Length of the connector path.
    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| w[0].distance(w[1])).sum()
    }
}

fn is_grid_point(p: Point, spacing: f64) -> bool {
    if spacing <= 0.0 {
        return true;
    }
    let rx = (p.x / spacing).round() * spacing;
    let ry = (p.y / spacing).round() * spacing;
    (rx - p.x).abs() <= 1e-5 * spacing.max(1.0) && (ry - p.y).abs() <= 1e-5 * spacing.max(1.0)
}

fn connector_bends(points: &[Point]) -> usize {
    let mut last: Option<u8> = None;
    let mut bends = 0usize;
    for w in points.windows(2) {
        if let Some(d) = dir8_of_delta(w[1].x - w[0].x, w[1].y - w[0].y) {
            if let Some(prev) = last {
                if prev != d {
                    bends += 1;
                }
            }
            last = Some(d);
        }
    }
    bends
}

fn dir_between(a: Point, b: Point) -> Option<u8> {
    dir8_of_delta(b.x - a.x, b.y - a.y)
}

/// Parameters for [`generate_connectors`].
pub struct ConnectorRequest<'a> {
    pub coords: &'a Coords,
    pub blocked: Option<&'a Blocked>,
    pub obstacles: &'a [Rect],
    pub distances: &'a Distances,
    pub cost: &'a CostModel,
    pub node: usize,
    pub side: Side,
    pub port: Point,
    pub port_penalty: f64,
    pub extra_penalty: f64,
    /// Requested minimum first/last segment length (desired stub).
    pub stub: f64,
    /// Node rectangle (for aligned first-segment length checks).
    pub node_rect: Rect,
}

/// Generate candidate connectors from a port to the grid for one stub length.
pub fn generate_connectors(req: &ConnectorRequest) -> Vec<Connector> {
    let coords = req.coords;
    let nx = coords.nx();
    let ny = coords.ny();
    if nx == 0 || ny == 0 {
        return Vec::new();
    }
    let eps = 1e-7;
    let spacing = req.distances.grid_spacing;
    let (ox, oy) = req.side.outward();
    let p0 = req.port;
    let mut out: Vec<Connector> = Vec::new();

    let mut emit = |points: Vec<Point>, vertex: usize, vertex_expected: Point| {
        let pts = clean_route(&points);
        if pts.len() < 2 {
            return;
        }
        let first = *pts.first().unwrap();
        let last = *pts.last().unwrap();
        if first.distance(p0) > 1e-6 {
            return;
        }
        if last.distance(vertex_expected) > 1e-6 {
            return;
        }
        // All non-border points must be inside the grid.
        if pts.iter().skip(1).any(|p| !coords.contains(*p, 1e-6)) {
            return;
        }
        let mut arrival = 0u8;
        for w in pts.windows(2) {
            if let Some(d) = dir_between(w[0], w[1]) {
                arrival = d;
            }
        }
        let mut length = 0.0;
        for w in pts.windows(2) {
            length += w[0].distance(w[1]);
        }
        let valid = !pts.windows(2).any(|w| {
            req.obstacles
                .iter()
                .any(|r| segment_hits_open_rect(w[0], w[1], r, eps))
        }) && req
            .blocked
            .map(|b| !b.vertex_blocked(vertex % nx, vertex / nx))
            .unwrap_or(true);
        let grid_aligned =
            !req.distances.grid || pts.iter().skip(1).all(|p| is_grid_point(*p, spacing));
        let bends = connector_bends(&pts);
        // A tiny length-dependent tie-break prefers short endpoint connectors
        // when several connector/lattice combinations have exactly the same
        // total length and bend count.
        let mut cost =
            length * 1.01 + req.port_penalty + req.extra_penalty + bends as f64 * req.cost.bend;
        if req.distances.grid && !grid_aligned {
            cost += req.cost.grid_penalty;
        }
        let stub = if pts.len() >= 2 {
            pts[0].distance(pts[1])
        } else {
            0.0
        };
        out.push(Connector {
            points: pts,
            vertex,
            arrival,
            leave: opp_dir(arrival),
            cost,
            port: p0,
            node: req.node,
            side: req.side,
            stub,
            valid,
            grid_aligned,
        });
    };

    // --- Straight-to-grid connector for grid-aligned tangent coordinates ---
    if req.side.is_horizontal() {
        let tangent_idx = coords
            .ys
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - p0.y).abs().total_cmp(&(b.1 - p0.y).abs()))
            .filter(|(_, y)| (**y - p0.y).abs() <= 1e-6)
            .map(|(i, _)| i);
        if let Some(j) = tangent_idx {
            let target = match req.side {
                Side::Right => coords.x_ge(p0.x + req.stub - 1e-6, eps),
                Side::Left => coords.x_le(p0.x - req.stub + 1e-6, eps),
                _ => None,
            };
            if let Some(ix) = target {
                let vp = coords.point_xy(ix, j);
                emit(vec![p0, vp], coords.vertex(ix, j), vp);
            }
        }
    } else {
        let tangent_idx = coords
            .xs
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - p0.x).abs().total_cmp(&(b.1 - p0.x).abs()))
            .filter(|(_, x)| (**x - p0.x).abs() <= 1e-6)
            .map(|(i, _)| i);
        if let Some(i) = tangent_idx {
            let target = match req.side {
                Side::Bottom => coords.y_ge(p0.y + req.stub - 1e-6, eps),
                Side::Top => coords.y_le(p0.y - req.stub + 1e-6, eps),
                _ => None,
            };
            if let Some(iy) = target {
                let vp = coords.point_xy(i, iy);
                emit(vec![p0, vp], coords.vertex(i, iy), vp);
            }
        }
    }

    // --- General connectors via a stub point q and a lattice L-shape ---
    let q = Point::new(p0.x + ox * req.stub, p0.y + oy * req.stub);
    if !q.is_finite() || !coords.contains(q, 1e-6) {
        return out;
    }
    let slack = 1e-6;

    if req.side.is_horizontal() {
        // Outward grid columns.
        let cols: Vec<usize> = match req.side {
            Side::Right => {
                let start = coords.x_ge(q.x - slack, eps).unwrap_or(nx);
                (start..nx.min(start + 4)).collect()
            }
            Side::Left => {
                let end = coords.x_le(q.x + slack, eps);
                match end {
                    Some(e) => (e.saturating_sub(3)..=e).rev().collect(),
                    None => Vec::new(),
                }
            }
            _ => Vec::new(),
        };
        let rows = Coords::nearest_indices(&coords.ys, q.y, 3);
        for &ix in &cols {
            let xc = coords.xs[ix];
            for &iy in &rows {
                let yr = coords.ys[iy];
                let vp = coords.point_xy(ix, iy);
                let vidx = coords.vertex(ix, iy);
                // Path A: continue horizontally to xc, then vertically.
                emit(vec![p0, q, Point::new(xc, q.y), vp], vidx, vp);
                // Path B: vertically first, then horizontally to xc.
                emit(vec![p0, q, Point::new(q.x, yr), vp], vidx, vp);
            }
        }
    } else {
        // Outward grid rows.
        let rows: Vec<usize> = match req.side {
            Side::Bottom => {
                let start = coords.y_ge(q.y - slack, eps).unwrap_or(ny);
                (start..ny.min(start + 4)).collect()
            }
            Side::Top => {
                let end = coords.y_le(q.y + slack, eps);
                match end {
                    Some(e) => (e.saturating_sub(3)..=e).rev().collect(),
                    None => Vec::new(),
                }
            }
            _ => Vec::new(),
        };
        let cols = Coords::nearest_indices(&coords.xs, q.x, 3);
        for &iy in &rows {
            let yc = coords.ys[iy];
            for &ix in &cols {
                let xr = coords.xs[ix];
                let vp = coords.point_xy(ix, iy);
                let vidx = coords.vertex(ix, iy);
                // Path A: continue vertically to yc, then horizontally.
                emit(vec![p0, q, Point::new(q.x, yc), vp], vidx, vp);
                // Path B: horizontally first, then vertically to yc.
                emit(vec![p0, q, Point::new(xr, q.y), vp], vidx, vp);
            }
        }
    }

    out
}

/// Free-point connectors used by `route_through_existing_bends`: connect an
/// arbitrary waypoint to the closest grid vertices with a short orthogonal
/// L-shaped connector.  For a waypoint that coincides with a grid vertex,
/// zero-length connectors are returned (one per possible initial direction)
/// so the search may leave the waypoint in any direction without a spurious
/// bend.
pub fn free_point_connectors(
    coords: &Coords,
    blocked: Option<&Blocked>,
    obstacles: &[Rect],
    distances: &Distances,
    cost: &CostModel,
    point: Point,
) -> Vec<Connector> {
    let nx = coords.nx();
    let ny = coords.ny();
    if nx == 0 || ny == 0 || !point.is_finite() {
        return Vec::new();
    }
    let eps = 1e-7;
    let spacing = distances.grid_spacing;
    let mut out: Vec<Connector> = Vec::new();

    // Exact grid vertex?
    let exact_x = coords
        .xs
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - point.x).abs().total_cmp(&(b.1 - point.x).abs()))
        .filter(|(_, x)| (**x - point.x).abs() <= 1e-6)
        .map(|(i, _)| i);
    let exact_y = coords
        .ys
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - point.y).abs().total_cmp(&(b.1 - point.y).abs()))
        .filter(|(_, y)| (**y - point.y).abs() <= 1e-6)
        .map(|(i, _)| i);
    if let (Some(ix), Some(iy)) = (exact_x, exact_y) {
        let v = coords.vertex(ix, iy);
        let valid = !obstacles
            .iter()
            .any(|r| point_in_open_obstacle(point, r, eps))
            && blocked.map(|b| !b.vertex_blocked(ix, iy)).unwrap_or(true);
        for d in [0u8, 2, 4, 6] {
            out.push(Connector {
                points: vec![point],
                vertex: v,
                arrival: d,
                leave: opp_dir(d),
                cost: 0.0,
                port: point,
                node: usize::MAX,
                side: Side::Right,
                stub: 0.0,
                valid,
                grid_aligned: true,
            });
        }
        return out;
    }

    if !coords.contains(point, 1e-6) {
        return out;
    }
    let cols = Coords::nearest_indices(&coords.xs, point.x, 3);
    let rows = Coords::nearest_indices(&coords.ys, point.y, 3);
    let mut emit = |raw: Vec<Point>, ix: usize, iy: usize| {
        let pts = clean_route(&raw);
        if pts.len() < 2 {
            return;
        }
        let vp = coords.point_xy(ix, iy);
        if pts.last().map(|p| p.distance(vp) > 1e-6).unwrap_or(true) {
            return;
        }
        let mut arrival = 0u8;
        let mut length = 0.0;
        for w in pts.windows(2) {
            length += w[0].distance(w[1]);
            if let Some(d) = dir_between(w[0], w[1]) {
                arrival = d;
            }
        }
        let valid = !pts.windows(2).any(|w| {
            obstacles
                .iter()
                .any(|r| segment_hits_open_rect(w[0], w[1], r, eps))
        }) && blocked.map(|b| !b.vertex_blocked(ix, iy)).unwrap_or(true);
        let grid_aligned =
            !distances.grid || pts.iter().skip(1).all(|p| is_grid_point(*p, spacing));
        let bends = connector_bends(&pts);
        let mut c = length * 1.01 + bends as f64 * cost.bend;
        if distances.grid && !grid_aligned {
            c += cost.grid_penalty;
        }
        out.push(Connector {
            points: pts,
            vertex: coords.vertex(ix, iy),
            arrival,
            leave: opp_dir(arrival),
            cost: c,
            port: point,
            node: usize::MAX,
            side: Side::Right,
            stub: 0.0,
            valid,
            grid_aligned,
        });
    };
    for &ix in &cols {
        for &iy in &rows {
            emit(
                vec![
                    point,
                    Point::new(coords.xs[ix], point.y),
                    coords.point_xy(ix, iy),
                ],
                ix,
                iy,
            );
            emit(
                vec![
                    point,
                    Point::new(point.x, coords.ys[iy]),
                    coords.point_xy(ix, iy),
                ],
                ix,
                iy,
            );
        }
    }
    out
}

fn point_in_open_obstacle(p: Point, r: &Rect, eps: f64) -> bool {
    p.x > r.left() + eps && p.x < r.right() - eps && p.y > r.top() + eps && p.y < r.bottom() - eps
}

/// True when a connector shares a border port or a collinear connector segment
/// with a previously routed edge.  Crossing a connector perpendicularly is
/// allowed (it is an ordinary crossing); collinear overlap is not.
pub fn connector_conflicts(occ: &Occupancy, c: &Connector) -> bool {
    for &(node, port) in &occ.used_ports {
        if node == c.node && port.distance(c.port) < 0.5 {
            return true;
        }
    }
    for w in c.points.windows(2) {
        for &(a, b) in &occ.connector_segments {
            if segments_collinear_overlap(w[0], w[1], a, b) {
                return true;
            }
        }
    }
    false
}

/// True when two axis-aligned segments are collinear and overlap for a
/// positive length.
pub fn segments_collinear_overlap(a1: Point, a2: Point, b1: Point, b2: Point) -> bool {
    let eps = 1e-6;
    let a_h = (a1.y - a2.y).abs() <= eps;
    let b_h = (b1.y - b2.y).abs() <= eps;
    let a_v = (a1.x - a2.x).abs() <= eps;
    let b_v = (b1.x - b2.x).abs() <= eps;
    if a_h && b_h && (a1.y - b1.y).abs() <= eps {
        let (alo, ahi) = (a1.x.min(a2.x), a1.x.max(a2.x));
        let (blo, bhi) = (b1.x.min(b2.x), b1.x.max(b2.x));
        return (ahi - alo) > eps && (bhi - blo) > eps && (ahi.min(bhi) - alo.max(blo)) > eps;
    }
    if a_v && b_v && (a1.x - b1.x).abs() <= eps {
        let (alo, ahi) = (a1.y.min(a2.y), a1.y.max(a2.y));
        let (blo, bhi) = (b1.y.min(b2.y), b1.y.max(b2.y));
        return (ahi - alo) > eps && (bhi - blo) > eps && (ahi.min(bhi) - alo.max(blo)) > eps;
    }
    false
}

/// Filter, deduplicate and sort candidate connectors.
pub fn prepare_connectors(
    mut connectors: Vec<Connector>,
    occ: &Occupancy,
    allow_invalid: bool,
    conflict_check: bool,
) -> Vec<Connector> {
    if !allow_invalid {
        connectors.retain(|c| c.valid);
    }
    if conflict_check {
        connectors.retain(|c| !connector_conflicts(occ, c));
    }
    connectors.sort_by(|a, b| a.cost.total_cmp(&b.cost).then(a.vertex.cmp(&b.vertex)));
    // Keep the cheapest connector per (vertex, arrival).
    let mut seen: Vec<(usize, u8)> = Vec::new();
    let mut out = Vec::new();
    for c in connectors {
        let key = (c.vertex, c.arrival);
        if seen.contains(&key) {
            continue;
        }
        seen.push(key);
        out.push(c);
        if out.len() >= 64 {
            break;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Occupancy
// ---------------------------------------------------------------------------

/// A routed lattice path (for occupancy bookkeeping and rerouting).
#[derive(Clone, Debug, Default)]
pub struct RoutedPathData {
    /// Grid vertices from the start connector vertex to the goal connector
    /// vertex (inclusive).
    pub vertices: Vec<usize>,
    /// Travel direction for every consecutive vertex pair.
    pub dirs: Vec<u8>,
    pub start_conn: Option<Connector>,
    pub goal_conn: Option<Connector>,
}

/// Occupancy of the routing grid by previously routed edges.
#[derive(Clone, Debug, Default)]
pub struct Occupancy {
    pub occ: Vec<u8>,
    pub diag: Vec<u8>,
    pub used_ports: Vec<(usize, Point)>,
    pub connector_segments: Vec<(Point, Point)>,
}

impl Occupancy {
    pub fn new(coords: &Coords) -> Self {
        Self {
            occ: vec![0u8; coords.vertex_count()],
            diag: vec![0u8; coords.cell_count()],
            used_ports: Vec::new(),
            connector_segments: Vec::new(),
        }
    }

    /// The diagonal-bit representation of a diagonal move.  Returns
    /// `(cell_index, bit)` where bit 1 = `\` and bit 2 = `/`.
    fn diag_info(coords: &Coords, u: usize, d: u8) -> Option<(usize, u8)> {
        let nx = coords.nx();
        let ny = coords.ny();
        if nx < 2 || ny < 2 {
            return None;
        }
        let ux = u % nx;
        let uy = u / nx;
        let cw = nx - 1;
        match d {
            1 => {
                // NE: (ux,uy) -> (ux+1,uy-1): cell (ux, uy-1), "/" bit 2
                if ux + 1 < nx && uy > 0 {
                    Some(((uy - 1) * cw + ux, 2))
                } else {
                    None
                }
            }
            3 => {
                // SE: (ux,uy) -> (ux+1,uy+1): cell (ux,uy), "\" bit 1
                if ux + 1 < nx && uy + 1 < ny {
                    Some((uy * cw + ux, 1))
                } else {
                    None
                }
            }
            5 => {
                // SW: cell (ux-1,uy), "/" bit 2
                if ux > 0 && uy + 1 < ny {
                    Some((uy * cw + ux - 1, 2))
                } else {
                    None
                }
            }
            7 => {
                // NW: cell (ux-1,uy-1), "\" bit 1
                if ux > 0 && uy > 0 {
                    Some(((uy - 1) * cw + ux - 1, 1))
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    fn mark_segment(&mut self, coords: &Coords, u: usize, v: usize, d: u8) {
        if u < self.occ.len() && v < self.occ.len() {
            self.occ[u] |= dir_bit(d);
            self.occ[v] |= dir_bit(opp_dir(d));
        }
        if let Some((cell, bit)) = Self::diag_info(coords, u, d) {
            if cell < self.diag.len() {
                self.diag[cell] |= bit;
            }
        }
    }

    pub fn mark_path(&mut self, coords: &Coords, rp: &RoutedPathData) {
        for k in 0..rp.dirs.len() {
            if k + 1 >= rp.vertices.len() {
                break;
            }
            self.mark_segment(coords, rp.vertices[k], rp.vertices[k + 1], rp.dirs[k]);
        }
        if let Some(c) = &rp.start_conn {
            if c.points.len() >= 2 {
                if let Some(&v) = rp.vertices.first() {
                    if v < self.occ.len() {
                        // connector lies in direction `leave` from the vertex.
                        self.occ[v] |= dir_bit(c.leave);
                    }
                }
            }
            self.used_ports.push((c.node, c.port));
            for w in c.points.windows(2) {
                self.connector_segments.push((w[0], w[1]));
            }
        }
        if let Some(c) = &rp.goal_conn {
            if c.points.len() >= 2 {
                if let Some(&v) = rp.vertices.last() {
                    if v < self.occ.len() {
                        self.occ[v] |= dir_bit(c.leave);
                    }
                }
            }
            self.used_ports.push((c.node, c.port));
            for w in c.points.windows(2) {
                self.connector_segments.push((w[0], w[1]));
            }
        }
    }

    pub fn rebuild(coords: &Coords, paths: &[Option<RoutedPathData>]) -> Self {
        let mut occ = Occupancy::new(coords);
        for p in paths.iter().flatten() {
            occ.mark_path(coords, p);
        }
        occ
    }
}

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
enum SearchGoal {
    None,
    Found { total: f64, state: u32, goal: usize },
}

struct HeapItem {
    f: f64,
    state: u32,
}
impl PartialEq for HeapItem {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f && self.state == other.state
    }
}
impl Eq for HeapItem {}
impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap on f; smaller state id first on ties for deterministic order.
        other
            .f
            .total_cmp(&self.f)
            .then(other.state.cmp(&self.state))
    }
}

/// Parameters for [`astar_search`].
pub struct SearchConfig<'a> {
    pub coords: &'a Coords,
    pub blocked: Option<&'a Blocked>,
    pub occ: &'a Occupancy,
    pub cost: &'a CostModel,
    pub mono: &'a MonotonicRules,
    /// Enables the four diagonal directions and the octile heuristic.
    pub octilinear: bool,
    /// When true blocked vertices/edges are traversed with an overlap penalty
    /// instead of being forbidden.
    pub soft: bool,
    /// Reference line for the prefer-center / space-driven bias.
    pub center_line: Option<(Point, Point)>,
    /// Maximum number of popped states before the search gives up.
    pub max_expansions: usize,
}

/// A complete routing solution for one edge.
#[derive(Clone, Debug)]
pub struct RouteSolution {
    pub route: Vec<Point>,
    pub data: RoutedPathData,
    pub cost: f64,
}

fn edge_blocked(coords: &Coords, b: &Blocked, ix: usize, iy: usize, d: u8) -> bool {
    let nx = coords.nx();
    let ny = coords.ny();
    match d {
        0 => iy > 0 && b.v_blocked(ix, iy - 1),
        2 => ix + 1 < nx && b.h_blocked(ix, iy),
        4 => iy + 1 < ny && b.v_blocked(ix, iy),
        6 => ix > 0 && b.h_blocked(ix - 1, iy),
        1 => ix + 1 < nx && iy > 0 && b.d2_blocked(ix, iy - 1),
        3 => ix + 1 < nx && iy + 1 < ny && b.d1_blocked(ix, iy),
        5 => ix > 0 && iy + 1 < ny && b.d2_blocked(ix - 1, iy),
        7 => ix > 0 && iy > 0 && b.d1_blocked(ix - 1, iy - 1),
        _ => true,
    }
}

fn step_length(coords: &Coords, ix: usize, iy: usize, d: u8) -> f64 {
    let nx = coords.nx();
    let ny = coords.ny();
    let (dx, dy) = DIRS8[d as usize];
    let x0 = coords.xs[ix];
    let y0 = coords.ys[iy];
    let x1 = if dx > 0 {
        coords.xs[(ix + 1).min(nx - 1)]
    } else if dx < 0 {
        coords.xs[ix.saturating_sub(1)]
    } else {
        x0
    };
    let y1 = if dy > 0 {
        coords.ys[(iy + 1).min(ny - 1)]
    } else if dy < 0 {
        coords.ys[iy.saturating_sub(1)]
    } else {
        y0
    };
    (x1 - x0).hypot(y1 - y0)
}

/// Manhattan distance between two grid vertices (in coordinate units).
fn manhattan(_coords: &Coords, a: Point, b: Point) -> f64 {
    (a.x - b.x).abs() + (a.y - b.y).abs()
}

fn octile(a: Point, b: Point) -> f64 {
    let dx = (a.x - b.x).abs();
    let dy = (a.y - b.y).abs();
    dx.max(dy) + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy)
}

fn dist_to_line(p: Point, a: Point, b: Point) -> f64 {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= 1e-12 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// Try to build a route solution from a start connector, lattice path and
/// goal connector.
fn assemble_solution(
    coords: &Coords,
    start: &Connector,
    goal: &Connector,
    states: &[u32],
) -> RouteSolution {
    let mut vertices: Vec<usize> = Vec::with_capacity(states.len());
    let mut dirs: Vec<u8> = Vec::with_capacity(states.len().saturating_sub(1));
    for (k, &sid) in states.iter().enumerate() {
        vertices.push((sid / 8) as usize);
        if k > 0 {
            dirs.push((sid % 8) as u8);
        }
    }
    let mut route: Vec<Point> = start.points.clone();
    for &v in vertices.iter().skip(1) {
        route.push(coords.point(v));
    }
    for &p in goal.points.iter().rev().skip(1) {
        route.push(p);
    }
    route = clean_route(&route);
    // Force exact endpoints (clean_route keeps first/last, but be defensive).
    if let Some(f) = route.first_mut() {
        *f = start.points[0];
    }
    if let Some(l) = route.last_mut() {
        *l = goal.points[0];
    }
    let data = RoutedPathData {
        vertices,
        dirs,
        start_conn: Some(start.clone()),
        goal_conn: Some(goal.clone()),
    };
    RouteSolution {
        route,
        data,
        cost: 0.0,
    }
}

/// Run A* over the routing grid.  Returns `None` when no route was found
/// within the expansion budget.
pub fn astar_search(
    cfg: &SearchConfig,
    starts: &[Connector],
    goals: &[Connector],
) -> Option<RouteSolution> {
    let coords = cfg.coords;
    let nx = coords.nx();
    let ny = coords.ny();
    if nx == 0 || ny == 0 || starts.is_empty() || goals.is_empty() {
        return None;
    }
    let nstates = nx * ny * 8;
    let mut g = vec![f64::INFINITY; nstates];
    let mut parent = vec![u32::MAX; nstates];
    let mut closed = vec![false; nstates];
    let mut heap: BinaryHeap<HeapItem> = BinaryHeap::new();
    let goal_points: Vec<Point> = goals.iter().map(|c| coords.point(c.vertex)).collect();
    let dirs: Vec<u8> = if cfg.octilinear {
        (0..8).collect()
    } else {
        vec![0, 2, 4, 6]
    };
    let center_w = 0.004 * cfg.cost.prefer_center;
    let max_exp = cfg.max_expansions.max(1000);

    let h = |v: usize| -> f64 {
        let p = coords.point(v);
        let mut best = f64::INFINITY;
        for gp in &goal_points {
            let d = if cfg.octilinear {
                octile(p, *gp)
            } else {
                manhattan(coords, p, *gp)
            };
            if d < best {
                best = d;
            }
        }
        if best.is_finite() {
            best
        } else {
            0.0
        }
    };

    for c in starts {
        let v = c.vertex;
        if v >= nx * ny {
            continue;
        }
        if !cfg.soft && c.valid == false {
            continue;
        }
        if let Some(b) = cfg.blocked {
            if !cfg.soft && b.vertex_blocked(v % nx, v / nx) {
                continue;
            }
        }
        if cfg.occ.occ[v] != 0 {
            // A start vertex must be free; otherwise earlier routes occupy it.
            // In soft mode we allow a straight continuation through the
            // occupied vertex (handled by the normal expansion rules).
            if !cfg.soft {
                continue;
            }
            // Even in soft mode only allow starts whose own connector direction
            // does not immediately conflict with a shared edge.
            if cfg.occ.occ[v] & dir_bit(c.leave) != 0 {
                continue;
            }
        }
        let mut g0 = c.cost;
        if !c.valid {
            g0 += cfg.cost.overlap * 8.0;
        }
        let sid = v * 8 + c.arrival as usize;
        if g0 < g[sid] {
            g[sid] = g0;
            parent[sid] = u32::MAX;
            heap.push(HeapItem {
                f: g0 + h(v),
                state: sid as u32,
            });
        }
    }

    let mut best: SearchGoal = SearchGoal::None;
    let mut expansions = 0usize;

    while let Some(item) = heap.pop() {
        let sid = item.state as usize;
        if closed[sid] {
            continue;
        }
        closed[sid] = true;
        expansions += 1;
        if expansions > max_exp {
            break;
        }
        if let SearchGoal::Found { total, .. } = best {
            if item.f >= total - 1e-9 {
                break;
            }
        }
        let v = sid / 8;
        let last_dir = (sid % 8) as u8;
        let ix = v % nx;
        let iy = v / nx;

        // Goal connectors that end at this vertex.
        for (gi, gc) in goals.iter().enumerate() {
            if gc.vertex != v {
                continue;
            }
            if !cfg.soft && gc.valid == false {
                continue;
            }
            // A goal vertex must be unoccupied (no touching at corners).
            if cfg.occ.occ[v] != 0 {
                continue;
            }
            // Refuse a zero-move path whose target connector would retrace
            // the source connector backwards along the same last segment.
            if parent[sid] == u32::MAX && last_dir == gc.arrival && gc.points.len() >= 2 {
                continue;
            }
            let join = if gc.points.len() <= 1 || last_dir == gc.leave {
                0.0
            } else {
                cfg.cost.bend
            };
            let mut total = g[sid] + gc.cost + join;
            if !gc.valid {
                total += cfg.cost.overlap * 8.0;
            }
            if total < best_total(&best) {
                best = SearchGoal::Found {
                    total,
                    state: sid as u32,
                    goal: gi,
                };
            }
        }

        // Expand neighbours.
        for &d in &dirs {
            if d == opp_dir(last_dir) {
                // Never immediately reverse along the edge we just used: that
                // only produces a spur and is always dominated.
                continue;
            }
            if !cfg.mono.direction_allowed(d) {
                continue;
            }
            let (dx, dy) = DIRS8[d as usize];
            let nix = ix as isize + dx as isize;
            let niy = iy as isize + dy as isize;
            if nix < 0 || niy < 0 || nix >= nx as isize || niy >= ny as isize {
                continue;
            }
            let nix = nix as usize;
            let niy = niy as usize;
            let w = niy * nx + nix;
            let wd = w * 8 + d as usize;

            // Occupancy checks for the edge u -> w.
            let occ_u = cfg.occ.occ[v];
            let occ_w = cfg.occ.occ[w];
            // shared lattice edge?
            if occ_u & dir_bit(d) != 0 || occ_w & dir_bit(opp_dir(d)) != 0 {
                continue;
            }
            // Exiting in the same direction as an existing edge from w means a
            // shared next edge / dead end.
            if occ_w & dir_bit(d) != 0 {
                continue;
            }
            let turn = d != last_dir;
            // Turns at occupied vertices are not allowed.  Straight passes are
            // crossings and are charged below.
            if occ_u != 0 {
                if turn {
                    continue;
                }
                // Straight through an occupied vertex: must be perpendicular to
                // whatever occupies it.  If the occupancy has bits along our
                // travel axis they were already caught above / by shared edge.
            }

            // Blocked checks.
            let mut overlap_pen = 0.0;
            let mut is_blocked = false;
            if let Some(b) = cfg.blocked {
                if b.vertex_blocked(nix, niy) || edge_blocked(coords, b, ix, iy, d) {
                    is_blocked = true;
                }
            }
            if is_blocked {
                if !cfg.soft {
                    continue;
                }
                let sl = step_length(coords, ix, iy, d);
                overlap_pen = cfg.cost.overlap * sl.max(1.0);
            }

            let sl = step_length(coords, ix, iy, d);
            let mut add = sl + overlap_pen;
            if turn {
                add += cfg.cost.bend;
            }
            // Crossing at u: if we are passing straight through a vertex that
            // another edge uses perpendicularly.
            if occ_u != 0 {
                let others = occ_u & !dir_bit(opp_dir(last_dir));
                if others != 0 {
                    add += cfg.cost.crossing;
                }
            }
            // Diagonal-diagonal crossing inside a cell.
            if let Some((cell, bit)) = Occupancy::diag_info(coords, v, d) {
                if cell < cfg.occ.diag.len() {
                    let opposite = if bit == 1 { 2 } else { 1 };
                    if cfg.occ.diag[cell] & opposite != 0 {
                        add += cfg.cost.crossing;
                    }
                }
            }
            if cfg.octilinear && dx != 0 && dy != 0 {
                if cfg.cost.octi_segment_length > 0.0 && sl > cfg.cost.octi_segment_length {
                    add += (sl - cfg.cost.octi_segment_length) * 0.6;
                }
            }
            if center_w > 0.0 {
                if let Some((a, b)) = cfg.center_line {
                    let mid = Point::new(
                        (coords.xs[ix] + coords.xs[nix]) * 0.5,
                        (coords.ys[iy] + coords.ys[niy]) * 0.5,
                    );
                    add += center_w * dist_to_line(mid, a, b) * sl;
                }
            }
            let ng = g[sid] + add;
            if ng + 1e-12 < g[wd] {
                g[wd] = ng;
                parent[wd] = sid as u32;
                heap.push(HeapItem {
                    f: ng + h(w),
                    state: wd as u32,
                });
            }
        }
    }

    match best {
        SearchGoal::Found { state, goal, total } => {
            let goal_conn = &goals[goal];
            // Reconstruct state chain.
            let mut rev = Vec::new();
            let mut cur = state;
            let mut guard = 0usize;
            while guard < nstates + 8 {
                rev.push(cur);
                let p = parent[cur as usize];
                if p == u32::MAX {
                    break;
                }
                cur = p;
                guard += 1;
            }
            rev.reverse();
            let start_conn = starts
                .iter()
                .find(|c| (c.vertex * 8 + c.arrival as usize) as u32 == rev[0])
                .cloned();
            let Some(start_conn) = start_conn else {
                return None;
            };
            let mut sol = assemble_solution(coords, &start_conn, goal_conn, &rev);
            sol.cost = total;
            Some(sol)
        }
        SearchGoal::None => None,
    }
}

fn best_total(best: &SearchGoal) -> f64 {
    match best {
        SearchGoal::Found { total, .. } => *total,
        SearchGoal::None => f64::INFINITY,
    }
}

// ---------------------------------------------------------------------------
// Pattern search (channel high-performance path finding)
// ---------------------------------------------------------------------------

/// Evaluate an explicit vertex sequence through the grid for occupancy
/// conflicts and return its additional cost (moves, bends, crossings).
fn evaluate_vertex_path(
    cfg: &SearchConfig,
    verts: &[usize],
    start_leave: u8,
    end_arrive: u8,
    goal_leave: u8,
) -> Option<f64> {
    // Start/goal vertices must be free.
    if verts.is_empty() {
        return None;
    }
    let first = verts[0];
    let last = *verts.last().unwrap();
    if cfg.occ.occ[first] != 0 || cfg.occ.occ[last] != 0 {
        return None;
    }
    let nx = cfg.coords.nx();
    let mut last_dir = start_leave;
    let mut cost = 0.0;
    for k in 0..verts.len().saturating_sub(1) {
        let u = verts[k];
        let w = verts[k + 1];
        let (ux, uy) = (u % nx, u / nx);
        let (wx, wy) = (w % nx, w / nx);
        let dx = wx as isize - ux as isize;
        let dy = wy as isize - uy as isize;
        let d = DIRS8
            .iter()
            .position(|&(a, b)| a == dx as i32 && b == dy as i32)? as u8;
        if d == opp_dir(last_dir) {
            return None;
        }
        if !cfg.mono.direction_allowed(d) {
            return None;
        }
        let occ_u = cfg.occ.occ[u];
        let occ_w = cfg.occ.occ[w];
        if occ_u & dir_bit(d) != 0 || occ_w & dir_bit(opp_dir(d)) != 0 {
            return None;
        }
        if occ_w & dir_bit(d) != 0 {
            return None;
        }
        let turn = d != last_dir;
        if occ_u != 0 {
            if turn {
                return None;
            }
            let others = occ_u & !dir_bit(opp_dir(last_dir));
            if others != 0 {
                cost += cfg.cost.crossing;
            }
        }
        let sl = step_length(cfg.coords, ux, uy, d);
        cost += sl;
        if turn {
            cost += cfg.cost.bend;
        }
        if let Some(b) = cfg.blocked {
            if b.vertex_blocked(wx, wy) || edge_blocked(cfg.coords, b, ux, uy, d) {
                return None;
            }
        }
        last_dir = d;
    }
    let _ = end_arrive;
    if last_dir != goal_leave {
        cost += cfg.cost.bend;
    }
    Some(cost)
}

/// Pattern-based search used by the channel router's high-performance mode.
///
/// Instead of exploring the full state space it tries a fixed family of
/// channel patterns (straight, L, Z via an intermediate column/row, U via an
/// outer channel) for every promising start/goal connector pair.  Bend,
/// crossing and connector costs are evaluated exactly; patterns that conflict
/// with existing occupancy are rejected.
pub fn pattern_search(
    cfg: &SearchConfig,
    starts: &[Connector],
    goals: &[Connector],
) -> Option<RouteSolution> {
    let coords = cfg.coords;
    let nx = coords.nx();
    let ny = coords.ny();
    if nx == 0 || ny == 0 || starts.is_empty() || goals.is_empty() {
        return None;
    }
    let mut s_sorted: Vec<usize> = (0..starts.len()).collect();
    s_sorted.sort_by(|&a, &b| starts[a].cost.total_cmp(&starts[b].cost));
    s_sorted.truncate(16);
    let mut g_sorted: Vec<usize> = (0..goals.len()).collect();
    g_sorted.sort_by(|&a, &b| goals[a].cost.total_cmp(&goals[b].cost));
    g_sorted.truncate(16);

    let mut best: Option<(f64, usize, usize, Vec<usize>)> = None;
    let mut best_by_goal: Vec<Option<f64>> = vec![None; goals.len()];

    for &si in &s_sorted {
        let sc = &starts[si];
        if sc.vertex >= nx * ny {
            continue;
        }
        let (ax, ay) = (sc.vertex % nx, sc.vertex / nx);
        if cfg.occ.occ[sc.vertex] != 0 {
            continue;
        }
        for &gi in &g_sorted {
            let gc = &goals[gi];
            if gc.vertex >= nx * ny {
                continue;
            }
            let (bx, by) = (gc.vertex % nx, gc.vertex / nx);
            let mut patterns: Vec<Vec<(usize, usize)>> = Vec::new();
            if ax == bx && ay == by {
                patterns.push(vec![(ax, ay)]);
            } else {
                if ay == by {
                    let mut p = Vec::new();
                    let (lo, hi) = (ax.min(bx), ax.max(bx));
                    for x in lo..=hi {
                        p.push((x, ay));
                    }
                    if ax > bx {
                        p.reverse();
                    }
                    patterns.push(p);
                }
                if ax == bx {
                    let mut p = Vec::new();
                    let (lo, hi) = (ay.min(by), ay.max(by));
                    for y in lo..=hi {
                        p.push((ax, y));
                    }
                    if ay > by {
                        p.reverse();
                    }
                    patterns.push(p);
                }
                // L patterns.
                if ax != bx && ay != by {
                    patterns.push(vec![(ax, ay), (bx, ay), (bx, by)]);
                    patterns.push(vec![(ax, ay), (ax, by), (bx, by)]);
                }
                // Z patterns through every channel row.
                if ax != bx {
                    for r in 0..ny {
                        let p = vec![(ax, ay), (ax, r), (bx, r), (bx, by)];
                        patterns.push(p);
                    }
                }
                if ay != by {
                    for c in 0..nx {
                        let p = vec![(ax, ay), (c, ay), (c, by), (bx, by)];
                        patterns.push(p);
                    }
                }
            }
            for pat in patterns {
                let mut verts: Vec<usize> = Vec::new();
                let mut prev: Option<(usize, usize)> = None;
                let mut repeated = false;
                for (x, y) in pat {
                    if prev == Some((x, y)) {
                        continue;
                    }
                    prev = Some((x, y));
                    let v = y * nx + x;
                    if verts.contains(&v) {
                        repeated = true;
                        break;
                    }
                    verts.push(v);
                }
                if repeated || verts.is_empty() {
                    continue;
                }
                if verts.len() == 1
                    && sc.arrival == gc.arrival
                    && sc.points.len() >= 2
                    && gc.points.len() >= 2
                {
                    // Retracing the source connector backwards.
                    continue;
                }
                let Some(extra) = evaluate_vertex_path(cfg, &verts, sc.arrival, gc.leave, gc.leave)
                else {
                    continue;
                };
                let total = sc.cost + extra + gc.cost;
                if best_by_goal[gi].map(|b| total < b - 1e-9).unwrap_or(true) {
                    best_by_goal[gi] = Some(total);
                    if best.as_ref().map(|b| total < b.0 - 1e-9).unwrap_or(true) {
                        best = Some((total, si, gi, verts));
                    }
                }
            }
        }
    }

    let (total, si, gi, verts) = best?;
    let start_conn = &starts[si];
    let goal_conn = &goals[gi];
    let mut states: Vec<u32> = Vec::with_capacity(verts.len());
    states.push((verts[0] * 8 + start_conn.arrival as usize) as u32);
    for k in 1..verts.len() {
        let prev = verts[k - 1];
        let cur = verts[k];
        let (px, py) = (prev % nx, prev / nx);
        let (cx, cy) = (cur % nx, cur / nx);
        let dx = cx as isize - px as isize;
        let dy = cy as isize - py as isize;
        let d = DIRS8
            .iter()
            .position(|&(a, b)| a == dx as i32 && b == dy as i32)? as u8;
        states.push((cur * 8 + d as usize) as u32);
    }
    let mut sol = assemble_solution(coords, start_conn, goal_conn, &states);
    sol.cost = total;
    Some(sol)
}

/// A tiny helper used by routers that need to validate an already built
/// orthogonal route: checks that every segment is axis-aligned.
pub fn is_orthogonal(route: &[Point]) -> bool {
    is_orthogonal_route(route, 1e-6)
}
