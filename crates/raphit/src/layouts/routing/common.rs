//! Shared helpers for the eight edge-routing entries.
//!
//! Everything in this module is deliberately free of graph mutation: routers
//! only rewrite `Edge::route` and (when asked) `EdgeLabel::position`.  Node
//! geometry is never touched.
//!
//! The helpers cover:
//! * scope / bus selection (`selected_nodes`, `selected_edges`, `scope`),
//! * effective distance settings derived from [`LayoutOptions`],
//! * obstacle sets (endpoint containers and descendants are exempt),
//! * border endpoint clipping and orthogonal self-loops,
//! * route simplification and edge-label placement.

use crate::geometry::{clip_segment_to_rects, distance_point_to_polyline, Point, Rect};
use crate::graph::{point_at_fraction, EdgeId, Graph, NodeId};
use crate::options::{BusMembership, LayoutOptions, MonotonicRestriction, RoutingScope};

/// The four sides of a node rectangle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Side {
    Left = 0,
    Right = 1,
    Top = 2,
    Bottom = 3,
}

impl Side {
    pub const ALL: [Side; 4] = [Side::Left, Side::Right, Side::Top, Side::Bottom];

    #[inline]
    pub fn index(self) -> usize {
        self as usize
    }

    /// Outward unit normal.
    pub fn outward(self) -> (f64, f64) {
        match self {
            Side::Left => (-1.0, 0.0),
            Side::Right => (1.0, 0.0),
            Side::Top => (0.0, -1.0),
            Side::Bottom => (0.0, 1.0),
        }
    }

    /// Direction code (N=0, E=2, S=4, W=6 in the 8-direction encoding).
    pub fn outward_dir(self) -> u8 {
        match self {
            Side::Top => 0,
            Side::Right => 2,
            Side::Bottom => 4,
            Side::Left => 6,
        }
    }

    pub fn inward_dir(self) -> u8 {
        (self.outward_dir() + 4) % 8
    }

    pub fn is_horizontal(self) -> bool {
        matches!(self, Side::Left | Side::Right)
    }

    /// The side facing from `from` towards `to` (dominant axis, ties pick the
    /// positive direction).
    pub fn facing(from: Point, to: Point) -> Side {
        let dx = to.x - from.x;
        let dy = to.y - from.y;
        if dx.abs() >= dy.abs() {
            if dx >= 0.0 {
                Side::Right
            } else {
                Side::Left
            }
        } else if dy >= 0.0 {
            Side::Bottom
        } else {
            Side::Top
        }
    }
}

/// Effective numeric settings for one routing run.
///
/// The top-level `LayoutOptions::edge_distance` is treated as a floor for the
/// edge-to-edge distance and `LayoutOptions::node_distance` widens the outer
/// escape margin; the router-specific fields always take precedence for the
/// mandatory clearances (`min_node_distance`, `use_custom_node_distance`,
/// `custom_node_distance`, `min_edge_distance`).
#[derive(Clone, Debug)]
pub struct Distances {
    pub node_clearance: f64,
    pub edge_clearance: f64,
    pub first_segment: f64,
    pub last_segment: f64,
    pub endpoint_border: f64,
    pub grid: bool,
    pub grid_spacing: f64,
    pub use_labels: bool,
    pub outer_margin: f64,
}

impl Distances {
    pub fn from_options(options: &LayoutOptions) -> Self {
        let r = &options.routing;
        let node_clearance = if r.use_custom_node_distance {
            r.custom_node_distance
        } else {
            r.min_node_distance
        }
        .max(0.0);
        let edge_clearance = r
            .min_edge_distance
            .max(0.0)
            .max(options.edge_distance.max(0.0));
        let grid = r.grid && r.grid_spacing.is_finite() && r.grid_spacing > 0.5;
        let grid_spacing = if grid { r.grid_spacing } else { 0.0 };
        let outer_margin = options
            .node_distance
            .max(20.0)
            .max(node_clearance + edge_clearance)
            .max(grid_spacing * 2.0);
        Self {
            node_clearance,
            edge_clearance,
            first_segment: r.first_segment_length.max(0.0),
            last_segment: r.last_segment_length.max(0.0),
            endpoint_border: r.min_edge_to_endpoint_border_distance.max(0.0),
            grid,
            grid_spacing,
            use_labels: r.consider_node_labels,
            outer_margin,
        }
    }

    /// Minimum stub (first/last border segment) requested for an endpoint.
    pub fn stub_for(&self, start: bool) -> f64 {
        let requested = if start {
            self.first_segment
        } else {
            self.last_segment
        };
        requested.max(self.endpoint_border).max(4.0)
    }

    /// Minimum unconstrained stub used when the requested stub cannot be
    /// honoured because it would cross an obstacle / leave the canvas.
    pub fn minimal_stub(&self) -> f64 {
        self.endpoint_border.max(2.0)
    }
}

// ---------------------------------------------------------------------------
// Scope / bus selection
// ---------------------------------------------------------------------------

/// Reduce a list of selected ids to a deterministic set of valid indices.
pub fn selection_set(ids: &[usize], len: usize) -> Vec<bool> {
    let mut set = vec![false; len];
    for &id in ids {
        if id < len {
            set[id] = true;
        }
    }
    set
}

/// Bus membership groups for the current options.
///
/// `force_single_if_none` is used by the bus-style router (whose default bus
/// membership is a single bus) and by scope resolution.  When it is false an
/// undefined membership yields one bus per edge (i.e. no shared backbone).
pub fn bus_groups(
    graph: &Graph,
    options: &LayoutOptions,
    force_single_if_none: bool,
) -> Vec<Vec<EdgeId>> {
    let membership = options.routing.bus_membership;
    let n = graph.edges.len();
    if n == 0 {
        return Vec::new();
    }
    match membership {
        BusMembership::None => {
            if force_single_if_none {
                vec![(0..n).collect()]
            } else {
                (0..n).map(|i| vec![i]).collect()
            }
        }
        BusMembership::SingleBus => vec![(0..n).collect()],
        BusMembership::DefinedByColor | BusMembership::DefinedByLabel => {
            let mut keys: Vec<String> = Vec::new();
            let mut groups: Vec<Vec<EdgeId>> = Vec::new();
            for (ei, e) in graph.edges.iter().enumerate() {
                let key = match membership {
                    BusMembership::DefinedByColor => e.color.clone().unwrap_or_default(),
                    _ => e.labels.first().map(|l| l.text.clone()).unwrap_or_default(),
                };
                if let Some(pos) = keys.iter().position(|k| *k == key) {
                    groups[pos].push(ei);
                } else {
                    keys.push(key);
                    groups.push(vec![ei]);
                }
            }
            groups
        }
        BusMembership::DefinedByConnectedComponents => {
            let comps = graph.connected_components();
            let mut node_comp = vec![usize::MAX; graph.nodes.len()];
            for (ci, comp) in comps.iter().enumerate() {
                for &v in comp {
                    if v < node_comp.len() {
                        node_comp[v] = ci;
                    }
                }
            }
            let mut keys: Vec<usize> = Vec::new();
            let mut groups: Vec<Vec<EdgeId>> = Vec::new();
            for (ei, e) in graph.edges.iter().enumerate() {
                if e.source >= node_comp.len() || e.target >= node_comp.len() {
                    continue;
                }
                let key = node_comp[e.source].min(node_comp[e.target]);
                if let Some(pos) = keys.iter().position(|k| *k == key) {
                    groups[pos].push(ei);
                } else {
                    keys.push(key);
                    groups.push(vec![ei]);
                }
            }
            groups
        }
    }
}

/// Per-edge bus id (`usize::MAX` when the edge is not part of any bus when
/// membership is `None` and `force_single_if_none == false`).
pub fn bus_ids(graph: &Graph, options: &LayoutOptions, force_single_if_none: bool) -> Vec<usize> {
    let mut ids = vec![usize::MAX; graph.edges.len()];
    for (gid, group) in bus_groups(graph, options, force_single_if_none)
        .iter()
        .enumerate()
    {
        for &e in group {
            ids[e] = gid;
        }
    }
    ids
}

/// Edges selected by the routing scope.
///
/// Returned in ascending edge-index order (deterministic).  A selected-only
/// scope with an empty selection set yields an empty vector: nothing is
/// processed and every edge/label remains byte-identical.
pub fn scope_edges(graph: &Graph, options: &LayoutOptions) -> Vec<EdgeId> {
    let n = graph.edges.len();
    let r = &options.routing;
    let selected_edges = selection_set(&options.selected_edges, n);
    let selected_nodes = selection_set(&options.selected_nodes, graph.nodes.len());
    let mut take = vec![false; n];
    match r.scope {
        RoutingScope::AllEdges => {
            for v in take.iter_mut() {
                *v = true;
            }
        }
        RoutingScope::SelectedEdges => {
            take.copy_from_slice(&selected_edges);
        }
        RoutingScope::EdgesAtSelectedNodes => {
            for (ei, e) in graph.edges.iter().enumerate() {
                if e.source < selected_nodes.len() && selected_nodes[e.source]
                    || e.target < selected_nodes.len() && selected_nodes[e.target]
                {
                    take[ei] = true;
                }
            }
        }
        RoutingScope::BusesWithSelectedEdges => {
            // An undefined membership behaves like a single bus for scope
            // resolution so that the scope has a well-defined meaning.
            let ids = bus_ids(graph, options, true);
            let mut chosen_bus = vec![false; graph.edges.len()];
            for (ei, e) in graph.edges.iter().enumerate() {
                let _ = e;
                if selected_edges[ei] {
                    let b = ids[ei];
                    if b != usize::MAX {
                        chosen_bus[b] = true;
                    }
                }
            }
            for ei in 0..n {
                let b = ids[ei];
                if b != usize::MAX && chosen_bus[b] {
                    take[ei] = true;
                }
            }
        }
        RoutingScope::BusesAdjacentSelectedNodes => {
            let ids = bus_ids(graph, options, true);
            let mut chosen_bus = vec![false; n];
            for (ei, e) in graph.edges.iter().enumerate() {
                let adjacent = (e.source < selected_nodes.len() && selected_nodes[e.source])
                    || (e.target < selected_nodes.len() && selected_nodes[e.target]);
                if adjacent && ids[ei] != usize::MAX {
                    chosen_bus[ids[ei]] = true;
                }
            }
            for ei in 0..n {
                let b = ids[ei];
                if b != usize::MAX && chosen_bus[b] {
                    take[ei] = true;
                }
            }
        }
    }
    (0..n).filter(|&i| take[i]).collect()
}

// ---------------------------------------------------------------------------
// Obstacles
// ---------------------------------------------------------------------------

/// Whether `node` is a container-related node that must not act as a hard
/// obstacle for an edge between `source` and `target`.
///
/// * Endpoint nodes are never obstacles for their own edge.
/// * Ancestor containers of an endpoint are exempt (the route has to enter /
///   leave through them).
/// * Descendants of an endpoint group are exempt (they live inside the
///   endpoint's own bounding box).
///
/// Every other node -- including unrelated groups -- is an obstacle.
pub fn obstacle_exempt(graph: &Graph, node: NodeId, source: NodeId, target: NodeId) -> bool {
    if node == source || node == target {
        return true;
    }
    graph.is_ancestor(node, source)
        || graph.is_ancestor(node, target)
        || graph.is_ancestor(source, node)
        || graph.is_ancestor(target, node)
}

/// Inflated obstacle rectangles for one edge.
///
/// `node_clearance` is added to every node rectangle.  With
/// `consider_node_labels`, labels of obstacle nodes are added as additional
/// rectangles (inflated by half the node clearance, at least 2 units).
pub fn obstacles_for_edge(
    graph: &Graph,
    edge: EdgeId,
    distances: &Distances,
    include_labels: bool,
) -> Vec<Rect> {
    let mut out = Vec::new();
    let Some(e) = graph.edges.get(edge) else {
        return out;
    };
    let clearance = distances.node_clearance;
    for (ni, node) in graph.nodes.iter().enumerate() {
        if obstacle_exempt(graph, ni, e.source, e.target) {
            continue;
        }
        let rect = node.rect();
        out.push(rect.inflate(clearance));
        if include_labels {
            let label_pad = (clearance * 0.5).max(2.0);
            for label in &node.labels {
                let lr = label.rect(node.center);
                if lr.width > 0.0 && lr.height > 0.0 {
                    out.push(lr.inflate(label_pad));
                }
            }
        }
    }
    out
}

/// All obstacles for a graph (used by routers that precompute a static grid).
pub fn all_node_obstacles(graph: &Graph, clearance: f64, include_labels: bool) -> Vec<Rect> {
    let mut out = Vec::new();
    for node in &graph.nodes {
        if node.width <= 0.0 || node.height <= 0.0 {
            continue;
        }
        out.push(node.rect().inflate(clearance));
        if include_labels {
            let label_pad = (clearance * 0.5).max(2.0);
            for label in &node.labels {
                let lr = label.rect(node.center);
                if lr.width > 0.0 && lr.height > 0.0 {
                    out.push(lr.inflate(label_pad));
                }
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Low-level segment / rectangle predicates
// ---------------------------------------------------------------------------

/// True when the point lies strictly inside the open rectangle.
#[inline]
pub fn point_in_open_rect(p: Point, rect: &Rect, eps: f64) -> bool {
    p.x > rect.left() + eps
        && p.x < rect.right() - eps
        && p.y > rect.top() + eps
        && p.y < rect.bottom() - eps
}

/// True when segment `a-b` passes through the open interior of `rect`.
///
/// Segments that merely touch the boundary (including segments running exactly
/// along a boundary line) do **not** count.  `eps` shrinks the rectangle so
/// that boundary clearance is treated as legal.
pub fn segment_hits_open_rect(a: Point, b: Point, rect: &Rect, eps: f64) -> bool {
    let l = rect.left() + eps;
    let r = rect.right() - eps;
    let t = rect.top() + eps;
    let bt = rect.bottom() - eps;
    if r <= l || bt <= t {
        return false;
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let mut lo = 0.0f64;
    let mut hi = 1.0f64;
    if dx.abs() < 1e-14 {
        if !(a.x > l && a.x < r) {
            return false;
        }
    } else {
        let u1 = (l - a.x) / dx;
        let u2 = (r - a.x) / dx;
        let (x0, x1) = if u1 <= u2 { (u1, u2) } else { (u2, u1) };
        lo = lo.max(x0);
        hi = hi.min(x1);
        if lo >= hi {
            return false;
        }
    }
    if dy.abs() < 1e-14 {
        if !(a.y > t && a.y < bt) {
            return false;
        }
    } else {
        let u1 = (t - a.y) / dy;
        let u2 = (bt - a.y) / dy;
        let (y0, y1) = if u1 <= u2 { (u1, u2) } else { (u2, u1) };
        lo = lo.max(y0);
        hi = hi.min(y1);
        if lo >= hi {
            return false;
        }
    }
    hi > 0.0 && lo < 1.0
}

/// True when a polyline passes through the open interior of any obstacle.
pub fn polyline_hits_obstacles(points: &[Point], obstacles: &[Rect], eps: f64) -> bool {
    points.windows(2).any(|w| {
        obstacles
            .iter()
            .any(|r| segment_hits_open_rect(w[0], w[1], r, eps))
    })
}

// ---------------------------------------------------------------------------
// Endpoint clipping and self loops
// ---------------------------------------------------------------------------

/// Clip the center-to-center line of an edge to both node borders.
pub fn clipped_straight_route(graph: &Graph, edge: EdgeId) -> Option<Vec<Point>> {
    let e = graph.edges.get(edge)?;
    let s = graph.nodes.get(e.source)?;
    let t = graph.nodes.get(e.target)?;
    if e.source == e.target {
        return None;
    }
    if s.center.is_approx(t.center, 1e-9) {
        // Coincident centres: produce a deterministic horizontal two-point
        // connection between the facing borders.
        let a = Point::new(s.rect().right(), s.center.y);
        let b = Point::new(t.rect().left(), t.center.y);
        return Some(vec![a, b]);
    }
    let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
    Some(vec![a, b])
}

/// Small deterministic orthogonal self-loop around `node`.
///
/// The loop starts and ends on the node border, stays entirely outside the
/// node, and tries all four rotations to find a side where it does not hit
/// any of the supplied inflated obstacles.  When every side collides, the
/// candidate with the fewest collisions is returned (routers must never fail
/// on self-loops).
pub fn orthogonal_self_loop(
    node_rect: Rect,
    slot: usize,
    clearance: f64,
    step: f64,
    obstacles: &[Rect],
) -> Vec<Point> {
    let center = node_rect.center();
    let base_r = clearance.max(6.0) + 8.0 + slot as f64 * step.max(8.0);
    let pattern: [Point; 5] = [
        Point::new(node_rect.right(), center.y - 0.2 * node_rect.height),
        Point::new(
            node_rect.right() + base_r,
            center.y - 0.2 * node_rect.height,
        ),
        Point::new(node_rect.right() + base_r, node_rect.top() - base_r),
        Point::new(center.x, node_rect.top() - base_r),
        Point::new(center.x, node_rect.top()),
    ];
    let rotate = |p: Point, quarter: usize| -> Point {
        let mut d = p - center;
        for _ in 0..quarter {
            d = Point::new(-d.y, d.x);
        }
        center + d
    };
    let mut best: Option<(usize, Vec<Point>)> = None;
    for quarter in 0..4 {
        let candidate: Vec<Point> = pattern.iter().map(|&p| rotate(p, quarter)).collect();
        let hits = candidate
            .windows(2)
            .filter(|w| {
                obstacles
                    .iter()
                    .any(|r| segment_hits_open_rect(w[0], w[1], r, 1e-6))
            })
            .count();
        if hits == 0 {
            return candidate;
        }
        if best.as_ref().map(|(h, _)| hits < *h).unwrap_or(true) {
            best = Some((hits, candidate));
        }
    }
    best.map(|(_, p)| p).unwrap_or_else(|| pattern.to_vec())
}

/// Count self-loops per node up to (and including) `edge` so parallel self
/// loops receive distinct radii.
pub fn self_loop_slot(graph: &Graph, edge: EdgeId) -> usize {
    let Some(e) = graph.edges.get(edge) else {
        return 0;
    };
    if e.source != e.target {
        return 0;
    }
    graph.edges[..edge]
        .iter()
        .filter(|o| o.source == e.source && o.target == e.target)
        .count()
}

// ---------------------------------------------------------------------------
// Route cleanup, labels, misc
// ---------------------------------------------------------------------------

/// Remove duplicate consecutive points and collinear intermediate points.
/// The first and last points are always kept.
pub fn clean_route(route: &[Point]) -> Vec<Point> {
    let mut dedup: Vec<Point> = Vec::with_capacity(route.len());
    for &p in route {
        if dedup.last().is_none_or(|q| q.distance(p) > 1e-8) {
            dedup.push(p);
        }
    }
    if dedup.len() < 3 {
        return dedup;
    }
    let mut out = vec![dedup[0]];
    for i in 1..dedup.len() - 1 {
        let a = *out.last().unwrap();
        let b = dedup[i];
        let c = dedup[i + 1];
        let ab = b - a;
        let bc = c - b;
        let cross = ab.cross(bc).abs();
        let straight = cross <= 1e-8 * (ab.length() + bc.length()).max(1.0);
        if !(straight && ab.dot(bc) >= 0.0) {
            out.push(b);
        }
    }
    out.push(*dedup.last().unwrap());
    out
}

/// Whether every segment of an explicit route is axis-aligned.
pub fn is_orthogonal_route(route: &[Point], tolerance: f64) -> bool {
    if route.len() < 2 {
        return false;
    }
    route.windows(2).all(|w| {
        let dx = (w[1].x - w[0].x).abs();
        let dy = (w[1].y - w[0].y).abs();
        dx <= tolerance || dy <= tolerance
    })
}

/// Update edge-label positions after routing when `place_edge_labels` is on.
///
/// A label that already sits on the new route keeps its position; otherwise it
/// is moved to `preferred_ratio` of the route's arc length (clamped to 0..1).
/// Labels of unprocessed edges are never touched.
pub fn place_edge_labels(graph: &mut Graph, edges: &[EdgeId], options: &LayoutOptions) {
    if !options.routing.place_edge_labels {
        return;
    }
    for &ei in edges {
        let Some(edge) = graph.edges.get(ei) else {
            continue;
        };
        if edge.labels.is_empty() {
            continue;
        }
        let route = if edge.route.len() >= 2 {
            edge.route.clone()
        } else if edge.route.len() == 1 {
            vec![edge.route[0], edge.route[0]]
        } else {
            continue;
        };
        let target = point_at_fraction(&route, 0.5);
        let _ = target;
        for label in &mut graph.edges[ei].labels {
            let on_route = label
                .position
                .map(|p| distance_point_to_polyline(p, &route) <= 2.0)
                .unwrap_or(false);
            if !on_route {
                let ratio = if label.preferred_ratio.is_finite() {
                    label.preferred_ratio.clamp(0.0, 1.0)
                } else {
                    0.5
                };
                label.position = Some(point_at_fraction(&route, ratio));
            }
        }
    }
}

/// Record the per-edge label state so tests/tools can inspect whether labels
/// were left untouched.
#[derive(Clone, Debug, PartialEq)]
pub struct LabelSnapshot {
    pub positions: Vec<Option<Point>>,
}

pub fn label_snapshot(graph: &Graph) -> Vec<Vec<Option<Point>>> {
    graph
        .edges
        .iter()
        .map(|e| e.labels.iter().map(|l| l.position).collect())
        .collect()
}

/// True when the routing restriction includes the horizontal axis.
pub fn restricts_horizontal(m: MonotonicRestriction) -> bool {
    matches!(
        m,
        MonotonicRestriction::Horizontal | MonotonicRestriction::Both
    )
}

/// True when the routing restriction includes the vertical axis.
pub fn restricts_vertical(m: MonotonicRestriction) -> bool {
    matches!(
        m,
        MonotonicRestriction::Vertical | MonotonicRestriction::Both
    )
}

/// Sign (-1, 0, +1) of the allowed movement along an axis, relative to
/// `source -> target`.  `None` means "no restriction" (restriction not active
/// or the endpoints are aligned on that axis).
pub fn monotonic_sign(restricted: bool, delta: f64, eps: f64) -> Option<i8> {
    if !restricted || delta.abs() <= eps {
        None
    } else if delta > 0.0 {
        Some(1)
    } else {
        Some(-1)
    }
}

/// Whether the deterministic tie-break index `i` should come before `j`.
pub fn stable_order(a: (f64, usize), b: (f64, usize)) -> std::cmp::Ordering {
    a.0.total_cmp(&b.0).then(a.1.cmp(&b.1))
}
