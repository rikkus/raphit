//! Endpoint port geometry shared by the orthogonal-family routers.
//!
//! The routers distribute the first/last segments of incident edges along a
//! node side by:
//!
//! 1. assigning every processed edge endpoint to its *natural* side (the side
//!    facing the other endpoint) and, when `local_crossing_minimization` is
//!    enabled, sorting the endpoints on each side by the coordinate of the
//!    other endpoint and handing out distinct port slots in that order;
//! 2. offering a small set of candidate port slots per endpoint (the assigned
//!    slot and its neighbours on the natural side, the centre of every other
//!    side, and -- when grid routing is enabled -- grid aligned tangent
//!    coordinates);
//! 3. letting the A* search choose among those candidates with a side/offset
//!    penalty so detours around obstacles remain possible.
//!
//! The module only computes geometry; it does not mutate the graph.

use std::collections::BTreeMap;

use crate::geometry::Point;
use crate::graph::Graph;
use crate::options::LayoutOptions;

use super::common::{Distances, Side};

/// Per-node, per-side port slot description.
#[derive(Clone, Debug)]
pub struct SideSlots {
    /// Tangent coordinates of the slots in ascending order.
    /// Left/Right sides: y coordinates.  Top/Bottom sides: x coordinates.
    pub offsets: Vec<f64>,
    /// Number of incident processed endpoints whose natural side is this one.
    pub natural_count: usize,
    /// Inset from the side corners.
    pub margin: f64,
    /// Tangent coordinate at the middle of the side.
    pub center: f64,
    /// Tangent coordinate range `[lo, hi]` available for ports (margin inset).
    pub lo: f64,
    pub hi: f64,
}

/// Port assignments for one routing run.
#[derive(Clone, Debug)]
pub struct PortAssignments {
    /// Per node, per side (indexed by `Side::index()`).
    pub sides: Vec<[SideSlots; 4]>,
    /// Per edge endpoint (source=0, target=1): natural side.
    pub natural: Vec<[Side; 2]>,
    /// Per edge endpoint: slot index into the natural side's `offsets`.
    pub assigned: Vec<[usize; 2]>,
    /// Whether edge endpoint is eligible (non-self-loop processed edge).
    pub eligible: Vec<bool>,
}

/// One end of one edge: which edge, which endpoint (0 = source, 1 = target).
#[derive(Clone, Copy, Debug)]
pub struct EndpointKey {
    pub edge: usize,
    pub end: usize,
}

#[derive(Clone, Debug)]
pub struct PortChoice {
    pub side: Side,
    pub offset: f64,
    pub point: Point,
    /// Side / offset / tie-break penalty in cost units.
    pub penalty: f64,
    /// True when the tangent coordinate is grid aligned (only meaningful when
    /// grid routing is enabled).
    pub grid_aligned: bool,
    /// True when this is one of the "regular" assigned/neighbour candidate
    /// slots (as opposed to an extra grid-aligned slot).
    pub regular: bool,
}

fn side_span(node: &crate::graph::Node, side: Side) -> (f64, f64) {
    let r = node.rect();
    if side.is_horizontal() {
        (r.top(), r.height)
    } else {
        (r.left(), r.width)
    }
}

fn side_point(node: &crate::graph::Node, side: Side, offset: f64) -> Point {
    let r = node.rect();
    match side {
        Side::Left => Point::new(r.left(), offset),
        Side::Right => Point::new(r.right(), offset),
        Side::Top => Point::new(offset, r.top()),
        Side::Bottom => Point::new(offset, r.bottom()),
    }
}

fn tangent_coord(p: Point, side: Side) -> f64 {
    if side.is_horizontal() {
        p.y
    } else {
        p.x
    }
}

impl PortAssignments {
    /// Build assignments for the given processed edges.
    pub fn build(
        graph: &Graph,
        options: &LayoutOptions,
        distances: &Distances,
        processed: &[usize],
    ) -> Self {
        let n = graph.nodes.len();
        let mut sides: Vec<[SideSlots; 4]> = (0..n)
            .map(|_| {
                [0, 1, 2, 3].map(|_| SideSlots {
                    offsets: Vec::new(),
                    natural_count: 0,
                    margin: 2.0,
                    center: 0.0,
                    lo: 0.0,
                    hi: 0.0,
                })
            })
            .collect();
        let mut natural = vec![[Side::Right, Side::Left]; graph.edges.len()];
        let mut assigned = vec![[0usize, 0usize]; graph.edges.len()];
        let mut eligible = vec![false; graph.edges.len()];

        let mut per_side: Vec<[Vec<EndpointKey>; 4]> = (0..n)
            .map(|_| [Vec::new(), Vec::new(), Vec::new(), Vec::new()])
            .collect();

        for &ei in processed {
            let Some(e) = graph.edges.get(ei) else {
                continue;
            };
            if e.source == e.target || e.source >= n || e.target >= n {
                continue;
            }
            eligible[ei] = true;
            let s_c = graph.nodes[e.source].center;
            let t_c = graph.nodes[e.target].center;
            let ns = Side::facing(s_c, t_c);
            let nt = Side::facing(t_c, s_c);
            natural[ei] = [ns, nt];
            per_side[e.source][ns.index()].push(EndpointKey { edge: ei, end: 0 });
            per_side[e.target][nt.index()].push(EndpointKey { edge: ei, end: 1 });
        }

        let local_min = options.routing.local_crossing_minimization;
        let edge_clear = distances.edge_clearance.max(4.0);

        for ni in 0..n {
            let node = &graph.nodes[ni];
            for side in Side::ALL {
                let (origin, len) = side_span(node, side);
                let count = per_side[ni][side.index()].len();
                let margin = (len * 0.2)
                    .min(distances.endpoint_border.max(2.0))
                    .min(len * 0.25);
                let lo = origin + margin;
                let hi = origin + len - margin;
                let usable = (hi - lo).max(0.0);
                let k_space = ((usable / edge_clear.max(6.0)).floor() as usize)
                    .saturating_add(1)
                    .clamp(1, 6);
                let k = if local_min {
                    k_space.max(count.min(8)).clamp(1, 8)
                } else {
                    k_space.clamp(1, 4)
                };
                let offsets: Vec<f64> = if k <= 1 || usable <= 1e-9 {
                    vec![origin + len * 0.5]
                } else {
                    (0..k)
                        .map(|i| lo + usable * i as f64 / (k - 1) as f64)
                        .collect()
                };
                let center = origin + len * 0.5;
                let center_idx = offsets
                    .iter()
                    .enumerate()
                    .min_by(|a, b| (a.1 - center).abs().total_cmp(&(b.1 - center).abs()))
                    .map(|(i, _)| i)
                    .unwrap_or(0);
                sides[ni][side.index()] = SideSlots {
                    offsets,
                    natural_count: count,
                    margin,
                    center,
                    lo,
                    hi,
                };

                // Assign slots to the endpoints whose natural side this is.
                if !per_side[ni][side.index()].is_empty() {
                    let mut list = per_side[ni][side.index()].clone();
                    let node_center = node.center;
                    if local_min {
                        list.sort_by(|a, b| {
                            let oa = other_center(graph, *a).unwrap_or(node_center);
                            let ob = other_center(graph, *b).unwrap_or(node_center);
                            let ka = if side.is_horizontal() { oa.y } else { oa.x };
                            let kb = if side.is_horizontal() { ob.y } else { ob.x };
                            ka.total_cmp(&kb)
                                .then(a.edge.cmp(&b.edge))
                                .then(a.end.cmp(&b.end))
                        });
                    }
                    let kk = sides[ni][side.index()].offsets.len();
                    let cnt = list.len();
                    for (rank, ep) in list.iter().enumerate() {
                        let idx = if !local_min {
                            center_idx
                        } else if cnt <= kk {
                            (kk - cnt) / 2 + rank
                        } else {
                            rank * (kk - 1) / (cnt - 1).max(1)
                        };
                        assigned[ep.edge][ep.end] = idx.min(kk.saturating_sub(1));
                    }
                }
            }
        }

        // Endpoints whose natural side was not assigned explicitly get the
        // centre slot of their natural side.
        for ei in 0..graph.edges.len() {
            if !eligible[ei] {
                continue;
            }
            for end in 0..2 {
                let node = if end == 0 {
                    graph.edges[ei].source
                } else {
                    graph.edges[ei].target
                };
                let side = natural[ei][end];
                let kk = sides[node][side.index()].offsets.len().max(1);
                let center_idx = sides[node][side.index()]
                    .offsets
                    .iter()
                    .enumerate()
                    .min_by(|a, b| {
                        (a.1 - sides[node][side.index()].center)
                            .abs()
                            .total_cmp(&(b.1 - sides[node][side.index()].center).abs())
                    })
                    .map(|(i, _)| i)
                    .unwrap_or(0);
                if assigned[ei][end] >= kk {
                    assigned[ei][end] = center_idx;
                }
            }
        }

        Self {
            sides,
            natural,
            assigned,
            eligible,
        }
    }

    /// Candidate port slots for one endpoint.
    ///
    /// `grid_ys` / `grid_xs` are the lattice tangent coordinates used for
    /// grid-aligned candidates (empty when grid routing is off).
    pub fn candidates(
        &self,
        graph: &Graph,
        options: &LayoutOptions,
        distances: &Distances,
        edge: usize,
        end: usize,
        grid_xs: &[f64],
        grid_ys: &[f64],
    ) -> Vec<PortChoice> {
        let mut out: Vec<PortChoice> = Vec::new();
        if !self.eligible.get(edge).copied().unwrap_or(false) {
            return out;
        }
        let e = &graph.edges[edge];
        let (node_id, other_id) = if end == 0 {
            (e.source, e.target)
        } else {
            (e.target, e.source)
        };
        let node = &graph.nodes[node_id];
        let other = &graph.nodes[other_id];
        let dir = other.center - node.center;
        let dir_len = dir.length();
        let (ux, uy) = if dir_len > 1e-12 {
            (dir.x / dir_len, dir.y / dir_len)
        } else {
            (1.0, 0.0)
        };
        let natural = self.natural[edge][end];
        let local_min = options.routing.local_crossing_minimization;
        let side_weight = 0.5 * (distances.node_clearance + distances.edge_clearance + 12.0);
        let _ = ux;
        let _ = uy;

        for side in Side::ALL {
            let info = &self.sides[node_id][side.index()];
            if info.offsets.is_empty() {
                continue;
            }
            let (nx, ny) = side.outward();
            let dot = (nx * ux + ny * uy).clamp(-1.0, 1.0);
            let side_pen = side_weight * (1.0 - dot);
            let is_nat = side == natural;
            let k = info.offsets.len();
            let center_idx = info
                .offsets
                .iter()
                .enumerate()
                .min_by(|a, b| {
                    (a.1 - info.center)
                        .abs()
                        .total_cmp(&(b.1 - info.center).abs())
                })
                .map(|(i, _)| i)
                .unwrap_or(0);

            let mut indices: Vec<usize> = Vec::new();
            if is_nat {
                indices.push(self.assigned[edge][end].min(k - 1));
                if local_min {
                    let a = self.assigned[edge][end].min(k - 1);
                    if a > 0 {
                        indices.push(a - 1);
                    }
                    if a + 1 < k {
                        indices.push(a + 1);
                    }
                }
                indices.push(center_idx);
                indices.push(0);
                indices.push(k - 1);
            } else {
                indices.push(center_idx);
            }
            indices.sort_unstable();
            indices.dedup();
            let assigned_offset = info.offsets[self.assigned[edge][end].min(k - 1)];
            for idx in indices {
                let offset = info.offsets[idx];
                let mut pen = side_pen;
                if is_nat && local_min {
                    pen += 0.35 * (offset - assigned_offset).abs();
                }
                pen += 1e-3 * side.index() as f64 + 1e-6 * idx as f64;
                let point = side_point(node, side, offset);
                out.push(PortChoice {
                    side,
                    offset,
                    point,
                    penalty: pen,
                    grid_aligned: false,
                    regular: true,
                });
            }
        }

        // Grid-aligned tangent candidates: tangent coordinate is a multiple of
        // the grid spacing (not necessarily a channel lane).  These enable
        // paths whose bends all land on grid lines.
        if distances.grid {
            let spacing = distances.grid_spacing;
            if spacing > 0.0 {
                let mut chosen: Vec<(usize, f64)> = Vec::new(); // (side idx, tangent coordinate)
                let _ = (grid_xs, grid_ys);
                for side in Side::ALL {
                    let info = &self.sides[node_id][side.index()];
                    if info.hi - info.lo <= 1e-9 {
                        continue;
                    }
                    // Grid multiples of the grid spacing inside the port range
                    // (independent of the actual lattice/channel coordinates).
                    let k0 = (info.lo / spacing).ceil() as i64;
                    let k1 = (info.hi / spacing).floor() as i64;
                    let mut inside: Vec<f64> = Vec::new();
                    for k in k0..=k1 {
                        let v = k as f64 * spacing;
                        if v >= info.lo - 1e-7 && v <= info.hi + 1e-7 {
                            inside.push(v);
                        }
                    }
                    if inside.is_empty() {
                        continue;
                    }
                    inside.sort_by(|a, b| a.total_cmp(b));
                    let mut picks: Vec<f64> = Vec::new();
                    let center_pick = inside
                        .iter()
                        .copied()
                        .min_by(|a, b| (a - info.center).abs().total_cmp(&(b - info.center).abs()))
                        .unwrap();
                    picks.push(center_pick);
                    picks.push(*inside.first().unwrap());
                    picks.push(*inside.last().unwrap());
                    picks.sort_by(|a, b| a.total_cmp(b));
                    picks.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
                    for p in picks.into_iter().take(4) {
                        chosen.push((side.index(), p));
                    }
                }
                // Recompute side penalties; grid candidates with the natural
                // side are preferred but all sides are offered.
                for (si, offset) in chosen {
                    let side = Side::ALL[si];
                    let (nx, ny) = side.outward();
                    let dot = (nx * ux + ny * uy).clamp(-1.0, 1.0);
                    let side_pen = side_weight * (1.0 - dot);
                    let already = out
                        .iter()
                        .any(|c| c.side == side && (c.offset - offset).abs() < 1e-6);
                    if already {
                        continue;
                    }
                    let point = side_point(node, side, offset);
                    out.push(PortChoice {
                        side,
                        offset,
                        point,
                        penalty: side_pen + 1e-3 * side.index() as f64,
                        grid_aligned: true,
                        regular: false,
                    });
                }
            }
        }

        // Stable deterministic ordering: natural side / cheap penalties first.
        out.sort_by(|a, b| {
            a.penalty
                .total_cmp(&b.penalty)
                .then(a.side.index().cmp(&b.side.index()))
                .then(a.offset.total_cmp(&b.offset))
        });
        out
    }

    /// Tangent coordinate where a port is attached on `side`.
    pub fn port_tangent(&self, side: Side, offset: f64) -> f64 {
        let _ = side;
        offset
    }
}

fn other_center(graph: &Graph, ep: EndpointKey) -> Option<Point> {
    let e = graph.edges.get(ep.edge)?;
    let other = if ep.end == 0 { e.target } else { e.source };
    graph.nodes.get(other).map(|n| n.center)
}

/// Unused placeholder map to keep deterministic ordering helpers available if
/// future routers need per-node port data.
#[allow(dead_code)]
pub type PortMap = BTreeMap<usize, usize>;

/// Tangent coordinate of a point relative to a side (helper used by tests and
/// diagnostics).
pub fn point_tangent(p: Point, side: Side) -> f64 {
    tangent_coord(p, side)
}
