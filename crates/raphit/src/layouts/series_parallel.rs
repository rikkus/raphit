//! Series-Parallel layout.
//!
//! Recognises directed two-terminal series-parallel (TTSP) graphs, builds an
//! SP decomposition tree by repeated series/parallel reductions, and lays the
//! tree out recursively in canonical top-to-bottom flow coordinates:
//!
//! * **Leaf** `u -> v`: `u` at `(0, 0)`, `v` at `(0, h)`, where `h` is the
//!   sum of the half heights plus the flow gap derived from the minimum edge
//!   length and the first/last segment lengths.
//! * **Series** `A ; B`: `A` is laid out above, `B` below; the shared
//!   terminal is the join.  Both sublayouts have their terminals on `x = 0`,
//!   so series composition is a pure vertical concatenation.
//! * **Parallel** `A | B | ...`: all branches share source and sink.  Branch
//!   contents are aligned vertically according to `vertical_alignment`
//!   (top / centre / bottom of the branch content boxes), stretched to the
//!   tallest branch by shifting content (never by scaling node sizes), and
//!   placed side by side in disjoint horizontal slots around the shared
//!   terminal column.  Parallel edges are simply leaf branches; direct
//!   edges get distinct lanes during routing.
//!
//! Recognition rejects self-loops, graphs without exactly one source and one
//! sink per weak component, directed cycles and graphs that are not reducible
//! by series/parallel reductions (e.g. the Wheatstone bridge or a transitively
//! oriented K4) with [`LayoutError::NotSeriesParallel`].  With
//! `fallback_to_hierarchical` the generic hierarchical layout is called
//! instead.  Undirected edges are treated as directed from `source` to
//! `target`.  Disconnected collections of SP components (plus isolated nodes)
//! are supported and shelf-packed.
//!
//! # Edge routing
//!
//! Every edge receives an explicit full polyline whose endpoints lie on the
//! node borders.  The orthogonal (default) router is aware of the SP tree:
//!
//! * an edge from a parallel node's source to a branch is routed in the free
//!   "top band" below the source, across the branch slots and down into the
//!   target (a bus-like channel);
//! * an edge from a branch to the shared sink uses the symmetric "bottom
//!   band";
//! * direct parallel edges get separated lanes in the central band;
//! * all other edges are vertical (or, for safety, a collision-checked
//!   Z-shaped fallback).
//!
//! Because the layout maintains `flow_gap >= max(first + last + edge gap,
//! node distance, ...)` between layers, these routes are orthogonal and do
//! not pass through unrelated nodes by construction.  Polyline and
//! octilinear styles chamfer the corners of the orthogonal route (keeping the
//! first/last segment lengths), so they inherit its obstacle avoidance.
//! `route_edges_in_flow = false` allows edges to leave/enter nodes through
//! their left/right sides where this is provably collision-free.
//!
//! Ports are centred or distributed along the top/bottom sides.  Node labels
//! are reserved in spacing when `consider_node_labels` is set; edge labels
//! are placed along the routes (at their preferred ratio) when
//! `place_edge_labels` is set.  All decisions are deterministic.

use crate::errors::{LayoutError, LayoutResult};
use crate::geometry::{clip_segment_to_rects, segment_intersects_rect_interior, Point, Rect};
use crate::graph::{point_at_fraction, Graph, NodeId};
use crate::options::{
    Alignment, LayoutOptions, RoutingStyle, SeriesParallelOptions, SeriesParallelPortStyle,
};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const TAU: f64 = std::f64::consts::TAU;
#[allow(dead_code)]
fn _tau_used() -> f64 {
    TAU
}

// ---------------------------------------------------------------------------
// SP tree
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
enum SpKind {
    Leaf {
        edge: usize,
    },
    Series {
        left: usize,
        right: usize,
        mid: NodeId,
    },
    Parallel {
        branches: Vec<usize>,
    },
}

#[derive(Clone, Debug)]
struct SpExpr {
    source: NodeId,
    sink: NodeId,
    kind: SpKind,
    /// Minimum original edge index in this subexpression (stable tie-break).
    min_edge: usize,
    /// All original nodes in this subexpression (terminals included), sorted.
    nodes: Vec<NodeId>,
}

struct SpForest {
    exprs: Vec<SpExpr>,
    /// One root expression per weak component that contains edges.
    roots: Vec<usize>,
    /// Single-node components.
    isolated: Vec<NodeId>,
}

fn merge_sorted(a: &[NodeId], b: &[NodeId]) -> Vec<NodeId> {
    let mut set: BTreeSet<NodeId> = BTreeSet::new();
    set.extend(a.iter().copied());
    set.extend(b.iter().copied());
    set.into_iter().collect()
}

/// Recognise the SP forest and build the decomposition arena.
fn recognize(graph: &Graph) -> Result<SpForest, String> {
    let n = graph.nodes.len();
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source == e.target {
            return Err(format!(
                "edge {ei} is a self-loop, which is not series-parallel"
            ));
        }
    }
    let comps = graph.connected_components();
    let mut exprs: Vec<SpExpr> = Vec::new();
    let mut roots: Vec<usize> = Vec::new();
    let mut isolated: Vec<NodeId> = Vec::new();

    // Map each node to its component (for fast edge collection).
    let mut comp_of = vec![usize::MAX; n];
    for (ci, comp) in comps.iter().enumerate() {
        for &u in comp {
            comp_of[u] = ci;
        }
    }
    let mut edges_of_comp: Vec<Vec<usize>> = vec![Vec::new(); comps.len()];
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source < n && e.target < n {
            let ci = comp_of[e.source];
            if ci == comp_of[e.target] && ci != usize::MAX {
                edges_of_comp[ci].push(ei);
            }
        }
    }

    for (ci, comp) in comps.iter().enumerate() {
        if comp.len() == 1 && edges_of_comp[ci].is_empty() {
            isolated.push(comp[0]);
            continue;
        }
        let mut local = BTreeMap::new();
        for (li, &g) in comp.iter().enumerate() {
            local.insert(g, li);
        }
        let root = recognize_component(graph, comp, &edges_of_comp[ci], &mut exprs)?;
        roots.push(root);
    }
    Ok(SpForest {
        exprs,
        roots,
        isolated,
    })
}

fn recognize_component(
    graph: &Graph,
    comp: &[NodeId],
    edges: &[usize],
    arena: &mut Vec<SpExpr>,
) -> Result<usize, String> {
    let k = comp.len();
    let mut local = vec![usize::MAX; graph.nodes.len()];
    for (li, &g) in comp.iter().enumerate() {
        local[g] = li;
    }
    let mut indeg = vec![0usize; k];
    let mut outdeg = vec![0usize; k];
    for &ei in edges {
        let s = local[graph.edges[ei].source];
        let t = local[graph.edges[ei].target];
        if s == t {
            return Err(format!("edge {ei} is a self-loop"));
        }
        outdeg[s] += 1;
        indeg[t] += 1;
    }
    let sources: Vec<usize> = (0..k).filter(|&v| indeg[v] == 0).collect();
    let sinks: Vec<usize> = (0..k).filter(|&v| outdeg[v] == 0).collect();
    if sources.len() != 1 || sinks.len() != 1 {
        return Err(format!(
            "component with nodes {:?} has {} sources and {} sinks (a two-terminal SP graph needs exactly one of each)",
            comp,
            sources.len(),
            sinks.len()
        ));
    }
    let source = sources[0];
    let sink = sinks[0];
    if source == sink {
        return Err("source and sink coincide".to_string());
    }

    // DAG test (Kahn) — also verifies reachability from the unique source.
    let mut deg = indeg.clone();
    let mut q = VecDeque::new();
    q.push_back(source);
    let mut topo: Vec<usize> = Vec::new();
    while let Some(v) = q.pop_front() {
        topo.push(v);
        for &ei in edges {
            let s = local[graph.edges[ei].source];
            if s == v {
                let t = local[graph.edges[ei].target];
                deg[t] = deg[t].saturating_sub(1);
                if deg[t] == 0 {
                    q.push_back(t);
                }
            }
        }
    }
    if topo.len() != k {
        return Err(format!(
            "component with nodes {:?} contains a directed cycle (not series-parallel)",
            comp
        ));
    }

    struct Arc {
        from: usize,
        to: usize,
        expr: usize,
        alive: bool,
    }
    let mut arcs: Vec<Arc> = Vec::with_capacity(edges.len() * 2 + 4);
    for &ei in edges {
        let s = local[graph.edges[ei].source];
        let t = local[graph.edges[ei].target];
        let mut nodes = vec![comp[s], comp[t]];
        nodes.sort_unstable();
        nodes.dedup();
        let eid = arena.len();
        arena.push(SpExpr {
            source: comp[s],
            sink: comp[t],
            kind: SpKind::Leaf { edge: ei },
            min_edge: ei,
            nodes,
        });
        arcs.push(Arc {
            from: s,
            to: t,
            expr: eid,
            alive: true,
        });
    }

    let mut guard = 0usize;
    let limit = 8 * (k + edges.len()) + 32;
    loop {
        guard += 1;
        if guard > limit {
            return Err("series/parallel reduction did not converge".to_string());
        }
        // --- parallel reduction: all alive arcs with the same endpoints ---
        let mut by_pair: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (ai, a) in arcs.iter().enumerate() {
            if a.alive {
                by_pair.entry((a.from, a.to)).or_default().push(ai);
            }
        }
        let mut changed = false;
        for ((from, to), list) in by_pair {
            if list.len() < 2 {
                continue;
            }
            // Flatten nested parallel nodes with the same terminals so that
            // parallel compositions are canonical n-ary nodes.  Without this,
            // a sequence like P(Parallel(A,B), C) would produce asymmetric
            // slot splits although all branches share the same terminals.
            let raw: Vec<usize> = list.iter().map(|&ai| arcs[ai].expr).collect();
            let mut branches: Vec<usize> = Vec::with_capacity(raw.len());
            for b in raw {
                match &arena[b].kind {
                    SpKind::Parallel { branches: inner } => {
                        let inner = inner.clone();
                        branches.extend(inner);
                    }
                    _ => branches.push(b),
                }
            }
            let min_edge = branches
                .iter()
                .map(|&b| arena[b].min_edge)
                .min()
                .unwrap_or(usize::MAX);
            let mut nodes: Vec<NodeId> = Vec::new();
            for &b in &branches {
                nodes = merge_sorted(&nodes, &arena[b].nodes);
            }
            let eid = arena.len();
            arena.push(SpExpr {
                source: comp[from],
                sink: comp[to],
                kind: SpKind::Parallel { branches },
                min_edge,
                nodes,
            });
            for &ai in &list {
                arcs[ai].alive = false;
            }
            arcs.push(Arc {
                from,
                to,
                expr: eid,
                alive: true,
            });
            changed = true;
        }
        if changed {
            continue;
        }

        // --- series reduction: v (not source/sink) with in-degree = out-degree = 1 ---
        let mut in_arcs: Vec<Vec<usize>> = vec![Vec::new(); k];
        let mut out_arcs: Vec<Vec<usize>> = vec![Vec::new(); k];
        for (ai, a) in arcs.iter().enumerate() {
            if a.alive {
                out_arcs[a.from].push(ai);
                in_arcs[a.to].push(ai);
            }
        }
        let mut did_series = false;
        for v in 0..k {
            if v == source || v == sink {
                continue;
            }
            if in_arcs[v].len() == 1 && out_arcs[v].len() == 1 {
                let ia = in_arcs[v][0];
                let oa = out_arcs[v][0];
                let left = arcs[ia].expr;
                let right = arcs[oa].expr;
                let from = arcs[ia].from;
                let to = arcs[oa].to;
                let nodes = merge_sorted(&arena[left].nodes, &arena[right].nodes);
                let min_edge = arena[left].min_edge.min(arena[right].min_edge);
                let eid = arena.len();
                arena.push(SpExpr {
                    source: comp[from],
                    sink: comp[to],
                    kind: SpKind::Series {
                        left,
                        right,
                        mid: comp[v],
                    },
                    min_edge,
                    nodes,
                });
                arcs[ia].alive = false;
                arcs[oa].alive = false;
                arcs.push(Arc {
                    from,
                    to,
                    expr: eid,
                    alive: true,
                });
                did_series = true;
                break;
            }
        }
        if did_series {
            continue;
        }
        break;
    }

    let alive: Vec<usize> = arcs
        .iter()
        .enumerate()
        .filter(|(_, a)| a.alive)
        .map(|(i, _)| i)
        .collect();
    if alive.len() == 1 {
        let a = &arcs[alive[0]];
        if a.from == source && a.to == sink {
            return Ok(a.expr);
        }
    }
    Err(format!(
        "component with nodes {:?} is not series-parallel (stuck with {} arc(s) after series/parallel reduction)",
        comp,
        alive.len()
    ))
}

// ---------------------------------------------------------------------------
// Recursive placement
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct Placement {
    pos: BTreeMap<NodeId, Point>,
    height: f64,
}

struct SpEngine<'a> {
    graph: &'a Graph,
    sp: &'a SeriesParallelOptions,
    exprs: &'a [SpExpr],
    /// Effective (label-inflated when requested) sizes per node.
    eff: Vec<(f64, f64)>,
    flow_gap: f64,
    node_gap: f64,
    first: f64,
    last: f64,
}

impl<'a> SpEngine<'a> {
    fn new(
        graph: &'a Graph,
        options: &'a LayoutOptions,
        sp: &'a SeriesParallelOptions,
        exprs: &'a [SpExpr],
    ) -> Self {
        let n = graph.nodes.len();
        let mut eff: Vec<(f64, f64)> = Vec::with_capacity(n);
        for nd in &graph.nodes {
            let mut w = nd.width.max(1e-6);
            let mut h = nd.height.max(1e-6);
            if sp.consider_node_labels && !nd.labels.is_empty() {
                let mut min_x = -w * 0.5;
                let mut max_x = w * 0.5;
                let mut min_y = -h * 0.5;
                let mut max_y = h * 0.5;
                for l in &nd.labels {
                    min_x = min_x.min(l.dx - l.width * 0.5);
                    max_x = max_x.max(l.dx + l.width * 0.5);
                    min_y = min_y.min(l.dy - l.height * 0.5);
                    max_y = max_y.max(l.dy + l.height * 0.5);
                }
                w = 2.0 * min_x.abs().max(max_x.abs());
                h = 2.0 * min_y.abs().max(max_y.abs());
            }
            eff.push((w.max(1e-6), h.max(1e-6)));
        }
        let node_gap = options.node_distance.max(0.0);
        let first = sp.min_first_segment_length.max(0.0);
        let last = sp.min_last_segment_length.max(0.0);
        let edge_gap = sp.edge_edge_distance.max(0.0);
        let min_len = sp.min_edge_length.max(0.0);
        let ned = sp.node_edge_distance.max(0.0);
        let flow_gap = node_gap
            .max(min_len)
            .max(first + last + edge_gap)
            .max(first + edge_gap)
            .max(last + edge_gap)
            .max(ned);
        SpEngine {
            graph,
            sp,
            exprs,
            eff,
            flow_gap,
            node_gap,
            first,
            last,
        }
    }

    fn branch_sketch_key(&self, b: usize) -> (bool, f64, usize) {
        let ex = &self.exprs[b];
        let mut sum = 0.0;
        let mut cnt = 0usize;
        for &nd in &ex.nodes {
            if nd != ex.source && nd != ex.sink {
                sum += self.graph.nodes[nd].center.x;
                cnt += 1;
            }
        }
        if cnt > 0 {
            return (true, sum / cnt as f64, ex.min_edge);
        }
        if let SpKind::Leaf { edge } = &ex.kind {
            let e = &self.graph.edges[*edge];
            if e.route.len() >= 2 {
                return (true, point_at_fraction(&e.route, 0.5).x, ex.min_edge);
            }
        }
        (false, 0.0, ex.min_edge)
    }

    fn place(&self, e: usize) -> Placement {
        let ex = &self.exprs[e];
        match &ex.kind {
            SpKind::Leaf { .. } => {
                let (u, v) = (ex.source, ex.sink);
                let hu = self.eff[u].1;
                let hv = self.eff[v].1;
                let h = 0.5 * hu + 0.5 * hv + self.flow_gap;
                let mut pos = BTreeMap::new();
                pos.insert(u, Point::ZERO);
                pos.insert(v, Point::new(0.0, h));
                Placement { pos, height: h }
            }
            SpKind::Series { left, right, mid } => {
                let l = self.place(*left);
                let r = self.place(*right);
                let height = l.height + r.height;
                let mut pos = l.pos;
                for (node, p) in r.pos {
                    if node == *mid {
                        continue;
                    }
                    pos.insert(node, Point::new(p.x, p.y + l.height));
                }
                Placement { pos, height }
            }
            SpKind::Parallel { branches } => self.place_parallel(e, branches),
        }
    }

    fn place_parallel(&self, e: usize, branches: &[usize]) -> Placement {
        let ex = &self.exprs[e];
        let s = ex.source;
        let t = ex.sink;
        let mut order: Vec<usize> = branches.to_vec();
        if self.sp.from_sketch {
            order.sort_by(|&a, &b| {
                let ka = self.branch_sketch_key(a);
                let kb = self.branch_sketch_key(b);
                ka.0.cmp(&kb.0)
                    .then(ka.1.partial_cmp(&kb.1).unwrap_or(std::cmp::Ordering::Equal))
                    .then(ka.2.cmp(&kb.2))
            });
        }
        let k = order.len();
        if k == 1 {
            return self.place(order[0]);
        }
        let mut placements: Vec<Placement> = order.iter().map(|&b| self.place(b)).collect();
        let hmax = placements.iter().map(|p| p.height).fold(0.0_f64, f64::max);

        // ---- vertical alignment of branch content (excluding terminals) ----
        let ehs = self.eff[s].1;
        let eht = self.eff[t].1;
        let mut at = vec![f64::INFINITY; k];
        let mut ab = vec![f64::NEG_INFINITY; k];
        let mut has_int = vec![false; k];
        for (i, pl) in placements.iter().enumerate() {
            for (&node, p) in &pl.pos {
                if node == s || node == t {
                    continue;
                }
                let eh = self.eff[node].1;
                at[i] = at[i].min(p.y - 0.5 * eh);
                ab[i] = ab[i].max(p.y + 0.5 * eh);
                has_int[i] = true;
            }
        }
        let mut dy = vec![0.0_f64; k];
        if has_int.iter().any(|&b| b) {
            // Attainable shift interval for each branch: the content must keep
            // `flow_gap` between its top and the source bottom, and between its
            // bottom and the sink top.
            let src_bottom = 0.5 * ehs;
            let sink_top = hmax - 0.5 * eht;
            let mut lo = vec![0.0_f64; k];
            let mut hi = vec![0.0_f64; k];
            for i in 0..k {
                if !has_int[i] {
                    continue;
                }
                lo[i] = src_bottom + self.flow_gap - at[i];
                hi[i] = sink_top - self.flow_gap - ab[i];
                if lo[i] > hi[i] {
                    lo[i] = 0.0;
                    hi[i] = 0.0;
                }
            }
            // The alignment metric is the content top / centre / bottom.  For
            // each branch the attainable interval of that metric is
            // [metric_i + lo_i, metric_i + hi_i].  Pick a common target from
            // the intersection of all intervals; when the intersection is
            // empty fall back to the metric of the tallest branch.
            let metric: Vec<f64> = (0..k)
                .map(|i| match self.sp.vertical_alignment {
                    Alignment::Top => at[i],
                    Alignment::Center => 0.5 * (at[i] + ab[i]),
                    Alignment::Bottom => ab[i],
                })
                .collect();
            let mut t_lo = f64::NEG_INFINITY;
            let mut t_hi = f64::INFINITY;
            let mut tallest = 0usize;
            let mut tallest_h = f64::NEG_INFINITY;
            for i in 0..k {
                if !has_int[i] {
                    continue;
                }
                t_lo = t_lo.max(metric[i] + lo[i]);
                t_hi = t_hi.min(metric[i] + hi[i]);
                if placements[i].height > tallest_h {
                    tallest_h = placements[i].height;
                    tallest = i;
                }
            }
            let target = if t_lo <= t_hi {
                0.5 * (t_lo + t_hi)
            } else {
                metric[tallest]
            };
            for i in 0..k {
                if !has_int[i] {
                    continue;
                }
                dy[i] = (target - metric[i]).clamp(lo[i], hi[i]);
            }
        }
        // Apply vertical shifts and compute horizontal extents of internals.
        let mut lx = vec![0.0_f64; k];
        let mut ext = vec![0.0_f64; k];
        for i in 0..k {
            let pl = &mut placements[i];
            let mut min_x = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut count = 0usize;
            for (&node, p) in pl.pos.iter_mut() {
                if node == s || node == t {
                    continue;
                }
                p.y += dy[i];
                let ew = self.eff[node].0;
                min_x = min_x.min(p.x - 0.5 * ew);
                max_x = max_x.max(p.x + 0.5 * ew);
                count += 1;
            }
            if count > 0 {
                lx[i] = min_x;
                ext[i] = (max_x - min_x).max(0.0);
            }
        }

        // ---- horizontal slot assignment around the terminal column ----
        let hgap = self.node_gap.max(self.sp.edge_edge_distance.max(0.0));
        let left_width = |sc: usize| -> f64 {
            if sc == 0 {
                0.0
            } else {
                ext[..sc].iter().sum::<f64>() + hgap * (sc - 1) as f64
            }
        };
        let right_width = |sc: usize| -> f64 {
            let cnt = k - sc;
            if cnt == 0 {
                0.0
            } else {
                ext[sc..].iter().sum::<f64>() + hgap * (cnt - 1) as f64
            }
        };
        let mut split = k / 2;
        let mut best_score = f64::INFINITY;
        for sc in 0..=k {
            let score = left_width(sc).max(right_width(sc));
            if score < best_score - 1e-9 {
                best_score = score;
                split = sc;
            }
        }
        let band = 0.5 * self.eff[s].0.max(self.eff[t].0);
        let band_gap = hgap;
        let mut shift_x = vec![0.0_f64; k];
        let left_total = left_width(split);
        let mut cursor = -(band + band_gap + left_total);
        for i in 0..split {
            shift_x[i] = if ext[i] > 0.0 { cursor - lx[i] } else { cursor };
            cursor += ext[i] + hgap;
        }
        let mut cursor = band + band_gap;
        for i in split..k {
            shift_x[i] = if ext[i] > 0.0 { cursor - lx[i] } else { cursor };
            cursor += ext[i] + hgap;
        }

        // ---- merge branch internals and place the shared terminals ----
        let mut pos: BTreeMap<NodeId, Point> = BTreeMap::new();
        for i in 0..k {
            let pl = &mut placements[i];
            for (&node, p) in pl.pos.iter() {
                if node == s || node == t {
                    continue;
                }
                pos.insert(node, Point::new(p.x + shift_x[i], p.y));
            }
        }
        pos.insert(s, Point::ZERO);
        pos.insert(t, Point::new(0.0, hmax));
        Placement { pos, height: hmax }
    }
}

// ---------------------------------------------------------------------------
// Routing
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SpCtx {
    Direct(usize),
    Top(usize),
    Bottom(usize),
    Vertical,
}

fn simplify_in_place(route: &mut Vec<Point>) {
    let original = route.clone();
    let cleaned = crate::validation::simplify_collinear(route, 1e-9);
    *route = cleaned;
    if route.len() < 2 && original.len() >= 2 {
        *route = vec![original[0], *original.last().unwrap()];
    }
}

fn quad_points(p0: Point, ctrl: Point, p1: Point, samples: usize) -> Vec<Point> {
    let n = samples.max(2);
    let mut out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let mt = 1.0 - t;
        out.push(p0 * (mt * mt) + ctrl * (2.0 * mt * t) + p1 * (t * t));
    }
    out[0] = p0;
    out[n] = p1;
    out
}

fn chamfer_route(
    route: &[Point],
    cut: f64,
    ratio: f64,
    keep_first: f64,
    keep_last: f64,
) -> Vec<Point> {
    let n = route.len();
    if n < 3 || cut <= 1e-9 {
        return route.to_vec();
    }
    let mut out: Vec<Point> = Vec::with_capacity(n + 4);
    out.push(route[0]);
    for i in 1..(n - 1) {
        let prev = route[i - 1];
        let cur = route[i];
        let next = route[i + 1];
        let vin = cur - prev;
        let vout = next - cur;
        let lin = vin.length();
        let lout = vout.length();
        if lin < 1e-6 || lout < 1e-6 {
            out.push(cur);
            continue;
        }
        let uin = vin / lin;
        let uout = vout / lout;
        if (uin.dot(uout).abs() - 1.0).abs() < 1e-6 {
            out.push(cur);
            continue;
        }
        let mut cin = cut.min(0.45 * lin);
        let mut cout = (cut * ratio).min(0.45 * lout);
        if i == 1 {
            cin = cin.min((lin - keep_first).max(0.0));
        }
        if i == n - 2 {
            cout = cout.min((lout - keep_last).max(0.0));
        }
        if cin <= 1e-6 || cout <= 1e-6 {
            out.push(cur);
            continue;
        }
        // For an exact 45-degree chamfer (octilinear) make both cuts equal.
        if (ratio - 1.0).abs() < 1e-12 {
            let c = cin.min(cout);
            cin = c;
            cout = c;
        }
        out.push(cur - uin * cin);
        out.push(cur + uout * cout);
    }
    out.push(*route.last().unwrap());
    simplify_in_place(&mut out);
    out
}

struct SpRouter<'a> {
    graph: &'a Graph,
    sp: &'a SeriesParallelOptions,
    obstacles: Vec<Rect>,
    first: f64,
    last: f64,
    edge_gap: f64,
    port_out: Vec<f64>,
    port_in: Vec<f64>,
    ctx: Vec<SpCtx>,
    lane_index: Vec<usize>,
    lane_count: Vec<usize>,
}

impl<'a> SpRouter<'a> {
    fn hits(&self, s: usize, t: usize, route: &[Point], margin: f64) -> bool {
        if route.len() < 2 {
            return false;
        }
        for (ni, rect) in self.obstacles.iter().enumerate() {
            if ni == s || ni == t {
                continue;
            }
            if self.graph.is_ancestor(ni, s)
                || self.graph.is_ancestor(ni, t)
                || self.graph.is_ancestor(s, ni)
                || self.graph.is_ancestor(t, ni)
            {
                continue;
            }
            if rect.width <= 2.0 * margin || rect.height <= 2.0 * margin {
                continue;
            }
            if route
                .windows(2)
                .any(|w| segment_intersects_rect_interior(w[0], w[1], rect, margin))
            {
                return true;
            }
        }
        false
    }

    fn z_channels(&self, s: usize, t: usize) -> [f64; 5] {
        let sr = self.graph.nodes[s].rect();
        let tr = self.graph.nodes[t].rect();
        let span = (tr.top() - sr.bottom()).max(1.0);
        [
            sr.bottom() + self.first,
            tr.top() - self.last,
            sr.bottom() + 0.5 * span,
            sr.bottom() + 0.3 * span,
            sr.bottom() + 0.7 * span,
        ]
    }

    fn z_route(&self, s: usize, t: usize, sx: f64, tx: f64, channels: &[f64]) -> Vec<Point> {
        let sr = self.graph.nodes[s].rect();
        let tr = self.graph.nodes[t].rect();
        let mut best: Option<Vec<Point>> = None;
        for &ch in channels {
            if ch <= sr.bottom() + 0.5 || ch >= tr.top() - 0.5 {
                continue;
            }
            let mut route = vec![
                Point::new(sx, sr.bottom()),
                Point::new(sx, ch),
                Point::new(tx, ch),
                Point::new(tx, tr.top()),
            ];
            simplify_in_place(&mut route);
            if !self.hits(s, t, &route, 0.3) {
                return route;
            }
            if best.is_none() {
                best = Some(route);
            }
        }
        if let Some(r) = best {
            return r;
        }
        let ch = 0.5 * (sr.bottom() + tr.top());
        let mut route = vec![
            Point::new(sx, sr.bottom()),
            Point::new(sx, ch),
            Point::new(tx, ch),
            Point::new(tx, tr.top()),
        ];
        simplify_in_place(&mut route);
        route
    }

    fn direct_route(&self, ei: usize, _p: usize) -> Vec<Point> {
        let e = &self.graph.edges[ei];
        let s = e.source;
        let t = e.target;
        let sr = self.graph.nodes[s].rect();
        let tr = self.graph.nodes[t].rect();
        let xc_s = self.graph.nodes[s].center.x;
        let xc_t = self.graph.nodes[t].center.x;
        let count = self.lane_count[ei];
        let lane = self.lane_index[ei];
        match self.sp.port_style {
            SeriesParallelPortStyle::Distributed => {
                let sx = self.port_out[ei];
                let tx = self.port_in[ei];
                if (sx - tx).abs() < 0.75 {
                    vec![Point::new(sx, sr.bottom()), Point::new(tx, tr.top())]
                } else {
                    let ch = 0.5 * (sr.bottom() + tr.top());
                    vec![
                        Point::new(sx, sr.bottom()),
                        Point::new(sx, ch),
                        Point::new(tx, ch),
                        Point::new(tx, tr.top()),
                    ]
                }
            }
            SeriesParallelPortStyle::Centered => {
                let xc = 0.5 * (xc_s + xc_t);
                if count <= 1 {
                    if (xc_s - xc_t).abs() < 0.75 {
                        return vec![Point::new(xc_s, sr.bottom()), Point::new(xc_t, tr.top())];
                    }
                    let ch = 0.5 * (sr.bottom() + tr.top());
                    return vec![
                        Point::new(xc_s, sr.bottom()),
                        Point::new(xc_s, ch),
                        Point::new(xc_t, ch),
                        Point::new(xc_t, tr.top()),
                    ];
                }
                let band = 0.5 * self.eff_width(s).max(self.eff_width(t));
                let usable = (band * 0.7).max(0.0);
                let step = if count > 1 {
                    self.edge_gap.min(2.0 * usable / (count - 1) as f64)
                } else {
                    0.0
                };
                let lane_x = xc + (lane as f64 - (count as f64 - 1.0) * 0.5) * step;
                let y_top = sr.bottom() + self.first;
                let y_bot = tr.top() - self.last;
                if y_top >= y_bot - 0.5 {
                    let ch = 0.5 * (sr.bottom() + tr.top());
                    return vec![
                        Point::new(xc_s, sr.bottom()),
                        Point::new(xc_s, ch),
                        Point::new(xc_t, ch),
                        Point::new(xc_t, tr.top()),
                    ];
                }
                vec![
                    Point::new(xc, sr.bottom()),
                    Point::new(xc, y_top),
                    Point::new(lane_x, y_top),
                    Point::new(lane_x, y_bot),
                    Point::new(xc, y_bot),
                    Point::new(xc, tr.top()),
                ]
            }
        }
    }

    fn eff_width(&self, node: NodeId) -> f64 {
        // Recover the effective width from the obstacle rectangle (label
        // envelope when labels are considered).
        self.obstacles[node].width
    }

    fn orthogonal_route(&self, ei: usize) -> Vec<Point> {
        let e = &self.graph.edges[ei];
        let s = e.source;
        let t = e.target;
        let sr = self.graph.nodes[s].rect();
        let tr = self.graph.nodes[t].rect();
        let sx = self.port_out[ei];
        let tx = self.port_in[ei];
        let mut route: Vec<Point> = match self.ctx[ei] {
            SpCtx::Vertical => {
                if (sx - tx).abs() < 0.75 {
                    vec![Point::new(sx, sr.bottom()), Point::new(tx, tr.top())]
                } else {
                    self.z_route(s, t, sx, tx, &self.z_channels(s, t))
                }
            }
            SpCtx::Top(_pi) => {
                let ch = sr.bottom() + self.first;
                if !self.sp.route_edges_in_flow {
                    let sc = sr.center();
                    let side = if tx > sc.x + 1.0 {
                        Some(Point::new(sr.right(), sc.y))
                    } else if tx < sc.x - 1.0 {
                        Some(Point::new(sr.left(), sc.y))
                    } else {
                        None
                    };
                    if let Some(st) = side {
                        let mut cand = vec![st, Point::new(tx, st.y), Point::new(tx, tr.top())];
                        let first_len = (tx - st.x).abs();
                        simplify_in_place(&mut cand);
                        if first_len >= self.first - 1e-9 && !self.hits(s, t, &cand, 0.3) {
                            return self.finish_style(ei, cand);
                        }
                    }
                }
                vec![
                    Point::new(sx, sr.bottom()),
                    Point::new(sx, ch),
                    Point::new(tx, ch),
                    Point::new(tx, tr.top()),
                ]
            }
            SpCtx::Bottom(_pi) => {
                let ch = tr.top() - self.last;
                if !self.sp.route_edges_in_flow {
                    let tc = tr.center();
                    if sx < tr.left() - 2.0 || sx > tr.right() + 2.0 {
                        let end_x = if sx < tr.left() {
                            tr.left()
                        } else {
                            tr.right()
                        };
                        let mut cand = vec![
                            Point::new(sx, sr.bottom()),
                            Point::new(sx, tc.y),
                            Point::new(end_x, tc.y),
                        ];
                        let last_len = (end_x - sx).abs();
                        simplify_in_place(&mut cand);
                        if last_len >= self.last - 1e-9 && !self.hits(s, t, &cand, 0.3) {
                            return self.finish_style(ei, cand);
                        }
                    }
                }
                vec![
                    Point::new(sx, sr.bottom()),
                    Point::new(sx, ch),
                    Point::new(tx, ch),
                    Point::new(tx, tr.top()),
                ]
            }
            SpCtx::Direct(pi) => self.direct_route(ei, pi),
        };
        simplify_in_place(&mut route);
        if self.hits(s, t, &route, 0.3) {
            let ch = self.z_channels(s, t);
            route = self.z_route(s, t, sx, tx, &ch);
        }
        self.finish_style(ei, route)
    }

    fn finish_style(&self, ei: usize, ortho: Vec<Point>) -> Vec<Point> {
        let e = &self.graph.edges[ei];
        let s = e.source;
        let t = e.target;
        match self.sp.routing {
            RoutingStyle::Orthogonal | RoutingStyle::Organic | RoutingStyle::Bundled => ortho,
            RoutingStyle::Straight => {
                let (a, b) = clip_segment_to_rects(
                    self.graph.nodes[s].center,
                    &self.graph.nodes[s].rect(),
                    self.graph.nodes[t].center,
                    &self.graph.nodes[t].rect(),
                );
                vec![a, b]
            }
            RoutingStyle::Curved => {
                if ortho.len() < 2 {
                    return ortho;
                }
                let start = ortho[0];
                let end = *ortho.last().unwrap();
                let mid = start.lerp(end, 0.5);
                let d = end - start;
                let nrm = if d.length() > 1e-9 {
                    d.perp() / d.length()
                } else {
                    Point::ZERO
                };
                let ctrl = mid + nrm * (0.18 * d.length());
                let mut route = quad_points(start, ctrl, end, 14);
                simplify_in_place(&mut route);
                route
            }
            RoutingStyle::Polyline | RoutingStyle::Octilinear => {
                let octi = self.sp.routing == RoutingStyle::Octilinear;
                let (cut, ratio) = if octi {
                    (self.sp.octilinear_segment_length.max(1.0), 1.0)
                } else {
                    let min_slope = self.sp.min_slope.abs().clamp(0.15, 3.0);
                    (
                        self.sp.min_polyline_distance.max(6.0),
                        (1.0 / min_slope).clamp(0.4, 2.5),
                    )
                };
                let cand = chamfer_route(&ortho, cut, ratio, self.first, self.last);
                if cand.len() >= 2 && cand != ortho && !self.hits(s, t, &cand, 0.3) {
                    cand
                } else {
                    ortho
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// Apply the Series-Parallel layout.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source >= n || e.target >= n {
            return Err(LayoutError::invalid_input(format!(
                "edge {ei} has out-of-range endpoint ({} -> {})",
                e.source, e.target
            )));
        }
    }
    let sp = &options.series_parallel;
    let forest = match recognize(graph) {
        Ok(f) => f,
        Err(msg) => {
            if sp.fallback_to_hierarchical {
                return super::hierarchical::layout(graph, options);
            }
            return Err(LayoutError::not_series_parallel(msg));
        }
    };

    let engine = SpEngine::new(graph, options, sp, &forest.exprs);

    // Place every component in its own origin-relative frame.
    struct Comp {
        first_node: usize,
        nodes: Vec<NodeId>,
        positions: Vec<Point>,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    }
    let mut comps: Vec<Comp> = Vec::new();
    let mut final_pos: Vec<Option<Point>> = vec![None; n];

    for &root in &forest.roots {
        let pl = engine.place(root);
        let mut nodes: Vec<NodeId> = pl.pos.keys().copied().collect();
        nodes.sort_unstable();
        let positions: Vec<Point> = nodes.iter().map(|&u| pl.pos[&u]).collect();
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for (i, &u) in nodes.iter().enumerate() {
            let (ew, eh) = engine.eff[u];
            min_x = min_x.min(positions[i].x - 0.5 * ew);
            max_x = max_x.max(positions[i].x + 0.5 * ew);
            min_y = min_y.min(positions[i].y - 0.5 * eh);
            max_y = max_y.max(positions[i].y + 0.5 * eh);
        }
        comps.push(Comp {
            first_node: nodes[0],
            nodes,
            positions,
            min_x,
            min_y,
            max_x,
            max_y,
        });
    }
    for &u in &forest.isolated {
        let (ew, eh) = engine.eff[u];
        comps.push(Comp {
            first_node: u,
            nodes: vec![u],
            positions: vec![Point::ZERO],
            min_x: -0.5 * ew,
            min_y: -0.5 * eh,
            max_x: 0.5 * ew,
            max_y: 0.5 * eh,
        });
    }
    // Deterministic component order.
    comps.sort_by_key(|c| c.first_node);

    // Shelf-pack the components.
    let node_gap = options.node_distance.max(0.0);
    let comp_gap = options.component_spacing.max(node_gap).max(0.0);
    let total_area: f64 = comps
        .iter()
        .map(|c| ((c.max_x - c.min_x).max(1.0)) * ((c.max_y - c.min_y).max(1.0)))
        .sum();
    let max_w = comps
        .iter()
        .map(|c| c.max_x - c.min_x)
        .fold(0.0_f64, f64::max);
    let target_width = (total_area.sqrt() * 1.5).max(max_w).max(1.0);
    let mut cursor_x = 0.0_f64;
    let mut cursor_y = 0.0_f64;
    let mut row_h = 0.0_f64;
    for c in &comps {
        let w = c.max_x - c.min_x;
        let h = c.max_y - c.min_y;
        if cursor_x > 0.0 && cursor_x + w > target_width + 1e-9 {
            cursor_y += row_h + comp_gap;
            cursor_x = 0.0;
            row_h = 0.0;
        }
        let ox = cursor_x - c.min_x;
        let oy = cursor_y - c.min_y;
        for (i, &u) in c.nodes.iter().enumerate() {
            final_pos[u] = Some(c.positions[i] + Point::new(ox, oy));
        }
        cursor_x += w + comp_gap;
        row_h = row_h.max(h);
    }
    // Safety net: any node not covered (should not happen) goes to the right.
    let mut extra_x = 0.0_f64;
    for u in 0..n {
        if final_pos[u].is_none() {
            final_pos[u] = Some(Point::new(extra_x, cursor_y + row_h + comp_gap));
            extra_x += engine.eff[u].0 + node_gap;
        }
    }

    // Translate to margin and write node centres.
    let margin = options.margin.max(0.0);
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    for u in 0..n {
        let p = final_pos[u].unwrap();
        min_x = min_x.min(p.x - 0.5 * graph.nodes[u].width);
        min_y = min_y.min(p.y - 0.5 * graph.nodes[u].height);
    }
    let shift = Point::new(margin - min_x, margin - min_y);
    drop(engine);
    for u in 0..n {
        graph.nodes[u].center = final_pos[u].unwrap() + shift;
    }

    if graph.edges.is_empty() {
        return Ok(());
    }

    // ---------------- routing ----------------
    let m = graph.edges.len();
    let mut parent = vec![usize::MAX; forest.exprs.len()];
    for (pi, ex) in forest.exprs.iter().enumerate() {
        match &ex.kind {
            SpKind::Leaf { .. } => {}
            SpKind::Series { left, right, .. } => {
                parent[*left] = pi;
                parent[*right] = pi;
            }
            SpKind::Parallel { branches } => {
                for &b in branches {
                    parent[b] = pi;
                }
            }
        }
    }
    let mut leaf_of_edge = vec![usize::MAX; m];
    for (ei, ex) in forest.exprs.iter().enumerate() {
        if let SpKind::Leaf { edge } = ex.kind {
            leaf_of_edge[edge] = ei;
        }
    }

    // Context classification: first (lowest) parallel ancestor at which the
    // edge touches a shared terminal.
    let mut ctx = vec![SpCtx::Vertical; m];
    for ei in 0..m {
        let s = graph.edges[ei].source;
        let t = graph.edges[ei].target;
        let leaf = leaf_of_edge[ei];
        if leaf == usize::MAX {
            continue;
        }
        let mut cur = leaf;
        while parent[cur] != usize::MAX {
            let pi = parent[cur];
            if matches!(forest.exprs[pi].kind, SpKind::Parallel { .. }) {
                let pe = &forest.exprs[pi];
                if s == pe.source && t == pe.sink {
                    ctx[ei] = SpCtx::Direct(pi);
                    break;
                } else if s == pe.source {
                    ctx[ei] = SpCtx::Top(pi);
                    break;
                } else if t == pe.sink {
                    ctx[ei] = SpCtx::Bottom(pi);
                    break;
                }
            }
            cur = pi;
        }
    }
    // Direct lanes.
    let mut lane_index = vec![0usize; m];
    let mut lane_count = vec![1usize; m];
    for (pi, ex) in forest.exprs.iter().enumerate() {
        if let SpKind::Parallel { branches } = &ex.kind {
            let mut direct_edges: Vec<usize> = Vec::new();
            for &b in branches {
                if let SpKind::Leaf { edge } = forest.exprs[b].kind {
                    direct_edges.push(edge);
                }
            }
            direct_edges.sort_unstable();
            let cnt = direct_edges.len();
            for (k, &edge) in direct_edges.iter().enumerate() {
                if ctx[edge] == SpCtx::Direct(pi) {
                    lane_index[edge] = k;
                    lane_count[edge] = cnt;
                }
            }
        }
    }

    // Ports.
    let mut out_lists: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut in_lists: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (ei, e) in graph.edges.iter().enumerate() {
        out_lists[e.source].push(ei);
        in_lists[e.target].push(ei);
    }
    for list in &mut out_lists {
        list.sort_by(|&a, &b| {
            let ta = graph.nodes[graph.edges[a].target].center.x;
            let tb = graph.nodes[graph.edges[b].target].center.x;
            ta.partial_cmp(&tb)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
    }
    for list in &mut in_lists {
        list.sort_by(|&a, &b| {
            let sa = graph.nodes[graph.edges[a].source].center.x;
            let sb = graph.nodes[graph.edges[b].source].center.x;
            sa.partial_cmp(&sb)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
    }
    let mut port_out: Vec<f64> = graph
        .edges
        .iter()
        .map(|e| graph.nodes[e.source].center.x)
        .collect();
    let mut port_in: Vec<f64> = graph
        .edges
        .iter()
        .map(|e| graph.nodes[e.target].center.x)
        .collect();
    if sp.port_style == SeriesParallelPortStyle::Distributed {
        for v in 0..n {
            let cw = graph.nodes[v].width;
            let inset = (cw * 0.12).min(10.0);
            let usable = (cw - 2.0 * inset).max(0.0);
            let cx = graph.nodes[v].center.x;
            let out = &out_lists[v];
            if out.len() > 1 {
                for (i, &ei) in out.iter().enumerate() {
                    port_out[ei] = cx - 0.5 * usable + usable * i as f64 / (out.len() - 1) as f64;
                }
            }
            let inc = &in_lists[v];
            if inc.len() > 1 {
                for (i, &ei) in inc.iter().enumerate() {
                    port_in[ei] = cx - 0.5 * usable + usable * i as f64 / (inc.len() - 1) as f64;
                }
            }
        }
    }

    let engine2 = SpEngine::new(graph, options, sp, &forest.exprs);
    // Obstacle rectangles (label envelopes when labels are considered).
    let mut obstacles: Vec<Rect> = Vec::with_capacity(n);
    for (i, nd) in graph.nodes.iter().enumerate() {
        let (ew, eh) = engine2.eff[i];
        if sp.consider_node_labels && !nd.labels.is_empty() {
            obstacles.push(Rect::from_center(nd.center, ew, eh));
        } else {
            obstacles.push(nd.rect());
        }
    }

    let router = SpRouter {
        graph,
        sp,
        obstacles,
        first: engine2.first,
        last: engine2.last,
        edge_gap: sp.edge_edge_distance.max(0.0),
        port_out,
        port_in,
        ctx,
        lane_index,
        lane_count,
    };

    let mut routes: Vec<Vec<Point>> = vec![Vec::new(); m];
    for ei in 0..m {
        routes[ei] = router.orthogonal_route(ei);
    }

    for ei in 0..m {
        let mut route = std::mem::take(&mut routes[ei]);
        simplify_in_place(&mut route);
        if route.iter().any(|p| !p.is_finite()) || route.len() < 2 {
            let s = graph.edges[ei].source;
            let t = graph.edges[ei].target;
            let (a, b) = clip_segment_to_rects(
                graph.nodes[s].center,
                &graph.nodes[s].rect(),
                graph.nodes[t].center,
                &graph.nodes[t].rect(),
            );
            route = vec![a, b];
        }
        if sp.place_edge_labels {
            for label in &mut graph.edges[ei].labels {
                label.position = Some(point_at_fraction(&route, label.preferred_ratio));
            }
        } else {
            for label in &mut graph.edges[ei].labels {
                label.position = None;
            }
        }
        graph.edges[ei].route = route;
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// Unit tests for the recogniser and tree reconstruction
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::Node;
    use crate::options::LayoutOptions;

    fn chain(n: usize) -> Graph {
        let mut g = Graph::new();
        for i in 0..n {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for i in 0..(n - 1) {
            g.add_edge(i, i + 1);
        }
        g
    }

    fn collect_edges(exprs: &[SpExpr], e: usize, out: &mut Vec<usize>) {
        match &exprs[e].kind {
            SpKind::Leaf { edge } => out.push(*edge),
            SpKind::Series { left, right, .. } => {
                collect_edges(exprs, *left, out);
                collect_edges(exprs, *right, out);
            }
            SpKind::Parallel { branches } => {
                for &b in branches {
                    collect_edges(exprs, b, out);
                }
            }
        }
    }

    fn collect_nodes(exprs: &[SpExpr], e: usize, out: &mut BTreeSet<NodeId>) {
        out.extend(exprs[e].nodes.iter().copied());
    }

    #[test]
    fn recognises_chain_and_diamond() {
        let g = chain(4);
        let f = recognize(&g).unwrap();
        assert_eq!(f.roots.len(), 1);
        assert!(f.isolated.is_empty());
        let mut es = Vec::new();
        collect_edges(&f.exprs, f.roots[0], &mut es);
        es.sort_unstable();
        assert_eq!(es, vec![0, 1, 2]);

        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        let f = recognize(&g).unwrap();
        let mut es = Vec::new();
        collect_edges(&f.exprs, f.roots[0], &mut es);
        es.sort_unstable();
        assert_eq!(es, vec![0, 1, 2, 3]);
        let mut ns = BTreeSet::new();
        collect_nodes(&f.exprs, f.roots[0], &mut ns);
        assert_eq!(ns.into_iter().collect::<Vec<_>>(), vec![0, 1, 2, 3]);
    }

    #[test]
    fn parallel_edges_are_recognised() {
        let mut g = Graph::new();
        g.add_node(Node::at("a", 0.0, 0.0));
        g.add_node(Node::at("b", 0.0, 0.0));
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        let f = recognize(&g).unwrap();
        let root = &f.exprs[f.roots[0]];
        assert!(matches!(root.kind, SpKind::Parallel { .. }));
    }

    #[test]
    fn rejects_wheatstone_k4_and_cycles() {
        // Wheatstone bridge.
        let mut g = Graph::new();
        for i in 0..6 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        // 0=s,1=a,2=b,3=t
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        assert!(recognize(&g).is_err());

        // Transitive orientation of K4 (0 -> 1,2,3; 1 -> 2,3; 2 -> 3).
        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for a in 0..4 {
            for b in (a + 1)..4 {
                g.add_edge(a, b);
            }
        }
        assert!(recognize(&g).is_err());

        // Directed cycle.
        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for i in 0..4 {
            g.add_edge(i, (i + 1) % 4);
        }
        assert!(recognize(&g).is_err());
    }

    #[test]
    fn self_loop_is_rejected() {
        let mut g = Graph::new();
        g.add_node(Node::at("a", 0.0, 0.0));
        g.add_node(Node::at("b", 0.0, 0.0));
        g.add_edge(0, 1);
        g.add_edge(1, 1);
        assert!(recognize(&g).is_err());
    }

    #[test]
    fn disconnected_collection_recognised() {
        let mut g = chain(3);
        g.add_node(Node::at("x", 0.0, 0.0));
        g.add_node(Node::at("y", 0.0, 0.0));
        g.add_node(Node::at("z", 0.0, 0.0));
        let f = recognize(&g).unwrap();
        assert_eq!(f.roots.len(), 1);
        assert_eq!(f.isolated, vec![3, 4, 5]);
    }

    #[test]
    fn layout_diamond_is_orthogonal_and_overlap_free() {
        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for &(a, b) in &[(0usize, 1usize), (0, 2), (1, 3), (2, 3)] {
            g.add_edge(a, b);
        }
        let opts = LayoutOptions::default();
        layout(&mut g, &opts).unwrap();
        let audit = crate::validation::audit_orthogonal(&g, 0.1);
        assert!(
            audit.is_clean(),
            "audit not clean: nonorth={:?} endpoints={:?} crossings={:?}",
            audit.non_orthogonal_edges,
            audit.route_endpoint_issues,
            audit.route_node_crossings
        );
        assert!(crate::validation::structural_issues(&g, 0.75).is_empty());
    }
}
