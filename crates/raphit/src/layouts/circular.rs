//! Circular layout.
//!
//! Raphit's circular / partition layout works in four stages:
//!
//! 1. **Partitioning.**  Nodes are grouped into *partitions* according to
//!    [`CircularPartition`]: one cycle (`SingleCycle`), biconnected components
//!    with articulation vertices assigned to their largest block (`BccCompact`)
//!    or promoted to singleton partitions (`BccIsolated`), or custom groups
//!    (`CustomGroups`, derived from node parents, tables or node types —
//!    whichever is available).
//! 2. **Partition contents.**  Every partition is laid out in its own local
//!    coordinate system (`Circle`, `Disk`, `OrganicDisk`, `CompactDisk`), see
//!    [`CircularPartitionStyle`].  Nodes are ordered around the perimeter by
//!    sketch angle (if `from_sketch`), otherwise by a deterministic
//!    connectivity/BFS + barycenter crossing-minimisation heuristic; node
//!    types (colour/label) are kept contiguous.  Circle radii are computed by
//!    binary-searching the smallest circle on which the required angular gaps
//!    (from the actual node circumradii and the minimal node distance) fit.
//!    Fixed radii are honoured as a lower bound; if a fixed radius is too
//!    small for an overlap-free arrangement it is enlarged.
//! 3. **Partition tree.**  Partitions are connected by inter-partition edges
//!    and arranged in a radial tree: a BFS spanning tree of every partition
//!    component is laid out with wedge-proportional child angles (preferred
//!    child wedge, maximal deviation, compactness factor).  Each partition
//!    circle is then placed with a deterministic collision-aware search
//!    (angles within the wedge, increasing radial distance) so that bounding
//!    discs never overlap.  Separate partition components are shelf-packed.
//! 4. **Edge routing.**  All edges receive explicit full polylines with
//!    endpoints on the node borders.  Interior, inter-partition and
//!    circle-neighbour edges use their own styles; routing policies decide
//!    which intra-partition edges are drawn as exterior arcs around the
//!    partition's outer circle (with `circle_distance`, per-lane
//!    `edge_to_edge_distance`, `preferred_angle`, `curve_length` and
//!    `smoothness`).  Optional edge bundling pulls the midpoints of a group
//!    of edges towards their common mean.  Self-loops and parallel edges get
//!    their own routes.
//!
//! All choices are deterministic (index order, `Rng::for_domain(seed, tag)`
//! only for a start-angle rotation).  The caller should normally go through
//! [`crate::apply_layout`]; circular does not use the central orientation
//! transform (the layout is rotationally symmetric).

use crate::errors::LayoutResult;
use crate::geometry::{
    clip_endpoint_to_rect, closest_point_on_segment, segment_intersects_rect_interior, Point,
};
use crate::graph::{point_at_fraction, Graph, NodeId};
use crate::options::{
    CircularEdgeRouting, CircularOptions, CircularPartition, CircularPartitionStyle,
    EdgeCurveStyle, LayoutOptions, NodeTypePolicy,
};
use crate::rng::Rng;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use super::compact_disk::{self, PackMode};

const TAU: f64 = std::f64::consts::TAU;
const GOLDEN_ANGLE: f64 = 2.399_963_229_728_653;
/// Domain separator for seed-derived rotations.
const CIRCULAR_DOMAIN: u64 = 0xC1_52_43_55_4C;

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/// Apply the Circular layout.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    if graph.nodes.is_empty() {
        return Ok(());
    }
    let selected: BTreeSet<usize> = options
        .selected_nodes
        .iter()
        .copied()
        .filter(|&i| i < graph.nodes.len())
        .collect();
    if options.circular.selected_only && !selected.is_empty() && selected.len() < graph.nodes.len()
    {
        return layout_selected_only(graph, options, &selected);
    }
    layout_full(graph, options)
}

// ---------------------------------------------------------------------------
// Partitioning
// ---------------------------------------------------------------------------

struct Partitioning {
    groups: Vec<Vec<NodeId>>,
    partition_of: Vec<usize>,
}

fn partition_single_cycle(graph: &Graph) -> Partitioning {
    let n = graph.nodes.len();
    Partitioning {
        groups: vec![(0..n).collect()],
        partition_of: vec![0; n],
    }
}

/// Tarjan's algorithm for vertex-biconnected blocks (edge stack, parallel
/// edges are handled by edge ids).  Self-loops are ignored; bridges form
/// two-node blocks.  Each block is sorted and blocks are sorted for
/// determinism.
fn biconnected_blocks(graph: &Graph) -> Vec<Vec<NodeId>> {
    let n = graph.nodes.len();
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source == e.target || e.source >= n || e.target >= n {
            continue;
        }
        adj[e.source].push((e.target, ei));
        adj[e.target].push((e.source, ei));
    }
    for a in &mut adj {
        a.sort_unstable();
    }
    let mut disc = vec![-1i32; n];
    let mut low = vec![0i32; n];
    let mut timer = 0i32;
    let mut estack: Vec<usize> = Vec::new();
    let mut blocks: Vec<Vec<NodeId>> = Vec::new();
    for root in 0..n {
        if disc[root] != -1 {
            continue;
        }
        bcc_dfs(
            root,
            usize::MAX,
            &adj,
            &graph.edges,
            &mut disc,
            &mut low,
            &mut timer,
            &mut estack,
            &mut blocks,
        );
        // A well-formed DFS leaves the edge stack empty after every root.
        estack.clear();
    }
    for b in &mut blocks {
        b.sort_unstable();
        b.dedup();
    }
    blocks.sort();
    blocks
}

#[allow(clippy::too_many_arguments)]
fn bcc_dfs(
    u: usize,
    parent_edge: usize,
    adj: &[Vec<(usize, usize)>],
    edges: &[crate::graph::Edge],
    disc: &mut [i32],
    low: &mut [i32],
    timer: &mut i32,
    estack: &mut Vec<usize>,
    blocks: &mut Vec<Vec<NodeId>>,
) {
    disc[u] = *timer;
    low[u] = *timer;
    *timer += 1;
    for &(v, eid) in &adj[u] {
        if eid == parent_edge {
            continue;
        }
        if disc[v] == -1 {
            estack.push(eid);
            bcc_dfs(v, eid, adj, edges, disc, low, timer, estack, blocks);
            low[u] = low[u].min(low[v]);
            if low[v] >= disc[u] {
                let mut block = Vec::new();
                while let Some(e) = estack.pop() {
                    block.push(edges[e].source);
                    block.push(edges[e].target);
                    if e == eid {
                        break;
                    }
                }
                block.sort_unstable();
                block.dedup();
                blocks.push(block);
            }
        } else if disc[v] < disc[u] {
            // Back edge to an ancestor (also catches parallel edges to the
            // parent because only the tree edge id is skipped).
            estack.push(eid);
            low[u] = low[u].min(disc[v]);
        }
    }
}

fn partition_by_bcc(graph: &Graph, isolated_articulations: bool) -> Partitioning {
    let n = graph.nodes.len();
    let blocks = biconnected_blocks(graph);
    let mut node_blocks: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (bi, b) in blocks.iter().enumerate() {
        for &u in b {
            node_blocks[u].push(bi);
        }
    }
    let mut groups: Vec<Vec<NodeId>> = Vec::new();
    let mut partition_of = vec![usize::MAX; n];
    if !isolated_articulations {
        // BCC Compact: every articulation node is assigned to exactly one
        // block — the largest block, ties by lowest block index.
        let mut owner = vec![usize::MAX; n];
        for u in 0..n {
            if node_blocks[u].len() > 1 {
                let mut best = node_blocks[u][0];
                for &bi in &node_blocks[u][1..] {
                    let better = blocks[bi].len() > blocks[best].len()
                        || (blocks[bi].len() == blocks[best].len() && bi < best);
                    if better {
                        best = bi;
                    }
                }
                owner[u] = best;
            } else if node_blocks[u].len() == 1 {
                owner[u] = node_blocks[u][0];
            }
        }
        for (bi, b) in blocks.iter().enumerate() {
            let nodes: Vec<NodeId> = b.iter().copied().filter(|&u| owner[u] == bi).collect();
            if !nodes.is_empty() {
                let pi = groups.len();
                for &u in &nodes {
                    partition_of[u] = pi;
                }
                groups.push(nodes);
            }
        }
        for u in 0..n {
            if partition_of[u] == usize::MAX {
                let pi = groups.len();
                partition_of[u] = pi;
                groups.push(vec![u]);
            }
        }
    } else {
        // BCC Isolated: every articulation node gets its own singleton
        // partition; the remaining nodes stay in their unique block.
        for (bi, b) in blocks.iter().enumerate() {
            let _ = bi;
            let nodes: Vec<NodeId> = b
                .iter()
                .copied()
                .filter(|&u| node_blocks[u].len() == 1)
                .collect();
            if !nodes.is_empty() {
                let pi = groups.len();
                for &u in &nodes {
                    partition_of[u] = pi;
                }
                groups.push(nodes);
            }
        }
        for u in 0..n {
            if partition_of[u] == usize::MAX {
                let pi = groups.len();
                partition_of[u] = pi;
                groups.push(vec![u]);
            }
        }
    }
    Partitioning {
        groups,
        partition_of,
    }
}

fn partition_custom_groups(graph: &Graph, options: &LayoutOptions) -> Partitioning {
    let n = graph.nodes.len();
    let mut keyed: BTreeMap<(u8, usize), Vec<NodeId>> = BTreeMap::new();
    let has_parents = graph.nodes.iter().any(|nd| nd.parent.is_some());
    let has_tables = graph.nodes.iter().any(|nd| nd.table.is_some());
    let types: Option<Vec<usize>> = if options.node_types != NodeTypePolicy::None {
        Some(options.node_types.type_ids(graph, false))
    } else {
        None
    };
    if has_parents {
        for (i, nd) in graph.nodes.iter().enumerate() {
            let key = if let Some(p) = nd.parent {
                (0u8, p)
            } else if let Some(ids) = &types {
                (1u8, ids[i])
            } else {
                (2u8, i)
            };
            keyed.entry(key).or_default().push(i);
        }
    } else if has_tables {
        for (i, nd) in graph.nodes.iter().enumerate() {
            let key = if let Some(t) = nd.table {
                (0u8, t)
            } else if let Some(ids) = &types {
                (1u8, ids[i])
            } else {
                (2u8, i)
            };
            keyed.entry(key).or_default().push(i);
        }
    } else if let Some(ids) = &types {
        for (i, &t) in ids.iter().enumerate() {
            keyed.entry((0u8, t)).or_default().push(i);
        }
    } else {
        // No group information at all: fall back to a single cycle.
        return partition_single_cycle(graph);
    }
    let mut groups: Vec<Vec<NodeId>> = Vec::new();
    for (_, mut nodes) in keyed {
        nodes.sort_unstable();
        nodes.dedup();
        if !nodes.is_empty() {
            groups.push(nodes);
        }
    }
    let mut partition_of = vec![0usize; n];
    for (pi, g) in groups.iter().enumerate() {
        for &u in g {
            partition_of[u] = pi;
        }
    }
    Partitioning {
        groups,
        partition_of,
    }
}

fn build_partitions(
    graph: &Graph,
    options: &LayoutOptions,
    circ: &CircularOptions,
) -> Partitioning {
    match circ.partition {
        CircularPartition::SingleCycle => partition_single_cycle(graph),
        CircularPartition::BccCompact => partition_by_bcc(graph, false),
        CircularPartition::BccIsolated => partition_by_bcc(graph, true),
        CircularPartition::CustomGroups => partition_custom_groups(graph, options),
    }
}

// ---------------------------------------------------------------------------
// Local partition layouts
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct PartLayout {
    nodes: Vec<NodeId>,
    local: Vec<Point>,
    radius: f64,
    /// Local indices of perimeter nodes in cyclic order (empty when the
    /// partition has no circle border).
    perimeter_order: Vec<usize>,
    /// Radius of the perimeter circle (distance of border node centres from
    /// the partition centre), when there is a perimeter.
    circle_radius: Option<f64>,
}

struct LocalCtx<'a> {
    graph: &'a Graph,
    circ: &'a CircularOptions,
    nodes: &'a [NodeId],
    boundary: &'a [bool],
    adj: Vec<Vec<usize>>,
    type_ids_global: &'a Option<Vec<usize>>,
    partition_of: &'a [usize],
    sketch_angles: Vec<f64>,
    base_angle: f64,
    gap: f64,
}

impl<'a> LocalCtx<'a> {
    fn size(&self, li: usize) -> (f64, f64) {
        let nd = &self.graph.nodes[self.nodes[li]];
        (nd.width.max(1e-6), nd.height.max(1e-6))
    }

    fn rho(&self, li: usize) -> f64 {
        let (w, h) = self.size(li);
        compact_disk::circumradius(w, h)
    }

    fn typed_ids(&self, subset: &[usize]) -> Option<Vec<usize>> {
        let ids = self.type_ids_global.as_ref()?;
        let v: Vec<usize> = subset.iter().map(|&li| ids[self.nodes[li]]).collect();
        let distinct: BTreeSet<usize> = v.iter().copied().collect();
        if distinct.len() > 1 {
            Some(v)
        } else {
            None
        }
    }

    /// Deterministic order of a subset of partition-local nodes (returns
    /// positions within `subset`).
    ///
    /// `from_sketch` sorts by sketch angle.  Otherwise this is a
    /// connectivity/barycenter crossing-minimisation heuristic:
    /// BFS orders from the highest-degree nodes, degree and index orders and
    /// an external-neighbour signature order are evaluated by chord crossing
    /// count, then circular barycenter sweeps refine the best one.  If
    /// `apply_types` is set and node types are enabled, the result is stable
    /// sorted by type so equal-type nodes are contiguous.
    fn order_subset(&self, subset: &[usize], apply_types: bool) -> Vec<usize> {
        let m = subset.len();
        if m <= 1 {
            return (0..m).collect();
        }
        if self.circ.from_sketch {
            let mut idx: Vec<usize> = (0..m).collect();
            idx.sort_by(|&a, &b| {
                self.sketch_angles[subset[a]]
                    .partial_cmp(&self.sketch_angles[subset[b]])
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.cmp(&b))
            });
            return idx;
        }
        let k = self.nodes.len();
        let mut sub_pos = vec![usize::MAX; k];
        for (si, &li) in subset.iter().enumerate() {
            sub_pos[li] = si;
        }
        let mut sadj: Vec<Vec<usize>> = vec![Vec::new(); m];
        for (si, &li) in subset.iter().enumerate() {
            for &nb in &self.adj[li] {
                if sub_pos[nb] != usize::MAX {
                    sadj[si].push(sub_pos[nb]);
                }
            }
            sadj[si].sort_unstable();
            sadj[si].dedup();
        }
        let mut edge_set: BTreeSet<(usize, usize)> = BTreeSet::new();
        for si in 0..m {
            for &sj in &sadj[si] {
                if si < sj {
                    edge_set.insert((si, sj));
                }
            }
        }
        let edges: Vec<(usize, usize)> = edge_set.into_iter().collect();
        let degrees: Vec<usize> = sadj.iter().map(|a| a.len()).collect();
        let mut by_degree: Vec<usize> = (0..m).collect();
        by_degree.sort_by(|&a, &b| degrees[b].cmp(&degrees[a]).then(a.cmp(&b)));

        let mut candidates: Vec<Vec<usize>> = Vec::new();
        let mut seeds: Vec<usize> = Vec::new();
        for &s in &by_degree {
            if !seeds.contains(&s) {
                seeds.push(s);
            }
            if seeds.len() >= 3 {
                break;
            }
        }
        for s in seeds {
            candidates.push(bfs_order(&sadj, s));
        }
        candidates.push(by_degree.clone());
        candidates.push((0..m).collect());

        // External-neighbour signature (helps boundary orderings: nodes that
        // connect to the same neighbouring partitions become adjacent).
        let mut by_ext: Vec<usize> = (0..m).collect();
        let mut ext_sig: Vec<Vec<usize>> = vec![Vec::new(); m];
        for si in 0..m {
            let g = self.nodes[subset[si]];
            let mut sig: BTreeSet<usize> = BTreeSet::new();
            for nb in self.graph.neighbors(g) {
                let q = self.partition_of[nb];
                if q != self.partition_of[g] {
                    sig.insert(q);
                }
            }
            ext_sig[si] = sig.into_iter().collect();
        }
        by_ext.sort_by(|&a, &b| {
            ext_sig[a]
                .cmp(&ext_sig[b])
                .then(degrees[b].cmp(&degrees[a]))
                .then(a.cmp(&b))
        });
        candidates.push(by_ext);

        let mut best = candidates[0].clone();
        let mut best_cross = crossing_count(&best, &edges);
        for c in &candidates[1..] {
            let cr = crossing_count(c, &edges);
            if cr < best_cross {
                best_cross = cr;
                best = c.clone();
            }
        }

        // Circular barycenter sweeps.
        for _ in 0..8 {
            let mut pos = vec![0usize; m];
            for (r, &u) in best.iter().enumerate() {
                pos[u] = r;
            }
            let mut keys: Vec<(f64, usize)> = (0..m)
                .map(|u| {
                    let cur = TAU * pos[u] as f64 / m as f64;
                    if sadj[u].is_empty() {
                        return (cur, u);
                    }
                    let mut sx = 0.0;
                    let mut sy = 0.0;
                    for &v in &sadj[u] {
                        let a = TAU * pos[v] as f64 / m as f64;
                        sx += a.sin();
                        sy += a.cos();
                    }
                    let a = if sx.abs() + sy.abs() < 1e-12 {
                        cur
                    } else {
                        sy.atan2(sx).rem_euclid(TAU)
                    };
                    (a, u)
                })
                .collect();
            keys.sort_by(|a, b| {
                a.0.partial_cmp(&b.0)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(pos[a.1].cmp(&pos[b.1]))
            });
            let new_order: Vec<usize> = keys.into_iter().map(|(_, u)| u).collect();
            let cr = crossing_count(&new_order, &edges);
            if cr < best_cross {
                best_cross = cr;
                best = new_order;
            } else {
                break;
            }
        }

        if apply_types {
            if let Some(ids) = self.type_ids_global {
                let mut rank = vec![0usize; m];
                for (r, &u) in best.iter().enumerate() {
                    rank[u] = r;
                }
                let mut v: Vec<usize> = (0..m).collect();
                v.sort_by(|&a, &b| {
                    ids[self.nodes[subset[a]]]
                        .cmp(&ids[self.nodes[subset[b]]])
                        .then(rank[a].cmp(&rank[b]))
                });
                best = v;
            }
        }
        best
    }
}

fn bfs_order(adj: &[Vec<usize>], seed: usize) -> Vec<usize> {
    let m = adj.len();
    let degrees: Vec<usize> = adj.iter().map(|a| a.len()).collect();
    let mut visited = vec![false; m];
    let mut out = Vec::with_capacity(m);
    let mut queue = VecDeque::new();
    let mut start = seed;
    loop {
        visited[start] = true;
        queue.push_back(start);
        while let Some(v) = queue.pop_front() {
            out.push(v);
            let mut nbs = adj[v].clone();
            nbs.sort_by(|&a, &b| degrees[b].cmp(&degrees[a]).then(a.cmp(&b)));
            for u in nbs {
                if !visited[u] {
                    visited[u] = true;
                    queue.push_back(u);
                }
            }
        }
        match (0..m).find(|&i| !visited[i]) {
            Some(i) => start = i,
            None => break,
        }
    }
    out
}

/// Count chord crossings between edges whose endpoints are in the ordered
/// node set.  Edges sharing an endpoint are ignored.
fn crossing_count(order: &[usize], edges: &[(usize, usize)]) -> usize {
    let mut pos = vec![0usize; order.len()];
    for (r, &u) in order.iter().enumerate() {
        pos[u] = r;
    }
    let mut count = 0usize;
    for ai in 0..edges.len() {
        let (a1, a2) = edges[ai];
        let (p1, p2) = (pos[a1], pos[a2]);
        if p1 == p2 {
            continue;
        }
        let (lo1, hi1) = if p1 < p2 { (p1, p2) } else { (p2, p1) };
        for bi in (ai + 1)..edges.len() {
            let (b1, b2) = edges[bi];
            if b1 == a1 || b1 == a2 || b2 == a1 || b2 == a2 {
                continue;
            }
            let (q1, q2) = (pos[b1], pos[b2]);
            let (lo2, hi2) = if q1 < q2 { (q1, q2) } else { (q2, q1) };
            if (lo1 < lo2 && lo2 < hi1 && hi1 < hi2) || (lo2 < lo1 && lo1 < hi2 && hi2 < hi1) {
                count += 1;
            }
        }
    }
    count
}

/// Smallest circle radius (distance of node centres from the centre) at
/// which all consecutive perimeter nodes can be placed at least `gap` apart
/// border-to-border.  Returns 0 for a single node.
fn min_ring_radius(ctx: &LocalCtx, order: &[usize], gap: f64) -> f64 {
    let n = order.len();
    if n <= 1 {
        return 0.0;
    }
    let rho: Vec<f64> = order.iter().map(|&li| ctx.rho(li)).collect();
    let required = |r: f64| -> f64 {
        if r <= 1e-12 {
            return f64::INFINITY;
        }
        let mut sum = 0.0;
        for i in 0..n {
            let need = rho[i] + rho[(i + 1) % n] + gap;
            let x = need / (2.0 * r);
            if x >= 1.0 {
                return f64::INFINITY;
            }
            sum += 2.0 * x.asin();
        }
        sum
    };
    let max_rho = rho.iter().copied().fold(0.0_f64, f64::max);
    let mut hi = (max_rho * 2.0 + gap + 1.0).max(1.0);
    let mut guard = 0;
    while !(required(hi) <= TAU) && guard < 200 {
        hi *= 2.0;
        guard += 1;
    }
    let mut lo = 0.0_f64;
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if required(mid) <= TAU {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

/// Place the perimeter nodes at radius `r`, distributing the angular slack
/// uniformly between consecutive nodes.  Returns positions indexed by local
/// partition index (size = all partition nodes) and the angles parallel to
/// `order`.
fn ring_positions(
    ctx: &LocalCtx,
    order: &[usize],
    r: f64,
    gap: f64,
    start_angle: f64,
) -> (Vec<Point>, Vec<f64>) {
    let n = order.len();
    let mut positions = vec![Point::ZERO; ctx.nodes.len()];
    let mut angles = vec![0.0_f64; n];
    if n == 0 {
        return (positions, angles);
    }
    if n == 1 {
        angles[0] = start_angle;
        positions[order[0]] = Point::from_polar(r, start_angle);
        return (positions, angles);
    }
    let rho: Vec<f64> = order.iter().map(|&li| ctx.rho(li)).collect();
    let req: Vec<f64> = (0..n)
        .map(|i| {
            let need = rho[i] + rho[(i + 1) % n] + gap;
            let x = (need / (2.0 * r)).clamp(-1.0, 1.0);
            2.0 * x.asin()
        })
        .collect();
    let sum: f64 = req.iter().sum();
    let slack = (TAU - sum).max(0.0);
    let mut theta = start_angle;
    for i in 0..n {
        angles[i] = theta;
        positions[order[i]] = Point::from_polar(r, theta);
        theta += req[i] + slack / n as f64;
    }
    (positions, angles)
}

/// Full circle layout: auto radius or fixed radius (enlarged when too small
/// to be overlap-free), with start angle at the sketch angle of the first
/// node when `from_sketch` is set.
fn circle_layout(
    ctx: &LocalCtx,
    order: &[usize],
    auto_radius: bool,
    fixed_radius: f64,
    start_angle: f64,
) -> (Vec<Point>, f64) {
    let gap = ctx.gap;
    let r_no = min_ring_radius(ctx, order, 0.0);
    let r = if auto_radius {
        min_ring_radius(ctx, order, gap)
    } else {
        fixed_radius.max(r_no)
    };
    let gap_ang = if auto_radius { gap } else { 0.0 };
    let (pos, _angles) = ring_positions(ctx, order, r, gap_ang, start_angle);
    (pos, r)
}

fn bounding_radius(ctx: &LocalCtx, local: &[Point]) -> f64 {
    let mut radius = 0.0_f64;
    for (li, p) in local.iter().enumerate() {
        let (w, h) = ctx.size(li);
        for &dx in &[-w * 0.5, w * 0.5] {
            for &dy in &[-h * 0.5, h * 0.5] {
                radius = radius.max((p.x + dx).hypot(p.y + dy));
            }
        }
    }
    radius
}

fn size_desc_order(ctx: &LocalCtx) -> Vec<usize> {
    let mut o: Vec<usize> = (0..ctx.nodes.len()).collect();
    o.sort_by(|&a, &b| {
        ctx.rho(b)
            .partial_cmp(&ctx.rho(a))
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.cmp(&b))
    });
    o
}

/// Local layout of one partition in its own coordinate system.
fn layout_partition(ctx: &LocalCtx, style: CircularPartitionStyle) -> PartLayout {
    let k = ctx.nodes.len();
    let from_sketch = ctx.circ.from_sketch;
    let auto_radius = ctx.circ.auto_radius;
    let fixed = ctx.circ.fixed_radius.max(0.0);
    let gap = ctx.gap;
    let all: Vec<usize> = (0..k).collect();
    let mut local = vec![Point::ZERO; k];
    let mut perimeter_order: Vec<usize> = Vec::new();
    let mut circle_radius: Option<f64> = None;

    match style {
        CircularPartitionStyle::Circle => {
            let order = ctx.order_subset(&all, true);
            let start = if from_sketch {
                ctx.sketch_angles[order[0]]
            } else {
                -std::f64::consts::FRAC_PI_2
            };
            let (pos, r) = circle_layout(ctx, &order, auto_radius, fixed, start);
            local = pos;
            perimeter_order = order;
            circle_radius = Some(r);
        }
        CircularPartitionStyle::OrganicDisk | CircularPartitionStyle::CompactDisk => {
            let order = if from_sketch {
                ctx.order_subset(&all, false)
            } else if style == CircularPartitionStyle::CompactDisk {
                size_desc_order(ctx)
            } else {
                ctx.order_subset(&all, false)
            };
            let sizes: Vec<(f64, f64)> = (0..k).map(|li| ctx.size(li)).collect();
            let typed = ctx.typed_ids(&all);
            let mode = if from_sketch {
                PackMode::Ring
            } else if style == CircularPartitionStyle::CompactDisk {
                PackMode::Spiral
            } else {
                PackMode::Organic
            };
            // CompactDisk uses a different seed rotation from OrganicDisk so
            // the two styles remain distinguishable even when the node sizes
            // make their placement orders coincide.
            let style_shift = if style == CircularPartitionStyle::CompactDisk && !from_sketch {
                1.7
            } else {
                0.0
            };
            let start = if from_sketch {
                ctx.sketch_angles[order[0]]
            } else {
                ctx.base_angle + style_shift
            };
            let packed =
                compact_disk::pack_rects(&sizes, gap, &order, mode, start, typed.as_deref(), 80);
            local = packed.positions;
        }
        CircularPartitionStyle::Disk => {
            let bset: Vec<usize> = (0..k).filter(|&li| ctx.boundary[li]).collect();
            if bset.is_empty() {
                // No inter-partition edges: behave like Organic Disk.
                let order = if from_sketch {
                    ctx.order_subset(&all, false)
                } else {
                    ctx.order_subset(&all, false)
                };
                let sizes: Vec<(f64, f64)> = (0..k).map(|li| ctx.size(li)).collect();
                let typed = ctx.typed_ids(&all);
                let mode = if from_sketch {
                    PackMode::Ring
                } else {
                    PackMode::Organic
                };
                let start = if from_sketch {
                    ctx.sketch_angles[order[0]]
                } else {
                    ctx.base_angle
                };
                let packed = compact_disk::pack_rects(
                    &sizes,
                    gap,
                    &order,
                    mode,
                    start,
                    typed.as_deref(),
                    80,
                );
                local = packed.positions;
            } else if bset.len() == k {
                let order = ctx.order_subset(&all, true);
                let start = if from_sketch {
                    ctx.sketch_angles[order[0]]
                } else {
                    -std::f64::consts::FRAC_PI_2
                };
                let (pos, r) = circle_layout(ctx, &order, auto_radius, fixed, start);
                local = pos;
                perimeter_order = order;
                circle_radius = Some(r);
            } else {
                // Pack the interior nodes first.
                let iset: Vec<usize> = (0..k).filter(|&li| !ctx.boundary[li]).collect();
                let iorder = ctx.order_subset(&iset, false);
                let sizes_i: Vec<(f64, f64)> = iset.iter().map(|&li| ctx.size(li)).collect();
                let typed_i = ctx.typed_ids(&iset);
                let mode = if from_sketch {
                    PackMode::Ring
                } else {
                    PackMode::Organic
                };
                let start_i = if from_sketch {
                    ctx.sketch_angles[iset[iorder[0]]]
                } else {
                    ctx.base_angle
                };
                let packed_i = compact_disk::pack_rects(
                    &sizes_i,
                    gap,
                    &iorder,
                    mode,
                    start_i,
                    typed_i.as_deref(),
                    80,
                );
                let interior_radius = packed_i.radius;
                for (j, &li) in iset.iter().enumerate() {
                    local[li] = packed_i.positions[j];
                }
                // Boundary order and perimeter circle.
                let b_order_pos = ctx.order_subset(&bset, true);
                let border_order: Vec<usize> = b_order_pos.iter().map(|&p| bset[p]).collect();
                let start_b = if from_sketch {
                    ctx.sketch_angles[border_order[0]]
                } else {
                    -std::f64::consts::FRAC_PI_2
                };
                let gap_ang = if auto_radius { gap } else { 0.0 };
                let r_no = min_ring_radius(ctx, &border_order, 0.0);
                let mut r_b = if auto_radius {
                    min_ring_radius(ctx, &border_order, gap)
                } else {
                    fixed.max(r_no)
                };
                let mut b_pos = vec![Point::ZERO; k];
                for _ in 0..48 {
                    let (pos, angles) = ring_positions(ctx, &border_order, r_b, gap_ang, start_b);
                    let mut support = 0.0_f64;
                    for (i, &li) in border_order.iter().enumerate() {
                        let (w, h) = ctx.size(li);
                        let a = angles[i];
                        support = support.max(a.cos().abs() * w * 0.5 + a.sin().abs() * h * 0.5);
                    }
                    let needed = interior_radius + gap + support;
                    b_pos = pos;
                    if needed > r_b + 1e-7 {
                        r_b = needed;
                    } else {
                        break;
                    }
                }
                for &li in &border_order {
                    local[li] = b_pos[li];
                }
                perimeter_order = border_order;
                circle_radius = Some(r_b);
            }
        }
    }

    let radius = bounding_radius(ctx, &local);
    PartLayout {
        nodes: ctx.nodes.to_vec(),
        local,
        radius,
        perimeter_order,
        circle_radius,
    }
}

// ---------------------------------------------------------------------------
// Partition arrangement (radial tree + collision-aware placement)
// ---------------------------------------------------------------------------

fn angle_between(from: Point, to: Point) -> f64 {
    (to - from).y.atan2((to - from).x)
}

fn arrange_partitions(
    orig_centers: &[Point],
    parts: &[PartLayout],
    adj: &[BTreeSet<usize>],
    options: &LayoutOptions,
) -> Vec<Point> {
    let p = parts.len();
    let mut centers = vec![Point::ZERO; p];
    if p == 0 {
        return centers;
    }
    let circ = &options.circular;
    let from_sketch = circ.from_sketch;
    let sketch: Vec<Point> = parts
        .iter()
        .map(|part| {
            let mut x = 0.0;
            let mut y = 0.0;
            for &g in &part.nodes {
                x += orig_centers[g].x;
                y += orig_centers[g].y;
            }
            let inv = 1.0 / part.nodes.len().max(1) as f64;
            Point::new(x * inv, y * inv)
        })
        .collect();

    // Connected components of the partition graph.
    let mut seen = vec![false; p];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for s in 0..p {
        if seen[s] {
            continue;
        }
        let mut q = VecDeque::new();
        q.push_back(s);
        seen[s] = true;
        let mut comp = Vec::new();
        while let Some(v) = q.pop_front() {
            comp.push(v);
            for &u in &adj[v] {
                if !seen[u] {
                    seen[u] = true;
                    q.push_back(u);
                }
            }
        }
        comp.sort_unstable();
        comps.push(comp);
    }

    let base_gap = circ
        .partition_spacing
        .max(circ.min_tree_edge_length)
        .max(0.0);
    let compactness = circ.compactness_factor.clamp(0.05, 5.0);
    let tree_gap = base_gap * compactness * if circ.allow_overlaps { 0.2 } else { 1.0 };
    let sep_gap = tree_gap;

    let mut comp_boxes: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(comps.len());

    for comp in &comps {
        // Root: highest degree, then largest partition (node count), then
        // lowest partition index.
        let mut root = comp[0];
        for &v in &comp[1..] {
            let better = adj[v].len() > adj[root].len()
                || (adj[v].len() == adj[root].len()
                    && parts[v].nodes.len() > parts[root].nodes.len())
                || (adj[v].len() == adj[root].len()
                    && parts[v].nodes.len() == parts[root].nodes.len()
                    && v < root);
            if better {
                root = v;
            }
        }

        // BFS spanning tree.
        let mut parent = vec![usize::MAX; p];
        let mut children: Vec<Vec<usize>> = vec![Vec::new(); p];
        let mut bfs_order = vec![root];
        let mut q = VecDeque::new();
        parent[root] = root;
        q.push_back(root);
        while let Some(v) = q.pop_front() {
            for &u in &adj[v] {
                if parent[u] == usize::MAX {
                    parent[u] = v;
                    children[v].push(u);
                    q.push_back(u);
                    bfs_order.push(u);
                }
            }
        }

        // Subtree weights (node counts) and child ordering.
        let mut weight = vec![0.0_f64; p];
        for &v in bfs_order.iter().rev() {
            let mut w = parts[v].nodes.len().max(1) as f64;
            for &c in &children[v] {
                w += weight[c];
            }
            weight[v] = w;
        }
        for v in bfs_order.iter() {
            let ch = &mut children[*v];
            if from_sketch {
                let base = sketch[*v];
                ch.sort_by(|&a, &b| {
                    let aa = angle_between(base, sketch[a]);
                    let bb = angle_between(base, sketch[b]);
                    aa.partial_cmp(&bb)
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then(a.cmp(&b))
                });
            } else {
                ch.sort_by(|&a, &b| {
                    weight[b]
                        .partial_cmp(&weight[a])
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then(a.cmp(&b))
                });
            }
        }

        let mut placed = vec![false; p];
        placed[root] = true;
        centers[root] = Point::ZERO;
        let mut target_angle = vec![0.0_f64; p];

        for &v in &bfs_order {
            let chs = children[v].clone();
            if chs.is_empty() {
                continue;
            }
            let root_level = v == root;
            let total: f64 = chs.iter().map(|&c| weight[c]).sum::<f64>().max(1e-9);
            let wedge_allow = if root_level {
                std::f64::consts::PI
            } else {
                let wedge = circ
                    .preferred_child_wedge_degrees
                    .clamp(1.0, 359.0)
                    .to_radians();
                let max_dev = circ.max_deviation_angle.abs().min(180.0).to_radians();
                let wedge = if max_dev > 0.0 {
                    wedge.min(2.0 * max_dev)
                } else {
                    wedge
                };
                0.5 * wedge
            };
            let cursor0 = if root_level {
                if from_sketch {
                    let span = TAU * weight[chs[0]] / total;
                    angle_between(sketch[root], sketch[chs[0]]) - 0.5 * span
                } else {
                    -std::f64::consts::FRAC_PI_2
                }
            } else {
                target_angle[v] - wedge_allow
            };
            let total_arc = if root_level { TAU } else { 2.0 * wedge_allow };
            let mut cursor = cursor0;
            for &c in &chs {
                let span = total_arc * weight[c] / total;
                target_angle[c] = cursor + 0.5 * span;
                cursor += span;
            }

            // Collision-aware placement of each child.
            let common_radius = circ.place_children_common_radius;
            let max_child_radius = chs.iter().map(|&c| parts[c].radius).fold(0.0_f64, f64::max);
            for &c in &chs {
                let d0 = if common_radius {
                    parts[v].radius + max_child_radius + tree_gap
                } else {
                    parts[v].radius + parts[c].radius + tree_gap
                };
                let inc = ((parts[v].radius + parts[c].radius + tree_gap) * 0.35).max(20.0);
                let step = 3.0_f64.to_radians();
                let mut offsets: Vec<f64> = vec![0.0];
                let mut kk = 1usize;
                loop {
                    let off = step * kk as f64;
                    if off > wedge_allow + 1e-12 || kk > 121 {
                        break;
                    }
                    offsets.push(off);
                    offsets.push(-off);
                    kk += 1;
                }
                // If the wedge is too tight, allow full-circle fallback.
                if wedge_allow < std::f64::consts::PI - 1e-9 {
                    let mut off = wedge_allow + step;
                    let mut guard = 0;
                    while off <= std::f64::consts::PI + 1e-9 && guard < 200 {
                        offsets.push(off);
                        offsets.push(-off);
                        off += step;
                        guard += 1;
                    }
                }
                let mut chosen: Option<(Point, f64)> = None;
                'search: for &off in &offsets {
                    let angle = target_angle[c] + off;
                    let mut t = 0usize;
                    loop {
                        let d = d0 + inc * t as f64;
                        let cand = centers[v] + Point::from_polar(d, angle);
                        let mut ok = true;
                        for q in 0..p {
                            if !placed[q] || q == v {
                                continue;
                            }
                            let need = parts[c].radius + parts[q].radius + sep_gap;
                            if cand.distance(centers[q]) < need - 1e-9 {
                                ok = false;
                                break;
                            }
                        }
                        if ok {
                            chosen = Some((cand, angle));
                            break 'search;
                        }
                        t += 1;
                        if t > 160 {
                            break;
                        }
                    }
                }
                let (center, used_angle) = match chosen {
                    Some(v) => v,
                    None => {
                        // Deterministic fallback: radially outward from the
                        // parent, far enough to clear every placed disc.
                        let mut far = d0;
                        for q in 0..p {
                            if placed[q] {
                                far = far.max(
                                    centers[q].length()
                                        + parts[q].radius
                                        + parts[c].radius
                                        + sep_gap
                                        + 1.0
                                        - centers[v].length(),
                                );
                            }
                        }
                        far = far.max(1.0);
                        let a = if centers[v].length() > 1e-9 {
                            centers[v].angle()
                        } else {
                            target_angle[c]
                        };
                        (centers[v] + Point::from_polar(far, a), a)
                    }
                };
                centers[c] = center;
                placed[c] = true;
                target_angle[c] = used_angle;
            }
        }

        // Bounding box of the component (bounding discs).
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &v in comp {
            let r = parts[v].radius;
            min_x = min_x.min(centers[v].x - r);
            max_x = max_x.max(centers[v].x + r);
            min_y = min_y.min(centers[v].y - r);
            max_y = max_y.max(centers[v].y + r);
        }
        comp_boxes.push((min_x, min_y, max_x, max_y));
    }

    // Shelf-pack separate partition components.
    if comps.len() > 1 {
        let comp_gap = (options.component_spacing.max(circ.partition_spacing) * 0.5).max(10.0)
            * if circ.allow_overlaps { 0.5 } else { 1.0 };
        let mut order: Vec<usize> = (0..comps.len()).collect();
        order.sort_by(|&a, &b| {
            let wa = comp_boxes[a].2 - comp_boxes[a].0;
            let ha = comp_boxes[a].3 - comp_boxes[a].1;
            let wb = comp_boxes[b].2 - comp_boxes[b].0;
            let hb = comp_boxes[b].3 - comp_boxes[b].1;
            hb.partial_cmp(&ha)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(wb.partial_cmp(&wa).unwrap_or(std::cmp::Ordering::Equal))
                .then(a.cmp(&b))
        });
        let total_area: f64 = (0..comps.len())
            .map(|i| {
                let b = comp_boxes[i];
                ((b.2 - b.0).max(1.0)) * ((b.3 - b.1).max(1.0))
            })
            .sum();
        let max_w = (0..comps.len())
            .map(|i| comp_boxes[i].2 - comp_boxes[i].0)
            .fold(0.0_f64, f64::max);
        let target_width = (total_area.sqrt() * 1.5).max(max_w).max(1.0);
        let mut cursor_x = 0.0_f64;
        let mut cursor_y = 0.0_f64;
        let mut row_h = 0.0_f64;
        for &ci in &order {
            let b = comp_boxes[ci];
            let w = b.2 - b.0;
            let h = b.3 - b.1;
            if cursor_x > 0.0 && cursor_x + w > target_width + 1e-9 {
                cursor_y += row_h + comp_gap;
                cursor_x = 0.0;
                row_h = 0.0;
            }
            let dx = cursor_x - b.0;
            let dy = cursor_y - b.1;
            for &v in &comps[ci] {
                centers[v] += Point::new(dx, dy);
            }
            cursor_x += w + comp_gap;
            row_h = row_h.max(h);
        }
    }

    centers
}

fn normalize_translation(graph: &mut Graph, options: &LayoutOptions) {
    if graph.nodes.is_empty() {
        return;
    }
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    for n in &graph.nodes {
        let r = n.rect();
        min_x = min_x.min(r.x);
        min_y = min_y.min(r.y);
    }
    let margin = options.margin.max(0.0);
    let dx = margin - min_x;
    let dy = margin - min_y;
    if dx != 0.0 || dy != 0.0 {
        for n in &mut graph.nodes {
            n.center += Point::new(dx, dy);
        }
    }
}

// ---------------------------------------------------------------------------
// Routing helpers
// ---------------------------------------------------------------------------

fn dedup_points(points: &mut Vec<Point>) {
    let mut out: Vec<Point> = Vec::with_capacity(points.len());
    for &p in points.iter() {
        if out.last().is_none_or(|q| q.distance(p) > 1e-9) {
            out.push(p);
        }
    }
    if out.len() < 2 && !points.is_empty() {
        out = vec![points[0], *points.last().unwrap()];
    }
    *points = out;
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

fn hits_other_node(graph: &Graph, route: &[Point], s: usize, t: usize, margin: f64) -> bool {
    if route.len() < 2 {
        return false;
    }
    for (ni, node) in graph.nodes.iter().enumerate() {
        if ni == s || ni == t {
            continue;
        }
        if graph.is_ancestor(ni, s)
            || graph.is_ancestor(ni, t)
            || graph.is_ancestor(s, ni)
            || graph.is_ancestor(t, ni)
        {
            continue;
        }
        if node.width <= 2.0 * margin || node.height <= 2.0 * margin {
            continue;
        }
        let rect = node.rect();
        if route
            .windows(2)
            .any(|w| segment_intersects_rect_interior(w[0], w[1], &rect, margin))
        {
            return true;
        }
    }
    false
}

fn parallel_offset_line(
    graph: &Graph,
    s: usize,
    t: usize,
    par_idx: usize,
    par_count: usize,
    edge_gap: f64,
) -> Vec<Point> {
    let cs = graph.nodes[s].center;
    let ct = graph.nodes[t].center;
    let d = ct - cs;
    let len = d.length();
    if len < 1e-9 {
        return vec![cs, ct];
    }
    let off = if par_count > 1 {
        (par_idx as f64 - (par_count as f64 - 1.0) * 0.5) * edge_gap.max(2.0)
    } else {
        0.0
    };
    let nrm = d.perp() / len;
    let a = cs + nrm * off;
    let b = ct + nrm * off;
    let start = clip_endpoint_to_rect(cs, b, &graph.nodes[s].rect());
    let end = clip_endpoint_to_rect(ct, a, &graph.nodes[t].rect());
    vec![start, end]
}

fn self_loop_route(graph: &Graph, s: usize, par_idx: usize) -> Vec<Point> {
    let rect = graph.nodes[s].rect();
    let c = rect.center();
    let out = 22.0 + par_idx as f64 * 10.0;
    let half_h = (rect.height * 0.2).clamp(4.0, 14.0);
    vec![
        Point::new(rect.right(), c.y - half_h),
        Point::new(rect.right() + out, c.y - half_h),
        Point::new(rect.right() + out, rect.top() - out * 0.6),
        Point::new(c.x, rect.top() - out * 0.6),
        Point::new(c.x, rect.top()),
    ]
}

fn interior_curved_route(
    graph: &Graph,
    s: usize,
    t: usize,
    center: Point,
    par_idx: usize,
    par_count: usize,
    circ: &CircularOptions,
) -> Vec<Point> {
    let cs = graph.nodes[s].center;
    let ct = graph.nodes[t].center;
    let mid = cs.lerp(ct, 0.5);
    let d = ct - cs;
    let nrm = if d.length() > 1e-9 {
        d.perp() / d.length()
    } else {
        Point::ZERO
    };
    let off = if par_count > 1 {
        (par_idx as f64 - (par_count as f64 - 1.0) * 0.5) * circ.edge_to_edge_distance.max(2.0)
    } else {
        0.0
    };
    let ctrl = mid + (center - mid) * 0.55 + nrm * off;
    let start = clip_endpoint_to_rect(cs, ctrl, &graph.nodes[s].rect());
    let end = clip_endpoint_to_rect(ct, ctrl, &graph.nodes[t].rect());
    let samples = (8.0 + circ.smoothness.clamp(0.0, 1.0) * 12.0).round() as usize;
    let mut route = quad_points(start, ctrl, end, samples);
    dedup_points(&mut route);
    if hits_other_node(graph, &route, s, t, 0.3) {
        return parallel_offset_line(graph, s, t, par_idx, par_count, circ.edge_to_edge_distance);
    }
    route
}

fn circle_inward_route(
    graph: &Graph,
    s: usize,
    t: usize,
    center: Point,
    par_idx: usize,
    par_count: usize,
    circ: &CircularOptions,
) -> Vec<Point> {
    interior_curved_route(graph, s, t, center, par_idx, par_count, circ)
}

fn on_circle_route(
    graph: &Graph,
    part: &PartLayout,
    center: Point,
    s: usize,
    t: usize,
    circ: &CircularOptions,
) -> Vec<Point> {
    let cs = graph.nodes[s].center;
    let ct = graph.nodes[t].center;
    let a_s = (cs - center).angle();
    let a_t = (ct - center).angle();
    let mut delta = (a_t - a_s) % TAU;
    if delta > std::f64::consts::PI {
        delta -= TAU;
    }
    if delta < -std::f64::consts::PI {
        delta += TAU;
    }
    if delta.abs() < 1e-6 {
        return parallel_offset_line(graph, s, t, 0, 1, 0.0);
    }
    let r_arc = part.radius + 2.0 + circ.curve_length.max(0.0) * 0.02;
    let arc_start = center + Point::from_polar(r_arc, a_s);
    let arc_end = center + Point::from_polar(r_arc, a_t);
    let start = clip_endpoint_to_rect(cs, arc_start, &graph.nodes[s].rect());
    let end = clip_endpoint_to_rect(ct, arc_end, &graph.nodes[t].rect());
    let segments = (6.0 + circ.smoothness.clamp(0.0, 1.0) * 18.0).round() as usize;
    let segments = segments.max(4);
    let mut route = Vec::with_capacity(segments + 2);
    route.push(start);
    route.push(arc_start);
    for i in 1..=segments {
        let a = a_s + delta * (i as f64 / segments as f64);
        route.push(center + Point::from_polar(r_arc, a));
    }
    route.push(end);
    dedup_points(&mut route);
    if hits_other_node(graph, &route, s, t, 0.3) {
        return parallel_offset_line(graph, s, t, 0, 1, 0.0);
    }
    route
}

fn inter_curved_route(
    graph: &Graph,
    s: usize,
    t: usize,
    par_idx: usize,
    par_count: usize,
    circ: &CircularOptions,
) -> Vec<Point> {
    let cs = graph.nodes[s].center;
    let ct = graph.nodes[t].center;
    let d = ct - cs;
    let len = d.length();
    if len < 1e-9 {
        return vec![cs, ct];
    }
    let nrm = d.perp() / len;
    let base = (0.14 * len).clamp(14.0, 70.0);
    let sign0 = if par_idx % 2 == 0 { 1.0 } else { -1.0 };
    let mags: [f64; 8] = [1.0, 1.0, 1.7, 1.7, 2.5, 2.5, 3.4, 3.4];
    let mut offsets: Vec<f64> = Vec::with_capacity(9);
    for (i, &m) in mags.iter().enumerate() {
        let sgn = if i % 2 == 0 { sign0 } else { -sign0 };
        let bias = (par_idx as f64 - (par_count as f64 - 1.0) * 0.5)
            * circ.edge_to_edge_distance.max(2.0)
            * 0.35;
        offsets.push(sgn * base * m + bias);
    }
    offsets.push(0.0);
    let samples = (8.0 + circ.smoothness.clamp(0.0, 1.0) * 10.0).round() as usize;
    for &off in &offsets {
        let ctrl = cs.lerp(ct, 0.5) + nrm * off;
        let start = clip_endpoint_to_rect(cs, ctrl, &graph.nodes[s].rect());
        let end = clip_endpoint_to_rect(ct, ctrl, &graph.nodes[t].rect());
        let route = quad_points(start, ctrl, end, samples);
        if !hits_other_node(graph, &route, s, t, 0.3) {
            return route;
        }
    }
    parallel_offset_line(graph, s, t, par_idx, par_count, circ.edge_to_edge_distance)
}

fn exterior_arc_route(
    graph: &Graph,
    part: &PartLayout,
    center: Point,
    s: usize,
    t: usize,
    lane_offset: f64,
    fan_s: f64,
    fan_t: f64,
    circ: &CircularOptions,
) -> Vec<Point> {
    let cs = graph.nodes[s].center;
    let ct = graph.nodes[t].center;
    let a_s = (cs - center).angle() + fan_s;
    let a_t = (ct - center).angle() + fan_t;
    let r_arc = (part.radius + lane_offset).max(part.radius + 0.5);
    let q_s = center + Point::from_polar(r_arc, a_s);
    let q_t = center + Point::from_polar(r_arc, a_t);
    let start = clip_endpoint_to_rect(cs, q_s, &graph.nodes[s].rect());
    let end = clip_endpoint_to_rect(ct, q_t, &graph.nodes[t].rect());
    let mut delta = (a_t - a_s) % TAU;
    if delta > std::f64::consts::PI {
        delta -= TAU;
    }
    if delta < -std::f64::consts::PI {
        delta += TAU;
    }
    let arc_segments = ((4.0 + circ.smoothness.clamp(0.0, 1.0) * 44.0).round() as usize).max(2);
    let curve_samples = ((2.0 + circ.smoothness.clamp(0.0, 1.0) * 8.0).round() as usize).max(2);
    let mut route: Vec<Point> = Vec::with_capacity(arc_segments + 2 * curve_samples + 2);
    route.push(start);
    // Straight radial departure followed by a curve of length `curve_length`
    // into the outer arc.
    let ctrl_s = start + (q_s - start).normalized() * circ.curve_length.max(0.0);
    let lead = quad_points(start, ctrl_s, q_s, curve_samples);
    route.extend(lead.into_iter().skip(1));
    for i in 1..=arc_segments {
        let a = a_s + delta * (i as f64 / arc_segments as f64);
        route.push(center + Point::from_polar(r_arc, a));
    }
    let ctrl_t = end + (q_t - end).normalized() * circ.curve_length.max(0.0);
    let tail = quad_points(q_t, ctrl_t, end, curve_samples);
    route.extend(tail.into_iter().skip(1));
    dedup_points(&mut route);
    route
}

fn automatic_exterior(
    graph: &Graph,
    parts: &[PartLayout],
    part_centers: &[Point],
    partition_of: &[usize],
    is_perim: &[bool],
    s: usize,
    t: usize,
) -> bool {
    let ps = partition_of[s];
    let part = &parts[ps];
    let center = part_centers[ps];
    if is_perim[s] && is_perim[t] {
        let a = graph.nodes[s].center;
        let b = graph.nodes[t].center;
        let cp = closest_point_on_segment(center, a, b);
        let rr = part.circle_radius.unwrap_or(part.radius);
        if cp.distance(center) < rr * 0.45 {
            return true;
        }
    }
    let route = parallel_offset_line(graph, s, t, 0, 1, 0.0);
    // Match the margin used by the shared route/node crossing audit (0.5) but
    // be slightly more conservative so that grazing chords are promoted to
    // exterior arcs as well.
    hits_other_node(graph, &route, s, t, 0.25)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RouteKind {
    SelfLoop,
    Inter,
    Circle,
    Exterior,
    Interior,
}

// ---------------------------------------------------------------------------
// Edge routing
// ---------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn route_edges(
    graph: &mut Graph,
    options: &LayoutOptions,
    circ: &CircularOptions,
    parts: &[PartLayout],
    part_centers: &[Point],
    partition_of: &[usize],
    gap: f64,
) {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    if m == 0 {
        return;
    }
    let _ = gap;

    // Perimeter ranks.
    let mut is_perim = vec![false; n];
    let mut perim_rank = vec![usize::MAX; n];
    let mut perim_len = vec![0usize; parts.len()];
    for (pi, part) in parts.iter().enumerate() {
        perim_len[pi] = part.perimeter_order.len();
        for (r, &li) in part.perimeter_order.iter().enumerate() {
            let g = part.nodes[li];
            is_perim[g] = true;
            perim_rank[g] = r;
        }
    }
    let is_circle_neighbor = |ei: usize| -> bool {
        let e = &graph.edges[ei];
        let s = e.source;
        let t = e.target;
        if s == t || s >= n || t >= n {
            return false;
        }
        let ps = partition_of[s];
        if ps != partition_of[t] {
            return false;
        }
        let l = perim_len[ps];
        if l < 2 || !is_perim[s] || !is_perim[t] {
            return false;
        }
        let a = perim_rank[s];
        let b = perim_rank[t];
        (a + 1) % l == b || (b + 1) % l == a
    };

    // Parallel-edge occurrence indices.
    let mut par_groups: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        let key = if e.source <= e.target {
            (e.source, e.target)
        } else {
            (e.target, e.source)
        };
        par_groups.entry(key).or_default().push(ei);
    }
    let mut par_index = vec![0usize; m];
    let mut par_count = vec![1usize; m];
    for list in par_groups.values() {
        for (k, &ei) in list.iter().enumerate() {
            par_index[ei] = k;
            par_count[ei] = list.len();
        }
    }

    // Classification.
    let selected: BTreeSet<usize> = options.selected_edges.iter().copied().collect();
    let mut kind = vec![RouteKind::Inter; m];
    let mut exterior_by_part: Vec<Vec<usize>> = vec![Vec::new(); parts.len()];
    for ei in 0..m {
        let (s, t) = (graph.edges[ei].source, graph.edges[ei].target);
        if s >= n || t >= n || s == t {
            kind[ei] = RouteKind::SelfLoop;
            continue;
        }
        let ps = partition_of[s];
        let pt = partition_of[t];
        if ps != pt {
            kind[ei] = RouteKind::Inter;
            continue;
        }
        let nb = is_circle_neighbor(ei);
        let k = if circ.edge_routing == CircularEdgeRouting::SelectedExterior
            && selected.contains(&ei)
        {
            RouteKind::Exterior
        } else if nb {
            RouteKind::Circle
        } else {
            match circ.edge_routing {
                CircularEdgeRouting::Interior => RouteKind::Interior,
                CircularEdgeRouting::Exterior => RouteKind::Exterior,
                CircularEdgeRouting::SelectedExterior => RouteKind::Interior,
                CircularEdgeRouting::Automatic => {
                    if automatic_exterior(graph, parts, part_centers, partition_of, &is_perim, s, t)
                    {
                        RouteKind::Exterior
                    } else {
                        RouteKind::Interior
                    }
                }
            }
        };
        kind[ei] = k;
        if k == RouteKind::Exterior {
            exterior_by_part[ps].push(ei);
        }
    }

    // Exterior arc lanes and per-node fan angles.
    let mut lane_offset = vec![0.0_f64; m];
    let mut fan_s = vec![0.0_f64; m];
    let mut fan_t = vec![0.0_f64; m];
    let pref_rad = circ.preferred_angle_degrees.to_radians();
    let mut ext_at_node: Vec<Vec<usize>> = vec![Vec::new(); n];
    for ei in 0..m {
        if kind[ei] == RouteKind::Exterior {
            let e = &graph.edges[ei];
            ext_at_node[e.source].push(ei);
            if e.target != e.source {
                ext_at_node[e.target].push(ei);
            }
        }
    }
    for v in 0..n {
        let mut list = std::mem::take(&mut ext_at_node[v]);
        if list.is_empty() {
            continue;
        }
        let center = part_centers[partition_of[v]];
        list.sort_by(|&a, &b| {
            let ea = &graph.edges[a];
            let oa = if ea.source == v { ea.target } else { ea.source };
            let eb = &graph.edges[b];
            let ob = if eb.source == v { eb.target } else { eb.source };
            let aa = (graph.nodes[oa].center - center).angle();
            let ab = (graph.nodes[ob].center - center).angle();
            aa.partial_cmp(&ab)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
        let mlen = list.len();
        for (r, &ei) in list.iter().enumerate() {
            let delta = if mlen > 1 {
                (r as f64 - (mlen as f64 - 1.0) * 0.5) * pref_rad
            } else {
                0.0
            };
            if graph.edges[ei].source == v {
                fan_s[ei] = delta;
            } else {
                fan_t[ei] = delta;
            }
        }
    }
    let gap_edge = circ.edge_to_edge_distance.max(0.0);
    for pi in 0..parts.len() {
        if exterior_by_part[pi].is_empty() {
            continue;
        }
        let center = part_centers[pi];
        let span_of = |ei: usize| -> f64 {
            let e = &graph.edges[ei];
            let a = (graph.nodes[e.source].center - center).angle();
            let b = (graph.nodes[e.target].center - center).angle();
            let mut d = (b - a).abs() % TAU;
            if d > std::f64::consts::PI {
                d = TAU - d;
            }
            d
        };
        let mut list = exterior_by_part[pi].clone();
        list.sort_by(|&a, &b| {
            span_of(a)
                .partial_cmp(&span_of(b))
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
        let mut allowed = f64::INFINITY;
        for q in 0..parts.len() {
            if q == pi {
                continue;
            }
            let d = center.distance(part_centers[q]);
            let lim = d - parts[q].radius - parts[pi].radius - 1.0;
            allowed = allowed.min(lim);
        }
        let allowed = if allowed.is_finite() {
            allowed.max(0.5)
        } else {
            1.0e6
        };
        let base = circ.circle_distance.max(0.0);
        let base_eff = if base > allowed { allowed } else { base };
        let step = if list.len() > 1 {
            gap_edge.min((allowed - base_eff).max(0.0) / (list.len() - 1) as f64)
        } else {
            0.0
        };
        for (lane, &ei) in list.iter().enumerate() {
            lane_offset[ei] = base_eff + lane as f64 * step;
        }
    }

    let mut routes: Vec<Vec<Point>> = vec![Vec::new(); m];
    for ei in 0..m {
        let s = graph.edges[ei].source;
        let t = graph.edges[ei].target;
        let route: Vec<Point> = match kind[ei] {
            RouteKind::SelfLoop => self_loop_route(graph, s, par_index[ei]),
            RouteKind::Inter => match circ.edge_style_inter {
                EdgeCurveStyle::Curved => {
                    inter_curved_route(graph, s, t, par_index[ei], par_count[ei], circ)
                }
                EdgeCurveStyle::Straight | EdgeCurveStyle::CurvedOnCircle => parallel_offset_line(
                    graph,
                    s,
                    t,
                    par_index[ei],
                    par_count[ei],
                    circ.edge_to_edge_distance,
                ),
            },
            RouteKind::Circle => match circ.edge_style_circle {
                EdgeCurveStyle::Straight => parallel_offset_line(
                    graph,
                    s,
                    t,
                    par_index[ei],
                    par_count[ei],
                    circ.edge_to_edge_distance,
                ),
                EdgeCurveStyle::Curved => circle_inward_route(
                    graph,
                    s,
                    t,
                    part_centers[partition_of[s]],
                    par_index[ei],
                    par_count[ei],
                    circ,
                ),
                EdgeCurveStyle::CurvedOnCircle => {
                    let pi = partition_of[s];
                    on_circle_route(graph, &parts[pi], part_centers[pi], s, t, circ)
                }
            },
            RouteKind::Interior => match circ.edge_style_interior {
                EdgeCurveStyle::Curved | EdgeCurveStyle::CurvedOnCircle => interior_curved_route(
                    graph,
                    s,
                    t,
                    part_centers[partition_of[s]],
                    par_index[ei],
                    par_count[ei],
                    circ,
                ),
                EdgeCurveStyle::Straight => parallel_offset_line(
                    graph,
                    s,
                    t,
                    par_index[ei],
                    par_count[ei],
                    circ.edge_to_edge_distance,
                ),
            },
            RouteKind::Exterior => {
                let pi = partition_of[s];
                let base_lane = lane_offset[ei];
                let make = |fs: f64, ft: f64, extra: f64| -> Vec<Point> {
                    exterior_arc_route(
                        graph,
                        &parts[pi],
                        part_centers[pi],
                        s,
                        t,
                        base_lane + extra,
                        fs,
                        ft,
                        circ,
                    )
                };
                let mut candidates: Vec<Vec<Point>> = Vec::new();
                candidates.push(make(fan_s[ei], fan_t[ei], 0.0));
                if fan_s[ei] != 0.0 || fan_t[ei] != 0.0 {
                    candidates.push(make(0.0, 0.0, 0.0));
                    candidates.push(make(fan_s[ei] * 0.4, fan_t[ei] * 0.4, 0.0));
                }
                candidates.push(make(0.0, 0.0, circ.edge_to_edge_distance.max(6.0) * 2.0));
                let mut chosen = candidates[0].clone();
                for cand in &candidates {
                    if !hits_other_node(graph, cand, s, t, 0.3) {
                        chosen = cand.clone();
                        break;
                    }
                }
                chosen
            }
        };
        routes[ei] = route;
    }

    // Optional edge bundling: pull the midpoints of a group of edges towards
    // their common mean.  Groups are inter-partition edge sets and the edges
    // inside one partition.
    if circ.enable_edge_bundling && circ.bundling_strength > 0.0 {
        let strength = circ.bundling_strength.clamp(0.0, 1.0) * 0.75;
        let mut groups: BTreeMap<(u8, usize, usize), Vec<usize>> = BTreeMap::new();
        for ei in 0..m {
            if kind[ei] == RouteKind::SelfLoop || routes[ei].len() < 2 {
                continue;
            }
            let s = graph.edges[ei].source;
            let t = graph.edges[ei].target;
            let (a, b) = (partition_of[s], partition_of[t]);
            let key = if a == b {
                (0u8, a, 0usize)
            } else {
                (1u8, a.min(b), a.max(b))
            };
            groups.entry(key).or_default().push(ei);
        }
        for list in groups.values() {
            if list.len() < 2 {
                continue;
            }
            let mids: Vec<Point> = list
                .iter()
                .map(|&ei| point_at_fraction(&routes[ei], 0.5))
                .collect();
            let mut mean = Point::ZERO;
            for &p in &mids {
                mean += p;
            }
            mean = mean / mids.len() as f64;
            for &ei in list {
                let mut pts: Vec<Point> = Vec::new();
                let n_samples = 10usize;
                for i in 0..=n_samples {
                    let t = i as f64 / n_samples as f64;
                    let p = point_at_fraction(&routes[ei], t);
                    let w = 1.0 - (2.0 * t - 1.0).abs();
                    pts.push(p.lerp(mean, strength * w));
                }
                if pts.len() >= 2 {
                    routes[ei] = pts;
                }
            }
        }
    }

    for ei in 0..m {
        let mut route = std::mem::take(&mut routes[ei]);
        if route.iter().any(|p| !p.is_finite()) || route.len() < 2 {
            let s = graph.edges[ei].source;
            let t = graph.edges[ei].target;
            route = if s == t {
                self_loop_route(graph, s, par_index[ei])
            } else {
                parallel_offset_line(
                    graph,
                    s,
                    t,
                    par_index[ei],
                    par_count[ei],
                    circ.edge_to_edge_distance,
                )
            };
        }
        dedup_points(&mut route);
        for label in &mut graph.edges[ei].labels {
            label.position = Some(point_at_fraction(&route, label.preferred_ratio));
        }
        graph.edges[ei].route = route;
    }
}

// ---------------------------------------------------------------------------
// Full layout
// ---------------------------------------------------------------------------

fn layout_full(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let circ = &options.circular;
    let gap = if circ.min_node_distance >= 0.0 {
        circ.min_node_distance
    } else {
        options.node_distance
    }
    .max(0.0);
    let gap_eff = if circ.allow_overlaps { 0.0 } else { gap };

    let orig_centers: Vec<Point> = graph.nodes.iter().map(|nd| nd.center).collect();
    let partitioning = build_partitions(graph, options, circ);
    let pcount = partitioning.groups.len();
    let partition_of = partitioning.partition_of;

    let mut node_local = vec![usize::MAX; n];
    for (pi, g) in partitioning.groups.iter().enumerate() {
        for (li, &gid) in g.iter().enumerate() {
            node_local[gid] = li;
            let _ = pi;
        }
    }

    // Boundary nodes: partition members with an inter-partition edge.
    let mut boundary: Vec<Vec<bool>> = partitioning
        .groups
        .iter()
        .map(|g| vec![false; g.len()])
        .collect();
    for e in &graph.edges {
        if e.source == e.target || e.source >= n || e.target >= n {
            continue;
        }
        let a = partition_of[e.source];
        let b = partition_of[e.target];
        if a != b {
            boundary[a][node_local[e.source]] = true;
            boundary[b][node_local[e.target]] = true;
        }
    }

    let type_ids_global: Option<Vec<usize>> = if options.node_types == NodeTypePolicy::None {
        None
    } else {
        let ids = options.node_types.type_ids(graph, false);
        let distinct: BTreeSet<usize> = ids.iter().copied().collect();
        if distinct.len() > 1 {
            Some(ids)
        } else {
            None
        }
    };

    let mut angle_rng = Rng::for_domain(options.seed, CIRCULAR_DOMAIN);
    let base_angle = angle_rng.range_f64(0.0, TAU);

    let mut parts: Vec<PartLayout> = Vec::with_capacity(pcount);
    for (pi, g) in partitioning.groups.iter().enumerate() {
        // Sketch angles around the partition centroid.
        let mut cx = 0.0;
        let mut cy = 0.0;
        for &gid in g {
            cx += orig_centers[gid].x;
            cy += orig_centers[gid].y;
        }
        cx /= g.len().max(1) as f64;
        cy /= g.len().max(1) as f64;
        let mut sketch_angles = vec![0.0_f64; g.len()];
        let mut spread = false;
        for (li, &gid) in g.iter().enumerate() {
            let dx = orig_centers[gid].x - cx;
            let dy = orig_centers[gid].y - cy;
            if dx * dx + dy * dy > 1e-12 {
                spread = true;
            }
            sketch_angles[li] = dy.atan2(dx);
        }
        if !spread {
            for (li, a) in sketch_angles.iter_mut().enumerate() {
                *a = TAU * li as f64 / g.len().max(1) as f64;
            }
        }
        // Local adjacency (undirected) restricted to this partition.
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); g.len()];
        for e in &graph.edges {
            if e.source == e.target || e.source >= n || e.target >= n {
                continue;
            }
            if partition_of[e.source] != pi || partition_of[e.target] != pi {
                continue;
            }
            let a = node_local[e.source];
            let b = node_local[e.target];
            if a < g.len() && b < g.len() && a != b {
                adj[a].push(b);
                adj[b].push(a);
            }
        }
        for a in &mut adj {
            a.sort_unstable();
            a.dedup();
        }
        let ctx = LocalCtx {
            graph,
            circ,
            nodes: g,
            boundary: &boundary[pi],
            adj,
            type_ids_global: &type_ids_global,
            partition_of: &partition_of,
            sketch_angles,
            base_angle: base_angle + pi as f64 * GOLDEN_ANGLE,
            gap: gap_eff,
        };
        parts.push(layout_partition(&ctx, circ.partition_style));
    }

    // Partition adjacency graph.
    let mut padj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); pcount];
    for e in &graph.edges {
        if e.source == e.target || e.source >= n || e.target >= n {
            continue;
        }
        let a = partition_of[e.source];
        let b = partition_of[e.target];
        if a != b {
            padj[a].insert(b);
            padj[b].insert(a);
        }
    }

    let centers = arrange_partitions(&orig_centers, &parts, &padj, options);

    for (pi, part) in parts.iter().enumerate() {
        for (li, &gid) in part.nodes.iter().enumerate() {
            let _ = pi;
            graph.nodes[gid].center = centers[pi] + part.local[li];
        }
    }
    normalize_translation(graph, options);

    // Recompute the partition centres after normalisation.
    let part_centers: Vec<Point> = (0..parts.len())
        .map(|pi| {
            let part = &parts[pi];
            graph.nodes[part.nodes[0]].center - part.local[0]
        })
        .collect();

    route_edges(
        graph,
        options,
        circ,
        &parts,
        &part_centers,
        &partition_of,
        gap_eff,
    );
    Ok(())
}

// ---------------------------------------------------------------------------
// selected_only
// ---------------------------------------------------------------------------

fn layout_selected_only(
    graph: &mut Graph,
    options: &LayoutOptions,
    selected: &BTreeSet<usize>,
) -> LayoutResult<()> {
    let n = graph.nodes.len();
    let mut selected_vec: Vec<usize> = selected.iter().copied().collect();
    selected_vec.sort_unstable();

    // Build a temporary graph containing the selected nodes and induced edges.
    let mut temp = Graph::new();
    let mut temp_of = vec![usize::MAX; n];
    for &g in &selected_vec {
        let mut nd = graph.nodes[g].clone();
        nd.parent = None;
        nd.group = false;
        nd.table = None;
        nd.row = None;
        nd.column = None;
        temp_of[g] = temp.add_node(nd);
    }
    let mut temp_edge_orig: Vec<usize> = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source == e.target || e.source >= n || e.target >= n {
            continue;
        }
        if selected.contains(&e.source) && selected.contains(&e.target) {
            let mut te = e.clone();
            te.source = temp_of[e.source];
            te.target = temp_of[e.target];
            te.route.clear();
            for l in &mut te.labels {
                l.position = None;
            }
            temp.add_edge_with(te);
            temp_edge_orig.push(ei);
        }
    }

    let mut local_options = options.clone();
    local_options.circular.selected_only = false;
    local_options.selected_nodes.clear();
    local_options.selected_edges.clear();
    layout_full(&mut temp, &local_options)?;

    // Geometry of the freshly laid out selection and the fixed rest.
    let mut sel_min_x = f64::INFINITY;
    let mut sel_min_y = f64::INFINITY;
    let mut sel_max_y = f64::NEG_INFINITY;
    for nd in &temp.nodes {
        let r = nd.rect();
        sel_min_x = sel_min_x.min(r.x);
        sel_min_y = sel_min_y.min(r.y);
        sel_max_y = sel_max_y.max(r.y + r.height);
    }
    let fixed: Vec<usize> = (0..n).filter(|i| !selected.contains(i)).collect();
    let delta = if fixed.is_empty() {
        Point::ZERO
    } else {
        let mut fix_min_x = f64::INFINITY;
        let mut fix_max_y = f64::NEG_INFINITY;
        for &i in &fixed {
            let r = graph.nodes[i].rect();
            fix_min_x = fix_min_x.min(r.x);
            fix_max_y = fix_max_y.max(r.y + r.height);
        }
        let spacing = options
            .component_spacing
            .max(options.node_distance)
            .max(20.0);
        Point::new(fix_min_x - sel_min_x, fix_max_y + spacing - sel_min_y)
    };
    let _ = sel_max_y;

    for (ti, &g) in selected_vec.iter().enumerate() {
        let mut n = temp.nodes[ti].clone();
        n.center += delta;
        graph.nodes[g].center = n.center;
        let _ = &mut n;
    }
    // Copy routes of selected-selected edges (translated).
    for (ti, &orig) in temp_edge_orig.iter().enumerate() {
        let mut te = temp.edges[ti].clone();
        for p in &mut te.route {
            *p += delta;
        }
        for l in &mut te.labels {
            if let Some(p) = &mut l.position {
                *p += delta;
            }
        }
        graph.edges[orig].route = te.route;
        graph.edges[orig].labels = te.labels;
    }
    // All other edges: straight clipped routes (self loops get a loop).
    for ei in 0..graph.edges.len() {
        if temp_edge_orig.contains(&ei) {
            continue;
        }
        let s = graph.edges[ei].source;
        let t = graph.edges[ei].target;
        if s >= n || t >= n {
            continue;
        }
        let route = if s == t {
            self_loop_route(graph, s, 0)
        } else if selected.contains(&s) || selected.contains(&t) {
            parallel_offset_line(graph, s, t, 0, 1, 0.0)
        } else {
            continue;
        };
        for label in &mut graph.edges[ei].labels {
            label.position = Some(point_at_fraction(&route, label.preferred_ratio));
        }
        graph.edges[ei].route = route;
    }
    Ok(())
}

// Keep `closest_point_on_segment` import used in automatic_exterior.
#[allow(dead_code)]
fn _keep_import(_: f64) -> f64 {
    closest_point_on_segment(Point::ZERO, Point::new(1.0, 0.0), Point::new(2.0, 0.0)).x
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{Edge, Node};
    use crate::options::LayoutOptions;

    fn graph_cycle(n: usize) -> Graph {
        let mut g = Graph::new();
        for i in 0..n {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for i in 0..n {
            g.add_edge(i, (i + 1) % n);
        }
        g
    }

    #[test]
    fn bcc_blocks_are_found_for_two_triangles_and_bridge() {
        let mut g = Graph::new();
        for i in 0..5 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        // triangle 0-1-2 plus triangle 2-3-4 sharing articulation 2
        for &(a, b) in &[(0, 1), (1, 2), (2, 0), (2, 3), (3, 4), (4, 2)] {
            g.add_edge(a, b);
        }
        let blocks = biconnected_blocks(&g);
        assert_eq!(blocks.len(), 2);
        assert_eq!(blocks[0], vec![0, 1, 2]);
        assert_eq!(blocks[1], vec![2, 3, 4]);

        let compact = partition_by_bcc(&g, false);
        // articulation 2 goes to the first (lowest-index, same-size) block
        let p2 = compact.partition_of[2];
        assert!(compact.groups[p2].contains(&0) && compact.groups[p2].contains(&1));
        let isolated = partition_by_bcc(&g, true);
        assert_eq!(isolated.groups[isolated.partition_of[2]], vec![2]);
    }

    #[test]
    fn bcc_handles_parallel_edges_as_block() {
        let mut g = Graph::new();
        for i in 0..3 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        g.add_edge(0, 1);
        g.add_edge(0, 1);
        g.add_edge(1, 2);
        let blocks = biconnected_blocks(&g);
        assert_eq!(blocks.len(), 2);
        assert_eq!(blocks[0], vec![0, 1]);
        assert_eq!(blocks[1], vec![1, 2]);
    }

    #[test]
    fn crossing_count_basic() {
        // Two chords (0,2) and (1,3) cross in order 0,1,2,3.
        let order = vec![0, 1, 2, 3];
        let edges = vec![(0, 2), (1, 3)];
        assert_eq!(crossing_count(&order, &edges), 1);
        let order2 = vec![0, 2, 1, 3];
        assert_eq!(crossing_count(&order2, &edges), 0);
    }

    #[test]
    fn single_cycle_circle_places_every_node_on_one_circle() {
        let mut g = graph_cycle(8);
        let opts = LayoutOptions::default();
        layout(&mut g, &opts).unwrap();
        // Uniform sizes and gaps -> regular octagon; the centroid is the centre.
        let mut cx = 0.0;
        let mut cy = 0.0;
        for n in &g.nodes {
            cx += n.center.x;
            cy += n.center.y;
        }
        cx /= 8.0;
        cy /= 8.0;
        let ds: Vec<f64> = g
            .nodes
            .iter()
            .map(|n| (n.center - Point::new(cx, cy)).length())
            .collect();
        let r0 = ds[0];
        for d in &ds {
            assert!((d - r0).abs() < 1e-6, "distances {ds:?}");
        }
        for e in &g.edges {
            assert!(e.route.len() >= 2);
            for label in &e.labels {
                let _ = label;
            }
        }
    }

    #[test]
    fn exterior_policy_produces_arcs_outside() {
        let mut g = graph_cycle(8);
        for i in 0..8 {
            g.add_edge(i, (i + 4) % 8);
        }
        let mut o = LayoutOptions::default();
        o.circular.edge_routing = CircularEdgeRouting::Exterior;
        layout(&mut g, &o).unwrap();
        let mut cx = 0.0;
        let mut cy = 0.0;
        for n in &g.nodes {
            cx += n.center.x;
            cy += n.center.y;
        }
        cx /= 8.0;
        cy /= 8.0;
        let center = Point::new(cx, cy);
        let max_corner = g
            .nodes
            .iter()
            .map(|n| {
                let r = n.rect();
                [
                    Point::new(r.left(), r.top()),
                    Point::new(r.right(), r.top()),
                    Point::new(r.left(), r.bottom()),
                    Point::new(r.right(), r.bottom()),
                ]
                .iter()
                .map(|p| p.distance(center))
                .fold(0.0_f64, f64::max)
            })
            .fold(0.0_f64, f64::max);
        let mut bowed = 0usize;
        for e in &g.edges {
            let far = e
                .route
                .iter()
                .map(|p| p.distance(center))
                .fold(0.0_f64, f64::max);
            if far > max_corner + 1.0 {
                bowed += 1;
            }
        }
        assert!(
            bowed >= 1,
            "no exterior arc bowed outside the partition circle"
        );
    }

    #[test]
    fn selected_only_leaves_other_nodes_fixed() {
        let mut g = graph_cycle(6);
        let original: Vec<Point> = g.nodes.iter().map(|n| n.center).collect();
        let mut o = LayoutOptions::default();
        o.circular.selected_only = true;
        o.selected_nodes = vec![0, 1, 2];
        layout(&mut g, &o).unwrap();
        for i in 3..6 {
            assert_eq!(g.nodes[i].center, original[i], "unselected node {i} moved");
        }
    }

    #[test]
    fn all_nodes_covered_by_partitions() {
        let mut g = graph_cycle(5);
        g.add_edge(0, 2);
        let mut o = LayoutOptions::default();
        o.circular.partition = CircularPartition::BccCompact;
        let p = build_partitions(&g, &o, &o.circular);
        let mut seen = BTreeSet::new();
        for grp in &p.groups {
            for &u in grp {
                assert!(seen.insert(u), "duplicate node {u}");
            }
        }
        assert_eq!(seen.len(), g.nodes.len());
        let _ = Edge::new(0, 1);
    }
}
