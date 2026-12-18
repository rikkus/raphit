//! Organic layout.
//!
//! The implementation follows the classic force-directed ("spring-electrical")
//! paradigm with a few organic-layout refinements:
//!
//! * **Forces.**  Repulsion is computed for every pair of nodes using the
//!   actual node rectangle extents along the connecting direction, attraction is
//!   the Fruchterman–Reingold `d² / target` spring on every edge (parallel edges
//!   are counted separately), plus weak gravity towards the drawing centre.
//!   The target edge length is `preferred_edge_length` measured border to
//!   border, scaled by `compactness` (0 = airy, 1 = compact).
//! * **Cooling.**  An exponential temperature schedule limits the displacement
//!   per iteration.  It cools faster when the layout stops moving ("adaptive
//!   cooling") and stops early once the movement becomes negligible.
//! * **Initialisation.**  Deterministic phyllotaxis seeds (golden-angle spiral),
//!   or the current drawing when `from_sketch` is set.  If all movable nodes of
//!   a component are coincident the sketch carries no direction, so the
//!   deterministic initialisation is used instead ("rotation/reflection
//!   normalisation").
//! * **Substructures.**  Simple cycles, maximal chains (degree ≤ 2), stars
//!   (degree-1 leaves around a root) and tree components are detected on the
//!   topology.  Pure cycle / path / star / tree components get matching initial
//!   geometry; during the simulation chains are straightened, cycles are pulled
//!   towards a circular ring and star leaves are spread evenly around their
//!   root.  The regularisation strength follows `natural_clustering` and
//!   `clustering_strength`.
//! * **Natural clustering.**  Node types (`LayoutOptions::node_types`, colour or
//!   label) pull same-type nodes towards their type centroid.  In addition a
//!   Louvain-style modularity pass finds densely connected communities and
//!   applies a weaker pull to same-community nodes.
//! * **Overlap removal.**  With `allow_overlaps = false` an iterative
//!   minimum-translation separation (using the real rectangles and
//!   `LayoutOptions::node_distance` as the minimum gap) is run after the
//!   simulation; a deterministic right-sweep fallback guarantees the result
//!   even in very dense cases.  Fixed nodes never move.
//! * **Scopes and anchors.**  `LayoutOptions::fixed_nodes` are pinned during
//!   all stages.  `selected_only` lays out the selected nodes together with
//!   their immediate neighbours and pins every other node.
//! * **Components.**  With `separate_components = true` (and no pinned nodes /
//!   sketch) each connected component is laid out in its own local frame and
//!   the component bounding boxes are shelf-packed using
//!   `LayoutOptions::component_spacing`.
//! * **Edge routing.**  Every edge receives an explicit clipped route.  With
//!   `avoid_node_edge_overlaps = true` obstructed edges are routed through a
//!   local grid A* around inflated node rectangles and shortened by line of
//!   sight; self-loops are drawn as small loops at the node border.  With
//!   `use_existing_bends` the previous bend offsets are mapped onto the new
//!   straight baseline and used when they do not cross a node.
//!
//! Orientation is handled centrally by [`crate::apply_layout`]: the module
//! always works in canonical top-to-bottom coordinates and adds a weak flow
//! bias along `+y` for directed edges.

use crate::errors::LayoutResult;
use crate::geometry::{clip_segment_to_rects, segment_intersects_rect_interior, Point, Rect};
use crate::graph::{Graph, NodeId};
use crate::layouts::components::{shelf_arrange, PackBlock};
use crate::options::{LayoutOptions, OrganicOptions};
use crate::rng::Rng;
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

const DOMAIN_INIT: u64 = 0x4F52_4741_4E49_4331; // "ORGANIC1"
const GOLDEN_ANGLE: f64 = 2.399_963_229_728_653;
const ROUTE_CLEARANCE: f64 = 8.0;
const ROUTE_MARGIN: f64 = 0.5;
const SQRT2: f64 = std::f64::consts::SQRT_2;

// ---------------------------------------------------------------------------
// Configuration snapshot
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct Cfg {
    iterations: usize,
    l_eff: f64,
    k0: f64,
    halo: f64,
    allow_overlaps: bool,
    avoid_node_edges: bool,
    natural_clustering: bool,
    clustering_strength: f64,
    gravity: f64,
    from_sketch: bool,
    separate_components: bool,
    use_existing_bends: bool,
    min_gap: f64,
    component_spacing: f64,
    t0: f64,
    t_end: f64,
}

fn effective_iterations(organic: &OrganicOptions) -> usize {
    let quality = if organic.quality.is_finite() {
        organic.quality.clamp(0.0, 1.0)
    } else {
        0.7
    };
    let default_iters = OrganicOptions::default().iterations;
    let shaped = |base: usize| -> usize {
        (base as f64 * (0.45 + 1.1 * quality))
            .round()
            .clamp(20.0, 5000.0) as usize
    };
    if organic.iterations == 0 || organic.iterations == default_iters {
        shaped(default_iters)
    } else {
        // An explicitly configured iteration count overrides the quality
        // scaling; quality still influences the cooling schedule.
        organic.iterations.clamp(1, 100_000)
    }
}

fn build_cfg(options: &LayoutOptions) -> Cfg {
    let organic = &options.organic;
    let pref = if organic.preferred_edge_length.is_finite() && organic.preferred_edge_length > 0.0 {
        organic.preferred_edge_length
    } else {
        120.0
    };
    let compactness = if organic.compactness.is_finite() {
        organic.compactness.clamp(0.0, 1.0)
    } else {
        0.55
    };
    let compact_scale = 1.35 - 0.7 * compactness; // 1.35 (airy) .. 0.65 (compact)
    let l_eff = pref * compact_scale;

    let gravity = if organic.gravity.is_finite() {
        organic.gravity.clamp(0.0, 10.0)
    } else {
        0.04
    };
    let clustering_strength = if organic.clustering_strength.is_finite() {
        organic.clustering_strength.clamp(0.0, 1.0)
    } else {
        0.35
    };
    let min_gap = if options.node_distance.is_finite() {
        options.node_distance.max(0.0)
    } else {
        30.0
    };
    let component_spacing = if options.component_spacing.is_finite() {
        options.component_spacing.max(0.0)
    } else {
        40.0
    };
    let t0 = 0.32 * l_eff.max(60.0);
    let t_end = 0.0015 * l_eff.max(60.0);
    Cfg {
        iterations: effective_iterations(organic),
        l_eff,
        k0: 0.0, // filled below once node extents are known
        halo: 0.0,
        allow_overlaps: organic.allow_overlaps,
        avoid_node_edges: organic.avoid_node_edge_overlaps,
        natural_clustering: organic.natural_clustering,
        clustering_strength,
        gravity,
        from_sketch: organic.from_sketch,
        separate_components: organic.separate_components,
        use_existing_bends: organic.use_existing_bends,
        min_gap,
        component_spacing,
        t0,
        t_end,
    }
}

fn node_extent(node: &crate::graph::Node) -> f64 {
    0.5 * (node.width + node.height)
}

fn finalize_cfg(cfg: &mut Cfg, graph: &Graph) {
    let n = graph.nodes.len();
    let avg_extent = if n == 0 {
        60.0
    } else {
        graph.nodes.iter().map(node_extent).sum::<f64>() / n as f64
    };
    cfg.halo = avg_extent * 2.0 / std::f64::consts::PI;
    cfg.k0 = cfg.l_eff + avg_extent;
    cfg.t0 = 0.32 * cfg.k0.max(60.0);
    cfg.t_end = 0.0015 * cfg.k0.max(60.0);
    cfg.k0 = cfg.k0.max(10.0);
}

// ---------------------------------------------------------------------------
// Substructure detection
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Default)]
struct SubstructureInfo {
    /// Simple cycles (each in cyclic vertex order, starting at the smallest id).
    cycles: Vec<Vec<NodeId>>,
    /// Chain triples `(a, b, c)` where `b` has degree two with neighbours `a`, `c`.
    chains: Vec<(NodeId, NodeId, NodeId)>,
    /// Roots with at least two degree-one leaves.
    stars: Vec<(NodeId, Vec<NodeId>)>,
    /// Whole connected component is a simple cycle.
    pure_cycles: BTreeMap<NodeId, Vec<NodeId>>,
    /// Whole connected component is a simple path.
    pure_paths: BTreeMap<NodeId, Vec<NodeId>>,
    /// Whole connected component is a star: root + leaves.
    pure_stars: BTreeMap<NodeId, (NodeId, Vec<NodeId>)>,
    /// Minimum node id of every tree component.
    tree_components: BTreeSet<NodeId>,
}

#[allow(clippy::too_many_arguments)]
fn bcc_dfs(
    u: usize,
    parent_edge: usize,
    adj_edges: &[Vec<(usize, usize)>],
    disc: &mut [usize],
    low: &mut [usize],
    time: &mut usize,
    stack: &mut Vec<usize>,
    blocks: &mut Vec<Vec<usize>>,
) {
    disc[u] = *time;
    low[u] = *time;
    *time += 1;
    for &(v, eid) in &adj_edges[u] {
        if eid == parent_edge {
            continue;
        }
        if disc[v] == usize::MAX {
            stack.push(eid);
            bcc_dfs(v, eid, adj_edges, disc, low, time, stack, blocks);
            low[u] = low[u].min(low[v]);
            if low[v] >= disc[u] {
                let mut block = Vec::new();
                while let Some(e) = stack.pop() {
                    block.push(e);
                    if e == eid {
                        break;
                    }
                }
                blocks.push(block);
            }
        } else if disc[v] < disc[u] {
            stack.push(eid);
            low[u] = low[u].min(disc[v]);
        }
    }
}

fn cycle_order_from_block(block: &[usize], undirected: &[(NodeId, NodeId)]) -> Option<Vec<NodeId>> {
    let mut blk_adj: BTreeMap<NodeId, Vec<NodeId>> = BTreeMap::new();
    for &eid in block {
        let (a, b) = undirected[eid];
        blk_adj.entry(a).or_default().push(b);
        blk_adj.entry(b).or_default().push(a);
    }
    if blk_adj.is_empty() || blk_adj.values().any(|v| v.len() != 2) {
        return None;
    }
    for list in blk_adj.values_mut() {
        list.sort_unstable();
    }
    let start = *blk_adj.keys().next()?;
    let mut order = Vec::with_capacity(blk_adj.len());
    let mut prev: Option<NodeId> = None;
    let mut cur = start;
    loop {
        order.push(cur);
        let nbrs = &blk_adj[&cur];
        let next = if Some(nbrs[0]) != prev {
            nbrs[0]
        } else {
            nbrs[1]
        };
        if next == start {
            break;
        }
        if order.contains(&next) || order.len() > blk_adj.len() {
            return None;
        }
        prev = Some(cur);
        cur = next;
    }
    if order.len() == blk_adj.len() {
        Some(order)
    } else {
        None
    }
}

fn detect_substructures(graph: &Graph) -> SubstructureInfo {
    let n = graph.nodes.len();
    let mut info = SubstructureInfo::default();
    if n == 0 {
        return info;
    }
    let mut adj: Vec<Vec<NodeId>> = vec![Vec::new(); n];
    let mut deg: Vec<usize> = vec![0; n];
    let mut pair_mult: BTreeMap<(NodeId, NodeId), usize> = BTreeMap::new();
    for e in &graph.edges {
        if e.source >= n || e.target >= n || e.source == e.target {
            continue;
        }
        adj[e.source].push(e.target);
        adj[e.target].push(e.source);
        deg[e.source] += 1;
        deg[e.target] += 1;
        let key = (e.source.min(e.target), e.source.max(e.target));
        *pair_mult.entry(key).or_insert(0) += 1;
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    let comps = graph.connected_components();
    let mut comp_of = vec![0usize; n];
    let mut comp_min: Vec<NodeId> = Vec::with_capacity(comps.len());
    for (ci, comp) in comps.iter().enumerate() {
        comp_min.push(comp[0]);
        for &u in comp {
            comp_of[u] = ci;
        }
    }
    let mut edges_in_comp = vec![0usize; comps.len()];
    for e in &graph.edges {
        if e.source < n && e.target < n && comp_of[e.source] == comp_of[e.target] {
            edges_in_comp[comp_of[e.source]] += 1;
        }
    }

    // Chains: degree-two nodes (counting parallel edges) with two distinct neighbours.
    for i in 0..n {
        if deg[i] == 2 && adj[i].len() == 2 {
            info.chains.push((adj[i][0], i, adj[i][1]));
        }
    }

    // Stars: a root with at least two degree-one leaves.
    for root in 0..n {
        let leaves: Vec<NodeId> = adj[root]
            .iter()
            .copied()
            .filter(|&v| v != root && deg[v] == 1 && adj[v].len() == 1 && adj[v][0] == root)
            .collect();
        if leaves.len() >= 2 {
            info.stars.push((root, leaves));
        }
    }

    // Simple cycles via biconnected components of the simple graph.
    let mut undirected: Vec<(NodeId, NodeId)> = Vec::new();
    for (i, list) in adj.iter().enumerate() {
        for &j in list {
            if i < j {
                undirected.push((i, j));
            }
        }
    }
    let mut adj_edges: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (eid, &(a, b)) in undirected.iter().enumerate() {
        adj_edges[a].push((b, eid));
        adj_edges[b].push((a, eid));
    }
    let mut disc = vec![usize::MAX; n];
    let mut low = vec![0usize; n];
    let mut time = 0usize;
    let mut stack: Vec<usize> = Vec::new();
    let mut blocks: Vec<Vec<usize>> = Vec::new();
    for u in 0..n {
        if disc[u] == usize::MAX {
            bcc_dfs(
                u,
                usize::MAX,
                &adj_edges,
                &mut disc,
                &mut low,
                &mut time,
                &mut stack,
                &mut blocks,
            );
        }
    }
    let mut cycles: Vec<Vec<NodeId>> = Vec::new();
    for block in &blocks {
        if let Some(order) = cycle_order_from_block(block, &undirected) {
            cycles.push(order);
        }
    }
    // Two-node cycles formed by parallel edges.
    for (&(a, b), &mult) in &pair_mult {
        if mult >= 2 {
            cycles.push(vec![a, b]);
        }
    }
    cycles.sort_by(|a, b| a[0].cmp(&b[0]).then_with(|| a.len().cmp(&b.len())));
    cycles.dedup();
    info.cycles = cycles;

    // Pure component shapes and tree components.
    for (ci, comp) in comps.iter().enumerate() {
        let key = comp_min[ci];
        let size = comp.len();
        let edge_count = edges_in_comp[ci];

        // Pure cycle: a cycle covering the whole component.
        let pure_cycle = info
            .cycles
            .iter()
            .find(|c| c.len() == size && comp_of[c[0]] == ci)
            .cloned();
        if let Some(cycle) = pure_cycle {
            info.pure_cycles.insert(key, cycle);
        }

        // Pure path: connected, |E| = |V| - 1, exactly two degree-one nodes, rest degree two.
        if size >= 2 && edge_count == size - 1 {
            let ends: Vec<NodeId> = comp.iter().copied().filter(|&u| deg[u] == 1).collect();
            let all_le2 = comp.iter().all(|&u| deg[u] == 1 || deg[u] == 2);
            if ends.len() == 2 && all_le2 {
                let start = ends[0].min(ends[1]);
                let mut order = vec![start];
                let mut prev: Option<NodeId> = None;
                let mut cur = start;
                loop {
                    let next = adj[cur]
                        .iter()
                        .copied()
                        .find(|&v| Some(v) != prev && !order.contains(&v));
                    match next {
                        Some(v) => {
                            order.push(v);
                            prev = Some(cur);
                            cur = v;
                        }
                        None => break,
                    }
                }
                if order.len() == size {
                    info.pure_paths.insert(key, order);
                }
            }
        }

        // Pure star: root with size-1 degree-one leaves.
        if size >= 3 && edge_count == size - 1 {
            let root = comp.iter().copied().find(|&u| deg[u] == size - 1);
            if let Some(root) = root {
                let leaves: Vec<NodeId> = adj[root].clone();
                if leaves.len() == size - 1
                    && comp.iter().filter(|&&u| u != root).all(|&u| deg[u] == 1)
                {
                    info.pure_stars.insert(key, (root, leaves));
                }
            }
        }

        // Tree component.
        if edge_count == size - 1 {
            info.tree_components.insert(key);
        }
    }

    info
}

// ---------------------------------------------------------------------------
// Natural clustering: Louvain-style modularity local moving
// ---------------------------------------------------------------------------

fn modularity_communities(graph: &Graph) -> Vec<Option<usize>> {
    let n = graph.nodes.len();
    let mut out = vec![None; n];
    if n == 0 {
        return out;
    }
    let mut weights: BTreeMap<(NodeId, NodeId), f64> = BTreeMap::new();
    let mut deg = vec![0.0_f64; n];
    for e in &graph.edges {
        if e.source >= n || e.target >= n || e.source == e.target {
            continue;
        }
        let (a, b) = if e.source < e.target {
            (e.source, e.target)
        } else {
            (e.target, e.source)
        };
        *weights.entry((a, b)).or_insert(0.0) += 1.0;
        deg[a] += 1.0;
        deg[b] += 1.0;
    }
    let m: f64 = weights.values().sum();
    if m <= 0.0 {
        return out;
    }
    let active: Vec<NodeId> = (0..n).filter(|&i| deg[i] > 0.0).collect();
    let mut nbrs: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for (&(a, b), &w) in &weights {
        nbrs[a].push((b, w));
        nbrs[b].push((a, w));
    }
    for list in &mut nbrs {
        list.sort_by_key(|x| x.0);
    }
    let mut comm: Vec<usize> = (0..n).collect();
    let mut tot: Vec<f64> = deg.clone();
    for _round in 0..12 {
        let mut moved = false;
        for &i in &active {
            let old = comm[i];
            let ki = deg[i];
            tot[old] -= ki;
            let mut to: BTreeMap<usize, f64> = BTreeMap::new();
            for &(j, w) in &nbrs[i] {
                *to.entry(comm[j]).or_insert(0.0) += w;
            }
            let mut best_c = old;
            let mut best_gain = *to.get(&old).unwrap_or(&0.0) - ki * tot[old] / (2.0 * m);
            for (&c, &w) in &to {
                if c == old {
                    continue;
                }
                let gain = w - ki * tot[c] / (2.0 * m);
                if gain > best_gain + 1e-12 || ((gain - best_gain).abs() <= 1e-12 && c < best_c) {
                    best_gain = gain;
                    best_c = c;
                }
            }
            comm[i] = best_c;
            tot[best_c] += ki;
            if best_c != old {
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    let mut groups: BTreeMap<usize, Vec<NodeId>> = BTreeMap::new();
    for &i in &active {
        groups.entry(comm[i]).or_default().push(i);
    }
    let mut next = 0usize;
    for nodes in groups.values() {
        let len = nodes.len();
        // Skip trivial and uninformative "everything is one cluster" results.
        if len >= 2 && len * 100 < active.len() * 65 {
            for &node in nodes {
                out[node] = Some(next);
            }
            next += 1;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Initialisation
// ---------------------------------------------------------------------------

fn support(w: f64, h: f64, ux: f64, uy: f64) -> f64 {
    0.5 * (w * ux.abs() + h * uy.abs())
}

fn init_phyllotaxis(
    _graph: &Graph,
    cfg: &Cfg,
    nodes: &[NodeId],
    center: Point,
    movable: &[bool],
    rng: &mut Rng,
    pos: &mut [Point],
) {
    let list: Vec<NodeId> = nodes
        .iter()
        .copied()
        .filter(|&i| movable.get(i).copied().unwrap_or(true))
        .collect();
    if list.is_empty() {
        return;
    }
    if list.len() == 1 {
        pos[list[0]] = center;
        return;
    }
    let phase = rng.range_f64(0.0, std::f64::consts::TAU);
    let step = (0.5 * cfg.k0).max(24.0);
    for (k, &node) in list.iter().enumerate() {
        let ang = phase + k as f64 * GOLDEN_ANGLE;
        let rad = step * ((k as f64 + 0.35).sqrt());
        pos[node] = Point::new(center.x + rad * ang.cos(), center.y + rad * ang.sin());
    }
}

fn init_pure_cycle(
    graph: &Graph,
    cfg: &Cfg,
    order: &[NodeId],
    center: Point,
    movable: &[bool],
    pos: &mut [Point],
) {
    let n = order.len();
    if n < 2 {
        return;
    }
    let mut max_req = 1.0_f64;
    for k in 0..n {
        let a = &graph.nodes[order[k]];
        let b = &graph.nodes[order[(k + 1) % n]];
        let req = cfg.l_eff + 0.5 * (node_extent(a) + node_extent(b));
        max_req = max_req.max(req);
    }
    let sin = (std::f64::consts::PI / n as f64).sin().max(0.05);
    let radius = max_req / (2.0 * sin);
    for (k, &node) in order.iter().enumerate() {
        let ang = -std::f64::consts::FRAC_PI_2 + k as f64 * std::f64::consts::TAU / n as f64;
        if movable.get(node).copied().unwrap_or(true) {
            pos[node] = Point::new(center.x + radius * ang.cos(), center.y + radius * ang.sin());
        }
    }
}

fn init_pure_path(
    graph: &Graph,
    cfg: &Cfg,
    order: &[NodeId],
    center: Point,
    movable: &[bool],
    pos: &mut [Point],
) {
    let n = order.len();
    if n < 2 {
        return;
    }
    let mut gaps = Vec::with_capacity(n.saturating_sub(1));
    let mut total = 0.0_f64;
    for k in 0..n - 1 {
        let a = &graph.nodes[order[k]];
        let b = &graph.nodes[order[k + 1]];
        let gap = 0.5 * (a.width + b.width) + cfg.l_eff;
        gaps.push(gap);
        total += gap;
    }
    let mut x = -total * 0.5;
    for (k, &node) in order.iter().enumerate() {
        if k > 0 {
            x += gaps[k - 1];
        }
        if movable.get(node).copied().unwrap_or(true) {
            pos[node] = Point::new(center.x + x, center.y);
        }
    }
}

fn init_pure_star(
    graph: &Graph,
    cfg: &Cfg,
    root: NodeId,
    leaves: &[NodeId],
    center: Point,
    movable: &[bool],
    pos: &mut [Point],
) {
    let k = leaves.len();
    if k == 0 {
        return;
    }
    if movable.get(root).copied().unwrap_or(true) {
        pos[root] = center;
    }
    let mut radius = 1.0_f64;
    let root_ext = node_extent(&graph.nodes[root]);
    for &leaf in leaves {
        radius = radius.max(cfg.l_eff + 0.5 * (root_ext + node_extent(&graph.nodes[leaf])));
    }
    if k >= 2 {
        let sin = (std::f64::consts::PI / k as f64).sin().max(0.05);
        for idx in 0..k {
            let i = leaves[idx];
            let j = leaves[(idx + 1) % k];
            let chord_req = 0.5 * (node_extent(&graph.nodes[i]) + node_extent(&graph.nodes[j]))
                + 0.15 * cfg.l_eff;
            radius = radius.max(chord_req / (2.0 * sin));
        }
    }
    for (idx, &leaf) in leaves.iter().enumerate() {
        let ang = -std::f64::consts::FRAC_PI_2 + idx as f64 * std::f64::consts::TAU / k as f64;
        if movable.get(leaf).copied().unwrap_or(true) {
            pos[leaf] = Point::new(center.x + radius * ang.cos(), center.y + radius * ang.sin());
        }
    }
}

fn init_tree(
    graph: &Graph,
    cfg: &Cfg,
    comp: &[NodeId],
    center: Point,
    movable: &[bool],
    pos: &mut [Point],
) {
    if comp.is_empty() {
        return;
    }
    let set: BTreeSet<NodeId> = comp.iter().copied().collect();
    let nbr = |u: NodeId| -> Vec<NodeId> {
        graph
            .neighbors(u)
            .into_iter()
            .filter(|v| set.contains(v))
            .collect()
    };
    // Root: highest degree, smallest id on ties.
    let mut root = comp[0];
    let mut best_deg = nbr(root).len();
    for &u in &comp[1..] {
        let d = nbr(u).len();
        if d > best_deg || (d == best_deg && u < root) {
            root = u;
            best_deg = d;
        }
    }
    let mut children: BTreeMap<NodeId, Vec<NodeId>> = BTreeMap::new();
    let mut parent: BTreeMap<NodeId, NodeId> = BTreeMap::new();
    let mut queue: Vec<NodeId> = vec![root];
    let mut head = 0usize;
    let mut visited: BTreeSet<NodeId> = BTreeSet::new();
    visited.insert(root);
    while head < queue.len() {
        let u = queue[head];
        head += 1;
        for v in nbr(u) {
            if v == u || visited.contains(&v) {
                continue;
            }
            visited.insert(v);
            parent.insert(v, u);
            children.entry(u).or_default().push(v);
            queue.push(v);
        }
    }
    if queue.len() != comp.len() {
        // Should not happen for a tree component; fall back to a spiral.
        init_phyllotaxis(graph, cfg, comp, center, movable, &mut Rng::new(1), pos);
        return;
    }
    let mut size: BTreeMap<NodeId, usize> = BTreeMap::new();
    for &u in queue.iter().rev() {
        let mut s = 1usize;
        if let Some(ch) = children.get(&u) {
            for &c in ch {
                s += *size.get(&c).unwrap_or(&1);
            }
        }
        size.insert(u, s);
    }
    let avg_ext = comp
        .iter()
        .map(|&u| node_extent(&graph.nodes[u]))
        .sum::<f64>()
        / comp.len() as f64;
    let ring = (cfg.l_eff + avg_ext).max(40.0);
    let mut assign: BTreeMap<NodeId, Point> = BTreeMap::new();
    assign.insert(root, center);
    let mut stack: Vec<(NodeId, usize, f64, f64)> = vec![(root, 0, 0.0, std::f64::consts::TAU)];
    while let Some((u, level, a0, a1)) = stack.pop() {
        let ch = match children.get(&u) {
            Some(ch) if !ch.is_empty() => ch.clone(),
            _ => continue,
        };
        let total: f64 = ch
            .iter()
            .map(|c| *size.get(c).unwrap_or(&1) as f64 + 0.5)
            .sum();
        let mut start = a0;
        let mut next_items = Vec::new();
        for c in ch {
            let span = (a1 - a0) * (*size.get(&c).unwrap_or(&1) as f64 + 0.5) / total.max(1e-9);
            let ang = start + span * 0.5;
            let rad = (level + 1) as f64 * ring;
            assign.insert(
                c,
                Point::new(center.x + rad * ang.cos(), center.y + rad * ang.sin()),
            );
            next_items.push((c, level + 1, start, start + span));
            start += span;
        }
        for item in next_items.into_iter().rev() {
            stack.push(item);
        }
    }
    for (&u, p) in &assign {
        if movable.get(u).copied().unwrap_or(true) {
            pos[u] = *p;
        }
    }
}

/// Initialise the movable nodes of one component.
#[allow(clippy::too_many_arguments)]
fn init_component(
    graph: &Graph,
    cfg: &Cfg,
    comp: &[NodeId],
    subs: &SubstructureInfo,
    center: Point,
    movable: &[bool],
    rng: &mut Rng,
    pos: &mut [Point],
) {
    if comp.is_empty() {
        return;
    }
    let key = comp[0];
    if let Some(order) = subs.pure_cycles.get(&key) {
        init_pure_cycle(graph, cfg, order, center, movable, pos);
    } else if let Some(order) = subs.pure_paths.get(&key) {
        init_pure_path(graph, cfg, order, center, movable, pos);
    } else if let Some((root, leaves)) = subs.pure_stars.get(&key) {
        init_pure_star(graph, cfg, *root, leaves, center, movable, pos);
    } else if subs.tree_components.contains(&key) {
        init_tree(graph, cfg, comp, center, movable, pos);
    } else {
        init_phyllotaxis(graph, cfg, comp, center, movable, rng, pos);
    }
}

/// Rotate the member positions so that the mean direction of directed edges
/// points along canonical +y.  This is a rigid rotation of the whole layout
/// (or component) and is skipped when the directed edges have no clear common
/// direction.  It realises the documented orientation behaviour of the organic
/// layout for from-scratch runs; sketches and pinned nodes are never rotated.
fn align_flow(graph: &Graph, members: &[NodeId], pos: &mut [Point]) -> bool {
    let m = members.len();
    if m < 2 {
        return false;
    }
    let set: BTreeSet<NodeId> = members.iter().copied().collect();
    let mut vx = 0.0_f64;
    let mut vy = 0.0_f64;
    let mut count = 0usize;
    for e in &graph.edges {
        if !e.directed || e.source == e.target {
            continue;
        }
        if !set.contains(&e.source) || !set.contains(&e.target) {
            continue;
        }
        let d = pos[e.target] - pos[e.source];
        let len = d.length();
        if len <= 1e-9 {
            continue;
        }
        vx += d.x / len;
        vy += d.y / len;
        count += 1;
    }
    if count == 0 {
        return false;
    }
    let mag = vx.hypot(vy);
    if mag < 0.35 * count as f64 {
        return false;
    }
    let angle = vy.atan2(vx);
    let delta = std::f64::consts::FRAC_PI_2 - angle;
    if delta.abs() <= 1e-9 {
        return false;
    }
    let mut cx = 0.0;
    let mut cy = 0.0;
    for &g in members {
        cx += pos[g].x;
        cy += pos[g].y;
    }
    cx /= m as f64;
    cy /= m as f64;
    let center = Point::new(cx, cy);
    for &g in members {
        let rel = pos[g] - center;
        let rot = rel.rotate(delta);
        pos[g] = Point::new(center.x + rot.x, center.y + rot.y);
    }
    true
}

// ---------------------------------------------------------------------------
// Force simulation
// ---------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn run_force(
    graph: &Graph,
    cfg: &Cfg,
    members: &[NodeId],
    movable: &[bool],
    pos: &mut [Point],
    type_ids: &[Option<usize>],
    communities: &[Option<usize>],
    subs: &SubstructureInfo,
    gravity_center: Point,
) {
    let m = members.len();
    if m == 0 {
        return;
    }
    let mut local_of = vec![usize::MAX; pos.len()];
    for (li, &g) in members.iter().enumerate() {
        local_of[g] = li;
    }
    let mut p: Vec<Point> = members.iter().map(|&g| pos[g]).collect();
    let w: Vec<f64> = members.iter().map(|&g| graph.nodes[g].width).collect();
    let h: Vec<f64> = members.iter().map(|&g| graph.nodes[g].height).collect();
    let ext: Vec<f64> = members
        .iter()
        .map(|&g| node_extent(&graph.nodes[g]))
        .collect();
    let mv: Vec<bool> = members.iter().map(|&g| movable[g]).collect();
    if !mv.iter().any(|&x| x) {
        return;
    }
    let mut edges: Vec<(usize, usize, bool)> = Vec::new();
    for e in &graph.edges {
        if e.source == e.target {
            continue;
        }
        let sa = local_of.get(e.source).copied().unwrap_or(usize::MAX);
        let ta = local_of.get(e.target).copied().unwrap_or(usize::MAX);
        if sa != usize::MAX && ta != usize::MAX {
            edges.push((sa, ta, e.directed));
        }
    }
    let mut multdeg = vec![0usize; m];
    for &(a, b, _) in &edges {
        multdeg[a] += 1;
        multdeg[b] += 1;
    }

    // Local chains (degree-two nodes).
    let mut chains: Vec<(usize, usize, usize)> = Vec::new();
    for li in 0..m {
        if multdeg[li] != 2 {
            continue;
        }
        let g = members[li];
        let nbrs: Vec<usize> = graph
            .neighbors(g)
            .into_iter()
            .filter_map(|nb| {
                let l = local_of.get(nb).copied().unwrap_or(usize::MAX);
                if l != usize::MAX && l != li {
                    Some(l)
                } else {
                    None
                }
            })
            .collect();
        if nbrs.len() == 2 {
            chains.push((nbrs[0], li, nbrs[1]));
        }
    }
    let cycles: Vec<Vec<usize>> = subs
        .cycles
        .iter()
        .filter_map(|c| {
            let loc: Vec<usize> = c
                .iter()
                .map(|n| local_of.get(*n).copied().unwrap_or(usize::MAX))
                .collect();
            if loc.len() >= 2 && loc.iter().all(|&l| l != usize::MAX) {
                Some(loc)
            } else {
                None
            }
        })
        .collect();
    let stars: Vec<(usize, Vec<usize>)> = subs
        .stars
        .iter()
        .filter_map(|(root, leaves)| {
            let r = local_of.get(*root).copied().unwrap_or(usize::MAX);
            if r == usize::MAX {
                return None;
            }
            let ls: Vec<usize> = leaves
                .iter()
                .filter_map(|n| {
                    let l = local_of.get(*n).copied().unwrap_or(usize::MAX);
                    if l != usize::MAX {
                        Some(l)
                    } else {
                        None
                    }
                })
                .collect();
            if ls.len() >= 2 {
                Some((r, ls))
            } else {
                None
            }
        })
        .collect();

    // Clustering groups restricted to this member set.
    let mut type_groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    if cfg.natural_clustering && cfg.clustering_strength > 0.0 {
        for (li, &g) in members.iter().enumerate() {
            if let Some(t) = type_ids.get(g).copied().flatten() {
                type_groups.entry(t).or_default().push(li);
            }
        }
        type_groups.retain(|_, v| v.len() >= 2 && v.len() < m);
    }
    let mut community_groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    if cfg.natural_clustering && cfg.clustering_strength > 0.0 {
        for (li, &g) in members.iter().enumerate() {
            if let Some(c) = communities.get(g).copied().flatten() {
                community_groups.entry(c).or_default().push(li);
            }
        }
        community_groups.retain(|_, v| v.len() >= 2 && v.len() < m);
    }
    let type_pull = cfg.clustering_strength * 20.0;
    let community_pull = cfg.clustering_strength * 4.0;
    let sub_coeff = if cfg.natural_clustering {
        0.16 + 0.42 * cfg.clustering_strength
    } else {
        0.0
    };
    let flow_coeff = if cfg.from_sketch { 0.0 } else { 0.07 };
    const SPRING_GAIN: f64 = 1.35;

    let iters = cfg.iterations.max(1);
    let t_start = cfg.t0.max(1e-6);
    let t_end = cfg.t_end.max(1e-6).min(t_start);
    let base_cool = (t_end / t_start).clamp(1e-9, 1.0).powf(1.0 / iters as f64);
    let mut temp = t_start;
    let mut slow_streak = 0usize;

    for _iter in 0..iters {
        let mut disp = vec![Point::ZERO; m];

        // Pairwise rectangle-aware repulsion (Fruchterman–Reingold).
        for a in 0..m {
            for b in (a + 1)..m {
                if !mv[a] && !mv[b] {
                    continue;
                }
                let dx = p[a].x - p[b].x;
                let dy = p[a].y - p[b].y;
                let dist2 = dx * dx + dy * dy;
                let dist = dist2.sqrt();
                let (ux, uy) = if dist > 1e-9 {
                    (dx / dist, dy / dist)
                } else {
                    let ang = (a as f64 * GOLDEN_ANGLE + b as f64 * 1.618_033_988_75)
                        % std::f64::consts::TAU;
                    (ang.cos(), ang.sin())
                };
                let sup_a = support(w[a], h[a], ux, uy);
                let sup_b = support(w[b], h[b], ux, uy);
                let border = (dist - sup_a - sup_b).max(0.0);
                let eff = (border + cfg.halo).max(0.25 * cfg.k0).max(1e-6);
                let f = cfg.k0 * cfg.k0 / eff;
                let fx = ux * f;
                let fy = uy * f;
                disp[a].x += fx;
                disp[a].y += fy;
                disp[b].x -= fx;
                disp[b].y -= fy;
            }
        }

        // Edge attraction (Fruchterman–Reingold d²/target, border-to-border target).
        for &(a, b, _) in &edges {
            if !mv[a] && !mv[b] {
                continue;
            }
            let dx = p[b].x - p[a].x;
            let dy = p[b].y - p[a].y;
            let dist = dx.hypot(dy);
            if dist <= 1e-9 {
                continue;
            }
            let ux = dx / dist;
            let uy = dy / dist;
            let sup_a = support(w[a], h[a], ux, uy);
            let sup_b = support(w[b], h[b], ux, uy);
            let target = (cfg.l_eff + sup_a + sup_b).max(1.0);
            let f = SPRING_GAIN * dist * dist / target;
            let fx = ux * f;
            let fy = uy * f;
            disp[a].x += fx;
            disp[a].y += fy;
            disp[b].x -= fx;
            disp[b].y -= fy;
        }

        // Weak gravity towards the gravity centre.
        if cfg.gravity > 0.0 {
            for i in 0..m {
                if !mv[i] {
                    continue;
                }
                disp[i].x += (gravity_center.x - p[i].x) * cfg.gravity;
                disp[i].y += (gravity_center.y - p[i].y) * cfg.gravity;
            }
        }

        // Type clustering.
        if type_pull > 0.0 {
            for group in type_groups.values() {
                let inv = 1.0 / group.len() as f64;
                let mut cx = 0.0;
                let mut cy = 0.0;
                for &i in group {
                    cx += p[i].x;
                    cy += p[i].y;
                }
                cx *= inv;
                cy *= inv;
                for &i in group {
                    if mv[i] {
                        disp[i].x += (cx - p[i].x) * type_pull;
                        disp[i].y += (cy - p[i].y) * type_pull;
                    }
                }
            }
        }
        // Connectivity-based community clustering.
        if community_pull > 0.0 {
            for group in community_groups.values() {
                let inv = 1.0 / group.len() as f64;
                let mut cx = 0.0;
                let mut cy = 0.0;
                for &i in group {
                    cx += p[i].x;
                    cy += p[i].y;
                }
                cx *= inv;
                cy *= inv;
                for &i in group {
                    if mv[i] {
                        disp[i].x += (cx - p[i].x) * community_pull;
                        disp[i].y += (cy - p[i].y) * community_pull;
                    }
                }
            }
        }

        // Substructure regularisers.
        if sub_coeff > 0.0 {
            for &(a, b, c) in &chains {
                let mx = (p[a].x + p[c].x) * 0.5;
                let my = (p[a].y + p[c].y) * 0.5;
                let fx = (mx - p[b].x) * sub_coeff;
                let fy = (my - p[b].y) * sub_coeff;
                disp[b].x += fx;
                disp[b].y += fy;
                disp[a].x -= fx * 0.5;
                disp[a].y -= fy * 0.5;
                disp[c].x -= fx * 0.5;
                disp[c].y -= fy * 0.5;
            }
            for cyc in &cycles {
                let k = cyc.len();
                if k < 2 {
                    continue;
                }
                let inv = 1.0 / k as f64;
                let mut cx = 0.0;
                let mut cy = 0.0;
                for &i in cyc {
                    cx += p[i].x;
                    cy += p[i].y;
                }
                cx *= inv;
                cy *= inv;
                let mut r = 0.0;
                for &i in cyc {
                    r += (p[i].x - cx).hypot(p[i].y - cy);
                }
                r = (r * inv).max(0.35 * cfg.k0);
                for (idx, &i) in cyc.iter().enumerate() {
                    let vx = p[i].x - cx;
                    let vy = p[i].y - cy;
                    let len = vx.hypot(vy);
                    let (ux, uy) = if len > 1e-9 {
                        (vx / len, vy / len)
                    } else {
                        let ang = -std::f64::consts::FRAC_PI_2
                            + std::f64::consts::TAU * idx as f64 / k as f64;
                        (ang.cos(), ang.sin())
                    };
                    let ix = cx + ux * r;
                    let iy = cy + uy * r;
                    disp[i].x += (ix - p[i].x) * sub_coeff * 0.9;
                    disp[i].y += (iy - p[i].y) * sub_coeff * 0.9;
                }
            }
            for (root, leaves) in &stars {
                let k = leaves.len();
                let (rx, ry) = (p[*root].x, p[*root].y);
                let mut sorted = leaves.clone();
                sorted.sort_by(|&a, &b| {
                    let aa = (p[a].y - ry).atan2(p[a].x - rx);
                    let ab = (p[b].y - ry).atan2(p[b].x - rx);
                    aa.total_cmp(&ab)
                        .then_with(|| p[a].distance(p[*root]).total_cmp(&p[b].distance(p[*root])))
                        .then(a.cmp(&b))
                });
                let mut r = 0.0;
                for &lf in leaves {
                    r += (p[lf].x - rx).hypot(p[lf].y - ry);
                }
                r /= k as f64;
                let mut base_r = 0.0_f64;
                for &lf in leaves {
                    base_r = base_r.max(cfg.l_eff + 0.5 * (ext[*root] + ext[lf]));
                }
                if k >= 2 {
                    let sin = (std::f64::consts::PI / k as f64).sin().max(0.05);
                    for idx in 0..k {
                        let i = sorted[idx];
                        let j = sorted[(idx + 1) % k];
                        let chord_req = 0.5 * (ext[i] + ext[j]) + 0.15 * cfg.l_eff;
                        base_r = base_r.max(chord_req / (2.0 * sin));
                    }
                }
                r = r.max(base_r);
                let a0 = (p[sorted[0]].y - ry).atan2(p[sorted[0]].x - rx);
                for (idx, &lf) in sorted.iter().enumerate() {
                    let ang = a0 + std::f64::consts::TAU * idx as f64 / k as f64;
                    let ix = rx + r * ang.cos();
                    let iy = ry + r * ang.sin();
                    disp[lf].x += (ix - p[lf].x) * sub_coeff * 0.9;
                    disp[lf].y += (iy - p[lf].y) * sub_coeff * 0.9;
                }
            }
        }

        // Weak directional flow bias along canonical +y for directed edges.
        if flow_coeff > 0.0 {
            for &(a, b, directed) in &edges {
                if !directed {
                    continue;
                }
                let dy = p[b].y - p[a].y;
                let want = 0.45 * cfg.k0;
                if dy < want {
                    let strength = flow_coeff * cfg.k0 * ((want - dy) / want).clamp(0.0, 1.8);
                    disp[b].y += strength;
                    disp[a].y -= strength;
                }
            }
        }

        // Apply displacement, limited by the current temperature.
        let mut max_move = 0.0_f64;
        for i in 0..m {
            if !mv[i] {
                continue;
            }
            let d = disp[i];
            let len = d.length();
            let step = if len > temp { d * (temp / len) } else { d };
            p[i] += step;
            max_move = max_move.max(step.length());
        }

        // Adaptive cooling: speed up when the layout has almost settled.
        let ratio = if temp > 1e-12 { max_move / temp } else { 0.0 };
        let adapt = if ratio < 0.25 {
            1.7
        } else if ratio < 0.55 {
            1.25
        } else {
            1.0
        };
        temp = (temp * base_cool.powf(adapt)).max(t_end);
        if max_move < 0.002 * cfg.k0 {
            slow_streak += 1;
        } else {
            slow_streak = 0;
        }
        if slow_streak >= 8 && temp <= t_start * 0.05 {
            break;
        }
    }

    for (li, &g) in members.iter().enumerate() {
        if movable[g] {
            pos[g] = p[li];
        }
    }
}

// ---------------------------------------------------------------------------
// Overlap removal
// ---------------------------------------------------------------------------

fn separate_overlaps(graph: &Graph, pos: &mut [Point], movable: &[bool], gap: f64) {
    let n = pos.len();
    if n < 2 {
        return;
    }
    let gap = gap.max(0.0);
    let eps = 0.02;
    let mut converged = false;
    for _pass in 0..400 {
        let mut any = false;
        for i in 0..n {
            for j in (i + 1)..n {
                if !movable[i] && !movable[j] {
                    continue;
                }
                let wi = graph.nodes[i].width;
                let hi = graph.nodes[i].height;
                let wj = graph.nodes[j].width;
                let hj = graph.nodes[j].height;
                let dx = pos[j].x - pos[i].x;
                let dy = pos[j].y - pos[i].y;
                let rx = (wi + wj) * 0.5 + gap;
                let ry = (hi + hj) * 0.5 + gap;
                if dx.abs() < rx - 1e-9 && dy.abs() < ry - 1e-9 {
                    any = true;
                    let ox = rx - dx.abs();
                    let oy = ry - dy.abs();
                    if ox <= oy {
                        let dir = if dx >= 0.0 { 1.0 } else { -1.0 };
                        let need = ox + eps;
                        match (movable[i], movable[j]) {
                            (true, true) => {
                                pos[i].x -= dir * need * 0.5;
                                pos[j].x += dir * need * 0.5;
                            }
                            (true, false) => pos[i].x -= dir * need,
                            (false, true) => pos[j].x += dir * need,
                            (false, false) => {}
                        }
                    } else {
                        let dir = if dy >= 0.0 { 1.0 } else { -1.0 };
                        let need = oy + eps;
                        match (movable[i], movable[j]) {
                            (true, true) => {
                                pos[i].y -= dir * need * 0.5;
                                pos[j].y += dir * need * 0.5;
                            }
                            (true, false) => pos[i].y -= dir * need,
                            (false, true) => pos[j].y += dir * need,
                            (false, false) => {}
                        }
                    }
                }
            }
        }
        if !any {
            converged = true;
            break;
        }
    }
    if converged {
        return;
    }
    // Deterministic right-sweep fallback: guarantees separation of every pair
    // that has at least one movable node (fixed–fixed overlaps cannot be fixed).
    let mut order: Vec<usize> = (0..n).filter(|&i| movable[i]).collect();
    order.sort_by(|&a, &b| {
        pos[a]
            .x
            .total_cmp(&pos[b].x)
            .then_with(|| pos[a].y.total_cmp(&pos[b].y))
            .then(a.cmp(&b))
    });
    for &i in &order {
        loop {
            let mut moved = false;
            for j in 0..n {
                if j == i {
                    continue;
                }
                let rx = (graph.nodes[i].width + graph.nodes[j].width) * 0.5 + gap + eps;
                let ry = (graph.nodes[i].height + graph.nodes[j].height) * 0.5 + gap + eps;
                let dx = pos[i].x - pos[j].x;
                let dy = pos[i].y - pos[j].y;
                if dx.abs() < rx && dy.abs() < ry {
                    let target = pos[j].x + rx;
                    if target > pos[i].x {
                        pos[i].x = target;
                    } else {
                        pos[i].x += rx;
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

// ---------------------------------------------------------------------------
// Edge routing: straight clipping, bend hints, self loops, grid A* detours
// ---------------------------------------------------------------------------

fn clipped_straight(graph: &Graph, rects: &[Rect], s: NodeId, t: NodeId) -> Vec<Point> {
    let sc = graph.nodes[s].center;
    let tc = graph.nodes[t].center;
    if sc.is_approx(tc, 1e-9) {
        return vec![sc, tc];
    }
    let (a, b) = clip_segment_to_rects(sc, &rects[s], tc, &rects[t]);
    if !a.is_finite() || !b.is_finite() || a.is_approx(b, 1e-6) {
        return vec![sc, tc];
    }
    if rects[s].inflate(-0.01).contains_point(a) || rects[t].inflate(-0.01).contains_point(b) {
        return vec![sc, tc];
    }
    vec![a, b]
}

fn obstacle_nodes(graph: &Graph, s: NodeId, t: NodeId) -> Vec<usize> {
    let n = graph.nodes.len();
    (0..n)
        .filter(|&i| {
            if i == s || i == t {
                return false;
            }
            if graph.is_ancestor(i, s) || graph.is_ancestor(i, t) {
                return false;
            }
            if graph.is_ancestor(s, i) || graph.is_ancestor(t, i) {
                return false;
            }
            let nd = &graph.nodes[i];
            nd.width > 2.0 * ROUTE_MARGIN && nd.height > 2.0 * ROUTE_MARGIN
        })
        .collect()
}

fn route_clear(route: &[Point], rects: &[Rect], obstacles: &[usize]) -> bool {
    if route.len() < 2 {
        return false;
    }
    for w in route.windows(2) {
        if w[0].distance(w[1]) <= 1e-9 {
            continue;
        }
        for &o in obstacles {
            if segment_intersects_rect_interior(w[0], w[1], &rects[o], ROUTE_MARGIN) {
                return false;
            }
        }
    }
    true
}

/// Map old bend offsets (from a previous route) onto the new straight baseline.
fn bend_hint_route(
    old_centers: &[Point],
    old_route: &[Point],
    s: usize,
    t: usize,
    straight: &[Point],
) -> Option<Vec<Point>> {
    if old_route.len() < 3 || straight.len() < 2 {
        return None;
    }
    let os = *old_centers.get(s)?;
    let ot = *old_centers.get(t)?;
    let old_axis = ot - os;
    let old_len = old_axis.length();
    if old_len < 1e-6 {
        return None;
    }
    let a = *straight.first()?;
    let b = *straight.last()?;
    let new_axis = b - a;
    let new_len = new_axis.length();
    if new_len < 1e-6 {
        return None;
    }
    let old_u = old_axis / old_len;
    let old_perp = old_u.perp();
    let new_u = new_axis / new_len;
    let new_perp = new_u.perp();
    let mut out = Vec::with_capacity(old_route.len());
    out.push(a);
    for &p in &old_route[1..old_route.len() - 1] {
        let rel = p - os;
        let along = rel.dot(old_axis) / (old_len * old_len);
        let lateral = rel.dot(old_perp) / old_len;
        let mapped = a + new_u * (new_len * along) + new_perp * (new_len * lateral);
        if !mapped.is_finite() {
            return None;
        }
        out.push(mapped);
    }
    out.push(b);
    Some(out)
}

fn self_loop_candidates(rect: &Rect) -> Vec<Vec<Point>> {
    let c = rect.center();
    let out = 16.0_f64.max(rect.width.min(rect.height) * 0.25);
    let half_y = (rect.height * 0.18).clamp(4.0, 14.0);
    let half_x = (rect.width * 0.18).clamp(4.0, 14.0);
    let mut routes = Vec::new();
    for k in 0..3 {
        let d = out + k as f64 * 12.0;
        routes.push(vec![
            Point::new(rect.right(), c.y - half_y),
            Point::new(rect.right() + d, c.y - half_y),
            Point::new(rect.right() + d, c.y + half_y),
            Point::new(rect.right(), c.y + half_y),
        ]);
        routes.push(vec![
            Point::new(c.x + half_x, rect.top()),
            Point::new(c.x + half_x, rect.top() - d),
            Point::new(c.x - half_x, rect.top() - d),
            Point::new(c.x - half_x, rect.top()),
        ]);
        routes.push(vec![
            Point::new(c.x - half_x, rect.bottom()),
            Point::new(c.x - half_x, rect.bottom() + d),
            Point::new(c.x + half_x, rect.bottom() + d),
            Point::new(c.x + half_x, rect.bottom()),
        ]);
        routes.push(vec![
            Point::new(rect.left(), c.y + half_y),
            Point::new(rect.left() - d, c.y + half_y),
            Point::new(rect.left() - d, c.y - half_y),
            Point::new(rect.left(), c.y - half_y),
        ]);
    }
    routes
}

fn self_loop_route(graph: &Graph, rects: &[Rect], s: NodeId, avoid: bool) -> Vec<Point> {
    let candidates = self_loop_candidates(&rects[s]);
    if avoid {
        let obstacles = obstacle_nodes(graph, s, s);
        for cand in &candidates {
            if route_clear(cand, rects, &obstacles) {
                return cand.clone();
            }
        }
    }
    candidates
        .into_iter()
        .next()
        .unwrap_or_else(|| vec![graph.nodes[s].center, graph.nodes[s].center])
}

fn octile(c1: usize, r1: usize, c2: usize, r2: usize, step: f64) -> f64 {
    let dx = (c1 as f64 - c2 as f64).abs();
    let dy = (r1 as f64 - r2 as f64).abs();
    (dx.max(dy) + (SQRT2 - 1.0) * dx.min(dy)) * step
}

fn cell_of(point: Point, ox: f64, oy: f64, step: f64, cols: usize, rows: usize) -> (usize, usize) {
    let c = ((point.x - ox) / step).floor();
    let r = ((point.y - oy) / step).floor();
    let c = if c.is_finite() {
        c.clamp(0.0, (cols - 1) as f64) as usize
    } else {
        0
    };
    let r = if r.is_finite() {
        r.clamp(0.0, (rows - 1) as f64) as usize
    } else {
        0
    };
    (c, r)
}

#[allow(clippy::too_many_arguments)]
fn find_port_cell(
    point: Point,
    rects: &[Rect],
    s: NodeId,
    t: NodeId,
    obstacles: &[usize],
    clearance: f64,
    cols: usize,
    rows: usize,
    step: f64,
    ox: f64,
    oy: f64,
    blocked: &[bool],
) -> Option<usize> {
    let (pc, pr) = cell_of(point, ox, oy, step, cols, rows);
    let max_radius = 10usize;
    for radius in 0..=max_radius {
        let mut best: Option<(f64, usize)> = None;
        let c0 = pc.saturating_sub(radius);
        let c1 = (pc + radius).min(cols - 1);
        let r0 = pr.saturating_sub(radius);
        let r1 = (pr + radius).min(rows - 1);
        for r in r0..=r1 {
            for c in c0..=c1 {
                if radius > 0 {
                    let dc = c.abs_diff(pc);
                    let dr = r.abs_diff(pr);
                    if dc.max(dr) != radius {
                        continue;
                    }
                }
                let idx = r * cols + c;
                if blocked[idx] {
                    continue;
                }
                let center = Point::new(ox + (c as f64 + 0.5) * step, oy + (r as f64 + 0.5) * step);
                if rects[s].inflate(0.5).contains_point(center)
                    || rects[t].inflate(0.5).contains_point(center)
                {
                    continue;
                }
                let mut ok = true;
                for &o in obstacles {
                    if segment_intersects_rect_interior(
                        point,
                        center,
                        &rects[o].inflate(clearance * 0.5),
                        0.0,
                    ) {
                        ok = false;
                        break;
                    }
                }
                if !ok {
                    continue;
                }
                let d = point.distance(center);
                let take = match best {
                    None => true,
                    Some((bd, bi)) => d < bd - 1e-9 || ((d - bd).abs() <= 1e-9 && idx < bi),
                };
                if take {
                    best = Some((d, idx));
                }
            }
        }
        if let Some((_, idx)) = best {
            return Some(idx);
        }
    }
    None
}

fn shortcut_clear(
    a: Point,
    b: Point,
    rects: &[Rect],
    block_nodes: &[usize],
    s: NodeId,
    t: NodeId,
    clearance: f64,
) -> bool {
    if a.distance(b) <= 1e-9 {
        return true;
    }
    for &i in block_nodes {
        if i == s || i == t {
            let shrunk = rects[i].inflate(-1.0);
            if shrunk.width > 0.0
                && shrunk.height > 0.0
                && segment_intersects_rect_interior(a, b, &shrunk, 0.0)
            {
                return false;
            }
        } else {
            let inflated = rects[i].inflate(clearance * 0.5);
            if segment_intersects_rect_interior(a, b, &inflated, 0.0) {
                return false;
            }
        }
    }
    true
}

fn shortcut_route(
    raw: &[Point],
    rects: &[Rect],
    block_nodes: &[usize],
    s: NodeId,
    t: NodeId,
    clearance: f64,
) -> Vec<Point> {
    let n = raw.len();
    if n <= 2 {
        return raw.to_vec();
    }
    let mut out = vec![raw[0]];
    let mut i = 0usize;
    while i + 1 < n {
        let mut j = n - 1;
        while j > i + 1 {
            if shortcut_clear(raw[i], raw[j], rects, block_nodes, s, t, clearance) {
                break;
            }
            j -= 1;
        }
        out.push(raw[j]);
        i = j;
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn grid_route(
    rects: &[Rect],
    block_nodes: &[usize],
    s: NodeId,
    t: NodeId,
    start: Point,
    end: Point,
    obstacles: &[usize],
    region: &Rect,
    clearance: f64,
) -> Option<Vec<Point>> {
    let w = region.width.max(1.0);
    let h = region.height.max(1.0);
    let area = w * h;
    let step = (area / 12000.0)
        .sqrt()
        .max(4.0)
        .max(w / 240.0)
        .max(h / 240.0);
    if !step.is_finite() || step <= 0.0 {
        return None;
    }
    let cols = ((w / step).ceil() as usize).clamp(1, 400);
    let rows = ((h / step).ceil() as usize).clamp(1, 400);
    let total = cols * rows;
    if total > 200_000 {
        return None;
    }
    let ox = region.x;
    let oy = region.y;
    let mut blocked = vec![false; total];
    for &i in block_nodes {
        let inflated = rects[i].inflate(clearance);
        let c0 = ((inflated.x - ox) / step).floor().clamp(0.0, cols as f64) as usize;
        let c1 = ((inflated.right() - ox) / step)
            .ceil()
            .clamp(0.0, cols as f64) as usize;
        let r0 = ((inflated.y - oy) / step).floor().clamp(0.0, rows as f64) as usize;
        let r1 = ((inflated.bottom() - oy) / step)
            .ceil()
            .clamp(0.0, rows as f64) as usize;
        for r in r0..r1 {
            for c in c0..c1 {
                let idx = r * cols + c;
                if blocked[idx] {
                    continue;
                }
                let cell = Rect::new(ox + c as f64 * step, oy + r as f64 * step, step, step);
                if cell.overlaps(&inflated) {
                    blocked[idx] = true;
                }
            }
        }
    }
    let start_idx = find_port_cell(
        start, rects, s, t, obstacles, clearance, cols, rows, step, ox, oy, &blocked,
    )?;
    let end_idx = find_port_cell(
        end, rects, s, t, obstacles, clearance, cols, rows, step, ox, oy, &blocked,
    )?;

    let inf = f64::INFINITY;
    let mut g = vec![inf; total];
    let mut parent = vec![u32::MAX; total];
    let mut closed = vec![false; total];
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
    let sc = start_idx % cols;
    let sr = start_idx / cols;
    let ec = end_idx % cols;
    let er = end_idx / cols;
    g[start_idx] = 0.0;
    let h0 = octile(sc, sr, ec, er, step);
    heap.push(Reverse(((h0 * 1024.0).round() as u64, start_idx)));
    let dirs: [(isize, isize, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, SQRT2),
        (1, -1, SQRT2),
        (-1, 1, SQRT2),
        (-1, -1, SQRT2),
    ];
    while let Some(Reverse((_, u))) = heap.pop() {
        if closed[u] {
            continue;
        }
        closed[u] = true;
        if u == end_idx {
            break;
        }
        let uc = u % cols;
        let ur = u / cols;
        for &(dc, dr, cost) in &dirs {
            let vc = uc as isize + dc;
            let vr = ur as isize + dr;
            if vc < 0 || vr < 0 || vc >= cols as isize || vr >= rows as isize {
                continue;
            }
            let vc = vc as usize;
            let vr = vr as usize;
            let v = vr * cols + vc;
            if blocked[v] {
                continue;
            }
            if dc != 0 && dr != 0 {
                // Do not cut through a blocked corner.
                if blocked[ur * cols + vc] || blocked[vr * cols + uc] {
                    continue;
                }
            }
            let ng = g[u] + cost * step;
            if ng + 1e-9 < g[v] {
                g[v] = ng;
                parent[v] = u as u32;
                let h = octile(vc, vr, ec, er, step);
                heap.push(Reverse((((ng + h) * 1024.0).round() as u64, v)));
            }
        }
    }
    if !g[end_idx].is_finite() {
        return None;
    }
    let mut cells: Vec<usize> = Vec::new();
    let mut cur = end_idx;
    let mut guard = 0usize;
    while cur != start_idx {
        cells.push(cur);
        let p = parent[cur];
        if p == u32::MAX {
            return None;
        }
        cur = p as usize;
        guard += 1;
        if guard > total + 2 {
            return None;
        }
    }
    cells.push(start_idx);
    cells.reverse();
    let mut raw = Vec::with_capacity(cells.len() + 2);
    raw.push(start);
    for &idx in &cells {
        let c = idx % cols;
        let r = idx / cols;
        let center = Point::new(ox + (c as f64 + 0.5) * step, oy + (r as f64 + 0.5) * step);
        if raw.last().map_or(true, |q| q.distance(center) > 1e-9) {
            raw.push(center);
        }
    }
    if raw.last().map_or(true, |q| q.distance(end) > 1e-9) {
        raw.push(end);
    }
    let smooth = shortcut_route(&raw, rects, block_nodes, s, t, clearance);
    if smooth.len() >= 2 && route_clear(&smooth, rects, obstacles) {
        return Some(smooth);
    }
    if raw.len() >= 2 && route_clear(&raw, rects, obstacles) {
        return Some(raw);
    }
    None
}

fn detour_route(
    graph: &Graph,
    rects: &[Rect],
    s: NodeId,
    t: NodeId,
    straight: &[Point],
    obstacles: &[usize],
) -> Option<Vec<Point>> {
    let start = *straight.first()?;
    let end = *straight.last()?;
    let n = rects.len();
    let pad = ROUTE_CLEARANCE * 4.0 + 24.0;
    let mut region = Rect::from_corners(start, end);
    region = region.union(&rects[s]).union(&rects[t]);
    for &o in obstacles {
        if segment_intersects_rect_interior(start, end, &rects[o], 0.0) {
            region = region.union(&rects[o]);
        }
    }
    region = region.inflate(pad);
    let block_nodes: Vec<usize> = (0..n)
        .filter(|&i| {
            if graph.is_ancestor(i, s) || graph.is_ancestor(i, t) {
                return false;
            }
            if graph.is_ancestor(s, i) || graph.is_ancestor(t, i) {
                return false;
            }
            let nd = &graph.nodes[i];
            nd.width > 1.0 && nd.height > 1.0
        })
        .collect();
    if let Some(route) = grid_route(
        rects,
        &block_nodes,
        s,
        t,
        start,
        end,
        obstacles,
        &region,
        ROUTE_CLEARANCE,
    ) {
        return Some(route);
    }
    // Full-scene fallback.
    let mut scene = region;
    for r in rects {
        scene = scene.union(r);
    }
    scene = scene.inflate(pad + 40.0);
    if scene.width > region.width + 1.0 || scene.height > region.height + 1.0 {
        if let Some(route) = grid_route(
            rects,
            &block_nodes,
            s,
            t,
            start,
            end,
            obstacles,
            &scene,
            ROUTE_CLEARANCE,
        ) {
            return Some(route);
        }
    }
    None
}

fn route_avoiding(
    graph: &Graph,
    rects: &[Rect],
    old_centers: &[Point],
    s: NodeId,
    t: NodeId,
    old_route: &[Point],
    use_bends: bool,
) -> Vec<Point> {
    let straight = clipped_straight(graph, rects, s, t);
    let obstacles = obstacle_nodes(graph, s, t);
    let straight_clear = route_clear(&straight, rects, &obstacles);
    let bend = if use_bends {
        bend_hint_route(old_centers, old_route, s, t, &straight)
    } else {
        None
    };
    if straight_clear {
        if let Some(cand) = &bend {
            if route_clear(cand, rects, &obstacles) {
                return cand.clone();
            }
        }
        return straight;
    }
    if let Some(cand) = &bend {
        if route_clear(cand, rects, &obstacles) {
            return cand.clone();
        }
    }
    if let Some(route) = detour_route(graph, rects, s, t, &straight, &obstacles) {
        if route.len() >= 2 && route_clear(&route, rects, &obstacles) {
            return route;
        }
    }
    straight
}

fn route_edges(graph: &mut Graph, cfg: &Cfg, old_centers: &[Point], old_routes: &[Vec<Point>]) {
    let n = graph.nodes.len();
    let rects: Vec<Rect> = graph.nodes.iter().map(|nd| nd.rect()).collect();
    let mut routes: Vec<Vec<Point>> = Vec::with_capacity(graph.edges.len());
    for (ei, e) in graph.edges.iter().enumerate() {
        let (s, t) = (e.source, e.target);
        if s >= n || t >= n {
            routes.push(Vec::new());
            continue;
        }
        let old = old_routes.get(ei).map(|r| r.as_slice()).unwrap_or(&[]);
        let route = if s == t {
            self_loop_route(graph, &rects, s, cfg.avoid_node_edges)
        } else if cfg.avoid_node_edges {
            route_avoiding(
                graph,
                &rects,
                old_centers,
                s,
                t,
                old,
                cfg.use_existing_bends,
            )
        } else {
            let straight = clipped_straight(graph, &rects, s, t);
            if cfg.use_existing_bends {
                bend_hint_route(old_centers, old, s, t, &straight).unwrap_or(straight)
            } else {
                straight
            }
        };
        routes.push(route);
    }
    for (ei, route) in routes.into_iter().enumerate() {
        let e = &mut graph.edges[ei];
        e.route = route;
        for label in &mut e.labels {
            label.position = None;
        }
    }
}

// ---------------------------------------------------------------------------
// Layout entry point
// ---------------------------------------------------------------------------

fn mean_point(points: &[Point], indices: &[NodeId]) -> Point {
    if indices.is_empty() {
        return Point::ZERO;
    }
    let mut x = 0.0;
    let mut y = 0.0;
    for &i in indices {
        if let Some(p) = points.get(i) {
            x += p.x;
            y += p.y;
        }
    }
    Point::new(x / indices.len() as f64, y / indices.len() as f64)
}

fn bounds_of_pos(graph: &Graph, pos: &[Point], nodes: &[NodeId]) -> Rect {
    let mut rect = Rect::default();
    let mut first = true;
    for &n in nodes {
        let node = &graph.nodes[n];
        let r = Rect::from_center(pos[n], node.width, node.height);
        if first {
            rect = r;
            first = false;
        } else {
            rect = rect.union(&r);
        }
    }
    rect
}

/// Apply the Organic layout to `graph`.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let organic = &options.organic;
    let mut cfg = build_cfg(options);
    finalize_cfg(&mut cfg, graph);
    let original: Vec<Point> = graph.nodes.iter().map(|nd| nd.center).collect();
    let old_routes: Vec<Vec<Point>> = graph.edges.iter().map(|e| e.route.clone()).collect();

    // Movable nodes: selection scope + explicit fixed nodes.
    let explicit_fixed: BTreeSet<NodeId> = options
        .fixed_nodes
        .iter()
        .copied()
        .filter(|&i| i < n)
        .collect();
    let mut movable = vec![true; n];
    if organic.selected_only {
        let selected: BTreeSet<NodeId> = options
            .selected_nodes
            .iter()
            .copied()
            .filter(|&i| i < n)
            .collect();
        if selected.is_empty() {
            return Ok(());
        }
        let mut active: BTreeSet<NodeId> = selected.clone();
        for &s in &selected {
            for nb in graph.neighbors(s) {
                active.insert(nb);
            }
        }
        for (i, m) in movable.iter_mut().enumerate() {
            *m = active.contains(&i) && !explicit_fixed.contains(&i);
        }
    } else {
        for (i, m) in movable.iter_mut().enumerate() {
            *m = !explicit_fixed.contains(&i);
        }
    }
    if !movable.iter().any(|&m| m) {
        return Ok(());
    }
    let has_anchors = movable.iter().any(|&m| !m);

    let subs = detect_substructures(graph);
    let mut type_ids: Vec<Option<usize>> = vec![None; n];
    {
        let mut map: BTreeMap<String, usize> = BTreeMap::new();
        for (i, slot) in type_ids.iter_mut().enumerate() {
            if let Some(key) = options.node_types.key_for(graph, i) {
                let next = map.len();
                let id = *map.entry(key).or_insert(next);
                *slot = Some(id);
            }
        }
    }
    let communities = if cfg.natural_clustering {
        modularity_communities(graph)
    } else {
        vec![None; n]
    };

    let comps = graph.connected_components();
    let separate = cfg.separate_components && !has_anchors && comps.len() > 1 && !cfg.from_sketch;
    let mut pos = original.clone();

    if separate {
        // Lay out every component in its own local frame, then shelf-pack the
        // component bounding boxes.
        let mut blocks: Vec<PackBlock> = Vec::with_capacity(comps.len());
        let mut rng = Rng::for_domain(options.seed, DOMAIN_INIT);
        for comp in &comps {
            init_component(
                graph,
                &cfg,
                comp,
                &subs,
                Point::ZERO,
                &movable,
                &mut rng,
                &mut pos,
            );
            run_force(
                graph,
                &cfg,
                comp,
                &movable,
                &mut pos,
                &type_ids,
                &communities,
                &subs,
                Point::ZERO,
            );
            align_flow(graph, comp, &mut pos);
            if !cfg.allow_overlaps {
                // Only separate the nodes of this component; other components
                // are still being laid out in their own frames and must not be
                // disturbed before packing.
                let mut local = vec![false; n];
                for &node in comp {
                    local[node] = true;
                }
                separate_overlaps(graph, &mut pos, &local, cfg.min_gap);
            }
            let rect = bounds_of_pos(graph, &pos, comp);
            blocks.push(PackBlock {
                width: rect.width.max(0.0),
                height: rect.height.max(0.0),
                orig_center: mean_point(&original, comp),
            });
        }
        let mut order: Vec<usize> = (0..blocks.len()).collect();
        order.sort_by(|&a, &b| {
            (blocks[b].width * blocks[b].height)
                .total_cmp(&(blocks[a].width * blocks[a].height))
                .then_with(|| blocks[b].height.total_cmp(&blocks[a].height))
                .then(a.cmp(&b))
        });
        let targets = shelf_arrange(&blocks, &order, cfg.component_spacing, 1.5);
        for (ci, comp) in comps.iter().enumerate() {
            let rect = bounds_of_pos(graph, &pos, comp);
            if ci < targets.len() {
                let delta = Point::new(targets[ci].x - rect.x, targets[ci].y - rect.y);
                if delta.x != 0.0 || delta.y != 0.0 {
                    for &node in comp {
                        pos[node] += delta;
                    }
                }
            }
        }
    } else {
        // Global simulation (single component, sketch, or pinned nodes).
        let mut rng = Rng::for_domain(options.seed, DOMAIN_INIT);
        if cfg.from_sketch {
            for comp in &comps {
                let mov: Vec<NodeId> = comp.iter().copied().filter(|&i| movable[i]).collect();
                if mov.is_empty() {
                    continue;
                }
                let first = pos[mov[0]];
                let coincident = mov.iter().all(|&i| pos[i].is_approx(first, 1e-6));
                if coincident {
                    init_component(
                        graph, &cfg, comp, &subs, first, &movable, &mut rng, &mut pos,
                    );
                }
            }
        } else {
            for comp in &comps {
                let mov: Vec<NodeId> = comp.iter().copied().filter(|&i| movable[i]).collect();
                if mov.is_empty() {
                    continue;
                }
                let center = mean_point(&original, &mov);
                init_component(
                    graph, &cfg, comp, &subs, center, &movable, &mut rng, &mut pos,
                );
            }
        }
        let all: Vec<NodeId> = (0..n).collect();
        let movable_ids: Vec<NodeId> = (0..n).filter(|&i| movable[i]).collect();
        let gravity_center = mean_point(&original, &movable_ids);
        run_force(
            graph,
            &cfg,
            &all,
            &movable,
            &mut pos,
            &type_ids,
            &communities,
            &subs,
            gravity_center,
        );
        if !cfg.from_sketch && !has_anchors {
            align_flow(graph, &all, &mut pos);
        }
        if !cfg.allow_overlaps {
            separate_overlaps(graph, &mut pos, &movable, cfg.min_gap);
        }
    }

    // A final overlap-removal pass also covers cross-component pairs when the
    // component spacing is smaller than the configured node distance.
    if !cfg.allow_overlaps && separate {
        separate_overlaps(graph, &mut pos, &movable, cfg.min_gap);
    }

    for (i, node) in graph.nodes.iter_mut().enumerate() {
        node.center = pos[i];
    }
    route_edges(graph, &cfg, &original, &old_routes);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::Node;

    fn graph_with(n: usize, edges: &[(usize, usize)]) -> Graph {
        let mut g = Graph::new();
        for i in 0..n {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for &(a, b) in edges {
            g.add_edge(a, b);
        }
        g
    }

    #[test]
    fn detects_pure_shapes_and_cycles() {
        let cycle = graph_with(5, &[(0, 1), (1, 2), (2, 3), (3, 4), (4, 0)]);
        let s = detect_substructures(&cycle);
        assert_eq!(s.pure_cycles.get(&0), Some(&vec![0, 1, 2, 3, 4]));
        assert_eq!(s.cycles.len(), 1);
        assert!(s.chains.len() == 5);
        assert!(s.tree_components.is_empty(), "a cycle is not a tree");

        let path = graph_with(4, &[(0, 1), (1, 2), (2, 3)]);
        let s = detect_substructures(&path);
        assert_eq!(s.pure_paths.get(&0), Some(&vec![0, 1, 2, 3]));
        assert!(s.tree_components.contains(&0));
        assert!(s.stars.is_empty());

        let star = graph_with(4, &[(0, 1), (0, 2), (0, 3)]);
        let s = detect_substructures(&star);
        assert_eq!(s.pure_stars.get(&0), Some(&(0usize, vec![1usize, 2, 3])));
        assert!(s.tree_components.contains(&0));

        let tree = graph_with(5, &[(0, 1), (0, 2), (1, 3), (1, 4)]);
        let s = detect_substructures(&tree);
        assert!(s.tree_components.contains(&0));
        assert!(s.pure_paths.is_empty() && s.pure_stars.is_empty());
        assert_eq!(s.chains.len(), 1, "only node 0 has degree two");
        assert_eq!(s.chains[0].1, 0);

        // Two parallel edges form a 2-cycle.
        let parallel = graph_with(2, &[(0, 1), (0, 1)]);
        let s = detect_substructures(&parallel);
        assert_eq!(s.pure_cycles.get(&0), Some(&vec![0, 1]));
        assert!(
            !s.tree_components.contains(&0),
            "parallel edges are not a tree"
        );
    }

    #[test]
    fn overlap_separation_honours_fixed_nodes() {
        let mut g = graph_with(3, &[]);
        g.nodes[0].width = 80.0;
        g.nodes[0].height = 40.0;
        g.nodes[1].width = 80.0;
        g.nodes[1].height = 40.0;
        g.nodes[2].width = 80.0;
        g.nodes[2].height = 40.0;
        let mut pos = vec![
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(100.0, 0.0),
        ];
        let movable = [true, false, true];
        separate_overlaps(&g, &mut pos, &movable, 20.0);
        assert_eq!(pos[1], Point::new(10.0, 0.0), "fixed node moved");
        let gap = |a: usize, b: usize| -> f64 {
            let ra = Rect::from_center(pos[a], g.nodes[a].width, g.nodes[a].height);
            let rb = Rect::from_center(pos[b], g.nodes[b].width, g.nodes[b].height);
            ra.gap_to(&rb)
        };
        assert!(gap(0, 1) >= 20.0 - 1e-6);
        assert!(gap(1, 2) >= 20.0 - 1e-6);
        assert!(gap(0, 2) >= 20.0 - 1e-6);
    }

    #[test]
    fn flow_alignment_rotates_chain_downwards() {
        let g = graph_with(4, &[(0, 1), (1, 2), (2, 3)]);
        let mut pos = vec![
            Point::new(0.0, 0.0),
            Point::new(100.0, 0.0),
            Point::new(200.0, 0.0),
            Point::new(300.0, 0.0),
        ];
        assert!(align_flow(&g, &[0, 1, 2, 3], &mut pos));
        let d = pos[3] - pos[0];
        assert!(
            d.y > 0.0 && d.x.abs() < 1e-6,
            "chain should point down: {d:?}"
        );
        // Undirected edges have no flow and must not be rotated.
        let mut undirected = graph_with(2, &[(0, 1)]);
        undirected.edges[0].directed = false;
        let mut p = vec![Point::new(0.0, 0.0), Point::new(50.0, 0.0)];
        assert!(!align_flow(&undirected, &[0, 1], &mut p));
        assert_eq!(p[1], Point::new(50.0, 0.0));
    }

    #[test]
    fn quality_scales_default_iterations_but_explicit_overrides() {
        let mut o = OrganicOptions::default();
        assert_eq!(effective_iterations(&o), effective_iterations(&o));
        let base = effective_iterations(&o);
        o.quality = 0.0;
        let low = effective_iterations(&o);
        o.quality = 1.0;
        let high = effective_iterations(&o);
        assert!(
            low < base && base < high,
            "quality should scale default iterations"
        );
        o.iterations = 7;
        assert_eq!(
            effective_iterations(&o),
            7,
            "explicit iterations override quality"
        );
    }
}
