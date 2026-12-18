//! Orthogonal layout family: Classic, Directed and Compact.
//!
//! All three layouts are implemented in canonical top-to-bottom coordinates
//! (`apply_layout` applies the requested orientation transform before calling
//! in and maps the result back afterwards).
//!
//! * **Classic** — connectedness-aware layered orthogonal placement.  Each
//!   weakly connected component is analysed and, when `use_substructures` is
//!   on, a simple cycle component is arranged as a rectangular ring, a simple
//!   path as a straight chain, and a tree with layered tree placement.  All
//!   other components use a BFS layered placement with barycenter crossing
//!   reduction and an isotonic (pool-adjacent-violators) x-coordinate
//!   assignment that also straightens degree-two chains and aligns degree-one
//!   nodes.  Components are packed as blocks into rows.
//! * **Directed** — direction-driven layered orthogonal placement.  Directed
//!   edges are ranked with a greedy feedback-arc-set ordering (Eades–Lin–Smyth)
//!   followed by longest-path layering; feedback edges are routed around the
//!   layers.  Undirected components fall back to BFS layering and `directed_only`
//!   controls whether undirected edges participate in ranking.  Paths, cycles
//!   and trees are handled with the same substructure helpers as Classic.
//! * **Compact** — nodes are packed tightly in rows (`Rows` or a first-fit
//!   decreasing-height `PackedCompactRectangle` shelf packing) according to the
//!   requested aspect ratio, then all edges are routed by a cost-based
//!   orthogonal grid router.  High-quality mode is A* over the compressed
//!   orthogonal grid; the fast mode tries a small set of pattern routes (L, Z,
//!   outer detours) before falling back to A*.
//!
//! Routing (shared by all three layouts)
//! --------------------------------------
//! Ports are chosen on the border side that faces the other endpoint (using the
//! layer/row assignment for the main direction), uniformly distributed when
//! `uniform_port_assignment` is on.  Every edge gets a short perpendicular
//! *stub* of at least `min_first_segment_length` / `min_last_segment_length`
//! and an orthogonal path through a sparse coordinate-compressed routing grid.
//! Node interiors (shrunk by a safety margin) are hard obstacles, so a route
//! never passes through an unrelated node; source and target node interiors are
//! blocked as well, so a route only touches them at its border endpoint.
//! Bend, node-overlap, edge-crossing, congestion (overlap) and
//! space/center-driven costs steer the search.  Self-loops get a small
//! rectangular loop outside their node.  Parallel edges receive distinct ports
//! and congestion costs keep their routes distinct.
//!
//! Determinism: all iteration orders are index/coordinate based; the seed is
//! accepted but no random decisions are needed.  `maximal_duration` is ignored
//! (iteration caps are used instead) so output is reproducible.

use crate::errors::{LayoutError, LayoutResult};
use crate::geometry::{segment_intersects_rect_interior, segments_intersect, Point, Rect};
use crate::graph::{EdgeId, Graph, NodeId};
use crate::options::{CompactPlacement, LayoutOptions, OrthogonalLayoutStyle, SubstructureStyle};
use std::cmp::Ordering;
use std::collections::{BTreeSet, BinaryHeap, VecDeque};

const INF: f64 = f64::INFINITY;

/// The three orthogonal layout variants.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Classic,
    Uml,
    Compact,
}

// ---------------------------------------------------------------------------
// Public entry points
// ---------------------------------------------------------------------------

/// Apply the Orthogonal Classic layout.
pub fn layout_classic(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    run(graph, options, Mode::Classic)
}

/// Apply the Orthogonal Directed layout.
pub fn layout_uml(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    run(graph, options, Mode::Uml)
}

/// Apply the Orthogonal Compact layout.
pub fn layout_compact(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    run(graph, options, Mode::Compact)
}

fn run(graph: &mut Graph, options: &LayoutOptions, mode: Mode) -> LayoutResult<()> {
    if graph.nodes.is_empty() {
        // Nothing to do; clear stale routes on edges is unnecessary (there
        // cannot be valid edges without nodes), but validate defensively.
        for e in &mut graph.edges {
            e.route.clear();
        }
        return Ok(());
    }
    for e in &graph.edges {
        if e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            return Err(LayoutError::invalid_input(format!(
                "edge '{}' has an out-of-range endpoint",
                e.id
            )));
        }
    }
    let cfg = Cfg::new(options);
    if mode == Mode::Classic {
        apply_style_sizing(graph, &options.orthogonal, &cfg);
    }
    let placement = match mode {
        Mode::Classic => place_classic(graph, &cfg, options),
        Mode::Uml => place_uml(graph, &cfg, options),
        Mode::Compact => place_compact(graph, &cfg),
    };
    route_all(graph, &cfg, mode, &placement);
    translate_to_margin(graph, cfg.margin, cfg.grid, cfg.gs);
    Ok(())
}

fn finite_nonneg(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value >= 0.0 {
        value
    } else {
        fallback
    }
}

fn finite_pos(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        fallback
    }
}

// ---------------------------------------------------------------------------
// Configuration derived from LayoutOptions
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Cfg {
    grid: bool,
    gs: f64,
    align_degree_one: bool,
    uniform_ports: bool,
    min_first: f64,
    min_last: f64,
    min_seg: f64,
    from_sketch: bool,
    use_substructures: bool,
    tree_style: SubstructureStyle,
    chain_style: SubstructureStyle,
    cycle_style: SubstructureStyle,
    min_tree_size: usize,
    min_chain_size: usize,
    min_cycle_size: usize,
    compact_placement: CompactPlacement,
    aspect: f64,
    high_quality: bool,
    bend_cost: f64,
    node_overlap_cost: f64,
    edge_crossing_cost: f64,
    space_ratio: f64,
    directed_only: bool,
    auto_grouping: bool,
    uniform_box_size: f64,
    component_spacing: f64,
    margin: f64,
    // Derived spacing values.
    h_gap: f64,
    v_gap: f64,
    compact_gap: f64,
    clearance: f64,
}

impl Cfg {
    fn new(options: &LayoutOptions) -> Self {
        let o = &options.orthogonal;
        let min_first = finite_nonneg(o.min_first_segment_length, 15.0);
        let min_last = finite_nonneg(o.min_last_segment_length, 15.0);
        let min_seg = finite_nonneg(o.min_segment_length, 20.0);
        let node_distance = finite_nonneg(options.node_distance, 30.0);
        let layer_distance = finite_nonneg(options.layer_distance, 50.0);
        let component_spacing = finite_nonneg(options.component_spacing, 40.0);
        let margin = finite_nonneg(options.margin, 20.0);
        let edge_distance = finite_nonneg(options.edge_distance, 15.0);

        // Generous spacing for Classic / Directed: enough room for the first/last
        // segments, an edge lane and a little breathing room.
        let base = (min_first + min_last + 8.0)
            .max(2.0 * min_seg + 8.0)
            .max(36.0);
        let h_gap = node_distance.max(base) + 16.0;
        let v_gap = layer_distance.max(base) + 16.0;
        // Compact packing stays tight but still leaves room for both stubs.
        let compact_gap = (min_first + min_last).max(min_seg).max(16.0);
        let clearance = (edge_distance * 0.5).clamp(2.0, 8.0);

        let gs_raw = if o.grid {
            finite_pos(o.grid_spacing, 20.0)
        } else {
            20.0
        };
        let gs = gs_raw.clamp(2.0, 500.0);
        let aspect_raw = finite_pos(o.aspect_ratio, 1.5).clamp(0.25, 4.0);

        Self {
            grid: o.grid,
            gs,
            align_degree_one: o.align_degree_one_nodes,
            uniform_ports: o.uniform_port_assignment,
            min_first,
            min_last,
            min_seg,
            from_sketch: o.from_sketch,
            use_substructures: o.use_substructures,
            tree_style: o.tree_style,
            chain_style: o.chain_style,
            cycle_style: o.cycle_style,
            min_tree_size: o.min_tree_size,
            min_chain_size: o.min_chain_size,
            min_cycle_size: o.min_cycle_size,
            compact_placement: o.compact_placement,
            aspect: aspect_raw,
            high_quality: o.path_finding_high_quality,
            bend_cost: finite_nonneg(o.bend_cost, 1.0),
            node_overlap_cost: finite_nonneg(o.node_overlap_cost, 100.0),
            edge_crossing_cost: finite_nonneg(o.edge_crossing_cost, 3.0),
            space_ratio: if o.space_driven_ratio.is_finite() {
                o.space_driven_ratio.clamp(0.0, 1.0)
            } else {
                0.5
            },
            directed_only: o.directed_only,
            auto_grouping: o.automatic_edge_grouping,
            uniform_box_size: finite_pos(o.uniform_box_size, 40.0),
            component_spacing,
            margin,
            h_gap,
            v_gap,
            compact_gap,
            clearance,
        }
    }
}

// ---------------------------------------------------------------------------
// Classic node-size presets (OrthogonalLayoutStyle)
// ---------------------------------------------------------------------------

fn apply_style_sizing(graph: &mut Graph, o: &crate::options::OrthogonalOptions, cfg: &Cfg) {
    let ids: Vec<NodeId> = (0..graph.nodes.len())
        .filter(|&i| !graph.nodes[i].group)
        .collect();
    if ids.is_empty() {
        return;
    }
    let max_w = ids
        .iter()
        .map(|&i| graph.nodes[i].width)
        .fold(0.0_f64, f64::max);
    let max_h = ids
        .iter()
        .map(|&i| graph.nodes[i].height)
        .fold(0.0_f64, f64::max);
    let max_deg = ids
        .iter()
        .map(|&i| graph.neighbors(i).len())
        .max()
        .unwrap_or(0);
    let ubs = cfg.uniform_box_size;
    match o.style {
        OrthogonalLayoutStyle::Normal => {}
        OrthogonalLayoutStyle::UniformNodes => {
            let w = max_w.max(ubs);
            let h = max_h.max(ubs);
            for &i in &ids {
                graph.nodes[i].width = w;
                graph.nodes[i].height = h;
            }
        }
        OrthogonalLayoutStyle::BoxNodes => {
            for &i in &ids {
                let deg = graph.neighbors(i).len() as f64;
                let w = graph.nodes[i].width.max(ubs + 14.0 * deg).min(320.0);
                let h = graph.nodes[i].height.max(12.0 + 10.0 * deg).min(320.0);
                graph.nodes[i].width = w;
                graph.nodes[i].height = h;
            }
        }
        OrthogonalLayoutStyle::Mixed => {
            let w = max_w.max(ubs + 14.0 * max_deg as f64).min(320.0);
            let h = max_h.max(12.0 + 10.0 * max_deg as f64).min(320.0);
            for &i in &ids {
                graph.nodes[i].width = w;
                graph.nodes[i].height = h;
            }
        }
        OrthogonalLayoutStyle::FixedBoxNodes | OrthogonalLayoutStyle::FixedMixed => {}
    }
}

// ---------------------------------------------------------------------------
// Placement result types
// ---------------------------------------------------------------------------

struct Placement {
    /// Layer / row index per node; used for choosing border sides.
    layer_of: Vec<usize>,
}

#[derive(Clone)]
struct Block {
    /// Nodes in this block (any deterministic order).
    nodes: Vec<NodeId>,
    /// Local center positions matching `nodes`.
    pos: Vec<Point>,
    /// Layer index matching `nodes`.
    layers: Vec<usize>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LayeredKind {
    Classic,
    Uml,
}

// ---------------------------------------------------------------------------
// Component analysis and substructure helpers
// ---------------------------------------------------------------------------

struct CompInfo {
    n: usize,
    is_tree: bool,
    is_path: bool,
    is_cycle: bool,
}

fn analyse_component(graph: &Graph, comp: &[NodeId], adj: &[Vec<NodeId>]) -> CompInfo {
    let nn = graph.nodes.len();
    let mut in_comp = vec![false; nn];
    for &v in comp {
        in_comp[v] = true;
    }
    let mut pairs: BTreeSet<(NodeId, NodeId)> = BTreeSet::new();
    let mut edge_count = 0usize;
    let mut self_loop = false;
    for e in &graph.edges {
        if in_comp[e.source] && in_comp[e.target] {
            if e.source == e.target {
                self_loop = true;
            } else {
                edge_count += 1;
                pairs.insert((e.source.min(e.target), e.source.max(e.target)));
            }
        }
    }
    let simple = !self_loop && pairs.len() == edge_count;
    let n = comp.len();
    let all_deg_le_2 = comp.iter().all(|&v| adj[v].len() <= 2);
    let all_deg_eq_2 = comp.iter().all(|&v| adj[v].len() == 2);
    let is_tree = simple && edge_count + 1 == n;
    let is_path = is_tree
        && n >= 2
        && all_deg_le_2
        && comp.iter().filter(|&&v| adj[v].len() == 1).count() == 2;
    let is_cycle = simple && n >= 3 && edge_count == n && all_deg_eq_2;
    CompInfo {
        n,
        is_tree,
        is_path,
        is_cycle,
    }
}

fn choose_root(comp: &[NodeId], adj: &[Vec<NodeId>]) -> NodeId {
    let mut best = comp[0];
    let mut best_deg = adj[best].len();
    for &v in &comp[1..] {
        let d = adj[v].len();
        if d > best_deg {
            best = v;
            best_deg = d;
        }
    }
    best
}

/// BFS distance layering from a highest-degree root (ties: smallest index).
fn bfs_ranks(comp: &[NodeId], adj: &[Vec<NodeId>], nn: usize) -> (Vec<usize>, usize) {
    let root = choose_root(comp, adj);
    let mut dist = vec![usize::MAX; nn];
    let mut q = VecDeque::new();
    dist[root] = 0;
    q.push_back(root);
    let mut maxd = 0usize;
    while let Some(v) = q.pop_front() {
        for &u in &adj[v] {
            if dist[u] == usize::MAX {
                dist[u] = dist[v] + 1;
                maxd = maxd.max(dist[u]);
                q.push_back(u);
            }
        }
    }
    for &v in comp {
        if dist[v] == usize::MAX {
            dist[v] = 0;
        }
    }
    (dist, maxd + 1)
}

/// Eades–Lin–Smyth greedy feedback-arc-set ordering followed by longest-path
/// layering.  Returns the rank of every node.
fn directed_ranks(comp: &[NodeId], active: &[(NodeId, NodeId)], nn: usize) -> Vec<usize> {
    let mut out_adj: Vec<BTreeSet<NodeId>> = vec![BTreeSet::new(); nn];
    let mut in_adj: Vec<BTreeSet<NodeId>> = vec![BTreeSet::new(); nn];
    for &(u, v) in active {
        if u != v {
            out_adj[u].insert(v);
            in_adj[v].insert(u);
        }
    }
    let mut indeg: Vec<usize> = (0..nn).map(|i| in_adj[i].len()).collect();
    let mut outdeg: Vec<usize> = (0..nn).map(|i| out_adj[i].len()).collect();
    let mut remaining: BTreeSet<NodeId> = comp.iter().copied().collect();
    let mut s1: Vec<NodeId> = Vec::new();
    let mut s2: Vec<NodeId> = Vec::new();
    while !remaining.is_empty() {
        let chosen;
        if let Some(&v) = remaining.iter().find(|&&v| indeg[v] == 0) {
            chosen = v;
            s1.push(v);
        } else if let Some(&v) = remaining.iter().find(|&&v| outdeg[v] == 0) {
            chosen = v;
            s2.push(v);
        } else {
            let mut best = *remaining.iter().next().unwrap();
            let mut best_score = isize::MIN;
            for &v in &remaining {
                let score = outdeg[v] as isize - indeg[v] as isize;
                if score > best_score {
                    best_score = score;
                    best = v;
                }
            }
            chosen = best;
            s1.push(chosen);
        }
        remaining.remove(&chosen);
        for &u in &out_adj[chosen] {
            if remaining.contains(&u) {
                indeg[u] = indeg[u].saturating_sub(1);
            }
        }
        for &w in &in_adj[chosen] {
            if remaining.contains(&w) {
                outdeg[w] = outdeg[w].saturating_sub(1);
            }
        }
    }
    let mut order = s1;
    order.extend(s2.iter().rev().copied());
    let mut opos = vec![usize::MAX; nn];
    for (i, &v) in order.iter().enumerate() {
        opos[v] = i;
    }
    let mut rank = vec![0usize; nn];
    for &v in &order {
        for &w in &out_adj[v] {
            if opos[w] > opos[v] {
                let cand = rank[v] + 1;
                if cand > rank[w] {
                    rank[w] = cand;
                }
            }
        }
    }
    rank
}

/// Find maximal degree-two chains (internal chain nodes only) between branching
/// or leaf nodes.  Returns chain id per node (global index) plus the chain
/// node lists.
fn detect_chains(
    comp: &[NodeId],
    adj: &[Vec<NodeId>],
    cfg: &Cfg,
    nn: usize,
) -> (Vec<Option<usize>>, Vec<Vec<NodeId>>) {
    let mut chain_id: Vec<Option<usize>> = vec![None; nn];
    let mut chains: Vec<Vec<NodeId>> = Vec::new();
    if !cfg.use_substructures
        || cfg.chain_style == SubstructureStyle::None
        || cfg.min_chain_size < 2
    {
        return (chain_id, chains);
    }
    let mut visited: BTreeSet<(NodeId, NodeId)> = BTreeSet::new();
    for &start in comp {
        if adj[start].len() == 2 {
            continue;
        }
        for &nbr in &adj[start] {
            if adj[nbr].len() != 2 {
                continue;
            }
            let e = (start.min(nbr), start.max(nbr));
            if !visited.insert(e) {
                continue;
            }
            let mut ch: Vec<NodeId> = Vec::new();
            let mut prev = start;
            let mut cur = nbr;
            let mut closes = false;
            loop {
                ch.push(cur);
                let next = if adj[cur][0] == prev {
                    adj[cur][1]
                } else {
                    adj[cur][0]
                };
                let en = (cur.min(next), cur.max(next));
                visited.insert(en);
                if next == start {
                    closes = true;
                    break;
                }
                prev = cur;
                cur = next;
                if adj[cur].len() != 2 {
                    break;
                }
                if ch.len() > comp.len() {
                    break;
                }
            }
            if !closes && ch.len() >= cfg.min_chain_size {
                let ci = chains.len();
                for &v in &ch {
                    chain_id[v] = Some(ci);
                }
                chains.push(ch);
            }
        }
    }
    (chain_id, chains)
}

/// Pool-adjacent-violators: place ordered items at centres closest (L2) to
/// `targets` while preserving `targets` order and minimum separations derived
/// from node widths and `gap`.
fn pava_positions(targets: &[f64], widths: &[f64], gap: f64) -> Vec<f64> {
    let k = targets.len();
    if k == 0 {
        return Vec::new();
    }
    if k == 1 {
        return vec![targets[0]];
    }
    let mut offset = vec![0.0; k];
    for i in 1..k {
        offset[i] = offset[i - 1] + (widths[i - 1] + widths[i]) * 0.5 + gap;
    }
    // blocks: (sum of (target - offset), count, start index)
    let mut stack: Vec<(f64, usize, usize)> = Vec::new();
    for i in 0..k {
        let y = targets[i] - offset[i];
        stack.push((y, 1, i));
        while stack.len() >= 2 {
            let b = stack[stack.len() - 1];
            let a = stack[stack.len() - 2];
            if a.0 / a.1 as f64 > b.0 / b.1 as f64 {
                stack.pop();
                stack.pop();
                stack.push((a.0 + b.0, a.1 + b.1, a.2));
            } else {
                break;
            }
        }
    }
    let mut out = vec![0.0; k];
    for (sum, count, start) in stack {
        let mean = sum / count as f64;
        for i in start..start + count {
            out[i] = mean + offset[i];
        }
    }
    out
}

/// Centres for a sequence of columns/rows with maximum item sizes `sizes`.
fn axis_centers(sizes: &[f64], gap: f64, grid: bool, gs: f64) -> Vec<f64> {
    let mut out = vec![0.0; sizes.len()];
    let mut cursor = 0.0f64;
    for i in 0..sizes.len() {
        let s = sizes[i].max(1.0);
        let center = if grid {
            let min_c = cursor + s * 0.5;
            let mut c = (min_c / gs).round() * gs;
            if c < min_c - 1e-9 {
                c = (min_c / gs).ceil() * gs;
            }
            c
        } else {
            cursor + s * 0.5
        };
        out[i] = center;
        cursor = center + s * 0.5 + gap;
    }
    out
}

fn block_bounds(graph: &Graph, b: &Block) -> (f64, f64, f64, f64) {
    let mut minx = INF;
    let mut miny = INF;
    let mut maxx = -INF;
    let mut maxy = -INF;
    for (k, &v) in b.nodes.iter().enumerate() {
        let p = b.pos[k];
        let w = graph.nodes[v].width;
        let h = graph.nodes[v].height;
        minx = minx.min(p.x - w * 0.5);
        maxx = maxx.max(p.x + w * 0.5);
        miny = miny.min(p.y - h * 0.5);
        maxy = maxy.max(p.y + h * 0.5);
    }
    (minx, miny, maxx, maxy)
}

// ---------------------------------------------------------------------------
// Classic placement
// ---------------------------------------------------------------------------

fn place_classic(graph: &mut Graph, cfg: &Cfg, options: &LayoutOptions) -> Placement {
    match options.orthogonal.style {
        OrthogonalLayoutStyle::BoxNodes | OrthogonalLayoutStyle::FixedBoxNodes => {
            place_box_shelves(graph, cfg)
        }
        OrthogonalLayoutStyle::Mixed | OrthogonalLayoutStyle::FixedMixed => {
            place_uniform_cells(graph, cfg)
        }
        _ => place_classic_layered(graph, cfg),
    }
}

fn place_classic_layered(graph: &mut Graph, cfg: &Cfg) -> Placement {
    let adj = graph.undirected_adjacency();
    let comps = graph.connected_components();
    let sketch: Vec<Point> = graph.nodes.iter().map(|n| n.center).collect();
    let mut blocks: Vec<Block> = Vec::new();
    for comp in &comps {
        blocks.push(place_classic_component(graph, comp, &adj, cfg, &sketch));
    }
    combine_blocks(graph, blocks, cfg)
}

fn place_classic_component(
    graph: &Graph,
    comp: &[NodeId],
    adj: &[Vec<NodeId>],
    cfg: &Cfg,
    sketch: &[Point],
) -> Block {
    let info = analyse_component(graph, comp, adj);
    if cfg.use_substructures && !cfg.from_sketch {
        if info.is_cycle
            && cfg.cycle_style != SubstructureStyle::None
            && info.n >= cfg.min_cycle_size
        {
            return place_cycle_ring(graph, comp, adj, cfg);
        }
        if info.is_path
            && cfg.chain_style != SubstructureStyle::None
            && info.n >= cfg.min_chain_size
        {
            let order = path_order(graph, comp, adj, false, cfg);
            return place_path_chain(graph, &order, cfg);
        }
        if info.is_tree && cfg.tree_style != SubstructureStyle::None && info.n >= cfg.min_tree_size
        {
            let scale = match cfg.tree_style {
                SubstructureStyle::Compact => 0.8,
                _ => 1.0,
            };
            return place_layered_block(graph, comp, adj, cfg, LayeredKind::Classic, sketch, scale);
        }
    }
    place_layered_block(graph, comp, adj, cfg, LayeredKind::Classic, sketch, 1.0)
}

fn combine_blocks(graph: &mut Graph, blocks: Vec<Block>, cfg: &Cfg) -> Placement {
    let nn = graph.nodes.len();
    let mut layer_of = vec![0usize; nn];
    if blocks.is_empty() {
        return Placement { layer_of };
    }
    let gap = if cfg.component_spacing > 0.0 {
        cfg.component_spacing.max(16.0)
    } else {
        40.0
    };
    let mut widths: Vec<f64> = Vec::with_capacity(blocks.len());
    let mut heights: Vec<f64> = Vec::with_capacity(blocks.len());
    for b in &blocks {
        let (x0, y0, x1, y1) = block_bounds(graph, b);
        widths.push((x1 - x0).max(1.0));
        heights.push((y1 - y0).max(1.0));
    }
    let total_area: f64 = widths
        .iter()
        .zip(heights.iter())
        .map(|(&w, &h)| (w + gap) * (h + gap))
        .sum();
    let max_w = widths.iter().copied().fold(0.0_f64, f64::max);
    let target_w = (total_area * 1.6).sqrt().max(max_w).max(1.0);
    let mut order: Vec<usize> = (0..blocks.len()).collect();
    order.sort_by(|&a, &b| heights[b].total_cmp(&heights[a]).then_with(|| a.cmp(&b)));
    let mut x_cursor = 0.0f64;
    let mut y_cursor = 0.0f64;
    let mut row_h = 0.0f64;
    for bi in order {
        let w = widths[bi];
        let h = heights[bi];
        if x_cursor > 0.0 && x_cursor + w > target_w + 1e-9 {
            x_cursor = 0.0;
            y_cursor += row_h + gap;
            row_h = 0.0;
        }
        let b = &blocks[bi];
        let (minx, miny, _, _) = block_bounds(graph, b);
        // Local block centres are grid multiples when `grid` is on.  Align the
        // block offset to the grid as well so that the packed result keeps all
        // node centres on grid points.
        let mut delta_x = x_cursor - minx;
        let mut delta_y = y_cursor - miny;
        if cfg.grid {
            delta_x = (delta_x / cfg.gs).ceil() * cfg.gs;
            delta_y = (delta_y / cfg.gs).ceil() * cfg.gs;
        }
        for (k, &v) in b.nodes.iter().enumerate() {
            let p = b.pos[k];
            graph.nodes[v].center = Point::new(p.x + delta_x, p.y + delta_y);
            layer_of[v] = b.layers[k];
        }
        x_cursor = delta_x + w + gap;
        row_h = row_h.max(delta_y - y_cursor + h);
    }
    Placement { layer_of }
}

// ---------------------------------------------------------------------------
// Compact placement
// ---------------------------------------------------------------------------

fn bfs_pack_order(graph: &Graph, adj: &[Vec<NodeId>]) -> Vec<NodeId> {
    let nn = graph.nodes.len();
    let mut out = Vec::with_capacity(nn);
    let mut seen = vec![false; nn];
    for comp in graph.connected_components() {
        if seen[comp[0]] {
            continue;
        }
        let root = choose_root(&comp, adj);
        seen[root] = true;
        let mut q = VecDeque::new();
        q.push_back(root);
        while let Some(v) = q.pop_front() {
            out.push(v);
            for &u in &adj[v] {
                if !seen[u] {
                    seen[u] = true;
                    q.push_back(u);
                }
            }
        }
    }
    out
}

fn place_compact(graph: &mut Graph, cfg: &Cfg) -> Placement {
    let nn = graph.nodes.len();
    if nn == 0 {
        return Placement {
            layer_of: Vec::new(),
        };
    }
    let adj = graph.undirected_adjacency();
    let order: Vec<NodeId> = if cfg.from_sketch {
        let mut o: Vec<NodeId> = (0..nn).collect();
        o.sort_by(|&a, &b| {
            graph.nodes[a]
                .center
                .y
                .total_cmp(&graph.nodes[b].center.y)
                .then(graph.nodes[a].center.x.total_cmp(&graph.nodes[b].center.x))
                .then(a.cmp(&b))
        });
        o
    } else {
        bfs_pack_order(graph, &adj)
    };
    let gap = cfg.compact_gap;
    let rows = match cfg.compact_placement {
        CompactPlacement::Rows => pack_simple_rows(graph, &order, gap, cfg.aspect),
        CompactPlacement::PackedCompactRectangle => {
            pack_packed_rows(graph, &order, gap, cfg.aspect)
        }
    };
    let (pos, layer) = realize_rows(graph, &rows, gap, cfg.grid, cfg.gs);
    for v in 0..nn {
        graph.nodes[v].center = pos[v];
    }
    Placement { layer_of: layer }
}

fn pack_simple_rows(graph: &Graph, order: &[NodeId], gap: f64, aspect: f64) -> Vec<Vec<NodeId>> {
    let area: f64 = order
        .iter()
        .map(|&v| (graph.nodes[v].width + gap) * (graph.nodes[v].height + gap))
        .sum();
    let max_w = order
        .iter()
        .map(|&v| graph.nodes[v].width)
        .fold(0.0_f64, f64::max);
    let target_w = (area * aspect).sqrt().max(max_w).max(1.0);
    let mut rows: Vec<Vec<NodeId>> = Vec::new();
    let mut cur: Vec<NodeId> = Vec::new();
    let mut cur_w = 0.0f64;
    for &v in order {
        let w = graph.nodes[v].width;
        if !cur.is_empty() && cur_w + gap + w > target_w + 1e-9 {
            rows.push(std::mem::take(&mut cur));
            cur_w = 0.0;
        }
        if !cur.is_empty() {
            cur_w += gap;
        }
        cur_w += w;
        cur.push(v);
    }
    if !cur.is_empty() {
        rows.push(cur);
    }
    rows
}

/// First-fit decreasing-height shelf packing for a candidate target width.
fn ffdh_rows(graph: &Graph, order: &[NodeId], gap: f64, target_w: f64) -> Vec<Vec<NodeId>> {
    let mut sorted = order.to_vec();
    sorted.sort_by(|&a, &b| {
        graph.nodes[b]
            .height
            .total_cmp(&graph.nodes[a].height)
            .then(graph.nodes[b].width.total_cmp(&graph.nodes[a].width))
            .then(a.cmp(&b))
    });
    let mut rows: Vec<(f64, Vec<NodeId>)> = Vec::new();
    for v in sorted {
        let w = graph.nodes[v].width;
        let mut placed = false;
        for row in rows.iter_mut() {
            if row.0 + gap + w <= target_w + 1e-9 {
                row.0 += gap + w;
                row.1.push(v);
                placed = true;
                break;
            }
        }
        if !placed {
            rows.push((w, vec![v]));
        }
    }
    rows.into_iter().map(|x| x.1).collect()
}

fn pack_packed_rows(graph: &Graph, order: &[NodeId], gap: f64, aspect: f64) -> Vec<Vec<NodeId>> {
    let area: f64 = order
        .iter()
        .map(|&v| (graph.nodes[v].width + gap) * (graph.nodes[v].height + gap))
        .sum();
    let max_w = order
        .iter()
        .map(|&v| graph.nodes[v].width)
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let w0 = (area * aspect).sqrt().max(max_w);
    let mults = [0.55_f64, 0.7, 0.85, 1.0, 1.15, 1.3, 1.5, 1.8, 2.2];
    let mut best: Option<(f64, Vec<Vec<NodeId>>)> = None;
    for m in mults {
        let tw = (w0 * m).max(max_w);
        let rows = ffdh_rows(graph, order, gap, tw);
        if rows.is_empty() {
            continue;
        }
        let actual_w = rows
            .iter()
            .map(|r| {
                r.iter().map(|&v| graph.nodes[v].width).sum::<f64>()
                    + gap * (r.len() as f64 - 1.0).max(0.0)
            })
            .fold(0.0_f64, f64::max);
        let actual_h: f64 = rows
            .iter()
            .map(|r| {
                r.iter()
                    .map(|&v| graph.nodes[v].height)
                    .fold(0.0_f64, f64::max)
            })
            .sum::<f64>()
            + gap * (rows.len() as f64 - 1.0).max(0.0);
        let actual_aspect = actual_w / actual_h.max(1e-9);
        let dev = (actual_aspect / aspect).ln().abs();
        let score = actual_w * actual_h * (1.0 + 0.25 * dev);
        if best.as_ref().is_none_or(|(s, _)| score < *s - 1e-9) {
            best = Some((score, rows));
        }
    }
    best.map(|x| x.1).unwrap_or_default()
}

/// Realise rows (top to bottom) with optional grid snapping of node centres.
fn realize_rows(
    graph: &Graph,
    rows: &[Vec<NodeId>],
    gap: f64,
    grid: bool,
    gs: f64,
) -> (Vec<Point>, Vec<usize>) {
    let nn = graph.nodes.len();
    let mut pos = vec![Point::ZERO; nn];
    let mut layer = vec![0usize; nn];
    let mut cursor_y = 0.0f64;
    for (ri, row) in rows.iter().enumerate() {
        if row.is_empty() {
            continue;
        }
        let row_h = row
            .iter()
            .map(|&v| graph.nodes[v].height)
            .fold(0.0_f64, f64::max);
        let yc = if grid {
            let min_c = cursor_y + row_h * 0.5;
            let mut c = (min_c / gs).round() * gs;
            if c < min_c - 1e-9 {
                c = (min_c / gs).ceil() * gs;
            }
            c
        } else {
            cursor_y + row_h * 0.5
        };
        let mut cursor_x = 0.0f64;
        for &v in row {
            let w = graph.nodes[v].width;
            let xc = if grid {
                let min_c = cursor_x + w * 0.5;
                let mut c = (min_c / gs).round() * gs;
                if c < min_c - 1e-9 {
                    c = (min_c / gs).ceil() * gs;
                }
                c
            } else {
                cursor_x + w * 0.5
            };
            pos[v] = Point::new(xc, yc);
            layer[v] = ri;
            cursor_x = xc + w * 0.5 + gap;
        }
        cursor_y = yc + row_h * 0.5 + gap;
    }
    (pos, layer)
}

fn place_box_shelves(graph: &mut Graph, cfg: &Cfg) -> Placement {
    let nn = graph.nodes.len();
    let adj = graph.undirected_adjacency();
    let order = bfs_pack_order(graph, &adj);
    let rows = pack_packed_rows(graph, &order, cfg.compact_gap, 1.4);
    let (pos, layer) = realize_rows(graph, &rows, cfg.compact_gap, cfg.grid, cfg.gs);
    for v in 0..nn {
        graph.nodes[v].center = pos[v];
    }
    Placement { layer_of: layer }
}

fn place_uniform_cells(graph: &mut Graph, cfg: &Cfg) -> Placement {
    let nn = graph.nodes.len();
    if nn == 0 {
        return Placement {
            layer_of: Vec::new(),
        };
    }
    let adj = graph.undirected_adjacency();
    let order = bfs_pack_order(graph, &adj);
    let gap = cfg.compact_gap;
    let cols = ((nn as f64 * 1.5).sqrt().ceil() as usize).clamp(1, nn);
    let row_count = nn.div_ceil(cols);
    let cell_w = order
        .iter()
        .map(|&v| graph.nodes[v].width)
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let cell_h = order
        .iter()
        .map(|&v| graph.nodes[v].height)
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let col_centers = axis_centers(&vec![cell_w; cols], gap, cfg.grid, cfg.gs);
    let row_centers = axis_centers(&vec![cell_h; row_count], gap, cfg.grid, cfg.gs);
    let mut layer = vec![0usize; nn];
    for (k, &v) in order.iter().enumerate() {
        let r = k / cols;
        let c = k % cols;
        graph.nodes[v].center = Point::new(col_centers[c], row_centers[r]);
        layer[v] = r;
    }
    Placement { layer_of: layer }
}

// ---------------------------------------------------------------------------
// Layered placement (Classic general / Directed)
// ---------------------------------------------------------------------------

fn place_layered_block(
    graph: &Graph,
    comp: &[NodeId],
    adj: &[Vec<NodeId>],
    cfg: &Cfg,
    kind: LayeredKind,
    sketch: &[Point],
    gap_scale: f64,
) -> Block {
    let nn = graph.nodes.len();
    let n = comp.len();
    let mut in_comp = vec![false; nn];
    for &v in comp {
        in_comp[v] = true;
    }
    let min_sum = cfg.min_first + cfg.min_last + 4.0;
    let h_gap = (cfg.h_gap * gap_scale).max(min_sum).max(16.0);
    let v_gap = (cfg.v_gap * gap_scale).max(min_sum).max(16.0);
    let use_sketch = cfg.from_sketch;

    // --- 1. ranks -----------------------------------------------------------
    let mut rank = vec![0usize; nn];
    let mut layer_count = 1usize;
    let mut used_directed = false;
    if kind == LayeredKind::Uml {
        let mut active: Vec<(NodeId, NodeId)> = Vec::new();
        for e in &graph.edges {
            if in_comp[e.source]
                && in_comp[e.target]
                && e.source != e.target
                && (!cfg.directed_only || e.directed)
            {
                active.push((e.source, e.target));
            }
        }
        if !active.is_empty() {
            used_directed = true;
            rank = directed_ranks(comp, &active, nn);
            layer_count = comp.iter().map(|&v| rank[v]).max().unwrap_or(0) + 1;
        }
    }
    if !used_directed {
        if kind == LayeredKind::Classic && use_sketch {
            let (_, l) = bfs_ranks(comp, adj, nn);
            let mut sorted = comp.to_vec();
            sorted.sort_by(|&a, &b| {
                sketch[a]
                    .y
                    .total_cmp(&sketch[b].y)
                    .then(sketch[a].x.total_cmp(&sketch[b].x))
                    .then(a.cmp(&b))
            });
            for (i, &v) in sorted.iter().enumerate() {
                rank[v] = if n == 0 { 0 } else { i * l / n };
            }
            layer_count = l;
        } else {
            let (r, l) = bfs_ranks(comp, adj, nn);
            rank = r;
            layer_count = l;
        }
    }

    // Build layers, drop empty ones and remap ranks.
    let mut layers: Vec<Vec<NodeId>> = vec![Vec::new(); layer_count.max(1)];
    for &v in comp {
        let r = rank[v].min(layers.len() - 1);
        layers[r].push(v);
    }
    layers.retain(|l| !l.is_empty());
    if layers.is_empty() {
        layers.push(comp.to_vec());
    }
    if use_sketch {
        for layer in layers.iter_mut() {
            layer.sort_by(|&a, &b| sketch[a].x.total_cmp(&sketch[b].x).then(a.cmp(&b)));
        }
    } else {
        for layer in layers.iter_mut() {
            layer.sort_unstable();
        }
    }
    for (j, layer) in layers.iter().enumerate() {
        for &v in layer.iter() {
            rank[v] = j;
        }
    }
    let l = layers.len();

    // --- 2. crossing reduction (barycenter sweeps) -------------------------
    let mut order_pos = vec![0usize; nn];
    for layer in &layers {
        for (i, &v) in layer.iter().enumerate() {
            order_pos[v] = i;
        }
    }
    if !use_sketch {
        for _sweep in 0..4 {
            for j in 1..l {
                barycenter_reorder(&mut layers, j, j - 1, adj, &rank, &mut order_pos);
            }
            for j in (0..l.saturating_sub(1)).rev() {
                barycenter_reorder(&mut layers, j, j + 1, adj, &rank, &mut order_pos);
            }
        }
    }

    // --- 3. x coordinate assignment ----------------------------------------
    let widths: Vec<f64> = (0..nn).map(|v| graph.nodes[v].width).collect();
    let mut x = vec![0.0f64; nn];
    for layer in &layers {
        let mut cur = 0.0f64;
        for &v in layer {
            x[v] = cur + widths[v] * 0.5;
            cur += widths[v] + h_gap;
        }
    }
    let initial_x = x.clone();

    if use_sketch {
        for layer in &layers {
            let targets: Vec<f64> = layer.iter().map(|&v| sketch[v].x).collect();
            let ws: Vec<f64> = layer.iter().map(|&v| widths[v]).collect();
            let solved = pava_positions(&targets, &ws, h_gap);
            for (i, &v) in layer.iter().enumerate() {
                x[v] = solved[i];
            }
        }
    } else {
        let (chain_id, chains) = detect_chains(comp, adj, cfg, nn);
        let mut chain_mean = vec![0.0f64; chains.len()];
        for _iter in 0..10 {
            for (ci, ch) in chains.iter().enumerate() {
                let s: f64 = ch.iter().map(|&v| x[v]).sum();
                chain_mean[ci] = if ch.is_empty() {
                    0.0
                } else {
                    s / ch.len() as f64
                };
            }
            let mut max_delta = 0.0f64;
            for layer in &layers {
                let mut targets: Vec<f64> = Vec::with_capacity(layer.len());
                for &v in layer {
                    let deg = adj[v].len();
                    let target = if let Some(ci) = chain_id[v] {
                        chain_mean[ci]
                    } else if deg == 0 {
                        initial_x[v]
                    } else {
                        let mut sum = 0.0f64;
                        for &u in &adj[v] {
                            sum += x[u];
                        }
                        let mut t = sum / deg as f64;
                        if deg == 1 {
                            let p = adj[v][0];
                            if cfg.align_degree_one {
                                let sibs: Vec<NodeId> = layer
                                    .iter()
                                    .copied()
                                    .filter(|&u| adj[u].len() == 1 && adj[u][0] == p)
                                    .collect();
                                if sibs.len() > 1 {
                                    let k = sibs.iter().position(|&u| u == v).unwrap_or(0);
                                    let avg_w = sibs.iter().map(|&u| widths[u]).sum::<f64>()
                                        / sibs.len() as f64;
                                    let spacing = avg_w + h_gap;
                                    t = x[p]
                                        + (k as f64 - (sibs.len() as f64 - 1.0) * 0.5) * spacing;
                                } else {
                                    t = x[p];
                                }
                            } else {
                                t = 0.5 * x[p] + 0.5 * initial_x[v];
                            }
                        }
                        t
                    };
                    targets.push(target);
                }
                let ws: Vec<f64> = layer.iter().map(|&v| widths[v]).collect();
                let solved = pava_positions(&targets, &ws, h_gap);
                for (i, &v) in layer.iter().enumerate() {
                    max_delta = max_delta.max((solved[i] - x[v]).abs());
                    x[v] = solved[i];
                }
            }
            if max_delta < 1e-4 {
                break;
            }
        }
    }

    if cfg.grid {
        for layer in &layers {
            let mut prev_right = f64::NEG_INFINITY;
            for &v in layer {
                let w = widths[v];
                let min_c = prev_right + h_gap + w * 0.5;
                let mut c = (x[v] / cfg.gs).round() * cfg.gs;
                if c < min_c - 1e-9 {
                    c = (min_c / cfg.gs).ceil() * cfg.gs;
                }
                x[v] = c;
                prev_right = c + w * 0.5;
            }
        }
    }

    // --- 4. y coordinates ---------------------------------------------------
    let mut y_center = vec![0.0f64; l];
    let mut cursor = 0.0f64;
    for (j, layer) in layers.iter().enumerate() {
        let h = layer
            .iter()
            .map(|&v| graph.nodes[v].height)
            .fold(0.0_f64, f64::max);
        if cfg.grid {
            let min_c = cursor + h * 0.5;
            let mut c = (min_c / cfg.gs).round() * cfg.gs;
            if c < min_c - 1e-9 {
                c = (min_c / cfg.gs).ceil() * cfg.gs;
            }
            y_center[j] = c;
            cursor = c + h * 0.5 + v_gap;
        } else {
            y_center[j] = cursor + h * 0.5;
            cursor = y_center[j] + h * 0.5 + v_gap;
        }
    }

    let nodes = comp.to_vec();
    let pos: Vec<Point> = nodes
        .iter()
        .map(|&v| Point::new(x[v], y_center[rank[v]]))
        .collect();
    let layers_vec: Vec<usize> = nodes.iter().map(|&v| rank[v]).collect();
    Block {
        nodes,
        pos,
        layers: layers_vec,
    }
}

fn barycenter_reorder(
    layers: &mut [Vec<NodeId>],
    j: usize,
    other: usize,
    adj: &[Vec<NodeId>],
    rank: &[usize],
    order_pos: &mut [usize],
) {
    let mut keyed: Vec<(f64, usize, NodeId)> = layers[j]
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let mut sum = 0.0f64;
            let mut cnt = 0usize;
            for &u in &adj[v] {
                if rank[u] == other {
                    sum += order_pos[u] as f64;
                    cnt += 1;
                }
            }
            let key = if cnt > 0 { sum / cnt as f64 } else { i as f64 };
            (key, i, v)
        })
        .collect();
    keyed.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    for (i, (_, _, v)) in keyed.into_iter().enumerate() {
        layers[j][i] = v;
        order_pos[v] = i;
    }
}

// ---------------------------------------------------------------------------
// Path chains, cycle rings
// ---------------------------------------------------------------------------

/// Order the nodes of a simple path component from one endpoint to the other.
fn path_order(
    graph: &Graph,
    comp: &[NodeId],
    adj: &[Vec<NodeId>],
    prefer_direction: bool,
    cfg: &Cfg,
) -> Vec<NodeId> {
    let mut ends: Vec<NodeId> = comp
        .iter()
        .copied()
        .filter(|&v| adj[v].len() == 1)
        .collect();
    ends.sort_unstable();
    if ends.is_empty() {
        return comp.to_vec();
    }
    let mut start = ends[0];
    if prefer_direction && ends.len() == 2 {
        let e0 = ends[0];
        let e1 = ends[1];
        let n0 = adj[e0][0];
        let n1 = adj[e1][0];
        let (mut e0_in, mut e0_out, mut e1_in, mut e1_out) = (false, false, false, false);
        for e in &graph.edges {
            if e.source == e.target {
                continue;
            }
            if cfg.directed_only && !e.directed {
                continue;
            }
            if e.target == e0 && e.source == n0 {
                e0_in = true;
            }
            if e.source == e0 && e.target == n0 {
                e0_out = true;
            }
            if e.target == e1 && e.source == n1 {
                e1_in = true;
            }
            if e.source == e1 && e.target == n1 {
                e1_out = true;
            }
        }
        if e0_out && !e0_in && !(e1_out && !e1_in) {
            start = e0;
        } else if e1_out && !e1_in && !(e0_out && !e0_in) {
            start = e1;
        }
    }
    let mut order = vec![start];
    let mut prev = usize::MAX;
    let mut cur = start;
    loop {
        let mut next = None;
        for &u in &adj[cur] {
            if u != prev && !order.contains(&u) {
                next = Some(u);
                break;
            }
        }
        let Some(nv) = next else { break };
        order.push(nv);
        prev = cur;
        cur = nv;
        if order.len() >= comp.len() {
            break;
        }
    }
    if order.len() != comp.len() {
        comp.to_vec()
    } else {
        order
    }
}

fn place_path_chain(graph: &Graph, order: &[NodeId], cfg: &Cfg) -> Block {
    let n = order.len();
    let max_w = order
        .iter()
        .map(|&v| graph.nodes[v].width)
        .fold(0.0_f64, f64::max);
    let xc = if cfg.grid {
        (max_w * 0.5 / cfg.gs).ceil() * cfg.gs
    } else {
        max_w * 0.5
    };
    let v_gap = cfg.v_gap.max(cfg.min_first + cfg.min_last + 4.0);
    let mut pos = Vec::with_capacity(n);
    let mut layers = Vec::with_capacity(n);
    let mut cursor = 0.0f64;
    for (i, &v) in order.iter().enumerate() {
        let h = graph.nodes[v].height;
        let yc = if cfg.grid {
            let min_c = cursor + h * 0.5;
            let mut c = (min_c / cfg.gs).round() * cfg.gs;
            if c < min_c - 1e-9 {
                c = (min_c / cfg.gs).ceil() * cfg.gs;
            }
            c
        } else {
            cursor + h * 0.5
        };
        pos.push(Point::new(xc, yc));
        layers.push(i);
        cursor = yc + h * 0.5 + v_gap;
    }
    Block {
        nodes: order.to_vec(),
        pos,
        layers,
    }
}

fn cycle_order(comp: &[NodeId], adj: &[Vec<NodeId>]) -> Vec<NodeId> {
    let n = comp.len();
    let mut start = comp[0];
    let mut order = Vec::with_capacity(n);
    let mut prev = usize::MAX;
    let mut cur = start;
    loop {
        order.push(cur);
        let mut next = None;
        for &u in &adj[cur] {
            if u != prev && !order.contains(&u) {
                next = Some(u);
                break;
            }
        }
        let Some(nv) = next else { break };
        prev = cur;
        cur = nv;
        if order.len() == n {
            break;
        }
    }
    if order.len() != n {
        start = comp[0];
        let _ = start;
        order = comp.to_vec();
    }
    order
}

fn ring_dims(n: usize, corners_empty: bool) -> (usize, usize) {
    let min_dim = if corners_empty { 3 } else { 2 };
    let max_dim = n + 3;
    let mut best: Option<(f64, usize, usize)> = None;
    for c in min_dim..=max_dim {
        for r in min_dim..=max_dim {
            let avail = if corners_empty {
                2 * c + 2 * r - 8
            } else {
                2 * c + 2 * r - 4
            };
            if avail < n {
                continue;
            }
            let aspect = c as f64 / r as f64;
            let score = (aspect / 1.4).ln().abs() + 0.002 * (c + r) as f64;
            if best.as_ref().is_none_or(|(s, _, _)| score < *s - 1e-12) {
                best = Some((score, c, r));
            }
        }
    }
    best.map(|(_, c, r)| (c, r)).unwrap_or((2, 2))
}

fn ring_cells(c: usize, r: usize, corners_empty: bool) -> Vec<(usize, usize)> {
    let mut cells: Vec<(usize, usize)> = Vec::new();
    if !corners_empty {
        for col in 0..c {
            cells.push((col, 0));
        }
        for row in 1..r.saturating_sub(1) {
            cells.push((c - 1, row));
        }
        for col in (0..c).rev() {
            cells.push((col, r - 1));
        }
        for row in (1..r.saturating_sub(1)).rev() {
            cells.push((0, row));
        }
    } else if c >= 3 && r >= 3 {
        for col in 1..c - 1 {
            cells.push((col, 0));
        }
        for row in 1..r - 1 {
            cells.push((c - 1, row));
        }
        for col in (1..c - 1).rev() {
            cells.push((col, r - 1));
        }
        for row in (1..r - 1).rev() {
            cells.push((0, row));
        }
    }
    cells
}

fn place_cycle_ring(graph: &Graph, comp: &[NodeId], adj: &[Vec<NodeId>], cfg: &Cfg) -> Block {
    let order = cycle_order(comp, adj);
    let n = order.len();
    let corners_empty = matches!(cfg.cycle_style, SubstructureStyle::CircularBendsAtCorners);
    let (c, r) = ring_dims(n, corners_empty);
    let cells = ring_cells(c, r, corners_empty);
    if cells.is_empty() {
        return place_path_chain(graph, &order, cfg);
    }
    let mut assigned: Vec<((usize, usize), NodeId)> = Vec::with_capacity(n);
    for (k, &v) in order.iter().enumerate() {
        let ci = (k * cells.len() / n).min(cells.len() - 1);
        assigned.push((cells[ci], v));
    }
    let mut col_sizes = vec![0.0f64; c];
    let mut row_sizes = vec![0.0f64; r];
    for &((cc, rr), v) in &assigned {
        col_sizes[cc] = col_sizes[cc].max(graph.nodes[v].width);
        row_sizes[rr] = row_sizes[rr].max(graph.nodes[v].height);
    }
    let h_gap = cfg.h_gap.max(cfg.min_first + cfg.min_last + 4.0);
    let v_gap = cfg.v_gap.max(cfg.min_first + cfg.min_last + 4.0);
    let col_centers = axis_centers(&col_sizes, h_gap, cfg.grid, cfg.gs);
    let row_centers = axis_centers(&row_sizes, v_gap, cfg.grid, cfg.gs);
    let mut pos = Vec::with_capacity(n);
    let mut layers = Vec::with_capacity(n);
    for &((cc, rr), _v) in &assigned {
        pos.push(Point::new(col_centers[cc], row_centers[rr]));
        layers.push(rr);
    }
    Block {
        nodes: order,
        pos,
        layers,
    }
}

// ---------------------------------------------------------------------------
// Directed placement
// ---------------------------------------------------------------------------

fn place_uml(graph: &mut Graph, cfg: &Cfg, _options: &LayoutOptions) -> Placement {
    let adj = graph.undirected_adjacency();
    let comps = graph.connected_components();
    let sketch: Vec<Point> = graph.nodes.iter().map(|n| n.center).collect();
    let mut blocks: Vec<Block> = Vec::new();
    for comp in &comps {
        let info = analyse_component(graph, comp, &adj);
        if cfg.use_substructures && !cfg.from_sketch {
            if info.is_cycle
                && cfg.cycle_style != SubstructureStyle::None
                && info.n >= cfg.min_cycle_size
            {
                blocks.push(place_cycle_ring(graph, comp, &adj, cfg));
                continue;
            }
            if info.is_path
                && cfg.chain_style != SubstructureStyle::None
                && info.n >= cfg.min_chain_size
            {
                let order = path_order(graph, comp, &adj, true, cfg);
                blocks.push(place_path_chain(graph, &order, cfg));
                continue;
            }
        }
        let mut has_directed = false;
        for e in &graph.edges {
            if e.source != e.target
                && comp.contains(&e.source)
                && comp.contains(&e.target)
                && (!cfg.directed_only || e.directed)
            {
                has_directed = true;
                break;
            }
        }
        let scale = if !has_directed
            && cfg.use_substructures
            && info.is_tree
            && cfg.tree_style != SubstructureStyle::None
            && info.n >= cfg.min_tree_size
        {
            match cfg.tree_style {
                SubstructureStyle::Compact => 0.8,
                _ => 1.0,
            }
        } else {
            1.0
        };
        blocks.push(place_layered_block(
            graph,
            comp,
            &adj,
            cfg,
            LayeredKind::Uml,
            &sketch,
            scale,
        ));
    }
    combine_blocks(graph, blocks, cfg)
}

// ---------------------------------------------------------------------------
// Border sides, ports and stubs
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Side {
    Left,
    Right,
    Top,
    Bottom,
}

impl Side {
    fn dir(self) -> usize {
        match self {
            Side::Right => 0,
            Side::Bottom => 1,
            Side::Left => 2,
            Side::Top => 3,
        }
    }

    fn normal(self) -> Point {
        match self {
            Side::Right => Point::new(1.0, 0.0),
            Side::Bottom => Point::new(0.0, 1.0),
            Side::Left => Point::new(-1.0, 0.0),
            Side::Top => Point::new(0.0, -1.0),
        }
    }
}

fn side_key(s: Side) -> usize {
    match s {
        Side::Left => 0,
        Side::Right => 1,
        Side::Top => 2,
        Side::Bottom => 3,
    }
}

fn side_from_key(k: usize) -> Side {
    match k {
        0 => Side::Left,
        1 => Side::Right,
        2 => Side::Top,
        _ => Side::Bottom,
    }
}

#[derive(Clone, Copy)]
struct Endpoint {
    side: Side,
    port: Point,
    stub: Point,
}

fn side_for_edge(graph: &Graph, layer_of: &[usize], a: NodeId, b: NodeId) -> (Side, Side) {
    let la = layer_of[a];
    let lb = layer_of[b];
    if la < lb {
        (Side::Bottom, Side::Top)
    } else if la > lb {
        (Side::Top, Side::Bottom)
    } else if graph.nodes[b].center.x >= graph.nodes[a].center.x {
        (Side::Right, Side::Left)
    } else {
        (Side::Left, Side::Right)
    }
}

fn side_point(node: &crate::graph::Node, side: Side, offset: f64) -> (Point, Point) {
    match side {
        Side::Left => (
            Point::new(node.center.x - node.width * 0.5, node.center.y + offset),
            Point::new(-1.0, 0.0),
        ),
        Side::Right => (
            Point::new(node.center.x + node.width * 0.5, node.center.y + offset),
            Point::new(1.0, 0.0),
        ),
        Side::Top => (
            Point::new(node.center.x + offset, node.center.y - node.height * 0.5),
            Point::new(0.0, -1.0),
        ),
        Side::Bottom => (
            Point::new(node.center.x + offset, node.center.y + node.height * 0.5),
            Point::new(0.0, 1.0),
        ),
    }
}

fn spread_positions(desired: &[f64], lo: f64, hi: f64, min_sep: f64) -> Vec<f64> {
    let m = desired.len();
    if m == 0 {
        return Vec::new();
    }
    if m == 1 {
        return vec![desired[0].clamp(lo, hi)];
    }
    let span = hi - lo;
    let uniform = || -> Vec<f64> {
        (0..m)
            .map(|j| lo + span * (j as f64 + 1.0) / (m as f64 + 1.0))
            .collect()
    };
    if span <= 1e-9 || (m as f64 - 1.0) * min_sep > span + 1e-9 {
        return uniform();
    }
    let mut pos: Vec<f64> = desired.iter().map(|&d| d.clamp(lo, hi)).collect();
    pos.sort_by(|a, b| a.total_cmp(b));
    for j in 1..m {
        if pos[j] < pos[j - 1] + min_sep {
            pos[j] = pos[j - 1] + min_sep;
        }
    }
    if pos[m - 1] > hi {
        pos[m - 1] = hi;
        for j in (0..m - 1).rev() {
            if pos[j] > pos[j + 1] - min_sep {
                pos[j] = pos[j + 1] - min_sep;
            }
        }
    }
    if pos[0] < lo - 1e-9 || pos[m - 1] > hi + 1e-9 {
        return uniform();
    }
    for p in pos.iter_mut() {
        *p = p.clamp(lo, hi);
    }
    pos
}

fn stub_ok(graph: &Graph, from: Point, to: Point) -> bool {
    for node in &graph.nodes {
        let r = node.rect().inflate(0.4);
        if to.x > r.left() && to.x < r.right() && to.y > r.top() && to.y < r.bottom() {
            return false;
        }
        if segment_intersects_rect_interior(from, to, &node.rect(), 0.4) {
            return false;
        }
    }
    true
}

fn build_port_plan(
    graph: &Graph,
    cfg: &Cfg,
    mode: Mode,
    layer_of: &[usize],
) -> Vec<Option<(Endpoint, Endpoint)>> {
    let nn = graph.nodes.len();
    let ne = graph.edges.len();
    let mut plan: Vec<Option<(Endpoint, Endpoint)>> = vec![None; ne];
    let mut groups: Vec<[Vec<(EdgeId, bool)>; 4]> = (0..nn)
        .map(|_| std::array::from_fn(|_| Vec::new()))
        .collect();
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source == e.target {
            continue;
        }
        let (ss, ts) = side_for_edge(graph, layer_of, e.source, e.target);
        groups[e.source][side_key(ss)].push((ei, true));
        groups[e.target][side_key(ts)].push((ei, false));
    }
    let mut ends: Vec<[Option<(Side, Point)>; 2]> = vec![[None, None]; ne];
    let mut shared: Vec<[bool; 2]> = vec![[false, false]; ne];

    for node in 0..nn {
        for si in 0..4 {
            let items = &groups[node][si];
            if items.is_empty() {
                continue;
            }
            let side = side_from_key(si);
            let nd = &graph.nodes[node];
            let (along_center, side_len) = match side {
                Side::Left | Side::Right => (nd.center.y, nd.height),
                _ => (nd.center.x, nd.width),
            };
            let mut sorted: Vec<(f64, EdgeId, bool)> = items
                .iter()
                .map(|&(ei, is_src)| {
                    let e = &graph.edges[ei];
                    let other = if is_src {
                        graph.nodes[e.target].center
                    } else {
                        graph.nodes[e.source].center
                    };
                    let oc = match side {
                        Side::Left | Side::Right => other.y,
                        _ => other.x,
                    };
                    (oc, ei, is_src)
                })
                .collect();
            sorted.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));

            let em = (side_len * 0.12).min(10.0).max(0.0);
            let mut lo = -side_len * 0.5 + em;
            let mut hi = side_len * 0.5 - em;
            if hi < lo {
                lo = 0.0;
                hi = 0.0;
            }
            let mut offsets = vec![0.0f64; sorted.len()];
            let auto = mode == Mode::Uml && cfg.auto_grouping;
            let mut free_idx: Vec<usize> = Vec::new();
            for (k, &(_, ei, is_src)) in sorted.iter().enumerate() {
                let e = &graph.edges[ei];
                if auto && e.directed {
                    offsets[k] = 0.0;
                    shared[ei][if is_src { 0 } else { 1 }] = true;
                } else {
                    free_idx.push(k);
                }
            }
            if !free_idx.is_empty() {
                let m = free_idx.len();
                if cfg.uniform_ports {
                    for (j, &k) in free_idx.iter().enumerate() {
                        offsets[k] = if m == 1 {
                            0.0
                        } else {
                            lo + (hi - lo) * (j as f64 + 1.0) / (m as f64 + 1.0)
                        };
                    }
                } else {
                    let desired: Vec<f64> = free_idx
                        .iter()
                        .map(|&k| (sorted[k].0 - along_center).clamp(lo, hi))
                        .collect();
                    let sep = (side_len * 0.25 / (m.max(2) as f64)).clamp(1.0, 12.0);
                    let solved = spread_positions(&desired, lo, hi, sep);
                    for (j, &k) in free_idx.iter().enumerate() {
                        offsets[k] = solved[j];
                    }
                }
            }
            for (k, &(_, ei, is_src)) in sorted.iter().enumerate() {
                let (p, _) = side_point(nd, side, offsets[k]);
                ends[ei][if is_src { 0 } else { 1 }] = Some((side, p));
            }
        }
    }

    for ei in 0..ne {
        let e = &graph.edges[ei];
        if e.source == e.target {
            continue;
        }
        let (Some((ss, sp)), Some((ts, tp))) = (ends[ei][0], ends[ei][1]) else {
            continue;
        };
        let nrm_s = ss.normal();
        let nrm_t = ts.normal();
        let want_s = cfg.min_first.max(2.0) + if shared[ei][0] { 8.0 } else { 0.0 };
        let want_t = cfg.min_last.max(2.0) + if shared[ei][1] { 8.0 } else { 0.0 };
        let mut out_s = want_s;
        let mut stub_s = sp + nrm_s * out_s;
        for _ in 0..14 {
            if stub_ok(graph, sp, stub_s) {
                break;
            }
            out_s = (out_s * 0.75).max(2.0);
            stub_s = sp + nrm_s * out_s;
            if out_s <= 2.0 + 1e-9 {
                break;
            }
        }
        let mut out_t = want_t;
        let mut stub_t = tp + nrm_t * out_t;
        for _ in 0..14 {
            if stub_ok(graph, tp, stub_t) {
                break;
            }
            out_t = (out_t * 0.75).max(2.0);
            stub_t = tp + nrm_t * out_t;
            if out_t <= 2.0 + 1e-9 {
                break;
            }
        }
        plan[ei] = Some((
            Endpoint {
                side: ss,
                port: sp,
                stub: stub_s,
            },
            Endpoint {
                side: ts,
                port: tp,
                stub: stub_t,
            },
        ));
    }
    plan
}

// ---------------------------------------------------------------------------
// Self-loop routing
// ---------------------------------------------------------------------------

fn loop_route(node: &crate::graph::Node, side: Side, depth: f64, sep: f64) -> Vec<Point> {
    let r = node.rect();
    let (cx, cy) = (node.center.x, node.center.y);
    match side {
        Side::Right => {
            let x = r.right() + depth;
            let y1 = cy - sep * 0.5;
            let y2 = cy + sep * 0.5;
            vec![
                Point::new(r.right(), y1),
                Point::new(x, y1),
                Point::new(x, y2),
                Point::new(r.right(), y2),
            ]
        }
        Side::Left => {
            let x = r.left() - depth;
            let y1 = cy - sep * 0.5;
            let y2 = cy + sep * 0.5;
            vec![
                Point::new(r.left(), y1),
                Point::new(x, y1),
                Point::new(x, y2),
                Point::new(r.left(), y2),
            ]
        }
        Side::Top => {
            let y = r.top() - depth;
            let x1 = cx - sep * 0.5;
            let x2 = cx + sep * 0.5;
            vec![
                Point::new(x1, r.top()),
                Point::new(x1, y),
                Point::new(x2, y),
                Point::new(x2, r.top()),
            ]
        }
        Side::Bottom => {
            let y = r.bottom() + depth;
            let x1 = cx - sep * 0.5;
            let x2 = cx + sep * 0.5;
            vec![
                Point::new(x1, r.bottom()),
                Point::new(x1, y),
                Point::new(x2, y),
                Point::new(x2, r.bottom()),
            ]
        }
    }
}

fn loop_clear(graph: &Graph, v: NodeId, route: &[Point], prior: &[Vec<Point>]) -> bool {
    for (i, node) in graph.nodes.iter().enumerate() {
        if i == v {
            continue;
        }
        let rect = node.rect();
        for w in route.windows(2) {
            if segment_intersects_rect_interior(w[0], w[1], &rect, 0.4) {
                return false;
            }
        }
    }
    for other in prior {
        for a in route.windows(2) {
            for b in other.windows(2) {
                if segments_intersect(a[0], a[1], b[0], b[1]) {
                    return false;
                }
            }
        }
    }
    true
}

fn self_loop_routes(graph: &Graph, cfg: &Cfg) -> Vec<Option<Vec<Point>>> {
    let ne = graph.edges.len();
    let mut out: Vec<Option<Vec<Point>>> = vec![None; ne];
    let mut count = vec![0usize; graph.nodes.len()];
    let mut prior: Vec<Vec<Vec<Point>>> = vec![Vec::new(); graph.nodes.len()];
    let sides = [Side::Right, Side::Bottom, Side::Left, Side::Top];
    for ei in 0..ne {
        let e = &graph.edges[ei];
        if e.source != e.target {
            continue;
        }
        let v = e.source;
        let k = count[v];
        count[v] += 1;
        let node = &graph.nodes[v];
        let up_to = node.width.min(node.height);
        let sep = cfg
            .min_seg
            .max(8.0)
            .min(up_to * 0.6)
            .max(up_to * 0.08)
            .max(0.5);
        let base_depth = cfg.min_first.max(cfg.min_last).max(cfg.min_seg).max(10.0);
        let tier_step = cfg.min_seg.max(8.0) + 6.0;
        let mut chosen: Option<Vec<Point>> = None;
        for tier in 0..3 {
            let depth = base_depth + tier as f64 * tier_step;
            for rot in 0..4 {
                let side = sides[(k + rot) % 4];
                let route = loop_route(node, side, depth, sep);
                if loop_clear(graph, v, &route, &prior[v]) {
                    chosen = Some(route);
                    break;
                }
            }
            if chosen.is_some() {
                break;
            }
        }
        if chosen.is_none() {
            let side = sides[k % 4];
            let route = loop_route(node, side, base_depth, sep);
            chosen = Some(route);
        }
        if let Some(route) = chosen {
            prior[v].push(route.clone());
            out[ei] = Some(route);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Orthogonal routing grid
// ---------------------------------------------------------------------------

fn sort_dedupe(vals: &mut Vec<f64>, eps: f64) {
    vals.sort_by(|a, b| a.total_cmp(b));
    let mut out: Vec<f64> = Vec::with_capacity(vals.len());
    for &v in vals.iter() {
        if out.last().is_none_or(|&last| v - last > eps) {
            out.push(v);
        }
    }
    *vals = out;
}

fn find_coord(vals: &[f64], v: f64) -> Option<usize> {
    match vals.binary_search_by(|p| p.total_cmp(&v)) {
        Ok(i) => Some(i),
        Err(i) => {
            if i < vals.len() && (vals[i] - v).abs() <= 1e-6 {
                Some(i)
            } else if i > 0 && (vals[i - 1] - v).abs() <= 1e-6 {
                Some(i - 1)
            } else {
                None
            }
        }
    }
}

struct Grid {
    xs: Vec<f64>,
    ys: Vec<f64>,
    nx: usize,
    ny: usize,
    hb: Vec<bool>,
    vb: Vec<bool>,
    hn: Vec<bool>,
    vn: Vec<bool>,
    hu: Vec<u32>,
    vu: Vec<u32>,
    hv: Vec<bool>,
    vv: Vec<bool>,
    // Reusable A* buffers indexed by the global state `(gy * nx + gx) * 4 + dir`.
    // A generation stamp avoids clearing the arrays for every search.
    astar_dist: Vec<f64>,
    astar_parent: Vec<u32>,
    astar_stamp: Vec<u32>,
    astar_gen: u32,
}

impl Grid {
    fn xi(&self, x: f64) -> Option<usize> {
        find_coord(&self.xs, x)
    }
    fn yi(&self, y: f64) -> Option<usize> {
        find_coord(&self.ys, y)
    }
}

fn mark_rect_transitions(xs: &[f64], ys: &[f64], r: Rect, h: &mut [bool], v: &mut [bool]) {
    let nx = xs.len();
    let ny = ys.len();
    if nx < 2 || ny < 2 || r.width <= 0.0 || r.height <= 0.0 {
        return;
    }
    // horizontal transitions with the row strictly inside the rectangle
    let j0 = ys.partition_point(|&y| y <= r.top());
    let j1 = ys.partition_point(|&y| y < r.bottom());
    if j1 > j0 {
        let i0 = xs.partition_point(|&x| x <= r.left()).saturating_sub(1);
        let mut i = i0;
        while i + 1 < nx && xs[i] < r.right() {
            for j in j0..j1 {
                h[j * (nx - 1) + i] = true;
            }
            i += 1;
        }
    }
    // vertical transitions with the column strictly inside the rectangle
    let i0 = xs.partition_point(|&x| x <= r.left());
    let i1 = xs.partition_point(|&x| x < r.right());
    if i1 > i0 {
        let j0 = ys.partition_point(|&y| y <= r.top()).saturating_sub(1);
        let mut j = j0;
        while j + 1 < ny && ys[j] < r.bottom() {
            for i in i0..i1 {
                v[j * nx + i] = true;
            }
            j += 1;
        }
    }
}

fn build_grid(graph: &Graph, plan: &[Option<(Endpoint, Endpoint)>], cfg: &Cfg) -> Grid {
    let mut bounds_x: Vec<f64> = Vec::new();
    let mut bounds_y: Vec<f64> = Vec::new();
    for n in &graph.nodes {
        let r = n.rect();
        bounds_x.push(r.left());
        bounds_x.push(r.right());
        bounds_y.push(r.top());
        bounds_y.push(r.bottom());
    }
    sort_dedupe(&mut bounds_x, 1e-6);
    sort_dedupe(&mut bounds_y, 1e-6);
    let mut regular_x = bounds_x.clone();
    let mut regular_y = bounds_y.clone();
    for w in bounds_x.windows(2) {
        if w[1] - w[0] > 1e-6 {
            regular_x.push((w[0] + w[1]) * 0.5);
        }
    }
    for w in bounds_y.windows(2) {
        if w[1] - w[0] > 1e-6 {
            regular_y.push((w[0] + w[1]) * 0.5);
        }
    }
    let min_x = *bounds_x.first().unwrap_or(&0.0);
    let max_x = *bounds_x.last().unwrap_or(&0.0);
    let min_y = *bounds_y.first().unwrap_or(&0.0);
    let max_y = *bounds_y.last().unwrap_or(&0.0);
    let c = cfg.clearance;
    let step = (c * 2.0).max(8.0);
    for k in 0..3 {
        let off = c + k as f64 * step;
        regular_x.push(min_x - off);
        regular_x.push(max_x + off);
        regular_y.push(min_y - off);
        regular_y.push(max_y + off);
    }
    let mut forced_x: Vec<f64> = Vec::new();
    let mut forced_y: Vec<f64> = Vec::new();
    for p in plan.iter().flatten() {
        let (s, t) = p;
        forced_x.push(s.port.x);
        forced_x.push(s.stub.x);
        forced_x.push(t.port.x);
        forced_x.push(t.stub.x);
        forced_y.push(s.port.y);
        forced_y.push(s.stub.y);
        forced_y.push(t.port.y);
        forced_y.push(t.stub.y);
    }
    sort_dedupe(&mut forced_x, 1e-9);
    sort_dedupe(&mut forced_y, 1e-9);
    regular_x.retain(|&v| forced_x.iter().all(|&f| (v - f).abs() > 0.6));
    regular_y.retain(|&v| forced_y.iter().all(|&f| (v - f).abs() > 0.6));
    sort_dedupe(&mut regular_x, 0.75);
    sort_dedupe(&mut regular_y, 0.75);
    let mut xs = regular_x;
    xs.extend_from_slice(&forced_x);
    xs.sort_by(|a, b| a.total_cmp(b));
    let mut ys = regular_y;
    ys.extend_from_slice(&forced_y);
    ys.sort_by(|a, b| a.total_cmp(b));

    let nx = xs.len();
    let ny = ys.len();
    let mut hb = vec![false; ny * nx.saturating_sub(1)];
    let mut vb = vec![false; ny.saturating_sub(1) * nx];
    let mut hn = vec![false; ny * nx.saturating_sub(1)];
    let mut vn = vec![false; ny.saturating_sub(1) * nx];
    let halo = (cfg.clearance * 1.5).max(8.0);
    for n in &graph.nodes {
        let r = n.rect();
        // Block a slightly *expanded* rectangle: routes then keep at least
        // 0.75 px clear of every node boundary, comfortably above the
        // validator's 0.5 px interior margin.
        let blocked_r = r.inflate(0.75);
        mark_rect_transitions(&xs, &ys, blocked_r, &mut hb, &mut vb);
        let halo_r = r.inflate(halo);
        mark_rect_transitions(&xs, &ys, halo_r, &mut hn, &mut vn);
    }
    let hu = vec![0u32; ny * nx.saturating_sub(1)];
    let vu = vec![0u32; ny.saturating_sub(1) * nx];
    let hv = vec![false; ny * nx];
    let vv = vec![false; ny * nx];
    let state_count = nx * ny * 4;
    Grid {
        xs,
        ys,
        nx,
        ny,
        hb,
        vb,
        hn,
        vn,
        hu,
        vu,
        hv,
        vv,
        astar_dist: vec![0.0; state_count],
        astar_parent: vec![0u32; state_count],
        astar_stamp: vec![0u32; state_count],
        astar_gen: 0,
    }
}

impl Grid {
    fn mark_route(&mut self, route: &[Point]) {
        if route.len() < 2 || self.nx < 2 || self.ny < 2 {
            return;
        }
        let nx = self.nx;
        for w in route.windows(2) {
            let (Some(ax), Some(ay), Some(bx), Some(by)) = (
                self.xi(w[0].x),
                self.yi(w[0].y),
                self.xi(w[1].x),
                self.yi(w[1].y),
            ) else {
                continue;
            };
            if ay == by {
                let (i0, i1) = if ax <= bx { (ax, bx) } else { (bx, ax) };
                if i1 > i0 {
                    for i in i0..i1 {
                        self.hu[ay * (nx - 1) + i] += 1;
                    }
                    for i in i0..=i1 {
                        self.hv[ay * nx + i] = true;
                    }
                }
            } else if ax == bx {
                let (j0, j1) = if ay <= by { (ay, by) } else { (by, ay) };
                if j1 > j0 {
                    for j in j0..j1 {
                        self.vu[j * nx + ax] += 1;
                    }
                    for j in j0..=j1 {
                        self.vv[j * nx + ax] = true;
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Cost model, A*, pattern router
// ---------------------------------------------------------------------------

const DIRS: [(i32, i32); 4] = [(1, 0), (0, 1), (-1, 0), (0, -1)];

#[derive(Clone, Copy)]
struct CostModel {
    len_w: f64,
    bend: f64,
    cross: f64,
    near_w: f64,
    overlap_w: f64,
    space_ratio: f64,
    cx: f64,
    cy: f64,
}

impl CostModel {
    fn from_cfg(cfg: &Cfg, center: Point) -> Self {
        Self {
            len_w: 0.05,
            bend: cfg.bend_cost,
            cross: cfg.edge_crossing_cost,
            near_w: cfg.node_overlap_cost * 0.0002,
            overlap_w: 0.05 + 0.04 * cfg.edge_crossing_cost,
            space_ratio: cfg.space_ratio,
            cx: center.x,
            cy: center.y,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct HeapItem {
    f: f64,
    g: f64,
    state: u32,
}

impl PartialEq for HeapItem {
    fn eq(&self, other: &Self) -> bool {
        self.state == other.state && self.f == other.f && self.g == other.g
    }
}
impl Eq for HeapItem {}
impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.g.total_cmp(&self.g))
            .then_with(|| other.state.cmp(&self.state))
    }
}
impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[allow(clippy::too_many_arguments)]
fn astar_route(
    grid: &mut Grid,
    cm: &CostModel,
    start: (usize, usize),
    sdir: usize,
    goal: (usize, usize),
    gdir: usize,
    bounds: (usize, usize, usize, usize),
    max_expansions: usize,
    initial_bound: f64,
    heur_weight: f64,
) -> Option<Vec<(usize, usize)>> {
    let (ix0, ix1, iy0, iy1) = bounds;
    if ix1 <= ix0 || iy1 <= iy0 {
        return None;
    }
    if start.0 < ix0 || start.0 >= ix1 || start.1 < iy0 || start.1 >= iy1 {
        return None;
    }
    if goal.0 < ix0 || goal.0 >= ix1 || goal.1 < iy0 || goal.1 >= iy1 {
        return None;
    }
    let nx = grid.nx;
    grid.astar_gen = grid.astar_gen.wrapping_add(1);
    if grid.astar_gen == 0 {
        grid.astar_stamp.fill(0);
        grid.astar_gen = 1;
    }
    let generation = grid.astar_gen;
    let sidx = ((start.1 * nx + start.0) * 4 + sdir) as u32;
    grid.astar_stamp[sidx as usize] = generation;
    grid.astar_dist[sidx as usize] = 0.0;
    grid.astar_parent[sidx as usize] = u32::MAX;
    let mut heap: BinaryHeap<HeapItem> = BinaryHeap::new();
    let h0 = cm.len_w
        * ((grid.xs[start.0] - grid.xs[goal.0]).abs() + (grid.ys[start.1] - grid.ys[goal.1]).abs());
    heap.push(HeapItem {
        f: h0 * heur_weight,
        g: 0.0,
        state: sidx,
    });
    let mut best_total = initial_bound;
    let mut best_state = u32::MAX;
    let mut expansions = 0usize;
    while let Some(item) = heap.pop() {
        if best_total.is_finite() && item.f >= best_total - 1e-12 {
            break;
        }
        let state = item.state as usize;
        if grid.astar_stamp[state] != generation || item.g > grid.astar_dist[state] + 1e-12 {
            continue;
        }
        let dir = state % 4;
        let cell = state / 4;
        let gy = cell / nx;
        let gx = cell % nx;
        if gx == goal.0 && gy == goal.1 {
            let mut tot = item.g;
            if dir != gdir {
                tot += cm.bend;
            }
            if tot < best_total {
                best_total = tot;
                best_state = item.state;
            }
            continue;
        }
        expansions += 1;
        if expansions > max_expansions {
            break;
        }
        for nd in 0..4 {
            let (dx, dy) = DIRS[nd];
            let nlx = gx as isize + dx as isize;
            let nly = gy as isize + dy as isize;
            if nlx < ix0 as isize
                || nly < iy0 as isize
                || nlx >= ix1 as isize
                || nly >= iy1 as isize
            {
                continue;
            }
            let ngx = nlx as usize;
            let ngy = nly as usize;
            let horizontal = nd == 0 || nd == 2;
            let blocked = if horizontal {
                grid.hb[gy * (nx - 1) + gx.min(ngx)]
            } else {
                grid.vb[gy.min(ngy) * nx + gx]
            };
            if blocked {
                continue;
            }
            let len = if horizontal {
                (grid.xs[ngx] - grid.xs[gx]).abs()
            } else {
                (grid.ys[ngy] - grid.ys[gy]).abs()
            };
            let mut cost = len * cm.len_w;
            if nd != dir {
                cost += cm.bend;
            }
            let near = if horizontal {
                grid.hn[gy * (nx - 1) + gx.min(ngx)]
            } else {
                grid.vn[gy.min(ngy) * nx + gx]
            };
            if near {
                cost += cm.near_w * len;
            }
            let usec = if horizontal {
                grid.hu[gy * (nx - 1) + gx.min(ngx)]
            } else {
                grid.vu[gy.min(ngy) * nx + gx]
            };
            if usec > 0 {
                cost += cm.overlap_w * len * (1.0 + usec as f64);
            }
            let cross = if horizontal {
                grid.vv[ngy * nx + ngx]
            } else {
                grid.hv[ngy * nx + ngx]
            };
            if cross {
                cost += cm.cross;
            }
            if cm.space_ratio > 0.0 {
                let mx = (grid.xs[gx] + grid.xs[ngx]) * 0.5;
                let my = (grid.ys[gy] + grid.ys[ngy]) * 0.5;
                cost += cm.space_ratio * 0.0003 * len * ((mx - cm.cx).abs() + (my - cm.cy).abs());
            }
            let ng = item.g + cost;
            let nstate = ((ngy * nx + ngx) * 4 + nd) as u32;
            let ni = nstate as usize;
            if grid.astar_stamp[ni] != generation || ng + 1e-12 < grid.astar_dist[ni] {
                grid.astar_stamp[ni] = generation;
                grid.astar_dist[ni] = ng;
                grid.astar_parent[ni] = item.state;
                let h = cm.len_w
                    * ((grid.xs[ngx] - grid.xs[goal.0]).abs()
                        + (grid.ys[ngy] - grid.ys[goal.1]).abs());
                heap.push(HeapItem {
                    f: ng + h * heur_weight,
                    g: ng,
                    state: nstate,
                });
            }
        }
    }
    if best_state == u32::MAX {
        return None;
    }
    let mut cells: Vec<(usize, usize)> = Vec::new();
    let mut s = best_state;
    loop {
        let state = s as usize;
        let cell = state / 4;
        cells.push((cell % nx, cell / nx));
        if state == sidx as usize {
            break;
        }
        let p = grid.astar_parent[state];
        if p == u32::MAX {
            break;
        }
        s = p;
    }
    cells.reverse();
    Some(cells)
}

fn eval_index_path(
    grid: &Grid,
    cm: &CostModel,
    sdir: usize,
    gdir: usize,
    path: &[(usize, usize)],
) -> Option<f64> {
    if path.len() < 2 {
        return None;
    }
    let nx = grid.nx;
    let mut cost = 0.0f64;
    let mut dir = sdir;
    let mut moved = false;
    for w in path.windows(2) {
        let (ax, ay) = w[0];
        let (bx, by) = w[1];
        if ax == bx && ay == by {
            continue;
        }
        if ax != bx && ay != by {
            return None;
        }
        let nd = if bx > ax {
            0
        } else if by > ay {
            1
        } else if bx < ax {
            2
        } else {
            3
        };
        if nd != dir {
            cost += cm.bend;
        }
        if ay == by {
            let (i0, i1) = if ax < bx { (ax, bx) } else { (bx, ax) };
            for i in i0..i1 {
                if grid.hb[ay * (nx - 1) + i] {
                    return None;
                }
                let len = grid.xs[i + 1] - grid.xs[i];
                let mut c = len * cm.len_w;
                if grid.hn[ay * (nx - 1) + i] {
                    c += cm.near_w * len;
                }
                let u = grid.hu[ay * (nx - 1) + i];
                if u > 0 {
                    c += cm.overlap_w * len * (1.0 + u as f64);
                }
                let arr = if bx > ax { i + 1 } else { i };
                if grid.vv[ay * nx + arr] {
                    c += cm.cross;
                }
                if cm.space_ratio > 0.0 {
                    let mx = (grid.xs[i] + grid.xs[i + 1]) * 0.5;
                    let my = grid.ys[ay];
                    c += cm.space_ratio * 0.0003 * len * ((mx - cm.cx).abs() + (my - cm.cy).abs());
                }
                cost += c;
            }
        } else {
            let (j0, j1) = if ay < by { (ay, by) } else { (by, ay) };
            for j in j0..j1 {
                if grid.vb[j * nx + ax] {
                    return None;
                }
                let len = grid.ys[j + 1] - grid.ys[j];
                let mut c = len * cm.len_w;
                if grid.vn[j * nx + ax] {
                    c += cm.near_w * len;
                }
                let u = grid.vu[j * nx + ax];
                if u > 0 {
                    c += cm.overlap_w * len * (1.0 + u as f64);
                }
                let arr = if by > ay { j + 1 } else { j };
                if grid.hv[arr * nx + ax] {
                    c += cm.cross;
                }
                if cm.space_ratio > 0.0 {
                    let mx = grid.xs[ax];
                    let my = (grid.ys[j] + grid.ys[j + 1]) * 0.5;
                    c += cm.space_ratio * 0.0003 * len * ((mx - cm.cx).abs() + (my - cm.cy).abs());
                }
                cost += c;
            }
        }
        dir = nd;
        moved = true;
    }
    if moved && dir != gdir {
        cost += cm.bend;
    }
    Some(cost)
}

fn pattern_route(
    grid: &Grid,
    cm: &CostModel,
    start: (usize, usize),
    sdir: usize,
    goal: (usize, usize),
    gdir: usize,
) -> Option<Vec<(usize, usize)>> {
    let (sx, sy) = start;
    let (gx, gy) = goal;
    let mut cands: Vec<Vec<(usize, usize)>> = Vec::new();
    if sx == gx || sy == gy {
        cands.push(vec![start, goal]);
    }
    cands.push(vec![start, (gx, sy), goal]);
    cands.push(vec![start, (sx, gy), goal]);
    let mut ycands: Vec<usize> = Vec::new();
    if sy != gy {
        let (a, b) = if sy < gy { (sy, gy) } else { (gy, sy) };
        let span = b - a;
        for frac in [0.25_f64, 0.5, 0.75] {
            ycands.push((a + (span as f64 * frac).round() as usize).min(b));
        }
        ycands.push(0);
        ycands.push(grid.ny - 1);
    }
    ycands.sort_unstable();
    ycands.dedup();
    for y in ycands {
        if y != sy && y != gy {
            cands.push(vec![start, (sx, y), (gx, y), goal]);
        }
    }
    let mut xcands: Vec<usize> = Vec::new();
    if sx != gx {
        let (a, b) = if sx < gx { (sx, gx) } else { (gx, sx) };
        let span = b - a;
        for frac in [0.25_f64, 0.5, 0.75] {
            xcands.push((a + (span as f64 * frac).round() as usize).min(b));
        }
        xcands.push(0);
        xcands.push(grid.nx - 1);
    }
    xcands.sort_unstable();
    xcands.dedup();
    for x in xcands {
        if x != sx && x != gx {
            cands.push(vec![start, (x, sy), (x, gy), goal]);
        }
    }
    for &ox in &[0usize, grid.nx - 1] {
        cands.push(vec![start, (ox, sy), (ox, gy), goal]);
    }
    for &oy in &[0usize, grid.ny - 1] {
        cands.push(vec![start, (sx, oy), (gx, oy), goal]);
    }
    let mut best: Option<(f64, Vec<(usize, usize)>)> = None;
    for cand in cands {
        if let Some(cost) = eval_index_path(grid, cm, sdir, gdir, &cand) {
            if best.as_ref().is_none_or(|(bc, _)| cost < *bc - 1e-9) {
                best = Some((cost, cand));
            }
        }
    }
    best.map(|x| x.1)
}

fn simplify_route(points: &[Point]) -> Vec<Point> {
    let mut pts: Vec<Point> = Vec::with_capacity(points.len());
    for &p in points {
        if pts.last().is_none_or(|q: &Point| q.distance(p) > 1e-9) {
            pts.push(p);
        }
    }
    if pts.len() < 3 {
        return pts;
    }
    let mut out: Vec<Point> = vec![pts[0]];
    for i in 1..pts.len() - 1 {
        let a = *out.last().unwrap();
        let b = pts[i];
        let c = pts[i + 1];
        let ab = b - a;
        let bc = c - b;
        let cross = ab.cross(bc).abs();
        let straight = cross <= 1e-9 * (ab.length() + bc.length()).max(1.0);
        let same_dir = ab.dot(bc) >= 0.0;
        if !(straight && same_dir) {
            out.push(b);
        }
    }
    out.push(*pts.last().unwrap());
    out
}

fn build_route(grid: &Grid, src: &Endpoint, tgt: &Endpoint, path: &[(usize, usize)]) -> Vec<Point> {
    let mut pts: Vec<Point> = Vec::with_capacity(path.len() + 4);
    pts.push(src.port);
    pts.push(src.stub);
    for &(gx, gy) in path {
        pts.push(Point::new(grid.xs[gx], grid.ys[gy]));
    }
    pts.push(tgt.stub);
    pts.push(tgt.port);
    simplify_route(&pts)
}

fn fallback_route(src: &Endpoint, tgt: &Endpoint) -> Vec<Point> {
    let pts = vec![
        src.port,
        src.stub,
        Point::new(tgt.stub.x, src.stub.y),
        tgt.stub,
        tgt.port,
    ];
    simplify_route(&pts)
}

fn search_bounds(
    grid: &Grid,
    src: &Endpoint,
    tgt: &Endpoint,
    graph: &Graph,
    ei: usize,
    cfg: &Cfg,
) -> (usize, usize, usize, usize) {
    let e = &graph.edges[ei];
    let s = graph.nodes[e.source].rect();
    let t = graph.nodes[e.target].rect();
    let minx = src
        .port
        .x
        .min(src.stub.x)
        .min(tgt.port.x)
        .min(tgt.stub.x)
        .min(s.left())
        .min(t.left());
    let maxx = src
        .port
        .x
        .max(src.stub.x)
        .max(tgt.port.x)
        .max(tgt.stub.x)
        .max(s.right())
        .max(t.right());
    let miny = src
        .port
        .y
        .min(src.stub.y)
        .min(tgt.port.y)
        .min(tgt.stub.y)
        .min(s.top())
        .min(t.top());
    let maxy = src
        .port
        .y
        .max(src.stub.y)
        .max(tgt.port.y)
        .max(tgt.stub.y)
        .max(s.bottom())
        .max(t.bottom());
    let pad = (cfg
        .h_gap
        .max(cfg.v_gap)
        .max(cfg.min_first + cfg.min_last + 20.0))
        * 1.5;
    let lo_x = minx - pad;
    let hi_x = maxx + pad;
    let lo_y = miny - pad;
    let hi_y = maxy + pad;
    let ix0 = grid.xs.partition_point(|&x| x < lo_x).saturating_sub(1);
    let ix1 = (grid.xs.partition_point(|&x| x <= hi_x) + 1).min(grid.nx);
    let iy0 = grid.ys.partition_point(|&y| y < lo_y).saturating_sub(1);
    let iy1 = (grid.ys.partition_point(|&y| y <= hi_y) + 1).min(grid.ny);
    let local_states = (ix1.saturating_sub(ix0)) * (iy1.saturating_sub(iy0));
    let full_states = grid.nx * grid.ny;
    if ix1 <= ix0 + 1 || iy1 <= iy0 + 1 || local_states * 2 > full_states * 3 / 2 {
        return (0, grid.nx, 0, grid.ny);
    }
    (ix0, ix1, iy0, iy1)
}

fn route_all(graph: &mut Graph, cfg: &Cfg, mode: Mode, placement: &Placement) {
    let ne = graph.edges.len();
    if ne == 0 {
        return;
    }
    let loop_routes = self_loop_routes(graph, cfg);
    for ei in 0..ne {
        if let Some(r) = &loop_routes[ei] {
            graph.edges[ei].route = r.clone();
        }
    }
    let plan = build_port_plan(graph, cfg, mode, &placement.layer_of);
    let mut keys: Vec<(f64, usize)> = (0..ne)
        .filter(|&ei| plan[ei].is_some())
        .map(|ei| {
            let e = &graph.edges[ei];
            let d = (graph.nodes[e.source].center - graph.nodes[e.target].center).length();
            (if d.is_finite() { d } else { 0.0 }, ei)
        })
        .collect();
    if keys.is_empty() {
        return;
    }
    keys.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let ids: Vec<usize> = keys.into_iter().map(|x| x.1).collect();
    let mut grid = build_grid(graph, &plan, cfg);
    let max_exp = if cfg.high_quality { 160_000 } else { 32_000 };
    // The weighted A* heuristic grows with graph size: small drawings get a
    // near-optimal search, larger drawings trade a little optimality for
    // speed.  Every result is compared against the fast pattern route and the
    // cheaper of the two is kept.
    let hw = (3.0 + graph.nodes.len() as f64 / 10.0).clamp(3.0, 12.0);
    let plain = CostModel {
        len_w: 1.0,
        bend: 0.0,
        cross: 0.0,
        near_w: 0.0,
        overlap_w: 0.0,
        space_ratio: 0.0,
        cx: 0.0,
        cy: 0.0,
    };
    for ei in ids {
        let Some((src, tgt)) = plan[ei] else { continue };
        let (Some(gsx), Some(gsy), Some(gtx), Some(gty)) = (
            grid.xi(src.stub.x),
            grid.yi(src.stub.y),
            grid.xi(tgt.stub.x),
            grid.yi(tgt.stub.y),
        ) else {
            let route = fallback_route(&src, &tgt);
            grid.mark_route(&route);
            graph.edges[ei].route = route;
            continue;
        };
        let start = (gsx, gsy);
        let goal = (gtx, gty);
        let sdir = src.side.dir();
        let gdir = (tgt.side.dir() + 2) % 4;
        let center = Point::new(
            (src.port.x + tgt.port.x) * 0.5,
            (src.port.y + tgt.port.y) * 0.5,
        );
        let cm = CostModel::from_cfg(cfg, center);
        let bounds = search_bounds(&grid, &src, &tgt, graph, ei, cfg);
        let full = (0, grid.nx, 0, grid.ny);

        // Fast pattern candidates: cheap, and a good fallback.  A* may find
        // a cheaper (fewer bends/crossings) path; the cheaper of the two wins.
        let pat = pattern_route(&grid, &cm, start, sdir, goal, gdir);
        let pat_cost = pat
            .as_ref()
            .and_then(|p| eval_index_path(&grid, &cm, sdir, gdir, p));
        let mut path: Option<Vec<(usize, usize)>> = if cfg.high_quality {
            let mut cand = astar_route(
                &mut grid, &cm, start, sdir, goal, gdir, bounds, max_exp, INF, hw,
            );
            if cand.is_none() {
                cand = astar_route(
                    &mut grid,
                    &cm,
                    start,
                    sdir,
                    goal,
                    gdir,
                    full,
                    max_exp * 2,
                    INF,
                    hw,
                );
            }
            match cand {
                Some(p) => {
                    let pc = eval_index_path(&grid, &cm, sdir, gdir, &p).unwrap_or(INF);
                    if let (Some(pp), Some(patc)) = (&pat, pat_cost) {
                        Some(if patc + 1e-9 < pc { pp.clone() } else { p })
                    } else {
                        Some(p)
                    }
                }
                None => pat.clone(),
            }
        } else {
            let mut p = pat.clone();
            if p.is_none() {
                p = astar_route(
                    &mut grid, &cm, start, sdir, goal, gdir, bounds, 48_000, INF, 3.0,
                );
            }
            if p.is_none() {
                p = astar_route(
                    &mut grid, &cm, start, sdir, goal, gdir, full, 96_000, INF, 3.0,
                );
            }
            p
        };
        if path.is_none() {
            // Safety net: a cost-free search only minimises length and almost
            // never fails; it may produce more bends but always a valid route.
            path = astar_route(
                &mut grid, &plain, start, sdir, goal, gdir, full, 400_000, INF, 1.0,
            );
        }
        if path.is_none() {
            path = pat;
        }
        let route = match path {
            Some(p) => build_route(&grid, &src, &tgt, &p),
            None => fallback_route(&src, &tgt),
        };
        grid.mark_route(&route);
        graph.edges[ei].route = route;
    }
}

fn translate_to_margin(graph: &mut Graph, margin: f64, grid: bool, gs: f64) {
    let mut minx = INF;
    let mut miny = INF;
    for n in &graph.nodes {
        let r = n.rect();
        minx = minx.min(r.left());
        miny = miny.min(r.top());
    }
    for e in &graph.edges {
        for p in &e.route {
            minx = minx.min(p.x);
            miny = miny.min(p.y);
        }
    }
    if !minx.is_finite() || !miny.is_finite() {
        return;
    }
    let mut dx = margin - minx;
    let mut dy = margin - miny;
    if grid {
        // Keep node centres on grid points: only translate by grid multiples.
        dx = (dx / gs).round() * gs;
        dy = (dy / gs).round() * gs;
    }
    if dx.abs() > 1e-9 || dy.abs() > 1e-9 {
        graph.translate(Point::new(dx, dy));
    }
}
