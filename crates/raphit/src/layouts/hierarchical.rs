//! Hierarchical layered layout, including incremental placement from a sketch.
//!
//! A self-contained Sugiyama-style layered layout engine.  The pipeline is
//!
//! 1. **Cycle removal** — greedy feedback-arc set (Eades–Lin–Smyth) on the
//!    directed edges; undirected edges are oriented freely.  `from_sketch` /
//!    incremental runs orient edges by the sketch order instead.
//! 2. **Layer assignment** — longest-path (`Topmost`), longest-path plus
//!    tight-tree cut shifts (`TightTree`), greedy median / tight-component
//!    improvement (`Optimal`, a network-simplex style edge-length
//!    minimisation), undirected BFS distance (`Bfs`) and sketch clustering
//!    (`FromSketch`).  `same_layer` equality constraints (used by Flowchart)
//!    are contracted first; a constraint that would create a cycle in the
//!    contracted graph is dropped (the target simply falls back to a later
//!    layer).
//! 3. **Crossing reduction** — long edges are split by dummy vertices; several
//!    deterministic barycenter / median sweeps interleaved with adjacent
//!    transpositions, restarted with seeded random orders, keeping the best
//!    ordering (Fenwick-tree crossing count).
//! 4. **Coordinate assignment** — per-layer weighted isotonic regression
//!    (pool-adjacent-violators) pulling nodes toward the median of their
//!    neighbours while guaranteeing variable-size, non-overlapping placement.
//!    Optional per-layer symmetry balancing, optional grid snapping, and
//!    top/center/bottom layer alignment.
//! 5. **Edge routing** — layer-respecting orthogonal channels.  Horizontal
//!    segments live on separate tracks in the gaps between layers, vertical
//!    segments use dummy-vertex lanes (guaranteed clear of nodes).  Back
//!    edges are routed around the left/right side on dedicated lanes; flat
//!    edges are routed directly between adjacent nodes or through a gap
//!    channel; self-loops leave and re-enter the side of the node.  The
//!    orthogonal route is post-processed for the `Polyline`, `Octilinear`
//!    and `Curved` routing styles.  `automatic_edge_grouping` /
//!    `automatic_bus_routing` share a port and a track for sibling edges.
//! 6. **Components** — disconnected components are laid out independently
//!    and packed using `ComponentStyle` (shelf packers / circle packings).
//!
//! The module also exposes the internal [`LayeredSettings`] /
//! [`layout_layered`] API used by `flowchart` (layer/ordering constraints,
//! flat edges, in-edge grouping) and by `sbgn` (recursive cluster layout).
//!
//! Limitations (deliberate): the `Optimal` layer assignment is a
//! local-improvement heuristic rather than an exact network-simplex solver,
//! and horizontal coordinates are assigned by weighted isotonic regression
//! rather than by Brandes–Köpf alignment.  The result still provides the
//! structural guarantees (minimal edge length close to optimal, no overlaps,
//! orthogonal obstacle-free routes, deterministic output).
//! `automatic_bus_routing` is a lightweight shared-trunk variant rather than a
//! full grid-component planner, and labels are accounted for in spacing but
//! never allowed to change the route topology.

use crate::errors::LayoutResult;
use crate::geometry::{clip_segment_to_rects, segment_intersects_rect_interior, Point, Rect};
use crate::graph::{point_at_fraction, Graph};
use crate::options::{Alignment, ComponentStyle, LayerAssignment, LayoutOptions, RoutingStyle};
use crate::rng::Rng;
use crate::validation;
use std::collections::{BTreeMap, VecDeque};

// ---------------------------------------------------------------------------
// Internal configuration shared with flowchart.rs and sbgn.rs
// ---------------------------------------------------------------------------

/// Side (in canonical top-to-bottom coordinates) on which a flat branch
/// target is placed relative to its decision node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum OrderSide {
    Left,
    Right,
}

/// Settings for the layered engine.  `from_options` maps the public
/// `LayoutOptions`; domain layouts clone and override individual fields.
#[derive(Clone, Debug)]
#[allow(dead_code)]
pub(crate) struct LayeredSettings {
    pub routing: RoutingStyle,
    pub layer_assignment: LayerAssignment,
    pub symmetric_placement: bool,
    pub layout_components_separately: bool,
    pub component_arrangement: ComponentStyle,
    pub backloop_routing: bool,
    pub automatic_edge_grouping: bool,
    pub automatic_bus_routing: bool,
    pub consider_edge_direction: bool,
    pub layer_alignment: Alignment,
    pub min_first_segment_length: f64,
    pub min_last_segment_length: f64,
    pub min_edge_length: f64,
    pub min_edge_distance: f64,
    pub grid: bool,
    pub grid_spacing: f64,
    pub from_sketch: bool,
    pub straighten_chains: bool,
    pub consider_node_labels: bool,
    pub edge_labeling: bool,
    pub crossing_minimization_rounds: usize,
    pub coordinate_iterations: usize,
    pub randomization_rounds: usize,
    /// Minimum horizontal gap between adjacent items in a layer (and between
    /// a dummy lane and the nodes of a layer).
    pub node_gap: f64,
    /// Minimum gap between two consecutive layer bands.
    pub layer_gap: f64,
    /// Clearance between an edge and unrelated nodes.
    pub edge_clearance: f64,
    /// Gap between independently laid out components.
    pub component_spacing: f64,
    pub seed: u64,
    /// Same-layer equality constraints (node index pairs).  Feasible pairs are
    /// contracted before layer assignment.
    pub same_layer: Vec<(usize, usize)>,
    /// `(anchor, target)`: move `target` to the anchor's in-layer index.
    pub align_hints: Vec<(usize, usize)>,
    /// `(anchor, target, side)`: insert a same-layer target next to its
    /// anchor on the given side.
    pub adjacency_hints: Vec<(usize, usize, OrderSide)>,
    /// Group outgoing forward edges per target layer when at least this many
    /// share a source node and target layer.
    pub out_group_min: Option<usize>,
    /// Group incoming forward edges per source layer when at least this many
    /// share a target node and source layer.
    pub in_group_min: Option<usize>,
    pub incremental: bool,
    pub selected_only: bool,
    pub route_edges: bool,
}

/// Domain-separation constants for deterministic randomisation.
const DOMAIN_ORDER: u64 = 0x4f52_4445_522d_4849; // "ORDER-HI"
const DOMAIN_MEDIAN: u64 = 0x4d45_4449_414e_4849; // "MEDIAN-HI"

impl LayeredSettings {
    pub(crate) fn from_options(options: &LayoutOptions) -> Self {
        let h = &options.hierarchical;
        let mut s = Self {
            routing: h.routing,
            layer_assignment: h.layer_assignment,
            symmetric_placement: h.symmetric_placement,
            layout_components_separately: h.layout_components_separately,
            component_arrangement: h.component_arrangement,
            backloop_routing: h.backloop_routing,
            automatic_edge_grouping: h.automatic_edge_grouping,
            automatic_bus_routing: h.automatic_bus_routing,
            consider_edge_direction: h.consider_edge_direction,
            layer_alignment: h.layer_alignment,
            min_first_segment_length: nonneg(h.min_first_segment_length, 15.0),
            min_last_segment_length: nonneg(h.min_last_segment_length, 15.0),
            min_edge_length: nonneg(h.min_edge_length, 20.0),
            min_edge_distance: nonneg(h.min_edge_distance, 10.0),
            grid: h.grid,
            grid_spacing: nonneg(h.grid_spacing, 20.0).max(1.0),
            from_sketch: h.from_sketch || h.incremental,
            straighten_chains: h.straighten_chains,
            consider_node_labels: h.consider_node_labels,
            edge_labeling: h.edge_labeling,
            crossing_minimization_rounds: h.crossing_minimization_rounds,
            coordinate_iterations: h.coordinate_iterations,
            randomization_rounds: h.randomization_rounds,
            node_gap: nonneg(options.node_distance, 30.0),
            layer_gap: nonneg(options.layer_distance, 50.0),
            edge_clearance: nonneg(options.edge_distance, 15.0),
            component_spacing: nonneg(options.component_spacing, 40.0),
            seed: options.seed,
            same_layer: Vec::new(),
            align_hints: Vec::new(),
            adjacency_hints: Vec::new(),
            out_group_min: None,
            in_group_min: None,
            incremental: h.incremental,
            selected_only: h.selected_only,
            route_edges: true,
        };
        if h.automatic_bus_routing {
            s.out_group_min = Some(3);
            s.in_group_min = Some(3);
        } else if h.automatic_edge_grouping {
            s.out_group_min = Some(2);
            s.in_group_min = Some(2);
        }
        s
    }

    fn effective_node_gap(&self) -> f64 {
        self.node_gap
            .max(self.min_edge_distance)
            .max(self.edge_clearance)
            .max(1.0)
    }

    fn margin(&self) -> f64 {
        self.edge_clearance
            .max(self.min_first_segment_length)
            .max(self.min_last_segment_length)
            .max(0.0)
    }

    fn track_gap(&self) -> f64 {
        self.min_edge_distance.max(2.0)
    }

    fn base_gap(&self) -> f64 {
        self.layer_gap
            .max(self.min_edge_length)
            .max(2.0 * self.margin())
            .max(1.0)
    }
}

fn nonneg(value: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value.max(0.0)
    } else {
        fallback
    }
}

fn finite_or(value: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value
    } else {
        fallback
    }
}

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/// Apply the Hierarchical layout, including incremental placement from a sketch.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let settings = LayeredSettings::from_options(options);
    layout_layered(graph, options, &settings)
}

/// Core layered layout used by `hierarchical`, `flowchart` and `sbgn`.
///
/// `options` is only consulted for selection (`selected_nodes`); all
/// geometric behaviour comes from `settings`.
pub(crate) fn layout_layered(
    graph: &mut Graph,
    options: &LayoutOptions,
    settings: &LayeredSettings,
) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let mut selected = vec![false; n];
    for &s in &options.selected_nodes {
        if s < n {
            selected[s] = true;
        }
    }
    let any_selected = selected.iter().any(|&b| b);
    let all_selected = selected.iter().all(|&b| b);
    let incremental =
        (settings.incremental || settings.selected_only) && any_selected && !all_selected;

    if incremental {
        let backup = graph.clone();
        let anchors: Vec<Option<f64>> = (0..n)
            .map(|i| {
                if selected[i] {
                    None
                } else {
                    Some(graph.nodes[i].center.x)
                }
            })
            .collect();
        let unselected: Vec<usize> = (0..n).filter(|&i| !selected[i]).collect();
        let before = centroid(graph, &unselected);
        layout_single(graph, settings, &anchors, &selected)?;
        let after = centroid(graph, &unselected);
        graph.translate(Point::new(before.x - after.x, before.y - after.y));
        let clean = validation::structural_issues(graph, 0.75).is_empty()
            && graph.nodes.iter().all(|nd| nd.center.is_finite());
        if !clean {
            // Safety net: never trade structural validity for incremental
            // stability.  Fall back to a fresh layered layout.
            *graph = backup;
            let anchors = vec![None; n];
            let mut relaxed = settings.clone();
            relaxed.from_sketch = false;
            layout_single(graph, &relaxed, &anchors, &selected)?;
        }
        return Ok(());
    }

    let components = graph.connected_components();
    if settings.layout_components_separately && components.len() > 1 {
        layout_components(graph, settings, &selected)?;
    } else {
        let anchors = vec![None; n];
        layout_single(graph, settings, &anchors, &selected)?;
    }
    Ok(())
}

fn centroid(graph: &Graph, nodes: &[usize]) -> Point {
    if nodes.is_empty() {
        return Point::ZERO;
    }
    let mut sum = Point::ZERO;
    for &i in nodes {
        sum += graph.nodes[i].center;
    }
    sum / nodes.len() as f64
}

// ---------------------------------------------------------------------------
// Small utility types
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct UnionFind {
    parent: Vec<usize>,
    rank: Vec<u8>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
            rank: vec![0; n],
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) -> bool {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return false;
        }
        if self.rank[ra] < self.rank[rb] {
            self.parent[ra] = rb;
        } else if self.rank[ra] > self.rank[rb] {
            self.parent[rb] = ra;
        } else {
            self.parent[rb] = ra;
            self.rank[ra] += 1;
        }
        true
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum ChannelRef {
    Top,
    Gap(usize),
    Bottom,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EdgeClass {
    Internal,
    SelfLoop,
    Forward,
    Back,
    Flat,
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
struct Transition {
    edge: usize,
    x_from: f64,
    x_to: f64,
    bus: Option<(usize, u8, usize)>,
    track: usize,
}

/// Everything the routing stage needs after ordering and x assignment.
#[allow(dead_code)]
struct Arrangement {
    node_layer: Vec<usize>,
    layers: usize,
    item_layer: Vec<usize>,
    item_node: Vec<Option<usize>>,
    item_edge: Vec<usize>,
    chains: Vec<Vec<usize>>,
    orders: Vec<Vec<usize>>,
    x: Vec<f64>,
    class: Vec<EdgeClass>,
    half_w_nodes: Vec<f64>,
    half_h_nodes: Vec<f64>,
    pos_item: Vec<usize>,
}

// ---------------------------------------------------------------------------
// Single-graph pipeline
// ---------------------------------------------------------------------------

fn layout_single(
    graph: &mut Graph,
    settings: &LayeredSettings,
    anchors: &[Option<f64>],
    selected: &[bool],
) -> LayoutResult<()> {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    if n == 0 {
        return Ok(());
    }
    let any_anchor = anchors.iter().any(|a| a.is_some());
    let sketch_mode = settings.from_sketch
        || settings.layer_assignment == LayerAssignment::FromSketch
        || any_anchor;
    let orig_centers: Vec<Point> = graph.nodes.iter().map(|nd| nd.center).collect();

    let mut nw = vec![1.0f64; n];
    let mut nh = vec![1.0f64; n];
    for i in 0..n {
        nw[i] = finite_or(graph.nodes[i].width, 80.0).max(1.0);
        nh[i] = finite_or(graph.nodes[i].height, 40.0).max(1.0);
    }
    let (half_w_nodes, half_h_nodes) =
        node_slot_extents(graph, &nw, &nh, settings.consider_node_labels);

    let mut valid = vec![false; m];
    for e in 0..m {
        let ed = &graph.edges[e];
        valid[e] = ed.source < n && ed.target < n;
    }

    // ---- 1. cycle removal -------------------------------------------------
    let dag_dir = orient_edges(graph, &valid, settings, sketch_mode, &orig_centers);
    let dag_edges: Vec<(usize, usize)> = dag_dir.iter().filter_map(|d| *d).collect();

    // ---- 2. layer assignment ----------------------------------------------
    let (group_of, gcount) = contract_same_layer(n, &dag_edges, &settings.same_layer);
    let group_edges = aggregate_group_edges(&dag_edges, &group_of, gcount);
    let sketch_node_layers = if sketch_mode {
        Some(compute_sketch_layers(&orig_centers, &nh))
    } else {
        None
    };
    let sketch_group_layers = sketch_node_layers.as_ref().map(|sl| {
        let mut gl = vec![0usize; gcount];
        for i in 0..n {
            let g = group_of[i];
            gl[g] = gl[g].max(sl[i]);
        }
        gl
    });
    let any_selected = selected.iter().any(|&b| b);
    let selected_groups = if any_selected {
        let mut sg = vec![false; gcount];
        for i in 0..n {
            if selected[i] {
                sg[group_of[i]] = true;
            }
        }
        sg
    } else {
        vec![false; gcount]
    };
    let policy = if sketch_mode {
        LayerAssignment::FromSketch
    } else {
        settings.layer_assignment
    };
    let group_layer = assign_group_layers(
        gcount,
        &group_edges,
        policy,
        sketch_group_layers.as_deref(),
        &selected_groups,
    );
    let mut node_layer: Vec<usize> = (0..n).map(|i| group_layer[group_of[i]]).collect();
    let layers = compress_layers(&mut node_layer);

    // ---- 3. classify edges, build items and dummy chains -------------------
    let mut class = vec![EdgeClass::Internal; m];
    for e in 0..m {
        if !valid[e] {
            continue;
        }
        let s = graph.edges[e].source;
        let t = graph.edges[e].target;
        class[e] = if s == t {
            EdgeClass::SelfLoop
        } else if node_layer[s] < node_layer[t] {
            EdgeClass::Forward
        } else if node_layer[s] > node_layer[t] {
            EdgeClass::Back
        } else {
            EdgeClass::Flat
        };
    }

    let mut item_layer: Vec<usize> = node_layer.clone();
    let mut item_node: Vec<Option<usize>> = (0..n).map(Some).collect();
    let mut item_edge: Vec<usize> = vec![usize::MAX; n];
    let mut half_w_item: Vec<f64> = half_w_nodes.clone();
    let mut chains: Vec<Vec<usize>> = vec![Vec::new(); m];
    for e in 0..m {
        if class[e] != EdgeClass::Forward {
            continue;
        }
        let s = graph.edges[e].source;
        let t = graph.edges[e].target;
        let mut chain = vec![s];
        for l in (node_layer[s] + 1)..node_layer[t] {
            let id = item_layer.len();
            item_layer.push(l);
            item_node.push(None);
            item_edge.push(e);
            half_w_item.push(0.0);
            chain.push(id);
        }
        chain.push(t);
        chains[e] = chain;
    }
    let item_count = item_layer.len();
    let mut up: Vec<Vec<usize>> = vec![Vec::new(); item_count];
    let mut down: Vec<Vec<usize>> = vec![Vec::new(); item_count];
    for e in 0..m {
        if class[e] != EdgeClass::Forward {
            continue;
        }
        for w in chains[e].windows(2) {
            down[w[0]].push(w[1]);
            up[w[1]].push(w[0]);
        }
    }

    // ---- 4. initial ordering + crossing minimisation -----------------------
    let mut orders: Vec<Vec<usize>> = vec![Vec::new(); layers];
    for it in 0..item_count {
        orders[item_layer[it]].push(it);
    }
    if sketch_mode {
        let key = |it: usize| -> f64 {
            if let Some(node) = item_node[it] {
                orig_centers[node].x
            } else {
                let e = item_edge[it];
                let s = graph.edges[e].source;
                let t = graph.edges[e].target;
                let ls = node_layer[s];
                let lt = node_layer[t];
                let frac = if lt > ls {
                    (item_layer[it].saturating_sub(ls)) as f64 / (lt - ls) as f64
                } else {
                    0.5
                };
                orig_centers[s].x + (orig_centers[t].x - orig_centers[s].x) * frac
            }
        };
        for layer in orders.iter_mut() {
            layer.sort_by(|&a, &b| key(a).total_cmp(&key(b)).then_with(|| a.cmp(&b)));
        }
    }
    minimize_crossings(
        &mut orders,
        &up,
        &down,
        item_count,
        layers,
        settings,
        &item_node,
    );

    // ---- 5. domain ordering hints -----------------------------------------
    apply_order_hints(&mut orders, &item_layer, settings);

    let mut pos_item = vec![0usize; item_count];
    for layer in &orders {
        for (i, &it) in layer.iter().enumerate() {
            pos_item[it] = i;
        }
    }

    // ---- 6. x coordinate assignment ---------------------------------------
    let hgap = settings.effective_node_gap();
    let grid = if settings.grid && settings.grid_spacing > 0.0 && settings.grid_spacing.is_finite()
    {
        Some(settings.grid_spacing)
    } else {
        None
    };
    let base_iters = settings.coordinate_iterations.clamp(1, 40);
    let iterations = if item_count > 4000 {
        base_iters.min(6)
    } else if item_count > 2000 {
        base_iters.min(12)
    } else {
        base_iters
    };
    let x = assign_x_positions(
        &orders,
        &item_layer,
        &half_w_item,
        &up,
        &down,
        hgap,
        iterations,
        settings.symmetric_placement,
        grid,
        anchors,
    );

    let arrangement = Arrangement {
        node_layer,
        layers,
        item_layer,
        item_node,
        item_edge,
        chains,
        orders,
        x,
        class,
        half_w_nodes,
        half_h_nodes,
        pos_item,
    };

    // ---- 7. y coordinates + edge routes -----------------------------------
    let (routes, node_y) = route_all(graph, settings, &arrangement, &nw, &nh);
    for i in 0..n {
        graph.nodes[i].center = Point::new(arrangement.x[i], node_y[i]);
    }
    for e in 0..m {
        if valid[e] {
            graph.edges[e].route = routes[e].clone();
        }
    }

    // ---- 8. edge labels ----------------------------------------------------
    if settings.edge_labeling {
        place_edge_labels(graph, &routes);
    }

    // ---- 9. normalise origin ----------------------------------------------
    // With grid snapping enabled the translation must itself be a multiple of
    // the grid spacing, otherwise the snapped node coordinates would be
    // shifted off the grid again.
    let bounds = graph_bounds_all(graph);
    if bounds.width.is_finite() && bounds.height.is_finite() {
        let (mut tx, mut ty) = (-bounds.x, -bounds.y);
        if settings.grid && settings.grid_spacing > 0.0 && settings.grid_spacing.is_finite() {
            let sp = settings.grid_spacing;
            tx = -(bounds.x / sp).floor() * sp;
            ty = -(bounds.y / sp).floor() * sp;
        }
        graph.translate(Point::new(tx, ty));
    }
    Ok(())
}

fn node_slot_extents(
    graph: &Graph,
    nw: &[f64],
    nh: &[f64],
    consider_labels: bool,
) -> (Vec<f64>, Vec<f64>) {
    let n = graph.nodes.len();
    let mut hw = vec![0.0f64; n];
    let mut hh = vec![0.0f64; n];
    for i in 0..n {
        let mut w = nw[i] * 0.5;
        let mut h = nh[i] * 0.5;
        if consider_labels {
            for l in &graph.nodes[i].labels {
                let lw = finite_or(l.width, 0.0).abs() * 0.5;
                let lh = finite_or(l.height, 0.0).abs() * 0.5;
                let dx = finite_or(l.dx, 0.0);
                let dy = finite_or(l.dy, 0.0);
                w = w.max(dx.abs() + lw);
                h = h.max(dy.abs() + lh);
            }
        }
        hw[i] = w;
        hh[i] = h;
    }
    (hw, hh)
}

// ---------------------------------------------------------------------------
// Cycle removal / edge orientation
// ---------------------------------------------------------------------------

/// Orient every non-self edge so the result is acyclic.  Returns the
/// `(upper, lower)` pair used for ranking per edge index.  `None` for
/// invalid/self-loop edges.
fn orient_edges(
    graph: &Graph,
    valid: &[bool],
    settings: &LayeredSettings,
    sketch_mode: bool,
    centers: &[Point],
) -> Vec<Option<(usize, usize)>> {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    let _ = (sketch_mode, centers);
    let mut out: Vec<Option<(usize, usize)>> = vec![None; m];
    let mut fixed: Vec<(usize, usize)> = Vec::new();
    for e in 0..m {
        if !valid[e] {
            continue;
        }
        let s = graph.edges[e].source;
        let t = graph.edges[e].target;
        if s == t {
            continue;
        }
        let flexible = settings.consider_edge_direction && !graph.edges[e].directed;
        if !flexible {
            fixed.push((s, t));
        }
    }
    let mut out_adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut in_adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut out_deg = vec![0usize; n];
    let mut in_deg = vec![0usize; n];
    for &(u, v) in &fixed {
        out_adj[u].push(v);
        in_adj[v].push(u);
        out_deg[u] += 1;
        in_deg[v] += 1;
    }

    // Eades–Lin–Smyth greedy feedback-arc heuristic.
    let mut alive = vec![true; n];
    let mut s1: Vec<usize> = Vec::new();
    let mut s2: Vec<usize> = Vec::new();
    let mut remaining = n;
    let mut guard = 0usize;
    while remaining > 0 && guard <= n + 2 {
        guard += 1;
        let mut progressed = true;
        while progressed {
            progressed = false;
            for i in 0..n {
                if alive[i] && out_deg[i] == 0 {
                    alive[i] = false;
                    remaining -= 1;
                    s2.push(i);
                    for &p in &in_adj[i] {
                        if alive[p] {
                            out_deg[p] = out_deg[p].saturating_sub(1);
                        }
                    }
                    progressed = true;
                }
            }
            for i in 0..n {
                if alive[i] && in_deg[i] == 0 {
                    alive[i] = false;
                    remaining -= 1;
                    s1.push(i);
                    for &q in &out_adj[i] {
                        if alive[q] {
                            in_deg[q] = in_deg[q].saturating_sub(1);
                        }
                    }
                    progressed = true;
                }
            }
        }
        if remaining == 0 {
            break;
        }
        let mut best = usize::MAX;
        let mut best_val = isize::MIN;
        for i in 0..n {
            if alive[i] {
                let v = out_deg[i] as isize - in_deg[i] as isize;
                if v > best_val {
                    best_val = v;
                    best = i;
                }
            }
        }
        if best == usize::MAX {
            break;
        }
        alive[best] = false;
        remaining -= 1;
        s1.push(best);
        for &q in &out_adj[best] {
            if alive[q] {
                in_deg[q] = in_deg[q].saturating_sub(1);
            }
        }
        for &p in &in_adj[best] {
            if alive[p] {
                out_deg[p] = out_deg[p].saturating_sub(1);
            }
        }
    }
    // Any node not placed by the loop (defensive) goes at the end.
    if remaining > 0 {
        for i in 0..n {
            if alive[i] {
                s1.push(i);
            }
        }
    }
    let mut order = s1;
    order.extend(s2.iter().rev().copied());
    let mut pos = vec![0usize; n];
    for (i, &v) in order.iter().enumerate() {
        pos[v] = i;
    }
    for e in 0..m {
        if !valid[e] {
            continue;
        }
        let s = graph.edges[e].source;
        let t = graph.edges[e].target;
        if s == t {
            continue;
        }
        out[e] = if pos[s] <= pos[t] {
            Some((s, t))
        } else {
            Some((t, s))
        };
    }
    out
}

// ---------------------------------------------------------------------------
// Layer assignment
// ---------------------------------------------------------------------------

fn contract_same_layer(
    n: usize,
    dag: &[(usize, usize)],
    pairs: &[(usize, usize)],
) -> (Vec<usize>, usize) {
    let mut uf = UnionFind::new(n);
    for &(a, b) in pairs {
        if a >= n || b >= n || a == b {
            continue;
        }
        if uf.find(a) == uf.find(b) {
            continue;
        }
        let snapshot = uf.clone();
        uf.union(a, b);
        if !acyclic_after_contraction(n, dag, &mut uf) {
            uf = snapshot;
        }
    }
    let mut ids: BTreeMap<usize, usize> = BTreeMap::new();
    let mut group_of = vec![0usize; n];
    for i in 0..n {
        let r = uf.find(i);
        let len = ids.len();
        let g = *ids.entry(r).or_insert(len);
        group_of[i] = g;
    }
    (group_of, ids.len())
}

fn acyclic_after_contraction(n: usize, dag: &[(usize, usize)], uf: &mut UnionFind) -> bool {
    let mut ids: BTreeMap<usize, usize> = BTreeMap::new();
    let mut gid = vec![0usize; n];
    for i in 0..n {
        let r = uf.find(i);
        let len = ids.len();
        gid[i] = *ids.entry(r).or_insert(len);
    }
    let g = ids.len();
    let mut indeg = vec![0usize; g];
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); g];
    for &(u, v) in dag {
        let a = gid[u];
        let b = gid[v];
        if a != b {
            adj[a].push(b);
            indeg[b] += 1;
        }
    }
    let mut queue: VecDeque<usize> = (0..g).filter(|&i| indeg[i] == 0).collect();
    let mut seen = 0usize;
    while let Some(u) = queue.pop_front() {
        seen += 1;
        for &v in &adj[u] {
            indeg[v] -= 1;
            if indeg[v] == 0 {
                queue.push_back(v);
            }
        }
    }
    seen == g
}

fn aggregate_group_edges(
    dag: &[(usize, usize)],
    group_of: &[usize],
    gcount: usize,
) -> Vec<(usize, usize, f64)> {
    let mut agg: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    for &(u, v) in dag {
        let a = group_of[u];
        let b = group_of[v];
        if a != b {
            *agg.entry((a, b)).or_insert(0.0) += 1.0;
        }
    }
    let mut out = vec![(0usize, 0usize, 0.0f64); gcount]; // placeholder to keep gcount used
    out.clear();
    out.extend(agg.into_iter().map(|((a, b), w)| (a, b, w)));
    out
}

fn compute_sketch_layers(centers: &[Point], heights: &[f64]) -> Vec<usize> {
    let n = centers.len();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        let ta = centers[a].y - heights[a] * 0.5;
        let tb = centers[b].y - heights[b] * 0.5;
        let ba = centers[a].y + heights[a] * 0.5;
        let bb = centers[b].y + heights[b] * 0.5;
        ta.total_cmp(&tb)
            .then_with(|| ba.total_cmp(&bb))
            .then_with(|| a.cmp(&b))
    });
    let halo = 4.0;
    let mut layer = vec![0usize; n];
    let mut cur = 0usize;
    let mut lo = 0.0f64;
    let mut hi = 0.0f64;
    let mut first = true;
    for &i in &order {
        let top = centers[i].y - heights[i] * 0.5 - halo;
        let bot = centers[i].y + heights[i] * 0.5 + halo;
        if first {
            layer[i] = 0;
            lo = top;
            hi = bot;
            first = false;
        } else {
            let nlo = lo.max(top);
            let nhi = hi.min(bot);
            if nlo <= nhi + 1e-9 {
                layer[i] = cur;
                lo = nlo;
                hi = nhi;
            } else {
                cur += 1;
                layer[i] = cur;
                lo = top;
                hi = bot;
            }
        }
    }
    layer
}

fn compress_layers(layer: &mut [usize]) -> usize {
    if layer.is_empty() {
        return 0;
    }
    let mut used: Vec<usize> = layer.to_vec();
    used.sort_unstable();
    used.dedup();
    let map: BTreeMap<usize, usize> = used.iter().enumerate().map(|(i, &v)| (v, i)).collect();
    for l in layer.iter_mut() {
        *l = map[l];
    }
    used.len()
}

fn topological_order(gcount: usize, succs: &[Vec<(usize, f64)>]) -> Vec<usize> {
    let mut indeg = vec![0usize; gcount];
    for u in 0..gcount {
        for &(v, _) in &succs[u] {
            indeg[v] += 1;
        }
    }
    let mut queue: VecDeque<usize> = (0..gcount).filter(|&i| indeg[i] == 0).collect();
    let mut order = Vec::with_capacity(gcount);
    while let Some(u) = queue.pop_front() {
        order.push(u);
        for &(v, _) in &succs[u] {
            indeg[v] -= 1;
            if indeg[v] == 0 {
                queue.push_back(v);
            }
        }
    }
    if order.len() < gcount {
        for i in 0..gcount {
            if !order.contains(&i) {
                order.push(i);
            }
        }
    }
    order
}

fn assign_group_layers(
    gcount: usize,
    edges: &[(usize, usize, f64)],
    policy: LayerAssignment,
    sketch: Option<&[usize]>,
    selected: &[bool],
) -> Vec<usize> {
    if gcount == 0 {
        return Vec::new();
    }
    let mut preds: Vec<Vec<(usize, f64)>> = vec![Vec::new(); gcount];
    let mut succs: Vec<Vec<(usize, f64)>> = vec![Vec::new(); gcount];
    let mut undirected: Vec<Vec<usize>> = vec![Vec::new(); gcount];
    for &(u, v, w) in edges {
        if u == v {
            continue;
        }
        succs[u].push((v, w));
        preds[v].push((u, w));
        undirected[u].push(v);
        undirected[v].push(u);
    }
    let topo = topological_order(gcount, &succs);

    match policy {
        LayerAssignment::FromSketch => {
            let mut layer = match sketch {
                Some(s) if s.len() == gcount => s.to_vec(),
                _ => vec![0usize; gcount],
            };
            // Repair against the DAG: every edge must point strictly downward.
            for &u in &topo {
                for &(v, _) in &succs[u] {
                    if layer[v] <= layer[u] {
                        layer[v] = layer[u] + 1;
                    }
                }
            }
            layer
        }
        LayerAssignment::Bfs => {
            let mut layer = vec![usize::MAX; gcount];
            let mut queue: VecDeque<usize> = VecDeque::new();
            let any_selected = selected.iter().any(|&b| b);
            if any_selected {
                for g in 0..gcount {
                    if selected[g] {
                        layer[g] = 0;
                        queue.push_back(g);
                    }
                }
            } else {
                for g in 0..gcount {
                    if preds[g].is_empty() {
                        layer[g] = 0;
                        queue.push_back(g);
                    }
                }
            }
            let bfs = |queue: &mut VecDeque<usize>, layer: &mut Vec<usize>| {
                while let Some(u) = queue.pop_front() {
                    let d = layer[u];
                    for &v in &undirected[u] {
                        if layer[v] == usize::MAX {
                            layer[v] = d + 1;
                            queue.push_back(v);
                        }
                    }
                }
            };
            bfs(&mut queue, &mut layer);
            // Any component not reached from the seeds starts at layer 0.
            for start in 0..gcount {
                if layer[start] == usize::MAX {
                    layer[start] = 0;
                    queue.push_back(start);
                    bfs(&mut queue, &mut layer);
                }
            }
            layer
        }
        LayerAssignment::Topmost => topmost_layers(gcount, &succs, &topo),
        LayerAssignment::TightTree => {
            let mut layer = topmost_layers(gcount, &succs, &topo);
            improve_tight_components(&mut layer, &preds, &succs, 256);
            layer
        }
        LayerAssignment::Optimal => {
            let mut layer = topmost_layers(gcount, &succs, &topo);
            let mut changed_any = false;
            for _ in 0..40 {
                let mut changed = false;
                for pass in 0..2 {
                    for idx in 0..topo.len() {
                        let v = if pass == 0 {
                            topo[idx]
                        } else {
                            topo[topo.len() - 1 - idx]
                        };
                        if median_move(v, &mut layer, &preds, &succs) {
                            changed = true;
                        }
                    }
                }
                if improve_tight_components(&mut layer, &preds, &succs, 256) {
                    changed = true;
                }
                if changed {
                    changed_any = true;
                } else {
                    break;
                }
            }
            let _ = changed_any;
            layer
        }
    }
}

fn topmost_layers(gcount: usize, succs: &[Vec<(usize, f64)>], topo: &[usize]) -> Vec<usize> {
    let mut layer = vec![0usize; gcount];
    for &u in topo {
        let lu = layer[u];
        for &(v, _) in &succs[u] {
            if layer[v] < lu + 1 {
                layer[v] = lu + 1;
            }
        }
    }
    layer
}

fn weighted_median(values: &[(usize, f64)]) -> Option<usize> {
    if values.is_empty() {
        return None;
    }
    let mut sorted: Vec<(usize, f64)> = values.iter().filter(|(_, w)| *w > 0.0).copied().collect();
    if sorted.is_empty() {
        return Some(values[0].0);
    }
    sorted.sort_by_key(|&(l, _)| l);
    let total: f64 = sorted.iter().map(|&(_, w)| w).sum();
    let mut acc = 0.0;
    for &(l, w) in &sorted {
        acc += w;
        if acc >= total * 0.5 - 1e-9 {
            return Some(l);
        }
    }
    Some(sorted.last().unwrap().0)
}

fn median_move(
    v: usize,
    layer: &mut [usize],
    preds: &[Vec<(usize, f64)>],
    succs: &[Vec<(usize, f64)>],
) -> bool {
    let mut vals: Vec<(usize, f64)> = Vec::with_capacity(preds[v].len() + succs[v].len());
    for &(p, w) in &preds[v] {
        vals.push((layer[p], w));
    }
    for &(s, w) in &succs[v] {
        vals.push((layer[s], w));
    }
    if vals.is_empty() {
        return false;
    }
    let Some(med) = weighted_median(&vals) else {
        return false;
    };
    let mut lo = 0usize;
    for &(p, _) in &preds[v] {
        lo = lo.max(layer[p] + 1);
    }
    let mut hi = usize::MAX / 4;
    for &(s, _) in &succs[v] {
        hi = hi.min(layer[s].saturating_sub(1));
    }
    if lo > hi {
        return false;
    }
    let target = med.clamp(lo, hi);
    if target == layer[v] {
        return false;
    }
    let cost = |cand: usize| -> f64 {
        let c = cand as f64;
        let mut total = 0.0;
        for &(p, w) in &preds[v] {
            total += w * (c - layer[p] as f64).abs();
        }
        for &(s, w) in &succs[v] {
            total += w * (c - layer[s] as f64).abs();
        }
        total
    };
    if cost(target) + 1e-9 < cost(layer[v]) {
        layer[v] = target;
        true
    } else {
        false
    }
}

/// Network-simplex style cut improvement: shift tight components (connected by
/// edges of length one) up/down by one when the total edge length decreases.
fn improve_tight_components(
    layer: &mut [usize],
    preds: &[Vec<(usize, f64)>],
    succs: &[Vec<(usize, f64)>],
    rounds: usize,
) -> bool {
    let g = layer.len();
    let mut changed_any = false;
    for _ in 0..rounds {
        let mut uf = UnionFind::new(g);
        for u in 0..g {
            for &(v, w) in &succs[u] {
                if w > 0.0 && layer[v] == layer[u] + 1 {
                    uf.union(u, v);
                }
            }
        }
        let mut comps: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for i in 0..g {
            let r = uf.find(i);
            comps.entry(r).or_default().push(i);
        }
        let mut moved = false;
        for members in comps.values() {
            let root = uf.find(members[0]);
            let mut sum_in = 0.0f64;
            let mut sum_out = 0.0f64;
            let mut can_down = true;
            let mut can_up = true;
            if members.iter().any(|&u| layer[u] == 0) {
                can_up = false;
            }
            for &u in members {
                for &(p, w) in &preds[u] {
                    if uf.find(p) != root {
                        sum_in += w;
                        if layer[u] <= layer[p] {
                            // Not expected for a feasible layering.
                            can_up = false;
                            can_down = false;
                        }
                        if layer[u] - layer[p] < 2 {
                            can_up = false;
                        }
                    }
                }
                for &(v, w) in &succs[u] {
                    if uf.find(v) != root {
                        sum_out += w;
                        if layer[v] <= layer[u] {
                            can_up = false;
                            can_down = false;
                        }
                        if layer[v] - layer[u] < 2 {
                            can_down = false;
                        }
                    }
                }
            }
            let delta_down = sum_in - sum_out;
            let delta_up = sum_out - sum_in;
            let mut shift = 0i64;
            if can_down && delta_down < -1e-9 {
                shift = 1;
            } else if can_up && delta_up < -1e-9 {
                shift = -1;
            }
            if shift != 0 {
                for &u in members {
                    layer[u] = if shift > 0 {
                        layer[u] + 1
                    } else {
                        layer[u] - 1
                    };
                }
                moved = true;
            }
        }
        if !moved {
            break;
        }
        changed_any = true;
    }
    changed_any
}

// ---------------------------------------------------------------------------
// Ordering: initial ordering, barycenter sweeps, transpose, restarts
// ---------------------------------------------------------------------------

fn refresh_positions(orders: &[Vec<usize>], pos: &mut [usize]) {
    for layer in orders {
        for (i, &it) in layer.iter().enumerate() {
            pos[it] = i;
        }
    }
}

fn fenwick_add(bit: &mut [usize], mut i: usize) {
    while i < bit.len() {
        bit[i] += 1;
        i += i & i.wrapping_neg();
    }
}

fn fenwick_sum(bit: &[usize], mut i: usize) -> usize {
    let mut s = 0usize;
    while i > 0 {
        s += bit[i];
        i -= i & i.wrapping_neg();
    }
    s
}

fn count_crossings(orders: &[Vec<usize>], down: &[Vec<usize>], item_count: usize) -> usize {
    let mut pos = vec![0usize; item_count];
    let mut total = 0usize;
    for g in 0..orders.len().saturating_sub(1) {
        let lower = &orders[g + 1];
        for (i, &it) in lower.iter().enumerate() {
            pos[it] = i;
        }
        let m = lower.len();
        let mut bit = vec![0usize; m + 1];
        let mut seen = 0usize;
        for &it in &orders[g] {
            for &nb in &down[it] {
                let p = pos[nb];
                let leq = fenwick_sum(&bit, p + 1);
                total += seen - leq;
            }
            for &nb in &down[it] {
                fenwick_add(&mut bit, pos[nb] + 1);
                seen += 1;
            }
        }
    }
    total
}

fn barycenter_sweep(
    orders: &mut [Vec<usize>],
    neighbours: &[Vec<usize>],
    pos: &mut [usize],
    target_layers: &[usize],
) {
    for &g in target_layers {
        let mut keys: Vec<(f64, usize, usize)> = Vec::with_capacity(orders[g].len());
        for (cur, &it) in orders[g].iter().enumerate() {
            let ns = &neighbours[it];
            let bc = if ns.is_empty() {
                cur as f64
            } else {
                let mut sum = 0.0;
                for &nb in ns {
                    sum += pos[nb] as f64;
                }
                sum / ns.len() as f64
            };
            keys.push((bc, cur, it));
        }
        keys.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.cmp(&b.1))
                .then_with(|| a.2.cmp(&b.2))
        });
        orders[g] = keys.into_iter().map(|k| k.2).collect();
        for (i, &it) in orders[g].iter().enumerate() {
            pos[it] = i;
        }
    }
}

/// Count crossing pairs caused by two adjacent items when they are swapped.
/// Returns `after - before` (negative = improvement).
fn adjacent_pair_delta(
    a: usize,
    b: usize,
    up: &[Vec<usize>],
    down: &[Vec<usize>],
    pos: &[usize],
) -> isize {
    fn pairs(x: &[usize], y: &[usize], pos: &[usize]) -> (isize, isize) {
        if x.is_empty() || y.is_empty() {
            return (0, 0);
        }
        let mut xs: Vec<usize> = x.iter().map(|&i| pos[i]).collect();
        let mut ys: Vec<usize> = y.iter().map(|&i| pos[i]).collect();
        xs.sort_unstable();
        ys.sort_unstable();
        let mut before = 0i64;
        let mut equal = 0i64;
        for &xp in &xs {
            let lt = ys.partition_point(|&p| p < xp) as i64;
            let le = ys.partition_point(|&p| p <= xp) as i64;
            before += lt;
            equal += le - lt;
        }
        let total = (xs.len() as i64) * (ys.len() as i64);
        (before as isize, (total - before - equal) as isize)
    }
    let (b_up, a_up) = pairs(&up[a], &up[b], pos);
    let (b_down, a_down) = pairs(&down[a], &down[b], pos);
    (a_up + a_down) - (b_up + b_down)
}

fn transpose_pass(
    orders: &mut [Vec<usize>],
    up: &[Vec<usize>],
    down: &[Vec<usize>],
    pos: &mut [usize],
    max_passes: usize,
) {
    refresh_positions(orders, pos);
    for g in 0..orders.len() {
        let mut passes = 0usize;
        let mut improved = true;
        while improved && passes < max_passes {
            improved = false;
            passes += 1;
            let len = orders[g].len();
            if len < 2 {
                break;
            }
            for i in 0..len - 1 {
                let a = orders[g][i];
                let b = orders[g][i + 1];
                // Very high-degree pairs would make the local delta expensive
                // without materially improving the drawing; skip those.
                let work = (up[a].len() + down[a].len()) * (up[b].len() + down[b].len());
                if work > 40_000 {
                    continue;
                }
                let delta = adjacent_pair_delta(a, b, up, down, pos);
                if delta < 0 {
                    orders[g].swap(i, i + 1);
                    pos[a] = i + 1;
                    pos[b] = i;
                    improved = true;
                }
            }
        }
    }
}

fn minimize_crossings(
    orders: &mut Vec<Vec<usize>>,
    up: &[Vec<usize>],
    down: &[Vec<usize>],
    item_count: usize,
    layers: usize,
    settings: &LayeredSettings,
    item_node: &[Option<usize>],
) {
    let rounds_base = settings.crossing_minimization_rounds.clamp(1, 32);
    let rounds = if item_count > 6000 {
        rounds_base.min(2)
    } else if item_count > 3000 {
        rounds_base.min(4)
    } else {
        rounds_base
    };
    let restarts = if item_count > 5000 {
        0
    } else if item_count > 2500 {
        settings.randomization_rounds.min(1)
    } else {
        settings.randomization_rounds.min(4)
    };
    let mut pos = vec![0usize; item_count];
    refresh_positions(orders, &mut pos);
    let initial = orders.clone();
    let mut best = orders.clone();
    let mut best_cross = count_crossings(&best, down, item_count);
    if layers <= 1 {
        return;
    }
    let mut rng = Rng::for_domain(settings.seed, DOMAIN_ORDER);
    for attempt in 0..=restarts {
        if attempt == 0 {
            *orders = initial.clone();
        } else {
            // Deterministic randomised restart.
            *orders = initial.clone();
            for layer in orders.iter_mut() {
                if layer.len() > 1 {
                    rng.shuffle(layer);
                }
            }
        }
        refresh_positions(orders, &mut pos);
        for _ in 0..rounds {
            // Sweep downwards: layer g ordered by barycenter of layer g-1.
            let down_targets: Vec<usize> = (1..layers).collect();
            barycenter_sweep(orders, up, &mut pos, &down_targets);
            transpose_pass(orders, up, down, &mut pos, 2);
            // Sweep upwards.
            let up_targets: Vec<usize> = (0..layers.saturating_sub(1)).rev().collect();
            barycenter_sweep(orders, down, &mut pos, &up_targets);
            transpose_pass(orders, up, down, &mut pos, 2);
            let c = count_crossings(orders, down, item_count);
            if c < best_cross {
                best_cross = c;
                best = orders.clone();
            }
        }
        let c = count_crossings(orders, down, item_count);
        if c < best_cross {
            best = orders.clone();
        }
    }
    let _ = item_node;
    let _ = DOMAIN_MEDIAN;
    *orders = best;
}

// ---------------------------------------------------------------------------
// Ordering hints (flowchart branch alignment / flatwise adjacency)
// ---------------------------------------------------------------------------

fn apply_order_hints(orders: &mut [Vec<usize>], item_layer: &[usize], settings: &LayeredSettings) {
    let n = item_layer.len();
    let item_id = |node: usize| -> Option<usize> {
        if node < n {
            Some(node)
        } else {
            None
        }
    };
    // Alignment: move target to the anchor's in-layer index.
    for &(anchor, target) in &settings.align_hints {
        let (Some(a), Some(t)) = (item_id(anchor), item_id(target)) else {
            continue;
        };
        if a == t {
            continue;
        }
        let la = item_layer[a];
        let lt = item_layer[t];
        if la == lt {
            continue;
        }
        let Some(apos) = orders[la].iter().position(|&x| x == a) else {
            continue;
        };
        if let Some(tpos) = orders[lt].iter().position(|&x| x == t) {
            orders[lt].remove(tpos);
        }
        let idx = apos.min(orders[lt].len());
        orders[lt].insert(idx, t);
    }
    // Flatwise adjacency: insert target immediately to the requested side of
    // its anchor in the same layer.
    for &(anchor, target, side) in &settings.adjacency_hints {
        let (Some(a), Some(t)) = (item_id(anchor), item_id(target)) else {
            continue;
        };
        if a == t {
            continue;
        }
        let la = item_layer[a];
        let lt = item_layer[t];
        if la != lt {
            continue;
        }
        if let Some(tpos) = orders[lt].iter().position(|&x| x == t) {
            orders[lt].remove(tpos);
        }
        let apos = orders[la].iter().position(|&x| x == a).unwrap_or(0);
        let idx = match side {
            OrderSide::Left => apos,
            OrderSide::Right => (apos + 1).min(orders[la].len()),
        };
        orders[la].insert(idx, t);
    }
}

// ---------------------------------------------------------------------------
// X coordinate assignment: weighted isotonic regression
// ---------------------------------------------------------------------------

fn isotonic_regression(target: &[f64], weight: &[f64]) -> Vec<f64> {
    let n = target.len();
    if n == 0 {
        return Vec::new();
    }
    // Each block stores (weighted sum of targets, sum of weights, start, end).
    let mut blocks: Vec<(f64, f64, usize, usize)> = Vec::with_capacity(n);
    for i in 0..n {
        let w = weight[i].max(1e-9);
        blocks.push((target[i] * w, w, i, i + 1));
        while blocks.len() >= 2 {
            let len = blocks.len();
            let v_prev = blocks[len - 2].0 / blocks[len - 2].1;
            let v_last = blocks[len - 1].0 / blocks[len - 1].1;
            if v_prev <= v_last + 1e-12 {
                break;
            }
            let last = blocks.pop().unwrap();
            let prev = blocks.pop().unwrap();
            blocks.push((prev.0 + last.0, prev.1 + last.1, prev.2, last.3));
        }
    }
    let mut out = vec![0.0; n];
    for (sum_wt, sum_w, start, end) in blocks {
        let v = sum_wt / sum_w;
        for slot in out.iter_mut().take(end).skip(start) {
            *slot = v;
        }
    }
    out
}

fn median_of(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let mut v: Vec<f64> = values.to_vec();
    v.sort_by(|a, b| a.total_cmp(b));
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        (v[n / 2 - 1] + v[n / 2]) * 0.5
    }
}

#[allow(clippy::too_many_arguments)]
fn assign_x_positions(
    orders: &[Vec<usize>],
    item_layer: &[usize],
    half_w: &[f64],
    up: &[Vec<usize>],
    down: &[Vec<usize>],
    hgap: f64,
    iterations: usize,
    symmetry: bool,
    grid: Option<f64>,
    anchors: &[Option<f64>],
) -> Vec<f64> {
    let item_count = item_layer.len();
    let layers = orders.len();
    let mut x = vec![0.0f64; item_count];
    for layer in orders {
        let mut cursor = 0.0f64;
        for (k, &it) in layer.iter().enumerate() {
            if k == 0 {
                x[it] = 0.0;
                cursor = half_w[it];
            } else {
                x[it] = cursor + hgap + half_w[it];
                cursor = x[it] + half_w[it];
            }
        }
    }
    if item_count == 0 {
        return x;
    }
    let anchor_weight = 8.0f64;

    let solve_layer = |g: usize, neighbours: &[Vec<usize>], x: &mut [f64]| {
        let layer = &orders[g];
        let k = layer.len();
        if k == 0 {
            return;
        }
        let mut targets = vec![0.0f64; k];
        let mut weights = vec![1.0f64; k];
        let mut offsets = vec![0.0f64; k];
        for (j, &it) in layer.iter().enumerate() {
            if j > 0 {
                let prev = layer[j - 1];
                offsets[j] = offsets[j - 1] + half_w[prev] + hgap + half_w[it];
            }
            let anchor = anchors.get(it).copied().flatten();
            if let Some(ax) = anchor {
                targets[j] = ax - offsets[j];
                weights[j] = anchor_weight;
                continue;
            }
            let ns = &neighbours[it];
            if ns.is_empty() {
                targets[j] = x[it] - offsets[j];
            } else {
                let vals: Vec<f64> = ns.iter().map(|&nb| x[nb]).collect();
                let med = median_of(&vals);
                let t = med * 0.85 + x[it] * 0.15;
                targets[j] = t - offsets[j];
            }
        }
        let z = isotonic_regression(&targets, &weights);
        for (j, &it) in layer.iter().enumerate() {
            x[it] = z[j] + offsets[j];
        }
    };

    for _ in 0..iterations.max(1) {
        for g in 1..layers {
            solve_layer(g, up, &mut x);
        }
        for g in (0..layers.saturating_sub(1)).rev() {
            solve_layer(g, down, &mut x);
        }
    }

    // Optional symmetry balancing: centre a layer on the drawing axis when
    // doing so does not increase the squared-length alignment energy.
    if symmetry && layers > 1 {
        let mut mn = f64::INFINITY;
        let mut mx = f64::NEG_INFINITY;
        for it in 0..item_count {
            mn = mn.min(x[it] - half_w[it]);
            mx = mx.max(x[it] + half_w[it]);
        }
        let axis = (mn + mx) * 0.5;
        let local_energy = |g: usize, shift: f64, x: &[f64]| -> f64 {
            let mut e = 0.0;
            for &it in &orders[g] {
                let xi = x[it] + shift;
                for &nb in &up[it] {
                    let d = xi - x[nb];
                    e += d * d;
                }
                for &nb in &down[it] {
                    let d = xi - x[nb];
                    e += d * d;
                }
            }
            e
        };
        for _pass in 0..2 {
            for g in 0..layers {
                let mut lmn = f64::INFINITY;
                let mut lmx = f64::NEG_INFINITY;
                for &it in &orders[g] {
                    lmn = lmn.min(x[it] - half_w[it]);
                    lmx = lmx.max(x[it] + half_w[it]);
                }
                let shift = axis - (lmn + lmx) * 0.5;
                if shift.abs() < 1e-9 {
                    continue;
                }
                let before = local_energy(g, 0.0, &x);
                let after = local_energy(g, shift, &x);
                if after <= before + 1e-6 {
                    for &it in &orders[g] {
                        x[it] += shift;
                    }
                }
            }
        }
    }

    // Optional grid snapping: snap node anchors to grid multiples while
    // maintaining the horizontal spacing invariant.
    if let Some(sp) = grid {
        if sp > 0.0 {
            for layer in orders {
                let mut prev: Option<usize> = None;
                for &it in layer {
                    let min_x = match prev {
                        Some(p) => x[p] + half_w[p] + hgap + half_w[it],
                        None => f64::NEG_INFINITY,
                    };
                    let snapped = (x[it] / sp).round() * sp;
                    let nx = if snapped >= min_x - 1e-9 {
                        snapped
                    } else {
                        (min_x / sp).ceil() * sp
                    };
                    x[it] = nx;
                    prev = Some(it);
                }
            }
        }
    }
    x
}

// ---------------------------------------------------------------------------
// Y coordinates, ports, tracks and routes
// ---------------------------------------------------------------------------

fn clean_route(points: Vec<Point>) -> Vec<Point> {
    let mut dedup: Vec<Point> = Vec::with_capacity(points.len());
    for p in points {
        if !p.is_finite() {
            continue;
        }
        if dedup.last().is_none_or(|q: &Point| q.distance(p) > 1e-7) {
            dedup.push(p);
        }
    }
    if dedup.len() >= 3 {
        dedup = validation::simplify_collinear(&dedup, 1e-6);
    }
    dedup
}

fn push_channel(
    ch: ChannelRef,
    tr: Transition,
    gaps: &mut [Vec<Transition>],
    top: &mut Vec<Transition>,
    bottom: &mut Vec<Transition>,
) {
    match ch {
        ChannelRef::Top => top.push(tr),
        ChannelRef::Gap(g) => {
            if let Some(slot) = gaps.get_mut(g) {
                slot.push(tr);
            }
        }
        ChannelRef::Bottom => bottom.push(tr),
    }
}

fn allocate_tracks(trans: &mut [Transition]) -> usize {
    let mut bus_map: BTreeMap<(usize, u8, usize), usize> = BTreeMap::new();
    let mut next = 0usize;
    for tr in trans.iter_mut() {
        if let Some(key) = tr.bus {
            if let Some(&t) = bus_map.get(&key) {
                tr.track = t;
            } else {
                tr.track = next;
                bus_map.insert(key, next);
                next += 1;
            }
        } else {
            tr.track = next;
            next += 1;
        }
    }
    next
}

fn route_all(
    graph: &Graph,
    settings: &LayeredSettings,
    arr: &Arrangement,
    nw: &[f64],
    nh: &[f64],
) -> (Vec<Vec<Point>>, Vec<f64>) {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    let layers = arr.layers;
    let x = &arr.x;
    let mut routes: Vec<Vec<Point>> = vec![Vec::new(); m];
    if layers == 0 {
        return (routes, vec![0.0; n]);
    }

    // ---- port lists --------------------------------------------------------
    let mut bottom_ports: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n]; // (edge, is_source)
    let mut top_ports: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n];
    let mut flat_direct = vec![false; m];
    let mut flat_channel: Vec<Option<ChannelRef>> = vec![None; m];
    for e in 0..m {
        match arr.class[e] {
            EdgeClass::Forward | EdgeClass::Back => {
                let s = graph.edges[e].source;
                let t = graph.edges[e].target;
                bottom_ports[s].push((e, true));
                top_ports[t].push((e, false));
            }
            EdgeClass::Flat => {
                let s = graph.edges[e].source;
                let t = graph.edges[e].target;
                let layer = arr.node_layer[s];
                let pu = arr.pos_item[s];
                let pv = arr.pos_item[t];
                let (lo, hi) = if pu < pv { (pu, pv) } else { (pv, pu) };
                let mut real_between = false;
                if layer < arr.orders.len() {
                    for p in (lo + 1)..hi {
                        if let Some(&it) = arr.orders[layer].get(p) {
                            if arr.item_node[it].is_some() {
                                real_between = true;
                                break;
                            }
                        }
                    }
                }
                if !real_between {
                    flat_direct[e] = true;
                } else {
                    let ch = if layer < layers.saturating_sub(1) {
                        ChannelRef::Gap(layer)
                    } else if layer > 0 {
                        ChannelRef::Gap(layer - 1)
                    } else {
                        ChannelRef::Top
                    };
                    flat_channel[e] = Some(ch);
                    let above = matches!(ch, ChannelRef::Top)
                        || matches!(ch, ChannelRef::Gap(g) if g + 1 == layer);
                    if above {
                        top_ports[s].push((e, true));
                        top_ports[t].push((e, false));
                    } else {
                        bottom_ports[s].push((e, true));
                        bottom_ports[t].push((e, false));
                    }
                }
            }
            _ => {}
        }
    }

    let mut src_port: Vec<Option<f64>> = vec![None; m];
    let mut dst_port: Vec<Option<f64>> = vec![None; m];
    let mut out_bus: Vec<Option<(usize, u8, usize)>> = vec![None; m];
    let mut in_bus: Vec<Option<(usize, u8, usize)>> = vec![None; m];

    let desired_x = |e: usize, is_src: bool| -> f64 {
        match arr.class[e] {
            EdgeClass::Forward => {
                let ch = &arr.chains[e];
                if is_src {
                    if ch.len() > 2 {
                        x[ch[1]]
                    } else if ch.len() >= 2 {
                        x[ch[ch.len() - 1]]
                    } else {
                        0.0
                    }
                } else if ch.len() > 2 {
                    x[ch[ch.len() - 2]]
                } else if !ch.is_empty() {
                    x[ch[0]]
                } else {
                    0.0
                }
            }
            EdgeClass::Back | EdgeClass::Flat => {
                let ed = &graph.edges[e];
                if is_src {
                    x[ed.target]
                } else {
                    x[ed.source]
                }
            }
            _ => 0.0,
        }
    };

    for node in 0..n {
        for (is_top, entries) in [(false, &bottom_ports[node]), (true, &top_ports[node])] {
            let k = entries.len();
            if k == 0 {
                continue;
            }
            let mut list: Vec<(f64, usize, bool)> = entries
                .iter()
                .map(|&(e, is_src)| (desired_x(e, is_src), e, is_src))
                .collect();
            list.sort_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.cmp(&b.1))
                    .then_with(|| a.2.cmp(&b.2))
            });
            let w = nw[node];
            let left = x[node] - w * 0.5;
            let inset = (w * 0.15).min(12.0).min(w * 0.4).max(0.0);
            for (j, &(_, e, is_src)) in list.iter().enumerate() {
                let px = if k == 1 {
                    x[node]
                } else {
                    left + inset + (w - 2.0 * inset) * (j as f64) / ((k - 1) as f64)
                };
                if is_src {
                    src_port[e] = Some(px);
                } else {
                    dst_port[e] = Some(px);
                }
                let _ = is_top;
            }
        }
    }

    // ---- optional edge grouping / bus routing ------------------------------
    // All forward outgoing edges of a node share the first gap, and all
    // forward incoming edges share the last gap, so a whole fan can be
    // grouped into one shared port and one shared track.
    if let Some(minn) = settings.out_group_min.filter(|&v| v >= 2) {
        for u in 0..n {
            let es: Vec<usize> = bottom_ports[u]
                .iter()
                .filter(|&&(e, is_src)| is_src && arr.class[e] == EdgeClass::Forward)
                .map(|&(e, _)| e)
                .collect();
            if es.len() >= minn {
                for e in es {
                    src_port[e] = Some(x[u]);
                    out_bus[e] = Some((u, 0u8, 0usize));
                }
            }
        }
    }
    if let Some(minn) = settings.in_group_min.filter(|&v| v >= 2) {
        for v in 0..n {
            let es: Vec<usize> = top_ports[v]
                .iter()
                .filter(|&&(e, is_src)| !is_src && arr.class[e] == EdgeClass::Forward)
                .map(|&(e, _)| e)
                .collect();
            if es.len() >= minn {
                for e in es {
                    dst_port[e] = Some(x[v]);
                    in_bus[e] = Some((v, 1u8, 0usize));
                }
            }
        }
    }

    // ---- back-edge lanes ---------------------------------------------------
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    for i in 0..n {
        min_x = min_x.min(x[i] - nw[i] * 0.5);
        max_x = max_x.max(x[i] + nw[i] * 0.5);
    }
    let axis_x = (min_x + max_x) * 0.5;
    let lane_step = settings.min_edge_distance.max(6.0);
    let lane_base = settings.edge_clearance.max(4.0) + 4.0;
    let mut left_lanes = 0usize;
    let mut right_lanes = 0usize;
    let mut lane_x: Vec<Option<f64>> = vec![None; m];
    for e in 0..m {
        if arr.class[e] != EdgeClass::Back {
            continue;
        }
        let s = graph.edges[e].source;
        let t = graph.edges[e].target;
        let mid = (x[s] + x[t]) * 0.5;
        if mid <= axis_x {
            lane_x[e] = Some(min_x - lane_base - lane_step * left_lanes as f64);
            left_lanes += 1;
        } else {
            lane_x[e] = Some(max_x + lane_base + lane_step * right_lanes as f64);
            right_lanes += 1;
        }
    }

    // ---- transitions -------------------------------------------------------
    let mut gap_trans: Vec<Vec<Transition>> = vec![Vec::new(); layers.saturating_sub(1)];
    let mut top_trans: Vec<Transition> = Vec::new();
    let mut bottom_trans: Vec<Transition> = Vec::new();
    for e in 0..m {
        match arr.class[e] {
            EdgeClass::Forward => {
                let s = graph.edges[e].source;
                let t = graph.edges[e].target;
                let ls = arr.node_layer[s];
                let lt = arr.node_layer[t];
                let chain = &arr.chains[e];
                for g in ls..lt {
                    let x_from = if g == ls {
                        src_port[e].unwrap_or(x[s])
                    } else {
                        x[chain[g - ls]]
                    };
                    let x_to = if g + 1 == lt {
                        dst_port[e].unwrap_or(x[t])
                    } else {
                        x[chain[g + 1 - ls]]
                    };
                    if (x_to - x_from).abs() > 1e-7 {
                        let mut bus = None;
                        if g == ls {
                            bus = out_bus[e];
                        }
                        if bus.is_none() && g + 1 == lt {
                            bus = in_bus[e];
                        }
                        push_channel(
                            ChannelRef::Gap(g),
                            Transition {
                                edge: e,
                                x_from,
                                x_to,
                                bus,
                                track: 0,
                            },
                            &mut gap_trans,
                            &mut top_trans,
                            &mut bottom_trans,
                        );
                    }
                }
            }
            EdgeClass::Back => {
                let ls = arr.node_layer[graph.edges[e].source];
                let lt = arr.node_layer[graph.edges[e].target];
                let exit_ch = if ls == layers.saturating_sub(1) {
                    ChannelRef::Bottom
                } else {
                    ChannelRef::Gap(ls)
                };
                let arr_ch = if lt == 0 {
                    ChannelRef::Top
                } else {
                    ChannelRef::Gap(lt - 1)
                };
                let lx = lane_x[e].unwrap_or(x[graph.edges[e].source]);
                let sx = src_port[e].unwrap_or(x[graph.edges[e].source]);
                let tx = dst_port[e].unwrap_or(x[graph.edges[e].target]);
                push_channel(
                    exit_ch,
                    Transition {
                        edge: e,
                        x_from: sx,
                        x_to: lx,
                        bus: None,
                        track: 0,
                    },
                    &mut gap_trans,
                    &mut top_trans,
                    &mut bottom_trans,
                );
                push_channel(
                    arr_ch,
                    Transition {
                        edge: e,
                        x_from: lx,
                        x_to: tx,
                        bus: None,
                        track: 0,
                    },
                    &mut gap_trans,
                    &mut top_trans,
                    &mut bottom_trans,
                );
            }
            EdgeClass::Flat => {
                if let Some(ch) = flat_channel[e] {
                    let sx = src_port[e].unwrap_or(x[graph.edges[e].source]);
                    let tx = dst_port[e].unwrap_or(x[graph.edges[e].target]);
                    push_channel(
                        ch,
                        Transition {
                            edge: e,
                            x_from: sx,
                            x_to: tx,
                            bus: None,
                            track: 0,
                        },
                        &mut gap_trans,
                        &mut top_trans,
                        &mut bottom_trans,
                    );
                }
            }
            _ => {}
        }
    }

    let gap_counts: Vec<usize> = gap_trans.iter_mut().map(|t| allocate_tracks(t)).collect();
    let top_count = allocate_tracks(&mut top_trans);
    let bottom_count = allocate_tracks(&mut bottom_trans);

    // ---- layer band heights, y positions, track y ---------------------------
    let margin = settings.margin();
    let track_gap = settings.track_gap();
    let base_gap = settings.base_gap();
    let edge_clear = settings.edge_clearance;
    let gap_h: Vec<f64> = gap_counts
        .iter()
        .map(|&c| {
            if c == 0 {
                base_gap
            } else {
                (2.0 * margin + (c as f64 - 1.0) * track_gap).max(base_gap)
            }
        })
        .collect();
    let top_h = if top_count == 0 {
        0.0
    } else {
        edge_clear + margin + (top_count as f64 - 1.0) * track_gap
    };
    let _bottom_h = if bottom_count == 0 {
        0.0
    } else {
        margin + edge_clear + (bottom_count as f64 - 1.0) * track_gap
    };

    let mut band_h = vec![0.0f64; layers];
    for i in 0..n {
        let g = arr.node_layer[i];
        band_h[g] = band_h[g].max(2.0 * arr.half_h_nodes[i]);
    }
    let mut layer_top = vec![0.0f64; layers];
    layer_top[0] = top_h;
    for g in 1..layers {
        layer_top[g] = layer_top[g - 1] + band_h[g - 1] + gap_h[g - 1];
    }
    // Optional grid snapping of the layer anchors in y (the anchor is the
    // centre, top border or bottom border depending on `layer_alignment`).
    if settings.grid && settings.grid_spacing > 0.0 && settings.grid_spacing.is_finite() {
        let sp = settings.grid_spacing;
        for g in 0..layers {
            let anchor_offset = match settings.layer_alignment {
                Alignment::Top => 0.0,
                Alignment::Center => band_h[g] * 0.5,
                Alignment::Bottom => band_h[g],
            };
            let min_top = layer_top[g];
            let desired = layer_top[g] + anchor_offset;
            let mut snapped = (desired / sp).round() * sp;
            if snapped - anchor_offset < min_top - 1e-9 {
                snapped = ((min_top + anchor_offset) / sp).ceil() * sp;
            }
            layer_top[g] = snapped - anchor_offset;
        }
    }

    let mut node_y = vec![0.0f64; n];
    for i in 0..n {
        let g = arr.node_layer[i];
        node_y[i] = match settings.layer_alignment {
            Alignment::Top => layer_top[g] + nh[i] * 0.5,
            Alignment::Center => layer_top[g] + band_h[g] * 0.5,
            Alignment::Bottom => layer_top[g] + band_h[g] - nh[i] * 0.5,
        };
    }

    let mut gap_track_y: Vec<Vec<f64>> = Vec::with_capacity(layers.saturating_sub(1));
    for g in 0..layers.saturating_sub(1) {
        let c = gap_counts[g];
        let mut ys = vec![0.0f64; c];
        if c > 0 {
            let gap_top = layer_top[g] + band_h[g];
            let h = (layer_top[g + 1] - gap_top).max(gap_h[g]);
            let block = 2.0 * margin + (c as f64 - 1.0) * track_gap;
            let extra = (h - block).max(0.0);
            let start = gap_top + extra * 0.5 + margin;
            for (k, slot) in ys.iter_mut().enumerate() {
                *slot = start + k as f64 * track_gap;
            }
        }
        gap_track_y.push(ys);
    }
    let top_track_y: Vec<f64> = (0..top_count)
        .map(|k| edge_clear + k as f64 * track_gap)
        .collect();
    let bottom_base = layer_top[layers - 1] + band_h[layers - 1];
    let bottom_track_y: Vec<f64> = (0..bottom_count)
        .map(|k| bottom_base + margin + k as f64 * track_gap)
        .collect();

    let mut track_y_map: BTreeMap<(usize, ChannelRef), f64> = BTreeMap::new();
    for (g, trans) in gap_trans.iter().enumerate() {
        for tr in trans {
            if let Some(&ty) = gap_track_y[g].get(tr.track) {
                track_y_map.insert((tr.edge, ChannelRef::Gap(g)), ty);
            }
        }
    }
    for tr in &top_trans {
        if let Some(&ty) = top_track_y.get(tr.track) {
            track_y_map.insert((tr.edge, ChannelRef::Top), ty);
        }
    }
    for tr in &bottom_trans {
        if let Some(&ty) = bottom_track_y.get(tr.track) {
            track_y_map.insert((tr.edge, ChannelRef::Bottom), ty);
        }
    }

    // ---- flat direct edge y positions ---------------------------------------
    let mut flat_y = vec![0.0f64; m];
    for layer in 0..layers {
        let es: Vec<usize> = (0..m)
            .filter(|&e| {
                arr.class[e] == EdgeClass::Flat
                    && flat_direct[e]
                    && arr.node_layer[graph.edges[e].source] == layer
            })
            .collect();
        if es.is_empty() {
            continue;
        }
        let mut lo = f64::NEG_INFINITY;
        let mut hi = f64::INFINITY;
        for i in 0..n {
            if arr.node_layer[i] == layer {
                lo = lo.max(node_y[i] - nh[i] * 0.5);
                hi = hi.min(node_y[i] + nh[i] * 0.5);
            }
        }
        let (lo, hi) = if lo <= hi {
            (lo, hi)
        } else {
            ((lo + hi) * 0.5, (lo + hi) * 0.5)
        };
        let count = es.len();
        let base = (lo + hi) * 0.5;
        let usable = (hi - lo - 2.0).max(0.0);
        let step = if count > 1 {
            (usable / (count as f64 - 1.0)).min(settings.min_edge_distance.max(1.0))
        } else {
            0.0
        };
        for (k, &e) in es.iter().enumerate() {
            let mut y = if count == 1 {
                base
            } else {
                base + (k as f64 - (count as f64 - 1.0) * 0.5) * step
            };
            if hi - lo > 2.0 {
                y = y.clamp(lo + 1.0, hi - 1.0);
            }
            flat_y[e] = y;
        }
    }

    // ---- build orthogonal routes --------------------------------------------
    let node_rects: Vec<Rect> = (0..n)
        .map(|i| Rect::from_center(Point::new(x[i], node_y[i]), nw[i], nh[i]))
        .collect();
    let mut raw_routes: Vec<Vec<Point>> = vec![Vec::new(); m];
    for e in 0..m {
        let ed = &graph.edges[e];
        let s = ed.source;
        let t = ed.target;
        let mut pts: Vec<Point> = Vec::new();
        match arr.class[e] {
            EdgeClass::SelfLoop => {
                pts = self_loop_route(graph, s, x, &node_y, nw, nh, &node_rects);
            }
            EdgeClass::Flat => {
                if flat_direct[e] {
                    let y = flat_y[e];
                    if arr.pos_item[s] < arr.pos_item[t] {
                        pts.push(Point::new(x[s] + nw[s] * 0.5, y));
                        pts.push(Point::new(x[t] - nw[t] * 0.5, y));
                    } else {
                        pts.push(Point::new(x[s] - nw[s] * 0.5, y));
                        pts.push(Point::new(x[t] + nw[t] * 0.5, y));
                    }
                } else if let Some(ch) = flat_channel[e] {
                    let above = matches!(ch, ChannelRef::Top)
                        || matches!(ch, ChannelRef::Gap(g) if g + 1 == arr.node_layer[s]);
                    let ty = track_y_map.get(&(e, ch)).copied().unwrap_or(node_y[s]);
                    let sx = src_port[e].unwrap_or(x[s]);
                    let tx = dst_port[e].unwrap_or(x[t]);
                    if above {
                        pts.push(Point::new(sx, node_y[s] - nh[s] * 0.5));
                        pts.push(Point::new(sx, ty));
                        pts.push(Point::new(tx, ty));
                        pts.push(Point::new(tx, node_y[t] - nh[t] * 0.5));
                    } else {
                        pts.push(Point::new(sx, node_y[s] + nh[s] * 0.5));
                        pts.push(Point::new(sx, ty));
                        pts.push(Point::new(tx, ty));
                        pts.push(Point::new(tx, node_y[t] + nh[t] * 0.5));
                    }
                }
            }
            EdgeClass::Forward => {
                let ls = arr.node_layer[s];
                let lt = arr.node_layer[t];
                let chain = &arr.chains[e];
                let sx = src_port[e].unwrap_or(x[s]);
                let mut x_cur = sx;
                pts.push(Point::new(sx, node_y[s] + nh[s] * 0.5));
                for g in ls..lt {
                    let next_x = if g + 1 == lt {
                        dst_port[e].unwrap_or(x[t])
                    } else {
                        x[chain[g + 1 - ls]]
                    };
                    if let Some(&ty) = track_y_map.get(&(e, ChannelRef::Gap(g))) {
                        pts.push(Point::new(x_cur, ty));
                        pts.push(Point::new(next_x, ty));
                        x_cur = next_x;
                    } else {
                        x_cur = next_x;
                    }
                }
                pts.push(Point::new(x_cur, node_y[t] - nh[t] * 0.5));
            }
            EdgeClass::Back => {
                let ls = arr.node_layer[s];
                let lt = arr.node_layer[t];
                let exit_ch = if ls == layers.saturating_sub(1) {
                    ChannelRef::Bottom
                } else {
                    ChannelRef::Gap(ls)
                };
                let arr_ch = if lt == 0 {
                    ChannelRef::Top
                } else {
                    ChannelRef::Gap(lt - 1)
                };
                let lx = lane_x[e].unwrap_or(x[s]);
                let sx = src_port[e].unwrap_or(x[s]);
                let tx = dst_port[e].unwrap_or(x[t]);
                let exit_y = track_y_map
                    .get(&(e, exit_ch))
                    .copied()
                    .unwrap_or(node_y[s] + nh[s] * 0.5 + margin);
                let arr_y = track_y_map
                    .get(&(e, arr_ch))
                    .copied()
                    .unwrap_or(node_y[t] - nh[t] * 0.5 - margin);
                pts.push(Point::new(sx, node_y[s] + nh[s] * 0.5));
                pts.push(Point::new(sx, exit_y));
                pts.push(Point::new(lx, exit_y));
                pts.push(Point::new(lx, arr_y));
                pts.push(Point::new(tx, arr_y));
                pts.push(Point::new(tx, node_y[t] - nh[t] * 0.5));
            }
            EdgeClass::Internal => {}
        }
        raw_routes[e] = clean_route(pts);
    }

    // ---- routing style post-processing ---------------------------------------
    let cap = (settings.edge_clearance * 0.8).clamp(2.0, 16.0);
    for e in 0..m {
        let raw = &raw_routes[e];
        if raw.len() < 2 {
            continue;
        }
        if matches!(arr.class[e], EdgeClass::Internal) {
            continue;
        }
        let s = graph.edges[e].source;
        let t = graph.edges[e].target;
        let styled: Vec<Point> = match settings.routing {
            RoutingStyle::Orthogonal => raw.clone(),
            RoutingStyle::Straight => {
                if arr.class[e] == EdgeClass::SelfLoop {
                    raw.clone()
                } else {
                    let (a, b) = clip_segment_to_rects(
                        Point::new(x[s], node_y[s]),
                        &node_rects[s],
                        Point::new(x[t], node_y[t]),
                        &node_rects[t],
                    );
                    clean_route(vec![a, b])
                }
            }
            RoutingStyle::Polyline => {
                polyline_shortcut(raw, &node_rects, arr.class[e] == EdgeClass::SelfLoop)
            }
            RoutingStyle::Octilinear => {
                let cand = octilinear_route(
                    raw,
                    cap,
                    settings.min_first_segment_length,
                    settings.min_last_segment_length,
                    &node_rects,
                );
                if route_hits_unrelated(graph, &node_rects, &cand, s, t) {
                    raw.clone()
                } else {
                    cand
                }
            }
            RoutingStyle::Curved | RoutingStyle::Organic | RoutingStyle::Bundled => {
                let cand = curve_route(
                    raw,
                    cap,
                    settings.min_first_segment_length,
                    settings.min_last_segment_length,
                );
                if route_hits_unrelated(graph, &node_rects, &cand, s, t) {
                    raw.clone()
                } else {
                    cand
                }
            }
        };
        routes[e] = styled;
    }
    (routes, node_y)
}

fn self_loop_route(
    graph: &Graph,
    node: usize,
    xs: &[f64],
    ys: &[f64],
    nw: &[f64],
    nh: &[f64],
    rects: &[Rect],
) -> Vec<Point> {
    let _ = graph;
    let cx = xs[node];
    let cy = ys[node];
    let w = nw[node].max(1.0);
    let h = nh[node].max(1.0);
    let qx = w * 0.25;
    let qy = h * 0.25;
    let mut best_side = 0usize;
    let mut best_clear = -1.0f64;
    for side in 0..4 {
        let mut clear = f64::INFINITY;
        for (i, r) in rects.iter().enumerate() {
            if i == node {
                continue;
            }
            match side {
                0 => {
                    if r.top() < cy + qy && r.bottom() > cy - qy && r.left() >= cx + w * 0.5 - 1e-9
                    {
                        clear = clear.min(r.left() - (cx + w * 0.5));
                    }
                }
                1 => {
                    if r.top() < cy + qy && r.bottom() > cy - qy && r.right() <= cx - w * 0.5 + 1e-9
                    {
                        clear = clear.min((cx - w * 0.5) - r.right());
                    }
                }
                2 => {
                    if r.left() < cx + qx
                        && r.right() > cx - qx
                        && r.bottom() <= cy - h * 0.5 + 1e-9
                    {
                        clear = clear.min((cy - h * 0.5) - r.bottom());
                    }
                }
                _ => {
                    if r.left() < cx + qx && r.right() > cx - qx && r.top() >= cy + h * 0.5 - 1e-9 {
                        clear = clear.min(r.top() - (cy + h * 0.5));
                    }
                }
            }
        }
        if clear > best_clear {
            best_clear = clear;
            best_side = side;
        }
    }
    let depth = if best_clear.is_finite() {
        ((best_clear - 3.0) * 0.6).clamp(4.0, 20.0)
    } else {
        14.0
    };
    let pts = match best_side {
        0 => vec![
            Point::new(cx + w * 0.5, cy - qy),
            Point::new(cx + w * 0.5 + depth, cy - qy),
            Point::new(cx + w * 0.5 + depth, cy + qy),
            Point::new(cx + w * 0.5, cy + qy),
        ],
        1 => vec![
            Point::new(cx - w * 0.5, cy - qy),
            Point::new(cx - w * 0.5 - depth, cy - qy),
            Point::new(cx - w * 0.5 - depth, cy + qy),
            Point::new(cx - w * 0.5, cy + qy),
        ],
        2 => vec![
            Point::new(cx - qx, cy - h * 0.5),
            Point::new(cx - qx, cy - h * 0.5 - depth),
            Point::new(cx + qx, cy - h * 0.5 - depth),
            Point::new(cx + qx, cy - h * 0.5),
        ],
        _ => vec![
            Point::new(cx - qx, cy + h * 0.5),
            Point::new(cx - qx, cy + h * 0.5 + depth),
            Point::new(cx + qx, cy + h * 0.5 + depth),
            Point::new(cx + qx, cy + h * 0.5),
        ],
    };
    clean_route(pts)
}

// ---------------------------------------------------------------------------
// Non-orthogonal routing styles
// ---------------------------------------------------------------------------

fn segment_clear_of_all_nodes(a: Point, b: Point, rects: &[Rect]) -> bool {
    for r in rects {
        if r.width <= 2.0 || r.height <= 2.0 {
            continue;
        }
        if segment_intersects_rect_interior(a, b, r, 0.0) {
            return false;
        }
    }
    true
}

fn route_hits_unrelated(
    graph: &Graph,
    rects: &[Rect],
    route: &[Point],
    src: usize,
    tgt: usize,
) -> bool {
    for (i, r) in rects.iter().enumerate() {
        if i == src || i == tgt {
            continue;
        }
        if graph.is_ancestor(i, src)
            || graph.is_ancestor(i, tgt)
            || graph.is_ancestor(src, i)
            || graph.is_ancestor(tgt, i)
        {
            continue;
        }
        if r.width <= 2.0 || r.height <= 2.0 {
            continue;
        }
        if route
            .windows(2)
            .any(|w| segment_intersects_rect_interior(w[0], w[1], r, 0.5))
        {
            return true;
        }
    }
    false
}

/// Greedy line-of-sight simplification of the orthogonal route: a polyline
/// with a small number of bends that never cuts through a node.
fn polyline_shortcut(raw: &[Point], rects: &[Rect], self_loop: bool) -> Vec<Point> {
    if raw.len() <= 2 || self_loop {
        return raw.to_vec();
    }
    let mut out: Vec<Point> = vec![raw[0]];
    let mut i = 0usize;
    while i + 1 < raw.len() {
        let mut best = i + 1;
        for j in (i + 2..raw.len()).rev() {
            if segment_clear_of_all_nodes(raw[i], raw[j], rects) {
                best = j;
                break;
            }
        }
        out.push(raw[best]);
        i = best;
    }
    clean_route(out)
}

/// Cut every right-angle corner with a 45-degree diagonal.
fn octilinear_route(
    raw: &[Point],
    cap: f64,
    min_first: f64,
    min_last: f64,
    rects: &[Rect],
) -> Vec<Point> {
    let n = raw.len();
    if n < 3 {
        return raw.to_vec();
    }
    let mut out: Vec<Point> = Vec::with_capacity(n + 8);
    out.push(raw[0]);
    for i in 1..n - 1 {
        let prev = raw[i - 1];
        let corner = raw[i];
        let next = raw[i + 1];
        let a = corner - prev;
        let b = next - corner;
        let la = a.length();
        let lb = b.length();
        let axis_a = a.x.abs() < 1e-9 || a.y.abs() < 1e-9;
        let axis_b = b.x.abs() < 1e-9 || b.y.abs() < 1e-9;
        let mut d = (la.min(lb) * 0.45).min(cap);
        if i == 1 {
            d = d.min((la - min_first).max(0.0));
        }
        if i == n - 2 {
            d = d.min((lb - min_last).max(0.0));
        }
        if axis_a && axis_b && a.dot(b).abs() < 1e-9 && d > 0.75 && la > 1e-9 && lb > 1e-9 {
            let p1 = corner - a * (d / la);
            let p2 = corner + b * (d / lb);
            if segment_clear_of_all_nodes(p1, p2, rects) {
                out.push(p1);
                out.push(p2);
                continue;
            }
        }
        out.push(corner);
    }
    out.push(raw[n - 1]);
    clean_route(out)
}

/// Replace right-angle corners with sampled quadratic Bezier curves.
fn curve_route(raw: &[Point], cap: f64, min_first: f64, min_last: f64) -> Vec<Point> {
    let n = raw.len();
    if n < 3 {
        return raw.to_vec();
    }
    let samples = 6usize;
    let mut out: Vec<Point> = Vec::with_capacity(n + (n - 2) * samples);
    out.push(raw[0]);
    for i in 1..n - 1 {
        let prev = raw[i - 1];
        let corner = raw[i];
        let next = raw[i + 1];
        let a = corner - prev;
        let b = next - corner;
        let la = a.length();
        let lb = b.length();
        let mut d = (la.min(lb) * 0.4).min(cap);
        if i == 1 {
            d = d.min((la - min_first).max(0.0));
        }
        if i == n - 2 {
            d = d.min((lb - min_last).max(0.0));
        }
        if la < 1e-9 || lb < 1e-9 || d < 0.5 {
            out.push(corner);
            continue;
        }
        let p1 = corner - a * (d / la);
        let p2 = corner + b * (d / lb);
        for k in 0..=samples {
            let t = k as f64 / samples as f64;
            let one = 1.0 - t;
            let q = p1 * (one * one) + corner * (2.0 * one * t) + p2 * (t * t);
            out.push(q);
        }
    }
    out.push(raw[n - 1]);
    clean_route(out)
}

// ---------------------------------------------------------------------------
// Edge labels, bounds, component packing
// ---------------------------------------------------------------------------

fn place_edge_labels(graph: &mut Graph, routes: &[Vec<Point>]) {
    for (e, edge) in graph.edges.iter_mut().enumerate() {
        let route = routes.get(e).map(|r| r.as_slice()).unwrap_or(&[]);
        if route.len() < 2 {
            continue;
        }
        for label in edge.labels.iter_mut() {
            if label.position.is_some() {
                // Keep explicit label positions from the input.
                continue;
            }
            let ratio = label.preferred_ratio.clamp(0.02, 0.98);
            let p = point_at_fraction(route, ratio);
            // Offset the label off the segment it lands on so it does not
            // cover the line.
            let mut seg_dir = Point::new(1.0, 0.0);
            let mut best_dir_dist = f64::INFINITY;
            let mut walked = 0.0f64;
            let total: f64 = route.windows(2).map(|w| w[0].distance(w[1])).sum();
            let target = total * ratio;
            for w in route.windows(2) {
                let d = w[0].distance(w[1]);
                if d > 1e-9 && walked <= target + 1e-9 {
                    seg_dir = (w[1] - w[0]) / d;
                    best_dir_dist = best_dir_dist.min((walked + d - target).abs());
                }
                walked += d;
            }
            let _ = best_dir_dist;
            let w = finite_or(label.width, 0.0).abs();
            let h = finite_or(label.height, 0.0).abs();
            let center = if seg_dir.x.abs() >= seg_dir.y.abs() {
                Point::new(p.x, p.y - h * 0.5 - 2.0)
            } else {
                Point::new(p.x + w * 0.5 + 2.0, p.y)
            };
            label.position = Some(center);
        }
    }
}

fn union_point(bounds: &mut Rect, p: Point) {
    if !p.is_finite() {
        return;
    }
    let r = Rect::new(p.x, p.y, 0.0, 0.0);
    *bounds = bounds.union(&r);
}

fn union_rect(bounds: &mut Rect, r: Rect) {
    if !r.is_finite() {
        return;
    }
    *bounds = bounds.union(&r);
}

/// Bounds over nodes, explicit routes and edge label positions.
fn graph_bounds_all(graph: &Graph) -> Rect {
    let mut b = Rect::default();
    for nd in &graph.nodes {
        union_rect(&mut b, nd.rect());
    }
    for e in &graph.edges {
        for p in &e.route {
            union_point(&mut b, *p);
        }
        for l in &e.labels {
            if let Some(p) = l.position {
                union_point(&mut b, p);
            }
        }
    }
    if b.width == 0.0 && b.height == 0.0 && !graph.nodes.is_empty() {
        // Degenerate single-point bounds are still valid; ensure a non-empty
        // rectangle so callers can rely on width/height.
        b.width = b.width.max(1e-6);
        b.height = b.height.max(1e-6);
    }
    b
}

fn component_bounds(graph: &Graph, nodes: &[usize], edges: &[usize]) -> Rect {
    let mut b = Rect::default();
    for &i in nodes {
        union_rect(&mut b, graph.nodes[i].rect());
    }
    for &e in edges {
        for p in &graph.edges[e].route {
            union_point(&mut b, *p);
        }
        for l in &graph.edges[e].labels {
            if let Some(p) = l.position {
                union_point(&mut b, p);
            }
        }
    }
    b
}

fn sort_indices_by_desc(sizes: &[(f64, f64)], key: impl Fn(&(f64, f64)) -> f64) -> Vec<usize> {
    let mut order: Vec<usize> = (0..sizes.len()).collect();
    order.sort_by(|&a, &b| {
        key(&sizes[b])
            .total_cmp(&key(&sizes[a]))
            .then_with(|| a.cmp(&b))
    });
    order
}

/// Pack component bounding boxes; returns top-left offsets for each component.
fn pack_components(sizes: &[(f64, f64)], style: ComponentStyle, spacing: f64) -> Vec<Point> {
    let n = sizes.len();
    if n == 0 {
        return Vec::new();
    }
    let s = spacing.max(0.0);
    match style {
        ComponentStyle::SingleRow => {
            let mut out = Vec::with_capacity(n);
            let mut cur = 0.0;
            for &(w, _h) in sizes {
                out.push(Point::new(cur, 0.0));
                cur += w + s;
            }
            out
        }
        ComponentStyle::SingleColumn | ComponentStyle::NoArrangement => {
            let mut out = Vec::with_capacity(n);
            let mut cur = 0.0;
            for &(_w, h) in sizes {
                out.push(Point::new(0.0, cur));
                cur += h + s;
            }
            out
        }
        ComponentStyle::PackedCircle | ComponentStyle::CompactCircle => {
            let mut out = vec![Point::ZERO; n];
            if n == 1 {
                return out;
            }
            let radii: Vec<f64> = sizes
                .iter()
                .map(|&(w, h)| (w * w + h * h).sqrt() * 0.5 + s * 0.5)
                .collect();
            let mut order: Vec<usize> = (0..n).collect();
            if style == ComponentStyle::CompactCircle {
                order.sort_by(|&a, &b| radii[b].total_cmp(&radii[a]).then_with(|| a.cmp(&b)));
            }
            let step = std::f64::consts::TAU / n as f64;
            let mut radius = 0.0f64;
            for k in 0..n {
                let ri = radii[order[k]];
                let rj = radii[order[(k + 1) % n]];
                let d = (ri + rj) / (2.0 * (step * 0.5).sin());
                radius = radius.max(d);
            }
            for k in 0..n {
                let idx = order[k];
                let ang = -std::f64::consts::FRAC_PI_2 + step * k as f64;
                let (w, h) = sizes[idx];
                out[idx] = Point::new(radius * ang.cos() - w * 0.5, radius * ang.sin() - h * 0.5);
            }
            // Normalise to a non-negative top-left.
            let mut mnx = f64::INFINITY;
            let mut mny = f64::INFINITY;
            for (i, p) in out.iter().enumerate() {
                mnx = mnx.min(p.x);
                mny = mny.min(p.y);
                let _ = i;
            }
            for p in out.iter_mut() {
                p.x -= mnx;
                p.y -= mny;
            }
            out
        }
        ComponentStyle::MultipleRows
        | ComponentStyle::PackedRectangle
        | ComponentStyle::CompactRectangle => {
            let area: f64 = sizes.iter().map(|&(w, h)| (w + s) * (h + s)).sum();
            let aspect = match style {
                ComponentStyle::MultipleRows => 2.5,
                ComponentStyle::PackedRectangle => 1.5,
                ComponentStyle::CompactRectangle => 1.0,
                _ => 1.5,
            };
            let target = (area * aspect).sqrt().max(1.0);
            let order = if style == ComponentStyle::CompactRectangle {
                sort_indices_by_desc(sizes, |&(w, h)| w * h)
            } else {
                sort_indices_by_desc(sizes, |&(_w, h)| h)
            };
            let mut out = vec![Point::ZERO; n];
            let mut x = 0.0;
            let mut y = 0.0;
            let mut row_h = 0.0;
            for &i in &order {
                let (w, h) = sizes[i];
                if x > 0.0 && x + w > target + 1e-9 {
                    y += row_h + s;
                    x = 0.0;
                    row_h = 0.0;
                }
                out[i] = Point::new(x, y);
                x += w + s;
                row_h = row_h.max(h);
            }
            out
        }
    }
}

fn remap_settings(settings: &LayeredSettings, map: &[Option<usize>]) -> LayeredSettings {
    let mut out = settings.clone();
    out.same_layer = settings
        .same_layer
        .iter()
        .filter_map(|&(a, b)| {
            let na = map.get(a).copied().flatten()?;
            let nb = map.get(b).copied().flatten()?;
            Some((na, nb))
        })
        .collect();
    out.align_hints = settings
        .align_hints
        .iter()
        .filter_map(|&(a, b)| {
            let na = map.get(a).copied().flatten()?;
            let nb = map.get(b).copied().flatten()?;
            Some((na, nb))
        })
        .collect();
    out.adjacency_hints = settings
        .adjacency_hints
        .iter()
        .filter_map(|&(a, b, side)| {
            let na = map.get(a).copied().flatten()?;
            let nb = map.get(b).copied().flatten()?;
            Some((na, nb, side))
        })
        .collect();
    out
}

fn layout_components(
    graph: &mut Graph,
    settings: &LayeredSettings,
    selected_global: &[bool],
) -> LayoutResult<()> {
    let n = graph.nodes.len();
    let components = graph.connected_components();
    let mut node_comp = vec![usize::MAX; n];
    for (ci, comp) in components.iter().enumerate() {
        for &v in comp {
            node_comp[v] = ci;
        }
    }
    let mut comp_edges: Vec<Vec<usize>> = vec![Vec::new(); components.len()];
    for (e, ed) in graph.edges.iter().enumerate() {
        if ed.source < n && ed.target < n && node_comp[ed.source] == node_comp[ed.target] {
            comp_edges[node_comp[ed.source]].push(e);
        }
    }
    let mut bboxes: Vec<Rect> = Vec::with_capacity(components.len());
    for (ci, comp) in components.iter().enumerate() {
        let mut map: Vec<Option<usize>> = vec![None; n];
        for (li, &orig) in comp.iter().enumerate() {
            map[orig] = Some(li);
        }
        let mut sub = Graph::new();
        for &orig in comp {
            let mut nd = graph.nodes[orig].clone();
            nd.parent = None;
            nd.table = None;
            sub.nodes.push(nd);
        }
        for &e in &comp_edges[ci] {
            let mut ed = graph.edges[e].clone();
            ed.source = map[ed.source].unwrap();
            ed.target = map[ed.target].unwrap();
            sub.edges.push(ed);
        }
        let sub_settings = remap_settings(settings, &map);
        let sub_anchors = vec![None; sub.nodes.len()];
        let sub_selected: Vec<bool> = comp.iter().map(|&v| selected_global[v]).collect();
        layout_single(&mut sub, &sub_settings, &sub_anchors, &sub_selected)?;
        for (li, &orig) in comp.iter().enumerate() {
            graph.nodes[orig].center = sub.nodes[li].center;
        }
        for (li, &e) in comp_edges[ci].iter().enumerate() {
            graph.edges[e].route = sub.edges[li].route.clone();
            for (k, l) in sub.edges[li].labels.iter().enumerate() {
                if let Some(pos) = l.position {
                    if let Some(dst) = graph.edges[e].labels.get_mut(k) {
                        dst.position = Some(pos);
                    }
                }
            }
        }
        bboxes.push(component_bounds(graph, comp, &comp_edges[ci]));
    }
    let sizes: Vec<(f64, f64)> = bboxes.iter().map(|b| (b.width, b.height)).collect();
    let offsets = pack_components(
        &sizes,
        settings.component_arrangement,
        settings.component_spacing,
    );
    for (ci, comp) in components.iter().enumerate() {
        let delta = Point::new(offsets[ci].x - bboxes[ci].x, offsets[ci].y - bboxes[ci].y);
        if delta.x == 0.0 && delta.y == 0.0 {
            continue;
        }
        for &v in comp {
            graph.nodes[v].center += delta;
        }
        for &e in &comp_edges[ci] {
            for p in &mut graph.edges[e].route {
                *p += delta;
            }
            for l in &mut graph.edges[e].labels {
                if let Some(p) = &mut l.position {
                    *p += delta;
                }
            }
        }
    }
    let b = graph_bounds_all(graph);
    let (mut tx, mut ty) = (-b.x, -b.y);
    if settings.grid && settings.grid_spacing > 0.0 && settings.grid_spacing.is_finite() {
        let sp = settings.grid_spacing;
        tx = -(b.x / sp).floor() * sp;
        ty = -(b.y / sp).floor() * sp;
    }
    graph.translate(Point::new(tx, ty));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isotonic_regression_pools_adjacent_violators() {
        assert_eq!(
            isotonic_regression(&[3.0, 2.0, 1.0], &[1.0, 1.0, 1.0]),
            vec![2.0; 3]
        );
        assert_eq!(
            isotonic_regression(&[1.0, 2.0, 3.0], &[1.0, 1.0, 1.0]),
            vec![1.0, 2.0, 3.0]
        );
        let out = isotonic_regression(&[0.0, 3.0, 2.0, 4.0], &[1.0, 1.0, 1.0, 1.0]);
        assert!((out[0] - 0.0).abs() < 1e-9);
        assert!((out[1] - 2.5).abs() < 1e-9);
        assert!((out[2] - 2.5).abs() < 1e-9);
        assert!((out[3] - 4.0).abs() < 1e-9);
        // Weighted pooling: the pooled value is the weighted mean, so the
        // heavy anchor dominates but is still pulled down by the light item.
        let out = isotonic_regression(&[10.0, 0.0], &[10.0, 1.0]);
        let expected = 100.0 / 11.0;
        assert!((out[0] - expected).abs() < 1e-9);
        assert!((out[1] - expected).abs() < 1e-9);
    }

    #[test]
    fn crossing_count_counts_inversions() {
        // Two items in the upper layer, two in the lower one; 0 -> 3 and
        // 1 -> 2 cross exactly once.
        let mut down: Vec<Vec<usize>> = vec![Vec::new(); 4];
        down[0].push(3);
        down[1].push(2);
        let orders = vec![vec![0, 1], vec![2, 3]];
        assert_eq!(count_crossings(&orders, &down, 4), 1);
        let orders = vec![vec![1, 0], vec![2, 3]];
        assert_eq!(count_crossings(&orders, &down, 4), 0);
    }

    #[test]
    fn sketch_layers_group_by_y_overlap() {
        let centers = vec![
            Point::new(0.0, 0.0),
            Point::new(50.0, 5.0),
            Point::new(0.0, 60.0),
        ];
        let heights = vec![40.0, 40.0, 40.0];
        let layers = compute_sketch_layers(&centers, &heights);
        assert_eq!(
            layers[0], layers[1],
            "overlapping y intervals share a layer"
        );
        assert_eq!(layers[2], layers[0] + 1);
    }
}
