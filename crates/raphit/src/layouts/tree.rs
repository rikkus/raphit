//! Tree layout: Directed, Horizontal-Vertical and Compact styles.
//!
//! The module contains three related orthogonal tree engines plus a set of
//! `pub(crate)` helpers shared with [`super::balloon`] and [`super::radial`]:
//!
//! * **Directed** – a tidy layered tree layout (Reingold–Tilford/Walker-style
//!   contour merging) on a spanning forest.  Nodes are placed on horizontal
//!   layers, parent nodes are centred over their children and sibling subtrees
//!   are separated with `horizontal_spacing`.  The child placement policies
//!   (siblings in one layer, dendrogram-style leaves on the last layer, stacked
//!   leaf columns) all use the same contour machinery.
//! * **Horizontal-Vertical** – recursively packs a node's children in a row or
//!   a column, alternating the axis for selected nodes.  Tree edges are routed
//!   as orthogonal buses.
//! * **Compact** – the same recursive block layout, choosing a row or a column
//!   per subtree so that the resulting drawing approaches the requested aspect
//!   ratio.
//!
//! The layout is written for **canonical top-to-bottom coordinates**: the
//! dispatcher has already rotated the graph for left-to-right, bottom-to-top
//! and right-to-left requests.  Do not read `options.orientation` here.
//!
//! ## General graphs and roots
//!
//! A spanning forest is built with a deterministic BFS.  When the graph has
//! directed edges, outgoing edges are preferred, so a directed tree is
//! reproduced exactly.  Non-tree edges (including parallel edges, self-loops
//! and extra parent edges) are routed according to `tree.routing`.  `allow_multi_parent`
//! accepts general directed graphs but twin multi-parent bus structures are not
//! rebuilt as blocks; one BFS parent is used and the extra parent edges are
//! treated as non-tree edges.
//!
//! See `docs/algorithms/trees_radial.md` for the full algorithm description,
//! guarantees and limitations.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};

use crate::errors::LayoutResult;
use crate::geometry::{
    clip_endpoint_to_rect, clip_segment_to_rects, segment_intersects_rect_interior, Point, Rect,
};
use crate::graph::{point_at_fraction, EdgeId, Graph, NodeId};
use crate::options::{
    Alignment, BalloonOptions, ChildPlacement, LayoutOptions, NodeTypePolicy, PortStyle,
    RootPolicy, RoutingStyle, TreeLayoutStyle,
};
use crate::validation::simplify_collinear;

// ===========================================================================
// Shared helpers (used by tree, balloon and radial)
// ===========================================================================

/// Route clearance around nodes for the generic obstacle-avoiding routers.
pub(crate) const ROUTE_CLEARANCE: f64 = 6.0;

/// Boolean selection mask for `options.selected_nodes`.
pub(crate) fn selected_flags(graph: &Graph, options: &LayoutOptions) -> Vec<bool> {
    let mut flags = vec![false; graph.nodes.len()];
    for &n in &options.selected_nodes {
        if n < flags.len() {
            flags[n] = true;
        }
    }
    flags
}

/// A temporary subgraph induced by the selected nodes, used for selection-only
/// layout.  `node_orig[i]` is the original node index of subgraph node `i`,
/// `edge_orig[i]` the original edge index of subgraph edge `i`.
pub(crate) struct SelectionSubgraph {
    pub graph: Graph,
    pub node_orig: Vec<NodeId>,
    pub edge_orig: Vec<EdgeId>,
}

/// Build the induced subgraph on the selected nodes (nodes keep their sizes and
/// labels; parent links are cleared because container nodes cannot be partially
/// laid out).  Returns `None` when no node is selected.
pub(crate) fn selected_subgraph(graph: &Graph, selected: &[bool]) -> Option<SelectionSubgraph> {
    let mut map: Vec<Option<usize>> = vec![None; graph.nodes.len()];
    let mut sub = Graph::new();
    let mut node_orig = Vec::new();
    for (i, node) in graph.nodes.iter().enumerate() {
        if selected.get(i).copied().unwrap_or(false) {
            let mut copy = node.clone();
            copy.parent = None;
            copy.center = Point::ZERO;
            copy.labels = node.labels.clone(); // keep offsets for ConsiderPosition styles
            map[i] = Some(sub.add_node(copy));
            node_orig.push(i);
        }
    }
    let mut edge_orig = Vec::new();
    for e in &graph.edges {
        if let (Some(s), Some(t)) = (
            map.get(e.source).copied().flatten(),
            map.get(e.target).copied().flatten(),
        ) {
            let mut copy = e.clone();
            copy.source = s;
            copy.target = t;
            copy.route.clear();
            for label in &mut copy.labels {
                label.position = None;
            }
            sub.add_edge_with(copy);
            edge_orig.push(
                graph
                    .edges
                    .iter()
                    .position(|x| std::ptr::eq(x, e))
                    .unwrap_or(0),
            );
        }
    }
    if node_orig.is_empty() {
        return None;
    }
    Some(SelectionSubgraph {
        graph: sub,
        node_orig,
        edge_orig,
    })
}

/// Copy the laid-out induced subgraph back into the original graph.  The
/// selected drawing is translated so its centroid matches the original selected
/// centroid; unselected nodes are left untouched.
pub(crate) fn copy_subgraph_back(
    graph: &mut Graph,
    sub: &Graph,
    node_orig: &[NodeId],
    edge_orig: &[EdgeId],
) {
    if node_orig.is_empty() {
        return;
    }
    let n = node_orig.len() as f64;
    let old_c = node_orig
        .iter()
        .fold(Point::ZERO, |acc, &i| acc + graph.nodes[i].center)
        / n;
    let new_c = node_orig
        .iter()
        .enumerate()
        .fold(Point::ZERO, |acc, (si, _)| acc + sub.nodes[si].center)
        / n;
    let delta = old_c - new_c;
    for (si, &oi) in node_orig.iter().enumerate() {
        graph.nodes[oi].center = sub.nodes[si].center + delta;
        graph.nodes[oi].labels = sub.nodes[si].labels.clone();
    }
    for (si, &oei) in edge_orig.iter().enumerate() {
        if let Some(edge) = graph.edges.get_mut(oei) {
            edge.route = sub.edges[si].route.iter().map(|&p| p + delta).collect();
            let mut labels = sub.edges[si].labels.clone();
            for l in &mut labels {
                if let Some(p) = &mut l.position {
                    *p += delta;
                }
            }
            edge.labels = labels;
        }
    }
}

/// Size-aware weight used for angular / sector allocation in balloon and
/// radial layouts.  A default 80x40 node contributes about 1.1.
pub(crate) fn node_size_weight(width: f64, height: f64) -> f64 {
    let area = width.max(1.0) * height.max(1.0);
    (area.sqrt() / 50.0).clamp(0.5, 12.0)
}

// ---------------------------------------------------------------------------
// Root selection
// ---------------------------------------------------------------------------

/// Choose one root per connected component according to `policy`.
///
/// * `DirectedRoot`: an indegree-zero node (preferring the one with the largest
///   directed reach).  If the component is directed-cyclic or undirected, a
///   source-like node / highest-degree node is used.
/// * `CenterRoot`: minimal eccentricity (tree centre / graph centre).
/// * `WeightedCenterRoot`: maximal (unnormalised) betweenness centrality, which
///   for trees is exactly the number of node pairs whose path crosses the node.
/// * `SelectedRoot`: the first selected node in the component, falling back to
///   `DirectedRoot` when the component contains no selected node.
pub(crate) fn roots_for_policy(
    graph: &Graph,
    components: &[Vec<NodeId>],
    policy: RootPolicy,
    selected: &[bool],
) -> Vec<Vec<NodeId>> {
    let _ = selected;
    components
        .iter()
        .map(|comp| {
            let root = if policy == RootPolicy::SelectedRoot {
                comp.iter()
                    .copied()
                    .find(|&v| selected.get(v).copied().unwrap_or(false))
                    .unwrap_or_else(|| pick_directed_root(graph, comp))
            } else if policy == RootPolicy::CenterRoot {
                pick_center_root(graph, comp)
            } else if policy == RootPolicy::WeightedCenterRoot {
                pick_weighted_center_root(graph, comp)
            } else {
                pick_directed_root(graph, comp)
            };
            vec![root]
        })
        .collect()
}

/// Build the directed-outgoing / undirected candidate adjacency used for root
/// selection.  Undirected edges are traversable in both directions; directed
/// edges only follow their direction.  `indeg` only counts directed edges.
fn directed_root_metrics(graph: &Graph, comp: &[NodeId]) -> (Vec<usize>, Vec<Vec<NodeId>>) {
    let n = graph.nodes.len();
    let mut in_comp = vec![false; n];
    for &v in comp {
        in_comp[v] = true;
    }
    let mut indeg = vec![0usize; n];
    let mut out: Vec<Vec<NodeId>> = vec![Vec::new(); n];
    for e in &graph.edges {
        if e.source == e.target || e.source >= n || e.target >= n {
            continue;
        }
        if !in_comp[e.source] || !in_comp[e.target] {
            continue;
        }
        if e.directed {
            indeg[e.target] += 1;
            out[e.source].push(e.target);
        } else {
            out[e.source].push(e.target);
            out[e.target].push(e.source);
        }
    }
    for list in &mut out {
        list.sort_unstable();
        list.dedup();
    }
    (indeg, out)
}

fn directed_reach(out: &[Vec<NodeId>], start: NodeId, in_comp: &[bool]) -> usize {
    let n = out.len();
    let mut seen = vec![false; n];
    let mut queue = VecDeque::new();
    seen[start] = true;
    let mut count = 0usize;
    queue.push_back(start);
    while let Some(u) = queue.pop_front() {
        count += 1;
        for &v in &out[u] {
            if in_comp[v] && !seen[v] {
                seen[v] = true;
                queue.push_back(v);
            }
        }
    }
    count
}

fn pick_directed_root(graph: &Graph, comp: &[NodeId]) -> NodeId {
    let n = graph.nodes.len();
    let mut in_comp = vec![false; n];
    for &v in comp {
        in_comp[v] = true;
    }
    let (indeg, out) = directed_root_metrics(graph, comp);
    let mut sources: Vec<NodeId> = comp.iter().copied().filter(|&v| indeg[v] == 0).collect();
    if sources.is_empty() {
        sources = comp.to_vec();
        // Cyclic component: prefer the most source-like node.
        let mut best = sources[0];
        let mut best_key = (isize::MIN, 0usize);
        for &v in &sources {
            let key = (out[v].len() as isize - indeg[v] as isize, out[v].len());
            if key > best_key {
                best_key = key;
                best = v;
            }
        }
        return best;
    }
    let mut best = sources[0];
    let mut best_key = (0usize, 0usize);
    for &v in &sources {
        let reach = directed_reach(&out, v, &in_comp);
        let key = (reach, out[v].len());
        if key > best_key {
            best_key = key;
            best = v;
        }
    }
    // If nothing reaches anything (e.g. an undirected component where all
    // edges are marked undirected but were added with add_edge, so they are in
    // fact directed) the highest-outdegree source above wins; fully isolated
    // nodes resolve to the smallest index.
    let _ = graph;
    best
}

fn undirected_distances(graph: &Graph, start: NodeId) -> Vec<usize> {
    let n = graph.nodes.len();
    let mut dist = vec![usize::MAX; n];
    let mut queue = VecDeque::new();
    dist[start] = 0;
    queue.push_back(start);
    while let Some(u) = queue.pop_front() {
        for v in graph.neighbors(u) {
            if dist[v] == usize::MAX {
                dist[v] = dist[u] + 1;
                queue.push_back(v);
            }
        }
    }
    dist
}

/// Brandes betweenness centrality on the undirected graph (unweighted).
/// Returns unnormalised values indexed by node id; outside `comp` stays 0.
fn betweenness(graph: &Graph, comp: &[NodeId]) -> Vec<f64> {
    let n = graph.nodes.len();
    let mut cb = vec![0.0_f64; n];
    for &s in comp {
        let mut stack: Vec<NodeId> = Vec::new();
        let mut pred: Vec<Vec<NodeId>> = vec![Vec::new(); n];
        let mut sigma = vec![0.0_f64; n];
        let mut dist = vec![-1i64; n];
        let mut queue = VecDeque::new();
        sigma[s] = 1.0;
        dist[s] = 0;
        queue.push_back(s);
        while let Some(v) = queue.pop_front() {
            stack.push(v);
            for w in graph.neighbors(v) {
                if dist[w] < 0 {
                    dist[w] = dist[v] + 1;
                    queue.push_back(w);
                }
                if dist[w] == dist[v] + 1 {
                    sigma[w] += sigma[v];
                    pred[w].push(v);
                }
            }
        }
        let mut delta = vec![0.0_f64; n];
        while let Some(w) = stack.pop() {
            for &v in &pred[w] {
                if sigma[w] > 0.0 {
                    delta[v] += (sigma[v] / sigma[w]) * (1.0 + delta[w]);
                }
            }
            if w != s {
                cb[w] += delta[w];
            }
        }
    }
    cb
}

fn eccentricities(graph: &Graph, comp: &[NodeId]) -> Vec<usize> {
    let n = graph.nodes.len();
    let mut ecc = vec![0usize; n];
    for &v in comp {
        let d = undirected_distances(graph, v);
        let e = comp
            .iter()
            .filter_map(|&u| if d[u] == usize::MAX { None } else { Some(d[u]) })
            .max()
            .unwrap_or(0);
        ecc[v] = e;
    }
    ecc
}

fn pick_center_root(graph: &Graph, comp: &[NodeId]) -> NodeId {
    let ecc = eccentricities(graph, comp);
    let mut best = comp[0];
    let mut best_key = (usize::MAX, 0usize);
    for &v in comp {
        let deg = graph.neighbors(v).len();
        if ecc[v] < best_key.0 || (ecc[v] == best_key.0 && deg > best_key.1) {
            best_key = (ecc[v], deg);
            best = v;
        }
    }
    best
}

fn pick_weighted_center_root(graph: &Graph, comp: &[NodeId]) -> NodeId {
    let cb = betweenness(graph, comp);
    let ecc = eccentricities(graph, comp);
    let mut best = comp[0];
    let mut best_key = (f64::NEG_INFINITY, usize::MAX, 0usize);
    for &v in comp {
        let key = (cb[v], usize::MAX - ecc[v], graph.neighbors(v).len());
        if key.0 > best_key.0 + 1e-12
            || ((key.0 - best_key.0).abs() <= 1e-12
                && (key.1 > best_key.1 || (key.1 == best_key.1 && key.2 > best_key.2)))
        {
            best_key = key;
            best = v;
        }
    }
    best
}

// ---------------------------------------------------------------------------
// Deterministic BFS spanning forest
// ---------------------------------------------------------------------------

/// A rooted spanning forest with the information shared by the tree, balloon
/// and radial layouts.
#[allow(dead_code)]
pub(crate) struct BfsForest {
    pub parent: Vec<Option<NodeId>>,
    pub parent_edge: Vec<Option<EdgeId>>,
    pub children: Vec<Vec<NodeId>>,
    pub depth: Vec<usize>,
    pub roots: Vec<NodeId>,
    pub comp_roots: Vec<Vec<NodeId>>,
    pub components: Vec<Vec<NodeId>>,
    pub comp_order: Vec<Vec<NodeId>>,
    pub order: Vec<NodeId>,
    pub tree_edge: Vec<bool>,
    pub comp_of: Vec<usize>,
}

/// Order the incident edges of `u` for the deterministic BFS.  When
/// `prefer_directed` is true directed outgoing edges come first, then
/// undirected edges, then directed incoming edges; within a class the edge
/// index defines the order.
fn ordered_neighbors(graph: &Graph, u: NodeId, prefer_directed: bool) -> Vec<(NodeId, EdgeId)> {
    let mut cand: Vec<(u8, EdgeId, NodeId)> = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source == e.target {
            continue;
        }
        if e.source == u {
            let class = if prefer_directed && !e.directed { 1 } else { 0 };
            cand.push((class, ei, e.target));
        } else if e.target == u {
            let class = if !prefer_directed {
                0
            } else if e.directed {
                2
            } else {
                1
            };
            cand.push((class, ei, e.source));
        }
    }
    cand.sort_unstable();
    cand.into_iter().map(|(_, e, v)| (v, e)).collect()
}

/// Build a BFS spanning forest with the supplied (possibly multi-source) roots
/// per component.  The result is deterministic: roots and neighbours are
/// visited in edge-index order.
pub(crate) fn bfs_forest(
    graph: &Graph,
    components: &[Vec<NodeId>],
    comp_roots: &[Vec<NodeId>],
    prefer_directed: bool,
) -> BfsForest {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    let mut parent = vec![None; n];
    let mut parent_edge = vec![None; n];
    let mut children: Vec<Vec<NodeId>> = vec![Vec::new(); n];
    let mut depth = vec![usize::MAX; n];
    let mut tree_edge = vec![false; m];
    let mut order = Vec::with_capacity(n);
    let mut comp_order = Vec::with_capacity(components.len());
    let mut roots = Vec::new();
    let mut actual_roots: Vec<Vec<NodeId>> = Vec::with_capacity(components.len());
    let mut comp_of = vec![usize::MAX; n];
    for (ci, comp) in components.iter().enumerate() {
        for &v in comp {
            comp_of[v] = ci;
        }
        let mut in_comp = vec![false; n];
        for &v in comp {
            in_comp[v] = true;
        }
        let mut visited = vec![false; n];
        let mut queue: VecDeque<NodeId> = VecDeque::new();
        let mut comp_roots_actual: Vec<NodeId> = Vec::new();
        let mut seeds: Vec<NodeId> = comp_roots.get(ci).cloned().unwrap_or_default();
        if seeds.is_empty() {
            if let Some(&first) = comp.first() {
                seeds.push(first);
            }
        }
        let mut seed_pos = 0usize;
        let mut comp_order_now: Vec<NodeId> = Vec::new();
        loop {
            while seed_pos < seeds.len() {
                let r = seeds[seed_pos];
                seed_pos += 1;
                if visited[r] || !in_comp[r] {
                    continue;
                }
                visited[r] = true;
                depth[r] = 0;
                queue.push_back(r);
                comp_roots_actual.push(r);
                roots.push(r);
            }
            while let Some(u) = queue.pop_front() {
                comp_order_now.push(u);
                order.push(u);
                for (v, ei) in ordered_neighbors(graph, u, prefer_directed) {
                    if !in_comp[v] || visited[v] {
                        continue;
                    }
                    visited[v] = true;
                    parent[v] = Some(u);
                    parent_edge[v] = Some(ei);
                    children[u].push(v);
                    depth[v] = depth[u] + 1;
                    tree_edge[ei] = true;
                    queue.push_back(v);
                }
            }
            // Robustness for components that were not actually connected.
            if let Some(&missed) = comp.iter().find(|&&v| !visited[v]) {
                seeds.push(missed);
                continue;
            }
            break;
        }
        comp_order.push(comp_order_now);
        actual_roots.push(comp_roots_actual);
    }
    BfsForest {
        parent,
        parent_edge,
        children,
        depth,
        roots,
        comp_roots: actual_roots,
        components: components.to_vec(),
        comp_order,
        order,
        tree_edge,
        comp_of,
    }
}

/// Lowest common ancestor in a rooted forest (walking parent links).
pub(crate) fn lca(a: NodeId, b: NodeId, parent: &[Option<NodeId>]) -> Option<NodeId> {
    let mut chain = Vec::new();
    let mut cur = Some(a);
    let mut guard = 0usize;
    while let Some(v) = cur {
        chain.push(v);
        guard += 1;
        if guard > parent.len() + 1 {
            break;
        }
        cur = parent.get(v).copied().flatten();
    }
    let mut cur = Some(b);
    let mut guard = 0usize;
    while let Some(v) = cur {
        if chain.contains(&v) {
            return Some(v);
        }
        guard += 1;
        if guard > parent.len() + 1 {
            break;
        }
        cur = parent.get(v).copied().flatten();
    }
    None
}

// ---------------------------------------------------------------------------
// Small route helpers
// ---------------------------------------------------------------------------

fn clean_route(route: Vec<Point>) -> Vec<Point> {
    let mut out = simplify_collinear(&route, 1e-6);
    if out.len() < 2 {
        let p = out.first().copied().unwrap_or(Point::ZERO);
        out = vec![p, p];
    }
    out
}

/// A small rectangular self-loop leaving and re-entering the right border.
pub(crate) fn self_loop_route(rect: &Rect) -> Vec<Point> {
    let c = rect.center();
    let off = (rect.width.min(rect.height) * 0.35).clamp(10.0, 28.0);
    let y0 = c.y - rect.height * 0.22;
    let y1 = c.y + rect.height * 0.22;
    let out = off;
    vec![
        Point::new(rect.right(), y0),
        Point::new(rect.right() + out * 0.6, y0 - out * 0.55),
        Point::new(rect.right() + out * 1.15, c.y),
        Point::new(rect.right() + out * 0.6, y1 + out * 0.55),
        Point::new(rect.right(), y1),
    ]
}

/// Straight, border-clipped route for an edge.  Self-loops get a small loop.
pub(crate) fn straight_route_for(graph: &Graph, ei: EdgeId) -> Vec<Point> {
    let e = &graph.edges[ei];
    if e.source == e.target {
        return self_loop_route(&graph.nodes[e.source].rect());
    }
    let s = &graph.nodes[e.source];
    let t = &graph.nodes[e.target];
    let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
    clean_route(vec![a, b])
}

fn route_length(route: &[Point]) -> f64 {
    route.windows(2).map(|w| w[0].distance(w[1])).sum()
}

fn is_orthogonal_path(route: &[Point], eps: f64) -> bool {
    route
        .windows(2)
        .all(|w| (w[1].x - w[0].x).abs() <= eps || (w[1].y - w[0].y).abs() <= eps)
}

/// True when any segment of `route` passes through the interior (shrunk by
/// `clearance`) of any node.
fn path_hits_any_node(graph: &Graph, route: &[Point], clearance: f64) -> bool {
    for node in &graph.nodes {
        if node.width <= 2.0 * clearance || node.height <= 2.0 * clearance {
            continue;
        }
        let rect = node.rect();
        if route
            .windows(2)
            .any(|w| segment_intersects_rect_interior(w[0], w[1], &rect, clearance))
        {
            return true;
        }
    }
    false
}

/// True when the route crosses the interior of a node other than its endpoints.
fn route_hits_unrelated(graph: &Graph, ei: EdgeId, route: &[Point], margin: f64) -> bool {
    let e = &graph.edges[ei];
    for (ni, node) in graph.nodes.iter().enumerate() {
        if ni == e.source || ni == e.target {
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

fn quadratic_point(p0: Point, p1: Point, p2: Point, t: f64) -> Point {
    let u = 1.0 - t;
    p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t)
}

fn quadratic_samples(p0: Point, p1: Point, p2: Point, steps: usize) -> Vec<Point> {
    let steps = steps.max(2);
    (0..=steps)
        .map(|i| quadratic_point(p0, p1, p2, i as f64 / steps as f64))
        .collect()
}

/// Make an orthogonal polyline look organic by rounding its interior corners
/// with small quadratic arcs.  Endpoints are preserved.
fn round_corners(path: &[Point], max_radius: f64) -> Vec<Point> {
    if path.len() < 3 {
        return path.to_vec();
    }
    let mut out = vec![path[0]];
    for i in 1..path.len() - 1 {
        let a = path[i - 1];
        let b = path[i];
        let c = path[i + 1];
        let ab = b.distance(a);
        let bc = b.distance(c);
        if ab < 1e-6 || bc < 1e-6 {
            continue;
        }
        let r = (ab * 0.4).min(bc * 0.4).min(max_radius);
        let p1 = b + (a - b).normalized() * r;
        let p2 = b + (c - b).normalized() * r;
        for t in [0.25_f64, 0.5, 0.75] {
            out.push(quadratic_point(p1, b, p2, t));
        }
    }
    out.push(*path.last().unwrap());
    out
}

/// Point on the border of `rect` in the direction of `toward` from the node
/// centre, robust even when `toward` itself lies inside the rectangle (the
/// ordinary clip helper would return the interior point in that case).
pub(crate) fn border_point_toward(center: Point, toward: Point, rect: &Rect) -> Point {
    let d = toward - center;
    if d.length() < 1e-9 {
        return center;
    }
    let far = center + d.normalized() * (rect.width + rect.height + 100.0);
    clip_endpoint_to_rect(center, far, rect)
}

/// A quadratic Bezier route pulled towards `anchor` by `strength`.
pub(crate) fn bundle_route(graph: &Graph, ei: EdgeId, strength: f64, anchor: Point) -> Vec<Point> {
    let e = &graph.edges[ei];
    if e.source == e.target {
        return self_loop_route(&graph.nodes[e.source].rect());
    }
    let s = &graph.nodes[e.source];
    let t = &graph.nodes[e.target];
    let cs = s.center;
    let ct = t.center;
    let mid = (cs + ct) * 0.5;
    let k = strength.clamp(0.0, 1.0) * 0.85;
    let mut ctrl = mid.lerp(anchor, k);
    if ctrl.distance(cs) < 1.0 {
        ctrl = cs.lerp(ct, 0.25);
    }
    if ctrl.distance(ct) < 1.0 {
        ctrl = ct.lerp(cs, 0.25);
    }
    let ds = ctrl - cs;
    let dt = ctrl - ct;
    let start = if ds.length() > 1e-6 {
        border_point_toward(cs, ctrl, &s.rect())
    } else {
        border_point_toward(cs, ct, &s.rect())
    };
    let end = if dt.length() > 1e-6 {
        border_point_toward(ct, ctrl, &t.rect())
    } else {
        border_point_toward(ct, cs, &t.rect())
    };
    let steps = 12usize;
    let mut route = quadratic_samples(start, ctrl, end, steps);
    if route.len() < 2 {
        route = vec![start, end];
    }
    route
}

// ---------------------------------------------------------------------------
// Generic obstacle-avoiding orthogonal grid router
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq)]
struct HeapEntry {
    cost: f64,
    state: u32,
}

impl Eq for HeapEntry {}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .partial_cmp(&self.cost)
            .unwrap_or(Ordering::Equal)
            .then_with(|| other.state.cmp(&self.state))
    }
}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn find_coord(coords: &[f64], value: f64) -> Option<usize> {
    coords
        .binary_search_by(|c| c.partial_cmp(&value).unwrap_or(Ordering::Equal))
        .ok()
}

/// Strict interior index range: coordinates in `(lo, hi)` (with a small
/// tolerance so points on an obstacle boundary stay usable).
fn strict_index_range(coords: &[f64], lo: f64, hi: f64) -> (usize, usize) {
    let eps = 1e-7;
    let i0 = coords.partition_point(|&x| x <= lo + eps);
    let i1 = coords.partition_point(|&x| x < hi - eps);
    (i0.min(coords.len()), i1.min(coords.len()))
}

fn outward_vec(side: usize, margin: f64) -> Point {
    match side {
        0 => Point::new(-margin, 0.0),
        1 => Point::new(margin, 0.0),
        2 => Point::new(0.0, -margin),
        _ => Point::new(0.0, margin),
    }
}

fn side_geometry(rect: &Rect, side: usize, margin: f64) -> (Point, Point) {
    let c = rect.center();
    let (port, out) = match side {
        0 => (
            Point::new(rect.left(), c.y),
            Point::new(rect.left() - margin, c.y),
        ),
        1 => (
            Point::new(rect.right(), c.y),
            Point::new(rect.right() + margin, c.y),
        ),
        2 => (
            Point::new(c.x, rect.top()),
            Point::new(c.x, rect.top() - margin),
        ),
        _ => (
            Point::new(c.x, rect.bottom()),
            Point::new(c.x, rect.bottom() + margin),
        ),
    };
    (port, out)
}

const BEND_PENALTY: f64 = 10.0;

/// A sparse visibility grid around all node rectangles.  Built once and reused
/// for every non-tree edge of a layout; A* state is memoised with generation
/// stamps so no allocation or clearing is needed per edge.
pub(crate) struct OrthoGrid {
    xs: Vec<f64>,
    ys: Vec<f64>,
    nx: usize,
    ny: usize,
    blocked_pt: Vec<bool>,
    blocked_h: Vec<bool>,
    blocked_v: Vec<bool>,
    port_cells: Vec<[Option<usize>; 4]>,
    stamp: Vec<u32>,
    dist: Vec<f64>,
    parent: Vec<u32>,
    generation: u32,
    margin: f64,
}

impl OrthoGrid {
    pub(crate) fn new(graph: &Graph, margin: f64) -> Self {
        let margin = margin.max(1.0);
        let n = graph.nodes.len();
        if n == 0 {
            return Self {
                xs: Vec::new(),
                ys: Vec::new(),
                nx: 0,
                ny: 0,
                blocked_pt: Vec::new(),
                blocked_h: Vec::new(),
                blocked_v: Vec::new(),
                port_cells: Vec::new(),
                stamp: Vec::new(),
                dist: Vec::new(),
                parent: Vec::new(),
                generation: 0,
                margin,
            };
        }
        let mut xs: Vec<f64> = Vec::with_capacity(3 * n + 2);
        let mut ys: Vec<f64> = Vec::with_capacity(3 * n + 2);
        let mut min_l = f64::INFINITY;
        let mut max_r = f64::NEG_INFINITY;
        let mut min_t = f64::INFINITY;
        let mut max_b = f64::NEG_INFINITY;
        for node in &graph.nodes {
            let r = node.rect();
            xs.push(r.left() - margin);
            xs.push(r.right() + margin);
            xs.push(r.center().x);
            ys.push(r.top() - margin);
            ys.push(r.bottom() + margin);
            ys.push(r.center().y);
            min_l = min_l.min(r.left());
            max_r = max_r.max(r.right());
            min_t = min_t.min(r.top());
            max_b = max_b.max(r.bottom());
        }
        xs.push(min_l - 2.0 * margin);
        xs.push(max_r + 2.0 * margin);
        ys.push(min_t - 2.0 * margin);
        ys.push(max_b + 2.0 * margin);
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
        ys.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
        xs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        ys.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let nx = xs.len();
        let ny = ys.len();

        // --- blocked grid points (strictly inside an inflated rectangle) ---
        let stride = ny + 1;
        let mut diff = vec![0i32; (nx + 1) * stride];
        for node in &graph.nodes {
            let r = node.rect();
            let (il, ir) = strict_index_range(&xs, r.left() - margin, r.right() + margin);
            let (jl, jr) = strict_index_range(&ys, r.top() - margin, r.bottom() + margin);
            if il < ir && jl < jr {
                diff[il * stride + jl] += 1;
                diff[ir * stride + jl] -= 1;
                diff[il * stride + jr] -= 1;
                diff[ir * stride + jr] += 1;
            }
        }
        let mut blocked_pt = vec![false; nx * ny];
        for i in 0..nx {
            for j in 0..ny {
                let idx = i * stride + j;
                let v = diff[idx]
                    + if i > 0 { diff[(i - 1) * stride + j] } else { 0 }
                    + if j > 0 { diff[i * stride + j - 1] } else { 0 }
                    - if i > 0 && j > 0 {
                        diff[(i - 1) * stride + j - 1]
                    } else {
                        0
                    };
                diff[idx] = v;
                blocked_pt[i * ny + j] = v > 0;
            }
        }

        // --- blocked horizontal grid edges ---
        let edges_x = nx.saturating_sub(1);
        let mut blocked_h = vec![false; ny * edges_x];
        if edges_x > 0 {
            let mut hdiff = vec![0i32; ny * (nx + 1)];
            for node in &graph.nodes {
                let r = node.rect();
                let (il, ir) = strict_index_range(&xs, r.left() - margin, r.right() + margin);
                let (jl, jr) = strict_index_range(&ys, r.top() - margin, r.bottom() + margin);
                if il >= ir || jl >= jr {
                    continue;
                }
                let i0 = il.saturating_sub(1);
                let i1 = ir.min(edges_x);
                if i0 >= i1 {
                    continue;
                }
                for j in jl..jr {
                    let row = j * (nx + 1);
                    hdiff[row + i0] += 1;
                    hdiff[row + i1] -= 1;
                }
            }
            for j in 0..ny {
                let mut run = 0i32;
                for i in 0..edges_x {
                    run += hdiff[j * (nx + 1) + i];
                    blocked_h[j * edges_x + i] = run > 0;
                }
            }
        }

        // --- blocked vertical grid edges ---
        let edges_y = ny.saturating_sub(1);
        let mut blocked_v = vec![false; nx * edges_y];
        if edges_y > 0 {
            let mut vdiff = vec![0i32; nx * (ny + 1)];
            for node in &graph.nodes {
                let r = node.rect();
                let (il, ir) = strict_index_range(&xs, r.left() - margin, r.right() + margin);
                let (jl, jr) = strict_index_range(&ys, r.top() - margin, r.bottom() + margin);
                if il >= ir || jl >= jr {
                    continue;
                }
                let j0 = jl.saturating_sub(1);
                let j1 = jr.min(edges_y);
                if j0 >= j1 {
                    continue;
                }
                for i in il..ir {
                    let col = i * (ny + 1);
                    vdiff[col + j0] += 1;
                    vdiff[col + j1] -= 1;
                }
            }
            for i in 0..nx {
                let mut run = 0i32;
                for j in 0..edges_y {
                    run += vdiff[i * (ny + 1) + j];
                    blocked_v[i * edges_y + j] = run > 0;
                }
            }
        }

        // --- outward grid cell for every side of every node ---
        let mut port_cells = vec![[None; 4]; n];
        for (ni, node) in graph.nodes.iter().enumerate() {
            let r = node.rect();
            let mut cells: [Option<usize>; 4] = [None; 4];
            for (side, slot) in cells.iter_mut().enumerate() {
                let (_, out) = side_geometry(&r, side, margin);
                if let (Some(i), Some(j)) = (find_coord(&xs, out.x), find_coord(&ys, out.y)) {
                    let cell = i * ny + j;
                    if cell < blocked_pt.len() && !blocked_pt[cell] {
                        *slot = Some(cell);
                    }
                }
            }
            port_cells[ni] = cells;
        }

        let states = nx * ny * 4;
        Self {
            xs,
            ys,
            nx,
            ny,
            blocked_pt,
            blocked_h,
            blocked_v,
            port_cells,
            stamp: vec![0; states],
            dist: vec![0.0; states],
            parent: vec![0; states],
            generation: 0,
            margin,
        }
    }

    fn cell_point(&self, cell: usize) -> Point {
        let i = cell / self.ny;
        let j = cell % self.ny;
        Point::new(self.xs[i], self.ys[j])
    }

    /// Obstacle-avoiding orthogonal route between two nodes.  Returns `None`
    /// when the grid has no valid port or no path.
    pub(crate) fn route(&mut self, s: usize, t: usize) -> Option<Vec<Point>> {
        if s == t
            || self.nx == 0
            || self.ny == 0
            || s >= self.port_cells.len()
            || t >= self.port_cells.len()
        {
            return None;
        }
        let nx = self.nx;
        let ny = self.ny;
        let edges_x = nx.saturating_sub(1);
        let edges_y = ny.saturating_sub(1);
        let total_states = nx * ny * 4;

        // Bump generation without overflow.
        if self.generation == u32::MAX {
            self.stamp.iter_mut().for_each(|x| *x = 0);
            self.generation = 1;
        } else {
            self.generation += 1;
        }
        let gen = self.generation;

        let goals: Vec<(usize, usize, usize)> = (0..4)
            .filter_map(|side| {
                self.port_cells[t][side].map(|cell| (side, cell, [1usize, 0, 3, 2][side]))
            })
            .collect();
        if goals.is_empty() {
            return None;
        }
        let goal_coords: Vec<Point> = goals
            .iter()
            .map(|&(_, cell, _)| self.cell_point(cell))
            .collect();
        let heuristic = |cell: usize, xs: &[f64], ys: &[f64]| -> f64 {
            let i = cell / ny;
            let j = cell % ny;
            let x = xs[i];
            let y = ys[j];
            goal_coords
                .iter()
                .map(|p| (p.x - x).abs() + (p.y - y).abs())
                .fold(f64::INFINITY, f64::min)
        };

        let mut heap: BinaryHeap<HeapEntry> = BinaryHeap::new();
        for side in 0..4 {
            if let Some(cell) = self.port_cells[s][side] {
                let dir = side;
                let state = cell * 4 + dir;
                if state >= total_states {
                    continue;
                }
                let g = self.margin;
                if self.stamp[state] != gen || g < self.dist[state] {
                    self.stamp[state] = gen;
                    self.dist[state] = g;
                    self.parent[state] = u32::MAX;
                    let h = heuristic(cell, &self.xs, &self.ys);
                    heap.push(HeapEntry {
                        cost: g + h,
                        state: state as u32,
                    });
                }
            }
        }
        if heap.is_empty() {
            return None;
        }

        let mut best_total = f64::INFINITY;
        let mut best_state: Option<(u32, usize)> = None; // (state, goal side)
        let mut guard = 0usize;
        while let Some(entry) = heap.pop() {
            guard += 1;
            if guard > total_states.saturating_mul(2).max(10_000) {
                break;
            }
            if entry.cost >= best_total - 1e-12 {
                break;
            }
            let state = entry.state as usize;
            if state >= total_states || self.stamp[state] != gen {
                continue;
            }
            let g = self.dist[state];
            let cell = state / 4;
            let dir = state % 4;
            let i = cell / ny;
            let j = cell % ny;
            let h = heuristic(cell, &self.xs, &self.ys);
            if g + h > entry.cost + 1e-7 {
                continue; // stale heap entry
            }
            for (gi, &(side, gcell, inward)) in goals.iter().enumerate() {
                if cell == gcell {
                    let pen = if dir == inward { 0.0 } else { BEND_PENALTY };
                    let total = g + self.margin + pen;
                    if total < best_total {
                        best_total = total;
                        best_state = Some((state as u32, side));
                    }
                    let _ = gi;
                }
            }
            if g + h >= best_total {
                continue;
            }
            // Expand in four directions.
            for nd in 0..4usize {
                if nd == (dir ^ 1) {
                    continue;
                }
                let (ni, nj) = match nd {
                    0 => {
                        if i == 0 {
                            continue;
                        }
                        (i - 1, j)
                    }
                    1 => {
                        if i + 1 >= nx {
                            continue;
                        }
                        (i + 1, j)
                    }
                    2 => {
                        if j == 0 {
                            continue;
                        }
                        (i, j - 1)
                    }
                    _ => {
                        if j + 1 >= ny {
                            continue;
                        }
                        (i, j + 1)
                    }
                };
                let ncell = ni * ny + nj;
                if self.blocked_pt[ncell] {
                    continue;
                }
                let blocked = match nd {
                    0 => edges_x == 0 || self.blocked_h[j * edges_x + (i - 1)],
                    1 => edges_x == 0 || self.blocked_h[j * edges_x + i],
                    2 => edges_y == 0 || self.blocked_v[i * edges_y + (j - 1)],
                    _ => edges_y == 0 || self.blocked_v[i * edges_y + j],
                };
                if blocked {
                    continue;
                }
                let step = match nd {
                    0 | 1 => (self.xs[ni] - self.xs[i]).abs(),
                    _ => (self.ys[nj] - self.ys[j]).abs(),
                };
                let ng = g + step + if nd != dir { BEND_PENALTY } else { 0.0 };
                let nstate = ncell * 4 + nd;
                let h_new = heuristic(ncell, &self.xs, &self.ys);
                if ng + h_new >= best_total - 1e-12 {
                    continue;
                }
                if self.stamp[nstate] != gen || ng < self.dist[nstate] - 1e-9 {
                    self.stamp[nstate] = gen;
                    self.dist[nstate] = ng;
                    self.parent[nstate] = state as u32;
                    heap.push(HeapEntry {
                        cost: ng + h_new,
                        state: nstate as u32,
                    });
                }
            }
        }

        let (goal_state, goal_side) = best_state?;
        // Reconstruct the chain of states.
        let mut chain: Vec<usize> = Vec::new();
        let mut cur = goal_state as usize;
        let mut guard = 0usize;
        loop {
            chain.push(cur);
            let p = self.parent[cur];
            if p == u32::MAX {
                break;
            }
            cur = p as usize;
            guard += 1;
            if guard > total_states + 4 {
                break;
            }
        }
        chain.reverse();
        let start_state = chain[0];
        let start_dir = start_state % 4;
        let start_cell = start_state / 4;
        let start_pt = self.cell_point(start_cell);
        let start_border = start_pt - outward_vec(start_dir, self.margin);
        let goal_pt = self.cell_point(goal_state as usize / 4);
        let goal_border = goal_pt - outward_vec(goal_side, self.margin);

        let mut route: Vec<Point> = Vec::with_capacity(chain.len() + 2);
        route.push(start_border);
        let mut last_cell = usize::MAX;
        for &state in &chain {
            let cell = state / 4;
            if cell != last_cell {
                route.push(self.cell_point(cell));
                last_cell = cell;
            }
        }
        route.push(goal_border);
        Some(clean_route(route))
    }
}

/// Generic non-tree edge router used by the tree and balloon layouts.
struct Router<'a> {
    graph: &'a Graph,
    margin: f64,
    grid: Option<OrthoGrid>,
}

impl<'a> Router<'a> {
    fn new(graph: &'a Graph) -> Self {
        Self {
            graph,
            margin: ROUTE_CLEARANCE,
            grid: None,
        }
    }

    /// Exact obstacle-avoiding A* uses a dense visibility grid.  For very large
    /// graphs we fall back to the cheaper L/Z candidate router to keep the
    /// runtime bounded; this is documented in `docs/algorithms/trees_radial.md`.
    fn grid_allowed(&self) -> bool {
        self.graph.nodes.len() <= 110
    }

    fn ensure_grid(&mut self) {
        if self.grid.is_none() && self.grid_allowed() {
            self.grid = Some(OrthoGrid::new(self.graph, self.margin));
        }
    }

    fn try_candidate(&self, ei: EdgeId) -> Option<Vec<Point>> {
        let e = &self.graph.edges[ei];
        if e.source == e.target {
            return Some(self_loop_route(&self.graph.nodes[e.source].rect()));
        }
        let rs = self.graph.nodes[e.source].rect();
        let rt = self.graph.nodes[e.target].rect();
        let m = self.margin;
        let mut best: Option<(f64, Vec<Point>)> = None;
        for ss in 0..4usize {
            let (a, ao) = side_geometry(&rs, ss, m);
            for ts in 0..4usize {
                let (b, bo) = side_geometry(&rt, ts, m);
                let mut cands: Vec<Vec<Point>> = Vec::new();
                if (ao.x - bo.x).abs() < 1e-6 || (ao.y - bo.y).abs() < 1e-6 {
                    cands.push(vec![a, ao, bo, b]);
                }
                cands.push(vec![a, ao, Point::new(bo.x, ao.y), bo, b]);
                cands.push(vec![a, ao, Point::new(ao.x, bo.y), bo, b]);
                if (a.x - b.x).abs() < 1e-6 || (a.y - b.y).abs() < 1e-6 {
                    cands.push(vec![a, b]);
                }
                for raw in cands {
                    if !is_orthogonal_path(&raw, 1e-6) {
                        continue;
                    }
                    let route = clean_route(raw);
                    if route.len() < 2 {
                        continue;
                    }
                    if path_hits_any_node(self.graph, &route, 0.75) {
                        continue;
                    }
                    let score = route_length(&route) + 25.0 * route.len().saturating_sub(2) as f64;
                    if best.as_ref().map_or(true, |(bs, _)| score < *bs - 1e-9) {
                        best = Some((score, route));
                    }
                }
            }
        }
        best.map(|(_, r)| r)
    }

    fn orthogonal_route(&mut self, ei: EdgeId) -> Vec<Point> {
        let e = &self.graph.edges[ei];
        if e.source == e.target {
            return self_loop_route(&self.graph.nodes[e.source].rect());
        }
        if let Some(r) = self.try_candidate(ei) {
            return r;
        }
        self.ensure_grid();
        if let Some(grid) = self.grid.as_mut() {
            if let Some(r) = grid.route(e.source, e.target) {
                return r;
            }
        }
        straight_route_for(self.graph, ei)
    }

    fn organic_route(&mut self, ei: EdgeId) -> Vec<Point> {
        let straight = straight_route_for(self.graph, ei);
        if self.graph.edges[ei].source == self.graph.edges[ei].target {
            return straight;
        }
        if !route_hits_unrelated(self.graph, ei, &straight, 0.5) {
            return straight;
        }
        if self.grid_allowed() {
            self.ensure_grid();
            let grid_route = if let Some(grid) = self.grid.as_mut() {
                grid.route(self.graph.edges[ei].source, self.graph.edges[ei].target)
            } else {
                None
            };
            if let Some(path) = grid_route {
                return round_corners(&path, self.margin);
            }
        }
        if let Some(r) = self.try_candidate(ei) {
            return round_corners(&r, self.margin);
        }
        straight
    }

    fn bundled_route(&mut self, ei: EdgeId, strength: f64, anchor: Point) -> Vec<Point> {
        bundle_route(self.graph, ei, strength, anchor)
    }
}

/// Compute routes for every edge that is **not** a tree edge.  Tree edges are
/// left untouched (the caller has already routed them).  `parent` is the BFS
/// parent array used to pick an LCA anchor for bundled routing; `center` is
/// the fallback anchor.
pub(crate) fn route_non_tree_edges(
    graph: &mut Graph,
    tree_edge: &[bool],
    routing: RoutingStyle,
    bundling_strength: f64,
    parent: Option<&[Option<NodeId>]>,
    center: Point,
) {
    let m = graph.edges.len();
    let mut routes: Vec<Option<Vec<Point>>> = vec![None; m];
    {
        let mut router = Router::new(graph);
        for ei in 0..m {
            if tree_edge.get(ei).copied().unwrap_or(false) {
                continue;
            }
            let e = &graph.edges[ei];
            let route = match routing {
                RoutingStyle::Straight => straight_route_for(graph, ei),
                RoutingStyle::Orthogonal | RoutingStyle::Octilinear => router.orthogonal_route(ei),
                RoutingStyle::Organic | RoutingStyle::Polyline | RoutingStyle::Curved => {
                    router.organic_route(ei)
                }
                RoutingStyle::Bundled => {
                    if e.source == e.target {
                        self_loop_route(&graph.nodes[e.source].rect())
                    } else {
                        let anchor = match parent {
                            Some(p) => lca(e.source, e.target, p)
                                .map(|v| graph.nodes[v].center)
                                .unwrap_or(center),
                            None => center,
                        };
                        router.bundled_route(ei, bundling_strength, anchor)
                    }
                }
            };
            routes[ei] = Some(route);
        }
    }
    for (ei, route) in routes.into_iter().enumerate() {
        if let Some(route) = route {
            graph.edges[ei].route = route;
        }
    }
}

/// Place all edge labels on their routes (above/left of the path near the
/// preferred ratio).  Used when `place_edge_labels` is enabled.
pub(crate) fn place_edge_labels(graph: &mut Graph) {
    let routes: Vec<Vec<Point>> = graph
        .edges
        .iter()
        .map(|e| e.effective_route(graph))
        .collect();
    for (ei, edge) in graph.edges.iter_mut().enumerate() {
        let route = &routes[ei];
        for (li, label) in edge.labels.iter_mut().enumerate() {
            if route.len() < 2 {
                label.position = None;
                continue;
            }
            let t = label.preferred_ratio.clamp(0.0, 1.0);
            let p = point_at_fraction(route, t);
            // Local tangent around the preferred point.
            let t0 = (t - 0.01).clamp(0.0, 1.0);
            let t1 = (t + 0.01).clamp(0.0, 1.0);
            let a = point_at_fraction(route, t0);
            let b = point_at_fraction(route, t1);
            let mut tan = b - a;
            if tan.length() < 1e-9 {
                tan = Point::new(1.0, 0.0);
            }
            let mut perp = Point::new(-tan.y, tan.x).normalized();
            if perp.y > 0.0 || (perp.y.abs() <= 1e-9 && perp.x > 0.0) {
                perp = Point::new(-perp.x, -perp.y);
            }
            let off = label.height * 0.5 + 4.0 + li as f64 * (label.height + 2.0);
            label.position = Some(p + perp * off);
        }
    }
}

// ===========================================================================
// Directed tidy tree layout
// ===========================================================================

fn sketch_cmp(a: Point, b: Point, ia: NodeId, ib: NodeId) -> Ordering {
    a.x.partial_cmp(&b.x)
        .unwrap_or(Ordering::Equal)
        .then_with(|| a.y.partial_cmp(&b.y).unwrap_or(Ordering::Equal))
        .then_with(|| ia.cmp(&ib))
}

/// Group the children of every node by node type (colour / label) while
/// preserving the previous order inside a type.  This is the "Node Types"
/// sorting criterion shared by the tree, balloon and radial layouts.
pub(crate) fn group_children_by_type(
    graph: &Graph,
    options: &LayoutOptions,
    children: &mut [Vec<NodeId>],
) {
    if matches!(options.node_types, NodeTypePolicy::None) {
        return;
    }
    for list in children.iter_mut() {
        list.sort_by(|&a, &b| {
            let ka = options.node_types.key_for(graph, a);
            let kb = options.node_types.key_for(graph, b);
            (ka.is_none(), ka).cmp(&(kb.is_none(), kb))
        });
    }
}

fn component_sketch_bounds(comp: &[NodeId], initial: &[Point]) -> (f64, f64) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    for &v in comp {
        min_x = min_x.min(initial[v].x);
        min_y = min_y.min(initial[v].y);
    }
    (min_x, min_y)
}

/// Shelf-pack component bounding boxes.  Nodes are assumed to hold their
/// component-local coordinates.  Returns the total translation applied to each
/// component (including the final shift so the drawing starts at `(margin, margin)`).
fn shelf_pack_components(
    graph: &mut Graph,
    comps: &[Vec<NodeId>],
    gap: f64,
    margin: f64,
) -> Vec<Point> {
    if comps.is_empty() {
        return Vec::new();
    }
    let bboxes: Vec<Rect> = comps.iter().map(|c| graph.bounds_of(c)).collect();
    let total_area: f64 = bboxes
        .iter()
        .map(|b| b.width.max(1.0) * b.height.max(1.0))
        .sum();
    let max_w = bboxes.iter().map(|b| b.width).fold(0.0_f64, f64::max);
    let row_limit = (total_area.sqrt() * 1.8).max(max_w).max(1.0);
    let gap = gap.max(0.0);
    let mut cursor_x = 0.0;
    let mut row_top = 0.0;
    let mut row_h = 0.0;
    let mut offsets = vec![Point::ZERO; comps.len()];
    for (i, comp) in comps.iter().enumerate() {
        let w = bboxes[i].width;
        let h = bboxes[i].height;
        if cursor_x > 0.0 && cursor_x + w > row_limit + 1e-9 {
            cursor_x = 0.0;
            row_top += row_h + gap;
            row_h = 0.0;
        }
        let delta = Point::new(cursor_x - bboxes[i].left(), row_top - bboxes[i].top());
        for &v in comp {
            graph.nodes[v].center += delta;
        }
        offsets[i] = delta;
        cursor_x += w + gap;
        row_h = row_h.max(h);
    }
    let all = graph.all_bounds();
    let shift = Point::new(margin.max(0.0) - all.left(), margin.max(0.0) - all.top());
    for node in &mut graph.nodes {
        node.center += shift;
    }
    for off in &mut offsets {
        *off += shift;
    }
    offsets
}

/// Contour of a subtree: sorted `(layer, left, right)` extents.  Layers that
/// are not present are omitted; long-leaf corridors occupy all intermediate
/// layers.
#[derive(Clone, Default)]
struct Contour {
    items: Vec<(usize, f64, f64)>,
}

impl Contour {
    fn add_interval(&mut self, layer: usize, left: f64, right: f64) {
        match self.items.binary_search_by_key(&layer, |&(l, _, _)| l) {
            Ok(i) => {
                let item = &mut self.items[i];
                item.1 = item.1.min(left);
                item.2 = item.2.max(right);
            }
            Err(i) => self.items.insert(i, (layer, left, right)),
        }
    }

    fn shift(&mut self, delta: f64) {
        for item in &mut self.items {
            item.1 += delta;
            item.2 += delta;
        }
    }

    fn merge(&mut self, other: &Contour) {
        let mut out = Vec::with_capacity(self.items.len() + other.items.len());
        let mut i = 0usize;
        let mut j = 0usize;
        while i < self.items.len() || j < other.items.len() {
            if j >= other.items.len()
                || (i < self.items.len() && self.items[i].0 < other.items[j].0)
            {
                out.push(self.items[i]);
                i += 1;
            } else if i >= self.items.len() || other.items[j].0 < self.items[i].0 {
                out.push(other.items[j]);
                j += 1;
            } else {
                let a = self.items[i];
                let b = other.items[j];
                out.push((a.0, a.1.min(b.1), a.2.max(b.2)));
                i += 1;
                j += 1;
            }
        }
        self.items = out;
    }
}

fn needed_shift(left: &Contour, right: &Contour, gap: f64) -> f64 {
    let mut shift = 0.0_f64;
    for &(layer, l, _r) in &right.items {
        if let Ok(i) = left.items.binary_search_by_key(&layer, |&(l, _, _)| l) {
            let (_, _, left_right) = left.items[i];
            let need = left_right + gap - l;
            if need > shift {
                shift = need;
            }
        }
    }
    shift
}

struct TidyCtx<'a> {
    children: &'a [Vec<NodeId>],
    layer: &'a [usize],
    depth: &'a [usize],
    is_stacked: &'a [bool],
    stacked_side: &'a [Option<bool>],
    long_leaf: &'a [bool],
    widths: &'a [f64],
    x: &'a mut [f64],
    hgap: f64,
    stack_gap: f64,
}

impl TidyCtx<'_> {
    fn shift_subtree(&mut self, root: NodeId, delta: f64) {
        let mut stack = vec![root];
        while let Some(u) = stack.pop() {
            self.x[u] += delta;
            for &c in &self.children[u] {
                stack.push(c);
            }
        }
    }

    fn place(&mut self, v: NodeId) -> Contour {
        let kids = self.children[v].clone();
        let mut normal: Vec<NodeId> = Vec::new();
        let mut stacked: Vec<NodeId> = Vec::new();
        for &c in &kids {
            if self.is_stacked[c] {
                stacked.push(c);
            } else {
                normal.push(c);
            }
        }
        let mut combined: Option<Contour> = None;
        for &c in &normal {
            let cc = self.place(c);
            match combined.as_mut() {
                None => combined = Some(cc),
                Some(comb) => {
                    let shift = needed_shift(comb, &cc, self.hgap);
                    if shift > 0.0 {
                        self.shift_subtree(c, shift);
                        let mut shifted = cc.clone();
                        shifted.shift(shift);
                        comb.merge(&shifted);
                    } else {
                        comb.merge(&cc);
                    }
                }
            }
        }
        let x_v = if normal.is_empty() {
            0.0
        } else {
            let first = self.x[normal[0]];
            let last = self.x[*normal.last().unwrap()];
            0.5 * (first + last)
        };
        self.x[v] = x_v;
        let mut contour = combined.unwrap_or_default();
        let w_v = self.widths[v];
        contour.add_interval(self.layer[v], x_v - w_v * 0.5, x_v + w_v * 0.5);
        if self.long_leaf[v] {
            for l in self.depth[v]..=self.layer[v] {
                contour.add_interval(l, x_v - w_v * 0.5, x_v + w_v * 0.5);
            }
        }
        if !stacked.is_empty() {
            let axis = x_v;
            let gap = self.stack_gap;
            for &c in &stacked {
                let left_side = self.stacked_side[c].unwrap_or(false);
                let cw = self.widths[c];
                let cx = if left_side {
                    axis - gap - cw * 0.5
                } else {
                    axis + gap + cw * 0.5
                };
                self.x[c] = cx;
                contour.add_interval(self.layer[c], cx - cw * 0.5, cx + cw * 0.5);
            }
            let min_l = stacked
                .iter()
                .map(|&c| self.layer[c])
                .min()
                .unwrap_or(self.layer[v]);
            let max_l = stacked
                .iter()
                .map(|&c| self.layer[c])
                .max()
                .unwrap_or(self.layer[v]);
            for l in min_l..=max_l {
                contour.add_interval(l, axis - gap, axis + gap);
            }
        }
        contour
    }
}

struct TreeRouting<'a> {
    children: &'a [Vec<NodeId>],
    child_index: &'a [usize],
    layer: &'a [usize],
    is_stacked: &'a [bool],
    stacked_side: &'a [Option<bool>],
    layer_bottom: &'a [f64],
    next_layer_top: &'a [f64],
    offsets: &'a [Point],
    comp_of: &'a [usize],
    orthogonal: bool,
    distributed: bool,
    centered: bool,
    first: f64,
    last: f64,
    edge_bus_alignment: Alignment,
}

impl TreeRouting<'_> {
    fn route(&self, graph: &Graph, p: NodeId, c: NodeId) -> Vec<Point> {
        let parent = &graph.nodes[p];
        let child = &graph.nodes[c];
        let pr = parent.rect();
        let cr = child.rect();
        if self.is_stacked[c] {
            let axis = parent.center.x;
            let left_side = self.stacked_side[c].unwrap_or(false);
            let start = Point::new(axis, pr.bottom());
            let y = child.center.y;
            let attach_x = if left_side { cr.right() } else { cr.left() };
            return clean_route(vec![start, Point::new(axis, y), Point::new(attach_x, y)]);
        }
        let idx = self.child_index[c];
        let k = self.children[p].len().max(1);
        let src_x = if self.distributed {
            pr.left() + pr.width * (idx as f64 + 1.0) / (k as f64 + 1.0)
        } else {
            parent.center.x
        };
        let dst_x = child.center.x;
        let long_edge = self.layer[c] > self.layer[p] + 1;
        if self.orthogonal || long_edge {
            let off_y = self.offsets[self.comp_of[p]].y;
            let gap_top = self.layer_bottom[p] + off_y;
            let gap_bot = self.next_layer_top[p] + off_y;
            let src_y = pr.bottom();
            let dst_y = cr.top();
            let gap_len = (gap_bot - gap_top).max(0.0);
            let frac = match self.edge_bus_alignment {
                Alignment::Top => 0.3,
                Alignment::Center => 0.5,
                Alignment::Bottom => 0.7,
            };
            let mut bus_y = gap_top + gap_len * frac;
            let lo = (src_y + self.first).max(gap_top);
            let hi = (dst_y - self.last).min(gap_bot);
            if lo <= hi {
                bus_y = bus_y.clamp(lo, hi);
            } else {
                bus_y = 0.5 * (gap_top + gap_bot);
            }
            if (src_x - dst_x).abs() < 1e-9 {
                return clean_route(vec![Point::new(src_x, src_y), Point::new(src_x, dst_y)]);
            }
            return clean_route(vec![
                Point::new(src_x, src_y),
                Point::new(src_x, bus_y),
                Point::new(dst_x, bus_y),
                Point::new(dst_x, dst_y),
            ]);
        }
        if self.centered {
            let (a, b) = clip_segment_to_rects(parent.center, &pr, child.center, &cr);
            return clean_route(vec![a, b]);
        }
        clean_route(vec![
            Point::new(src_x, pr.bottom()),
            Point::new(dst_x, cr.top()),
        ])
    }
}

fn layout_core(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    match options.tree.style {
        TreeLayoutStyle::Directed => layout_directed(graph, options),
        TreeLayoutStyle::HorizontalVertical => layout_hv(graph, options, false),
        TreeLayoutStyle::Compact => layout_hv(graph, options, true),
        TreeLayoutStyle::Balloon => {
            // The Balloon tree style shares the quasi-radial engine of the
            // Balloon layout; map the available TreeOptions onto the balloon
            // option set.
            let b = BalloonOptions {
                root_policy: options.tree.root_policy,
                routing: options.tree.routing,
                bundling_strength: options.tree.bundling_strength,
                allow_overlaps: options.tree.allow_overlaps,
                from_sketch: options.tree.from_sketch,
                preferred_child_wedge_degrees: 120.0,
                minimal_edge_length: (options.tree.vertical_spacing * 2.0).max(40.0),
                ..BalloonOptions::default()
            };
            super::balloon::layout_with_options(graph, options, &b)
        }
    }
}

/// Apply the Tree layout for the selected style (Directed, Horizontal-Vertical,
/// Compact or Balloon).
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    if graph.nodes.is_empty() {
        return Ok(());
    }
    if options.tree.act_on_selection_only {
        let selected = selected_flags(graph, options);
        let any_selected = selected.iter().any(|&s| s);
        let all_selected = selected.iter().all(|&s| s);
        if any_selected && !all_selected {
            if let Some(mut sub) = selected_subgraph(graph, &selected) {
                let mut opts = options.clone();
                opts.selected_nodes.clear();
                opts.selected_edges.clear();
                opts.tree.act_on_selection_only = false;
                layout_core(&mut sub.graph, &opts)?;
                copy_subgraph_back(graph, &sub.graph, &sub.node_orig, &sub.edge_orig);
                return Ok(());
            }
        }
    }
    layout_core(graph, options)
}

fn ordered_components(
    graph: &Graph,
    initial: &[Point],
    from_sketch: bool,
    components: Vec<Vec<NodeId>>,
) -> Vec<Vec<NodeId>> {
    let _ = graph;
    let mut comps = components;
    if from_sketch {
        comps.sort_by(|a, b| {
            let (ax, ay) = component_sketch_bounds(a, initial);
            let (bx, by) = component_sketch_bounds(b, initial);
            ax.partial_cmp(&bx)
                .unwrap_or(Ordering::Equal)
                .then_with(|| ay.partial_cmp(&by).unwrap_or(Ordering::Equal))
                .then_with(|| a.first().cmp(&b.first()))
        });
    }
    comps
}

fn layout_directed(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let tree = &options.tree;
    let n = graph.nodes.len();
    let initial: Vec<Point> = graph.nodes.iter().map(|node| node.center).collect();
    let selected = selected_flags(graph, options);

    let components = graph.connected_components();
    let mut comp_roots = roots_for_policy(graph, &components, tree.root_policy, &selected);
    let components = ordered_components(graph, &initial, tree.from_sketch, components);
    if tree.from_sketch {
        // components were reordered after the roots were computed, so recompute
        // them for the reordered components (cheap enough).
        comp_roots = roots_for_policy(graph, &components, tree.root_policy, &selected);
    }
    let forest = bfs_forest(graph, &components, &comp_roots, true);
    let mut children = forest.children.clone();
    if tree.from_sketch {
        for list in &mut children {
            list.sort_by(|&a, &b| sketch_cmp(initial[a], initial[b], a, b));
        }
    }
    group_children_by_type(graph, options, &mut children);
    let mut child_index = vec![0usize; n];
    for list in &children {
        for (i, &c) in list.iter().enumerate() {
            child_index[c] = i;
        }
    }

    let enforce = tree.enforce_global_layering;
    let placement = tree.child_placement;
    let mut layer = vec![0usize; n];
    let mut is_stacked = vec![false; n];
    let mut stacked_side: Vec<Option<bool>> = vec![None; n];

    let hgap = if tree.horizontal_spacing.is_finite() && tree.horizontal_spacing > 0.0 {
        tree.horizontal_spacing
    } else {
        options.node_distance.max(0.0)
    };
    let mut vgap = if tree.vertical_spacing.is_finite() && tree.vertical_spacing > 0.0 {
        tree.vertical_spacing
    } else {
        options.layer_distance.max(0.0)
    };
    let first_len = tree.min_first_segment_length.max(0.0);
    let last_len = tree.min_last_segment_length.max(0.0);
    let orthogonal_edges =
        tree.orthogonal_edge_routing || matches!(tree.routing, RoutingStyle::Orthogonal);
    if orthogonal_edges {
        vgap = vgap.max(first_len + last_len);
    }
    let stack_gap = hgap.max(last_len);

    let widths: Vec<f64> = graph.nodes.iter().map(|node| node.width).collect();
    let heights: Vec<f64> = graph.nodes.iter().map(|node| node.height).collect();

    let mut y_center = vec![0.0_f64; n];
    let mut layer_bottom = vec![0.0_f64; n];
    let mut next_layer_top = vec![0.0_f64; n];

    for ci in 0..components.len() {
        let comp = &components[ci];
        let order_nodes = &forest.comp_order[ci];
        let dmax = comp.iter().map(|&v| forest.depth[v]).max().unwrap_or(0);

        for &v in order_nodes {
            if forest.depth[v] == usize::MAX {
                continue;
            }
            let kids = &children[v];
            if kids.is_empty() {
                continue;
            }
            if enforce {
                for &c in kids {
                    layer[c] = layer[v] + 1;
                }
                continue;
            }
            match placement {
                ChildPlacement::SiblingsInSameLayer => {
                    for &c in kids {
                        layer[c] = layer[v] + 1;
                    }
                }
                ChildPlacement::AllLeavesSameLayer => {
                    for &c in kids {
                        if children[c].is_empty() {
                            layer[c] = dmax;
                        } else {
                            layer[c] = layer[v] + 1;
                        }
                    }
                }
                ChildPlacement::LeavesStacked
                | ChildPlacement::LeavesStackedLeft
                | ChildPlacement::LeavesStackedRight => {
                    if kids.iter().all(|&c| children[c].is_empty()) {
                        for (i, &c) in kids.iter().enumerate() {
                            layer[c] = layer[v] + 1 + i;
                            is_stacked[c] = true;
                            stacked_side[c] = match placement {
                                ChildPlacement::LeavesStackedLeft => Some(true),
                                ChildPlacement::LeavesStackedRight => Some(false),
                                _ => Some(i % 2 == 0),
                            };
                        }
                    } else {
                        for &c in kids {
                            layer[c] = layer[v] + 1;
                        }
                    }
                }
            }
        }

        let max_l = comp.iter().map(|&v| layer[v]).max().unwrap_or(0);
        let mut max_h = vec![0.0_f64; max_l + 1];
        for &v in comp {
            max_h[layer[v]] = max_h[layer[v]].max(heights[v]);
        }
        let mut tops = vec![0.0_f64; max_l + 1];
        let mut cur = 0.0;
        for l in 0..=max_l {
            tops[l] = cur;
            cur += max_h[l] + vgap;
        }
        for &v in comp {
            let l = layer[v];
            let h = heights[v];
            let y = match tree.child_alignment {
                Alignment::Top => tops[l] + h * 0.5,
                Alignment::Center => tops[l] + max_h[l] * 0.5,
                Alignment::Bottom => tops[l] + max_h[l] - h * 0.5,
            };
            y_center[v] = y;
            layer_bottom[v] = tops[l] + max_h[l];
            next_layer_top[v] = if l < max_l {
                tops[l + 1]
            } else {
                tops[l] + max_h[l] + vgap
            };
        }

        let long_leaf: Vec<bool> = (0..n)
            .map(|v| {
                if forest.comp_of[v] != ci {
                    return false;
                }
                children[v].is_empty() && !is_stacked[v] && layer[v] > forest.depth[v]
            })
            .collect();
        let mut x = vec![0.0_f64; n];
        {
            let mut ctx = TidyCtx {
                children: &children,
                layer: &layer,
                depth: &forest.depth,
                is_stacked: &is_stacked,
                stacked_side: &stacked_side,
                long_leaf: &long_leaf,
                widths: &widths,
                x: &mut x,
                hgap,
                stack_gap,
            };
            for &root in &forest.comp_roots[ci] {
                ctx.place(root);
            }
        }
        for &v in comp {
            graph.nodes[v].center = Point::new(x[v], y_center[v]);
        }
    }

    let comp_gap = options.component_spacing.max(hgap * 2.0).max(20.0);
    let offsets = shelf_pack_components(graph, &components, comp_gap, options.margin.max(0.0));

    // Route tree edges.
    let tree_routing = TreeRouting {
        children: &children,
        child_index: &child_index,
        layer: &layer,
        is_stacked: &is_stacked,
        stacked_side: &stacked_side,
        layer_bottom: &layer_bottom,
        next_layer_top: &next_layer_top,
        offsets: &offsets,
        comp_of: &forest.comp_of,
        orthogonal: orthogonal_edges,
        distributed: matches!(
            tree.port_style,
            PortStyle::BorderDistributed | PortStyle::ConsiderPortConstraints
        ),
        centered: tree.port_style == PortStyle::NodeCentered,
        first: first_len,
        last: last_len,
        edge_bus_alignment: tree.edge_bus_alignment,
    };
    let mut tree_routes: Vec<(EdgeId, Vec<Point>)> = Vec::new();
    for comp in &components {
        for &v in comp {
            for &c in &children[v] {
                if let Some(ei) = forest.parent_edge[c] {
                    let mut route = tree_routing.route(graph, v, c);
                    if graph.edges[ei].source == c && graph.edges[ei].target == v {
                        route.reverse();
                    }
                    tree_routes.push((ei, route));
                }
            }
        }
    }
    for (ei, route) in tree_routes {
        graph.edges[ei].route = route;
    }

    let all = graph.all_bounds();
    let center = all.center();
    let non_tree_routing = if orthogonal_edges && tree.routing == RoutingStyle::Straight {
        RoutingStyle::Orthogonal
    } else {
        tree.routing
    };
    route_non_tree_edges(
        graph,
        &forest.tree_edge,
        non_tree_routing,
        tree.bundling_strength,
        Some(&forest.parent),
        center,
    );

    Ok(())
}

// ===========================================================================
// Horizontal-Vertical / Compact recursive block tree layout
// ===========================================================================

struct HvCtx<'a> {
    children: &'a [Vec<NodeId>],
    widths: &'a [f64],
    heights: &'a [f64],
    pos: &'a mut [Point],
    vertical: &'a mut [bool],
    selected: &'a [bool],
    any_selected: bool,
    compact: bool,
    target: f64,
    hgap: f64,
    vgap: f64,
}

impl HvCtx<'_> {
    fn shift_subtree(&mut self, root: NodeId, delta: Point) {
        let mut stack = vec![root];
        while let Some(u) = stack.pop() {
            self.pos[u] += delta;
            for &c in &self.children[u] {
                stack.push(c);
            }
        }
    }

    /// Returns `(width, height, root offset within the subtree bbox)`.
    fn place(&mut self, v: NodeId) -> (f64, f64, Point) {
        let kids = self.children[v].clone();
        let wv = self.widths[v];
        let hv = self.heights[v];
        if kids.is_empty() {
            self.pos[v] = Point::new(wv * 0.5, hv * 0.5);
            return (wv, hv, Point::new(wv * 0.5, hv * 0.5));
        }
        let boxes: Vec<(f64, f64, Point)> = kids.iter().map(|&c| self.place(c)).collect();
        let k = kids.len() as f64;
        let row_w = boxes.iter().map(|b| b.0).sum::<f64>() + self.hgap * (k - 1.0);
        let row_h = boxes.iter().map(|b| b.1).fold(0.0_f64, f64::max);
        let col_w = boxes.iter().map(|b| b.0).fold(0.0_f64, f64::max);
        let col_h = boxes.iter().map(|b| b.1).sum::<f64>() + self.vgap * (k - 1.0);
        let h_total_w = row_w.max(wv);
        let h_total_h = hv + self.vgap + row_h;
        let v_total_w = wv + self.hgap + col_w;
        let v_total_h = col_h.max(hv);
        let vertical = if self.any_selected {
            self.selected[v]
        } else if self.compact {
            let target = self.target.max(1e-6);
            let ratio_h = (h_total_w.max(1e-6) / h_total_h.max(1e-6)) / target;
            let ratio_v = (v_total_w.max(1e-6) / v_total_h.max(1e-6)) / target;
            (ratio_v.ln().abs() + 1e-9) < ratio_h.ln().abs()
        } else {
            false
        };
        self.vertical[v] = vertical;

        if vertical {
            let extra = (hv - col_h).max(0.0);
            let start_y = extra * 0.5;
            let x_off = wv + self.hgap;
            let mut cursor = 0.0_f64;
            for (i, &c) in kids.iter().enumerate() {
                let offset = Point::new(x_off, start_y + cursor);
                self.shift_subtree(c, offset);
                cursor += boxes[i].1 + self.vgap;
            }
            let total_w = wv + self.hgap + col_w;
            let total_h = col_h.max(hv);
            let root = Point::new(wv * 0.5, total_h * 0.5);
            self.pos[v] = root;
            (total_w, total_h, root)
        } else {
            let extra = (wv - row_w).max(0.0);
            let start_x = extra * 0.5;
            let y_off = hv + self.vgap;
            let mut cursor = 0.0_f64;
            for (i, &c) in kids.iter().enumerate() {
                let offset = Point::new(start_x + cursor, y_off);
                self.shift_subtree(c, offset);
                cursor += boxes[i].0 + self.hgap;
            }
            let total_w = row_w.max(wv);
            let total_h = hv + self.vgap + row_h;
            let root = Point::new(total_w * 0.5, hv * 0.5);
            self.pos[v] = root;
            (total_w, total_h, root)
        }
    }
}

fn bus_offset(gap: f64, first: f64, last: f64, frac: f64) -> f64 {
    if gap <= 1e-9 {
        return 0.0;
    }
    let lo = first.clamp(0.0, gap);
    let hi = (gap - last).clamp(0.0, gap);
    let mut pos = gap * frac;
    if lo <= hi {
        pos = pos.clamp(lo, hi);
    }
    pos
}

fn layout_hv(graph: &mut Graph, options: &LayoutOptions, compact: bool) -> LayoutResult<()> {
    let tree = &options.tree;
    let n = graph.nodes.len();
    let initial: Vec<Point> = graph.nodes.iter().map(|node| node.center).collect();
    let selected = selected_flags(graph, options);

    let components_orig = graph.connected_components();
    let components = ordered_components(graph, &initial, tree.from_sketch, components_orig);
    let comp_roots = roots_for_policy(graph, &components, tree.root_policy, &selected);
    let forest = bfs_forest(graph, &components, &comp_roots, true);
    let mut children = forest.children.clone();
    if tree.from_sketch {
        for list in &mut children {
            list.sort_by(|&a, &b| sketch_cmp(initial[a], initial[b], a, b));
        }
    }
    group_children_by_type(graph, options, &mut children);
    let widths: Vec<f64> = graph.nodes.iter().map(|node| node.width).collect();
    let heights: Vec<f64> = graph.nodes.iter().map(|node| node.height).collect();

    let mut hgap = if tree.horizontal_spacing.is_finite() && tree.horizontal_spacing > 0.0 {
        tree.horizontal_spacing
    } else {
        options.node_distance.max(0.0)
    };
    let mut vgap = if tree.vertical_spacing.is_finite() && tree.vertical_spacing > 0.0 {
        tree.vertical_spacing
    } else {
        options.layer_distance.max(0.0)
    };
    let first_len = tree.min_first_segment_length.max(0.0);
    let last_len = tree.min_last_segment_length.max(0.0);
    // Both HV and Compact use orthogonal bus edges, so reserve room for the
    // minimum first/last segments as well.
    hgap = hgap.max(first_len + last_len);
    vgap = vgap.max(first_len + last_len);

    let any_selected = selected.iter().any(|&s| s);
    let target = if tree.use_aspect_ratio {
        let b = graph.all_bounds();
        if b.width > 0.0 && b.height > 0.0 {
            b.width / b.height
        } else {
            1.0
        }
    } else if tree.compact_aspect_ratio.is_finite() && tree.compact_aspect_ratio > 0.0 {
        tree.compact_aspect_ratio
    } else {
        1.0
    };

    let mut pos = vec![Point::ZERO; n];
    let mut vertical = vec![false; n];
    {
        let mut ctx = HvCtx {
            children: &children,
            widths: &widths,
            heights: &heights,
            pos: &mut pos,
            vertical: &mut vertical,
            selected: &selected,
            any_selected,
            compact,
            target,
            hgap,
            vgap,
        };
        for roots in &forest.comp_roots {
            for &root in roots {
                ctx.place(root);
            }
        }
    }
    for v in 0..n {
        graph.nodes[v].center = pos[v];
    }

    let comp_gap = options.component_spacing.max(hgap * 2.0).max(20.0);
    shelf_pack_components(graph, &components, comp_gap, options.margin.max(0.0));

    // Route the tree edges as orthogonal buses.
    let mut routes: Vec<(EdgeId, Vec<Point>)> = Vec::new();
    for comp in &components {
        for &v in comp {
            let kids = &children[v];
            if kids.is_empty() {
                continue;
            }
            let p = &graph.nodes[v];
            let pr = p.rect();
            if vertical[v] {
                let off = bus_offset(hgap, first_len, last_len, 0.5);
                let bus_x = pr.right() + off;
                for &c in kids {
                    let Some(ei) = forest.parent_edge[c] else {
                        continue;
                    };
                    let cr = graph.nodes[c].rect();
                    let start = Point::new(pr.right(), p.center.y);
                    let end = Point::new(cr.left(), graph.nodes[c].center.y);
                    let route = if (start.y - end.y).abs() < 1e-9 {
                        clean_route(vec![start, end])
                    } else {
                        clean_route(vec![
                            start,
                            Point::new(bus_x, start.y),
                            Point::new(bus_x, end.y),
                            end,
                        ])
                    };
                    let mut route = route;
                    if graph.edges[ei].source != v {
                        route.reverse();
                    }
                    routes.push((ei, route));
                }
            } else {
                let off = bus_offset(vgap, first_len, last_len, 0.5);
                let bus_y = pr.bottom() + off;
                for &c in kids {
                    let Some(ei) = forest.parent_edge[c] else {
                        continue;
                    };
                    let cr = graph.nodes[c].rect();
                    let start = Point::new(p.center.x, pr.bottom());
                    let end = Point::new(graph.nodes[c].center.x, cr.top());
                    let route = if (start.x - end.x).abs() < 1e-9 {
                        clean_route(vec![start, end])
                    } else {
                        clean_route(vec![
                            start,
                            Point::new(start.x, bus_y),
                            Point::new(end.x, bus_y),
                            end,
                        ])
                    };
                    let mut route = route;
                    if graph.edges[ei].source != v {
                        route.reverse();
                    }
                    routes.push((ei, route));
                }
            }
        }
    }
    for (ei, route) in routes {
        graph.edges[ei].route = route;
    }

    let all = graph.all_bounds();
    let center = all.center();
    route_non_tree_edges(
        graph,
        &forest.tree_edge,
        tree.routing,
        tree.bundling_strength,
        Some(&forest.parent),
        center,
    );
    Ok(())
}
