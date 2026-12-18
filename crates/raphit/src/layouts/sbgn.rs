//! SBGN layout.
//!
//! SBGN process graphs consist of **process** glyphs and **species** glyphs
//! connected by production / consumption arcs, plus regulatory ("catalysis",
//! "stimulation", "modulation", ...) arcs that must not influence the flow
//! ranking.  Glyphs are grouped into **complexes** and **compartments**
//! (nested group nodes), and edges may connect groups as a whole or cross
//! compartment boundaries.
//!
//! The implementation has three stages:
//!
//! 1. **Glyph classification** — a node is a process if its `style` contains
//!    `sbgn.process` (case insensitive).  In style-less graphs a structural
//!    fallback selects nodes with both incoming and outgoing edges and a
//!    branching degree (or, if none, all internal nodes).
//! 2. **Recursive cluster layout** — every container (a node with children)
//!    is laid out bottom-up: children are arranged inside the group, the
//!    group is resized to enclose them with its `group_insets` padding, and
//!    the group then acts as a single item at its parent level.  Only
//!    *production / consumption* arcs drive this arrangement; they are
//!    collapsed onto the lowest common ancestor of their endpoints.  The
//!    arrangement itself uses the layered engine from
//!    [`super::hierarchical`] (dummy vertices, crossing reduction, isotonic
//!    coordinate assignment, component packing).  Regulatory arcs are
//!    routed afterwards and never force a rank.
//!
//!    Role detection: in the SBGN palette, production arcs carry a `delta`
//!    arrowhead (the edge is directed), consumption arcs have no arrowhead
//!    (the edge is undirected), while catalysis/stimulation/modulation arcs
//!    from a species into a process carry a `white_*` arrowhead and are
//!    therefore directed.  If the graph contains any undirected edge, an
//!    incoming species→process edge is treated as a consumption arc only
//!    when it is undirected; directed incoming edges are regulatory.  If all
//!    edges are directed (a generic graph without arrow information) every
//!    process-adjacent edge is treated as production/consumption so simple
//!    `species → process → species` test graphs still alternate layers.
//!
//!    `fix_content_of_complexes` keeps the current relative positions of the
//!    descendants of a complex-like group (style `sbgn.complex`, or a group
//!    whose content contains no process) whenever its contents are
//!    disconnected; otherwise the group is compacted like any other.
//!
//! 3. **Global edge routing** — all edges (primary and secondary) are routed
//!    on the actual, grouped geometry with an obstacle-avoiding orthogonal
//!    router: first a fast L-shaped search over candidate border ports, then
//!    an A* search on a per-edge Hanan-style grid made of node clearance
//!    lines and the edge's candidate ports.  Back-edges and regulatory edges
//!    are handled by the same router.  When
//!    `sbgn.use_orthogonal_style` is false, regulatory routes are rounded into
//!    smooth curves; primary routes stay orthogonal.  With
//!    `use_orthogonal_style` all routes are orthogonal (classic-orthogonal
//!    look); for flat graphs the crate's `orthogonal::layout_classic` is
//!    tried first and the layered fallback is used when it is unavailable
//!    or does not produce a clean result.
//!
//! `minimum_node_distance`, `minimum_first_segment_length` and
//! `minimum_last_segment_length` configure spacing, port exit stubs and
//! routing clearance.  Orientation is canonicalised by the dispatcher
//! (`Sbgn` honours orientation); this module never reads
//! `options.orientation`.  `use_orthogonal_style` selects the
//! classic-orthogonal SBGN style.

use super::hierarchical::{self, LayeredSettings};
use crate::errors::LayoutResult;
use crate::geometry::{segment_intersects_rect_interior, Point, Rect};
use crate::graph::Graph;
use crate::options::{ComponentStyle, LayerAssignment, LayoutOptions, RoutingStyle};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap, HashMap, HashSet};

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let sb = &options.sbgn;
    let min_node = nonneg(sb.minimum_node_distance, 30.0);
    let first = nonneg(sb.minimum_first_segment_length, 15.0);
    let last = nonneg(sb.minimum_last_segment_length, 15.0);

    if sb.use_orthogonal_style {
        // Classic-orthogonal-like arrangement.  Delegate to the orthogonal
        // layout for flat graphs when it produces a clean result.
        if !graph.has_groups() {
            let backup = graph.clone();
            let mut o = options.clone();
            o.node_distance = min_node.max(1.0);
            o.orthogonal.min_first_segment_length = first;
            o.orthogonal.min_last_segment_length = last;
            o.orthogonal.from_sketch = false;
            if super::orthogonal::layout_classic(graph, &o).is_ok() {
                let clean_struct = crate::validation::structural_issues(graph, 0.75).is_empty();
                let audit = crate::validation::audit_orthogonal(graph, 0.75);
                if clean_struct
                    && audit.is_clean()
                    && audit.explicit_route_edges == graph.edges.len()
                {
                    return Ok(());
                }
            }
            *graph = backup;
        }
        return layout_sbgn(graph, options, true);
    }
    layout_sbgn(graph, options, false)
}

fn nonneg(value: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value.max(0.0)
    } else {
        fallback
    }
}

// ---------------------------------------------------------------------------
// Glyph role classification
// ---------------------------------------------------------------------------

struct GlyphRoles {
    is_process: Vec<bool>,
    primary: Vec<bool>,
}

fn classify_glyphs(graph: &Graph) -> GlyphRoles {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    let mut is_process = vec![false; n];
    let mut any_sbgn_style = false;
    for (i, node) in graph.nodes.iter().enumerate() {
        if let Some(s) = node.style.as_deref() {
            let lower = s.to_ascii_lowercase();
            if lower.contains("sbgn.") {
                any_sbgn_style = true;
            }
            if lower.contains("sbgn.process") {
                is_process[i] = true;
            }
        }
    }
    if !is_process.iter().any(|&b| b) && !any_sbgn_style {
        // Structural fallback for graphs without SBGN glyph styles.
        let mut in_deg = vec![0usize; n];
        let mut out_deg = vec![0usize; n];
        for e in &graph.edges {
            if e.source < n && e.target < n && e.source != e.target {
                out_deg[e.source] += 1;
                in_deg[e.target] += 1;
            }
        }
        let strong: Vec<usize> = (0..n)
            .filter(|&i| in_deg[i] >= 1 && out_deg[i] >= 1 && (in_deg[i] >= 2 || out_deg[i] >= 2))
            .collect();
        if !strong.is_empty() {
            for i in strong {
                is_process[i] = true;
            }
        } else {
            for i in 0..n {
                if in_deg[i] >= 1 && out_deg[i] >= 1 {
                    is_process[i] = true;
                }
            }
        }
    }

    let has_undirected = graph.edges.iter().any(|e| !e.directed);
    let mut primary = vec![false; m];
    for (e, ed) in graph.edges.iter().enumerate() {
        if ed.source >= n || ed.target >= n || ed.source == ed.target {
            continue;
        }
        let sp = is_process[ed.source];
        let tp = is_process[ed.target];
        if !sp && !tp {
            continue;
        }
        if !has_undirected {
            // No arrow information at all: treat every process-adjacent edge
            // as production/consumption.
            primary[e] = true;
        } else if sp {
            // Leaving a process: production (or consumption drawn from the
            // process side).
            primary[e] = true;
        } else {
            // Species -> process: no arrowhead = consumption arc; arrow =
            // catalysis / stimulation / modulation / etc.
            primary[e] = !ed.directed;
        }
    }
    GlyphRoles {
        is_process,
        primary,
    }
}

// ---------------------------------------------------------------------------
// Recursive group arrangement
// ---------------------------------------------------------------------------

struct Arranger<'a> {
    options: &'a LayoutOptions,
    children: Vec<Vec<usize>>,
    is_container: Vec<bool>,
    is_process: Vec<bool>,
    primary: Vec<bool>,
    orth_style: bool,
    fix_content: bool,
}

impl<'a> Arranger<'a> {
    fn new(
        graph: &Graph,
        options: &'a LayoutOptions,
        roles: &GlyphRoles,
        orth_style: bool,
    ) -> Self {
        let children = graph.child_lists();
        let is_container: Vec<bool> = (0..graph.nodes.len())
            .map(|i| !children[i].is_empty())
            .collect();
        Self {
            options,
            children,
            is_container,
            is_process: roles.is_process.clone(),
            primary: roles.primary.clone(),
            orth_style,
            fix_content: options.sbgn.fix_content_of_complexes,
        }
    }

    /// Direct child of `container` that is `node` or an ancestor of `node`.
    /// For `None` (root) this is the top-level ancestor of `node`.
    fn item_owner(&self, graph: &Graph, node: usize, container: Option<usize>) -> Option<usize> {
        let mut cur = node;
        let mut guard = 0usize;
        loop {
            guard += 1;
            if guard > graph.nodes.len() + 2 {
                return None;
            }
            let parent = graph.nodes[cur].parent;
            match container {
                None => {
                    if parent.is_none() {
                        return Some(cur);
                    }
                }
                Some(g) => {
                    if cur == g {
                        return None;
                    }
                    if parent == Some(g) {
                        return Some(cur);
                    }
                    if parent.is_none() {
                        return None;
                    }
                }
            }
            cur = parent?;
        }
    }

    fn is_complex_like(&self, graph: &Graph, g: usize) -> bool {
        if let Some(style) = graph.nodes[g].style.as_deref() {
            let lower = style.to_ascii_lowercase();
            if lower.contains("complex") {
                return true;
            }
            if lower.contains("compartment") {
                return false;
            }
        }
        let desc = graph.descendants(g);
        !desc.is_empty() && desc.iter().all(|&d| !self.is_process[d])
    }

    /// A complex is "fixed" when its content consists only of disconnected
    /// nodes (no edge has both endpoints inside the complex).
    fn should_fix(&self, graph: &Graph, g: usize) -> bool {
        if !self.fix_content || !self.is_complex_like(graph, g) {
            return false;
        }
        let desc = graph.descendants(g);
        if desc.len() <= 1 {
            return true;
        }
        let mut inside = vec![false; graph.nodes.len()];
        for &d in &desc {
            inside[d] = true;
        }
        for e in &graph.edges {
            if e.source != e.target && inside[e.source] && inside[e.target] {
                return false;
            }
        }
        // "Keep the content as it is" is only sensible when the current
        // content is already a valid drawing: if descendants overlap one
        // another (or unrelated nodes), fall back to a real layout instead
        // of preserving an invalid arrangement.
        for a in 0..desc.len() {
            for b in (a + 1)..desc.len() {
                let da = desc[a];
                let db = desc[b];
                if graph.are_unrelated(da, db)
                    && graph.nodes[da].rect().overlaps(&graph.nodes[db].rect())
                {
                    return false;
                }
            }
        }
        true
    }

    /// Keep the current relative positions of all descendants; resize the
    /// group around them and move the group centre to the local origin.
    fn fix_group(&self, graph: &mut Graph, g: usize) {
        let desc = graph.descendants(g);
        if desc.is_empty() {
            return;
        }
        let mut bounds = Rect::default();
        for &d in &desc {
            bounds = bounds.union(&graph.nodes[d].rect());
        }
        let insets = graph.nodes[g].group_insets;
        let desired = bounds.expand_by(insets).inflate(1.0);
        let center = desired.center();
        for &d in &desc {
            graph.nodes[d].center -= center;
        }
        graph.nodes[g].width = desired.width.max(1.0);
        graph.nodes[g].height = desired.height.max(1.0);
        graph.nodes[g].center = Point::ZERO;
    }

    fn arrange(&mut self, graph: &mut Graph, container: Option<usize>) -> LayoutResult<()> {
        if let Some(g) = container {
            if self.should_fix(graph, g) {
                self.fix_group(graph, g);
                return Ok(());
            }
        }
        let items: Vec<usize> = match container {
            None => graph.top_level(),
            Some(g) => self.children[g].clone(),
        };
        if items.is_empty() {
            if let Some(g) = container {
                graph.nodes[g].center = Point::ZERO;
            }
            return Ok(());
        }

        // Lay out nested containers first: they become items with a final
        // size and their descendants positioned relative to a centre of (0,0).
        let nested: Vec<usize> = items
            .iter()
            .copied()
            .filter(|&n| self.is_container[n])
            .collect();
        for ch in nested {
            self.arrange(graph, Some(ch))?;
        }

        // Collapse flow edges onto the direct children of this container.
        let mut item_index: BTreeMap<usize, usize> = BTreeMap::new();
        for (k, &node) in items.iter().enumerate() {
            item_index.insert(node, k);
        }
        let use_edges = |e: usize| -> bool {
            if self.orth_style {
                true
            } else {
                self.primary[e]
            }
        };
        let mut temp = Graph::new();
        for &node in &items {
            let nd = &graph.nodes[node];
            temp.nodes.push(crate::graph::Node::new(
                String::new(),
                Point::ZERO,
                nd.width.max(1.0),
                nd.height.max(1.0),
            ));
        }
        for e in 0..graph.edges.len() {
            let ed = &graph.edges[e];
            if ed.source == ed.target
                || ed.source >= graph.nodes.len()
                || ed.target >= graph.nodes.len()
            {
                continue;
            }
            if !use_edges(e) {
                continue;
            }
            let Some(a) = self.item_owner(graph, ed.source, container) else {
                continue;
            };
            let Some(b) = self.item_owner(graph, ed.target, container) else {
                continue;
            };
            if a == b {
                continue;
            }
            let (Some(&ia), Some(&ib)) = (item_index.get(&a), item_index.get(&b)) else {
                continue;
            };
            temp.add_edge(ia, ib);
        }

        if !temp.nodes.is_empty() {
            let sb = &self.options.sbgn;
            let mut s = LayeredSettings::from_options(self.options);
            s.routing = RoutingStyle::Orthogonal;
            s.consider_edge_direction = false;
            s.symmetric_placement = true;
            s.layout_components_separately = true;
            s.component_arrangement = ComponentStyle::PackedRectangle;
            s.node_gap = nonneg(sb.minimum_node_distance, 30.0).max(1.0);
            s.layer_gap = nonneg(self.options.layer_distance, 50.0).max(10.0);
            s.edge_clearance = nonneg(sb.minimum_first_segment_length, 15.0)
                .max(nonneg(sb.minimum_last_segment_length, 15.0))
                .max(8.0);
            s.min_first_segment_length = nonneg(sb.minimum_first_segment_length, 15.0);
            s.min_last_segment_length = nonneg(sb.minimum_last_segment_length, 15.0);
            s.min_edge_distance = 12.0;
            s.min_edge_length = 20.0;
            s.component_spacing = nonneg(self.options.component_spacing, 40.0)
                .max(nonneg(sb.minimum_node_distance, 30.0));
            s.layer_assignment = if self.orth_style {
                LayerAssignment::Bfs
            } else {
                LayerAssignment::Optimal
            };
            s.from_sketch = false;
            s.incremental = false;
            s.selected_only = false;
            s.edge_labeling = false;
            s.consider_node_labels = false;
            s.same_layer.clear();
            s.align_hints.clear();
            s.adjacency_hints.clear();
            s.out_group_min = None;
            s.in_group_min = None;

            let mut temp_options = self.options.clone();
            temp_options.selected_nodes.clear();
            temp_options.fixed_nodes.clear();
            hierarchical::layout_layered(&mut temp, &temp_options, &s)?;
        }

        // Move the laid-out items (with their subtrees) into place.
        for (k, &node) in items.iter().enumerate() {
            let c = temp.nodes.get(k).map(|n| n.center).unwrap_or(Point::ZERO);
            if self.is_container[node] {
                graph.translate_subtree(node, c);
            } else {
                graph.nodes[node].center = c;
            }
        }

        // Resize the container around its direct children and re-centre it on
        // the local origin so the parent level can translate the whole subtree.
        if let Some(g) = container {
            let mut bounds = Rect::default();
            for &node in &items {
                bounds = bounds.union(&graph.nodes[node].rect());
            }
            let insets = graph.nodes[g].group_insets;
            let desired = bounds.expand_by(insets).inflate(1.0);
            let center = desired.center();
            for &node in &items {
                graph.translate_subtree(node, Point::new(-center.x, -center.y));
            }
            graph.nodes[g].width = desired.width.max(1.0);
            graph.nodes[g].height = desired.height.max(1.0);
            graph.nodes[g].center = Point::ZERO;
        }
        Ok(())
    }
}

fn layout_sbgn(graph: &mut Graph, options: &LayoutOptions, orth_style: bool) -> LayoutResult<()> {
    let roles = classify_glyphs(graph);
    let mut arranger = Arranger::new(graph, options, &roles, orth_style);
    arranger.arrange(graph, None)?;

    let m = graph.edges.len();
    if m == 0 {
        normalise_origin(graph);
        return Ok(());
    }
    let rects: Vec<Rect> = graph.nodes.iter().map(|nd| nd.rect()).collect();
    let sb = &options.sbgn;
    let clr = (nonneg(sb.minimum_node_distance, 30.0) * 0.25).clamp(3.0, 8.0);
    let routes = route_all(
        graph,
        &rects,
        &roles.primary,
        orth_style,
        clr,
        sb.minimum_node_distance.max(1.0),
    );
    for e in 0..m {
        graph.edges[e].route = routes[e].clone();
    }
    normalise_origin(graph);
    Ok(())
}

fn normalise_origin(graph: &mut Graph) {
    let mut b = Rect::default();
    for nd in &graph.nodes {
        b = b.union(&nd.rect());
    }
    for e in &graph.edges {
        for p in &e.route {
            let r = Rect::new(p.x, p.y, 0.0, 0.0);
            b = b.union(&r);
        }
    }
    if b.width.is_finite() && b.height.is_finite() {
        graph.translate(Point::new(-b.x, -b.y));
    }
}

// ---------------------------------------------------------------------------
// Global orthogonal router (obstacle avoiding)
// ---------------------------------------------------------------------------

const BEND_PENALTY: f64 = 14.0;
const OCC_PENALTY: f64 = 28.0;
const MAX_ASTAR_STATES: usize = 260_000;

#[derive(Clone, Copy, Debug)]
struct PortCand {
    border: Point,
    exit: Point,
    axis: u8, // 0 = horizontal stub, 1 = vertical stub
    cost: f64,
    node: usize,
    side: u8,
    frac: usize,
}

#[derive(Clone, Copy, Debug)]
struct HeapItem {
    f: f64,
    state: usize,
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
        // Min-heap by f.
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.state.cmp(&self.state))
    }
}

fn port_candidates(
    rect: Rect,
    other_center: Point,
    primary: bool,
    node: usize,
    used_ports: &HashSet<(usize, u8, usize)>,
    clr: f64,
) -> Vec<PortCand> {
    let fractions = [0.25f64, 0.5, 0.75];
    let mut out = Vec::with_capacity(12);
    let c = rect.center();
    let dir = other_center - c;
    let dl = dir.length().max(1e-9);
    let ux = dir.x / dl;
    let uy = dir.y / dl;
    for side in 0..4u8 {
        let (nx, ny) = match side {
            0 => (0.0, -1.0),
            1 => (1.0, 0.0),
            2 => (0.0, 1.0),
            _ => (-1.0, 0.0),
        };
        for (fi, &f) in fractions.iter().enumerate() {
            let (border, exit, axis) = match side {
                0 => (
                    Point::new(rect.left() + rect.width * f, rect.top()),
                    Point::new(rect.left() + rect.width * f, rect.top() - clr),
                    1u8,
                ),
                1 => (
                    Point::new(rect.right(), rect.top() + rect.height * f),
                    Point::new(rect.right() + clr, rect.top() + rect.height * f),
                    0u8,
                ),
                2 => (
                    Point::new(rect.left() + rect.width * f, rect.bottom()),
                    Point::new(rect.left() + rect.width * f, rect.bottom() + clr),
                    1u8,
                ),
                _ => (
                    Point::new(rect.left(), rect.top() + rect.height * f),
                    Point::new(rect.left() - clr, rect.top() + rect.height * f),
                    0u8,
                ),
            };
            let align = nx * ux + ny * uy;
            let mut cost = (1.0 - align) * 6.0;
            cost += (f - 0.5).abs() * 5.0;
            if primary && (side == 1 || side == 3) {
                cost += 5.0;
            }
            if used_ports.contains(&(node, side, fi)) {
                cost += 20.0;
            }
            out.push(PortCand {
                border,
                exit,
                axis,
                cost,
                node,
                side,
                frac: fi,
            });
        }
    }
    out
}

fn seg_clear(a: Point, b: Point, obstacles: &[Rect]) -> bool {
    if (a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9 {
        return true;
    }
    // Quick bounding box of the segment.
    let sx0 = a.x.min(b.x);
    let sx1 = a.x.max(b.x);
    let sy0 = a.y.min(b.y);
    let sy1 = a.y.max(b.y);
    for r in obstacles {
        if r.right() < sx0 - 1e-9
            || r.left() > sx1 + 1e-9
            || r.bottom() < sy0 - 1e-9
            || r.top() > sy1 + 1e-9
        {
            continue;
        }
        if segment_intersects_rect_interior(a, b, r, 0.0) {
            return false;
        }
    }
    true
}

fn point_hits_any(p: Point, obstacles: &[Rect]) -> bool {
    obstacles.iter().any(|r| {
        p.x > r.left() + 1e-9
            && p.x < r.right() - 1e-9
            && p.y > r.top() + 1e-9
            && p.y < r.bottom() - 1e-9
    })
}

fn seg_key(a: Point, b: Point) -> (i64, i64, i64, i64) {
    let qx = |v: f64| (v * 100.0).round() as i64;
    let qy = |v: f64| (v * 100.0).round() as i64;
    let (ax, ay, bx, by) = (qx(a.x), qy(a.y), qx(b.x), qy(b.y));
    if (ax, ay) <= (bx, by) {
        (ax, ay, bx, by)
    } else {
        (bx, by, ax, ay)
    }
}

fn manhattan_to_rect(p: Point, r: &Rect) -> f64 {
    let dx = (r.left() - p.x).max(0.0).max(p.x - r.right());
    let dy = (r.top() - p.y).max(0.0).max(p.y - r.bottom());
    dx + dy
}

fn clean_route(points: Vec<Point>) -> Vec<Point> {
    let mut dedup: Vec<Point> = Vec::with_capacity(points.len());
    for p in points {
        if !p.is_finite() {
            continue;
        }
        if dedup.last().is_none_or(|q: &Point| q.distance(p) > 1e-6) {
            dedup.push(p);
        }
    }
    if dedup.len() >= 3 {
        dedup = crate::validation::simplify_collinear(&dedup, 1e-6);
    }
    dedup
}

fn route_all(
    graph: &Graph,
    rects: &[Rect],
    primary: &[bool],
    orth_style: bool,
    clr: f64,
    _min_node: f64,
) -> Vec<Vec<Point>> {
    let n = graph.nodes.len();
    let m = graph.edges.len();
    let mut routes: Vec<Vec<Point>> = vec![Vec::new(); m];
    let mut occupied: HashSet<(i64, i64, i64, i64)> = HashSet::new();
    let mut used_ports: HashSet<(usize, u8, usize)> = HashSet::new();

    // Primary edges first so they get the most direct routes, then the
    // regulatory ones; within a group keep the original edge order.
    let mut order: Vec<usize> = (0..m).collect();
    order.sort_by_key(|&e| {
        let pri = if primary.get(e).copied().unwrap_or(true) {
            0
        } else {
            1
        };
        (pri, e)
    });

    for e in order {
        let ed = &graph.edges[e];
        if ed.source >= n || ed.target >= n {
            continue;
        }
        if ed.source == ed.target {
            routes[e] = self_loop_route(graph, rects, ed.source);
            continue;
        }
        let mut obstacle_rects: Vec<Rect> = Vec::new();
        for i in 0..n {
            let skip = graph.is_ancestor(i, ed.source) || graph.is_ancestor(i, ed.target);
            if !skip {
                obstacle_rects.push(rects[i]);
            }
        }
        let is_primary = primary.get(e).copied().unwrap_or(true);
        let prefer_vertical = is_primary && !orth_style;
        let route = route_one(
            graph,
            rects,
            &obstacle_rects,
            e,
            prefer_vertical,
            clr,
            &mut occupied,
            &mut used_ports,
        );
        routes[e] = route;
    }

    if !orth_style {
        // Round regulatory routes into smooth curves.  Primary routes stay
        // orthogonal.  Curves stay close to their orthogonal guide; if a
        // rounded variant would hit a node we keep the orthogonal route.
        for e in 0..m {
            if primary.get(e).copied().unwrap_or(true) {
                continue;
            }
            let ed = &graph.edges[e];
            if ed.source >= n || ed.target >= n || ed.source == ed.target {
                continue;
            }
            let raw = routes[e].clone();
            if raw.len() < 3 {
                continue;
            }
            let rounded = smooth_route(&raw, (clr * 0.6).clamp(2.0, 6.0));
            let mut obstacle_rects: Vec<Rect> = Vec::new();
            for i in 0..n {
                if graph.is_ancestor(i, ed.source) || graph.is_ancestor(i, ed.target) {
                    continue;
                }
                obstacle_rects.push(rects[i]);
            }
            let hit = rounded.windows(2).any(|w| {
                obstacle_rects
                    .iter()
                    .any(|r| segment_intersects_rect_interior(w[0], w[1], r, 0.5))
            });
            if !hit {
                routes[e] = rounded;
            }
        }
    }
    routes
}

#[allow(clippy::too_many_arguments)]
fn route_one(
    graph: &Graph,
    rects: &[Rect],
    obstacles: &[Rect],
    e: usize,
    prefer_vertical: bool,
    clr: f64,
    occupied: &mut HashSet<(i64, i64, i64, i64)>,
    used_ports: &mut HashSet<(usize, u8, usize)>,
) -> Vec<Point> {
    let ed = &graph.edges[e];
    let s = ed.source;
    let t = ed.target;
    let src_rect = rects[s];
    let tgt_rect = rects[t];
    let mut src_cands = port_candidates(
        src_rect,
        tgt_rect.center(),
        prefer_vertical,
        s,
        used_ports,
        clr,
    );
    let mut tgt_cands = port_candidates(
        tgt_rect,
        src_rect.center(),
        prefer_vertical,
        t,
        used_ports,
        clr,
    );
    src_cands.retain(|c| !point_hits_any(c.exit, obstacles));
    tgt_cands.retain(|c| !point_hits_any(c.exit, obstacles));
    if src_cands.is_empty() {
        let b = src_rect.center();
        src_cands.push(PortCand {
            border: Point::new(src_rect.right(), b.y),
            exit: Point::new(src_rect.right() + clr, b.y),
            axis: 0,
            cost: 0.0,
            node: s,
            side: 1,
            frac: 1,
        });
    }
    if tgt_cands.is_empty() {
        let b = tgt_rect.center();
        tgt_cands.push(PortCand {
            border: Point::new(tgt_rect.left(), b.y),
            exit: Point::new(tgt_rect.left() - clr, b.y),
            axis: 0,
            cost: 0.0,
            node: t,
            side: 3,
            frac: 1,
        });
    }

    // ---- 1. fast L-shaped search over candidate ports -----------------------
    let mut best: Option<(f64, Vec<Point>, usize, usize)> = None;
    for (si, sc) in src_cands.iter().enumerate() {
        for (ti, tc) in tgt_cands.iter().enumerate() {
            for variant in 0..2usize {
                let (corner, first_axis, second_axis) = if variant == 0 {
                    (Point::new(tc.exit.x, sc.exit.y), 0u8, 1u8)
                } else {
                    (Point::new(sc.exit.x, tc.exit.y), 1u8, 0u8)
                };
                if !seg_clear(sc.exit, corner, obstacles) || !seg_clear(corner, tc.exit, obstacles)
                {
                    continue;
                }
                let mut bends = 0usize;
                if sc.axis != first_axis {
                    bends += 1;
                }
                if first_axis != second_axis {
                    bends += 1;
                }
                if second_axis != tc.axis {
                    bends += 1;
                }
                let mut cost = sc.cost + tc.cost + 2.0 * clr + bends as f64 * BEND_PENALTY;
                let pts = [sc.border, sc.exit, corner, tc.exit, tc.border];
                let mut acc = 0.0;
                for w in pts.windows(2) {
                    acc += w[0].distance(w[1]);
                    if occupied.contains(&seg_key(w[0], w[1])) {
                        cost += OCC_PENALTY;
                    }
                }
                cost += acc;
                if best.as_ref().map_or(true, |b| cost < b.0 - 1e-9) {
                    let mut path = vec![sc.border, sc.exit];
                    if corner.distance(sc.exit) > 1e-9 {
                        path.push(corner);
                    }
                    path.push(tc.exit);
                    path.push(tc.border);
                    best = Some((cost, path, si, ti));
                }
            }
        }
    }
    if let Some((_cost, path, si, ti)) = best {
        let sc = src_cands[si];
        let tc = tgt_cands[ti];
        used_ports.insert((sc.node, sc.side, sc.frac));
        used_ports.insert((tc.node, tc.side, tc.frac));
        for w in path.windows(2) {
            occupied.insert(seg_key(w[0], w[1]));
        }
        let cleaned = clean_route(path);
        if cleaned.len() >= 2 {
            return cleaned;
        }
    }

    // ---- 2. A* on a per-edge Hanan-style orthogonal grid --------------------
    let mut xs: Vec<f64> = Vec::new();
    let mut ys: Vec<f64> = Vec::new();
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for r in obstacles {
        xs.push(r.left() - clr);
        xs.push(r.right() + clr);
        ys.push(r.top() - clr);
        ys.push(r.bottom() + clr);
        min_x = min_x.min(r.left());
        max_x = max_x.max(r.right());
        min_y = min_y.min(r.top());
        max_y = max_y.max(r.bottom());
    }
    for (r, _) in [(src_rect, 0), (tgt_rect, 1)] {
        xs.push(r.left() - clr);
        xs.push(r.right() + clr);
        ys.push(r.top() - clr);
        ys.push(r.bottom() + clr);
        min_x = min_x.min(r.left());
        max_x = max_x.max(r.right());
        min_y = min_y.min(r.top());
        max_y = max_y.max(r.bottom());
    }
    for c in src_cands.iter().chain(tgt_cands.iter()) {
        xs.push(c.exit.x);
        ys.push(c.exit.y);
    }
    let frame_x0 = min_x - 2.0 * clr;
    let frame_x1 = max_x + 2.0 * clr;
    let frame_y0 = min_y - 2.0 * clr;
    let frame_y1 = max_y + 2.0 * clr;
    xs.push(frame_x0);
    xs.push(frame_x1);
    ys.push(frame_y0);
    ys.push(frame_y1);
    let xs = dedup_sorted(xs);
    let ys = dedup_sorted(ys);
    if xs.len() < 2 || ys.len() < 2 {
        return fallback_route(&src_cands, &tgt_cands);
    }
    let nx = xs.len();
    let ny = ys.len();
    let coord_x = |v: f64, lines: &[f64]| -> usize {
        let idx = lines.partition_point(|&x| x < v - 1e-7);
        if idx >= lines.len() {
            lines.len() - 1
        } else if idx > 0 && (lines[idx] - v).abs() > (v - lines[idx - 1]).abs() {
            idx - 1
        } else {
            idx
        }
    };
    // Goal candidate lookup (vertex -> candidate indices) and start states.
    let mut goal_map: HashMap<usize, Vec<usize>> = HashMap::new();
    for (ti, tc) in tgt_cands.iter().enumerate() {
        let ix = coord_x(tc.exit.x, &xs);
        let iy = coord_x(tc.exit.y, &ys);
        let v = iy * nx + ix;
        goal_map.entry(v).or_default().push(ti);
    }
    let mut dist: HashMap<usize, f64> = HashMap::new();
    let mut parent: HashMap<usize, usize> = HashMap::new();
    let mut origin: HashMap<usize, (Point, usize)> = HashMap::new(); // state -> (border, candidate index)
    let mut heap: BinaryHeap<HeapItem> = BinaryHeap::new();
    for (si, sc) in src_cands.iter().enumerate() {
        let ix = coord_x(sc.exit.x, &xs);
        let iy = coord_x(sc.exit.y, &ys);
        let v = iy * nx + ix;
        let state = v * 2 + sc.axis as usize;
        let g = clr + sc.cost;
        if dist.get(&state).is_none_or(|&d| g < d - 1e-9) {
            dist.insert(state, g);
            origin.insert(state, (sc.border, si));
            parent.remove(&state);
            let h = manhattan_to_rect(sc.exit, &tgt_rect);
            heap.push(HeapItem { f: g + h, state });
        }
    }
    let mut best_total = f64::INFINITY;
    let mut best_goal: Option<(usize, usize)> = None; // (state, target candidate index)
    let mut clear_cache: HashMap<(usize, usize), bool> = HashMap::new();
    let mut expanded = 0usize;
    while let Some(item) = heap.pop() {
        if item.f >= best_total - 1e-9 {
            break;
        }
        let state = item.state;
        let Some(&g) = dist.get(&state) else {
            continue;
        };
        if g + heuristic_state(state, nx, &xs, &ys, &tgt_rect) > item.f + 1e-6 {
            continue; // stale heap entry
        }
        let v = state / 2;
        let axis_in = state % 2;
        let ix = v % nx;
        let iy = v / nx;
        if let Some(tis) = goal_map.get(&v) {
            for &ti in tis {
                let tc = &tgt_cands[ti];
                let bend = if axis_in != tc.axis as usize {
                    BEND_PENALTY
                } else {
                    0.0
                };
                let total = g + bend + clr + tc.cost;
                if total < best_total - 1e-9 {
                    best_total = total;
                    best_goal = Some((state, ti));
                }
            }
        }
        expanded += 1;
        if expanded > MAX_ASTAR_STATES {
            break;
        }
        // Expansions: four orthogonal neighbours on the grid.
        let px = xs[ix];
        let py = ys[iy];
        let mut neighbours: [(usize, usize, u8); 4] = [(0, 0, 0); 4];
        let mut ncount = 0usize;
        if ix > 0 {
            neighbours[ncount] = (ix - 1, iy, 0);
            ncount += 1;
        }
        if ix + 1 < nx {
            neighbours[ncount] = (ix + 1, iy, 0);
            ncount += 1;
        }
        if iy > 0 {
            neighbours[ncount] = (ix, iy - 1, 1);
            ncount += 1;
        }
        if iy + 1 < ny {
            neighbours[ncount] = (ix, iy + 1, 1);
            ncount += 1;
        }
        for &(jxx, jyy, move_axis) in &neighbours[..ncount] {
            let nv = jyy * nx + jxx;
            let qx = xs[jxx];
            let qy = ys[jyy];
            let a = Point::new(px, py);
            let b = Point::new(qx, qy);
            let key = if v < nv { (v, nv) } else { (nv, v) };
            let clear = *clear_cache
                .entry(key)
                .or_insert_with(|| seg_clear(a, b, obstacles));
            if !clear {
                continue;
            }
            let nstate = nv * 2 + move_axis as usize;
            let mut ng = g + (qx - px).abs() + (qy - py).abs();
            if axis_in != move_axis as usize {
                ng += BEND_PENALTY;
            }
            if occupied.contains(&seg_key(a, b)) {
                ng += OCC_PENALTY;
            }
            if dist.get(&nstate).is_none_or(|&d| ng < d - 1e-9) {
                dist.insert(nstate, ng);
                parent.insert(nstate, state);
                let h = manhattan_to_rect(b, &tgt_rect);
                heap.push(HeapItem {
                    f: ng + h,
                    state: nstate,
                });
            }
        }
    }

    if let Some((goal_state, ti)) = best_goal {
        // Reconstruct the state path from goal back to a start state.
        let mut states: Vec<usize> = Vec::new();
        let mut cur = goal_state;
        let mut guard = 0usize;
        loop {
            states.push(cur);
            guard += 1;
            if guard > 2_000_000 {
                break;
            }
            match parent.get(&cur) {
                Some(&p) => cur = p,
                None => break,
            }
        }
        states.reverse();
        let start_state = states[0];
        let Some(&(border, si)) = origin.get(&start_state) else {
            return fallback_route(&src_cands, &tgt_cands);
        };
        let tc = tgt_cands[ti];
        let sc = src_cands[si];
        let mut path: Vec<Point> = Vec::with_capacity(states.len() + 2);
        path.push(border);
        for st in &states {
            let v = st / 2;
            let ix = v % nx;
            let iy = v / nx;
            path.push(Point::new(xs[ix], ys[iy]));
        }
        path.push(tc.border);
        used_ports.insert((sc.node, sc.side, sc.frac));
        used_ports.insert((tc.node, tc.side, tc.frac));
        for w in path.windows(2) {
            occupied.insert(seg_key(w[0], w[1]));
        }
        let cleaned = clean_route(path);
        if cleaned.len() >= 2 {
            return cleaned;
        }
    }

    fallback_route(&src_cands, &tgt_cands)
}

fn heuristic_state(state: usize, nx: usize, xs: &[f64], ys: &[f64], tgt: &Rect) -> f64 {
    let v = state / 2;
    let ix = v % nx;
    let iy = v / nx;
    manhattan_to_rect(Point::new(xs[ix], ys[iy]), tgt)
}

fn dedup_sorted(mut values: Vec<f64>) -> Vec<f64> {
    values.retain(|v| v.is_finite());
    values.sort_by(|a, b| a.total_cmp(b));
    let mut out: Vec<f64> = Vec::with_capacity(values.len());
    for v in values {
        if out.last().is_none_or(|last| (v - last).abs() > 1e-6) {
            out.push(v);
        }
    }
    out
}

fn fallback_route(src_cands: &[PortCand], tgt_cands: &[PortCand]) -> Vec<Point> {
    let sc = src_cands
        .iter()
        .min_by(|a, b| a.cost.total_cmp(&b.cost))
        .copied();
    let tc = tgt_cands
        .iter()
        .min_by(|a, b| a.cost.total_cmp(&b.cost))
        .copied();
    match (sc, tc) {
        (Some(sc), Some(tc)) => clean_route(vec![sc.border, sc.exit, tc.exit, tc.border]),
        _ => Vec::new(),
    }
}

// ---------------------------------------------------------------------------
// Self-loops and curve smoothing
// ---------------------------------------------------------------------------

fn self_loop_route(graph: &Graph, rects: &[Rect], node: usize) -> Vec<Point> {
    let r = rects[node];
    let cx = r.center().x;
    let cy = r.center().y;
    let w = r.width.max(1.0);
    let h = r.height.max(1.0);
    let qx = w * 0.25;
    let qy = h * 0.25;
    let mut best_side = 0usize;
    let mut best_clear = -1.0f64;
    for side in 0..4 {
        let mut clear = f64::INFINITY;
        for (i, o) in rects.iter().enumerate() {
            if i == node {
                continue;
            }
            if graph.is_ancestor(i, node) || graph.is_ancestor(node, i) {
                continue;
            }
            match side {
                0 => {
                    if o.top() < cy + qy && o.bottom() > cy - qy && o.left() >= cx + w * 0.5 - 1e-9
                    {
                        clear = clear.min(o.left() - (cx + w * 0.5));
                    }
                }
                1 => {
                    if o.top() < cy + qy && o.bottom() > cy - qy && o.right() <= cx - w * 0.5 + 1e-9
                    {
                        clear = clear.min((cx - w * 0.5) - o.right());
                    }
                }
                2 => {
                    if o.left() < cx + qx
                        && o.right() > cx - qx
                        && o.bottom() <= cy - h * 0.5 + 1e-9
                    {
                        clear = clear.min((cy - h * 0.5) - o.bottom());
                    }
                }
                _ => {
                    if o.left() < cx + qx && o.right() > cx - qx && o.top() >= cy + h * 0.5 - 1e-9 {
                        clear = clear.min(o.top() - (cy + h * 0.5));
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
        12.0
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

/// Round the corners of a rectilinear polyline with quadratic Bezier arcs.
fn smooth_route(raw: &[Point], radius: f64) -> Vec<Point> {
    let n = raw.len();
    if n < 3 {
        return raw.to_vec();
    }
    let samples = 5usize;
    let mut out: Vec<Point> = Vec::with_capacity(n * (samples + 1));
    out.push(raw[0]);
    for i in 1..n - 1 {
        let prev = raw[i - 1];
        let corner = raw[i];
        let next = raw[i + 1];
        let a = corner - prev;
        let b = next - corner;
        let la = a.length();
        let lb = b.length();
        let d = (la.min(lb) * 0.42).min(radius);
        if la < 1e-9 || lb < 1e-9 || d < 0.5 {
            out.push(corner);
            continue;
        }
        let p1 = corner - a * (d / la);
        let p2 = corner + b * (d / lb);
        for k in 0..=samples {
            let t = k as f64 / samples as f64;
            let one = 1.0 - t;
            out.push(p1 * (one * one) + corner * (2.0 * one * t) + p2 * (t * t));
        }
    }
    out.push(raw[n - 1]);
    clean_route(out)
}
