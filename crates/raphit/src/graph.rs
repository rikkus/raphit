//! Graph and geometric data model.
//!
//! The model is built around what Raphit's layout algorithms consume:
//! nodes have rectangular bounds, edges may be directed or undirected and can
//! carry a full polyline route, node labels are positioned relative to their
//! node, and containers form a hierarchy via [`Node::parent`].  Tables
//! (swimlane/table nodes) are represented by [`Table`] plus per-node `row` and
//! `column` cell coordinates.
//!
//! All layout algorithms are free to move nodes (and resize containers such as
//! groups and tree-map rectangles) and to rewrite edge routes.  They must not
//! change node/edge indices or the container hierarchy.

use crate::geometry::{clip_segment_to_rects, Insets, Point, Rect};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, VecDeque};

pub type NodeId = usize;
pub type EdgeId = usize;
pub type TableId = usize;

/// A label attached to a node.
///
/// `dx` and `dy` are offsets of the label's center from the node's center, so
/// labels automatically follow their node when a layout moves it.  The default
/// `(0, 0)` centers the label on the node.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NodeLabel {
    pub text: String,
    pub width: f64,
    pub height: f64,
    #[serde(default)]
    pub dx: f64,
    #[serde(default)]
    pub dy: f64,
}

impl NodeLabel {
    pub fn new(text: impl Into<String>, width: f64, height: f64) -> Self {
        Self {
            text: text.into(),
            width,
            height,
            dx: 0.0,
            dy: 0.0,
        }
    }

    pub fn with_offset(mut self, dx: f64, dy: f64) -> Self {
        self.dx = dx;
        self.dy = dy;
        self
    }

    pub fn center(&self, node_center: Point) -> Point {
        Point::new(node_center.x + self.dx, node_center.y + self.dy)
    }

    pub fn rect(&self, node_center: Point) -> Rect {
        Rect::from_center(self.center(node_center), self.width, self.height)
    }
}

/// A label attached to an edge.
///
/// `position` is an absolute label center.  When it is `None`, exporters and
/// label-placement code derive a default location at `preferred_ratio` along
/// the edge route.  Label Placement sets `position` explicitly.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EdgeLabel {
    pub text: String,
    pub width: f64,
    pub height: f64,
    #[serde(default = "default_ratio")]
    pub preferred_ratio: f64,
    #[serde(default)]
    pub position: Option<Point>,
}

fn default_ratio() -> f64 {
    0.5
}

impl EdgeLabel {
    pub fn new(text: impl Into<String>, width: f64, height: f64) -> Self {
        Self {
            text: text.into(),
            width,
            height,
            preferred_ratio: 0.5,
            position: None,
        }
    }

    pub fn with_ratio(mut self, ratio: f64) -> Self {
        self.preferred_ratio = ratio;
        self
    }

    pub fn with_position(mut self, position: Point) -> Self {
        self.position = Some(position);
        self
    }

    pub fn effective_position(&self, route: &[Point]) -> Point {
        if let Some(p) = self.position {
            p
        } else {
            point_at_fraction(route, self.preferred_ratio)
        }
    }

    pub fn rect(&self, route: &[Point]) -> Rect {
        Rect::from_center(self.effective_position(route), self.width, self.height)
    }
}

/// Return the point at normalized arc-length fraction `t` along a polyline.
/// Fractions are clamped to `[0, 1]`; a single point returns that point.
pub fn point_at_fraction(points: &[Point], t: f64) -> Point {
    if points.is_empty() {
        return Point::ZERO;
    }
    if points.len() == 1 {
        return points[0];
    }
    let t = t.clamp(0.0, 1.0);
    // The "ratio" is arc length, which is also what users expect from a
    // polyline.
    let mut total = 0.0;
    for w in points.windows(2) {
        total += w[0].distance(w[1]);
    }
    if total <= 1e-12 {
        return points[0];
    }
    let mut target = total * t;
    for w in points.windows(2) {
        let d = w[0].distance(w[1]);
        if target <= d && d > 1e-12 {
            return w[0].lerp(w[1], target / d);
        }
        target -= d;
    }
    *points.last().unwrap()
}

/// A graph node.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Node {
    pub id: String,
    /// Center point in the same coordinate system as all other nodes.
    pub center: Point,
    pub width: f64,
    pub height: f64,
    /// Parent container node, if any.
    #[serde(default)]
    pub parent: Option<NodeId>,
    /// Whether this node is a group/container.  Group nodes may also be table
    /// nodes (see `table`).
    #[serde(default)]
    pub group: bool,
    /// Index into [`Graph::tables`] for the table this node owns (when
    /// `Table::node == this node`) or the table cell it belongs to (when
    /// `row`/`column` are set).  A table node has `group == true` and is
    /// identified as the owner by [`Table::node`].
    #[serde(default)]
    pub table: Option<TableId>,
    /// Paddings around a group's children.  `top` is often used for a group
    /// header.  Ignored for non-group nodes.
    #[serde(default = "default_group_insets")]
    pub group_insets: Insets,
    /// Cell coordinates for nodes that belong to a table.
    #[serde(default)]
    pub row: Option<usize>,
    #[serde(default)]
    pub column: Option<usize>,
    /// Optional visual style identifier, e.g. `com.raphit.flowchart.decision`
    /// or `com.raphit.sbgn.Process`.  Used for domain-specific layouts.
    #[serde(default)]
    pub style: Option<String>,
    /// Optional fill color such as `#ffcc99`.  Used for node type detection,
    /// family tree classification, and rendering.
    #[serde(default)]
    pub color: Option<String>,
    #[serde(default)]
    pub labels: Vec<NodeLabel>,
}

fn default_group_insets() -> Insets {
    Insets::new(16.0, 12.0, 12.0, 12.0)
}

impl Default for Node {
    fn default() -> Self {
        Self {
            id: String::new(),
            center: Point::ZERO,
            width: 80.0,
            height: 40.0,
            parent: None,
            group: false,
            table: None,
            group_insets: default_group_insets(),
            row: None,
            column: None,
            style: None,
            color: None,
            labels: Vec::new(),
        }
    }
}

impl Node {
    /// Create a regular node with an explicit center and size.
    pub fn new(id: impl Into<String>, center: Point, width: f64, height: f64) -> Self {
        Self {
            id: id.into(),
            center,
            width,
            height,
            ..Self::default()
        }
    }

    /// Convenience constructor using the default 80 x 40 node size.
    pub fn at(id: impl Into<String>, x: f64, y: f64) -> Self {
        Self::new(id, Point::new(x, y), 80.0, 40.0)
    }

    /// A regular node of size 80 x 40 at `(x, y)` whose id is assigned later.
    pub fn unnamed(x: f64, y: f64) -> Self {
        Self::at("", x, y)
    }

    /// Create a group container.
    pub fn group(id: impl Into<String>, center: Point, width: f64, height: f64) -> Self {
        Self {
            group: true,
            ..Self::new(id, center, width, height)
        }
    }

    pub fn with_size(mut self, width: f64, height: f64) -> Self {
        self.width = width;
        self.height = height;
        self
    }

    pub fn with_parent(mut self, parent: NodeId) -> Self {
        self.parent = Some(parent);
        self
    }

    pub fn with_label(mut self, label: impl Into<String>) -> Self {
        let text = label.into();
        // A reasonable default size for tests; importers replace this with the
        // label dimensions from GraphML when available.
        let width = (text.chars().count() as f64 * 7.0).max(8.0);
        let height = 18.0;
        self.labels.push(NodeLabel::new(text, width, height));
        self
    }

    pub fn with_style(mut self, style: impl Into<String>) -> Self {
        self.style = Some(style.into());
        self
    }

    pub fn with_color(mut self, color: impl Into<String>) -> Self {
        self.color = Some(color.into());
        self
    }

    pub fn in_cell(mut self, table: TableId, row: Option<usize>, column: Option<usize>) -> Self {
        self.table = Some(table);
        self.row = row;
        self.column = column;
        self
    }

    pub fn with_insets(mut self, insets: Insets) -> Self {
        self.group_insets = insets;
        self
    }

    #[inline]
    pub fn rect(&self) -> Rect {
        Rect::from_center(self.center, self.width, self.height)
    }

    #[inline]
    pub fn label_rects(&self) -> Vec<Rect> {
        self.labels.iter().map(|l| l.rect(self.center)).collect()
    }

    pub fn is_group_like(&self) -> bool {
        self.group || self.table.is_some()
    }
}

/// A graph edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Edge {
    pub id: String,
    pub source: NodeId,
    pub target: NodeId,
    #[serde(default = "default_true")]
    pub directed: bool,
    /// Full polyline route.  When empty, the edge is a straight line from
    /// source center to target center.  Layouts and routers may replace it.
    #[serde(default)]
    pub route: Vec<Point>,
    /// Optional line type: `solid`, `dashed`, `dotted`, `dashed_dotted`.
    #[serde(default)]
    pub line_type: Option<String>,
    /// Optional edge color used for bus membership and rendering.
    #[serde(default)]
    pub color: Option<String>,
    #[serde(default)]
    pub labels: Vec<EdgeLabel>,
}

fn default_true() -> bool {
    true
}

impl Edge {
    pub fn new(source: NodeId, target: NodeId) -> Self {
        Self {
            id: String::new(),
            source,
            target,
            directed: true,
            route: Vec::new(),
            line_type: None,
            color: None,
            labels: Vec::new(),
        }
    }

    pub fn with_id(mut self, id: impl Into<String>) -> Self {
        self.id = id.into();
        self
    }

    pub fn directed(mut self, directed: bool) -> Self {
        self.directed = directed;
        self
    }

    pub fn with_line_type(mut self, line_type: impl Into<String>) -> Self {
        self.line_type = Some(line_type.into());
        self
    }

    pub fn with_color(mut self, color: impl Into<String>) -> Self {
        self.color = Some(color.into());
        self
    }

    pub fn with_label(mut self, text: impl Into<String>) -> Self {
        let text = text.into();
        let width = (text.chars().count() as f64 * 7.0).max(8.0);
        self.labels.push(EdgeLabel::new(text, width, 18.0));
        self
    }

    /// The explicit route if present, otherwise a two-point straight line
    /// between the two node centers.
    pub fn effective_route(&self, graph: &Graph) -> Vec<Point> {
        if self.route.len() >= 2 {
            self.route.clone()
        } else if self.route.len() == 1 {
            vec![self.route[0], self.route[0]]
        } else if let (Some(s), Some(t)) =
            (graph.nodes.get(self.source), graph.nodes.get(self.target))
        {
            vec![s.center, t.center]
        } else {
            Vec::new()
        }
    }

    /// Route with endpoints clipped to the source/target node borders.  This is
    /// the default rendering route when no layout-specific route is present.
    pub fn effective_straight_route(&self, graph: &Graph) -> Vec<Point> {
        if self.route.len() >= 2 {
            return self.route.clone();
        }
        if let (Some(s), Some(t)) = (graph.nodes.get(self.source), graph.nodes.get(self.target)) {
            if s.center.is_approx(t.center, 1e-9) {
                return vec![s.center, t.center];
            }
            let (a, b) = clip_segment_to_rects(s.center, &s.rect(), t.center, &t.rect());
            vec![a, b]
        } else {
            Vec::new()
        }
    }
}

/// A row or column of a table/swimlane node.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Band {
    pub id: String,
    /// Display label of the row/column (e.g. a BPMN lane or swimlane name).
    #[serde(default)]
    pub label: Option<String>,
    /// Height for rows, width for columns.
    pub size: f64,
    #[serde(default)]
    pub min_size: f64,
    #[serde(default)]
    pub inset: Insets,
}

impl Band {
    pub fn new(id: impl Into<String>, size: f64) -> Self {
        Self {
            id: id.into(),
            label: None,
            size,
            min_size: 0.0,
            inset: Insets::ZERO,
        }
    }
}

/// Description of a table/swimlane node.
///
/// Rows and columns are stored flattened in their visual top-to-bottom /
/// left-to-right order.  Node-to-cell membership lives on
/// [`Node::row`] / [`Node::column`] and refers to indices in these vectors.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Table {
    /// Index of the node that draws this table.
    pub node: NodeId,
    pub rows: Vec<Band>,
    pub columns: Vec<Band>,
    #[serde(default)]
    pub auto_resize: bool,
    #[serde(default)]
    pub insets: Insets,
}

impl Table {
    pub fn new(node: NodeId) -> Self {
        Self {
            node,
            ..Self::default()
        }
    }
}

/// The central graph container.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Graph {
    pub nodes: Vec<Node>,
    pub edges: Vec<Edge>,
    #[serde(default)]
    pub tables: Vec<Table>,
}

impl Graph {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    /// Add a node, assigning an id of the form `n{index}` when empty.
    pub fn add_node(&mut self, mut node: Node) -> NodeId {
        let index = self.nodes.len();
        if node.id.is_empty() {
            node.id = format!("n{index}");
        }
        self.nodes.push(node);
        index
    }

    /// Add a default-sized node centered at `(x, y)`.
    pub fn add_node_at(&mut self, id: impl Into<String>, x: f64, y: f64) -> NodeId {
        self.add_node(Node::at(id, x, y))
    }

    /// Add a node as a child of `parent`.
    pub fn add_child(&mut self, parent: NodeId, node: Node) -> NodeId {
        let mut n = node;
        n.parent = Some(parent);
        self.add_node(n)
    }

    /// Add a directed edge and return its index.
    pub fn add_edge(&mut self, source: NodeId, target: NodeId) -> EdgeId {
        let index = self.edges.len();
        let mut e = Edge::new(source, target);
        e.id = format!("e{index}");
        self.edges.push(e);
        index
    }

    pub fn add_edge_with(&mut self, edge: Edge) -> EdgeId {
        let index = self.edges.len();
        let mut e = edge;
        if e.id.is_empty() {
            e.id = format!("e{index}");
        }
        self.edges.push(e);
        index
    }

    pub fn add_table(&mut self, table: Table) -> TableId {
        let id = self.tables.len();
        self.tables.push(table);
        id
    }

    pub fn node_rect(&self, node: NodeId) -> Rect {
        self.nodes[node].rect()
    }

    /// Bounding rectangle around the supplied nodes (empty when `nodes` is empty).
    pub fn bounds_of(&self, nodes: &[NodeId]) -> Rect {
        let mut result = Rect::default();
        let mut first = true;
        for &n in nodes {
            if let Some(node) = self.nodes.get(n) {
                let r = node.rect();
                if first {
                    result = r;
                    first = false;
                } else {
                    result = result.union(&r);
                }
            }
        }
        result
    }

    /// Bounding rectangle around every node (including groups).
    pub fn all_bounds(&self) -> Rect {
        self.bounds_of(&(0..self.nodes.len()).collect::<Vec<_>>())
    }

    /// Bounding rectangle around leaf (non-container) nodes.
    pub fn content_bounds(&self) -> Rect {
        let leaves = self.leaf_nodes();
        self.bounds_of(&leaves)
    }

    pub fn direct_children(&self, parent: NodeId) -> Vec<NodeId> {
        self.nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.parent == Some(parent))
            .map(|(i, _)| i)
            .collect()
    }

    /// Children keyed by parent node, useful for recursive layout modules.
    pub fn child_lists(&self) -> Vec<Vec<NodeId>> {
        let mut children = vec![Vec::new(); self.nodes.len()];
        for (i, n) in self.nodes.iter().enumerate() {
            if let Some(p) = n.parent {
                if p < children.len() && p != i {
                    children[p].push(i);
                }
            }
        }
        children
    }

    /// Nodes without children and without the group flag.
    pub fn leaf_nodes(&self) -> Vec<NodeId> {
        let children = self.child_lists();
        (0..self.nodes.len())
            .filter(|&i| children[i].is_empty() && !self.nodes[i].group)
            .collect()
    }

    /// Nodes without children (possibly including empty groups).
    pub fn terminal_nodes(&self) -> Vec<NodeId> {
        let children = self.child_lists();
        (0..self.nodes.len())
            .filter(|&i| children[i].is_empty())
            .collect()
    }

    /// Top-level nodes (`parent == None`), in index order.
    pub fn top_level(&self) -> Vec<NodeId> {
        self.nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.parent.is_none())
            .map(|(i, _)| i)
            .collect()
    }

    /// All nodes inside `container`, recursively, in index order.
    pub fn descendants(&self, container: NodeId) -> Vec<NodeId> {
        let children = self.child_lists();
        let mut out = Vec::new();
        let mut stack = vec![container];
        while let Some(n) = stack.pop() {
            for &c in &children[n] {
                out.push(c);
                stack.push(c);
            }
        }
        out.sort_unstable();
        out
    }

    /// All containers that contain `node`, nearest first.
    pub fn ancestors(&self, node: NodeId) -> Vec<NodeId> {
        let mut out = Vec::new();
        let mut cur = self.nodes.get(node).and_then(|n| n.parent);
        let mut guard = 0;
        while let Some(p) = cur {
            if p >= self.nodes.len() || guard > self.nodes.len() {
                break;
            }
            out.push(p);
            cur = self.nodes[p].parent;
            guard += 1;
        }
        out
    }

    /// Is `ancestor` a proper ancestor (container) of `node`?
    pub fn is_ancestor(&self, ancestor: NodeId, node: NodeId) -> bool {
        self.ancestors(node).contains(&ancestor)
    }

    /// True when neither node is an ancestor of the other.
    pub fn are_unrelated(&self, a: NodeId, b: NodeId) -> bool {
        a != b && !self.is_ancestor(a, b) && !self.is_ancestor(b, a)
    }

    pub fn has_groups(&self) -> bool {
        self.nodes
            .iter()
            .any(|n| n.group || n.table.is_some() || n.parent.is_some())
    }

    pub fn has_tables(&self) -> bool {
        !self.tables.is_empty() || self.nodes.iter().any(|n| n.table.is_some())
    }

    pub fn incident_edges(&self, node: NodeId) -> Vec<EdgeId> {
        self.edges
            .iter()
            .enumerate()
            .filter(|(_, e)| e.source == node || e.target == node)
            .map(|(i, _)| i)
            .collect()
    }

    /// Undirected, sorted, duplicate-free neighbor list.
    pub fn neighbors(&self, node: NodeId) -> Vec<NodeId> {
        let mut s = BTreeSet::new();
        for e in &self.edges {
            if e.source == node && e.target != node {
                s.insert(e.target);
            }
            if e.target == node && e.source != node {
                s.insert(e.source);
            }
        }
        s.into_iter().collect()
    }

    /// Adjacency list for the whole graph, considering edges as undirected.
    pub fn undirected_adjacency(&self) -> Vec<Vec<NodeId>> {
        let mut adj: Vec<BTreeSet<NodeId>> = vec![BTreeSet::new(); self.nodes.len()];
        for e in &self.edges {
            if e.source < self.nodes.len() && e.target < self.nodes.len() && e.source != e.target {
                adj[e.source].insert(e.target);
                adj[e.target].insert(e.source);
            }
        }
        adj.into_iter().map(|s| s.into_iter().collect()).collect()
    }

    /// Adjacency list treating edges as directed (successors).
    pub fn out_adjacency(&self) -> Vec<Vec<NodeId>> {
        let mut adj: Vec<BTreeSet<NodeId>> = vec![BTreeSet::new(); self.nodes.len()];
        for e in &self.edges {
            if e.source < self.nodes.len() && e.target < self.nodes.len() && e.source != e.target {
                adj[e.source].insert(e.target);
            }
        }
        adj.into_iter().map(|s| s.into_iter().collect()).collect()
    }

    /// Weakly connected components over the whole graph, sorted by smallest
    /// node index.  For grouped graphs this operates on the flat node list.
    pub fn connected_components(&self) -> Vec<Vec<NodeId>> {
        self.connected_components_in(&(0..self.nodes.len()).collect::<Vec<_>>())
    }

    /// Weakly connected components induced by `subset` (which must be sorted,
    /// or is sorted internally).  All nodes in `subset` are returned, including
    /// isolated ones, in deterministic order.
    pub fn connected_components_in(&self, subset: &[NodeId]) -> Vec<Vec<NodeId>> {
        let mut allowed = subset.to_vec();
        allowed.sort_unstable();
        allowed.dedup();
        let in_subset: BTreeSet<NodeId> = allowed.iter().copied().collect();
        let mut visited = BTreeSet::new();
        let mut comps = Vec::new();
        for &start in &allowed {
            if visited.contains(&start) {
                continue;
            }
            let mut queue = VecDeque::new();
            let mut comp = Vec::new();
            queue.push_back(start);
            visited.insert(start);
            while let Some(n) = queue.pop_front() {
                comp.push(n);
                for nb in self.neighbors(n) {
                    if in_subset.contains(&nb) && visited.insert(nb) {
                        queue.push_back(nb);
                    }
                }
            }
            comp.sort_unstable();
            comps.push(comp);
        }
        comps.sort_by_key(|c| c[0]);
        comps
    }

    /// True when the whole graph is a forest (ignoring directions): each
    /// connected component contains at most `|V|-1` distinct edges and no
    /// cycles (parallel edges count as separate edges and create a cycle of
    /// length two: a forest has no undirected cyclic edge path).
    pub fn is_forest(&self) -> bool {
        let n = self.nodes.len();
        if self.edges.iter().any(|e| e.source == e.target) {
            return false;
        }
        // DSU
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(p: &mut [usize], mut x: usize) -> usize {
            while p[x] != x {
                p[x] = p[p[x]];
                x = p[x];
            }
            x
        }
        for e in &self.edges {
            let a = find(&mut parent, e.source);
            let b = find(&mut parent, e.target);
            if a == b {
                return false;
            }
            parent[a] = b;
        }
        true
    }

    /// True when the graph is a tree: connected and acyclic (undirected sense).
    pub fn is_tree(&self) -> bool {
        self.nodes.len() > 0 && self.is_forest() && self.connected_components().len() == 1
    }

    /// Normalize all node sizes and positions to be finite; returns false if
    /// something was clamped.
    pub fn sanitize(&mut self) -> bool {
        let mut ok = true;
        for n in &mut self.nodes {
            if !n.width.is_finite() || n.width <= 0.0 {
                n.width = 1.0;
                ok = false;
            }
            if !n.height.is_finite() || n.height <= 0.0 {
                n.height = 1.0;
                ok = false;
            }
            if !n.center.is_finite() {
                n.center = Point::ZERO;
                ok = false;
            }
        }
        for e in &mut self.edges {
            if e.route.iter().any(|p| !p.is_finite()) {
                e.route.clear();
                ok = false;
            }
            for l in &mut e.labels {
                if let Some(p) = l.position {
                    if !p.is_finite() {
                        l.position = None;
                        ok = false;
                    }
                }
            }
        }
        ok
    }

    /// Shift every node, edge route and edge-label position by `delta`.
    pub fn translate(&mut self, delta: Point) {
        if delta.x == 0.0 && delta.y == 0.0 {
            return;
        }
        for n in &mut self.nodes {
            n.center += delta;
        }
        for e in &mut self.edges {
            if e.route.len() >= 2 {
                for p in &mut e.route {
                    *p += delta;
                }
            }
            for l in &mut e.labels {
                if let Some(p) = &mut l.position {
                    *p += delta;
                }
            }
        }
    }

    /// Translate a node and every descendant (used by grouped layouts).
    /// Routes and edge-label positions of edges whose two endpoints both lie
    /// inside the moved subtree are translated as well; edges crossing the
    /// subtree boundary are left for a later routing pass.
    pub fn translate_subtree(&mut self, root: NodeId, delta: Point) {
        if delta.x == 0.0 && delta.y == 0.0 {
            return;
        }
        let mut members = self.descendants(root);
        members.push(root);
        members.sort_unstable();
        members.dedup();
        self.nodes[root].center += delta;
        for &d in &members {
            if d == root {
                continue;
            }
            self.nodes[d].center += delta;
        }
        let member_set: BTreeSet<NodeId> = members.into_iter().collect();
        for e in &mut self.edges {
            if member_set.contains(&e.source) && member_set.contains(&e.target) {
                if e.route.len() >= 2 {
                    for p in &mut e.route {
                        *p += delta;
                    }
                }
                for l in &mut e.labels {
                    if let Some(p) = &mut l.position {
                        *p += delta;
                    }
                }
            }
        }
    }

    /// Deterministic, compact introspection for diagnostics.
    pub fn summary(&self) -> String {
        format!(
            "Graph{{nodes: {}, edges: {}, tables: {}, groups: {}}}",
            self.nodes.len(),
            self.edges.len(),
            self.tables.len(),
            self.nodes.iter().filter(|n| n.group).count()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hierarchy_helpers() {
        let mut g = Graph::new();
        let grp = g.add_node(Node::group("g", Point::new(0.0, 0.0), 200.0, 100.0));
        let a = g.add_child(grp, Node::at("a", 0.0, 0.0));
        let b = g.add_child(grp, Node::at("b", 100.0, 0.0));
        let c = g.add_node(Node::at("c", 300.0, 0.0));
        g.add_edge(a, b);
        g.add_edge(b, c);
        assert_eq!(g.direct_children(grp), vec![a, b]);
        assert_eq!(g.descendants(grp), vec![a, b]);
        assert_eq!(g.leaf_nodes(), vec![a, b, c]);
        assert_eq!(g.top_level(), vec![grp, c]);
        assert!(g.is_ancestor(grp, a));
        assert!(g.are_unrelated(a, c));
        // The group container itself is isolated because no edge is incident to
        // it; its children are connected to the external node through b -> c.
        assert_eq!(g.connected_components(), vec![vec![0], vec![1, 2, 3]]);
    }

    #[test]
    fn forest_detection() {
        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("n{i}"), i as f64 * 100.0, 0.0));
        }
        g.add_edge(0, 1);
        g.add_edge(1, 2);
        assert!(!g.is_tree());
        g.add_edge(2, 3);
        assert!(g.is_tree());
        g.add_edge(3, 0);
        assert!(!g.is_forest());
    }

    #[test]
    fn edge_fraction() {
        let route = vec![
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(10.0, 10.0),
        ];
        assert_eq!(point_at_fraction(&route, 0.0), Point::new(0.0, 0.0));
        assert_eq!(point_at_fraction(&route, 0.5), Point::new(10.0, 0.0));
        assert_eq!(point_at_fraction(&route, 0.75), Point::new(10.0, 5.0));
        assert_eq!(point_at_fraction(&route, 1.0), Point::new(10.0, 10.0));
    }
}
