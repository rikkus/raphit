//! Structural and geometric checks used by tests, the CLI's `verify` command
//! and users who want to audit a layout result.
//!
//! These helpers deliberately report problems instead of panicking.  The
//! convenience predicates ([`is_structurally_clean`], [`OrthogonalAudit::is_clean`])
//! cover the invariants that every layout in this crate should satisfy.

use crate::geometry::{segment_intersects_rect_interior, segments_intersect, Point};
use crate::graph::{EdgeId, Graph, NodeId};
use crate::options::LayoutOptions;
use serde::Serialize;
use std::collections::BTreeSet;

/// Tolerance for geometric comparisons (pixels).
pub const GEOM_TOLERANCE: f64 = 0.75;

/// Pairwise node overlap check.
///
/// Parent/child (ancestor/descendant) pairs are ignored because group and table
/// containers are *supposed* to enclose their children.  All other unrelated
/// pairs must not overlap by more than `tolerance` in both dimensions.
pub fn node_overlaps(graph: &Graph, tolerance: f64) -> Vec<(NodeId, NodeId)> {
    let mut out = Vec::new();
    let n = graph.nodes.len();
    for i in 0..n {
        for j in (i + 1)..n {
            if !graph.are_unrelated(i, j) {
                continue;
            }
            if graph.nodes[i]
                .rect()
                .overlaps_with_tolerance(&graph.nodes[j].rect(), tolerance)
            {
                out.push((i, j));
            }
        }
    }
    out
}

/// Check that every non-root node is contained by its parent container
/// (within `tolerance`).
pub fn group_containment_violations(graph: &Graph, tolerance: f64) -> Vec<NodeId> {
    let mut out = Vec::new();
    for (i, n) in graph.nodes.iter().enumerate() {
        let Some(p) = n.parent else { continue };
        if p >= graph.nodes.len() || p == i {
            out.push(i);
            continue;
        }
        let pr = graph.nodes[p].rect();
        let cr = n.rect();
        if !pr.contains_rect_with_tolerance(&cr, tolerance) {
            out.push(i);
        }
    }
    out
}

/// Nodes whose width/height is not strictly positive or whose coordinates are
/// not finite.
pub fn invalid_node_geometry(graph: &Graph) -> Vec<NodeId> {
    graph
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| {
            !n.center.is_finite()
                || !n.width.is_finite()
                || !n.height.is_finite()
                || n.width <= 0.0
                || n.height <= 0.0
        })
        .map(|(i, _)| i)
        .collect()
}

/// Validate parent links, edge endpoints and finiteness of explicit routes and
/// label data.  Returns human-readable issue descriptions.
pub fn hierarchy_and_data_issues(graph: &Graph) -> Vec<String> {
    let mut out = Vec::new();
    let n = graph.nodes.len();
    for (i, node) in graph.nodes.iter().enumerate() {
        if let Some(p) = node.parent {
            if p >= n {
                out.push(format!("node {i} has out-of-range parent {p}"));
            } else if p == i {
                out.push(format!("node {i} is its own parent"));
            } else {
                // Cycle detection.
                let mut seen = BTreeSet::new();
                let mut cur = Some(p);
                while let Some(c) = cur {
                    if !seen.insert(c) {
                        out.push(format!("parent cycle involving node {i}"));
                        break;
                    }
                    if c == i {
                        out.push(format!("parent cycle involving node {i}"));
                        break;
                    }
                    cur = graph.nodes.get(c).and_then(|x| x.parent);
                }
            }
        }
        for (li, l) in node.labels.iter().enumerate() {
            if !l.width.is_finite()
                || !l.height.is_finite()
                || !l.dx.is_finite()
                || !l.dy.is_finite()
                || l.width < 0.0
                || l.height < 0.0
            {
                out.push(format!("node {i} label {li} has non-finite geometry"));
            }
        }
    }
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.source >= n || e.target >= n {
            out.push(format!(
                "edge {ei} ({}) has invalid endpoint ({} -> {}, node count {})",
                e.id, e.source, e.target, n
            ));
        }
        if e.route.iter().any(|p| !p.is_finite()) {
            out.push(format!("edge {ei} route contains non-finite points"));
        }
        for (li, l) in e.labels.iter().enumerate() {
            if !l.width.is_finite() || !l.height.is_finite() || l.width < 0.0 || l.height < 0.0 {
                out.push(format!("edge {ei} label {li} has invalid size"));
            }
            if let Some(p) = l.position {
                if !p.is_finite() {
                    out.push(format!("edge {ei} label {li} has non-finite position"));
                }
            }
        }
    }
    for (ti, table) in graph.tables.iter().enumerate() {
        if table.node >= n {
            out.push(format!("table {ti} references invalid node {}", table.node));
        }
        // Row/column indices are local to each table; validity for nodes not
        // belonging to this table is checked when that node's table is visited.
        for (i, node) in graph.nodes.iter().enumerate() {
            if node.table == Some(ti) {
                if let Some(r) = node.row {
                    if r >= table.rows.len() {
                        out.push(format!("node {i} has out-of-range row {r}"));
                    }
                }
                if let Some(c) = node.column {
                    if c >= table.columns.len() {
                        out.push(format!("node {i} has out-of-range column {c}"));
                    }
                }
            }
        }
    }
    if let Some(nd) = graph
        .nodes
        .iter()
        .find(|n| n.table.is_some_and(|t| t >= graph.tables.len()))
    {
        out.push(format!("node {} references an out-of-range table", nd.id));
    }
    out
}

/// All structural issues (finite geometry, hierarchy, no unrelated overlaps,
/// group containment) in one vector.  Empty means structurally sound.
pub fn structural_issues(graph: &Graph, tolerance: f64) -> Vec<String> {
    let mut out = Vec::new();
    for i in invalid_node_geometry(graph) {
        out.push(format!(
            "node {i} ({}) has invalid geometry",
            graph.nodes[i].id
        ));
    }
    out.extend(hierarchy_and_data_issues(graph));
    for (a, b) in node_overlaps(graph, tolerance) {
        out.push(format!(
            "nodes {a} ({}) and {b} ({}) overlap: {:?} vs {:?}",
            graph.nodes[a].id,
            graph.nodes[b].id,
            graph.nodes[a].rect(),
            graph.nodes[b].rect()
        ));
    }
    for i in group_containment_violations(graph, tolerance) {
        let p = graph.nodes[i].parent.unwrap_or(i);
        out.push(format!(
            "node {i} ({}) is not contained in parent {p} ({})",
            graph.nodes[i].id, graph.nodes[p].id
        ));
    }
    out
}

pub fn is_structurally_clean(graph: &Graph) -> bool {
    structural_issues(graph, GEOM_TOLERANCE).is_empty()
}

/// Whether the route (or implicit straight center line) is orthogonal.
/// Returns one entry per edge with at least one non-axis-aligned segment.
pub fn non_orthogonal_edges(graph: &Graph, tolerance: f64) -> Vec<EdgeId> {
    let mut out = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        let route = e.effective_route(graph);
        let mut bad = false;
        for w in route.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            if dx > tolerance && dy > tolerance {
                bad = true;
                break;
            }
        }
        if bad {
            out.push(ei);
        }
    }
    out
}

/// Whether every explicit route (if present) has axis-aligned segments.
/// Unlike [`non_orthogonal_edges`], edges without an explicit route are
/// ignored; routers are expected to populate routes for every edge they process.
pub fn non_orthogonal_explicit_edges(graph: &Graph, tolerance: f64) -> Vec<EdgeId> {
    let mut out = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.route.len() < 2 {
            continue;
        }
        let mut bad = false;
        for w in e.route.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            if dx > tolerance && dy > tolerance {
                bad = true;
                break;
            }
        }
        if bad {
            out.push(ei);
        }
    }
    out
}

/// Check whether explicit route endpoints lie on/within their endpoint node
/// bounds.  Returns edges whose route endpoints are outside the node rectangle
/// (inflated by `tolerance`).  If `require_boundary` is true, endpoints must
/// also be within `tolerance` of the node boundary rather than deep inside.
pub fn route_endpoint_issues(graph: &Graph, tolerance: f64, require_boundary: bool) -> Vec<EdgeId> {
    let mut out = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.route.len() < 2 {
            continue;
        }
        let Some(s) = graph.nodes.get(e.source) else {
            out.push(ei);
            continue;
        };
        let Some(t) = graph.nodes.get(e.target) else {
            out.push(ei);
            continue;
        };
        let sr = s.rect().inflate(tolerance);
        let tr = t.rect().inflate(tolerance);
        let start = e.route[0];
        let end = *e.route.last().unwrap();
        let mut bad = !sr.contains_point(Point::new(
            start.x.clamp(sr.left(), sr.right()),
            start.y.clamp(sr.top(), sr.bottom()),
        )) && sr.distance_to_point(start) > tolerance;
        bad |= tr.distance_to_point(end) > tolerance;
        if require_boundary {
            let s_inner = s.rect().inflate(-tolerance);
            let t_inner = t.rect().inflate(-tolerance);
            if s_inner.overlaps(&crate::geometry::Rect::new(start.x, start.y, 1e-6, 1e-6)) {
                bad = true;
            }
            if t_inner.overlaps(&crate::geometry::Rect::new(end.x, end.y, 1e-6, 1e-6)) {
                bad = true;
            }
        }
        if bad {
            out.push(ei);
        }
    }
    out
}

/// Find (edge, node) pairs where an edge's route passes through the interior
/// of a node other than its own endpoints (and unrelated container nodes).
pub fn route_node_crossings(graph: &Graph, margin: f64) -> Vec<(EdgeId, NodeId)> {
    let mut out = Vec::new();
    let mut seen = BTreeSet::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        let route = e.effective_route(graph);
        if route.len() < 2 {
            continue;
        }
        for (ni, node) in graph.nodes.iter().enumerate() {
            if ni == e.source || ni == e.target {
                continue;
            }
            // Container nodes may legitimately contain route endpoints or
            // segments belonging to their descendants.
            if graph.is_ancestor(ni, e.source) || graph.is_ancestor(ni, e.target) {
                continue;
            }
            if graph.is_ancestor(e.source, ni) || graph.is_ancestor(e.target, ni) {
                continue;
            }
            // Skip tiny / label-only nodes with negligible interior.
            if node.width <= 2.0 * margin || node.height <= 2.0 * margin {
                continue;
            }
            let rect = node.rect();
            let hit = route
                .windows(2)
                .any(|w| segment_intersects_rect_interior(w[0], w[1], &rect, margin));
            if hit && seen.insert((ei, ni)) {
                out.push((ei, ni));
            }
        }
    }
    out
}

/// Count proper crossings between non-adjacent edges.  Self-loops and pairs
/// sharing an endpoint node are ignored.
pub fn count_edge_crossings(graph: &Graph) -> usize {
    let routes: Vec<Vec<Point>> = graph
        .edges
        .iter()
        .map(|e| e.effective_route(graph))
        .collect();
    let mut count = 0usize;
    for i in 0..graph.edges.len() {
        for j in (i + 1)..graph.edges.len() {
            let a = &graph.edges[i];
            let b = &graph.edges[j];
            if a.source == b.source
                || a.source == b.target
                || a.target == b.source
                || a.target == b.target
            {
                continue;
            }
            if routes[i].len() < 2 || routes[j].len() < 2 {
                continue;
            }
            'outer: for wa in routes[i].windows(2) {
                for wb in routes[j].windows(2) {
                    if segments_intersect(wa[0], wa[1], wb[0], wb[1]) {
                        count += 1;
                        break 'outer;
                    }
                }
            }
        }
    }
    count
}

/// Count bends after removing duplicate and collinear interior points.
pub fn bend_count(route: &[Point], tolerance: f64) -> usize {
    let cleaned = simplify_collinear(route, tolerance);
    cleaned.len().saturating_sub(2)
}

/// Remove consecutive duplicate points and interior points that lie on a
/// straight segment between their neighbours.
pub fn simplify_collinear(route: &[Point], tolerance: f64) -> Vec<Point> {
    let mut pts: Vec<Point> = Vec::new();
    for &p in route {
        if pts.last().is_none_or(|q| q.distance(p) > 1e-9) {
            pts.push(p);
        }
    }
    if pts.len() < 3 {
        return pts;
    }
    let mut out = vec![pts[0]];
    for i in 1..pts.len() - 1 {
        let a = *out.last().unwrap();
        let b = pts[i];
        let c = pts[i + 1];
        let ab = b - a;
        let bc = c - b;
        let cross = ab.cross(bc).abs();
        let straight = cross <= tolerance * (ab.length() + bc.length()).max(1.0);
        let same_dir = ab.dot(bc) >= 0.0;
        if !(straight && same_dir) {
            out.push(b);
        }
    }
    out.push(*pts.last().unwrap());
    out
}

/// Compact route audit for routers/orthogonal layouts.
#[derive(Clone, Debug, Default, Serialize)]
pub struct OrthogonalAudit {
    pub non_orthogonal_edges: Vec<EdgeId>,
    pub route_endpoint_issues: Vec<EdgeId>,
    pub route_node_crossings: Vec<(EdgeId, NodeId)>,
    pub explicit_route_edges: usize,
    pub total_edges: usize,
    pub bends: usize,
    pub crossings: usize,
}

impl OrthogonalAudit {
    pub fn is_clean(&self) -> bool {
        self.non_orthogonal_edges.is_empty()
            && self.route_endpoint_issues.is_empty()
            && self.route_node_crossings.is_empty()
    }
}

/// Audit explicit routes for orthogonality/endpoints/no-node-crossings.
/// Edges without explicit routes count as not yet routed; they are reported
/// via `explicit_route_edges < total_edges` and will fail orthogonality checks
/// when their implicit route is diagonal.
pub fn audit_orthogonal(graph: &Graph, tolerance: f64) -> OrthogonalAudit {
    let mut a = OrthogonalAudit::default();
    a.total_edges = graph.edges.len();
    a.explicit_route_edges = graph.edges.iter().filter(|e| e.route.len() >= 2).count();
    a.non_orthogonal_edges = non_orthogonal_edges(graph, tolerance);
    a.route_endpoint_issues = route_endpoint_issues(graph, tolerance.max(1.0), false);
    a.route_node_crossings = route_node_crossings(graph, 0.5);
    a.bends = graph
        .edges
        .iter()
        .map(|e| bend_count(&e.effective_route(graph), 1e-6))
        .sum();
    a.crossings = count_edge_crossings(graph);
    a
}

/// Check that every edge with an explicit route has a route of at least two
/// finite points whose endpoint lies on its node boundary.
pub fn boundary_endpoint_issues(graph: &Graph, tolerance: f64) -> Vec<EdgeId> {
    route_endpoint_issues(graph, tolerance, true)
}

/// General audit snapshot useful for CLI `verify` and JSON reports.
#[derive(Clone, Debug, Default, Serialize)]
pub struct AuditReport {
    pub node_count: usize,
    pub edge_count: usize,
    pub group_count: usize,
    pub structural_issues: Vec<String>,
    pub node_overlaps: Vec<(NodeId, NodeId)>,
    pub group_containment_violations: Vec<NodeId>,
    pub non_orthogonal_edges: Vec<EdgeId>,
    pub route_node_crossings: Vec<(EdgeId, NodeId)>,
    pub route_endpoint_issues: Vec<EdgeId>,
    pub bends: usize,
    pub crossings: usize,
    pub all_routed: bool,
}

impl AuditReport {
    pub fn clean_structural(&self) -> bool {
        self.structural_issues.is_empty()
    }

    pub fn clean_routes(&self) -> bool {
        self.non_orthogonal_edges.is_empty()
            && self.route_node_crossings.is_empty()
            && self.route_endpoint_issues.is_empty()
    }
}

pub fn audit(graph: &Graph) -> AuditReport {
    let structural = structural_issues(graph, GEOM_TOLERANCE);
    AuditReport {
        node_count: graph.nodes.len(),
        edge_count: graph.edges.len(),
        group_count: graph.nodes.iter().filter(|n| n.group).count(),
        structural_issues: structural,
        node_overlaps: node_overlaps(graph, GEOM_TOLERANCE),
        group_containment_violations: group_containment_violations(graph, GEOM_TOLERANCE),
        non_orthogonal_edges: non_orthogonal_edges(graph, 0.1),
        route_node_crossings: route_node_crossings(graph, 0.5),
        route_endpoint_issues: route_endpoint_issues(graph, 1.0, false),
        bends: graph
            .edges
            .iter()
            .map(|e| bend_count(&e.effective_route(graph), 1e-6))
            .sum(),
        crossings: count_edge_crossings(graph),
        all_routed: graph.edges.iter().all(|e| e.route.len() >= 2),
    }
}

/// True when every node in `graph` lies inside the supplied [0,width] x
/// [0,height] rectangle (within tolerance).  Handy for compact disk/random.
pub fn inside_disk(graph: &Graph, center: Point, radius: f64, tolerance: f64) -> bool {
    graph.nodes.iter().all(|n| {
        let r = n.rect();
        let corners = [
            Point::new(r.left(), r.top()),
            Point::new(r.right(), r.top()),
            Point::new(r.left(), r.bottom()),
            Point::new(r.right(), r.bottom()),
        ];
        corners
            .iter()
            .all(|&p| p.distance(center) <= radius + tolerance)
    })
}

/// Check whether nodes are sorted by approximate layer against an orientation
/// for directed acyclic edges.  Returns edges whose target is not strictly
/// after the source along the main flow axis (within `tolerance`).
pub fn flow_violations(
    graph: &Graph,
    orientation: crate::options::Orientation,
    tolerance: f64,
) -> Vec<EdgeId> {
    let mut out = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        if !e.directed {
            continue;
        }
        let Some(s) = graph.nodes.get(e.source) else {
            continue;
        };
        let Some(t) = graph.nodes.get(e.target) else {
            continue;
        };
        let (sv, tv) = match orientation {
            crate::options::Orientation::TopToBottom => (s.center.y, t.center.y),
            crate::options::Orientation::BottomToTop => (-s.center.y, -t.center.y),
            crate::options::Orientation::LeftToRight => (s.center.x, t.center.x),
            crate::options::Orientation::RightToLeft => (-s.center.x, -t.center.x),
        };
        if tv <= sv + tolerance {
            out.push(ei);
        }
    }
    out
}

/// Run the structural checks and return `Err` with a compact message, for use
/// inside layout tests and the CLI.
pub fn require_structurally_clean(graph: &Graph, label: &str) -> Result<(), String> {
    let issues = structural_issues(graph, GEOM_TOLERANCE);
    if issues.is_empty() {
        Ok(())
    } else {
        let mut msg = format!("{label}: {} structural issue(s):", issues.len());
        for issue in issues.iter().take(12) {
            msg.push_str("\n  - ");
            msg.push_str(issue);
        }
        if issues.len() > 12 {
            msg.push_str(&format!("\n  ... and {} more", issues.len() - 12));
        }
        Err(msg)
    }
}

// Keep `LayoutOptions` referenced in docs/tests that import validation only.
#[allow(dead_code)]
fn _options_marker(_: &LayoutOptions) {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;
    use crate::graph::{Edge, Node};

    #[test]
    fn detects_overlap_and_group_containment() {
        let mut g = Graph::new();
        let grp = g.add_node(Node::group("g", Point::new(0.0, 0.0), 100.0, 100.0));
        let a = g.add_child(grp, Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 10.0, 0.0));
        assert!(node_overlaps(&g, 0.0).contains(&(a, b)));
        assert_eq!(group_containment_violations(&g, 0.0), vec![]);
        g.nodes[b].parent = Some(grp);
        g.nodes[b].center = Point::new(300.0, 0.0);
        assert_eq!(group_containment_violations(&g, 0.0), vec![b]);
    }

    #[test]
    fn orthogonal_route_checks() {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 200.0, 100.0));
        let mut e = Edge::new(a, b);
        e.route = vec![
            Point::new(40.0, 0.0),
            Point::new(100.0, 0.0),
            Point::new(100.0, 100.0),
            Point::new(160.0, 100.0),
        ];
        g.add_edge_with(e);
        assert!(non_orthogonal_edges(&g, 0.1).is_empty());
        assert!(route_node_crossings(&g, 0.5).is_empty());
        assert!(route_endpoint_issues(&g, 1.0, true).is_empty());
        g.edges[0].route[1] = Point::new(100.0, 50.0);
        assert_eq!(non_orthogonal_edges(&g, 0.1), vec![0]);
    }

    #[test]
    fn route_crosses_obstacle() {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 200.0, 0.0));
        g.add_node(Node::at("c", 100.0, 0.0));
        let mut e = Edge::new(a, b);
        e.route = vec![Point::new(40.0, 0.0), Point::new(160.0, 0.0)];
        g.add_edge_with(e);
        assert_eq!(route_node_crossings(&g, 0.5), vec![(0, 2)]);
    }

    #[test]
    fn simplify_collinear_works() {
        let r = vec![
            Point::new(0.0, 0.0),
            Point::new(5.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(10.0, 10.0),
        ];
        assert_eq!(simplify_collinear(&r, 1e-6).len(), 3);
        assert_eq!(bend_count(&r, 1e-6), 1);
    }
}
