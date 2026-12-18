//! Generic recursive layout of nested groups.
//!
//! Raphit supports group nodes as containers for every normal node layout.  We
//! implement that generically: groups are processed from the deepest level
//! upwards.  Each group is laid out by running the selected flat layout on the
//! group's direct children (nested groups are treated as ordinary rectangular
//! items after their own contents have been arranged).  The group rectangle is
//! then recomputed to enclose its children plus the configured insets, so the
//! parent level sees the final group size.  Finally the root level is laid
//! out and edges that cross a group boundary are routed through the actual
//! endpoint nodes.
//!
//! No layout module has to know about groups; they all receive flat graphs and
//! are free to ignore `Node::parent`.  The wrapper preserves all node/edge
//! indices and attributes, and it leaves node sizes untouched except for
//! recomputed **group** rectangles.

use crate::errors::LayoutResult;
use crate::geometry::{clip_segment_to_rects, Insets, Point, Rect};
use crate::graph::{Edge, Graph, NodeId};
use crate::kind::LayoutKind;
use crate::options::{LayoutOptions, Orientation};
use std::collections::BTreeSet;

fn selected_set(options: &LayoutOptions) -> BTreeSet<NodeId> {
    options.selected_nodes.iter().copied().collect()
}

fn item_subtree(graph: &Graph, item: NodeId) -> Vec<NodeId> {
    let mut v = graph.descendants(item);
    v.push(item);
    v
}

fn is_selected_in_subtree(graph: &Graph, item: NodeId, selected: &BTreeSet<NodeId>) -> bool {
    selected.is_empty()
        || item_subtree(graph, item)
            .iter()
            .any(|n| selected.contains(n))
}

#[allow(clippy::too_many_arguments)]
fn layout_level(
    graph: &mut Graph,
    items: &[NodeId],
    kind: LayoutKind,
    options: &LayoutOptions,
    selected: &BTreeSet<NodeId>,
    handled: &mut BTreeSet<usize>,
) -> LayoutResult<()> {
    if items.is_empty() {
        return Ok(());
    }
    let old_centers: Vec<Point> = items.iter().map(|&i| graph.nodes[i].center).collect();

    // Build temporary graph and local options together (avoiding borrows of
    // `graph` after it becomes mutable).
    let mut temp = Graph::new();
    for &item in items {
        let mut tn = graph.nodes[item].clone();
        tn.parent = None;
        tn.group = false;
        tn.table = None;
        tn.row = None;
        tn.column = None;
        tn.group_insets = Insets::ZERO;
        temp.add_node(tn);
    }

    let n = graph.nodes.len();
    let mut owner: Vec<Option<usize>> = vec![None; n];
    for (j, &item) in items.iter().enumerate() {
        for member in item_subtree(graph, item) {
            if member < n {
                owner[member] = Some(j);
            }
        }
    }

    let mut temp_edge_orig: Vec<usize> = Vec::new();
    for (ei, e) in graph.edges.iter().enumerate() {
        let (Some(a), Some(b)) = (
            owner.get(e.source).copied().flatten(),
            owner.get(e.target).copied().flatten(),
        ) else {
            continue;
        };
        if a == b {
            continue;
        }
        let mut te = Edge::new(a, b);
        te.id = e.id.clone();
        te.directed = e.directed;
        te.line_type = e.line_type.clone();
        te.color = e.color.clone();
        te.labels = e.labels.clone();
        te.route = Vec::new();
        temp.add_edge_with(te);
        temp_edge_orig.push(ei);
    }

    let selected_orig_edges: BTreeSet<usize> = options.selected_edges.iter().copied().collect();
    let mut local = options.clone();
    local.orientation = Orientation::TopToBottom;
    local.selected_nodes = items
        .iter()
        .enumerate()
        .filter(|(_, it)| is_selected_in_subtree(graph, **it, selected))
        .map(|(j, _)| j)
        .collect();
    local.fixed_nodes = items
        .iter()
        .enumerate()
        .filter(|(_, it)| {
            options
                .fixed_nodes
                .iter()
                .any(|f| item_subtree(graph, **it).contains(f))
        })
        .map(|(j, _)| j)
        .collect();
    local.selected_edges = (0..temp.edges.len())
        .filter(|&ti| {
            selected_orig_edges.contains(&temp_edge_orig[ti])
                || local.selected_nodes.contains(&temp.edges[ti].source)
                || local.selected_nodes.contains(&temp.edges[ti].target)
        })
        .collect();

    super::dispatch_flat_core(&mut temp, kind, &local)?;

    // Move the real subtrees by exactly the displacement chosen by the core.
    for (j, &item) in items.iter().enumerate() {
        let delta = temp.nodes[j].center - old_centers[j];
        if delta.x != 0.0 || delta.y != 0.0 {
            graph.translate_subtree(item, delta);
        }
    }

    // Edges whose actual endpoints are the direct items can keep the route
    // computed at this level (after the translation above, the temporary
    // coordinates equal the final global coordinates).
    for (ti, &orig_edge) in temp_edge_orig.iter().enumerate() {
        let te = &temp.edges[ti];
        if te.source >= items.len() || te.target >= items.len() {
            continue;
        }
        let endpoints_are_items = graph.edges[orig_edge].source == items[te.source]
            && graph.edges[orig_edge].target == items[te.target];
        if endpoints_are_items && te.route.len() >= 2 {
            graph.edges[orig_edge].route = te.route.clone();
            graph.edges[orig_edge].labels = te.labels.clone();
            handled.insert(orig_edge);
        }
    }
    Ok(())
}

/// Recompute a group rectangle from its direct children and group insets.
fn recompute_group_bounds(graph: &mut Graph, group: NodeId) {
    let children = graph.direct_children(group);
    if children.is_empty() {
        return;
    }
    let child_rects: Vec<Rect> = children.iter().map(|&c| graph.nodes[c].rect()).collect();
    let mut bbox = child_rects[0];
    for r in &child_rects[1..] {
        bbox = bbox.union(r);
    }
    let insets = graph.nodes[group].group_insets;
    let new_rect = bbox.expand_by(insets);
    if !new_rect.is_finite() || new_rect.width <= 0.0 || new_rect.height <= 0.0 {
        return;
    }
    graph.nodes[group].center = new_rect.center();
    graph.nodes[group].width = new_rect.width;
    graph.nodes[group].height = new_rect.height;
    // Group title labels are anchored relative to the group center.  Keep the
    // first label near the top border after resizing.
    if let Some(label) = graph.nodes[group].labels.first_mut() {
        label.dx = 0.0;
        label.dy = -new_rect.height * 0.5 + label.height * 0.5 + 4.0;
    }
}

/// Random layout uses the current bounds of its input graph to choose an
/// automatic drawing area.  At a nested group level the temporary graph only
/// contains that group's children, so a user-provided whole-graph area would
/// make small groups gigantic relative to the parent level.  Derive a compact
/// area from the group's current content instead.
fn random_group_options(graph: &Graph, items: &[NodeId], options: &LayoutOptions) -> LayoutOptions {
    let mut o = options.clone();
    let b = graph.bounds_of(items);
    if !b.is_finite() || b.width <= 0.0 || b.height <= 0.0 {
        return o;
    }
    let total_area: f64 = items
        .iter()
        .map(|&i| graph.nodes[i].width.max(1.0) * graph.nodes[i].height.max(1.0))
        .sum();
    let aspect = o.random.aspect_ratio.clamp(0.25, 4.0);
    let desired = b.area().max(total_area * 6.0).max(1.0);
    let w = b.width.max((desired * aspect).sqrt()).max(80.0);
    let h = b.height.max(w / aspect).max(60.0);
    o.random.width = Some(w);
    o.random.height = Some(h);
    o.random.origin = Some(Point::new(b.center().x - w * 0.5, b.center().y - h * 0.5));
    o
}

fn self_loop_route(rect: &Rect) -> Vec<Point> {
    let c = rect.center();
    let out = 18.0_f64.max(rect.width.min(rect.height) * 0.25);
    let half = (rect.height * 0.18).clamp(4.0, 14.0);
    vec![
        Point::new(rect.right(), c.y - half),
        Point::new(rect.right() + out, c.y - half),
        Point::new(rect.right() + out, c.y + half),
        Point::new(rect.right(), c.y + half),
    ]
}

fn fallback_edge_route(graph: &mut Graph, ei: usize) {
    let (s, t) = {
        let e = &graph.edges[ei];
        (e.source, e.target)
    };
    let (Some(source), Some(target)) = (graph.nodes.get(s).cloned(), graph.nodes.get(t).cloned())
    else {
        return;
    };
    let route = if s == t {
        self_loop_route(&source.rect())
    } else if source.center.is_approx(target.center, 1e-9) {
        self_loop_route(&source.rect())
    } else {
        let (a, b) =
            clip_segment_to_rects(source.center, &source.rect(), target.center, &target.rect());
        if a.is_approx(b, 0.25) {
            // Touching/overlapping endpoint rectangles: still make a tiny
            // valid two-point route from the centers.
            vec![source.center, target.center]
        } else {
            vec![a, b]
        }
    };
    let e = &mut graph.edges[ei];
    e.route = route;
    for label in &mut e.labels {
        if label.position.is_some() {
            // Old absolute label positions are no longer meaningful after the
            // nodes have moved.  Let exporters/label placement derive a
            // position from the new route.
            label.position = None;
        }
    }
}

/// Lay out a grouped graph recursively using the flat core for `kind`.
pub fn layout_grouped(
    graph: &mut Graph,
    kind: LayoutKind,
    options: &LayoutOptions,
) -> LayoutResult<()> {
    let children = graph.child_lists();
    let n = graph.nodes.len();

    // Groups that actually contain children, deepest first.
    let mut groups: Vec<NodeId> = (0..n).filter(|&i| !children[i].is_empty()).collect();
    let depth = |mut i: NodeId| -> usize {
        let mut d = 0usize;
        let mut guard = 0usize;
        while let Some(p) = graph.nodes[i].parent {
            if p >= n || guard > n {
                break;
            }
            d += 1;
            i = p;
            guard += 1;
        }
        d
    };
    groups.sort_by_key(|&g| (std::cmp::Reverse(depth(g)), g));

    let selected = selected_set(options);
    let mut handled: BTreeSet<usize> = BTreeSet::new();

    for g in groups {
        let items = children[g].clone();
        if items.is_empty() {
            continue;
        }
        let level_options;
        let effective_options = if kind == LayoutKind::Random {
            level_options = random_group_options(graph, &items, options);
            &level_options
        } else {
            options
        };
        layout_level(
            graph,
            &items,
            kind,
            effective_options,
            &selected,
            &mut handled,
        )?;
        recompute_group_bounds(graph, g);
    }

    let top_items = graph.top_level();
    if !top_items.is_empty() {
        layout_level(graph, &top_items, kind, options, &selected, &mut handled)?;
    }

    // Edges whose endpoints do not coincide with the items of the level that
    // laid them out (typically cross-group edges) are routed directly between
    // the real endpoint nodes.  Use the routing family matching the layout:
    // orthogonal layouts get orthogonal cross-group connectors, everything else
    // gets organic paths that avoid unrelated nodes.  A straight clipped edge is
    // the guaranteed fallback.
    let unhandled: Vec<usize> = (0..graph.edges.len())
        .filter(|ei| !handled.contains(ei))
        .collect();
    if !unhandled.is_empty() {
        let router = match kind {
            LayoutKind::Hierarchical
            | LayoutKind::OrthogonalClassic
            | LayoutKind::OrthogonalUml
            | LayoutKind::OrthogonalCompact
            | LayoutKind::Flowchart => LayoutKind::RouteOrthogonal,
            _ => LayoutKind::RouteOrganic,
        };
        let mut ro = options.clone();
        ro.orientation = Orientation::TopToBottom;
        ro.routing.scope = crate::options::RoutingScope::SelectedEdges;
        ro.selected_edges = unhandled.clone();
        ro.selected_nodes.clear();
        ro.fixed_nodes.clear();
        let routed_ok = crate::layouts::routing::dispatch(router, graph, &ro).is_ok();
        if !routed_ok {
            for &ei in &unhandled {
                fallback_edge_route(graph, ei);
            }
        } else {
            for &ei in &unhandled {
                if graph.edges[ei].route.len() < 2 {
                    fallback_edge_route(graph, ei);
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn self_loop_starts_and_ends_on_border() {
        let r = Rect::new(0.0, 0.0, 80.0, 40.0);
        let route = self_loop_route(&r);
        assert_eq!(route[0].x, r.right());
        assert_eq!(route.last().unwrap().x, r.right());
        assert!(route.len() >= 4);
    }
}
