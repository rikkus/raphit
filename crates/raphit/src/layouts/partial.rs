//! Partial layout.
//!
//! Only selected nodes are rearranged.  All other nodes stay at their exact
//! original centers and act as obstacles.  Selected nodes are grouped into
//! *units* according to `PartialOptions::placement_strategy`; each unit is
//! laid out with `PartialOptions::unit_layout`, normalized to a compact local
//! drawing, and then placed as a rigid block near its fixed neighbours (or its
//! original position) without overlapping any fixed element or already placed
//! unit.  Finally, edges touching moved nodes (and explicitly selected edges)
//! are routed with the requested routing style.
//!
//! The implementation is deterministic and supports disconnected selections,
//! selection by element color, all four placement orientations, unit layout
//! with hierarchical/organic/circular/orthogonal/as-is modes, and best-effort
//! group handling (ancestor containers of moved nodes are expanded to preserve
//! containment; other nodes are never moved).

use crate::errors::LayoutResult;
use crate::geometry::{clip_segment_to_rects, Point, Rect};
use crate::graph::{Edge, Graph, NodeId};
use crate::kind::LayoutKind;
use crate::options::{
    normalize_color, LayoutOptions, Orientation, PartialCriteria, PartialOrientation,
    PartialPlacement, PartialRouting, PreferredPlacement, UnitLayout,
};
use std::collections::BTreeSet;

#[derive(Clone, Debug)]
struct Unit {
    nodes: Vec<NodeId>,
    /// Relative node centers around the unit's bounding-box center.
    rel: Vec<Point>,
    /// Bounding box of the unit in local coordinates (origin = bbox center).
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    original_center: Point,
    neighbor_edges: Vec<NeighborEdge>,
    anchor: Point,
}

#[derive(Clone, Copy, Debug)]
struct NeighborEdge {
    fixed: NodeId,
    /// True when the edge goes fixed -> selected (the unit should follow the
    /// fixed node in the main flow direction).
    fixed_to_unit: bool,
    directed: bool,
}

fn node_ids_selected(graph: &Graph, options: &LayoutOptions) -> BTreeSet<NodeId> {
    let mut raw: BTreeSet<NodeId> = BTreeSet::new();
    let po = &options.partial;
    let criteria_set: BTreeSet<NodeId> = match po.criteria {
        PartialCriteria::Selection => options.selected_nodes.iter().copied().collect(),
        PartialCriteria::ElementColor => {
            let target = po
                .criteria_color
                .as_deref()
                .map(normalize_color)
                .or_else(|| {
                    options
                        .selected_nodes
                        .first()
                        .copied()
                        .and_then(|n| graph.nodes.get(n))
                        .and_then(|n| n.color.as_deref())
                        .map(normalize_color)
                });
            match target {
                Some(c) => graph
                    .nodes
                    .iter()
                    .enumerate()
                    .filter(|(_, n)| {
                        n.color.as_deref().map(normalize_color).as_deref() == Some(c.as_str())
                    })
                    .map(|(i, _)| i)
                    .collect(),
                None => BTreeSet::new(),
            }
        }
    };
    for s in criteria_set {
        raw.insert(s);
        for d in graph.descendants(s) {
            raw.insert(d);
        }
    }
    // Fixed nodes (and the contents of fixed groups) can never move.
    for &f in &options.fixed_nodes {
        raw.remove(&f);
        for d in graph.descendants(f) {
            raw.remove(&d);
        }
    }
    raw.into_iter().filter(|&i| i < graph.nodes.len()).collect()
}

fn movable_nodes(graph: &Graph, raw: &BTreeSet<NodeId>) -> BTreeSet<NodeId> {
    let mut out = BTreeSet::new();
    for &i in raw {
        // A selected group contributes its children as movable nodes; the
        // group itself remains a container whose bounds are recomputed.
        if graph.direct_children(i).is_empty() && !graph.nodes[i].group {
            out.insert(i);
        }
    }
    out
}

fn selected_induced_adj(
    graph: &Graph,
    selected: &BTreeSet<NodeId>,
) -> (Vec<NodeId>, Vec<Vec<usize>>) {
    let nodes: Vec<NodeId> = selected.iter().copied().collect();
    let n = nodes.len();
    let mut pos = std::collections::BTreeMap::new();
    for (i, &v) in nodes.iter().enumerate() {
        pos.insert(v, i);
    }
    let mut adj = vec![BTreeSet::new(); n];
    for e in &graph.edges {
        if let (Some(&a), Some(&b)) = (pos.get(&e.source), pos.get(&e.target)) {
            if a != b {
                adj[a].insert(b);
                adj[b].insert(a);
            }
        }
    }
    let adj: Vec<Vec<usize>> = adj.into_iter().map(|s| s.into_iter().collect()).collect();
    (nodes, adj)
}

/// Brandes edge betweenness on an undirected graph given as adjacency lists.
fn edge_betweenness(adj: &[Vec<usize>]) -> Vec<(usize, usize, f64)> {
    let n = adj.len();
    let mut cb: std::collections::BTreeMap<(usize, usize), f64> = std::collections::BTreeMap::new();
    for s in 0..n {
        let mut stack: Vec<usize> = Vec::new();
        let mut pred: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut sigma = vec![0.0f64; n];
        sigma[s] = 1.0;
        let mut dist = vec![-1i32; n];
        dist[s] = 0;
        let mut q = std::collections::VecDeque::new();
        q.push_back(s);
        while let Some(v) = q.pop_front() {
            stack.push(v);
            for &w in &adj[v] {
                if dist[w] < 0 {
                    dist[w] = dist[v] + 1;
                    q.push_back(w);
                }
                if dist[w] == dist[v] + 1 {
                    sigma[w] += sigma[v];
                    pred[w].push(v);
                }
            }
        }
        let mut delta = vec![0.0f64; n];
        while let Some(w) = stack.pop() {
            for &v in &pred[w] {
                let c = sigma[v] / sigma[w].max(1e-12) * (1.0 + delta[w]);
                let key = if v < w { (v, w) } else { (w, v) };
                *cb.entry(key).or_insert(0.0) += c;
                delta[v] += c;
            }
        }
    }
    let mut out: Vec<(usize, usize, f64)> = cb.into_iter().map(|((a, b), w)| (a, b, w)).collect();
    out.sort_by(|a, b| {
        b.2.partial_cmp(&a.2)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.0.cmp(&b.0))
            .then(a.1.cmp(&b.1))
    });
    out
}

fn components_from_adj(adj: &[Vec<usize>]) -> Vec<Vec<usize>> {
    let n = adj.len();
    let mut seen = vec![false; n];
    let mut out = Vec::new();
    for s in 0..n {
        if seen[s] {
            continue;
        }
        let mut comp = Vec::new();
        let mut stack = vec![s];
        seen[s] = true;
        while let Some(v) = stack.pop() {
            comp.push(v);
            for &w in &adj[v] {
                if !seen[w] {
                    seen[w] = true;
                    stack.push(w);
                }
            }
        }
        comp.sort_unstable();
        out.push(comp);
    }
    out.sort_by_key(|c| c[0]);
    out
}

/// Girvan-Newman-style edge-betweenness clustering for the Clustering strategy.
fn cluster_selected(graph: &Graph, selected: &BTreeSet<NodeId>) -> Vec<Vec<NodeId>> {
    let (nodes, mut adj) = selected_induced_adj(graph, selected);
    let n = nodes.len();
    if n <= 2 {
        return if n == 0 { Vec::new() } else { vec![nodes] };
    }
    let target = ((n as f64) * 0.5).sqrt().ceil() as usize;
    let target = target.clamp(2, n);
    let mut comps = components_from_adj(&adj);
    let mut removed: BTreeSet<(usize, usize)> = BTreeSet::new();
    while comps.len() < target {
        let mut any_edge = false;
        for a in 0..n {
            any_edge |= adj[a].iter().any(|&b| a < b);
        }
        if !any_edge {
            break;
        }
        let mut reduced = adj.clone();
        for (a, b) in &removed {
            reduced[*a].retain(|x| x != b);
            reduced[*b].retain(|x| x != a);
        }
        let scores = edge_betweenness(&reduced);
        let Some(&(a, b, _)) = scores.first() else {
            break;
        };
        removed.insert((a.min(b), a.max(b)));
        adj[a].retain(|&x| x != b);
        adj[b].retain(|&x| x != a);
        comps = components_from_adj(&adj);
    }
    if comps.len() <= 1 {
        // No useful split found: fall back to connected components of the
        // selected graph if they exist, otherwise one unit.
        let cc = components_from_adj(&adj);
        if cc.len() > 1 {
            return cc
                .into_iter()
                .map(|c| c.into_iter().map(|i| nodes[i]).collect())
                .collect();
        }
    }
    comps
        .into_iter()
        .map(|c| c.into_iter().map(|i| nodes[i]).collect())
        .collect()
}

fn units_from_selection(
    graph: &Graph,
    selected: &BTreeSet<NodeId>,
    options: &LayoutOptions,
) -> Vec<Vec<NodeId>> {
    use PartialPlacement::*;
    match options.partial.placement_strategy {
        EachNodeSeparately => selected.iter().map(|&n| vec![n]).collect(),
        ConnectedNodesAsUnit => {
            graph.connected_components_in(&selected.iter().copied().collect::<Vec<_>>())
        }
        AllNodesAsUnit => {
            if selected.is_empty() {
                Vec::new()
            } else {
                vec![selected.iter().copied().collect()]
            }
        }
        Clustering => cluster_selected(graph, selected),
    }
}

fn orientation_flow(p: Point, o: Orientation) -> f64 {
    match o {
        Orientation::TopToBottom => p.y,
        Orientation::BottomToTop => -p.y,
        Orientation::LeftToRight => p.x,
        Orientation::RightToLeft => -p.x,
    }
}

fn flow_half_extent(rect: &Rect, o: Orientation) -> f64 {
    match o {
        Orientation::TopToBottom | Orientation::BottomToTop => rect.height * 0.5,
        Orientation::LeftToRight | Orientation::RightToLeft => rect.width * 0.5,
    }
}

fn from_flow(flow: f64, cross: f64, o: Orientation) -> Point {
    match o {
        Orientation::TopToBottom => Point::new(cross, flow),
        Orientation::BottomToTop => Point::new(cross, -flow),
        Orientation::LeftToRight => Point::new(flow, cross),
        Orientation::RightToLeft => Point::new(-flow, cross),
    }
}

fn cross_coordinate(p: Point, o: Orientation) -> f64 {
    match o {
        Orientation::TopToBottom | Orientation::BottomToTop => p.x,
        Orientation::LeftToRight | Orientation::RightToLeft => p.y,
    }
}

fn detect_orientation(graph: &Graph, movable: &BTreeSet<NodeId>) -> Option<Orientation> {
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut weight = 0.0;
    for e in &graph.edges {
        if movable.contains(&e.source) || movable.contains(&e.target) {
            continue;
        }
        let (Some(s), Some(t)) = (graph.nodes.get(e.source), graph.nodes.get(e.target)) else {
            continue;
        };
        if let (Some(a), Some(b)) = (e.route.first(), e.route.last()) {
            if e.route.len() >= 2 {
                sx += (b.x - a.x) * (e.route.len() as f64).sqrt();
                sy += (b.y - a.y) * (e.route.len() as f64).sqrt();
                weight += 1.0;
            }
        }
        if weight == 0.0 {
            sx += t.center.x - s.center.x;
            sy += t.center.y - s.center.y;
        }
    }
    if weight == 0.0 {
        for e in &graph.edges {
            let (Some(s), Some(t)) = (graph.nodes.get(e.source), graph.nodes.get(e.target)) else {
                continue;
            };
            sx += t.center.x - s.center.x;
            sy += t.center.y - s.center.y;
        }
    }
    if sx.abs() < 1e-9 && sy.abs() < 1e-9 {
        None
    } else if sy.abs() >= sx.abs() * 1.15 {
        Some(if sy > 0.0 {
            Orientation::TopToBottom
        } else {
            Orientation::BottomToTop
        })
    } else if sx.abs() >= sy.abs() * 1.15 {
        Some(if sx > 0.0 {
            Orientation::LeftToRight
        } else {
            Orientation::RightToLeft
        })
    } else {
        None
    }
}

fn resolve_orientation(
    graph: &Graph,
    movable: &BTreeSet<NodeId>,
    opts: &LayoutOptions,
) -> Option<Orientation> {
    match opts.partial.orientation {
        PartialOrientation::AutoDetect => detect_orientation(graph, movable),
        PartialOrientation::TopToBottom => Some(Orientation::TopToBottom),
        PartialOrientation::LeftToRight => Some(Orientation::LeftToRight),
        PartialOrientation::BottomToTop => Some(Orientation::BottomToTop),
        PartialOrientation::RightToLeft => Some(Orientation::RightToLeft),
        PartialOrientation::None => None,
    }
}

fn unit_layout_kind(unit_layout: UnitLayout) -> Option<LayoutKind> {
    match unit_layout {
        UnitLayout::Hierarchical => Some(LayoutKind::Hierarchical),
        UnitLayout::Organic => Some(LayoutKind::Organic),
        UnitLayout::Circular => Some(LayoutKind::Circular),
        UnitLayout::Orthogonal => Some(LayoutKind::OrthogonalClassic),
        UnitLayout::AsIs => None,
    }
}

/// Compute a unit's internal positions.  Returns one relative center per unit
/// node plus the local bounding extents.
fn internal_positions(
    graph: &Graph,
    nodes: &[NodeId],
    options: &LayoutOptions,
    orient: Option<Orientation>,
) -> (Vec<Point>, f64, f64, f64, f64) {
    let mut centers: Vec<Point> = nodes.iter().map(|&n| graph.nodes[n].center).collect();
    if nodes.len() > 1 {
        if let Some(kind) = unit_layout_kind(options.partial.unit_layout) {
            let mut temp = Graph::new();
            let mut local_index = std::collections::BTreeMap::new();
            for (j, &orig) in nodes.iter().enumerate() {
                let mut tn = graph.nodes[orig].clone();
                tn.parent = None;
                tn.group = false;
                tn.table = None;
                tn.row = None;
                tn.column = None;
                tn.group_insets = crate::geometry::Insets::ZERO;
                temp.add_node(tn);
                local_index.insert(orig, j);
            }
            for e in &graph.edges {
                if let (Some(&a), Some(&b)) =
                    (local_index.get(&e.source), local_index.get(&e.target))
                {
                    if a != b {
                        let mut te = Edge::new(a, b);
                        te.id = e.id.clone();
                        te.directed = e.directed;
                        te.line_type = e.line_type.clone();
                        te.color = e.color.clone();
                        te.labels = e.labels.clone();
                        temp.add_edge_with(te);
                    }
                }
            }
            let mut local = options.clone();
            local.orientation = orient.unwrap_or(Orientation::TopToBottom);
            local.selected_nodes.clear();
            local.selected_edges.clear();
            local.fixed_nodes.clear();
            // Unit layout must not recursively run partial/label/routing.
            if crate::apply_layout(&mut temp, kind, &local).is_ok()
                && temp.nodes.len() == nodes.len()
            {
                centers = temp.nodes.iter().map(|n| n.center).collect();
            }
        }
    }
    // Align the unit to bbox center 0,0 and remember its extents.
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for (j, &n) in nodes.iter().enumerate() {
        let c = centers[j];
        let w = graph.nodes[n].width;
        let h = graph.nodes[n].height;
        min_x = min_x.min(c.x - w * 0.5);
        min_y = min_y.min(c.y - h * 0.5);
        max_x = max_x.max(c.x + w * 0.5);
        max_y = max_y.max(c.y + h * 0.5);
    }
    let center = Point::new((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
    let rel: Vec<Point> = centers.iter().map(|c| *c - center).collect();
    (
        rel,
        min_x - center.x,
        min_y - center.y,
        max_x - center.x,
        max_y - center.y,
    )
}

fn unit_bounds_at(unit: &Unit, center: Point) -> Rect {
    Rect::new(
        center.x + unit.min_x,
        center.y + unit.min_y,
        unit.max_x - unit.min_x,
        unit.max_y - unit.min_y,
    )
}

fn boundary_neighbors(
    graph: &Graph,
    unit_nodes: &BTreeSet<NodeId>,
    movable: &BTreeSet<NodeId>,
    blocker: &[bool],
) -> Vec<NeighborEdge> {
    let mut out = Vec::new();
    for e in &graph.edges {
        let s_in = unit_nodes.contains(&e.source);
        let t_in = unit_nodes.contains(&e.target);
        if s_in == t_in {
            continue;
        }
        let fixed = if t_in { e.source } else { e.target };
        if fixed >= graph.nodes.len() || movable.contains(&fixed) || !blocker[fixed] {
            continue;
        }
        // `fixed_to_unit` is true when the fixed endpoint is the source and
        // the movable endpoint is the target.
        out.push(NeighborEdge {
            fixed,
            fixed_to_unit: !s_in && t_in,
            directed: e.directed,
        });
    }
    out
}

fn compute_anchor(
    graph: &Graph,
    unit: &Unit,
    opts: &LayoutOptions,
    orient: Option<Orientation>,
    gap: f64,
) -> Point {
    let initial = unit.original_center;
    let po = &opts.partial;
    if unit.neighbor_edges.is_empty()
        || po.preferred_placement == PreferredPlacement::CloseToInitialPosition
    {
        return initial;
    }
    let mut sum = Point::ZERO;
    let mut count = 0.0;
    for ne in &unit.neighbor_edges {
        sum += graph.nodes[ne.fixed].center;
        count += 1.0;
    }
    let mean = if count > 0.0 { sum / count } else { initial };
    let Some(o) = orient else { return mean };
    if !po.consider_edge_direction {
        return mean;
    }
    let mut after_max = f64::NEG_INFINITY;
    let mut before_min = f64::INFINITY;
    let mut after_any = false;
    let mut before_any = false;
    let mut cross_sum = 0.0;
    for ne in &unit.neighbor_edges {
        if !ne.directed {
            continue;
        }
        let n = &graph.nodes[ne.fixed];
        let f = orientation_flow(n.center, o);
        let half = flow_half_extent(&n.rect(), o);
        if ne.fixed_to_unit {
            // The selected unit follows the fixed node.
            after_any = true;
            after_max = after_max.max(f + half);
            cross_sum += cross_coordinate(n.center, o);
        } else {
            before_any = true;
            before_min = before_min.min(f - half);
            cross_sum += cross_coordinate(n.center, o);
        }
    }
    let half_unit_flow = match o {
        Orientation::TopToBottom | Orientation::BottomToTop => (unit.max_y - unit.min_y) * 0.5,
        Orientation::LeftToRight | Orientation::RightToLeft => (unit.max_x - unit.min_x) * 0.5,
    };
    if after_any && !before_any {
        let flow = after_max + gap + half_unit_flow;
        let cross = cross_sum / unit.neighbor_edges.len() as f64;
        return from_flow(flow, cross, o);
    }
    if before_any && !after_any {
        let flow = before_min - gap - half_unit_flow;
        let cross = cross_sum / unit.neighbor_edges.len() as f64;
        return from_flow(flow, cross, o);
    }
    mean
}

fn orientation_penalty(
    graph: &Graph,
    unit: &Unit,
    center: Point,
    orient: Option<Orientation>,
    directional: bool,
) -> f64 {
    if !directional {
        return 0.0;
    }
    let Some(o) = orient else { return 0.0 };
    let uf = orientation_flow(center, o);
    let mut pen = 0.0;
    for ne in &unit.neighbor_edges {
        if !ne.directed {
            continue;
        }
        let f = orientation_flow(graph.nodes[ne.fixed].center, o);
        if ne.fixed_to_unit && uf < f {
            pen += 30.0;
        } else if !ne.fixed_to_unit && uf > f {
            pen += 30.0;
        }
    }
    pen
}

fn find_free_placement(
    graph: &Graph,
    unit: &Unit,
    anchor: Point,
    obstacles: &[Rect],
    orient: Option<Orientation>,
    directional: bool,
    po: &crate::options::PartialOptions,
    gap: f64,
) -> Point {
    let step = gap.max(12.0);
    let width = unit.max_x - unit.min_x;
    let height = unit.max_y - unit.min_y;
    let mut best: Option<(f64, Point)> = None;

    let primary = anchor;
    let mut anchors: Vec<Point> = vec![anchor];
    if po.align_nodes {
        // Alignment candidates: line the unit's center up with fixed
        // neighbours' center or edges.  They are alternative search starts, but
        // the cost is always measured against the primary preferred anchor so
        // an alignment candidate cannot drag the unit far from its target.
        let mut ns: Vec<NodeId> = unit.neighbor_edges.iter().map(|ne| ne.fixed).collect();
        ns.sort_unstable();
        ns.dedup();
        ns.sort_by(|&a, &b| {
            graph.nodes[a]
                .center
                .distance_squared(anchor)
                .partial_cmp(&graph.nodes[b].center.distance_squared(anchor))
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
        for &nid in ns.iter().take(10) {
            let n = &graph.nodes[nid];
            anchors.push(Point::new(n.center.x, anchor.y));
            anchors.push(Point::new(anchor.x, n.center.y));
            anchors.push(Point::new(n.center.x, n.center.y));
            anchors.push(Point::new(n.rect().left() - gap - width * 0.5, anchor.y));
            anchors.push(Point::new(n.rect().right() + gap + width * 0.5, anchor.y));
            anchors.push(Point::new(anchor.x, n.rect().top() - gap - height * 0.5));
            anchors.push(Point::new(anchor.x, n.rect().bottom() + gap + height * 0.5));
        }
    }

    for (ai, &a) in anchors.iter().enumerate() {
        let ring_limit = if ai == 0 { 90usize } else { 50usize };
        let mut found_here: Option<usize> = None;
        let mut best_here: Option<(f64, Point)> = None;
        for ring in 0..=ring_limit {
            if let Some(fr) = found_here {
                if ring > fr + 2 {
                    break;
                }
            }
            let radius = ring as f64 * step;
            let count = if ring == 0 { 1 } else { 16 };
            for k in 0..count {
                let angle = (k as f64 / count as f64) * std::f64::consts::TAU + ring as f64 * 0.37;
                // Deterministic extra jitter avoids exact ties on symmetric grids.
                let p = if ring == 0 {
                    a
                } else {
                    a + Point::from_polar(radius, angle)
                };
                let ub = unit_bounds_at(unit, p);
                let valid = obstacles
                    .iter()
                    .all(|o| !ub.overlaps_with_tolerance(o, 0.05));
                if !valid {
                    continue;
                }
                if found_here.is_none() {
                    found_here = Some(ring);
                }
                let mut cost = p.distance(primary) + p.distance(unit.original_center) * 0.04;
                cost += orientation_penalty(graph, unit, p, orient, directional);
                // Prefer placements that stay near at least one fixed neighbour.
                if !unit.neighbor_edges.is_empty() {
                    let mut min_d = f64::INFINITY;
                    for ne in &unit.neighbor_edges {
                        min_d = min_d.min(p.distance(graph.nodes[ne.fixed].center));
                    }
                    cost += min_d * 0.02;
                }
                if best_here.as_ref().is_none_or(|(bc, _)| cost < *bc) {
                    best_here = Some((cost, p));
                }
            }
        }
        if let Some((c, p)) = best_here {
            if best.as_ref().is_none_or(|(bc, _)| c < *bc) {
                best = Some((c, p));
            }
        }
    }
    if let Some((_, p)) = best {
        return p;
    }
    // Guaranteed fallback: far right of all obstacles.
    let mut max_right = anchor.x;
    for o in obstacles {
        max_right = max_right.max(o.right());
    }
    Point::new(max_right + gap + width * 0.5 + 10.0, anchor.y)
}

fn straight_route_for(graph: &mut Graph, ei: usize) {
    let e = &graph.edges[ei];
    let (s, t) = (e.source, e.target);
    let (Some(sn), Some(tn)) = (graph.nodes.get(s).cloned(), graph.nodes.get(t).cloned()) else {
        return;
    };
    let route = if s == t {
        let r = sn.rect();
        let c = r.center();
        let out = 18.0_f64.max(r.width.min(r.height) * 0.25);
        let half = (r.height * 0.18).clamp(4.0, 14.0);
        vec![
            Point::new(r.right(), c.y - half),
            Point::new(r.right() + out, c.y - half),
            Point::new(r.right() + out, c.y + half),
            Point::new(r.right(), c.y + half),
        ]
    } else {
        let (a, b) = clip_segment_to_rects(sn.center, &sn.rect(), tn.center, &tn.rect());
        vec![a, b]
    };
    graph.edges[ei].route = route;
    for l in &mut graph.edges[ei].labels {
        l.position = None;
    }
}

fn detect_auto_routing(graph: &Graph) -> PartialRouting {
    let mut axis = 0usize;
    let mut total = 0usize;
    for e in &graph.edges {
        if e.route.len() < 2 {
            continue;
        }
        for w in e.route.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            if dx + dy < 1e-9 {
                continue;
            }
            total += 1;
            if dx < 1e-6 || dy < 1e-6 {
                axis += 1;
            }
        }
    }
    if total > 0 && axis as f64 / total as f64 >= 0.85 {
        PartialRouting::Orthogonal
    } else {
        PartialRouting::StraightLine
    }
}

fn expand_ancestor_groups(graph: &mut Graph, moved: &BTreeSet<NodeId>) {
    let mut ancestors: BTreeSet<NodeId> = BTreeSet::new();
    for &m in moved {
        for a in graph.ancestors(m) {
            ancestors.insert(a);
        }
    }
    let mut list: Vec<NodeId> = ancestors.into_iter().collect();
    list.sort_by_key(|&a| (std::cmp::Reverse(graph.ancestors(a).len()), a));
    for g in list {
        let children = graph.direct_children(g);
        if children.is_empty() {
            continue;
        }
        let mut bbox = graph.nodes[children[0]].rect();
        for &c in &children[1..] {
            bbox = bbox.union(&graph.nodes[c].rect());
        }
        let rect = bbox.expand_by(graph.nodes[g].group_insets);
        if rect.is_finite() && rect.width > 0.0 && rect.height > 0.0 {
            graph.nodes[g].center = rect.center();
            graph.nodes[g].width = rect.width;
            graph.nodes[g].height = rect.height;
            if let Some(l) = graph.nodes[g].labels.first_mut() {
                l.dx = 0.0;
                l.dy = -rect.height * 0.5 + l.height * 0.5 + 4.0;
            }
        }
    }
}

/// Apply partial layout; see module docs.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    if graph.nodes.is_empty() {
        return Ok(());
    }
    let raw = node_ids_selected(graph, options);
    let movable = movable_nodes(graph, &raw);
    let selected_edge_set: BTreeSet<usize> = options.selected_edges.iter().copied().collect();
    let snapshot = graph.clone();

    // Obstacles are all nodes that cannot move, except ancestor containers of
    // moved nodes (their bounds are recomputed after placement).
    let mut ancestor_groups: BTreeSet<NodeId> = BTreeSet::new();
    for &m in &movable {
        for a in graph.ancestors(m) {
            ancestor_groups.insert(a);
        }
    }
    let blocker: Vec<bool> = (0..graph.nodes.len())
        .map(|i| !movable.contains(&i) && !ancestor_groups.contains(&i))
        .collect();

    if !movable.is_empty() {
        let orient = resolve_orientation(graph, &movable, options);
        let gap = options.partial.minimal_node_distance.max(0.0);
        let groups = units_from_selection(graph, &movable, options);
        let mut units: Vec<Unit> = Vec::new();
        for group in groups {
            if group.is_empty() {
                continue;
            }
            let (rel, min_x, min_y, max_x, max_y) =
                internal_positions(graph, &group, options, orient);
            let mut original_min_x = f64::INFINITY;
            let mut original_min_y = f64::INFINITY;
            let mut original_max_x = f64::NEG_INFINITY;
            let mut original_max_y = f64::NEG_INFINITY;
            for &n in &group {
                let r = graph.nodes[n].rect();
                original_min_x = original_min_x.min(r.left());
                original_min_y = original_min_y.min(r.top());
                original_max_x = original_max_x.max(r.right());
                original_max_y = original_max_y.max(r.bottom());
            }
            let original_center = Point::new(
                (original_min_x + original_max_x) * 0.5,
                (original_min_y + original_max_y) * 0.5,
            );
            let group_set: BTreeSet<NodeId> = group.iter().copied().collect();
            let neighbor_edges = boundary_neighbors(graph, &group_set, &movable, &blocker);
            let mut unit = Unit {
                nodes: group,
                rel,
                min_x,
                min_y,
                max_x,
                max_y,
                original_center,
                neighbor_edges,
                anchor: original_center,
            };
            unit.anchor = compute_anchor(graph, &unit, options, orient, gap);
            units.push(unit);
        }
        // Place the most constrained units first: those with fixed neighbours,
        // then by area descending; stable by minimum node index.
        units.sort_by(|a, b| {
            let ac = a.neighbor_edges.len();
            let bc = b.neighbor_edges.len();
            bc.cmp(&ac)
                .then_with(|| {
                    let aa = (a.max_x - a.min_x) * (a.max_y - a.min_y);
                    let ba = (b.max_x - b.min_x) * (b.max_y - b.min_y);
                    ba.partial_cmp(&aa).unwrap_or(std::cmp::Ordering::Equal)
                })
                .then_with(|| a.nodes[0].cmp(&b.nodes[0]))
        });

        let mut obstacles: Vec<Rect> = (0..graph.nodes.len())
            .filter(|&i| blocker[i])
            .map(|i| graph.nodes[i].rect().inflate(gap))
            .collect();

        for unit in &units {
            let center = find_free_placement(
                graph,
                unit,
                unit.anchor,
                &obstacles,
                orient,
                options.partial.consider_edge_direction,
                &options.partial,
                gap,
            );
            for (j, &nid) in unit.nodes.iter().enumerate() {
                graph.nodes[nid].center = center + unit.rel[j];
            }
            obstacles.push(unit_bounds_at(unit, center).inflate(gap));
        }
        let moved_set: BTreeSet<NodeId> =
            units.iter().flat_map(|u| u.nodes.iter().copied()).collect();
        if !ancestor_groups.is_empty() {
            expand_ancestor_groups(graph, &moved_set);
        }
    }

    // Target edges: anything touching a moved node, plus explicitly selected
    // edges.  All other edges (and their routes/labels) stay untouched.
    let target_edges: Vec<usize> = (0..graph.edges.len())
        .filter(|&ei| {
            let e = &graph.edges[ei];
            movable.contains(&e.source)
                || movable.contains(&e.target)
                || selected_edge_set.contains(&ei)
        })
        .collect();
    if target_edges.is_empty() {
        return Ok(());
    }

    let auto_style = detect_auto_routing(&snapshot);
    let routing = match options.partial.edge_routing {
        PartialRouting::AutoDetect => auto_style,
        other => other,
    };
    let router_kind = match routing {
        PartialRouting::StraightLine => Some(LayoutKind::RouteStraightLine),
        PartialRouting::Polyline => Some(LayoutKind::RoutePolyline),
        PartialRouting::Orthogonal => Some(LayoutKind::RouteOrthogonal),
        PartialRouting::Organic => Some(LayoutKind::RouteOrganic),
        PartialRouting::AutoDetect => unreachable!("auto resolved above"),
    };
    let mut routed_ok = false;
    if let Some(kind) = router_kind {
        let mut ro = options.clone();
        ro.routing.scope = crate::options::RoutingScope::SelectedEdges;
        ro.selected_edges = target_edges.clone();
        ro.selected_nodes.clear();
        // Keep edge labels reasonably placed; label_placement is not implied.
        routed_ok = crate::layouts::routing::dispatch(kind, graph, &ro).is_ok();
    }
    if !routed_ok {
        for &ei in &target_edges {
            straight_route_for(graph, ei);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::Node;

    #[test]
    fn clusters_split_by_edge_betweenness() {
        let mut g = Graph::new();
        // Two triangles connected by a bridge.
        for i in 0..6 {
            g.add_node(Node::at(format!("n{i}"), i as f64 * 100.0, 0.0));
        }
        for (a, b) in [(0, 1), (1, 2), (2, 0), (2, 3), (3, 4), (4, 5), (5, 3)] {
            g.add_edge(a, b);
        }
        let selected: BTreeSet<NodeId> = (0..6).collect();
        let clusters = cluster_selected(&g, &selected);
        assert!(clusters.len() >= 2);
        // Bridge endpoints should end up in different clusters.
        let c2 = clusters.iter().find(|c| c.contains(&2)).unwrap();
        let c3 = clusters.iter().find(|c| c.contains(&3)).unwrap();
        assert_ne!(c2, c3);
    }

    #[test]
    fn detect_orientation_from_fixed_edges() {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 0.0, 200.0));
        g.add_edge(a, b);
        let movable = BTreeSet::new();
        assert_eq!(
            detect_orientation(&g, &movable),
            Some(Orientation::TopToBottom)
        );
    }
}
