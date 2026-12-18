//! Radial layout.
//!
//! The algorithm works on general graphs:
//!
//! 1. **Center selection** – `Directed`, `Centrality` (minimum eccentricity),
//!    `WeightedCentrality` (maximum betweenness) or `SelectedNodes` (all
//!    selected nodes form the innermost circle; no selection falls back to
//!    `Directed`), per connected component.
//! 2. **Circle assignment** – a BFS forest from the center node(s) gives a
//!    virtual tree.  `DistanceFromCenter` uses BFS distance; `Hierarchic` uses a
//!    greedy layering in which every edge connects different circles (and a
//!    parent always lies inside its children); `Dendrogram` puts all "outer
//!    leaves" (nodes without a neighbour further from the center) on the
//!    outermost circle and moves inner nodes as far out as possible while
//!    staying before their outer neighbours.
//! 3. **Sectors** – children of a node partition a wedge of
//!    `min(max_child_sector, parent_sector)` centred on the node's radial
//!    direction, weighted by node-size-aware subtree weights.  Child sectors
//!    are nested in the parent's sector, so nodes on the same circle (which
//!    are never ancestor/descendant pairs) occupy disjoint sectors.
//! 4. **Circle radii** – are chosen sequentially from the innermost circle
//!    outwards: at least `min_circle_distance` after the previous circle, large
//!    enough for adjacent nodes on the circle (`min_node_distance`, plus
//!    `min_sector_distance` on the outermost Dendrogram circle for different
//!    parents), and large enough to clear all nodes on inner circles.  Radial
//!    constraints are solved exactly with the circle-of-safety bound
//!    `R_i + R_j + gap`, so no unrelated node rectangles overlap.
//! 5. **Edges** – all edges are routed according to `radial.routing`:
//!    Straight (clipped segment), Arc (quadratic arc sampled according to
//!    `edge_smoothness`), Curved (cubic Bezier samples), RadialPolyline
//!    (radial-in, circular arc at the mid radius, radial-out) and Bundled
//!    (quadratic paths pulled towards the component center by
//!    `bundling_strength`).
//!
//! Orientation is intentionally ignored: radial layout is rotationally
//! symmetric.  `RadialOptions` does not expose a node labeling policy, so node
//! labels are left untouched.  See `docs/algorithms/trees_radial.md`.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use crate::errors::LayoutResult;
use crate::geometry::Point;
use crate::graph::{Graph, NodeId};
use crate::options::{
    CenterPolicy, LayoutOptions, RadialCircleAssignment, RadialOptions, RadialRouting, RootPolicy,
};

use super::tree::{
    bfs_forest, border_point_toward, bundle_route, copy_subgraph_back, group_children_by_type,
    node_size_weight, roots_for_policy, selected_flags, selected_subgraph, self_loop_route,
    straight_route_for, BfsForest,
};

/// Apply the Radial layout.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    if graph.nodes.is_empty() {
        return Ok(());
    }
    if options.radial.selected_only {
        let selected = selected_flags(graph, options);
        let any_selected = selected.iter().any(|&s| s);
        let all_selected = selected.iter().all(|&s| s);
        if any_selected && !all_selected {
            if let Some(mut sub) = selected_subgraph(graph, &selected) {
                let mut opts = options.clone();
                opts.selected_nodes.clear();
                opts.selected_edges.clear();
                opts.radial.selected_only = false;
                let ro = opts.radial.clone();
                layout_core(&mut sub.graph, &opts, &ro)?;
                copy_subgraph_back(graph, &sub.graph, &sub.node_orig, &sub.edge_orig);
                return Ok(());
            }
        }
    }
    let ro = options.radial.clone();
    layout_core(graph, options, &ro)
}

fn choose_centers(
    graph: &Graph,
    components: &[Vec<NodeId>],
    policy: CenterPolicy,
    selected: &[bool],
) -> Vec<Vec<NodeId>> {
    match policy {
        CenterPolicy::Directed => {
            roots_for_policy(graph, components, RootPolicy::DirectedRoot, selected)
        }
        CenterPolicy::Centrality => {
            roots_for_policy(graph, components, RootPolicy::CenterRoot, selected)
        }
        CenterPolicy::WeightedCentrality => {
            roots_for_policy(graph, components, RootPolicy::WeightedCenterRoot, selected)
        }
        CenterPolicy::SelectedNodes => {
            let fallback = roots_for_policy(graph, components, RootPolicy::DirectedRoot, selected);
            components
                .iter()
                .enumerate()
                .map(|(ci, comp)| {
                    let sel: Vec<NodeId> = comp
                        .iter()
                        .copied()
                        .filter(|&v| selected.get(v).copied().unwrap_or(false))
                        .collect();
                    if sel.is_empty() {
                        fallback[ci].clone()
                    } else {
                        sel
                    }
                })
                .collect()
        }
    }
}

/// Absolute angular difference in `[0, pi]`.
fn angle_diff(a: f64, b: f64) -> f64 {
    let mut d = (a - b).rem_euclid(TAU);
    if d > PI {
        d = TAU - d;
    }
    d
}

/// Assign circles (before compression) for one component.
fn assign_rings(
    graph: &Graph,
    forest: &BfsForest,
    _ci: usize,
    comp: &[NodeId],
    order: &[NodeId],
    roots: &[NodeId],
    assignment: RadialCircleAssignment,
) -> Vec<usize> {
    let n = graph.nodes.len();
    let mut ring = vec![0usize; n];
    match assignment {
        RadialCircleAssignment::DistanceFromCenter => {
            for &v in comp {
                ring[v] = forest.depth[v];
            }
        }
        RadialCircleAssignment::Hierarchic => {
            // Greedy: smallest circle >= parent circle + 1 (and >= BFS depth)
            // that no already-placed neighbour uses.  A node is only placed
            // after its BFS-tree parent, so parent < child always holds.
            let mut assigned = vec![false; n];
            for &v in order {
                let lower = match forest.parent[v] {
                    Some(p) if assigned[p] => ring[p] + 1,
                    _ => forest.depth[v].min(usize::MAX / 2),
                };
                let mut r = lower;
                loop {
                    let conflict = graph
                        .neighbors(v)
                        .iter()
                        .any(|&w| assigned[w] && ring[w] == r);
                    if !conflict {
                        break;
                    }
                    r += 1;
                }
                ring[v] = r;
                assigned[v] = true;
            }
        }
        RadialCircleAssignment::Dendrogram => {
            let dmax = comp.iter().map(|&v| forest.depth[v]).max().unwrap_or(0);
            // Process from the outside in (BFS order reversed is non-increasing
            // depth).  Outer neighbours are already assigned.
            for &v in order.iter().rev() {
                let depth = forest.depth[v];
                let outer: Vec<NodeId> = graph
                    .neighbors(v)
                    .into_iter()
                    .filter(|&w| forest.depth[w] == depth + 1)
                    .collect();
                if outer.is_empty() {
                    ring[v] = dmax;
                } else {
                    let min_r = outer.iter().map(|&w| ring[w]).min().unwrap_or(dmax);
                    let mut r = min_r.saturating_sub(1);
                    if depth > 0 && r < depth {
                        r = depth;
                    }
                    ring[v] = r;
                }
            }
            for &r in roots {
                ring[r] = 0;
            }
        }
    }
    // Compress used ring values to dense circle indices, preserving order.
    let mut uniq: Vec<usize> = comp.iter().map(|&v| ring[v]).collect();
    uniq.sort_unstable();
    uniq.dedup();
    for &v in comp {
        ring[v] = uniq.binary_search(&ring[v]).unwrap_or(0);
    }
    ring
}

fn same_level_radius(
    nodes: &[NodeId],
    angle: &[f64],
    node_radius: &[f64],
    parent: &[Option<NodeId>],
    min_node: f64,
    min_sector: f64,
    outermost: bool,
) -> f64 {
    let mut req = 0.0_f64;
    for i in 0..nodes.len() {
        for j in (i + 1)..nodes.len() {
            let a = nodes[i];
            let b = nodes[j];
            let dtheta = angle_diff(angle[a], angle[b]);
            let s = (dtheta * 0.5).sin().max(1e-6);
            let mut gap = min_node;
            if outermost && min_sector > 0.0 && parent[a] != parent[b] {
                gap += min_sector;
            }
            let need = node_radius[a] + node_radius[b] + gap;
            let r = need / (2.0 * s);
            if r > req {
                req = r;
            }
        }
    }
    req
}

fn radial_component(
    graph: &mut Graph,
    forest: &BfsForest,
    children: &[Vec<NodeId>],
    ci: usize,
    roots: &[NodeId],
    ro: &RadialOptions,
) {
    let n = graph.nodes.len();
    let comp = &forest.components[ci];
    let order = &forest.comp_order[ci];

    let widths: Vec<f64> = graph.nodes.iter().map(|node| node.width).collect();
    let heights: Vec<f64> = graph.nodes.iter().map(|node| node.height).collect();
    let node_radius: Vec<f64> = (0..n)
        .map(|v| ((widths[v] * widths[v] + heights[v] * heights[v]).sqrt() * 0.5).max(0.5))
        .collect();

    let ring = assign_rings(graph, forest, ci, comp, order, roots, ro.circle_assignment);
    let max_level = comp.iter().map(|&v| ring[v]).max().unwrap_or(0);
    let mut levels: Vec<Vec<NodeId>> = vec![Vec::new(); max_level + 1];
    for &v in comp {
        levels[ring[v]].push(v);
    }

    // Subtree weights (size-aware, leaf-count-like).
    let mut weight = vec![0.0_f64; n];
    for &v in order.iter().rev() {
        let own = node_size_weight(widths[v], heights[v]);
        let child_sum: f64 = children[v].iter().map(|&c| weight[c]).sum();
        weight[v] = (own + 0.9 * child_sum).max(1e-6);
    }

    let max_child_deg = if ro.max_child_sector_degrees.is_finite() {
        ro.max_child_sector_degrees.clamp(1.0, 360.0)
    } else {
        180.0
    };
    let max_child = max_child_deg.to_radians();

    let mut angle = vec![0.0_f64; n];
    let mut sector_lo = vec![0.0_f64; n];
    let mut sector_hi = vec![0.0_f64; n];
    let start = -FRAC_PI_2;
    if roots.len() == 1 {
        let root = roots[0];
        // The root's own sector is the full circle (centred "upwards"); its
        // children's wedge is still bounded by max_child_sector.
        angle[root] = start;
        sector_lo[root] = start - PI;
        sector_hi[root] = start + PI;
    } else if roots.len() > 1 {
        let k = roots.len() as f64;
        let total: f64 = roots.iter().map(|&r| weight[r]).sum();
        let pad = 0.30 * total / k;
        let wsum = total + k * pad;
        let mut cur = start;
        for &r in roots {
            let share = (weight[r] + pad) / wsum;
            let lo = cur;
            let hi = cur + TAU * share;
            cur = hi;
            sector_lo[r] = lo;
            sector_hi[r] = hi;
            angle[r] = 0.5 * (lo + hi);
        }
    }

    for &v in order {
        let kids = &children[v];
        if kids.is_empty() {
            continue;
        }
        let sw = (sector_hi[v] - sector_lo[v]).max(0.0);
        let wedge = max_child.min(sw);
        let w_lo = angle[v] - wedge * 0.5;
        let w_hi = angle[v] + wedge * 0.5;
        let span = (w_hi - w_lo).max(0.0);
        let k = kids.len() as f64;
        let total: f64 = kids.iter().map(|&c| weight[c]).sum();
        let pad = 0.30 * total / k;
        let wsum = total + k * pad;
        let mut cur = w_lo;
        for &c in kids {
            let share = (weight[c] + pad) / wsum;
            let lo = cur;
            let hi = cur + span * share;
            cur = hi;
            sector_lo[c] = lo;
            sector_hi[c] = hi.max(lo + 1e-12);
            angle[c] = 0.5 * (sector_lo[c] + sector_hi[c]);
        }
    }

    let min_circle = if ro.min_circle_distance.is_finite() && ro.min_circle_distance > 0.0 {
        ro.min_circle_distance
    } else {
        80.0
    };
    let min_node = if ro.min_node_distance.is_finite() && ro.min_node_distance >= 0.0 {
        ro.min_node_distance
    } else {
        10.0
    };
    let min_sector = if ro.min_sector_distance.is_finite() {
        ro.min_sector_distance.max(0.0)
    } else {
        0.0
    };
    let is_dendrogram = ro.circle_assignment == RadialCircleAssignment::Dendrogram;

    // Choose circle radii sequentially from the inside out.
    let mut radii = vec![0.0_f64; max_level + 1];
    for l in 0..=max_level {
        let mut req = if l == 0 {
            0.0
        } else {
            radii[l - 1] + min_circle
        };
        let outermost = l == max_level;
        if !ro.allow_overlaps {
            let same = same_level_radius(
                &levels[l],
                &angle,
                &node_radius,
                &forest.parent,
                min_node,
                if is_dendrogram { min_sector } else { 0.0 },
                outermost,
            );
            req = req.max(same);
            // Cross-circle constraints against all inner circles.
            for &v in &levels[l] {
                for pl in 0..l {
                    for &u in &levels[pl] {
                        let need = node_radius[v] + node_radius[u] + min_node;
                        let dtheta = angle_diff(angle[v], angle[u]);
                        let cos = dtheta.cos();
                        let sin = dtheta.sin().abs();
                        let r_inner = radii[pl];
                        let disc = need * need - r_inner * r_inner * sin * sin;
                        if disc <= 0.0 {
                            continue;
                        }
                        let lower = r_inner * cos + disc.sqrt();
                        if lower > req {
                            req = lower;
                        }
                    }
                }
            }
        }
        radii[l] = req.max(0.0);
        if l == 0 && levels[0].len() == 1 {
            radii[0] = 0.0;
        }
    }

    for &v in comp {
        graph.nodes[v].center = Point::from_polar(radii[ring[v]], angle[v]);
    }
}

fn layout_core(graph: &mut Graph, options: &LayoutOptions, ro: &RadialOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let initial: Vec<Point> = graph.nodes.iter().map(|node| node.center).collect();
    let selected = selected_flags(graph, options);

    // Largest component (ties: smallest index) is primary and centred on the
    // origin; other components are shelf-packed beside it.
    let mut components = graph.connected_components();
    components.sort_by(|a, b| {
        b.len()
            .cmp(&a.len())
            .then_with(|| a.first().cmp(&b.first()))
    });
    let centers = choose_centers(graph, &components, ro.center_policy, &selected);
    let forest = bfs_forest(graph, &components, &centers, true);
    let mut children = forest.children.clone();
    if ro.from_sketch {
        for v in 0..n {
            let p0 = initial[v];
            children[v].sort_by(|&a, &b| {
                let da = initial[a] - p0;
                let db = initial[b] - p0;
                let aa = if da.length_squared() > 1e-12 {
                    da.y.atan2(da.x)
                } else {
                    f64::INFINITY
                };
                let ab = if db.length_squared() > 1e-12 {
                    db.y.atan2(db.x)
                } else {
                    f64::INFINITY
                };
                aa.partial_cmp(&ab)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| {
                        initial[a]
                            .x
                            .partial_cmp(&initial[b].x)
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .then_with(|| a.cmp(&b))
            });
        }
    }

    group_children_by_type(graph, options, &mut children);
    for (ci, roots) in centers.iter().enumerate() {
        radial_component(graph, &forest, &children, ci, roots, ro);
    }

    // Shelf-pack secondary components to the right of / below the primary one.
    if components.len() > 1 {
        let primary = graph.bounds_of(&components[0]);
        let gap = options.component_spacing.max(40.0);
        let row_right = primary.right() + primary.width.max(600.0) + gap;
        let mut cursor_x = primary.right() + gap;
        let mut row_top = primary.top();
        let mut row_h = primary.height;
        for comp in components.iter().skip(1) {
            let b = graph.bounds_of(comp);
            if cursor_x + b.width > row_right && cursor_x > primary.right() + gap + 1e-9 {
                cursor_x = primary.left();
                row_top += row_h + gap;
                row_h = 0.0;
            }
            let delta = Point::new(cursor_x - b.left(), row_top - b.top());
            for &v in comp {
                graph.nodes[v].center += delta;
            }
            cursor_x += b.width + gap;
            row_h = row_h.max(b.height);
        }
    }

    // Component anchors for bundled routing: the mean of each component's
    // center nodes (which is the local origin before component packing).
    let mut anchors = vec![Point::ZERO; components.len()];
    for ci in 0..components.len() {
        let roots = &centers[ci];
        if !roots.is_empty() {
            let mut acc = Point::ZERO;
            for &r in roots {
                acc += graph.nodes[r].center;
            }
            anchors[ci] = acc / roots.len() as f64;
        } else {
            anchors[ci] = graph.bounds_of(&components[ci]).center();
        }
    }

    // Route every edge according to the radial routing style.
    let mut routes: Vec<Vec<Point>> = vec![Vec::new(); graph.edges.len()];
    for ei in 0..graph.edges.len() {
        let anchor = forest
            .comp_of
            .get(graph.edges[ei].source)
            .and_then(|&ci| anchors.get(ci))
            .copied()
            .unwrap_or(Point::ZERO);
        routes[ei] = radial_edge_route(graph, ei, ro, anchor);
    }
    for (ei, route) in routes.into_iter().enumerate() {
        graph.edges[ei].route = route;
    }
    Ok(())
}

fn radial_edge_route(graph: &Graph, ei: usize, ro: &RadialOptions, anchor: Point) -> Vec<Point> {
    let e = &graph.edges[ei];
    if e.source == e.target {
        return self_loop_route(&graph.nodes[e.source].rect());
    }
    let s = &graph.nodes[e.source];
    let t = &graph.nodes[e.target];
    let cs = s.center;
    let ct = t.center;
    let chord = ct - cs;
    match ro.routing {
        RadialRouting::Straight => straight_route_for(graph, ei),
        RadialRouting::Arc => {
            if chord.length() < 1e-9 {
                return straight_route_for(graph, ei);
            }
            let mid = (cs + ct) * 0.5;
            let mut perp = Point::new(-chord.y, chord.x).normalized();
            if perp.dot(mid) < 0.0 || (perp.dot(mid).abs() <= 1e-9 && perp.x > 0.0) {
                perp = Point::new(-perp.x, -perp.y);
            }
            let smooth = ro.edge_smoothness.clamp(0.0, 1.0);
            let b = (chord.length() * (0.22 + 0.16 * smooth)).max(6.0)
                + ro.min_edge_distance.max(0.0) * 0.1;
            let ctrl = mid + perp * b;
            let ds = ctrl - cs;
            let dt = ctrl - ct;
            let start = if ds.length() > 1e-9 {
                border_point_toward(cs, ctrl, &s.rect())
            } else {
                border_point_toward(cs, ct, &s.rect())
            };
            let end = if dt.length() > 1e-9 {
                border_point_toward(ct, ctrl, &t.rect())
            } else {
                border_point_toward(ct, cs, &t.rect())
            };
            let segs = (4.0 + smooth * 12.0).round().max(3.0) as usize;
            dedup_consecutive(quadratic_samples_radial(start, ctrl, end, segs))
        }
        RadialRouting::Curved => {
            if chord.length() < 1e-9 {
                return straight_route_for(graph, ei);
            }
            let len = chord.length();
            let chord_dir = chord / len;
            let mid = (cs + ct) * 0.5;
            let mut perp = Point::new(-chord_dir.y, chord_dir.x);
            if perp.dot(mid) < 0.0 || (perp.dot(mid).abs() <= 1e-9 && perp.x > 0.0) {
                perp = Point::new(-perp.x, -perp.y);
            }
            let bend = len * 0.30;
            let c1 = cs + chord_dir * (len * 0.30) + perp * bend;
            let c2 = ct - chord_dir * (len * 0.30) + perp * bend;
            let start = border_point_toward(cs, c1, &s.rect());
            let end = border_point_toward(ct, c2, &t.rect());
            let smooth = ro.edge_smoothness.clamp(0.0, 1.0);
            let segs = (10.0 + smooth * 10.0).round().max(6.0) as usize;
            let mut pts = Vec::with_capacity(segs + 1);
            for i in 0..=segs {
                let u = i as f64 / segs as f64;
                let v = 1.0 - u;
                let p = start * (v * v * v)
                    + c1 * (3.0 * v * v * u)
                    + c2 * (3.0 * v * u * u)
                    + end * (u * u * u);
                pts.push(p);
            }
            dedup_consecutive(pts)
        }
        RadialRouting::RadialPolyline => {
            let rs = cs.length();
            let rt = ct.length();
            let mid_r = 0.5 * (rs + rt);
            if mid_r < 1e-9 || chord.length() < 1e-9 {
                return straight_route_for(graph, ei);
            }
            let dir = if chord.length() > 1e-9 {
                chord
            } else {
                Point::new(1.0, 0.0)
            };
            let ang_s = if rs > 1e-9 {
                cs.y.atan2(cs.x)
            } else {
                dir.y.atan2(dir.x)
            };
            let ang_t = if rt > 1e-9 { ct.y.atan2(ct.x) } else { ang_s };
            let mut diff = ang_t - ang_s;
            while diff > PI {
                diff -= TAU;
            }
            while diff < -PI {
                diff += TAU;
            }
            let smooth = ro.edge_smoothness.clamp(0.0, 1.0);
            let steps = (3.0 + smooth * 7.0).round().max(2.0) as usize;
            let mut mids: Vec<Point> = Vec::with_capacity(steps);
            for i in 1..=steps {
                let a = ang_s + diff * (i as f64 / (steps + 1) as f64);
                mids.push(Point::from_polar(mid_r, a));
            }
            let first = mids[0];
            let last = *mids.last().unwrap();
            let ds = first - cs;
            let dt = last - ct;
            let start = if ds.length() > 1e-9 {
                border_point_toward(cs, first, &s.rect())
            } else {
                border_point_toward(cs, ct, &s.rect())
            };
            let end = if dt.length() > 1e-9 {
                border_point_toward(ct, last, &t.rect())
            } else {
                border_point_toward(ct, cs, &t.rect())
            };
            let mut route = Vec::with_capacity(steps + 2);
            route.push(start);
            route.extend(mids);
            route.push(end);
            dedup_consecutive(route)
        }
        RadialRouting::Bundled => {
            bundle_route(graph, ei, ro.bundling_strength.clamp(0.0, 1.0), anchor)
        }
    }
}

fn quadratic_samples_radial(p0: Point, p1: Point, p2: Point, steps: usize) -> Vec<Point> {
    let steps = steps.max(2);
    (0..=steps)
        .map(|i| {
            let t = i as f64 / steps as f64;
            let u = 1.0 - t;
            p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t)
        })
        .collect()
}

fn dedup_consecutive(mut route: Vec<Point>) -> Vec<Point> {
    route.retain(|p| p.is_finite());
    let mut out: Vec<Point> = Vec::with_capacity(route.len());
    for p in route {
        if out.last().map_or(true, |q: &Point| q.distance(p) > 1e-7) {
            out.push(p);
        }
    }
    if out.len() < 2 {
        let p = out.first().copied().unwrap_or(Point::ZERO);
        out = vec![p, p];
    }
    out
}
