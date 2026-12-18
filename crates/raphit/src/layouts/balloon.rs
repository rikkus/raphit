//! Balloon tree layout.
//!
//! The graph is reduced to a spanning forest, a root is chosen per component
//! (Directed / Center / Weighted Center / Selected policy), and each subtree is
//! allocated a nested angular wedge:
//!
//! * root children partition the preferred root wedge;
//! * every other node's children partition a wedge of
//!   `min(preferred_child_wedge, own_sector_width)`, centred on the node's
//!   radial direction.
//!
//! Because child wedges are nested in the parent's sector, every subtree stays
//! inside a disjoint angular wedge of its ancestors.  Node radii start at
//! `minimal_edge_length` (or a size-aware lower bound so that boxes never
//! overlap their parent) and are then expanded by an exact collision-relaxation
//! loop: for every overlapping pair the outer node is pushed radially outwards
//! until the pair's centre distance reaches the sum of their visual (node +
//! label) half diagonals.  Angles are never changed, so the wedge invariants
//! survive the relaxation.
//!
//! Non-tree edges are routed according to `balloon.routing`; tree edges are
//! straight border-clipped radial segments.  The layout is radial and ignores
//! `options.orientation`.  See `docs/algorithms/trees_radial.md`.
//!
//! Implementation notes: `place_children_interleaved` alternates radii of odd
//! children, and `straighten_chains` aligns a sole child with its parent's
//! radial direction (which only differs from the default when `from_sketch`
//! also supplies a skewed initial direction).

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use super::tree::{
    bfs_forest, copy_subgraph_back, group_children_by_type, node_size_weight, place_edge_labels,
    roots_for_policy, route_non_tree_edges, selected_flags, selected_subgraph, straight_route_for,
    BfsForest,
};
use crate::errors::LayoutResult;
use crate::geometry::{Point, Rect};
use crate::graph::{Graph, NodeId};
use crate::options::{BalloonOptions, LayoutOptions, NodeLabelingStyle};

/// Apply the Balloon tree layout.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    if graph.nodes.is_empty() {
        return Ok(());
    }
    if options.balloon.act_on_selection_only {
        let selected = selected_flags(graph, options);
        let any_selected = selected.iter().any(|&s| s);
        let all_selected = selected.iter().all(|&s| s);
        if any_selected && !all_selected {
            if let Some(mut sub) = selected_subgraph(graph, &selected) {
                let mut opts = options.clone();
                opts.selected_nodes.clear();
                opts.selected_edges.clear();
                opts.balloon.act_on_selection_only = false;
                let b = opts.balloon.clone();
                layout_with_options(&mut sub.graph, &opts, &b)?;
                copy_subgraph_back(graph, &sub.graph, &sub.node_orig, &sub.edge_orig);
                return Ok(());
            }
        }
    }
    let b = options.balloon.clone();
    layout_with_options(graph, options, &b)
}

/// Balloon core with an explicit option set; also used for the approximate
/// `TreeLayoutStyle::Balloon` tree style.
pub(crate) fn layout_with_options(
    graph: &mut Graph,
    options: &LayoutOptions,
    bo: &BalloonOptions,
) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let initial: Vec<Point> = graph.nodes.iter().map(|node| node.center).collect();
    let selected = selected_flags(graph, options);

    // The largest component (ties: smallest node index) is the primary one and
    // keeps its root at the origin; the others are shelf-packed beside it.
    let mut components = graph.connected_components();
    components.sort_by(|a, b| {
        b.len()
            .cmp(&a.len())
            .then_with(|| a.first().cmp(&b.first()))
    });
    let comp_roots = roots_for_policy(graph, &components, bo.root_policy, &selected);
    let forest = bfs_forest(graph, &components, &comp_roots, true);
    let mut children = forest.children.clone();
    if bo.from_sketch {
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

    // Lay out each component around its own root at the origin.
    for ci in 0..components.len() {
        let root = forest.comp_roots[ci][0];
        balloon_component(graph, &forest, &children, ci, root, bo);
    }

    // Shelf-pack secondary components beside the primary one.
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

    // Tree edges: straight radial (center-to-center clipped).
    for ei in 0..graph.edges.len() {
        if forest.tree_edge[ei] {
            graph.edges[ei].route = straight_route_for(graph, ei);
        }
    }
    route_non_tree_edges(
        graph,
        &forest.tree_edge,
        bo.routing,
        bo.bundling_strength,
        Some(&forest.parent),
        Point::ZERO,
    );
    if bo.place_edge_labels {
        place_edge_labels(graph);
    }
    Ok(())
}

fn support(rect: &Rect, dir: Point) -> f64 {
    dir.x.abs() * rect.width * 0.5 + dir.y.abs() * rect.height * 0.5
}

fn normalize_positive_deg(value: f64, default: f64, lo: f64, hi: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value.clamp(lo, hi)
    } else {
        default.clamp(lo, hi)
    }
}

fn stack_labels_centered(labels: &mut [crate::graph::NodeLabel]) {
    let k = labels.len();
    if k == 0 {
        return;
    }
    let gap = 2.0_f64;
    let total: f64 =
        labels.iter().map(|l| l.height).sum::<f64>() + gap * (k.saturating_sub(1)) as f64;
    let mut y = -total * 0.5;
    for label in labels.iter_mut() {
        label.dx = 0.0;
        label.dy = y + label.height * 0.5;
        y += label.height + gap;
    }
}

/// Apply the balloon node-label placement style and return the visual radius
/// (maximum distance from the node centre to a corner of its node+label
/// bounding box) used by the collision relaxation.
fn apply_labels(
    graph: &mut Graph,
    v: NodeId,
    is_leaf: bool,
    is_root: bool,
    angle: f64,
    style: NodeLabelingStyle,
    center: Point,
) -> f64 {
    let node = &mut graph.nodes[v];
    let base_rect = Rect::from_center(center, node.width, node.height);
    let mut include_labels = false;
    if !node.labels.is_empty() {
        match style {
            NodeLabelingStyle::None => {}
            NodeLabelingStyle::Horizontal => {
                stack_labels_centered(&mut node.labels);
                include_labels = true;
            }
            NodeLabelingStyle::RayLikeLeaves => {
                include_labels = true;
                if is_leaf && !is_root {
                    let dir = Point::new(angle.cos(), angle.sin());
                    let perp = Point::new(-dir.y, dir.x);
                    let k = node.labels.len();
                    let gap = 2.0_f64;
                    let total: f64 = node.labels.iter().map(|l| l.height).sum::<f64>()
                        + gap * (k.saturating_sub(1)) as f64;
                    let mut shift = -total * 0.5;
                    let node_support = support(&base_rect, dir) + 5.0;
                    for label in node.labels.iter_mut() {
                        let lab_support =
                            dir.x.abs() * label.width * 0.5 + dir.y.abs() * label.height * 0.5;
                        let along = node_support + lab_support;
                        let off = dir * along + perp * (shift + label.height * 0.5);
                        label.dx = off.x;
                        label.dy = off.y;
                        shift += label.height + gap;
                    }
                } else {
                    stack_labels_centered(&mut node.labels);
                }
            }
            NodeLabelingStyle::ConsiderPosition => {
                include_labels = true;
            }
        }
    }
    let mut bbox = base_rect;
    if include_labels {
        for label in &node.labels {
            bbox = bbox.union(&label.rect(center));
        }
    }
    let corners = [
        Point::new(bbox.left(), bbox.top()),
        Point::new(bbox.right(), bbox.top()),
        Point::new(bbox.left(), bbox.bottom()),
        Point::new(bbox.right(), bbox.bottom()),
    ];
    corners
        .iter()
        .map(|&p| p.distance(center))
        .fold(0.0_f64, f64::max)
}

fn push_out(
    v: NodeId,
    delta: f64,
    radius: &mut [f64],
    edge_step: &[f64],
    children: &[Vec<NodeId>],
) {
    let mut stack = vec![(v, delta)];
    while let Some((u, d)) = stack.pop() {
        radius[u] += d;
        for &c in &children[u] {
            let min_r = radius[u] + edge_step[c];
            if radius[c] < min_r - 1e-9 {
                stack.push((c, min_r - radius[c]));
            }
        }
    }
}

/// Radius that moves `outer` (currently at `r_outer`) exactly far enough from
/// `inner` (at `r_inner`) along their fixed rays so that the centre distance is
/// at least `need`.
fn radius_for_separation(r_inner: f64, r_outer: f64, delta_angle: f64, need: f64) -> f64 {
    let cos = delta_angle.cos();
    let sin = delta_angle.sin();
    let disc = (need * need - r_inner * r_inner * sin * sin).max(0.0);
    let target = r_inner * cos + disc.sqrt();
    (target - r_outer).max(0.25)
}

fn balloon_component(
    graph: &mut Graph,
    forest: &BfsForest,
    children: &[Vec<NodeId>],
    ci: usize,
    root: NodeId,
    bo: &BalloonOptions,
) {
    let n = graph.nodes.len();
    let comp = &forest.components[ci];
    let order = &forest.comp_order[ci];

    let widths: Vec<f64> = graph.nodes.iter().map(|node| node.width).collect();
    let heights: Vec<f64> = graph.nodes.iter().map(|node| node.height).collect();

    // Subtree weights: own size plus the (discounted) sum of child weights, so
    // both leaf counts and node dimensions drive the angular allocation.
    let mut weight = vec![0.0_f64; n];
    for &v in order.iter().rev() {
        let own = node_size_weight(widths[v], heights[v]);
        let child_sum: f64 = children[v].iter().map(|&c| weight[c]).sum();
        weight[v] = (own + 0.9 * child_sum).max(1e-6);
    }

    let min_edge = if bo.minimal_edge_length.is_finite() && bo.minimal_edge_length > 0.0 {
        bo.minimal_edge_length
    } else {
        40.0
    };
    let compact = if bo.compactness_factor.is_finite() && bo.compactness_factor > 0.0 {
        bo.compactness_factor.max(0.1)
    } else {
        1.0
    };
    let target_len = (min_edge * compact.max(1.0)).max(min_edge);
    let root_wedge_deg = normalize_positive_deg(bo.preferred_root_wedge_degrees, 360.0, 1.0, 360.0);
    let child_wedge_deg =
        normalize_positive_deg(bo.preferred_child_wedge_degrees, 120.0, 1.0, 359.0);
    let root_wedge = root_wedge_deg.to_radians();
    let child_wedge = child_wedge_deg.to_radians();

    let mut angle = vec![0.0_f64; n];
    let mut radius = vec![0.0_f64; n];
    let mut edge_step = vec![0.0_f64; n];
    let mut sector_lo = vec![0.0_f64; n];
    let mut sector_hi = vec![0.0_f64; n];

    let start = -FRAC_PI_2 - root_wedge * 0.5;
    sector_lo[root] = start;
    sector_hi[root] = start + root_wedge;
    angle[root] = start + root_wedge * 0.5;
    radius[root] = 0.0;

    for &v in order {
        let kids = &children[v];
        if kids.is_empty() {
            continue;
        }
        let (w_lo, w_hi) = if v == root {
            (sector_lo[root], sector_hi[root])
        } else {
            let sw = (sector_hi[v] - sector_lo[v]).max(0.0);
            let pref = child_wedge.min(sw);
            let half = pref * 0.5;
            (angle[v] - half, angle[v] + half)
        };
        let span = (w_hi - w_lo).max(0.0);
        if kids.len() == 1 {
            let c = kids[0];
            let center = if v == root { angle[root] } else { angle[v] };
            let mut a = center;
            if !bo.straighten_chains && bo.from_sketch {
                let d = graph.nodes[c].center - graph.nodes[v].center; // initial positions still present here
                if d.length_squared() > 1e-12 {
                    let desired = d.y.atan2(d.x);
                    let margin = span * 0.15;
                    let lo = w_lo + margin;
                    let hi = w_hi - margin;
                    if hi > lo {
                        let mut diff = desired - center;
                        while diff > PI {
                            diff -= TAU;
                        }
                        while diff < -PI {
                            diff += TAU;
                        }
                        a = (center + diff).clamp(lo, hi);
                    }
                }
            }
            let half = (a - w_lo).min(w_hi - a).max(0.0);
            sector_lo[c] = a - half;
            sector_hi[c] = a + half;
            angle[c] = a;
            let dir = Point::new(a.cos(), a.sin());
            let pr = Rect::from_center(Point::ZERO, widths[v], heights[v]);
            let cr = Rect::from_center(Point::ZERO, widths[c], heights[c]);
            let step = target_len.max(support(&pr, dir) + support(&cr, dir) + 4.0);
            radius[c] = radius[v] + step;
            edge_step[c] = step;
        } else {
            let k = kids.len() as f64;
            let total: f64 = kids.iter().map(|&c| weight[c]).sum();
            // Add a little padding so no child gets a vanishingly narrow wedge.
            let pad = 0.30 * total / k;
            let wsum = total + k * pad;
            let mut cur = w_lo;
            for (i, &c) in kids.iter().enumerate() {
                let share = (weight[c] + pad) / wsum;
                let lo = cur;
                let hi = cur + span * share;
                cur = hi;
                sector_lo[c] = lo;
                sector_hi[c] = hi.max(lo + 1e-9);
                angle[c] = 0.5 * (sector_lo[c] + sector_hi[c]);
                let dir = Point::new(angle[c].cos(), angle[c].sin());
                let pr = Rect::from_center(Point::ZERO, widths[v], heights[v]);
                let cr = Rect::from_center(Point::ZERO, widths[c], heights[c]);
                let step = target_len.max(support(&pr, dir) + support(&cr, dir) + 4.0);
                let mut r = radius[v] + step;
                if bo.place_children_interleaved && i % 2 == 1 {
                    r += 0.5 * target_len;
                }
                radius[c] = r;
                edge_step[c] = step;
            }
        }
    }

    // Node labels are placed relative to the node centre; the collision
    // relaxation uses node+label visual bounds when labeling is active.
    let mut visual_radius = vec![0.0_f64; n];
    for &v in comp {
        let center = Point::from_polar(radius[v], angle[v]);
        let is_leaf = children[v].is_empty();
        visual_radius[v] = apply_labels(
            graph,
            v,
            is_leaf,
            v == root,
            angle[v],
            bo.node_labeling,
            center,
        );
    }

    if !bo.allow_overlaps {
        let gap = 4.0_f64;
        for _round in 0..500 {
            let mut any = false;
            for i in 0..comp.len() {
                for j in (i + 1)..comp.len() {
                    let a = comp[i];
                    let b = comp[j];
                    let pa = Point::from_polar(radius[a], angle[a]);
                    let pb = Point::from_polar(radius[b], angle[b]);
                    let need = visual_radius[a] + visual_radius[b] + gap;
                    let d = pa.distance(pb);
                    if d + 1e-7 >= need {
                        continue;
                    }
                    any = true;
                    let (outer, inner) = if radius[a] > radius[b] + 1e-9 {
                        (a, b)
                    } else if radius[b] > radius[a] + 1e-9 {
                        (b, a)
                    } else if forest.depth[a] > forest.depth[b]
                        || (forest.depth[a] == forest.depth[b] && a > b)
                    {
                        (a, b)
                    } else {
                        (b, a)
                    };
                    let mut da = (angle[outer] - angle[inner]).abs();
                    while da > PI {
                        da = (da - TAU).abs();
                    }
                    let delta = radius_for_separation(radius[inner], radius[outer], da, need);
                    push_out(outer, delta, &mut radius, &edge_step, children);
                }
            }
            if !any {
                break;
            }
        }
        // Guaranteed fallback: scale all non-root radii uniformly until no
        // visual boxes overlap.  Uniform scaling preserves all angular
        // invariants and parent-before-child ordering.
        for _ in 0..240 {
            let mut any = false;
            for i in 0..comp.len() {
                for j in (i + 1)..comp.len() {
                    let a = comp[i];
                    let b = comp[j];
                    let pa = Point::from_polar(radius[a], angle[a]);
                    let pb = Point::from_polar(radius[b], angle[b]);
                    if pa.distance(pb) + 1e-7 < visual_radius[a] + visual_radius[b] + gap {
                        any = true;
                        break;
                    }
                }
                if any {
                    break;
                }
            }
            if !any {
                break;
            }
            for &v in comp {
                if v != root {
                    radius[v] *= 1.08;
                }
            }
        }
    }

    for &v in comp {
        graph.nodes[v].center = Point::from_polar(radius[v], angle[v]);
    }
}
