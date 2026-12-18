//! Tree map layout.
//!
//! The layout visualises a hierarchy as nested rectangles whose areas encode
//! node weights.  It resizes every node (including group containers) and does
//! not route edges: all routes are cleared so the result contains no stale edge
//! geometry.
//!
//! ## Hierarchy
//!
//! 1. If all edges form a **directed rooted forest** (indegree <= 1, no
//!    undirected cycle, all edges directed parent -> child), the hierarchy is
//!    determined solely from the edge structure and any grouping is ignored.  A
//!    forest with several roots is placed under an implicit synthetic root;
//!    the roots share the outer rectangle as siblings.
//! 2. Otherwise, if the graph has nested groups, the parent links define the
//!    hierarchy.  Group insets are honoured when `obey_insets` is set.
//! 3. Otherwise the input is rejected with `LayoutError::InvalidInput`.
//!
//! An edgeless graph without groups is accepted as a forest of singleton
//! roots; an empty graph is a no-op.
//!
//! ## Weights
//!
//! Leaf weights come from `weight_mode`: the current node area
//! (`width * height`) for `FromCurrentNodeSize`, the first numeric node label
//! for `FromLabelText` (non-numeric, non-positive or non-finite values fall
//! back to the current area, or 1.0 when that is unusable), or 1.0 for
//! `Uniform`.  An internal node's weight is the sum of its children; its own
//! size/label is irrelevant.  Weights are clamped into `[1e-9, 1e15]`; if the
//! total is still not usable, uniform weights are substituted.
//!
//! ## Tiling
//!
//! * **Squarified** — Bruls/Huizing/van Wijk style row-based squarify.  Rows
//!   are built along the shorter side of the remaining rectangle and the
//!   prefix of items that minimises the worst aspect-ratio deviation from
//!   `aspect_ratio` (width/height) is committed.  Gutters are reserved in the
//!   row thickness/length formulas so that sibling gaps equal `spacing`.
//! * **Slice-and-Dice** — children are stacked vertically (slice) or side by
//!   side (dice) with sizes proportional to weight, alternating with the
//!   hierarchy depth (root's children slice, next level dice, ...).
//!
//! The outer rectangle starts at `preferred_width` x `preferred_height`.  If
//! the result violates `minimum_node_width`/`minimum_node_height`, can not
//! honour `spacing`, or a group's insets leave no usable room, the outer
//! rectangle is enlarged and the tiling is repeated until the constraints are
//! met (or an iteration/scale cap is reached).  When everything fits, the
//! union of all nodes is exactly the preferred outer rectangle.
//!
//! Ordering follows `leaf_order` (trailing, leading or mixed) and
//! `order_policy` (descending or ascending subtree weight); ties are broken by
//! node index.  The same order is used at the top level and inside every
//! container.
//!
//! See `docs/algorithms/family_treemap.md` for the full discussion and
//! limitations.

use crate::errors::{LayoutError, LayoutResult};
use crate::geometry::{Insets, Point, Rect};
use crate::graph::{Graph, NodeId};
use crate::options::{
    LayoutOptions, TreeMapLeafOrder, TreeMapOptions, TreeMapOrder, TreeMapTiling, TreeMapWeight,
};
use std::cmp::Ordering as CmpOrdering;

// ---------------------------------------------------------------------------
// Hierarchy
// ---------------------------------------------------------------------------

struct Hierarchy {
    children: Vec<Vec<NodeId>>,
    top: Vec<NodeId>,
    /// True when the hierarchy comes from nested grouping (so group insets are
    /// honoured).  False for edge-derived and edgeless-singleton hierarchies.
    from_groups: bool,
    /// True when the hierarchy was derived from directed edges.  The derived
    /// parent links are then written back to `Node::parent` so that the
    /// resulting nested geometry is recognised by validation and renderers
    /// (grouping is ignored for this input form).
    from_edges: bool,
}

/// Check that every edge is directed, has distinct endpoints, has at most one
/// incoming edge per node and that the underlying undirected graph is
/// acyclic.  Returns the roots (nodes without incoming edges) on success.
fn directed_forest_roots(graph: &Graph) -> Result<Vec<NodeId>, String> {
    let n = graph.nodes.len();
    let mut indeg = vec![0usize; n];
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for (ei, e) in graph.edges.iter().enumerate() {
        if !e.directed {
            return Err(format!("edge {ei} (\"{}\") is undirected", e.id));
        }
        if e.source == e.target {
            return Err(format!("edge {ei} (\"{}\") is a self-loop", e.id));
        }
        let a = find(&mut parent, e.source);
        let b = find(&mut parent, e.target);
        if a == b {
            return Err(format!(
                "edge {ei} (\"{}\") closes an undirected cycle",
                e.id
            ));
        }
        parent[a] = b;
        indeg[e.target] += 1;
        if indeg[e.target] > 1 {
            return Err(format!(
                "node \"{}\" has more than one incoming edge (not a rooted tree)",
                graph.nodes[e.target].id
            ));
        }
    }
    Ok((0..n).filter(|&i| indeg[i] == 0).collect())
}

fn validate_parent_links(graph: &Graph) -> Result<(), String> {
    let n = graph.nodes.len();
    for (i, node) in graph.nodes.iter().enumerate() {
        if let Some(p) = node.parent {
            if p >= n {
                return Err(format!("node {i} has out-of-range parent {p}"));
            }
            if p == i {
                return Err(format!("node {i} is its own parent"));
            }
            let mut seen = vec![false; n];
            let mut cur = p;
            seen[i] = true;
            loop {
                if seen[cur] {
                    return Err(format!("parent cycle involving node {i}"));
                }
                seen[cur] = true;
                match graph.nodes[cur].parent {
                    Some(next) => cur = next,
                    None => break,
                }
            }
        }
    }
    Ok(())
}

fn build_hierarchy(graph: &Graph) -> LayoutResult<Hierarchy> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(Hierarchy {
            children: Vec::new(),
            top: Vec::new(),
            from_groups: false,
            from_edges: false,
        });
    }
    let has_groups = graph.has_groups();
    let has_edges = !graph.edges.is_empty();

    if has_edges {
        match directed_forest_roots(graph) {
            Ok(roots) => {
                // A structurally directed rooted tree determines the hierarchy;
                // grouping is ignored in that case.
                let mut children = vec![Vec::new(); n];
                for e in &graph.edges {
                    children[e.source].push(e.target);
                }
                for list in &mut children {
                    list.sort_unstable();
                }
                return Ok(Hierarchy {
                    children,
                    top: roots,
                    from_groups: false,
                    from_edges: true,
                });
            }
            Err(reason) => {
                if has_groups {
                    // Grouping wins when the edge structure is not a directed
                    // rooted tree (e.g. hierarchy1 has 110 non-tree edges).
                    return group_hierarchy(graph, n).map_err(LayoutError::invalid_input);
                }
                return Err(LayoutError::invalid_input(format!(
                    "tree map requires nested groups or a directed rooted tree (edges parent -> child); the graph has neither: {reason}"
                )));
            }
        }
    }

    if has_groups {
        return group_hierarchy(graph, n).map_err(LayoutError::invalid_input);
    }

    // Edgeless and ungrouped: treat every node as the root of a singleton
    // tree; the implicit synthetic root places them side by side.
    Ok(Hierarchy {
        children: vec![Vec::new(); n],
        top: (0..n).collect(),
        from_groups: false,
        from_edges: false,
    })
}

fn group_hierarchy(graph: &Graph, n: usize) -> Result<Hierarchy, String> {
    validate_parent_links(graph)?;
    let mut children = graph.child_lists();
    for list in &mut children {
        list.sort_unstable();
    }
    let top = graph.top_level();
    if top.is_empty() && n > 0 {
        return Err("grouping hierarchy has no top-level node (parent cycle)".to_string());
    }
    // Every node must be reachable from a top-level node; a dangling parent
    // chain would otherwise silently lose nodes.
    let mut seen = vec![false; n];
    let mut stack: Vec<NodeId> = top.clone();
    while let Some(x) = stack.pop() {
        if seen[x] {
            continue;
        }
        seen[x] = true;
        for &c in &children[x] {
            stack.push(c);
        }
    }
    if seen.iter().any(|&s| !s) {
        return Err("grouping hierarchy is not a forest of parent links".to_string());
    }
    Ok(Hierarchy {
        children,
        top,
        from_groups: true,
        from_edges: false,
    })
}

// ---------------------------------------------------------------------------
// Weights
// ---------------------------------------------------------------------------

fn leaf_weight(node: &crate::graph::Node, options: &TreeMapOptions) -> f64 {
    let area = if node.width.is_finite()
        && node.height.is_finite()
        && node.width > 0.0
        && node.height > 0.0
    {
        node.width * node.height
    } else {
        0.0
    };
    let fallback = if area.is_finite() && area > 0.0 {
        area
    } else {
        1.0
    };
    let raw = match options.weight_mode {
        TreeMapWeight::FromCurrentNodeSize => fallback,
        TreeMapWeight::Uniform => 1.0,
        TreeMapWeight::FromLabelText => {
            let mut value: Option<f64> = None;
            for label in &node.labels {
                if let Ok(v) = label.text.trim().parse::<f64>() {
                    if v.is_finite() {
                        value = Some(v);
                        break;
                    }
                }
            }
            match value {
                Some(v) if v.is_finite() && v > 0.0 => v,
                _ => fallback,
            }
        }
    };
    raw.clamp(1e-9, 1e15)
}

fn compute_weights(graph: &Graph, hierarchy: &Hierarchy, options: &TreeMapOptions) -> Vec<f64> {
    let n = graph.nodes.len();
    let mut weight = vec![0.0f64; n];
    // Iterative post-order over the hierarchy.
    let mut order: Vec<NodeId> = Vec::with_capacity(n);
    let mut stack: Vec<NodeId> = hierarchy.top.clone();
    while let Some(x) = stack.pop() {
        order.push(x);
        for &c in &hierarchy.children[x] {
            stack.push(c);
        }
    }
    for &x in order.iter().rev() {
        if hierarchy.children[x].is_empty() {
            weight[x] = leaf_weight(&graph.nodes[x], options);
        } else {
            weight[x] = hierarchy.children[x].iter().map(|&c| weight[c]).sum();
        }
    }
    let total: f64 = hierarchy.top.iter().map(|&r| weight[r]).sum();
    if !total.is_finite() || total <= 0.0 {
        // Degenerate (overflow / no positive weight): fall back to uniform
        // weights so that the layout remains finite.
        for &x in &order {
            if hierarchy.children[x].is_empty() {
                weight[x] = 1.0;
            }
        }
        for &x in order.iter().rev() {
            if !hierarchy.children[x].is_empty() {
                weight[x] = hierarchy.children[x].iter().map(|&c| weight[c]).sum();
            }
        }
    }
    weight
}

// ---------------------------------------------------------------------------
// Ordering
// ---------------------------------------------------------------------------

fn weight_order(a: NodeId, b: NodeId, weight: &[f64], policy: TreeMapOrder) -> CmpOrdering {
    let by_weight = match policy {
        TreeMapOrder::DescendingByWeight => weight[b].partial_cmp(&weight[a]),
        TreeMapOrder::AscendingByWeight => weight[a].partial_cmp(&weight[b]),
    }
    .unwrap_or(CmpOrdering::Equal);
    by_weight.then(a.cmp(&b))
}

fn sort_sibling_group(
    kids: &[NodeId],
    hierarchy: &Hierarchy,
    weight: &[f64],
    options: &TreeMapOptions,
) -> Vec<NodeId> {
    let mut out = kids.to_vec();
    match options.leaf_order {
        TreeMapLeafOrder::Trailing => out.sort_by(|&a, &b| {
            let a_leaf = hierarchy.children[a].is_empty();
            let b_leaf = hierarchy.children[b].is_empty();
            a_leaf
                .cmp(&b_leaf)
                .then(weight_order(a, b, weight, options.order_policy))
        }),
        TreeMapLeafOrder::Leading => out.sort_by(|&a, &b| {
            let a_leaf = hierarchy.children[a].is_empty();
            let b_leaf = hierarchy.children[b].is_empty();
            b_leaf
                .cmp(&a_leaf)
                .then(weight_order(a, b, weight, options.order_policy))
        }),
        TreeMapLeafOrder::Mixed => {
            out.sort_by(|&a, &b| weight_order(a, b, weight, options.order_policy))
        }
    }
    out
}

fn order_children(
    hierarchy: &Hierarchy,
    weight: &[f64],
    options: &TreeMapOptions,
) -> (Vec<Vec<NodeId>>, Vec<NodeId>) {
    let mut ordered = vec![Vec::new(); hierarchy.children.len()];
    for (p, kids) in hierarchy.children.iter().enumerate() {
        if !kids.is_empty() {
            ordered[p] = sort_sibling_group(kids, hierarchy, weight, options);
        }
    }
    let top = sort_sibling_group(&hierarchy.top, hierarchy, weight, options);
    (ordered, top)
}

// ---------------------------------------------------------------------------
// Tiling
// ---------------------------------------------------------------------------

struct Tiling {
    rects: Vec<Rect>,
    squeezed: bool,
}

fn aspect_deviation(width: f64, height: f64, target: f64) -> f64 {
    if width <= 1e-12 || height <= 1e-12 {
        return f64::INFINITY;
    }
    let ratio = width / height;
    (ratio / target).max(target / ratio)
}

/// Geometry of one candidate squarify row.  Returns the cell sizes in
/// (width, height) form and the row thickness.  Gutter-aware: lengths are
/// taken from the side minus the gaps, and the thickness is derived so that
/// the item area ratio between this row and the rest tracks the weight ratio.
fn squarify_row_cells(
    w: f64,
    h: f64,
    row_along_width: bool,
    row: &[f64],
    remaining_total: f64,
    gap: f64,
    is_last: bool,
) -> (Vec<(f64, f64)>, f64) {
    let (s, l) = if row_along_width { (w, h) } else { (h, w) };
    let k = row.len();
    let sum: f64 = row.iter().sum();
    let avail = (s - (k as f64 - 1.0) * gap).max(0.0);
    let t = if is_last {
        l.max(0.0)
    } else if l <= gap {
        l.max(0.0) * (sum / remaining_total.max(1e-300)).clamp(0.0, 1.0)
    } else {
        let rest = (remaining_total - sum).max(0.0);
        let denom = avail * rest + s * sum;
        if denom <= 1e-18 {
            l.max(0.0) * (sum / remaining_total.max(1e-300)).clamp(0.0, 1.0)
        } else {
            (s * sum * (l - gap) / denom).clamp(0.0, l - gap)
        }
    };
    let cells = row
        .iter()
        .map(|&wi| {
            let len = if sum > 0.0 { avail * wi / sum } else { 0.0 };
            if row_along_width {
                (len, t)
            } else {
                (t, len)
            }
        })
        .collect();
    (cells, t)
}

fn squarify_rects(rect: Rect, weights: &[f64], aspect: f64, gap: f64) -> Tiling {
    let k = weights.len();
    if k == 0 {
        return Tiling {
            rects: Vec::new(),
            squeezed: false,
        };
    }
    let w0 = rect.width.max(0.0);
    let h0 = rect.height.max(0.0);
    if w0 <= 1e-9 || h0 <= 1e-9 {
        return Tiling {
            rects: vec![Rect::new(rect.x, rect.y, 0.0, 0.0); k],
            squeezed: true,
        };
    }
    let total: f64 = weights.iter().sum();
    if !total.is_finite() || total <= 0.0 {
        return Tiling {
            rects: vec![Rect::new(rect.x, rect.y, 0.0, 0.0); k],
            squeezed: true,
        };
    }
    let aspect = if aspect.is_finite() && aspect > 0.0 {
        aspect
    } else {
        1.0
    };
    let mut out = vec![Rect::new(rect.x, rect.y, 0.0, 0.0); k];
    let mut idx = 0usize;
    let mut x = rect.x;
    let mut y = rect.y;
    let mut w = w0;
    let mut h = h0;
    let mut squeezed = false;

    while idx < k {
        if w <= 1e-9 || h <= 1e-9 {
            squeezed = true;
            break;
        }
        let left = k - idx;
        let rtotal: f64 = weights[idx..].iter().sum();
        // Row along the dimension that is shorter after the aspect-preserving
        // coordinate transform: row_along_width iff w/sqrt(aspect) <= h*sqrt(aspect).
        let row_along_width = w <= h * aspect;
        let s = if row_along_width { w } else { h };

        let mut best_take = 1usize;
        let mut best_score = f64::INFINITY;
        let mut best_geom: Option<(Vec<(f64, f64)>, f64)> = None;
        for take in 1..=left {
            if take > 1 {
                let avail = s - (take as f64 - 1.0) * gap;
                if avail <= s * 0.02 {
                    break;
                }
            }
            let is_last = take == left;
            let (cells, t) = squarify_row_cells(
                w,
                h,
                row_along_width,
                &weights[idx..idx + take],
                rtotal,
                gap,
                is_last,
            );
            let score = cells
                .iter()
                .map(|&(cw, ch)| aspect_deviation(cw, ch, aspect))
                .fold(0.0f64, f64::max);
            if take == 1 {
                best_take = 1;
                best_score = score;
                best_geom = Some((cells, t));
                continue;
            }
            // Classic squarify: keep adding to the row while the worst aspect
            // deviation improves; when adding the next item makes the row worse
            // (or merely equal), stop.  The remaining items start a new row
            // (which, if it is the tail of the list, becomes the last row).
            if score < best_score - 1e-12 {
                best_take = take;
                best_score = score;
                best_geom = Some((cells, t));
            } else {
                break;
            }
        }
        let (cells, t) = best_geom.unwrap_or_else(|| {
            squarify_row_cells(
                w,
                h,
                row_along_width,
                &weights[idx..idx + 1],
                rtotal,
                gap,
                left == 1,
            )
        });
        if t <= 1e-12 || cells.iter().any(|&(cw, ch)| cw <= 1e-12 || ch <= 1e-12) {
            squeezed = true;
        }
        // Place the row.
        if row_along_width {
            let mut cx = x;
            for (j, &(cw, ch)) in cells.iter().enumerate() {
                out[idx + j] = Rect::new(cx, y, cw.max(0.0), ch.max(0.0));
                cx += cw + gap;
            }
            let advance = (t + gap).min(h);
            y += advance;
            h -= advance;
        } else {
            let mut cy = y;
            for (j, &(cw, ch)) in cells.iter().enumerate() {
                out[idx + j] = Rect::new(x, cy, cw.max(0.0), ch.max(0.0));
                cy += ch + gap;
            }
            let advance = (t + gap).min(w);
            x += advance;
            w -= advance;
        }
        idx += best_take;
    }
    if idx < k {
        squeezed = true;
        for r in out.iter_mut().skip(idx) {
            *r = Rect::new(rect.x, rect.y, 0.0, 0.0);
        }
    }
    Tiling {
        rects: out,
        squeezed,
    }
}

fn slice_dice_rects(rect: Rect, weights: &[f64], gap: f64, slice: bool) -> Tiling {
    let k = weights.len();
    if k == 0 {
        return Tiling {
            rects: Vec::new(),
            squeezed: false,
        };
    }
    let total: f64 = weights.iter().sum();
    if !total.is_finite() || total <= 0.0 {
        return Tiling {
            rects: vec![Rect::new(rect.x, rect.y, 0.0, 0.0); k],
            squeezed: true,
        };
    }
    let mut out = vec![Rect::new(rect.x, rect.y, 0.0, 0.0); k];
    let mut squeezed = false;
    if slice {
        let content = rect.height - (k as f64 - 1.0) * gap;
        if content <= 1e-9 || rect.width <= 1e-9 {
            squeezed = true;
        }
        let content = content.max(0.0);
        let mut y = rect.y;
        for (i, &w) in weights.iter().enumerate() {
            let h = content * w / total;
            out[i] = Rect::new(rect.x, y, rect.width.max(0.0), h.max(0.0));
            y += h + gap;
        }
    } else {
        let content = rect.width - (k as f64 - 1.0) * gap;
        if content <= 1e-9 || rect.height <= 1e-9 {
            squeezed = true;
        }
        let content = content.max(0.0);
        let mut x = rect.x;
        for (i, &w) in weights.iter().enumerate() {
            let ww = content * w / total;
            out[i] = Rect::new(x, rect.y, ww.max(0.0), rect.height.max(0.0));
            x += ww + gap;
        }
    }
    Tiling {
        rects: out,
        squeezed,
    }
}

// ---------------------------------------------------------------------------
// Placement and feasibility
// ---------------------------------------------------------------------------

fn tile_children(
    usable: Rect,
    kids: &[NodeId],
    weight: &[f64],
    options: &TreeMapOptions,
    slice: bool,
) -> Tiling {
    if kids.is_empty() {
        return Tiling {
            rects: Vec::new(),
            squeezed: false,
        };
    }
    let gap = options.spacing.max(0.0);
    let weights: Vec<f64> = kids.iter().map(|&k| weight[k]).collect();
    let mut result = match options.tiling {
        TreeMapTiling::Squarified => squarify_rects(usable, &weights, options.aspect_ratio, gap),
        TreeMapTiling::SliceAndDice => slice_dice_rects(usable, &weights, gap, slice),
    };
    if usable.width <= 1e-9 || usable.height <= 1e-9 {
        result.squeezed = true;
    }
    result
}

/// Run the full tiling for the given outer rectangle.  Returns the rectangle
/// of every node and whether any tiling step had to squeeze children.
fn place_all(
    graph: &Graph,
    hierarchy: &Hierarchy,
    ordered_children: &[Vec<NodeId>],
    ordered_top: &[NodeId],
    weight: &[f64],
    options: &TreeMapOptions,
    outer: Rect,
) -> (Vec<Rect>, bool) {
    let n = graph.nodes.len();
    let mut rects = vec![Rect::new(0.0, 0.0, 0.0, 0.0); n];
    let gap = options.spacing.max(0.0);

    let top_tiling = tile_children(outer, ordered_top, weight, options, true);
    let mut squeezed = top_tiling.squeezed;
    let mut stack: Vec<(NodeId, Rect, usize)> = Vec::new();
    for (&node, &rect) in ordered_top.iter().zip(top_tiling.rects.iter()).rev() {
        stack.push((node, rect, 0usize));
    }
    while let Some((node, rect, depth)) = stack.pop() {
        rects[node] = rect;
        let kids = &ordered_children[node];
        if kids.is_empty() {
            continue;
        }
        let mut inner = rect;
        if hierarchy.from_groups && options.obey_insets && graph.nodes[node].group {
            inner = rect.shrink_by(graph.nodes[node].group_insets);
        }
        let usable = if gap > 0.0 {
            inner.shrink_by(Insets::uniform(gap * 0.5))
        } else {
            inner
        };
        let slice = depth % 2 == 0;
        let tiling = tile_children(usable, kids, weight, options, slice);
        squeezed |= tiling.squeezed;
        for (&child, &crect) in kids.iter().zip(tiling.rects.iter()).rev() {
            stack.push((child, crect, depth + 1));
        }
    }
    (rects, squeezed)
}

/// Check the placement against all hard constraints.  Returns `None` when the
/// placement is acceptable, otherwise a factor by which the outer rectangle
/// should be enlarged before retrying.
fn feasibility(
    graph: &Graph,
    hierarchy: &Hierarchy,
    rects: &[Rect],
    options: &TreeMapOptions,
    squeezed: bool,
) -> Option<f64> {
    let gap = options.spacing.max(0.0);
    let min_w = options.minimum_node_width.max(0.0);
    let min_h = options.minimum_node_height.max(0.0);
    let eps = 1e-6;
    let mut need: f64 = if squeezed { 1.5 } else { 1.0 };

    for r in rects.iter() {
        if !r.is_finite() || r.width <= 1e-9 || r.height <= 1e-9 {
            need = need.max(4.0);
            continue;
        }
        if min_w > 0.0 && r.width + eps < min_w {
            need = need.max(min_w / r.width.max(1e-12));
        }
        if min_h > 0.0 && r.height + eps < min_h {
            need = need.max(min_h / r.height.max(1e-12));
        }
    }

    let all_groups: Vec<(NodeId, Vec<NodeId>)> = hierarchy
        .children
        .iter()
        .enumerate()
        .filter(|(_, c)| !c.is_empty())
        .map(|(i, c)| (i, c.clone()))
        .collect();
    // Top-level siblings.
    if hierarchy.top.len() > 1 && sibling_constraints(&hierarchy.top, rects, gap).is_err() {
        need = need.max(1.5);
    }
    for (parent, kids) in &all_groups {
        let pr = rects[*parent];
        let mut inside = pr;
        if hierarchy.from_groups && options.obey_insets && graph.nodes[*parent].group {
            inside = pr.shrink_by(graph.nodes[*parent].group_insets);
        }
        // Boundary margin for children of a real container.
        let usable = if gap > 0.0 {
            inside.shrink_by(Insets::uniform(gap * 0.5))
        } else {
            inside
        };
        if usable.width <= 1e-9 || usable.height <= 1e-9 {
            need = need.max(1.5);
        }
        for &c in kids {
            if !inside.contains_rect_with_tolerance(&rects[c], 1e-5) {
                need = need.max(1.5);
            }
        }
        if sibling_constraints(kids, rects, gap).is_err() {
            need = need.max(1.5);
        }
    }
    if need > 1.0 + 1e-9 {
        Some(need.max(1.05))
    } else {
        None
    }
}

/// Check that all sibling rectangles are separated by at least `gap` along
/// one axis.  Returns Err(()) when a pair violates the spacing.
fn sibling_constraints(kids: &[NodeId], rects: &[Rect], gap: f64) -> Result<(), ()> {
    for i in 0..kids.len() {
        for j in (i + 1)..kids.len() {
            let a = &rects[kids[i]];
            let b = &rects[kids[j]];
            let dx = (a.left() - b.right()).max(b.left() - a.right());
            let dy = (a.top() - b.bottom()).max(b.top() - a.bottom());
            if dx.max(dy) < gap - 1e-6 {
                return Err(());
            }
        }
    }
    Ok(())
}

fn preferred(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        fallback
    }
}

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/// Apply the Tree Map layout to `graph`.
///
/// Changes every node's size and position; clears all edge routes (the tree
/// map does not route edges).  Fails with [`LayoutError::InvalidInput`] when
/// no hierarchy can be derived from the graph.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let hierarchy = build_hierarchy(graph)?;
    let tm = &options.tree_map;
    if hierarchy.from_edges {
        // Materialise the edge-derived tree as parent links so that the
        // nested rectangles are recognised as containment (not overlap) by
        // downstream validation and rendering.  Any previous grouping is
        // replaced because grouping is ignored for edge-derived hierarchies.
        for node in &mut graph.nodes {
            node.parent = None;
        }
        for (parent, kids) in hierarchy.children.iter().enumerate() {
            for &c in kids {
                graph.nodes[c].parent = Some(parent);
            }
        }
    }
    let weight = compute_weights(graph, &hierarchy, tm);
    let (ordered_children, ordered_top) = order_children(&hierarchy, &weight, tm);

    let mut w = preferred(tm.preferred_width, 600.0);
    let mut h = preferred(tm.preferred_height, 600.0);

    let mut chosen: Option<Vec<Rect>> = None;
    for _attempt in 0..40 {
        let outer = Rect::new(0.0, 0.0, w, h);
        let (rects, squeezed) = place_all(
            graph,
            &hierarchy,
            &ordered_children,
            &ordered_top,
            &weight,
            tm,
            outer,
        );
        match feasibility(graph, &hierarchy, &rects, tm, squeezed) {
            None => {
                chosen = Some(rects);
                break;
            }
            Some(factor) => {
                let factor = factor.clamp(1.05, 1.0e4);
                let nw = w * factor;
                let nh = h * factor;
                if !nw.is_finite() || !nh.is_finite() || nw > 1.0e12 || nh > 1.0e12 {
                    // Stop before overflowing; use the last placement (the only
                    // way to hit this is a pathological min-size/weight input).
                    chosen = Some(rects);
                    break;
                }
                w = nw;
                h = nh;
            }
        }
    }
    let rects = match chosen {
        Some(r) => r,
        None => {
            let outer = Rect::new(0.0, 0.0, w, h);
            let (rects, _) = place_all(
                graph,
                &hierarchy,
                &ordered_children,
                &ordered_top,
                &weight,
                tm,
                outer,
            );
            rects
        }
    };

    for (i, rect) in rects.iter().enumerate() {
        let width = if rect.width.is_finite() && rect.width > 1e-9 {
            rect.width
        } else {
            1e-6
        };
        let height = if rect.height.is_finite() && rect.height > 1e-9 {
            rect.height
        } else {
            1e-6
        };
        let center = if rect.is_finite() {
            rect.center()
        } else {
            Point::ZERO
        };
        graph.nodes[i].center = center;
        graph.nodes[i].width = width;
        graph.nodes[i].height = height;
    }

    // The tree map does not route edges: drop stale routes and label positions.
    for edge in &mut graph.edges {
        edge.route.clear();
        for label in &mut edge.labels {
            label.position = None;
        }
    }
    Ok(())
}
