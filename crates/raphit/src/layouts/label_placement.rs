//! Automatic label placement.
//!
//! The layouter moves **labels only**: node centers sizes and edge routes are
//! treated as immutable obstacles.  A node label is positioned by its
//! relative offset (`NodeLabel::{dx,dy}` from the node center), an edge label
//! by its absolute center (`EdgeLabel::position`).
//!
//! External node labels are placed in rings around their node; edge labels are
//! sampled along the edge route (arc-length parameter) and on both sides,
//! according to [`EdgeLabelModel`].  A cost function prefers the current /
//! preferred position and penalises overlap with other labels, nodes and edge
//! segments.  With `use_optimization` enabled, a deterministic coordinate-
//! descent pass re-evaluates every label against all currently placed labels.
//!
//! Node labels that are fully inside their node — or exactly centered on it
//! (`dx == dy == 0`, the common internal title case even when the text
//! overflows the node) — are treated as *internal* labels and are left where
//! they are; Raphit only places non-internal node labels.  Set a non-zero
//! offset to opt into automatic placement.  The model has no
//! rotation attribute, so `auto_rotate` is accepted but has no visual effect;
//! all label candidates are axis-aligned.

use crate::errors::LayoutResult;
use crate::geometry::{segment_intersects_rect_interior, Point, Rect};
use crate::graph::{point_at_fraction, EdgeLabel, Graph, NodeLabel};
use crate::options::{EdgeLabelModel, LabelOptimizationStrategy, LabelOptions, LayoutOptions};
use std::collections::BTreeSet;

#[derive(Clone, Debug)]
enum LabelRef {
    Node { node: usize, label: usize },
    Edge { edge: usize, label: usize },
}

#[derive(Clone, Debug)]
enum Assignment {
    NodeOffset(f64, f64),
    EdgePosition(Point),
}

#[derive(Clone, Debug)]
struct Candidate {
    rect: Rect,
    assignment: Assignment,
    preference: f64,
}

#[derive(Clone, Debug)]
struct WorkItem {
    label: LabelRef,
    candidates: Vec<Candidate>,
    chosen: Option<Candidate>,
}

fn is_node_label_internal(node: &crate::graph::Node, label: &NodeLabel) -> bool {
    if label.dx.abs() < 1e-6 && label.dy.abs() < 1e-6 {
        return true;
    }
    node.rect()
        .contains_rect_with_tolerance(&label.rect(node.center), 0.5)
}

fn selected_node_set(graph: &Graph, options: &LayoutOptions) -> BTreeSet<usize> {
    let mut set: BTreeSet<usize> = options.selected_nodes.iter().copied().collect();
    // Selecting a group selects its descendants as well.
    let mut extra = Vec::new();
    for &g in &options.selected_nodes {
        if g < graph.nodes.len() {
            extra.extend(graph.descendants(g));
        }
    }
    set.extend(extra);
    set
}

/// Perpendicular unit vector of the route at normalized arc fraction `f`.
fn route_frame(route: &[Point], f: f64) -> (Point, Point) {
    let t = f.clamp(0.0, 1.0);
    let d = 0.005_f64;
    let a = point_at_fraction(route, (t - d).clamp(0.0, 1.0));
    let b = point_at_fraction(route, (t + d).clamp(0.0, 1.0));
    let mut dir = b - a;
    if dir.length_squared() < 1e-12 {
        // Fall back to the containing segment.
        if let Some(w) = route.windows(2).find(|w| w[0].distance(w[1]) > 1e-9) {
            dir = w[1] - w[0];
        }
    }
    let n = dir.normalized().perp();
    (point_at_fraction(route, t), n)
}

fn node_label_candidates(node: &crate::graph::Node, label: &NodeLabel) -> Vec<Candidate> {
    let w = label.width.max(1.0);
    let h = label.height.max(1.0);
    let nw = node.width;
    let nh = node.height;
    let gap = 5.0;
    let mut out = Vec::new();
    let mut push = |dx: f64, dy: f64, pref: f64| {
        let rect = Rect::from_center(node.center + Point::new(dx, dy), w, h);
        out.push(Candidate {
            rect,
            assignment: Assignment::NodeOffset(dx, dy),
            preference: pref,
        });
    };

    // Current position first when it is already an external label.
    if !is_node_label_internal(node, label) {
        push(label.dx, label.dy, 0.0);
    }

    // Eight directions, several rings, plus a few along-side positions for
    // cardinal directions.  The small preference term keeps labels close to
    // their node and roughly in the direction of their previous offset.
    let dirs: [(i32, i32); 8] = [
        (1, 0),
        (1, -1),
        (0, -1),
        (-1, -1),
        (-1, 0),
        (-1, 1),
        (0, 1),
        (1, 1),
    ];
    let rings = [
        gap,
        gap + 10.0,
        gap + 24.0,
        gap + 42.0,
        gap + 66.0,
        gap + 96.0,
    ];
    for &ring in &rings {
        for &(ux, uy) in &dirs {
            if ux != 0 && uy != 0 {
                let dx = ux as f64 * (nw * 0.5 + ring + w * 0.5);
                let dy = uy as f64 * (nh * 0.5 + ring + h * 0.5);
                push(dx, dy, ring * 0.8 + 2.0);
            } else if ux != 0 {
                // Right/left side: centre and shifted variants along the side.
                for &along in &[0.0, -0.28, 0.28] {
                    let dx = ux as f64 * (nw * 0.5 + ring + w * 0.5);
                    let dy = along * nh;
                    push(dx, dy, ring * 0.8 + 2.0 + along.abs() * 6.0);
                }
            } else {
                for &along in &[0.0, -0.28, 0.28] {
                    let dx = along * nw;
                    let dy = uy as f64 * (nh * 0.5 + ring + h * 0.5);
                    push(dx, dy, ring * 0.8 + 2.0 + along.abs() * 6.0);
                }
            }
        }
    }
    out
}

fn edge_label_fractions(model: EdgeLabelModel, preferred: f64) -> Vec<f64> {
    let mut f: Vec<f64> = match model {
        EdgeLabelModel::AsIs => vec![],
        EdgeLabelModel::Centered => vec![0.5, 0.45, 0.55],
        EdgeLabelModel::CenterSlider => vec![0.5, 0.4, 0.6, 0.3, 0.7, 0.2, 0.8, 0.1, 0.9],
        EdgeLabelModel::SideSlider | EdgeLabelModel::Free | EdgeLabelModel::Best => {
            (1..=9).map(|i| i as f64 / 10.0).collect()
        }
        EdgeLabelModel::ThreePos => vec![0.5, 0.25, 0.75],
        EdgeLabelModel::TwoPos => vec![0.25, 0.75],
    };
    if !matches!(
        model,
        EdgeLabelModel::AsIs | EdgeLabelModel::TwoPos | EdgeLabelModel::ThreePos
    ) {
        f.insert(0, preferred.clamp(0.05, 0.95));
    }
    let mut seen = BTreeSet::new();
    f.retain(|x| seen.insert((x * 1_000_000.0).round() as i64));
    f
}

fn edge_label_candidates(
    edge_index: usize,
    label: &EdgeLabel,
    route: &[Point],
    model: EdgeLabelModel,
) -> Vec<Candidate> {
    let w = label.width.max(1.0);
    let h = label.height.max(1.0);
    let mut out = Vec::new();
    if route.len() < 2 || model == EdgeLabelModel::AsIs {
        return out;
    }
    let mut push = |pos: Point, pref: f64| {
        let rect = Rect::from_center(pos, w, h);
        out.push(Candidate {
            rect,
            assignment: Assignment::EdgePosition(pos),
            preference: pref,
        });
    };
    // The supplied current position is always a candidate.
    if let Some(pos) = label.position {
        push(pos, 0.0);
    }
    let side = h * 0.5 + 3.0;
    let offsets: Vec<f64> = match model {
        EdgeLabelModel::Free | EdgeLabelModel::Best => {
            vec![
                0.0,
                side,
                -side,
                side + 9.0,
                -(side + 9.0),
                side + 22.0,
                -(side + 22.0),
                side + 38.0,
                -(side + 38.0),
            ]
        }
        EdgeLabelModel::Centered => vec![0.0, side, -side],
        EdgeLabelModel::CenterSlider => vec![0.0, side, -side, side + 10.0, -(side + 10.0)],
        EdgeLabelModel::SideSlider => vec![
            side,
            -side,
            side + 9.0,
            -(side + 9.0),
            side + 22.0,
            -(side + 22.0),
        ],
        EdgeLabelModel::ThreePos | EdgeLabelModel::TwoPos => vec![0.0, side, -side],
        EdgeLabelModel::AsIs => vec![],
    };
    let fractions = edge_label_fractions(model, label.preferred_ratio);
    for frac in fractions {
        let (p, normal) = route_frame(route, frac);
        for &off in &offsets {
            let pos = p + normal * off;
            let pref = (frac - label.preferred_ratio).abs() * 14.0
                + off.abs() * 0.05
                + if off == 0.0 { 0.0 } else { 1.5 };
            push(pos, pref);
        }
    }
    let _ = edge_index;
    out
}

#[derive(Clone, Copy, Debug)]
struct CostWeights {
    node: f64,
    edge: f64,
    label: f64,
}

fn weights_for(strategy: LabelOptimizationStrategy) -> CostWeights {
    match strategy {
        LabelOptimizationStrategy::None => CostWeights {
            node: 1.0,
            edge: 1.0,
            label: 1.0,
        },
        LabelOptimizationStrategy::Balanced => CostWeights {
            node: 1.0,
            edge: 1.0,
            label: 1.0,
        },
        LabelOptimizationStrategy::EdgeOverlap => CostWeights {
            node: 1.0,
            edge: 2.8,
            label: 1.0,
        },
        LabelOptimizationStrategy::NodeOverlap => CostWeights {
            node: 2.8,
            edge: 1.0,
            label: 1.0,
        },
        LabelOptimizationStrategy::LabelOverlap => CostWeights {
            node: 1.0,
            edge: 1.0,
            label: 2.8,
        },
    }
}

struct CostContext<'a> {
    options: &'a LabelOptions,
    weights: CostWeights,
    node_rects: Vec<Rect>,
    routes: Vec<Vec<Point>>,
}

impl<'a> CostContext<'a> {
    fn new(graph: &'a Graph, options: &'a LabelOptions) -> Self {
        let node_rects: Vec<Rect> = graph.nodes.iter().map(|n| n.rect()).collect();
        let routes: Vec<Vec<Point>> = graph
            .edges
            .iter()
            .map(|e| e.effective_straight_route(graph))
            .collect();
        Self {
            options,
            weights: weights_for(options.optimization_strategy),
            node_rects,
            routes,
        }
    }

    fn cost(&self, cand: &Candidate, item: &WorkItem, other_labels: &[Rect]) -> f64 {
        let mut cost = cand.preference;
        let r = &cand.rect;

        // Label-label overlaps are always undesirable; the strategy controls
        // how strongly they are weighted relative to the other categories.
        for o in other_labels {
            let area = r.overlap_area(o);
            if area > 0.01 {
                cost += (4000.0 + area) * self.weights.label;
            }
        }

        // Nodes.  Node labels may technically overlap their owner if no other
        // space exists, but they are still penalised (less than unrelated
        // nodes).  Edge labels avoid all nodes.
        let allow_node = self.options.allow_node_overlaps;
        for (ni, nr) in self.node_rects.iter().enumerate() {
            let area = r.overlap_area(nr);
            if area > 0.01 {
                let mut mult = self.weights.node;
                if let LabelRef::Node { node, .. } = item.label {
                    if node == ni {
                        mult *= 0.35;
                    }
                }
                cost += if allow_node {
                    (8.0 + area * 0.02) * mult
                } else {
                    (3000.0 + area * 0.4) * mult
                };
            }
        }

        // Edges: an edge label is allowed to sit on its own edge; all other
        // edges are obstacles (weighted depending on allow_edge_overlaps).
        let allow_edge = self.options.allow_edge_overlaps;
        let own_edge = if let LabelRef::Edge { edge, .. } = item.label {
            Some(edge)
        } else {
            None
        };
        for (ei, route) in self.routes.iter().enumerate() {
            if Some(ei) == own_edge || route.len() < 2 {
                continue;
            }
            let mut hit = false;
            for w in route.windows(2) {
                if segment_intersects_rect_interior(w[0], w[1], r, 0.0) {
                    hit = true;
                    break;
                }
            }
            if hit {
                cost += if allow_edge {
                    6.0 * self.weights.edge
                } else {
                    700.0 * self.weights.edge
                };
            }
        }
        // Edge labels should additionally not lie on the endpoint node; that
        // is already covered by the node term above.
        cost
    }
}

/// Place all eligible labels of `graph`.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let lo = &options.label;
    if !lo.place_node_labels && !lo.place_edge_labels {
        return Ok(());
    }
    if graph.nodes.iter().all(|n| n.labels.is_empty())
        && graph.edges.iter().all(|e| e.labels.is_empty())
    {
        return Ok(());
    }

    let selected_nodes = selected_node_set(graph, options);
    let selected_edges: BTreeSet<usize> = options.selected_edges.iter().copied().collect();
    let ctx = CostContext::new(graph, lo);

    let mut items: Vec<WorkItem> = Vec::new();
    let mut fixed_labels: Vec<Rect> = Vec::new();

    // Collect node labels.
    for (ni, node) in graph.nodes.iter().enumerate() {
        let selected = selected_nodes.contains(&ni);
        for (li, label) in node.labels.iter().enumerate() {
            let eligible = lo.place_node_labels
                && (!lo.selected_only || selected)
                && !is_node_label_internal(node, label);
            if eligible {
                items.push(WorkItem {
                    label: LabelRef::Node {
                        node: ni,
                        label: li,
                    },
                    candidates: node_label_candidates(node, label),
                    chosen: None,
                });
            } else {
                fixed_labels.push(label.rect(node.center));
            }
        }
    }

    // Collect edge labels.
    for (ei, edge) in graph.edges.iter().enumerate() {
        let route = edge.effective_straight_route(graph);
        let selected = selected_edges.contains(&ei);
        for (li, label) in edge.labels.iter().enumerate() {
            let model = if lo.edge_label_model == EdgeLabelModel::AsIs {
                EdgeLabelModel::AsIs
            } else {
                lo.edge_label_model
            };
            let eligible = lo.place_edge_labels
                && (!lo.selected_only || selected)
                && model != EdgeLabelModel::AsIs;
            if eligible {
                let candidates = edge_label_candidates(ei, label, &route, model);
                if !candidates.is_empty() {
                    items.push(WorkItem {
                        label: LabelRef::Edge {
                            edge: ei,
                            label: li,
                        },
                        candidates,
                        chosen: None,
                    });
                    continue;
                }
            }
            fixed_labels.push(label.rect(&route));
        }
    }

    if items.is_empty() {
        return Ok(());
    }

    // Larger labels are more constrained; place them first.  Ties by original
    // label order keep the result deterministic.
    let mut order: Vec<usize> = (0..items.len()).collect();
    order.sort_by(|&a, &b| {
        let aa = items[a]
            .candidates
            .first()
            .map(|c| c.rect.area())
            .unwrap_or(0.0);
        let bb = items[b]
            .candidates
            .first()
            .map(|c| c.rect.area())
            .unwrap_or(0.0);
        bb.partial_cmp(&aa)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.cmp(&b))
    });

    // Greedy initial placement.
    for &idx in &order {
        let mut placed: Vec<Rect> = fixed_labels.clone();
        for j in 0..items.len() {
            if j != idx {
                if let Some(c) = &items[j].chosen {
                    placed.push(c.rect);
                }
            }
        }
        let mut best: Option<(f64, Candidate)> = None;
        for cand in &items[idx].candidates {
            let c = ctx.cost(cand, &items[idx], &placed);
            if best.as_ref().is_none_or(|(bc, _)| c + 1e-9 < *bc) {
                best = Some((c, cand.clone()));
            }
        }
        if let Some((_, cand)) = best {
            items[idx].chosen = Some(cand);
        }
    }

    // Optional coordinate-descent refinement over all placed labels.
    if lo.use_optimization || lo.use_postprocessing {
        let passes = if lo.use_optimization { 4 } else { 2 };
        for _ in 0..passes {
            let mut changed = false;
            for &idx in &order {
                let mut others: Vec<Rect> = fixed_labels.clone();
                for j in 0..items.len() {
                    if j != idx {
                        if let Some(c) = &items[j].chosen {
                            others.push(c.rect);
                        }
                    }
                }
                let old_cost = items[idx]
                    .chosen
                    .as_ref()
                    .map(|c| ctx.cost(c, &items[idx], &others));
                let mut best: Option<(f64, Candidate)> = None;
                for cand in &items[idx].candidates {
                    let c = ctx.cost(cand, &items[idx], &others);
                    if best.as_ref().is_none_or(|(bc, _)| c + 1e-9 < *bc) {
                        best = Some((c, cand.clone()));
                    }
                }
                if let Some((bc, cand)) = best {
                    let old = old_cost.unwrap_or(f64::INFINITY);
                    if bc + 0.5 < old {
                        items[idx].chosen = Some(cand);
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
    }

    // Commit placements.
    for item in &items {
        let Some(cand) = &item.chosen else { continue };
        match (&item.label, &cand.assignment) {
            (LabelRef::Node { node, label }, Assignment::NodeOffset(dx, dy)) => {
                graph.nodes[*node].labels[*label].dx = *dx;
                graph.nodes[*node].labels[*label].dy = *dy;
            }
            (LabelRef::Edge { edge, label }, Assignment::EdgePosition(pos)) => {
                graph.edges[*edge].labels[*label].position = Some(*pos);
            }
            _ => {}
        }
    }
    Ok(())
}

// Silence unused warnings for helper types that document the model.
#[allow(dead_code)]
fn _doc(_: &Assignment, _: &WorkItem) {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{Edge, Node};
    use crate::options::LayoutOptions;

    #[test]
    fn edge_label_fractions_are_model_specific() {
        assert_eq!(
            edge_label_fractions(EdgeLabelModel::Centered, 0.5),
            vec![0.5, 0.45, 0.55]
        );
        assert_eq!(
            edge_label_fractions(EdgeLabelModel::TwoPos, 0.5),
            vec![0.25, 0.75]
        );
        assert!(edge_label_fractions(EdgeLabelModel::AsIs, 0.5).is_empty());
        assert!(edge_label_fractions(EdgeLabelModel::Free, 0.4).contains(&0.4));
    }

    #[test]
    fn internal_node_labels_are_left_alone() {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0).with_label("inside"));
        let b = g.add_node(Node::at("b", 200.0, 0.0).with_label("inside b"));
        g.add_edge(a, b);
        let before = g.clone();
        layout(&mut g, &LayoutOptions::default()).unwrap();
        assert_eq!(g.nodes[a].labels[0], before.nodes[a].labels[0]);
        assert_eq!(g.nodes[b].labels[0], before.nodes[b].labels[0]);
    }

    #[test]
    fn external_label_moves_off_its_neighbour() {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 150.0, 0.0));
        g.nodes[a]
            .labels
            .push(NodeLabel::new("big label", 280.0, 20.0).with_offset(0.0, 25.0));
        g.add_edge(a, b);
        layout(&mut g, &LayoutOptions::default()).unwrap();
        let lr = g.nodes[a].labels[0].rect(g.nodes[a].center);
        assert!(
            !lr.overlaps(&g.nodes[b].rect()),
            "label should avoid neighbour node"
        );
    }

    #[test]
    fn edge_labels_get_positions_on_route() {
        let mut g = Graph::new();
        let a = g.add_node(Node::at("a", 0.0, 0.0));
        let b = g.add_node(Node::at("b", 300.0, 0.0));
        g.add_edge_with(Edge::new(a, b).with_label("payload"));
        layout(&mut g, &LayoutOptions::default()).unwrap();
        assert!(g.edges[0].labels[0].position.is_some());
        let pos = g.edges[0].labels[0].position.unwrap();
        assert!((0.0..=300.0).contains(&pos.x));
    }
}
