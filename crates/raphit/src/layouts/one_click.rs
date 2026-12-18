//! Automatic Layout heuristic.
//!
//! `OneClick` is a dispatcher, not a single algorithm: the actual result
//! always comes from one of the other layout families.  This module provides a
//! deterministic, local heuristic over the other 31 entries:
//!
//! 1. Recognise specialised graph languages (flowchart, BPMN, SBGN, family
//!    tree, swimlane tables, tree maps) from node styles, colors and tables.
//! 2. Classify the remaining graph by topology: forest, DAG, ring-like cyclic,
//!    many disconnected components, dense force-directed, or sparse general.
//! 3. Run the selected layout (with the dispatcher's normal orientation and
//!    group handling), optionally refine labels and route remaining edges.
//!
//! The chosen family is returned by [`layout`] and exposed as
//! [`crate::LayoutReport::effective`].

use crate::errors::LayoutResult;
use crate::graph::Graph;
use crate::kind::LayoutKind;
use crate::options::LayoutOptions;
use std::collections::VecDeque;

fn has_style(graph: &Graph, needle: &str) -> bool {
    graph.nodes.iter().any(|n| {
        n.style
            .as_deref()
            .is_some_and(|s| s.to_ascii_lowercase().contains(needle))
    })
}

fn top_level_tables(graph: &Graph) -> usize {
    graph
        .tables
        .iter()
        .filter(|t| t.node < graph.nodes.len() && graph.nodes[t.node].parent.is_none())
        .count()
}

/// Detect the family-tree data convention: family nodes have the
/// configured family color and all edges go individual -> family -> individual
/// (never family-family or individual-individual).
fn looks_like_family_tree(graph: &Graph, options: &LayoutOptions) -> bool {
    let fc = crate::options::normalize_color(&options.family_tree.family_color);
    let mut is_family = vec![false; graph.nodes.len()];
    let mut families = 0usize;
    for (i, n) in graph.nodes.iter().enumerate() {
        if !n.group
            && n.color
                .as_deref()
                .map(|c| crate::options::normalize_color(c) == fc)
                .unwrap_or(false)
        {
            is_family[i] = true;
            families += 1;
        }
    }
    if families == 0 || families >= graph.nodes.len() {
        return false;
    }
    for e in &graph.edges {
        let sf = is_family.get(e.source).copied().unwrap_or(false);
        let tf = is_family.get(e.target).copied().unwrap_or(false);
        if sf == tf {
            // Family-family or individual-individual edges violate the
            // family-tree structure.
            return false;
        }
    }
    for (i, &fam) in is_family.iter().enumerate() {
        if !fam {
            continue;
        }
        let parents = graph.edges.iter().filter(|e| e.target == i).count();
        if parents == 0 || parents > 2 {
            return false;
        }
        let _ = i;
    }
    true
}

fn is_acyclic(graph: &Graph) -> bool {
    let n = graph.nodes.len();
    let mut indeg = vec![0usize; n];
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for e in &graph.edges {
        if e.source < n && e.target < n {
            adj[e.source].push(e.target);
            indeg[e.target] += 1;
        }
    }
    let mut q: VecDeque<usize> = (0..n).filter(|&i| indeg[i] == 0).collect();
    let mut seen = 0usize;
    while let Some(u) = q.pop_front() {
        seen += 1;
        for &v in &adj[u] {
            indeg[v] -= 1;
            if indeg[v] == 0 {
                q.push_back(v);
            }
        }
    }
    seen == n
}

fn leaf_component_count(graph: &Graph) -> usize {
    let leaves: Vec<usize> = (0..graph.nodes.len())
        .filter(|&i| graph.direct_children(i).is_empty() && !graph.nodes[i].group)
        .collect();
    graph.connected_components_in(&leaves).len()
}

fn degrees(graph: &Graph) -> Vec<usize> {
    let n = graph.nodes.len();
    let mut d = vec![0usize; n];
    for e in &graph.edges {
        if e.source < n && e.target < n && e.source != e.target {
            d[e.source] += 1;
            d[e.target] += 1;
        }
    }
    d
}

fn grouped_graph(graph: &Graph) -> bool {
    graph.has_groups() && graph.nodes.iter().any(|n| n.group || n.parent.is_some())
}

/// Pick the most suitable layout for `graph`.
pub fn choose_layout(graph: &Graph, options: &LayoutOptions) -> LayoutKind {
    use LayoutKind::*;
    let n = graph.nodes.len();
    let m = graph.edges.len();
    if n == 0 {
        return Hierarchical;
    }

    // 1. Explicit domain languages.
    if has_style(graph, "com.raphit.bpmn.") {
        return Bpmn;
    }
    if has_style(graph, "com.raphit.sbgn.") {
        return Sbgn;
    }
    if has_style(graph, "com.raphit.flowchart.") {
        return Flowchart;
    }
    if looks_like_family_tree(graph, options) {
        return FamilyTree;
    }
    if top_level_tables(graph) > 0 {
        return SwimlaneHierarchic;
    }

    // 2. Pure hierarchy / treemap data.
    if m == 0 {
        if grouped_graph(graph) {
            return TreeMap;
        }
        return CompactDisk;
    }
    if grouped_graph(graph) && !graph.edges.is_empty() {
        // A grouped directed acyclic graph is usually an organisation chart or
        // hierarchy diagram; undirected group graphs are ordinary networks.
        if is_acyclic(graph) {
            return Hierarchical;
        }
    }

    let deg = degrees(graph);
    let max_deg = deg.iter().copied().max().unwrap_or(0);
    let comps = leaf_component_count(graph).max(1);
    let cycle_rank = (m as isize - n as isize + comps as isize).max(0) as f64;
    let ratio = m as f64 / n as f64;
    let directed_count = graph.edges.iter().filter(|e| e.directed).count();
    let directed = directed_count * 5 >= m * 4;
    let acyclic = is_acyclic(graph);

    // 3. Trees and forests.
    if graph.is_forest() {
        if !directed && n >= 8 {
            return TreeBalloon;
        }
        return TreeDirected;
    }

    // 4. Many loosely connected components -> compact disk packing.
    if comps >= 3 && ratio <= 1.12 && n <= 250 {
        return CompactDisk;
    }

    // 5. Directed graphs.
    if directed {
        if acyclic {
            // A single-source, shallow, wide, sparse DAG is well represented
            // by concentric rings (the classic radial-tree shape).
            let sources = (0..n)
                .filter(|&i| !graph.edges.iter().any(|e| e.target == i && e.source != i))
                .count();
            if sources == 1 && comps == 1 && n >= 40 && ratio <= 1.12 && max_deg >= 8 {
                return Radial;
            }
            return Hierarchical;
        }
        // Cyclic directed graphs: ring-like sparse strongly connected graphs
        // are circular; dense/irregular cyclic graphs are organic.
        if comps == 1 && cycle_rank <= (n as f64 * 0.2).max(2.0) && max_deg <= 12 && n >= 6 {
            return Circular;
        }
        if comps >= 3 && ratio <= 1.3 {
            return CompactDisk;
        }
        if ratio >= 1.7 || max_deg > 14 {
            return Organic;
        }
        return Organic;
    }

    // 6. Undirected graphs.
    if comps == 1 && max_deg <= 2 && n >= 4 {
        return Circular;
    }
    if ratio <= 2.2 && n >= 12 {
        // Sparse general graphs without obvious ring/star structure benefit
        // from an orthogonal drawing; dense graphs from force-directed organic.
        if cycle_rank <= n as f64 * 0.2 && max_deg <= 8 {
            return OrthogonalClassic;
        }
        if cycle_rank > n as f64 * 0.25 {
            return Organic;
        }
        if max_deg <= 4 && !acyclic {
            return Organic;
        }
        return OrthogonalClassic;
    }
    Organic
}

/// Run the Automatic Layout pipeline and return the family that was actually used.
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<LayoutKind> {
    let chosen = choose_layout(graph, options);
    let mut local = options.clone();
    // Domain-specific entries handle their own orientation; for all other
    // families the dispatcher applies the orientation transform.
    crate::apply_layout(graph, chosen, &local)?;

    let has_labels = graph.nodes.iter().any(|n| !n.labels.is_empty())
        || graph.edges.iter().any(|e| !e.labels.is_empty());
    if options.one_click.refine_labels && has_labels {
        local.label.selected_only = false;
        // Label placement is a best-effort refinement stage.  Keep the chosen
        // node layout even if a label model cannot be satisfied.
        let _ = crate::layouts::label_placement::layout(graph, &local);
    }

    let needs_organic_routing = matches!(
        chosen,
        LayoutKind::TreeDirected
            | LayoutKind::TreeBalloon
            | LayoutKind::Radial
            | LayoutKind::CompactDisk
            | LayoutKind::Components
            | LayoutKind::Random
    );
    if options.one_click.avoid_edge_node_overlaps
        && needs_organic_routing
        && !graph.edges.is_empty()
    {
        let mut ro = options.clone();
        ro.routing.scope = crate::options::RoutingScope::AllEdges;
        ro.routing.consider_node_labels = false;
        let _ = crate::layouts::routing::dispatch(LayoutKind::RouteOrganic, graph, &ro);
    }
    Ok(chosen)
}

/// Human-readable explanation of the heuristic (used by docs/tests).
pub fn explain_choice(graph: &Graph, options: &LayoutOptions) -> &'static str {
    match choose_layout(graph, options) {
        LayoutKind::Bpmn => "BPMN styles detected",
        LayoutKind::Sbgn => "SBGN styles detected",
        LayoutKind::Flowchart => "Flowchart styles detected",
        LayoutKind::FamilyTree => "family-node color/structure detected",
        LayoutKind::SwimlaneHierarchic => "top-level table/swimlane nodes detected",
        LayoutKind::TreeMap => "group hierarchy without edges",
        LayoutKind::Hierarchical => "acyclic/grouped hierarchy",
        LayoutKind::TreeDirected | LayoutKind::TreeBalloon => "forest topology",
        LayoutKind::CompactDisk => "many components / isolated nodes",
        LayoutKind::Circular => "ring-like sparse cycle structure",
        LayoutKind::Radial => "wide single-source sparse DAG",
        LayoutKind::OrthogonalClassic => "sparse general undirected graph",
        LayoutKind::Organic => "dense or irregular cyclic graph",
        _ => "fallback heuristic",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{Edge, Node};

    #[test]
    fn empty_and_isolated_choices() {
        let g = Graph::new();
        assert_eq!(
            choose_layout(&g, &LayoutOptions::default()),
            LayoutKind::Hierarchical
        );
        let mut g = Graph::new();
        for i in 0..5 {
            g.add_node(Node::at(format!("n{i}"), i as f64 * 100.0, 0.0));
        }
        assert_eq!(
            choose_layout(&g, &LayoutOptions::default()),
            LayoutKind::CompactDisk
        );
    }

    #[test]
    fn forest_chooses_tree() {
        let mut g = Graph::new();
        for i in 0..8 {
            g.add_node(Node::at(format!("n{i}"), i as f64 * 100.0, 0.0));
        }
        for i in 1..8 {
            g.add_edge(0, i);
        }
        assert_eq!(
            choose_layout(&g, &LayoutOptions::default()),
            LayoutKind::TreeDirected
        );
    }

    #[test]
    fn cyclic_ring_chooses_circular() {
        let mut g = Graph::new();
        for i in 0..12 {
            g.add_node(Node::at(format!("n{i}"), i as f64 * 100.0, 0.0));
        }
        for i in 0..12 {
            let mut e = Edge::new(i, (i + 1) % 12);
            e.id = format!("e{i}");
            g.add_edge_with(e);
        }
        assert_eq!(
            choose_layout(&g, &LayoutOptions::default()),
            LayoutKind::Circular
        );
    }
}
