//! Family tree layout.
//!
//! The layout is written for the dispatcher's canonical **top-to-bottom**
//! coordinates: the dispatcher rotates the graph for the other orientations
//! before calling us and rotates it back afterwards.  The algorithm is:
//!
//! 1. **Classify and validate.**  Nodes whose (normalised) fill colour equals
//!    `FamilyTreeOptions::family_color` are family/marriage nodes; all other
//!    nodes are individuals.  Male/female colours are only used for ordering.
//!    Edges must alternate individual -> family (parent edge) and
//!    family -> individual (child edge); a family may have at most two
//!    (distinct) parents.  Violations return `LayoutError::InvalidInput`.
//! 2. **Generations.**  A weighted longest-path layering over the bipartite
//!    parent/family/child graph puts roots at generation 0, gives parented
//!    families the generation of their parents and puts children strictly
//!    after their family.  Directed cycles are rejected.
//! 3. **Family placement.**  By default a two-parent family node sits in the
//!    parents' row between the partners.  A one-parent family is centred
//!    *below* its parent when `single_direct_below` is set (the default),
//!    otherwise beside the parent.  With `families_always_below` every
//!    parented family moves to a row between the parents and the children.
//!    Families whose parents belong to different generations are attached to
//!    the younger parent's row (the older parent is reached by an orthogonal
//!    edge); parentless families live in generation 0.
//! 4. **Ordering.**  Band items are assembled into blocks that keep partners
//!    adjacent (`[parent, family, parent]` when inline, `[parent, partner]`
//!    when families are below) and then ordered by barycenter sweeps over the
//!    generations.  Siblings are kept grouped under their family in input or
//!    sex-sorted order.  The preferred (non-forced) sex sorting of parents is
//!    accepted only when it does not increase the crossing count.
//! 5. **Coordinates.**  Every generation is a band; nodes are aligned inside
//!    the band according to `node_alignment`.  Horizontal coordinates are
//!    obtained by damped, weighted isotonic regression (PAVA) over each band
//!    after subtracting the minimum-gap offsets: this projects the desired
//!    positions (parents midpoint, family centre, children under the family)
//!    onto the feasible set of non-overlapping positions with minimum gaps.
//!    Downward family rows are packed the same way.
//! 6. **Routing.**  Inline parent edges run horizontally into the family
//!    node.  Family -> child edges share a trunk that leaves the family's
//!    bottom border, runs `segment_before_branch` pixels downward and then
//!    branches horizontally; each child drop is at least
//!    `segment_after_branch` long.  Parent edges of below/attached families
//!    use orthogonal lanes between bands (or a side channel for edges that
//!    span several bands), and fall back to a lane below the band when the
//!    direct horizontal is blocked.
//! 7. **Components.**  With `separate_components` every connected component
//!    is laid out on its own and packed with a local implementation of all
//!    `ComponentStyle` values.
//!
//! Deliberate simplifications: partner-sex reordering for the "prefer"
//! variants is based on a band-order crossing count (not a full geometric
//! optimisation); a family with parents in different generations is
//! attached beside the younger parent instead of physically between both;
//! `Node::parent`/groups are ignored by this domain layout.  See
//! `docs/algorithms/family_treemap.md` for the full algorithm description and
//! limitations.

use crate::errors::{LayoutError, LayoutResult};
use crate::geometry::{Point, Rect};
use crate::graph::{Graph, NodeId};
use crate::options::{
    normalize_color, Alignment, ComponentStyle, FamilySortOrder, FamilyTreeOptions, LayoutOptions,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sex {
    Male,
    Female,
    Unknown,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Placement {
    /// Family node sits in the parents' row between the two partners.
    InlineBetween,
    /// Family node sits in the parents' row next to the given anchor parent
    /// (single parent, or parents living in different generations).
    Attached(NodeId),
    /// Family node is in a dedicated row between the parents and the children.
    Below,
    /// Family node has no parents; it lives in generation 0.
    Parentless,
}

#[derive(Clone, Debug)]
struct Family {
    node: NodeId,
    /// Distinct parents in edge order.
    parents: Vec<NodeId>,
    /// Distinct children in edge order.
    children: Vec<NodeId>,
}

#[derive(Clone, Debug)]
struct Analysis {
    is_family: Vec<bool>,
    sex: Vec<Sex>,
    families: Vec<Family>,
}

// ---------------------------------------------------------------------------
// Classification and validation
// ---------------------------------------------------------------------------

fn sex_target_of(order: FamilySortOrder) -> Option<Sex> {
    match order {
        FamilySortOrder::DoNotSort => None,
        FamilySortOrder::FemalePreferLeft | FamilySortOrder::FemaleAlwaysLeft => Some(Sex::Female),
        FamilySortOrder::MalePreferLeft | FamilySortOrder::MaleAlwaysLeft => Some(Sex::Male),
    }
}

/// Stable partition: members of `target` sex first, preserving input order
/// inside both groups.  Unknown-sex nodes are never moved in front of a
/// matching node.  With `target == None` the input order is returned verbatim.
fn sex_first(list: &[NodeId], sex: &[Sex], target: Option<Sex>) -> Vec<NodeId> {
    let Some(target) = target else {
        return list.to_vec();
    };
    let mut out: Vec<NodeId> = list.iter().copied().filter(|&n| sex[n] == target).collect();
    out.extend(list.iter().copied().filter(|&n| sex[n] != target));
    out
}

fn analyse(graph: &Graph, options: &FamilyTreeOptions) -> LayoutResult<Analysis> {
    let n = graph.nodes.len();
    let family_color = normalize_color(&options.family_color);
    let male_color = normalize_color(&options.male_color);
    let female_color = normalize_color(&options.female_color);

    let is_family: Vec<bool> = graph
        .nodes
        .iter()
        .map(|node| {
            node.color.as_deref().map(normalize_color).as_deref() == Some(family_color.as_str())
        })
        .collect();
    let sex: Vec<Sex> = graph
        .nodes
        .iter()
        .map(|node| match node.color.as_deref().map(normalize_color) {
            Some(c) if c == male_color => Sex::Male,
            Some(c) if c == female_color => Sex::Female,
            _ => Sex::Unknown,
        })
        .collect();

    let mut families: Vec<Family> = Vec::new();
    let mut family_of: Vec<Option<usize>> = vec![None; n];
    for (i, &family) in is_family.iter().enumerate() {
        if family {
            family_of[i] = Some(families.len());
            families.push(Family {
                node: i,
                parents: Vec::new(),
                children: Vec::new(),
            });
        }
    }

    for (ei, edge) in graph.edges.iter().enumerate() {
        if edge.source >= n || edge.target >= n {
            return Err(LayoutError::invalid_input(format!(
                "family tree: edge {ei} (\"{}\") references an invalid node index ({} -> {}, {} nodes)",
                edge.id, edge.source, edge.target, n
            )));
        }
        let source_family = is_family[edge.source];
        let target_family = is_family[edge.target];
        if source_family == target_family {
            let kind = if source_family {
                "family-family"
            } else {
                "individual-individual"
            };
            return Err(LayoutError::invalid_input(format!(
                "family tree prerequisites violated: edge {ei} (\"{}\") is a {kind} edge ({} -> {}); only individual -> family (parent) and family -> individual (child) edges are allowed",
                edge.id,
                graph.nodes[edge.source].id,
                graph.nodes[edge.target].id
            )));
        }
        if target_family {
            // individual -> family: parent edge
            let fi = family_of[edge.target].expect("family node has a family index");
            if !families[fi].parents.contains(&edge.source) {
                families[fi].parents.push(edge.source);
            }
        } else {
            // family -> individual: child edge
            let fi = family_of[edge.source].expect("family node has a family index");
            if !families[fi].children.contains(&edge.target) {
                families[fi].children.push(edge.target);
            }
        }
    }

    for family in &families {
        if family.parents.len() > 2 {
            return Err(LayoutError::invalid_input(format!(
                "family node \"{}\" has {} parent nodes; a family may have at most two parents",
                graph.nodes[family.node].id,
                family.parents.len()
            )));
        }
    }

    Ok(Analysis {
        is_family,
        sex,
        families,
    })
}

// ---------------------------------------------------------------------------
// Per-component plan: generations, placements and band memberships
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct CompPlan {
    nodes: Vec<NodeId>,
    families: Vec<NodeId>,
    parents: BTreeMap<NodeId, Vec<NodeId>>,
    children: BTreeMap<NodeId, Vec<NodeId>>,
    /// Generation of every node (for family nodes this is the family's base
    /// band: the generation of its parents, or 0 when it has none).
    gen: Vec<usize>,
    band_count: usize,
    placement: BTreeMap<NodeId, Placement>,
    band_individuals: Vec<Vec<NodeId>>,
    band_families: Vec<Vec<NodeId>>,
    below_families: Vec<Vec<NodeId>>,
    /// Children of each family, already in the requested sex order.
    desired_children: BTreeMap<NodeId, Vec<NodeId>>,
    /// For each individual: families in which it is a parent.
    families_as_parent: Vec<Vec<NodeId>>,
    /// For each individual: families in which it is a child.
    families_as_child: Vec<Vec<NodeId>>,
    is_family: Vec<bool>,
    sex: Vec<Sex>,
}

fn build_comp_plan(
    analysis: &Analysis,
    comp: &[NodeId],
    graph: &Graph,
    options: &FamilyTreeOptions,
) -> LayoutResult<CompPlan> {
    let n = graph.nodes.len();
    let comp_set: BTreeSet<NodeId> = comp.iter().copied().collect();
    let families: Vec<NodeId> = analysis
        .families
        .iter()
        .map(|f| f.node)
        .filter(|node| comp_set.contains(node))
        .collect();

    let mut parents: BTreeMap<NodeId, Vec<NodeId>> = BTreeMap::new();
    let mut children: BTreeMap<NodeId, Vec<NodeId>> = BTreeMap::new();
    let mut families_as_parent: Vec<Vec<NodeId>> = vec![Vec::new(); n];
    let mut families_as_child: Vec<Vec<NodeId>> = vec![Vec::new(); n];
    for fam in &analysis.families {
        if !comp_set.contains(&fam.node) {
            continue;
        }
        parents.insert(fam.node, fam.parents.clone());
        children.insert(fam.node, fam.children.clone());
        for &p in &fam.parents {
            families_as_parent[p].push(fam.node);
        }
        for &c in &fam.children {
            families_as_child[c].push(fam.node);
        }
    }

    // Weighted longest-path layering.  parent -> family has weight 0,
    // family -> child has weight 1.  This yields generation 0 for roots
    // (individual or parentless family), family = max(parent generation), and
    // child = max over parent families (family generation + 1).
    let mut indeg = vec![0usize; n];
    let mut out: Vec<Vec<(NodeId, u8)>> = vec![Vec::new(); n];
    for &f in &families {
        for &p in &parents[&f] {
            out[p].push((f, 0));
            indeg[f] += 1;
        }
        for &c in &children[&f] {
            out[f].push((c, 1));
            indeg[c] += 1;
        }
    }
    let mut gen = vec![0usize; n];
    let mut queue: VecDeque<NodeId> = comp.iter().copied().filter(|&i| indeg[i] == 0).collect();
    let mut processed = 0usize;
    while let Some(u) = queue.pop_front() {
        processed += 1;
        for &(v, w) in &out[u] {
            let cand = gen[u] + w as usize;
            if cand > gen[v] {
                gen[v] = cand;
            }
            indeg[v] -= 1;
            if indeg[v] == 0 {
                queue.push_back(v);
            }
        }
    }
    if processed != comp.len() {
        let culprit = comp
            .iter()
            .copied()
            .find(|&i| indeg[i] > 0)
            .unwrap_or(comp[0]);
        return Err(LayoutError::invalid_input(format!(
            "family tree contains a directed cycle of parent/family/child relationships involving node \"{}\"; generations cannot be assigned",
            graph.nodes[culprit].id
        )));
    }

    let band_count = comp.iter().map(|&i| gen[i]).max().unwrap_or(0) + 1;

    let sex_target = sex_target_of(options.sort_by_sex);
    let mut desired_children: BTreeMap<NodeId, Vec<NodeId>> = BTreeMap::new();
    for &f in &families {
        let cs = &children[&f];
        desired_children.insert(
            f,
            if sex_target.is_some() {
                sex_first(cs, &analysis.sex, sex_target)
            } else {
                cs.clone()
            },
        );
    }

    let mut band_individuals: Vec<Vec<NodeId>> = vec![Vec::new(); band_count];
    for &i in comp {
        if !analysis.is_family[i] {
            band_individuals[gen[i]].push(i);
        }
    }
    for list in &mut band_individuals {
        list.sort_unstable();
    }

    let mut band_families: Vec<Vec<NodeId>> = vec![Vec::new(); band_count];
    let mut below_families: Vec<Vec<NodeId>> = vec![Vec::new(); band_count];
    let mut placement: BTreeMap<NodeId, Placement> = BTreeMap::new();
    for &f in &families {
        let ps = &parents[&f];
        let fb = gen[f];
        let place = if ps.is_empty() {
            Placement::Parentless
        } else if options.families_always_below {
            Placement::Below
        } else if ps.len() == 1 {
            if options.single_direct_below {
                Placement::Below
            } else {
                Placement::Attached(ps[0])
            }
        } else if ps.iter().all(|&p| gen[p] == fb) {
            Placement::InlineBetween
        } else {
            let anchor = ps.iter().copied().find(|&p| gen[p] == fb).unwrap_or(ps[0]);
            Placement::Attached(anchor)
        };
        placement.insert(f, place);
        match place {
            Placement::Parentless => band_families[0].push(f),
            Placement::InlineBetween | Placement::Attached(_) => band_families[fb].push(f),
            Placement::Below => below_families[fb].push(f),
        }
    }
    for list in &mut band_families {
        list.sort_unstable();
    }
    for list in &mut below_families {
        list.sort_unstable();
    }

    Ok(CompPlan {
        nodes: comp.to_vec(),
        families,
        parents,
        children,
        gen,
        band_count,
        placement,
        band_individuals,
        band_families,
        below_families,
        desired_children,
        families_as_parent,
        families_as_child,
        is_family: analysis.is_family.clone(),
        sex: analysis.sex.clone(),
    })
}

// ---------------------------------------------------------------------------
// Ordering: couple chains + barycenter sweeps + sibling grouping
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum EdgeKind {
    Inline,
    Attached,
    Couple,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum EdgeSide {
    Left,
    Right,
    Family,
}

#[derive(Clone, Copy)]
struct Adj {
    other: NodeId,
    kind: EdgeKind,
    side: EdgeSide,
}

fn adj_priority(right: bool, edge: &Adj) -> u8 {
    use EdgeKind::*;
    use EdgeSide::*;
    if right {
        match (edge.kind, edge.side) {
            (Inline, Left) => 0,
            (Attached, Left) => 1,
            (Inline, Right) => 2,
            (Couple, Left) => 3,
            (Couple, Right) => 4,
            _ => 5,
        }
    } else {
        match (edge.kind, edge.side) {
            (Inline, Right) => 0,
            (Couple, Right) => 1,
            (Inline, Left) => 2,
            (Attached, Left) => 3,
            (Couple, Left) => 4,
            _ => 5,
        }
    }
}

fn is_family_adj(adj: &[Vec<Adj>], node: NodeId) -> bool {
    adj[node].iter().all(|e| e.side == EdgeSide::Family) && !adj[node].is_empty()
}

type StartKey = (u8, u8, Reverse<usize>);

fn choose_start(
    unvisited: &BTreeSet<NodeId>,
    adj: &[Vec<Adj>],
    is_family: &[bool],
) -> Option<NodeId> {
    let mut best: Option<(StartKey, NodeId)> = None;
    for &node in unvisited {
        let has_left = adj[node].iter().any(|e| e.side == EdgeSide::Left);
        let key = (
            if is_family[node] { 1 } else { 0 },
            if has_left { 0 } else { 1 },
            Reverse(adj[node].len()),
        );
        if best.map_or(true, |(bk, _)| key < bk) {
            best = Some((key, node));
        }
    }
    best.map(|(_, n)| n)
}

fn pick_neighbor(
    cur: NodeId,
    right: bool,
    unvisited: &BTreeSet<NodeId>,
    adj: &[Vec<Adj>],
) -> Option<NodeId> {
    let mut candidates: Vec<Adj> = adj[cur]
        .iter()
        .copied()
        .filter(|e| unvisited.contains(&e.other))
        .collect();
    if candidates.is_empty() {
        return None;
    }
    if is_family_adj(adj, cur) {
        candidates.sort_by_key(|e| e.other);
        return Some(candidates[0].other);
    }
    candidates.sort_by_key(|e| (adj_priority(right, e), e.other));
    Some(candidates[0].other)
}

fn build_chain(seed: NodeId, unvisited: &mut BTreeSet<NodeId>, adj: &[Vec<Adj>]) -> Vec<NodeId> {
    unvisited.remove(&seed);
    let mut chain: VecDeque<NodeId> = VecDeque::from([seed]);
    loop {
        let right = *chain.back().expect("chain is never empty");
        if let Some(next) = pick_neighbor(right, true, unvisited, adj) {
            unvisited.remove(&next);
            chain.push_back(next);
            continue;
        }
        let left = *chain.front().expect("chain is never empty");
        if let Some(next) = pick_neighbor(left, false, unvisited, adj) {
            unvisited.remove(&next);
            chain.push_front(next);
            continue;
        }
        break;
    }
    chain.into_iter().collect()
}

fn block_id(block: &[NodeId]) -> NodeId {
    *block.iter().min().expect("blocks are non-empty")
}

fn flatten(blocks: &[Vec<NodeId>]) -> Vec<NodeId> {
    blocks.iter().flatten().copied().collect()
}

/// Build the couple/attachment adjacency graph for a band.
fn build_band_adjacency(
    plan: &CompPlan,
    graph: &Graph,
    band: usize,
    parent_order: &BTreeMap<NodeId, Vec<NodeId>>,
) -> Vec<Vec<Adj>> {
    let n = graph.nodes.len();
    let mut adj: Vec<Vec<Adj>> = vec![Vec::new(); n];
    for &f in &plan.families {
        if plan.gen[f] != band {
            continue;
        }
        match plan.placement[&f] {
            Placement::InlineBetween => {
                let ps = &parent_order[&f];
                if ps.len() == 2 {
                    let (left, right) = (ps[0], ps[1]);
                    adj[left].push(Adj {
                        other: f,
                        kind: EdgeKind::Inline,
                        side: EdgeSide::Left,
                    });
                    adj[f].push(Adj {
                        other: left,
                        kind: EdgeKind::Inline,
                        side: EdgeSide::Family,
                    });
                    adj[right].push(Adj {
                        other: f,
                        kind: EdgeKind::Inline,
                        side: EdgeSide::Right,
                    });
                    adj[f].push(Adj {
                        other: right,
                        kind: EdgeKind::Inline,
                        side: EdgeSide::Family,
                    });
                }
            }
            Placement::Attached(anchor) => {
                adj[anchor].push(Adj {
                    other: f,
                    kind: EdgeKind::Attached,
                    side: EdgeSide::Left,
                });
                adj[f].push(Adj {
                    other: anchor,
                    kind: EdgeKind::Attached,
                    side: EdgeSide::Family,
                });
            }
            Placement::Below => {
                let ps = &plan.parents[&f];
                if ps.len() == 2 && plan.gen[ps[0]] == plan.gen[ps[1]] {
                    let ord = &parent_order[&f];
                    if ord.len() == 2 {
                        let (left, right) = (ord[0], ord[1]);
                        adj[left].push(Adj {
                            other: right,
                            kind: EdgeKind::Couple,
                            side: EdgeSide::Left,
                        });
                        adj[right].push(Adj {
                            other: left,
                            kind: EdgeKind::Couple,
                            side: EdgeSide::Right,
                        });
                    }
                }
            }
            Placement::Parentless => {}
        }
    }
    for list in &mut adj {
        list.sort_by_key(|e| (e.other, e.kind as u8, e.side as u8));
    }
    adj
}

/// Build blocks (contiguous couple/attachment chains) for every band.
fn build_blocks(
    plan: &CompPlan,
    graph: &Graph,
    parent_order: &BTreeMap<NodeId, Vec<NodeId>>,
) -> Vec<Vec<Vec<NodeId>>> {
    let mut result: Vec<Vec<Vec<NodeId>>> = Vec::with_capacity(plan.band_count);
    for band in 0..plan.band_count {
        let adj = build_band_adjacency(plan, graph, band, parent_order);
        let items: BTreeSet<NodeId> = plan.band_individuals[band]
            .iter()
            .chain(plan.band_families[band].iter())
            .copied()
            .collect();
        let mut unvisited = items;
        let mut blocks: Vec<Vec<NodeId>> = Vec::new();
        while let Some(start) = choose_start(&unvisited, &adj, &plan.is_family) {
            let mut block = build_chain(start, &mut unvisited, &adj);
            // Attach leftover chains of families/partners belonging to the same
            // component-block (for example people with more than two marriages,
            // where only two families can be physically adjacent to the person).
            loop {
                let mut seed: Option<NodeId> = None;
                'search: for &member in &block {
                    for e in &adj[member] {
                        if unvisited.contains(&e.other) {
                            seed = Some(e.other);
                            break 'search;
                        }
                    }
                }
                let Some(seed) = seed else { break };
                let extra = build_chain(seed, &mut unvisited, &adj);
                block.extend(extra);
            }
            blocks.push(block);
        }
        result.push(blocks);
    }
    result
}

fn slot_map(items: &[NodeId]) -> BTreeMap<NodeId, f64> {
    items
        .iter()
        .enumerate()
        .map(|(i, &n)| (n, i as f64))
        .collect()
}

/// Approximate horizontal slot of a family in band `eb` (used for barycenter
/// sorting before real coordinates exist).
fn family_anchor_slot(
    plan: &CompPlan,
    f: NodeId,
    eb: usize,
    band_slots: &[BTreeMap<NodeId, f64>],
) -> Option<f64> {
    if plan.gen[f] != eb {
        return None;
    }
    if let Some(&s) = band_slots[eb].get(&f) {
        return Some(s);
    }
    // Family in a below row after band `eb`: centre it over its parents that
    // live in this band.
    let mut vals = Vec::new();
    for &p in &plan.parents[&f] {
        if plan.gen[p] == eb {
            if let Some(&s) = band_slots[eb].get(&p) {
                vals.push(s);
            }
        }
    }
    if vals.is_empty() {
        None
    } else {
        Some(vals.iter().sum::<f64>() / vals.len() as f64)
    }
}

fn mean_or(values: &[f64], fallback: f64) -> f64 {
    if values.is_empty() {
        fallback
    } else {
        values.iter().sum::<f64>() / values.len() as f64
    }
}

/// Merge children blocks of a family into consecutive, correctly ordered
/// blocks at the position of the earliest involved block.
fn enforce_siblings(band_blocks: &mut Vec<Vec<NodeId>>, band: usize, plan: &CompPlan) {
    for &f in &plan.families {
        let desired: Vec<NodeId> = plan.desired_children[&f]
            .iter()
            .copied()
            .filter(|&c| plan.gen[c] == band)
            .collect();
        if desired.len() < 2 {
            continue;
        }
        let mut block_lookup: BTreeMap<NodeId, NodeId> = BTreeMap::new();
        for block in band_blocks.iter() {
            let id = block_id(block);
            for &node in block {
                block_lookup.insert(node, id);
            }
        }
        let mut seq: Vec<NodeId> = Vec::new();
        for c in &desired {
            if let Some(&bid) = block_lookup.get(c) {
                if !seq.contains(&bid) {
                    seq.push(bid);
                }
            }
        }
        if seq.len() < 2 {
            continue;
        }
        let positions: Vec<usize> = seq
            .iter()
            .filter_map(|id| band_blocks.iter().position(|b| block_id(b) == *id))
            .collect();
        if positions.len() != seq.len() {
            continue;
        }
        let ordered = positions.windows(2).all(|w| w[0] < w[1]);
        let mn = *positions.iter().min().expect("positions non-empty");
        let mx = *positions.iter().max().expect("positions non-empty");
        let contiguous = mx - mn + 1 == positions.len();
        if ordered && contiguous {
            continue;
        }
        let insert_at = positions.iter().copied().min().unwrap_or(0);
        let mut taken: Vec<Vec<NodeId>> = Vec::new();
        for id in &seq {
            if let Some(pos) = band_blocks.iter().position(|b| block_id(b) == *id) {
                taken.push(band_blocks.remove(pos));
            }
        }
        let insert_at = insert_at.min(band_blocks.len());
        for (k, block) in taken.into_iter().enumerate() {
            band_blocks.insert(insert_at + k, block);
        }
    }
}

/// Reorder blocks of one band by barycenter relative to `reference` (the
/// already ordered adjacent band).  `down == true` means the reference is the
/// previous band (parents above); `false` means the next band (children).
fn barycenter_sweep(
    band_blocks: &mut Vec<Vec<NodeId>>,
    band: usize,
    plan: &CompPlan,
    band_slots: &[BTreeMap<NodeId, f64>],
    down: bool,
) {
    let fallback: Vec<f64> = (0..band_blocks.len()).map(|i| i as f64).collect();
    let mut keyed: Vec<(f64, usize, Vec<NodeId>)> = Vec::new();
    for (idx, block) in band_blocks.iter().enumerate() {
        let mut vals: Vec<f64> = Vec::new();
        for &member in block {
            if !plan.is_family[member] {
                if down {
                    let reference = band.saturating_sub(1);
                    for &f in &plan.families_as_child[member] {
                        if plan.gen[f] == reference {
                            if let Some(s) = family_anchor_slot(plan, f, reference, band_slots) {
                                vals.push(s);
                            }
                        }
                    }
                } else {
                    let next = band + 1;
                    if next >= plan.band_count {
                        continue;
                    }
                    for &f in &plan.families_as_parent[member] {
                        for &c in &plan.children[&f] {
                            if plan.gen[c] == next {
                                if let Some(&s) = band_slots[next].get(&c) {
                                    vals.push(s);
                                }
                            }
                        }
                        if plan.gen[f] == next
                            && plan
                                .placement
                                .get(&f)
                                .is_some_and(|p| matches!(p, Placement::Attached(_)))
                        {
                            if let Some(&s) = band_slots[next].get(&f) {
                                vals.push(s);
                            }
                        }
                    }
                }
            } else {
                // Family item in this band: in an up sweep use its children in
                // the next band; in a down sweep its parents are in the same
                // band and do not give a reference position.
                if !down {
                    let next = band + 1;
                    if next < plan.band_count {
                        for &c in &plan.children[&member] {
                            if plan.gen[c] == next {
                                if let Some(&s) = band_slots[next].get(&c) {
                                    vals.push(s);
                                }
                            }
                        }
                    }
                }
            }
        }
        keyed.push((mean_or(&vals, fallback[idx]), idx, block.clone()));
    }
    keyed.sort_by(|a, b| {
        a.0.partial_cmp(&b.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.1.cmp(&b.1))
    });
    *band_blocks = keyed.into_iter().map(|(_, _, b)| b).collect();
}

struct OrderingResult {
    items: Vec<Vec<NodeId>>,
}

fn build_ordering(
    plan: &CompPlan,
    graph: &Graph,
    options: &FamilyTreeOptions,
    parent_order: &BTreeMap<NodeId, Vec<NodeId>>,
    _sex_target: Option<Sex>,
    _sort_parents: bool,
) -> OrderingResult {
    let _ = options;
    let mut band_blocks = build_blocks(plan, graph, parent_order);

    // ---- initial top-down order: anchor children under their parent family,
    // preserving the sibling order (which already carries any sex sorting).
    let mut ordered: Vec<Vec<Vec<NodeId>>> = vec![Vec::new(); plan.band_count];
    let mut band_slots: Vec<BTreeMap<NodeId, f64>> = vec![BTreeMap::new(); plan.band_count];

    for band in 0..plan.band_count {
        if band == 0 {
            let mut blocks = std::mem::take(&mut band_blocks[band]);
            blocks.sort_by_key(|b| block_id(b));
            band_blocks[band] = blocks;
        } else {
            let prev = band - 1;
            type AnchorKey = (u8, f64, usize, NodeId);
            let mut keyed: Vec<(AnchorKey, Vec<NodeId>)> = Vec::new();
            for block in band_blocks[band].drain(..) {
                let mut best: Option<(f64, usize)> = None;
                for &member in &block {
                    if plan.is_family[member] {
                        continue;
                    }
                    for &f in &plan.families_as_child[member] {
                        if plan.gen[f] != prev {
                            continue;
                        }
                        if let Some(anchor) = family_anchor_slot(plan, f, prev, &band_slots) {
                            let rank = plan.desired_children[&f]
                                .iter()
                                .position(|&c| c == member)
                                .unwrap_or(usize::MAX);
                            let cand = (anchor, rank);
                            if best.map_or(true, |b| cand < b) {
                                best = Some(cand);
                            }
                        }
                    }
                }
                let key = match best {
                    Some((a, r)) => (0u8, a, r, block_id(&block)),
                    None => (1u8, f64::INFINITY, usize::MAX, block_id(&block)),
                };
                keyed.push((key, block));
            }
            keyed.sort_by(|a, b| {
                a.0 .1
                    .partial_cmp(&b.0 .1)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.0 .2.cmp(&b.0 .2))
                    .then(a.0 .0.cmp(&b.0 .0))
                    .then(a.0 .3.cmp(&b.0 .3))
            });
            band_blocks[band] = keyed.into_iter().map(|(_, b)| b).collect();
        }
        enforce_siblings(&mut band_blocks[band], band, plan);
        let items = flatten(&band_blocks[band]);
        band_slots[band] = slot_map(&items);
        ordered[band] = std::mem::take(&mut band_blocks[band]);
    }

    // ---- barycenter sweeps.  Apply sibling ordering after each sweep so
    // sex/input child order is never lost.
    let rounds = 3usize;
    for _ in 0..rounds {
        for band in 1..plan.band_count {
            let mut blocks = std::mem::take(&mut ordered[band]);
            barycenter_sweep(&mut blocks, band, plan, &band_slots, true);
            enforce_siblings(&mut blocks, band, plan);
            let items = flatten(&blocks);
            band_slots[band] = slot_map(&items);
            ordered[band] = blocks;
        }
        if plan.band_count >= 2 {
            for band in (0..plan.band_count - 1).rev() {
                let mut blocks = std::mem::take(&mut ordered[band]);
                barycenter_sweep(&mut blocks, band, plan, &band_slots, false);
                enforce_siblings(&mut blocks, band, plan);
                let items = flatten(&blocks);
                band_slots[band] = slot_map(&items);
                ordered[band] = blocks;
            }
        }
    }

    OrderingResult {
        items: ordered.into_iter().map(|b| flatten(&b)).collect(),
    }
}

/// Number of edge crossings implied by a band ordering (used only to decide
/// whether "prefer" sex sorting of parents is acceptable).  Only edge pairs
/// spanning the same pair of generations are compared; this is a stable,
/// deterministic proxy rather than a full geometric crossing count.
fn ordering_crossings(plan: &CompPlan, items: &[Vec<NodeId>], graph: &Graph) -> usize {
    let n = graph.nodes.len();
    let mut pos = vec![0.0f64; n];
    let mut level = vec![0usize; n];
    for (g, band) in items.iter().enumerate() {
        for (slot, &node) in band.iter().enumerate() {
            pos[node] = slot as f64;
            level[node] = g;
        }
    }
    for &f in &plan.families {
        if plan.placement[&f] == Placement::Below {
            let fb = plan.gen[f];
            let mut vals = Vec::new();
            for &p in &plan.parents[&f] {
                if plan.gen[p] == fb {
                    vals.push(pos[p]);
                }
            }
            pos[f] = mean_or(&vals, 0.0);
            level[f] = fb;
        }
    }
    struct E {
        s: NodeId,
        t: NodeId,
        s_level: usize,
        t_level: usize,
        sp: f64,
        tp: f64,
    }
    let mut edges: Vec<E> = Vec::new();
    for &f in &plan.families {
        for &p in &plan.parents[&f] {
            if level[p] < level[f] {
                edges.push(E {
                    s: p,
                    t: f,
                    s_level: level[p],
                    t_level: level[f],
                    sp: pos[p],
                    tp: pos[f],
                });
            }
        }
        for &c in &plan.children[&f] {
            if level[f] < level[c] {
                edges.push(E {
                    s: f,
                    t: c,
                    s_level: level[f],
                    t_level: level[c],
                    sp: pos[f],
                    tp: pos[c],
                });
            }
        }
    }
    let mut crossings = 0usize;
    for i in 0..edges.len() {
        for j in (i + 1)..edges.len() {
            let a = &edges[i];
            let b = &edges[j];
            if a.s_level != b.s_level || a.t_level != b.t_level {
                continue;
            }
            if a.s == b.s || a.s == b.t || a.t == b.s || a.t == b.t {
                continue;
            }
            let d1 = a.sp - b.sp;
            let d2 = a.tp - b.tp;
            if d1 * d2 < -1e-12 {
                crossings += 1;
            }
        }
    }
    crossings
}

fn choose_ordering(
    plan: &CompPlan,
    graph: &Graph,
    options: &FamilyTreeOptions,
    sex_target: Option<Sex>,
) -> OrderingResult {
    let input_parent_order: BTreeMap<NodeId, Vec<NodeId>> = plan
        .families
        .iter()
        .map(|&f| (f, plan.parents[&f].clone()))
        .collect();
    let sex_parent_order: BTreeMap<NodeId, Vec<NodeId>> = plan
        .families
        .iter()
        .map(|&f| {
            let ps = &plan.parents[&f];
            let ordered = if sex_target.is_some() && ps.len() == 2 {
                sex_first(ps, &plan.sex, sex_target)
            } else {
                ps.clone()
            };
            (f, ordered)
        })
        .collect();

    match options.sort_by_sex {
        FamilySortOrder::DoNotSort => {
            build_ordering(plan, graph, options, &input_parent_order, None, false)
        }
        FamilySortOrder::FemaleAlwaysLeft | FamilySortOrder::MaleAlwaysLeft => {
            build_ordering(plan, graph, options, &sex_parent_order, sex_target, true)
        }
        FamilySortOrder::FemalePreferLeft | FamilySortOrder::MalePreferLeft => {
            let base = build_ordering(plan, graph, options, &input_parent_order, sex_target, false);
            let pref = build_ordering(plan, graph, options, &sex_parent_order, sex_target, true);
            let base_cross = ordering_crossings(plan, &base.items, graph);
            let pref_cross = ordering_crossings(plan, &pref.items, graph);
            if pref_cross <= base_cross {
                pref
            } else {
                base
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Horizontal coordinates: weighted isotonic regression (PAVA) with min gaps
// ---------------------------------------------------------------------------

fn isotonic_weighted(desired: &[f64], weights: &[f64]) -> Vec<f64> {
    // Pool-adjacent-violators for a non-decreasing least-squares fit.
    struct Block {
        w: f64,
        wy: f64,
        start: usize,
        end: usize,
    }
    let mut blocks: Vec<Block> = Vec::new();
    for (i, (&d, &w)) in desired.iter().zip(weights.iter()).enumerate() {
        let w = if w.is_finite() && w > 0.0 { w } else { 1.0 };
        blocks.push(Block {
            w,
            wy: w * d,
            start: i,
            end: i,
        });
        while blocks.len() >= 2 {
            let k = blocks.len();
            let m1 = blocks[k - 2].wy / blocks[k - 2].w;
            let m2 = blocks[k - 1].wy / blocks[k - 1].w;
            if m1 <= m2 + 1e-12 {
                break;
            }
            let b = blocks.pop().unwrap();
            let a = blocks.pop().unwrap();
            blocks.push(Block {
                w: a.w + b.w,
                wy: a.wy + b.wy,
                start: a.start,
                end: b.end,
            });
        }
    }
    let mut out = vec![0.0; desired.len()];
    for b in &blocks {
        let m = b.wy / b.w;
        for v in out[b.start..=b.end].iter_mut() {
            *v = m;
        }
    }
    out
}

/// Solve the min-gap-constrained positions closest (weighted least squares) to
/// the desired centres.
fn pava_positions(desired: &[f64], weights: &[f64], widths: &[f64], gaps: &[f64]) -> Vec<f64> {
    let m = desired.len();
    if m == 0 {
        return Vec::new();
    }
    let mut base = vec![0.0f64; m];
    for i in 1..m {
        base[i] = base[i - 1] + widths[i - 1] * 0.5 + gaps[i - 1] + widths[i] * 0.5;
    }
    let ys: Vec<f64> = (0..m).map(|i| desired[i] - base[i]).collect();
    let iso = isotonic_weighted(&ys, weights);
    (0..m).map(|i| iso[i] + base[i]).collect()
}

fn placement_gap(
    plan: &CompPlan,
    options: &FamilyTreeOptions,
    a: NodeId,
    b: NodeId,
    band: usize,
) -> f64 {
    let sibling = options.distance_between_siblings.max(0.0);
    let partners = options.distance_between_partners.max(0.0);
    let family_gap = options.family_offset.max(4.0);
    // Parent <-> inline family.
    for f in [a, b] {
        if plan.is_family[f] {
            match plan.placement.get(&f) {
                Some(Placement::InlineBetween) => {
                    let other = if f == a { b } else { a };
                    if plan.parents[&f].contains(&other) {
                        return partners;
                    }
                }
                Some(Placement::Attached(anchor)) => {
                    let other = if f == a { b } else { a };
                    if *anchor == other {
                        return family_gap;
                    }
                }
                _ => {}
            }
        }
    }
    // Two parents of the same family with an inline/below family: partners.
    for &f in &plan.families {
        let ps = &plan.parents[&f];
        if ps.len() == 2
            && ((ps[0] == a && ps[1] == b) || (ps[0] == b && ps[1] == a))
            && plan.gen[ps[0]] == plan.gen[ps[1]]
        {
            return partners;
        }
    }
    let _ = band;
    sibling
}

fn initial_band_positions(
    plan: &CompPlan,
    graph: &Graph,
    options: &FamilyTreeOptions,
    items: &[Vec<NodeId>],
    x: &mut [f64],
) {
    for (band, list) in items.iter().enumerate() {
        if list.is_empty() {
            continue;
        }
        let widths: Vec<f64> = list.iter().map(|&n| graph.nodes[n].width).collect();
        let gaps: Vec<f64> = list
            .windows(2)
            .map(|w| placement_gap(plan, options, w[0], w[1], band))
            .collect();
        let mut base = vec![0.0f64; list.len()];
        for i in 1..list.len() {
            base[i] = base[i - 1] + widths[i - 1] * 0.5 + gaps[i - 1] + widths[i] * 0.5;
        }
        let shift = base[list.len() - 1] * 0.5;
        for (i, &node) in list.iter().enumerate() {
            x[node] = base[i] - shift;
        }
    }
}

fn pack_below_row(
    plan: &CompPlan,
    graph: &Graph,
    options: &FamilyTreeOptions,
    band: usize,
    x: &mut [f64],
) {
    let list = &plan.below_families[band];
    if list.is_empty() {
        return;
    }
    let gap = options.distance_between_siblings.max(0.0);
    let mut desired: Vec<(f64, NodeId)> = list
        .iter()
        .map(|&f| {
            let ps = &plan.parents[&f];
            let d = if ps.is_empty() {
                0.0
            } else {
                ps.iter().map(|&p| x[p]).sum::<f64>() / ps.len() as f64
            };
            (d, f)
        })
        .collect();
    desired.sort_by(|a, b| {
        a.0.partial_cmp(&b.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.1.cmp(&b.1))
    });
    let dlist: Vec<f64> = desired.iter().map(|(d, _)| *d).collect();
    let widths: Vec<f64> = desired.iter().map(|(_, f)| graph.nodes[*f].width).collect();
    let gaps = vec![gap; desired.len().saturating_sub(1)];
    let weights = vec![1.0; desired.len()];
    let pos = pava_positions(&dlist, &weights, &widths, &gaps);
    for ((_, f), p) in desired.into_iter().zip(pos) {
        x[f] = p;
    }
}

fn solve_x(
    plan: &CompPlan,
    graph: &Graph,
    options: &FamilyTreeOptions,
    items: &[Vec<NodeId>],
) -> Vec<f64> {
    let n = graph.nodes.len();
    let mut x = vec![0.0f64; n];
    initial_band_positions(plan, graph, options, items, &mut x);
    for band in 0..plan.band_count {
        pack_below_row(plan, graph, options, band, &mut x);
    }

    for _round in 0..180 {
        for band in 0..plan.band_count {
            pack_below_row(plan, graph, options, band, &mut x);
        }
        let mut desired = x.clone();
        let mut weight = vec![1.0f64; n];
        let mut has_targets = vec![false; n];
        for (band, list) in items.iter().enumerate() {
            for &node in list {
                let mut targets: Vec<f64> = Vec::new();
                if !plan.is_family[node] {
                    for &f in &plan.families_as_parent[node] {
                        let same_band_binding = match plan.placement.get(&f) {
                            Some(Placement::InlineBetween) => plan.gen[node] == band,
                            Some(Placement::Attached(_)) => plan.gen[node] == band,
                            _ => false,
                        };
                        if same_band_binding {
                            continue;
                        }
                        targets.push(x[f]);
                    }
                    for &f in &plan.families_as_child[node] {
                        targets.push(x[f]);
                    }
                } else {
                    match plan.placement.get(&node) {
                        Some(Placement::InlineBetween) => {
                            for &p in &plan.parents[&node] {
                                targets.push(x[p]);
                            }
                            for &c in &plan.children[&node] {
                                targets.push(x[c]);
                            }
                        }
                        Some(Placement::Attached(anchor)) => {
                            targets.push(x[*anchor]);
                            for &c in &plan.children[&node] {
                                targets.push(x[c]);
                            }
                        }
                        Some(Placement::Parentless) => {
                            for &c in &plan.children[&node] {
                                targets.push(x[c]);
                            }
                        }
                        _ => {}
                    }
                }
                if !targets.is_empty() {
                    desired[node] = targets.iter().sum::<f64>() / targets.len() as f64;
                    weight[node] = 1.0 + targets.len() as f64;
                    has_targets[node] = true;
                }
            }
        }

        let alpha = 0.65f64;
        for (band, list) in items.iter().enumerate() {
            if list.is_empty() {
                continue;
            }
            let widths: Vec<f64> = list.iter().map(|&n| graph.nodes[n].width).collect();
            let gaps: Vec<f64> = list
                .windows(2)
                .map(|w| placement_gap(plan, options, w[0], w[1], band))
                .collect();
            let dlist: Vec<f64> = list.iter().map(|&n| desired[n]).collect();
            let wlist: Vec<f64> = list.iter().map(|&n| weight[n]).collect();
            let mut new_pos = pava_positions(&dlist, &wlist, &widths, &gaps);
            // Translation-invariant blocks can otherwise drift when an internal
            // min-gap constraint makes a target unreachable (e.g. a single
            // parent's attached family).  Nodes with no targets anchor their
            // band: keep their average where it was before the projection.
            let mut anchor_old = 0.0f64;
            let mut anchor_new = 0.0f64;
            let mut anchor_count = 0usize;
            for (i, &node) in list.iter().enumerate() {
                if !has_targets[node] {
                    anchor_old += x[node];
                    anchor_new += new_pos[i];
                    anchor_count += 1;
                }
            }
            if anchor_count > 0 {
                let shift = (anchor_old - anchor_new) / anchor_count as f64;
                for p in &mut new_pos {
                    *p += shift;
                }
            }
            for (i, &node) in list.iter().enumerate() {
                // Damping keeps both iterates feasible, so no min gap is lost.
                x[node] = (1.0 - alpha) * x[node] + alpha * new_pos[i];
            }
        }
    }
    for band in 0..plan.band_count {
        pack_below_row(plan, graph, options, band, &mut x);
    }
    x
}

// ---------------------------------------------------------------------------
// Vertical coordinates
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct Vertical {
    y: Vec<f64>,
    band_top: Vec<f64>,
    band_bottom: Vec<f64>,
    below_row: Vec<Option<(f64, f64)>>,
}

fn solve_y(
    plan: &CompPlan,
    graph: &Graph,
    options: &FamilyTreeOptions,
    items: &[Vec<NodeId>],
) -> Vertical {
    let n = graph.nodes.len();
    let mut y = vec![0.0f64; n];
    let mut band_top = vec![0.0f64; plan.band_count];
    let mut band_bottom = vec![0.0f64; plan.band_count];
    let mut below_row: Vec<Option<(f64, f64)>> = vec![None; plan.band_count];
    let d = options.distance_between_generations.max(0.0);
    let before = options.segment_before_branch.max(0.0);
    let after = options.segment_after_branch.max(0.0);
    let family_gap = options.family_offset.max(4.0);
    let mut top = 0.0f64;
    for band in 0..plan.band_count {
        band_top[band] = top;
        let height = items[band]
            .iter()
            .map(|&i| graph.nodes[i].height)
            .fold(0.0f64, f64::max);
        band_bottom[band] = top + height;
        for &node in &items[band] {
            let h = graph.nodes[node].height;
            y[node] = match options.node_alignment {
                Alignment::Top => top + h * 0.5,
                Alignment::Center => top + height * 0.5,
                Alignment::Bottom => band_bottom[band] - h * 0.5,
            };
        }
        let mut candidates: Vec<f64> = vec![band_bottom[band] + d];
        if !plan.below_families[band].is_empty() {
            let row_top = band_bottom[band] + family_gap;
            let row_h = plan.below_families[band]
                .iter()
                .map(|&f| graph.nodes[f].height)
                .fold(0.0f64, f64::max);
            for &f in &plan.below_families[band] {
                // Top-align the family row; family nodes are typically small.
                y[f] = row_top + graph.nodes[f].height * 0.5;
            }
            let row_bottom = row_top + row_h;
            below_row[band] = Some((row_top, row_bottom));
            candidates.push(row_bottom + d);
            for &f in &plan.below_families[band] {
                // The horizontal child branch must clear every node of the
                // family row, not just the family itself.
                let branch = (y[f] + graph.nodes[f].height * 0.5 + before).max(row_bottom);
                candidates.push(branch + after);
            }
        }
        for &node in &items[band] {
            if plan.is_family[node] && !plan.children[&node].is_empty() {
                // A branch at family.bottom + before may still run through
                // taller neighbours in the same band; push the branch below
                // the band (the option value is a minimum, not an exact value).
                let branch =
                    (y[node] + graph.nodes[node].height * 0.5 + before).max(band_bottom[band]);
                candidates.push(branch + after);
            }
        }
        top = candidates.into_iter().fold(0.0f64, f64::max);
    }
    Vertical {
        y,
        band_top,
        band_bottom,
        below_row,
    }
}

// ---------------------------------------------------------------------------
// Edge routing
// ---------------------------------------------------------------------------

fn clean_route(points: Vec<Point>) -> Vec<Point> {
    let mut pts: Vec<Point> = Vec::new();
    for p in points {
        if !p.is_finite() {
            continue;
        }
        if pts.last().map_or(true, |q: &Point| q.distance(p) > 1e-9) {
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
        let straight = cross <= 1e-9 * (ab.length() + bc.length()).max(1.0);
        if straight && ab.dot(bc) >= 0.0 {
            continue;
        }
        out.push(b);
    }
    out.push(*pts.last().unwrap());
    out
}

fn route_is_clear(graph: &Graph, route: &[Point], a: NodeId, b: NodeId, in_comp: &[bool]) -> bool {
    if route.len() < 2 {
        return true;
    }
    for (ni, node) in graph.nodes.iter().enumerate() {
        if ni == a || ni == b {
            continue;
        }
        // Components are laid out (and routed) independently; nodes of other
        // components still sit at their provisional positions and must not be
        // treated as obstacles.
        if !in_comp.get(ni).copied().unwrap_or(true) {
            continue;
        }
        let rect = node.rect();
        for w in route.windows(2) {
            if crate::geometry::segment_intersects_rect_interior(w[0], w[1], &rect, 0.5) {
                return false;
            }
        }
    }
    true
}

/// Orthogonal lane route for an edge that leaves parent `p` below its band and
/// enters family `f` from the top (or from the bottom of a below family row).
#[allow(clippy::too_many_arguments)]
fn side_channel_route(
    graph: &Graph,
    p: NodeId,
    f: NodeId,
    exit_band: usize,
    enter_y: f64,
    vert: &Vertical,
    min_x: f64,
    max_x: f64,
) -> Vec<Point> {
    let pr = graph.nodes[p].rect();
    let fr = graph.nodes[f].rect();
    let left_side = (pr.center().x - min_x) <= (max_x - pr.center().x);
    let channel_x = if left_side { min_x - 8.0 } else { max_x + 8.0 };
    let y_exit = vert.band_bottom[exit_band] + 1.0;
    let enter_y = enter_y.max(y_exit + 0.5);
    clean_route(vec![
        Point::new(pr.center().x, pr.bottom()),
        Point::new(pr.center().x, y_exit),
        Point::new(channel_x, y_exit),
        Point::new(channel_x, enter_y),
        Point::new(fr.center().x, enter_y),
        Point::new(fr.center().x, fr.top()),
    ])
}

/// Lane y inside the gap between `low` (bottom of everything above) and `high`
/// (top of the next band); stagger multiple lanes a little so short edges do
/// not overlap collinearly.
fn lane_y(low: f64, high: f64, family: NodeId) -> f64 {
    let gap = high - low;
    if gap <= 0.5 {
        return low + gap * 0.5;
    }
    let frac = 0.25 + 0.5 * ((family % 5) as f64) / 4.0;
    low + gap * frac
}

fn route_component_edges(
    graph: &mut Graph,
    analysis: &Analysis,
    plan: &CompPlan,
    options: &FamilyTreeOptions,
    items: &[Vec<NodeId>],
    vert: &Vertical,
) {
    let n = graph.nodes.len();
    let mut in_comp = vec![false; n];
    for &node in &plan.nodes {
        in_comp[node] = true;
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    for &node in &plan.nodes {
        let r = graph.nodes[node].rect();
        min_x = min_x.min(r.left());
        max_x = max_x.max(r.right());
    }
    let _ = items;
    let before = options.segment_before_branch.max(0.0);
    let after = options.segment_after_branch.max(0.0);

    let mut routes: Vec<Option<Vec<Point>>> = vec![None; graph.edges.len()];
    for (ei, edge) in graph.edges.iter().enumerate() {
        if !in_comp[edge.source] {
            continue;
        }
        let s = edge.source;
        let t = edge.target;
        if s >= n || t >= n {
            continue;
        }
        let route = if analysis.is_family[s] && !analysis.is_family[t] {
            // family -> child: bus route
            let fb = plan.gen[s];
            let branch_floor = match plan.placement.get(&s) {
                Some(Placement::Below) => vert.below_row[fb]
                    .map(|(_, b)| b)
                    .unwrap_or(vert.band_bottom[fb]),
                _ => vert.band_bottom[fb],
            };
            route_child_edge(graph, s, t, before, after, branch_floor, &in_comp)
        } else if !analysis.is_family[s] && analysis.is_family[t] {
            route_parent_edge(
                graph, analysis, plan, options, vert, s, t, min_x, max_x, &in_comp,
            )
        } else {
            Vec::new()
        };
        if route.len() >= 2 {
            routes[ei] = Some(route);
        }
    }
    for (ei, route) in routes.into_iter().enumerate() {
        if let Some(route) = route {
            graph.edges[ei].route = route;
        }
    }
}

fn route_child_edge(
    graph: &Graph,
    family: NodeId,
    child: NodeId,
    before: f64,
    after: f64,
    branch_floor: f64,
    in_comp: &[bool],
) -> Vec<Point> {
    let fr = graph.nodes[family].rect();
    let cr = graph.nodes[child].rect();
    let trunk_x = fr.center().x;
    let start = Point::new(trunk_x, fr.bottom());
    let end = Point::new(cr.center().x, cr.top());
    let lo = fr.bottom();
    let hi = (cr.top() - after).max(lo);
    let desired_branch = (fr.bottom() + before).max(branch_floor);
    let branch_y = desired_branch.clamp(lo, hi.max(lo));
    let route = vec![
        start,
        Point::new(trunk_x, branch_y),
        Point::new(cr.center().x, branch_y),
        end,
    ];
    let cleaned = clean_route(route);
    if cleaned.len() >= 2 && route_is_clear(graph, &cleaned, family, child, in_comp) {
        return cleaned;
    }
    // Rare fallback (children several generations below / blocked bus lane):
    // route through the side channel and drop straight into the child's top.
    // We cannot easily recompute the component bounds here, so derive a safe
    // channel from all currently placed nodes.
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    for (ni, node) in graph.nodes.iter().enumerate() {
        if !in_comp.get(ni).copied().unwrap_or(true) {
            continue;
        }
        let r = node.rect();
        min_x = min_x.min(r.left());
        max_x = max_x.max(r.right());
    }
    let left_side = (trunk_x - min_x) <= (max_x - trunk_x);
    let channel_x = if left_side { min_x - 8.0 } else { max_x + 8.0 };
    let y_exit = fr.bottom() + 1.0;
    let y_enter = (cr.top() - 1.0).max(y_exit + 0.5);
    clean_route(vec![
        Point::new(trunk_x, fr.bottom()),
        Point::new(trunk_x, y_exit),
        Point::new(channel_x, y_exit),
        Point::new(channel_x, y_enter),
        Point::new(cr.center().x, y_enter),
        Point::new(cr.center().x, cr.top()),
    ])
}

#[allow(clippy::too_many_arguments)]
fn route_parent_edge(
    graph: &Graph,
    _analysis: &Analysis,
    plan: &CompPlan,
    _options: &FamilyTreeOptions,
    vert: &Vertical,
    parent: NodeId,
    family: NodeId,
    min_x: f64,
    max_x: f64,
    in_comp: &[bool],
) -> Vec<Point> {
    let pr = graph.nodes[parent].rect();
    let fr = graph.nodes[family].rect();
    let fb = plan.gen[family];
    let pg = plan.gen[parent];
    let placement = plan
        .placement
        .get(&family)
        .copied()
        .unwrap_or(Placement::Below);

    let same_band_horizontal = || -> Option<Vec<Point>> {
        let lo = pr.top().max(fr.top());
        let hi = pr.bottom().min(fr.bottom());
        let y = if hi > lo + 1e-9 {
            (lo + hi) * 0.5
        } else {
            fr.center().y
        };
        let (start, end) = if pr.center().x < fr.center().x {
            (Point::new(pr.right(), y), Point::new(fr.left(), y))
        } else {
            (Point::new(pr.left(), y), Point::new(fr.right(), y))
        };
        let route = vec![start, end];
        if route_is_clear(graph, &route, parent, family, in_comp) {
            return Some(route);
        }
        // Blocked: drop below the band, move horizontally in the free lane and
        // come back up into the family's bottom border.
        let lane = vert.band_bottom[fb] + 1.0;
        let fallback = clean_route(vec![
            Point::new(pr.center().x, pr.bottom()),
            Point::new(pr.center().x, lane),
            Point::new(fr.center().x, lane),
            Point::new(fr.center().x, fr.bottom()),
        ]);
        Some(fallback)
    };

    match placement {
        Placement::InlineBetween => same_band_horizontal().unwrap_or_default(),
        Placement::Attached(anchor) => {
            if parent == anchor {
                same_band_horizontal().unwrap_or_default()
            } else {
                // Older parent in an earlier generation: orthogonal lane above
                // the family's band, or a side channel when it is not adjacent.
                if fb >= 1 && pg == fb - 1 {
                    let prev_bottom = match vert.below_row[pg] {
                        Some((_, b)) => b.max(vert.band_bottom[pg]),
                        None => vert.band_bottom[pg],
                    };
                    let ly = lane_y(prev_bottom, vert.band_top[fb], family);
                    let route = clean_route(vec![
                        Point::new(pr.center().x, pr.bottom()),
                        Point::new(pr.center().x, ly),
                        Point::new(fr.center().x, ly),
                        Point::new(fr.center().x, fr.top()),
                    ]);
                    if route_is_clear(graph, &route, parent, family, in_comp) {
                        route
                    } else {
                        side_channel_route(
                            graph,
                            parent,
                            family,
                            pg,
                            vert.band_top[fb] - 1.0,
                            vert,
                            min_x,
                            max_x,
                        )
                    }
                } else {
                    let prev_bottom = if fb >= 1 {
                        match vert.below_row[fb - 1] {
                            Some((_, b)) => b.max(vert.band_bottom[fb - 1]),
                            None => vert.band_bottom[fb - 1],
                        }
                    } else {
                        vert.band_top[0] - 1.0
                    };
                    let enter_y = (vert.band_top[fb] - 1.0).max(prev_bottom + 0.25);
                    side_channel_route(graph, parent, family, pg, enter_y, vert, min_x, max_x)
                }
            }
        }
        Placement::Below => {
            let row_top = vert.below_row[fb].map(|(t, _)| t).unwrap_or(fr.top());
            if pg == fb {
                // Both parents (or the single parent) are in the band directly
                // above the family row: drop to a lane in the gap and merge
                // into the family's top border.
                let lane = (vert.band_bottom[fb] + row_top) * 0.5;
                let route = clean_route(vec![
                    Point::new(pr.center().x, pr.bottom()),
                    Point::new(pr.center().x, lane),
                    Point::new(fr.center().x, lane),
                    Point::new(fr.center().x, fr.top()),
                ]);
                if route_is_clear(graph, &route, parent, family, in_comp) {
                    route
                } else {
                    let enter_y = (vert.band_bottom[fb] + row_top) * 0.5;
                    side_channel_route(graph, parent, family, pg, enter_y, vert, min_x, max_x)
                }
            } else {
                let enter_y = (vert.band_bottom[fb] + row_top) * 0.5;
                side_channel_route(graph, parent, family, pg, enter_y, vert, min_x, max_x)
            }
        }
        Placement::Parentless => Vec::new(),
    }
}

// ---------------------------------------------------------------------------
// Component arrangement
// ---------------------------------------------------------------------------

fn rect_gap_ok(a: &Rect, b: &Rect, gap: f64) -> bool {
    // True when b is not within `gap` of a (i.e. they are separated by at
    // least `gap` along at least one axis).
    let dx = (b.left() - a.right()).max(a.left() - b.right());
    let dy = (b.top() - a.bottom()).max(a.top() - b.bottom());
    dx >= gap - 1e-9 || dy >= gap - 1e-9
}

fn rects_clear(a: &Rect, placed: &[Rect], gap: f64) -> bool {
    placed.iter().all(|b| rect_gap_ok(a, b, gap))
}

/// Compute the translation offset for every component for the requested
/// component style.  Returns a vector parallel to `bboxes`.
fn arrange_components(bboxes: &[Rect], options: &FamilyTreeOptions) -> Vec<Point> {
    let count = bboxes.len();
    let gap = options.component_distance.max(0.0);
    let aspect =
        if options.component_aspect_ratio.is_finite() && options.component_aspect_ratio > 0.0 {
            options.component_aspect_ratio
        } else {
            1.0
        };
    let mut targets: Vec<Point> = vec![Point::ZERO; count];
    if count == 0 {
        return targets;
    }
    match options.component_style {
        ComponentStyle::SingleRow => {
            let mut cursor = 0.0;
            for (i, b) in bboxes.iter().enumerate() {
                targets[i] = Point::new(cursor, 0.0);
                cursor += b.width + gap;
            }
        }
        ComponentStyle::SingleColumn => {
            let mut cursor = 0.0;
            for (i, b) in bboxes.iter().enumerate() {
                targets[i] = Point::new(0.0, cursor);
                cursor += b.height + gap;
            }
        }
        ComponentStyle::NoArrangement => {
            // Keep the existing left-to-right order in a single row; there is
            // no meaningful previous component arrangement after a from-scratch
            // layout, so a row is the deterministic neutral choice.
            let mut cursor = 0.0;
            for (i, b) in bboxes.iter().enumerate() {
                targets[i] = Point::new(cursor, 0.0);
                cursor += b.width + gap;
            }
        }
        ComponentStyle::MultipleRows => {
            let area: f64 = bboxes
                .iter()
                .map(|b| (b.width + gap) * (b.height + gap))
                .sum();
            let max_w = bboxes.iter().map(|b| b.width).fold(0.0f64, f64::max);
            let target_w = (area * aspect).sqrt().max(max_w).max(1.0);
            let mut x = 0.0;
            let mut y = 0.0;
            let mut row_h = 0.0f64;
            let mut row_has = false;
            for (i, b) in bboxes.iter().enumerate() {
                if row_has && x > 0.0 && x + b.width > target_w {
                    x = 0.0;
                    y += row_h + gap;
                    row_h = 0.0;
                }
                targets[i] = Point::new(x, y);
                x += b.width + gap;
                row_h = row_h.max(b.height);
                row_has = true;
            }
        }
        ComponentStyle::PackedRectangle | ComponentStyle::CompactRectangle => {
            // Shelf packing by decreasing height.  (CompactRectangle uses the
            // same shelves; gaps inside components are not reused.)
            let area: f64 = bboxes
                .iter()
                .map(|b| (b.width + gap) * (b.height + gap))
                .sum();
            let max_w = bboxes.iter().map(|b| b.width).fold(0.0f64, f64::max);
            let target_w = (area * aspect).sqrt().max(max_w).max(1.0);
            let mut order: Vec<usize> = (0..count).collect();
            order.sort_by(|&a, &b| {
                bboxes[b]
                    .height
                    .partial_cmp(&bboxes[a].height)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(
                        bboxes[b]
                            .area()
                            .partial_cmp(&bboxes[a].area())
                            .unwrap_or(std::cmp::Ordering::Equal),
                    )
                    .then(a.cmp(&b))
            });
            let mut x = 0.0;
            let mut y = 0.0;
            let mut row_h = 0.0f64;
            let mut row_has = false;
            for &i in &order {
                let b = &bboxes[i];
                if row_has && x > 0.0 && x + b.width > target_w {
                    x = 0.0;
                    y += row_h + gap;
                    row_h = 0.0;
                }
                targets[i] = Point::new(x, y);
                x += b.width + gap;
                row_h = row_h.max(b.height);
                row_has = true;
            }
        }
        ComponentStyle::PackedCircle | ComponentStyle::CompactCircle => {
            // Greedy spiral placement: place larger components first, then
            // walk an outward spiral of candidate centres until a free spot is
            // found (maintaining `component_distance` to everything placed).
            let mut order: Vec<usize> = (0..count).collect();
            order.sort_by(|&a, &b| {
                bboxes[b]
                    .area()
                    .partial_cmp(&bboxes[a].area())
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.cmp(&b))
            });
            let mut placed: Vec<Rect> = Vec::new();
            let step = 12.0f64;
            for &i in &order {
                let b = &bboxes[i];
                let mut found = false;
                for ring in 0..=600usize {
                    let r = ring as f64 * step;
                    let samples = if ring == 0 {
                        1
                    } else {
                        ((2.0 * std::f64::consts::PI * r) / step).ceil() as usize
                    }
                    .max(8);
                    for k in 0..samples {
                        let angle = 2.0 * std::f64::consts::PI * (k as f64) / (samples as f64);
                        // Anchor the component's top-left so that its centre is
                        // at the spiral point.
                        let cx = r * angle.cos();
                        let cy = r * angle.sin();
                        let cand =
                            Rect::new(cx - b.width * 0.5, cy - b.height * 0.5, b.width, b.height);
                        if rects_clear(&cand, &placed, gap) {
                            targets[i] = Point::new(cand.x, cand.y);
                            placed.push(cand);
                            found = true;
                            break;
                        }
                    }
                    if found {
                        break;
                    }
                }
                if !found {
                    let max_y = placed.iter().map(|r| r.bottom()).fold(0.0f64, f64::max);
                    let cand = Rect::new(0.0, max_y + gap, b.width, b.height);
                    targets[i] = Point::new(cand.x, cand.y);
                    placed.push(cand);
                }
            }
        }
    }
    // Convert target top-left corners into translation deltas.
    (0..count)
        .map(|i| Point::new(targets[i].x - bboxes[i].x, targets[i].y - bboxes[i].y))
        .collect()
}

fn translate_component(graph: &mut Graph, comp: &[NodeId], delta: Point) {
    if !delta.is_finite() || (delta.x == 0.0 && delta.y == 0.0) {
        return;
    }
    let set: BTreeSet<NodeId> = comp.iter().copied().collect();
    for &node in comp {
        graph.nodes[node].center += delta;
    }
    for edge in &mut graph.edges {
        if set.contains(&edge.source) && set.contains(&edge.target) {
            for p in &mut edge.route {
                *p += delta;
            }
            for label in &mut edge.labels {
                if let Some(p) = &mut label.position {
                    *p += delta;
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Component layout driver
// ---------------------------------------------------------------------------

fn layout_component(
    graph: &mut Graph,
    analysis: &Analysis,
    comp: &[NodeId],
    options: &LayoutOptions,
) -> LayoutResult<Rect> {
    let ft = &options.family_tree;
    let plan = build_comp_plan(analysis, comp, graph, ft)?;
    let sex_target = sex_target_of(ft.sort_by_sex);
    let ordering = choose_ordering(&plan, graph, ft, sex_target);
    let items = ordering.items;
    if items.iter().all(|b| b.is_empty()) {
        return Ok(graph.bounds_of(comp));
    }
    let x = solve_x(&plan, graph, ft, &items);
    let vert = solve_y(&plan, graph, ft, &items);
    for &node in &plan.nodes {
        graph.nodes[node].center = Point::new(x[node], vert.y[node]);
    }
    route_component_edges(graph, analysis, &plan, ft, &items, &vert);
    Ok(graph.bounds_of(&plan.nodes))
}

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/// Apply Raphit's Family Tree layout to `graph`.
///
/// Returns [`LayoutError::InvalidInput`] when the graph does not satisfy the
/// family-tree prerequisites (same-type edges, more than two parents per
/// family, or a directed parent/family/child cycle).
pub fn layout(graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    let n = graph.nodes.len();
    if n == 0 {
        return Ok(());
    }
    let analysis = analyse(graph, &options.family_tree)?;
    let opts = &options.family_tree;
    let all: Vec<NodeId> = (0..n).collect();
    let components: Vec<Vec<NodeId>> = if opts.separate_components {
        graph.connected_components_in(&all)
    } else {
        vec![all]
    };

    let mut bboxes: Vec<Rect> = Vec::with_capacity(components.len());
    for comp in &components {
        let bbox = layout_component(graph, &analysis, comp, options)?;
        bboxes.push(bbox);
    }
    if opts.separate_components && components.len() > 1 {
        let offsets = arrange_components(&bboxes, opts);
        for (comp, delta) in components.iter().zip(offsets) {
            translate_component(graph, comp, delta);
        }
    }
    // Normalise the drawing so that its top-left bounding-box corner is (0, 0).
    let bounds = graph.all_bounds();
    if bounds.width.is_finite() && bounds.height.is_finite() {
        graph.translate(Point::new(-bounds.x, -bounds.y));
    }
    Ok(())
}
