//! Layout implementations, one module per layout family.
//!
//! Modules with orientation-sensitive algorithms operate in canonical
//! top-to-bottom coordinates when invoked through [`crate::apply_layout`].

pub mod balloon;
pub mod bpmn;
pub mod circular;
pub mod compact_disk;
pub mod components;
pub mod family_tree;
pub mod flowchart;
pub mod grouped;
pub mod hierarchical;
pub mod label_placement;
pub mod one_click;
pub mod organic;
pub mod orthogonal;
pub mod partial;
pub mod radial;
pub mod random;
pub mod routing;
pub mod sbgn;
pub mod series_parallel;
pub mod swimlane;
pub mod tabular;
pub mod tree;
pub mod tree_map;

use crate::errors::{LayoutError, LayoutResult};
use crate::graph::Graph;
use crate::kind::LayoutKind;
use crate::options::LayoutOptions;

/// Dispatch a node-layout entry.  Called by [`crate::apply_layout`] after
/// orientation canonicalisation; handles the generic recursive group wrapper.
pub fn dispatch_node_layout(
    graph: &mut Graph,
    kind: LayoutKind,
    options: &LayoutOptions,
) -> LayoutResult<()> {
    use LayoutKind::*;

    // General recursive group support.  Layouts that own their hierarchy
    // (table/swimlane/BPMN/SBGN/family/tree map) handle groups themselves.
    if graph.has_groups() && !kind.uses_custom_hierarchy() {
        return grouped::layout_grouped(graph, kind, options);
    }

    match kind {
        Hierarchical => hierarchical::layout(graph, options),
        Organic => organic::layout(graph, options),
        OrthogonalClassic => orthogonal::layout_classic(graph, options),
        OrthogonalUml => orthogonal::layout_uml(graph, options),
        OrthogonalCompact => orthogonal::layout_compact(graph, options),
        Circular => circular::layout(graph, options),
        TreeDirected => tree::layout(graph, options),
        TreeBalloon => balloon::layout(graph, options),
        Radial => radial::layout(graph, options),
        CompactDisk => compact_disk::layout(graph, options),
        SeriesParallel => series_parallel::layout(graph, options),
        Partial => partial::layout(graph, options),
        Components => components::layout(graph, options),
        Random => random::layout(graph, options),
        SwimlaneHierarchic => swimlane::layout_hierarchic(graph, options),
        SwimlaneOrganic => swimlane::layout_organic(graph, options),
        Tabular => tabular::layout(graph, options),
        Flowchart => flowchart::layout(graph, options),
        Bpmn => bpmn::layout(graph, options),
        Sbgn => sbgn::layout(graph, options),
        FamilyTree => family_tree::layout(graph, options),
        TreeMap => tree_map::layout(graph, options),
        OneClick | LabelPlacement => Err(LayoutError::invalid_options(
            "entry is not a node layout; call apply_layout instead",
        )),
        RoutePolyline | RouteChannel | RouteBus | RouteOrthogonal | RouteOrganic
        | RouteStraightLine | RouteEdgeBundling | RouteCurved => Err(LayoutError::invalid_options(
            "edge router dispatched through node-layout path",
        )),
    }
}

/// Fallback used by the generic group wrapper to invoke the flat core of a
/// layout without re-entering group recursion.
pub(crate) fn dispatch_flat_core(
    graph: &mut Graph,
    kind: LayoutKind,
    options: &LayoutOptions,
) -> LayoutResult<()> {
    use LayoutKind::*;
    match kind {
        Hierarchical => hierarchical::layout(graph, options),
        Organic => organic::layout(graph, options),
        OrthogonalClassic => orthogonal::layout_classic(graph, options),
        OrthogonalUml => orthogonal::layout_uml(graph, options),
        OrthogonalCompact => orthogonal::layout_compact(graph, options),
        Circular => circular::layout(graph, options),
        TreeDirected => tree::layout(graph, options),
        TreeBalloon => balloon::layout(graph, options),
        Radial => radial::layout(graph, options),
        CompactDisk => compact_disk::layout(graph, options),
        SeriesParallel => series_parallel::layout(graph, options),
        Components => components::layout(graph, options),
        Random => random::layout(graph, options),
        Flowchart => flowchart::layout(graph, options),
        _ => Err(LayoutError::invalid_options(format!(
            "layout {} has no generic grouped core",
            kind.id()
        ))),
    }
}
