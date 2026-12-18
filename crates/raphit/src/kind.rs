//! Catalog of Raphit's layout algorithms.
//!
//! `LayoutKind::ALL` lists all 32 algorithms in a stable order, grouped by
//! family. The ids are used by the library, CLI and JSON files; display names
//! and families are presentation metadata for `raphit list` and the docs.

use serde::{Deserialize, Serialize};
use std::fmt;

/// One of Raphit's 32 layout algorithms.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayoutKind {
    Hierarchical,
    Organic,
    OrthogonalClassic,
    OrthogonalUml,
    OrthogonalCompact,
    Circular,
    TreeDirected,
    TreeBalloon,
    Radial,
    CompactDisk,
    SeriesParallel,
    RoutePolyline,
    RouteChannel,
    RouteBus,
    RouteOrthogonal,
    RouteOrganic,
    RouteStraightLine,
    RouteEdgeBundling,
    RouteCurved,
    LabelPlacement,
    Partial,
    Components,
    Random,
    SwimlaneHierarchic,
    SwimlaneOrganic,
    Tabular,
    Flowchart,
    Bpmn,
    Sbgn,
    FamilyTree,
    TreeMap,
    OneClick,
}

impl LayoutKind {
    /// All layouts in their stable catalog order.
    pub const ALL: [LayoutKind; 32] = [
        LayoutKind::Hierarchical,
        LayoutKind::Organic,
        LayoutKind::OrthogonalClassic,
        LayoutKind::OrthogonalUml,
        LayoutKind::OrthogonalCompact,
        LayoutKind::Circular,
        LayoutKind::TreeDirected,
        LayoutKind::TreeBalloon,
        LayoutKind::Radial,
        LayoutKind::CompactDisk,
        LayoutKind::SeriesParallel,
        LayoutKind::RoutePolyline,
        LayoutKind::RouteChannel,
        LayoutKind::RouteBus,
        LayoutKind::RouteOrthogonal,
        LayoutKind::RouteOrganic,
        LayoutKind::RouteStraightLine,
        LayoutKind::RouteEdgeBundling,
        LayoutKind::RouteCurved,
        LayoutKind::LabelPlacement,
        LayoutKind::Partial,
        LayoutKind::Components,
        LayoutKind::Random,
        LayoutKind::SwimlaneHierarchic,
        LayoutKind::SwimlaneOrganic,
        LayoutKind::Tabular,
        LayoutKind::Flowchart,
        LayoutKind::Bpmn,
        LayoutKind::Sbgn,
        LayoutKind::FamilyTree,
        LayoutKind::TreeMap,
        LayoutKind::OneClick,
    ];

    /// Stable snake_case identifier used by the library, CLI and JSON files.
    pub fn id(self) -> &'static str {
        use LayoutKind::*;
        match self {
            Hierarchical => "hierarchical",
            Organic => "organic",
            OrthogonalClassic => "orthogonal_classic",
            OrthogonalUml => "orthogonal_uml",
            OrthogonalCompact => "orthogonal_compact",
            Circular => "circular",
            TreeDirected => "tree_directed",
            TreeBalloon => "tree_balloon",
            Radial => "radial",
            CompactDisk => "compact_disk",
            SeriesParallel => "series_parallel",
            RoutePolyline => "route_polyline",
            RouteChannel => "route_channel",
            RouteBus => "route_bus",
            RouteOrthogonal => "route_orthogonal",
            RouteOrganic => "route_organic",
            RouteStraightLine => "route_straight_line",
            RouteEdgeBundling => "route_edge_bundling",
            RouteCurved => "route_curved",
            LabelPlacement => "label_placement",
            Partial => "partial",
            Components => "components",
            Random => "random",
            SwimlaneHierarchic => "swimlane_hierarchic",
            SwimlaneOrganic => "swimlane_organic",
            Tabular => "tabular",
            Flowchart => "flowchart",
            Bpmn => "bpmn",
            Sbgn => "sbgn",
            FamilyTree => "family_tree",
            TreeMap => "tree_map",
            OneClick => "one_click",
        }
    }

    /// Short human-readable name for `raphit list` and docs.
    pub fn display_name(self) -> &'static str {
        use LayoutKind::*;
        match self {
            Hierarchical => "Hierarchical",
            Organic => "Organic",
            OrthogonalClassic => "Orthogonal Classic",
            OrthogonalUml => "Orthogonal Directed",
            OrthogonalCompact => "Orthogonal Compact",
            Circular => "Circular",
            TreeDirected => "Directed Tree",
            TreeBalloon => "Balloon Tree",
            Radial => "Radial",
            CompactDisk => "Compact Disk",
            SeriesParallel => "Series-Parallel",
            RoutePolyline => "Polyline Routing",
            RouteChannel => "Channel Routing",
            RouteBus => "Bus Routing",
            RouteOrthogonal => "Orthogonal Routing",
            RouteOrganic => "Organic Routing",
            RouteStraightLine => "Straight-Line Routing",
            RouteEdgeBundling => "Edge Bundling",
            RouteCurved => "Curved Routing",
            LabelPlacement => "Label Placement",
            Partial => "Partial Layout",
            Components => "Components",
            Random => "Random",
            SwimlaneHierarchic => "Hierarchical Swimlanes",
            SwimlaneOrganic => "Organic Swimlanes",
            Tabular => "Tabular",
            Flowchart => "Flowchart",
            Bpmn => "BPMN",
            Sbgn => "SBGN",
            FamilyTree => "Family Tree",
            TreeMap => "Tree Map",
            OneClick => "Automatic Layout",
        }
    }

    /// Broad family used to group entries in docs and the gallery.
    pub fn family(self) -> &'static str {
        use LayoutKind::*;
        match self {
            Hierarchical | SeriesParallel => "layered",
            Organic => "organic",
            OrthogonalClassic | OrthogonalUml | OrthogonalCompact => "orthogonal",
            Circular => "circular",
            TreeDirected | TreeBalloon => "tree",
            Radial => "radial",
            CompactDisk => "packing",
            RoutePolyline | RouteChannel | RouteBus | RouteOrthogonal | RouteOrganic
            | RouteStraightLine | RouteEdgeBundling | RouteCurved => "edge-routing",
            LabelPlacement => "labeling",
            Partial => "partial",
            Components => "components",
            Random => "random",
            SwimlaneHierarchic | SwimlaneOrganic | Tabular => "tables",
            Flowchart | Bpmn | Sbgn | FamilyTree => "domain",
            TreeMap => "hierarchy",
            OneClick => "meta",
        }
    }

    pub fn from_id(s: &str) -> Option<Self> {
        let normalized = s.trim().to_ascii_lowercase().replace(['-', ' '], "_");
        for k in Self::ALL {
            if k.id() == normalized {
                return Some(k);
            }
        }
        // Common aliases.
        Some(match normalized.as_str() {
            "classic" | "orthogonal" | "orthogonal_classic" => LayoutKind::OrthogonalClassic,
            "uml" | "uml_style" | "directed_orthogonal" => LayoutKind::OrthogonalUml,
            "compact_orthogonal" => LayoutKind::OrthogonalCompact,
            "directed_tree" | "tree" => LayoutKind::TreeDirected,
            "balloon" => LayoutKind::TreeBalloon,
            "compactdisk" => LayoutKind::CompactDisk,
            "seriesparallel" | "series" => LayoutKind::SeriesParallel,
            "edge_routing_orthogonal" | "orthogonal_router" => LayoutKind::RouteOrthogonal,
            "edge_routing_organic" | "organic_router" => LayoutKind::RouteOrganic,
            "edge_routing_polyline" | "polyline_router" => LayoutKind::RoutePolyline,
            "edge_routing_channel" | "channel_router" => LayoutKind::RouteChannel,
            "edge_routing_bus" | "bus_router" => LayoutKind::RouteBus,
            "edge_routing_straight_line" | "straight_line" => LayoutKind::RouteStraightLine,
            "edge_bundling" => LayoutKind::RouteEdgeBundling,
            "curve_routing" | "curved" => LayoutKind::RouteCurved,
            "label_placement" | "labeling" => LayoutKind::LabelPlacement,
            "selection_partial" => LayoutKind::Partial,
            "component_arrangement" => LayoutKind::Components,
            "swimlane_hierarchic" | "swimlane" => LayoutKind::SwimlaneHierarchic,
            "swimlane_organic" => LayoutKind::SwimlaneOrganic,
            "table" => LayoutKind::Tabular,
            "familytree" => LayoutKind::FamilyTree,
            "treemap" => LayoutKind::TreeMap,
            "oneclick" | "one_click_layout" | "automatic" | "auto_layout" => LayoutKind::OneClick,
            _ => return None,
        })
    }

    pub fn is_edge_router(self) -> bool {
        use LayoutKind::*;
        matches!(
            self,
            RoutePolyline
                | RouteChannel
                | RouteBus
                | RouteOrthogonal
                | RouteOrganic
                | RouteStraightLine
                | RouteEdgeBundling
                | RouteCurved
        )
    }

    /// Entries that position edges (and labels) without arranging nodes.
    pub fn is_postprocessor(self) -> bool {
        self.is_edge_router() || self == LayoutKind::LabelPlacement
    }

    /// Entries that own their hierarchy/table handling and therefore are not
    /// wrapped by the generic recursive group layouter.
    pub fn uses_custom_hierarchy(self) -> bool {
        use LayoutKind::*;
        matches!(
            self,
            Partial
                | SwimlaneHierarchic
                | SwimlaneOrganic
                | Tabular
                | Bpmn
                | Sbgn
                | FamilyTree
                | TreeMap
                | OneClick
        )
    }

    /// Whether the dispatcher rotates the drawing according to
    /// `LayoutOptions::orientation` before invoking the canonical (top-to-
    /// bottom) implementation.  Table-aware layouts and natively radial
    /// layouts handle their own axes or do not use an orientation.
    pub fn honors_orientation(self) -> bool {
        use LayoutKind::*;
        matches!(
            self,
            Hierarchical
                | Organic
                | OrthogonalClassic
                | OrthogonalUml
                | OrthogonalCompact
                | TreeDirected
                | SeriesParallel
                | Flowchart
                | Sbgn
                | FamilyTree
        )
    }

    /// Human-readable one-line summary, used by `list` in the CLI.
    pub fn summary(self) -> &'static str {
        use LayoutKind::*;
        match self {
            Hierarchical => "Layered layout for directed or general graphs",
            Organic => "Force-directed organic layout with overlap removal and clustering",
            OrthogonalClassic => "Orthogonal node placement and edge routing for general graphs",
            OrthogonalUml => "Directed orthogonal layout in UML class-diagram style",
            OrthogonalCompact => "Compact orthogonal placement with cost-based routing",
            Circular => "Circle/disk partition layout with radial partition tree and edge styles",
            TreeDirected => {
                "Tidy layered tree layout (also horizontal-vertical and compact styles)"
            }
            TreeBalloon => "Quasi-radial balloon layout for trees",
            Radial => "Concentric-circle radial layout for general graphs",
            CompactDisk => "Size-aware disk packing minimising the enclosing radius",
            SeriesParallel => "Recursive series/parallel decomposition layout",
            RoutePolyline => "Polyline, orthogonal, octilinear or curved edge router",
            RouteChannel => "Channel-based orthogonal edge router",
            RouteBus => "Orthogonal bus/backbone edge router",
            RouteOrthogonal => "Cost-based orthogonal edge router",
            RouteOrganic => "Force-directed organic edge router avoiding nodes",
            RouteStraightLine => "Straight-line edge router (removes all bends)",
            RouteEdgeBundling => "Force-directed edge bundling",
            RouteCurved => "Bezier curve routing stage for existing polyline routes",
            LabelPlacement => "Automatic node and edge label placement",
            Partial => "Partial layout for selected nodes with fixed remainder",
            Components => "Arrangement of connected components (rows/columns/rectangles/circles)",
            Random => "Random node placement",
            SwimlaneHierarchic => {
                "Hierarchical layout constrained by table/swimlane rows and columns"
            }
            SwimlaneOrganic => "Organic layout constrained by table/swimlane cells",
            Tabular => "Table/grid placement of nodes (auto, fixed, existing table, sketch)",
            Flowchart => "Flowchart-oriented hierarchical layout with decision branch directions",
            Bpmn => "BPMN-aware hierarchical layout for pools, lanes, sequence and message flows",
            Sbgn => "SBGN process graph layout (species/process alternating layers or orthogonal)",
            FamilyTree => "Genealogical family-tree layout for individuals and family nodes",
            TreeMap => "Squarified/slice-and-dice treemap hierarchy layout",
            OneClick => "Heuristic that selects and runs a suitable layout family for the graph",
        }
    }

    pub fn info(self) -> LayoutInfo {
        LayoutInfo {
            id: self.id(),
            name: self.display_name(),
            family: self.family(),
            summary: self.summary(),
        }
    }
}

impl fmt::Display for LayoutKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.id())
    }
}

/// A row for CLI `list` and the documentation.
#[derive(Clone, Debug, Serialize)]
pub struct LayoutInfo {
    pub id: &'static str,
    pub name: &'static str,
    pub family: &'static str,
    pub summary: &'static str,
}

/// Every layout as metadata (for JSON output and docs).
pub fn catalog() -> Vec<LayoutInfo> {
    LayoutKind::ALL.iter().map(|k| k.info()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_has_32_unique_entries() {
        assert_eq!(LayoutKind::ALL.len(), 32);
        let mut ids: Vec<_> = LayoutKind::ALL.iter().map(|k| k.id()).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 32);
        for k in LayoutKind::ALL {
            assert_eq!(LayoutKind::from_id(k.id()), Some(k));
            assert!(!k.display_name().is_empty());
            assert!(!k.family().is_empty());
            assert!(!k.summary().is_empty());
        }
    }

    #[test]
    fn catalog_ids_are_stable() {
        let expected = [
            "hierarchical",
            "organic",
            "orthogonal_classic",
            "orthogonal_uml",
            "orthogonal_compact",
            "circular",
            "tree_directed",
            "tree_balloon",
            "radial",
            "compact_disk",
            "series_parallel",
            "route_polyline",
            "route_channel",
            "route_bus",
            "route_orthogonal",
            "route_organic",
            "route_straight_line",
            "route_edge_bundling",
            "route_curved",
            "label_placement",
            "partial",
            "components",
            "random",
            "swimlane_hierarchic",
            "swimlane_organic",
            "tabular",
            "flowchart",
            "bpmn",
            "sbgn",
            "family_tree",
            "tree_map",
            "one_click",
        ];
        let actual: Vec<_> = LayoutKind::ALL.iter().map(|k| k.id()).collect();
        assert_eq!(actual, expected);
    }
}
