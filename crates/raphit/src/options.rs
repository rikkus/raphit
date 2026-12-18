//! Configuration types for every layout entry.
//!
//! All option types implement [`Default`] and serde deserialization, so both a
//! completely default run and partial JSON overrides are supported.
//! Top-level geometric defaults (`node_distance`, `layer_distance`,
//! `edge_distance`, `component_spacing`) are shared by the specialised option
//! groups; algorithms that expose their own distance fields use those fields
//! first (see field documentation).

use crate::geometry::{Insets, Point};
use crate::graph::{EdgeId, Graph, NodeId};
use crate::rng::DEFAULT_SEED;
use serde::{Deserialize, Serialize};

/// Main layout direction.  "Canonical" layout code always lays out top to
/// bottom; the dispatcher rotates the entire drawing for the other three
/// orientations.  See [`crate::orientation`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Orientation {
    TopToBottom,
    LeftToRight,
    BottomToTop,
    RightToLeft,
}

impl Default for Orientation {
    fn default() -> Self {
        Orientation::TopToBottom
    }
}

impl Orientation {
    pub const ALL: [Orientation; 4] = [
        Orientation::TopToBottom,
        Orientation::LeftToRight,
        Orientation::BottomToTop,
        Orientation::RightToLeft,
    ];

    pub fn id(self) -> &'static str {
        match self {
            Orientation::TopToBottom => "top_to_bottom",
            Orientation::LeftToRight => "left_to_right",
            Orientation::BottomToTop => "bottom_to_top",
            Orientation::RightToLeft => "right_to_left",
        }
    }

    pub fn from_id(s: &str) -> Option<Self> {
        Some(match s {
            "top_to_bottom" | "top-to-bottom" | "ttb" => Orientation::TopToBottom,
            "left_to_right" | "left-to-right" | "ltr" => Orientation::LeftToRight,
            "bottom_to_top" | "bottom-to-top" | "btt" => Orientation::BottomToTop,
            "right_to_left" | "right-to-left" | "rtl" => Orientation::RightToLeft,
            _ => return None,
        })
    }

    /// True for orientations whose main axis is horizontal.
    pub fn is_horizontal(self) -> bool {
        matches!(self, Orientation::LeftToRight | Orientation::RightToLeft)
    }

    pub fn is_vertical(self) -> bool {
        !self.is_horizontal()
    }

    /// Map a point produced in canonical top-to-bottom coordinates to this
    /// physical orientation.
    pub fn from_canonical_point(self, p: Point) -> Point {
        match self {
            Orientation::TopToBottom => p,
            Orientation::BottomToTop => Point::new(p.x, -p.y),
            Orientation::LeftToRight => Point::new(p.y, p.x),
            Orientation::RightToLeft => Point::new(-p.y, p.x),
        }
    }

    /// Inverse of [`Orientation::from_canonical_point`]: map a physical point
    /// into canonical top-to-bottom coordinates.
    pub fn to_canonical_point(self, p: Point) -> Point {
        match self {
            Orientation::TopToBottom => p,
            Orientation::BottomToTop => Point::new(p.x, -p.y),
            Orientation::LeftToRight => Point::new(p.y, p.x),
            Orientation::RightToLeft => Point::new(p.y, -p.x),
        }
    }

    /// Convert a vector (direction / offset) between canonical and physical
    /// coordinates.  Linear maps are their own inverse up to sign, and this
    /// function is identical to the point map.
    pub fn from_canonical_vec(self, v: Point) -> Point {
        self.from_canonical_point(v)
    }

    pub fn to_canonical_vec(self, v: Point) -> Point {
        self.to_canonical_point(v)
    }

    /// Node dimensions in canonical top-to-bottom coordinates when the input
    /// graph is in this physical orientation.
    pub fn to_canonical_size(self, width: f64, height: f64) -> (f64, f64) {
        if self.is_horizontal() {
            (height, width)
        } else {
            (width, height)
        }
    }

    pub fn from_canonical_size(self, width: f64, height: f64) -> (f64, f64) {
        if self.is_horizontal() {
            (height, width)
        } else {
            (width, height)
        }
    }

    pub fn from_canonical_insets(self, insets: Insets) -> Insets {
        match self {
            Orientation::TopToBottom => insets,
            Orientation::BottomToTop => {
                Insets::new(insets.bottom, insets.left, insets.top, insets.right)
            }
            Orientation::LeftToRight | Orientation::RightToLeft => {
                // Rotate the inset frame by 90 degrees.  A reflection (RTL) also
                // swaps left/right in principle, but group insets are padding
                // only; using the same square rotation is sufficient and keeps
                // the box maths symmetric.
                Insets::new(insets.left, insets.bottom, insets.right, insets.top)
            }
        }
    }
}

/// Which nodes/edges an operation acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SelectionMode {
    All,
    SelectedNodes,
    EdgesAtSelectedNodes,
}

impl Default for SelectionMode {
    fn default() -> Self {
        SelectionMode::All
    }
}

/// How node types are derived for layouts that group equal types together.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NodeTypePolicy {
    None,
    DefinedByColor,
    DefinedByLabel,
}

impl Default for NodeTypePolicy {
    fn default() -> Self {
        NodeTypePolicy::None
    }
}

impl NodeTypePolicy {
    /// Stable type key for `node`; `None` when types are disabled or the node
    /// lacks the relevant attribute.
    pub fn key_for(&self, graph: &Graph, node: NodeId) -> Option<String> {
        let n = graph.nodes.get(node)?;
        match self {
            NodeTypePolicy::None => None,
            NodeTypePolicy::DefinedByColor => n.color.as_ref().map(|c| normalize_color(c)),
            NodeTypePolicy::DefinedByLabel => n.labels.first().map(|l| l.text.clone()),
        }
    }

    /// Assign a dense numeric type id to each node.  Nodes lacking a type get
    /// distinct or shared "untyped" values, depending on `unique_untyped`.
    pub fn type_ids(&self, graph: &Graph, unique_untyped: bool) -> Vec<usize> {
        let mut keys: Vec<Option<String>> = (0..graph.nodes.len())
            .map(|n| self.key_for(graph, n))
            .collect();
        let mut map = std::collections::BTreeMap::<String, usize>::new();
        let mut untyped_next = 0usize;
        let mut out = vec![0usize; graph.nodes.len()];
        for (i, key) in keys.iter_mut().enumerate() {
            let id = match key {
                Some(k) => {
                    let n = map.len();
                    *map.entry(k.clone()).or_insert(n)
                }
                None => {
                    if unique_untyped {
                        let v = 100_000 + untyped_next;
                        untyped_next += 1;
                        v
                    } else {
                        0
                    }
                }
            };
            out[i] = id;
        }
        // Compact typed ids after untyped placeholders are not important for
        // equality checks; use a second pass for deterministic small numbers.
        let mut remap = std::collections::BTreeMap::new();
        let mut compact = 0usize;
        for v in &mut out {
            let id = *remap.entry(*v).or_insert_with(|| {
                let c = compact;
                compact += 1;
                c
            });
            *v = id;
        }
        out
    }
}

pub fn normalize_color(c: &str) -> String {
    let c = c.trim().to_ascii_lowercase();
    // Accept #rrggbb, #aarrggbb (alpha first) and #rrggbbaa; compare on RGB.
    let hex = c.trim_start_matches('#');
    match hex.len() {
        8 => {
            // GraphML often stores alpha first (#FFFFFFE6) and sometimes last;
            // use the six non-FF-ish dominant bytes.  When the last two
            // are FF, drop them; when the first two are FF, drop them.
            if hex.ends_with("ff") {
                format!("#{}", &hex[..6])
            } else if hex.starts_with("ff") {
                format!("#{}", &hex[2..])
            } else {
                format!("#{}", &hex[2..8])
            }
        }
        6 => format!("#{hex}"),
        3 => format!(
            "#{}{}{}{}{}{}",
            &hex[0..1],
            &hex[0..1],
            &hex[1..2],
            &hex[1..2],
            &hex[2..3],
            &hex[2..3]
        ),
        _ => c,
    }
}

/// Generic routing style used by several layout families.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoutingStyle {
    Orthogonal,
    Polyline,
    Octilinear,
    Straight,
    Curved,
    Organic,
    Bundled,
}

impl Default for RoutingStyle {
    fn default() -> Self {
        RoutingStyle::Orthogonal
    }
}

/// Layer assignment policy for layered layouts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayerAssignment {
    Optimal,
    Topmost,
    TightTree,
    Bfs,
    FromSketch,
}

impl Default for LayerAssignment {
    fn default() -> Self {
        LayerAssignment::Optimal
    }
}

/// Vertical alignment inside a row/layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Alignment {
    Top,
    Center,
    Bottom,
}

impl Default for Alignment {
    fn default() -> Self {
        Alignment::Center
    }
}

/// Horizontal alignment inside a column/cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HorizontalAlignment {
    Left,
    Center,
    Right,
}

impl Default for HorizontalAlignment {
    fn default() -> Self {
        HorizontalAlignment::Center
    }
}

/// Root selection policy for tree and radial layouts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RootPolicy {
    DirectedRoot,
    CenterRoot,
    WeightedCenterRoot,
    SelectedRoot,
}

impl Default for RootPolicy {
    fn default() -> Self {
        RootPolicy::DirectedRoot
    }
}

// ---------------------------------------------------------------------------
// Hierarchical
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct HierarchicalOptions {
    /// Routing style for edges.  `Orthogonal` is the default; `Polyline`,
    /// `Octilinear` and `Curved` are also supported.
    pub routing: RoutingStyle,
    /// Layer assignment policy.  `Optimal` implements network-simplex style
    /// edge-length minimisation; `Topmost` is longest-path layering.
    pub layer_assignment: LayerAssignment,
    /// Try to mirror symmetric drawings around the vertical axis.
    pub symmetric_placement: bool,
    /// Lay out disconnected components independently and then pack them.
    pub layout_components_separately: bool,
    /// How independently laid-out components are packed.
    pub component_arrangement: ComponentStyle,
    /// Route edges that go against the main flow around the outside.
    pub backloop_routing: bool,
    /// Group outgoing/incoming edges of the same node into shared buses where
    /// possible.
    pub automatic_edge_grouping: bool,
    /// Share vertical trunks for long edges (orthogonal bus-like routing).
    pub automatic_bus_routing: bool,
    /// Honour edge direction for cycle removal and ranking.
    pub consider_edge_direction: bool,
    /// Whether all nodes in a layer are aligned by top, center or bottom.
    pub layer_alignment: Alignment,
    pub min_first_segment_length: f64,
    pub min_last_segment_length: f64,
    pub min_edge_length: f64,
    pub min_edge_distance: f64,
    /// Snap/quantise node coordinates to a grid after layout.
    pub grid: bool,
    pub grid_spacing: f64,
    /// Use initial positions for ordering and, if possible, layer assignment.
    pub from_sketch: bool,
    /// Incremental mode: keep unselected nodes as stable as possible while
    /// integrating selected ones.  Uses `LayoutOptions::selected_nodes`.
    pub incremental: bool,
    /// Restrict layout to selected nodes/edges and keep the rest fixed.
    pub selected_only: bool,
    /// Attempt to straighten chains of degree-2 nodes.
    pub straighten_chains: bool,
    pub consider_node_labels: bool,
    pub edge_labeling: bool,
    pub edge_label_model: EdgeLabelModel,
    /// Number of crossing-minimisation sweeps.  More rounds can improve quality
    /// at the cost of runtime.
    pub crossing_minimization_rounds: usize,
    /// Number of coordinate-assignment iterations.
    pub coordinate_iterations: usize,
    /// Randomisation rounds for the ordering; deterministic for a fixed seed.
    pub randomization_rounds: usize,
}

impl Default for HierarchicalOptions {
    fn default() -> Self {
        Self {
            routing: RoutingStyle::Orthogonal,
            layer_assignment: LayerAssignment::Optimal,
            symmetric_placement: true,
            layout_components_separately: true,
            component_arrangement: ComponentStyle::PackedRectangle,
            backloop_routing: true,
            automatic_edge_grouping: false,
            automatic_bus_routing: false,
            consider_edge_direction: true,
            layer_alignment: Alignment::Center,
            min_first_segment_length: 15.0,
            min_last_segment_length: 15.0,
            min_edge_length: 20.0,
            min_edge_distance: 10.0,
            grid: false,
            grid_spacing: 20.0,
            from_sketch: false,
            incremental: false,
            selected_only: false,
            straighten_chains: true,
            consider_node_labels: false,
            edge_labeling: false,
            edge_label_model: EdgeLabelModel::Free,
            crossing_minimization_rounds: 8,
            coordinate_iterations: 12,
            randomization_rounds: 2,
        }
    }
}

// ---------------------------------------------------------------------------
// Organic
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct OrganicOptions {
    /// Number of force-directed iterations.
    pub iterations: usize,
    /// Natural spring length (border-to-border preference is derived from it).
    pub preferred_edge_length: f64,
    /// Allow nodes to overlap instead of applying overlap removal.
    pub allow_overlaps: bool,
    /// Route edges around nodes after node placement.
    pub avoid_node_edge_overlaps: bool,
    /// 0.0 = airy, 1.0 = compact.
    pub compactness: f64,
    /// Apply a light natural-clustering force to nodes of the same type and to
    /// densely connected groups.
    pub natural_clustering: bool,
    /// 0..1 quality/time trade-off.  Higher values use more iterations and
    /// longer cooling schedules.
    pub quality: f64,
    /// Initial positions influence the result (rotate/reflect initial sketch).
    pub from_sketch: bool,
    /// Restrict to selected nodes, leaving other nodes fixed.
    pub selected_only: bool,
    /// Lay out disconnected components separately and pack them.
    pub separate_components: bool,
    /// Strength of type/cluster attraction (0..1).
    pub clustering_strength: f64,
    /// Weak force towards the origin/centroid that keeps the drawing compact.
    pub gravity: f64,
    /// Use initial route/bends as a hint for post-layout edge routing.
    pub use_existing_bends: bool,
}

impl Default for OrganicOptions {
    fn default() -> Self {
        Self {
            iterations: 350,
            preferred_edge_length: 120.0,
            allow_overlaps: false,
            avoid_node_edge_overlaps: true,
            compactness: 0.55,
            natural_clustering: true,
            quality: 0.7,
            from_sketch: false,
            selected_only: false,
            separate_components: true,
            clustering_strength: 0.35,
            gravity: 0.04,
            use_existing_bends: false,
        }
    }
}

// ---------------------------------------------------------------------------
// Orthogonal
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OrthogonalLayoutStyle {
    Normal,
    Mixed,
    BoxNodes,
    UniformNodes,
    FixedBoxNodes,
    FixedMixed,
}

impl Default for OrthogonalLayoutStyle {
    fn default() -> Self {
        OrthogonalLayoutStyle::Normal
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CompactPlacement {
    Rows,
    PackedCompactRectangle,
}

impl Default for CompactPlacement {
    fn default() -> Self {
        CompactPlacement::PackedCompactRectangle
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SubstructureStyle {
    None,
    Layered,
    Compact,
    WrappedNodesAtTurns,
    WrappedBendsAtTurns,
    CircularNodesAtCorners,
    CircularBendsAtCorners,
}

impl Default for SubstructureStyle {
    fn default() -> Self {
        SubstructureStyle::None
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct OrthogonalOptions {
    /// Routing style used for the edges produced by the orthogonal layout.
    pub routing: RoutingStyle,
    /// Node-size / placement style for the classic layout.
    pub style: OrthogonalLayoutStyle,
    /// Enables grid-aligned node placement and grid routing.
    pub grid: bool,
    pub grid_spacing: f64,
    /// Align degree-one nodes with their single neighbour.
    pub align_degree_one_nodes: bool,
    /// Distribute ports uniformly around a node instead of grouping by
    /// direction.
    pub uniform_port_assignment: bool,
    pub min_first_segment_length: f64,
    pub min_last_segment_length: f64,
    pub min_segment_length: f64,
    /// Interpret current node positions as an ordering/placement sketch.
    pub from_sketch: bool,
    /// Align chains straight and lay out cycles/star-like trees as rectangular
    /// substructures where enabled.
    pub use_substructures: bool,
    pub tree_style: SubstructureStyle,
    pub chain_style: SubstructureStyle,
    pub cycle_style: SubstructureStyle,
    pub min_tree_size: usize,
    pub min_chain_size: usize,
    pub min_cycle_size: usize,
    /// Compact orthogonal layout: choose rows or compact rectangle packing for
    /// the initial node placement.
    pub compact_placement: CompactPlacement,
    pub use_view_aspect_ratio: bool,
    /// Width / height target for the packed rectangle.
    pub aspect_ratio: f64,
    /// Use the high-quality shortest-path router; false uses a faster pattern
    /// router.
    pub path_finding_high_quality: bool,
    /// Route all edges (not only those incident to selected nodes).
    pub route_all_edges: bool,
    pub bend_cost: f64,
    pub node_overlap_cost: f64,
    pub edge_crossing_cost: f64,
    /// 0 = space driven, 1 = center driven.
    pub space_driven_ratio: f64,
    /// Used by the UML-style/directed variant: only treat edges with a target
    /// arrow as directed when ranking.
    pub directed_only: bool,
    /// Route edges leaving the same node as a bus in the UML-style variant.
    pub automatic_edge_grouping: bool,
    /// Draw all nodes with uniform boxes (helper for box styles).
    pub uniform_box_size: f64,
}

impl Default for OrthogonalOptions {
    fn default() -> Self {
        Self {
            routing: RoutingStyle::Orthogonal,
            style: OrthogonalLayoutStyle::Normal,
            grid: false,
            grid_spacing: 20.0,
            align_degree_one_nodes: true,
            uniform_port_assignment: true,
            min_first_segment_length: 15.0,
            min_last_segment_length: 15.0,
            min_segment_length: 20.0,
            from_sketch: false,
            use_substructures: true,
            tree_style: SubstructureStyle::Layered,
            chain_style: SubstructureStyle::WrappedNodesAtTurns,
            cycle_style: SubstructureStyle::CircularNodesAtCorners,
            min_tree_size: 4,
            min_chain_size: 3,
            min_cycle_size: 3,
            compact_placement: CompactPlacement::PackedCompactRectangle,
            use_view_aspect_ratio: false,
            aspect_ratio: 1.5,
            path_finding_high_quality: true,
            route_all_edges: true,
            bend_cost: 1.0,
            node_overlap_cost: 100.0,
            edge_crossing_cost: 3.0,
            space_driven_ratio: 0.5,
            directed_only: true,
            automatic_edge_grouping: false,
            uniform_box_size: 40.0,
        }
    }
}

// ---------------------------------------------------------------------------
// Circular
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CircularPartition {
    SingleCycle,
    BccCompact,
    BccIsolated,
    CustomGroups,
}

impl Default for CircularPartition {
    fn default() -> Self {
        CircularPartition::SingleCycle
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CircularPartitionStyle {
    Circle,
    Disk,
    OrganicDisk,
    CompactDisk,
}

impl Default for CircularPartitionStyle {
    fn default() -> Self {
        CircularPartitionStyle::Circle
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeCurveStyle {
    Straight,
    Curved,
    CurvedOnCircle,
}

impl Default for EdgeCurveStyle {
    fn default() -> Self {
        EdgeCurveStyle::Straight
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CircularEdgeRouting {
    Interior,
    Automatic,
    Exterior,
    SelectedExterior,
}

impl Default for CircularEdgeRouting {
    fn default() -> Self {
        CircularEdgeRouting::Automatic
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct CircularOptions {
    pub partition: CircularPartition,
    pub partition_style: CircularPartitionStyle,
    pub auto_radius: bool,
    /// Radius used when `auto_radius` is false.
    pub fixed_radius: f64,
    /// Minimum gap between node borders on the perimeter; falls back to
    /// `LayoutOptions::node_distance` when left at the default sentinel.
    pub min_node_distance: f64,
    pub edge_style_interior: EdgeCurveStyle,
    pub edge_style_inter: EdgeCurveStyle,
    pub edge_style_circle: EdgeCurveStyle,
    pub edge_routing: CircularEdgeRouting,
    pub edge_to_edge_distance: f64,
    pub circle_distance: f64,
    pub preferred_angle_degrees: f64,
    pub curve_length: f64,
    /// 0..1 smoothness for curved edge paths.
    pub smoothness: f64,
    pub enable_edge_bundling: bool,
    pub bundling_strength: f64,
    pub from_sketch: bool,
    pub selected_only: bool,
    /// Gap between partition circles/tree nodes.
    pub partition_spacing: f64,
    /// Minimum edge length between nodes in different partitions.
    pub min_tree_edge_length: f64,
    /// Maximum allowed deviation from the radial direction for tree edges.
    pub max_deviation_angle: f64,
    pub allow_overlaps: bool,
    pub place_children_common_radius: bool,
    /// Preferred child wedge (degrees) for the partition tree.
    pub preferred_child_wedge_degrees: f64,
    pub compactness_factor: f64,
}

impl Default for CircularOptions {
    fn default() -> Self {
        Self {
            partition: CircularPartition::SingleCycle,
            partition_style: CircularPartitionStyle::Circle,
            auto_radius: true,
            fixed_radius: 200.0,
            min_node_distance: -1.0,
            edge_style_interior: EdgeCurveStyle::Straight,
            edge_style_inter: EdgeCurveStyle::Curved,
            edge_style_circle: EdgeCurveStyle::Straight,
            edge_routing: CircularEdgeRouting::Automatic,
            edge_to_edge_distance: 8.0,
            circle_distance: 20.0,
            preferred_angle_degrees: 20.0,
            curve_length: 30.0,
            smoothness: 0.5,
            enable_edge_bundling: false,
            bundling_strength: 0.5,
            from_sketch: false,
            selected_only: false,
            partition_spacing: 60.0,
            min_tree_edge_length: 80.0,
            max_deviation_angle: 90.0,
            allow_overlaps: false,
            place_children_common_radius: true,
            preferred_child_wedge_degrees: 180.0,
            compactness_factor: 1.0,
        }
    }
}

// ---------------------------------------------------------------------------
// Tree / balloon / radial
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TreeLayoutStyle {
    Directed,
    HorizontalVertical,
    Compact,
    Balloon,
}

impl Default for TreeLayoutStyle {
    fn default() -> Self {
        TreeLayoutStyle::Directed
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChildPlacement {
    SiblingsInSameLayer,
    AllLeavesSameLayer,
    LeavesStacked,
    LeavesStackedLeft,
    LeavesStackedRight,
}

impl Default for ChildPlacement {
    fn default() -> Self {
        ChildPlacement::SiblingsInSameLayer
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortStyle {
    NodeCentered,
    BorderCentered,
    BorderDistributed,
    ConsiderPortConstraints,
}

impl Default for PortStyle {
    fn default() -> Self {
        PortStyle::BorderCentered
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NodeLabelingStyle {
    None,
    Horizontal,
    RayLikeLeaves,
    ConsiderPosition,
}

impl Default for NodeLabelingStyle {
    fn default() -> Self {
        NodeLabelingStyle::None
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct TreeOptions {
    /// `Directed` is the standard directed tree style.  The same engine also
    /// offers Horizontal-Vertical and Compact styles.
    pub style: TreeLayoutStyle,
    pub root_policy: RootPolicy,
    /// Routing for non-tree edges.
    pub routing: RoutingStyle,
    pub min_first_segment_length: f64,
    pub min_last_segment_length: f64,
    pub port_style: PortStyle,
    pub consider_node_labels: bool,
    pub consider_edge_labels: bool,
    /// Orthogonal bus-like edge routing for a directed tree.
    pub orthogonal_edge_routing: bool,
    pub edge_bus_alignment: Alignment,
    /// Alignment of same-layer children: top/center/bottom borders.
    pub child_alignment: Alignment,
    pub child_placement: ChildPlacement,
    pub enforce_global_layering: bool,
    /// Preserve the initial sibling order (by initial x coordinate).
    pub from_sketch: bool,
    pub act_on_selection_only: bool,
    pub bundling_strength: f64,
    pub horizontal_spacing: f64,
    pub vertical_spacing: f64,
    pub use_aspect_ratio: bool,
    /// Preferred width / height for the Compact style.
    pub compact_aspect_ratio: f64,
    pub allow_multi_parent: bool,
    pub allow_overlaps: bool,
}

impl Default for TreeOptions {
    fn default() -> Self {
        Self {
            style: TreeLayoutStyle::Directed,
            root_policy: RootPolicy::DirectedRoot,
            routing: RoutingStyle::Straight,
            min_first_segment_length: 15.0,
            min_last_segment_length: 15.0,
            port_style: PortStyle::BorderCentered,
            consider_node_labels: false,
            consider_edge_labels: false,
            orthogonal_edge_routing: false,
            edge_bus_alignment: Alignment::Center,
            child_alignment: Alignment::Center,
            child_placement: ChildPlacement::SiblingsInSameLayer,
            enforce_global_layering: false,
            from_sketch: true,
            act_on_selection_only: false,
            bundling_strength: 0.5,
            horizontal_spacing: 20.0,
            vertical_spacing: 20.0,
            use_aspect_ratio: false,
            compact_aspect_ratio: 1.0,
            allow_multi_parent: true,
            allow_overlaps: false,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct BalloonOptions {
    pub root_policy: RootPolicy,
    /// Routing style for non-tree edges.
    pub routing: RoutingStyle,
    pub bundling_strength: f64,
    /// Angular range reserved for a node's children, in degrees (1..359).
    pub preferred_child_wedge_degrees: f64,
    /// Angular range reserved around the root, in degrees (1..360).
    pub preferred_root_wedge_degrees: f64,
    pub minimal_edge_length: f64,
    /// Higher values push children further apart.
    pub compactness_factor: f64,
    pub allow_overlaps: bool,
    pub from_sketch: bool,
    pub place_children_interleaved: bool,
    pub straighten_chains: bool,
    pub node_labeling: NodeLabelingStyle,
    pub place_edge_labels: bool,
    pub act_on_selection_only: bool,
}

impl Default for BalloonOptions {
    fn default() -> Self {
        Self {
            root_policy: RootPolicy::DirectedRoot,
            routing: RoutingStyle::Organic,
            bundling_strength: 0.5,
            preferred_child_wedge_degrees: 120.0,
            preferred_root_wedge_degrees: 360.0,
            minimal_edge_length: 80.0,
            compactness_factor: 1.0,
            allow_overlaps: false,
            from_sketch: false,
            place_children_interleaved: false,
            straighten_chains: false,
            node_labeling: NodeLabelingStyle::None,
            place_edge_labels: false,
            act_on_selection_only: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CenterPolicy {
    Directed,
    Centrality,
    WeightedCentrality,
    SelectedNodes,
}

impl Default for CenterPolicy {
    fn default() -> Self {
        CenterPolicy::Directed
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadialCircleAssignment {
    DistanceFromCenter,
    Hierarchic,
    Dendrogram,
}

impl Default for RadialCircleAssignment {
    fn default() -> Self {
        RadialCircleAssignment::DistanceFromCenter
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadialRouting {
    Straight,
    Arc,
    Bundled,
    Curved,
    RadialPolyline,
}

impl Default for RadialRouting {
    fn default() -> Self {
        RadialRouting::Straight
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RadialOptions {
    pub center_policy: CenterPolicy,
    pub circle_assignment: RadialCircleAssignment,
    pub min_sector_distance: f64,
    pub min_circle_distance: f64,
    pub min_node_distance: f64,
    pub min_edge_distance: f64,
    /// Max angular range for the children of one node, in degrees.
    pub max_child_sector_degrees: f64,
    pub routing: RadialRouting,
    pub edge_smoothness: f64,
    pub bundling_strength: f64,
    pub from_sketch: bool,
    pub selected_only: bool,
    pub allow_overlaps: bool,
}

impl Default for RadialOptions {
    fn default() -> Self {
        Self {
            center_policy: CenterPolicy::Directed,
            circle_assignment: RadialCircleAssignment::DistanceFromCenter,
            min_sector_distance: 20.0,
            min_circle_distance: 80.0,
            min_node_distance: 20.0,
            min_edge_distance: 10.0,
            max_child_sector_degrees: 180.0,
            routing: RadialRouting::Straight,
            edge_smoothness: 0.5,
            bundling_strength: 0.5,
            from_sketch: false,
            selected_only: false,
            allow_overlaps: false,
        }
    }
}

// ---------------------------------------------------------------------------
// Compact disk / series-parallel
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct CompactDiskOptions {
    pub from_sketch: bool,
    /// Minimum border-to-border distance between nodes.
    pub min_node_distance: f64,
    pub allow_overlaps: bool,
    pub max_iterations: usize,
    /// Clearance kept between the outermost node border and the disk boundary.
    pub padding: f64,
}

impl Default for CompactDiskOptions {
    fn default() -> Self {
        Self {
            from_sketch: false,
            min_node_distance: 20.0,
            allow_overlaps: false,
            max_iterations: 400,
            padding: 16.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SeriesParallelPortStyle {
    Centered,
    Distributed,
}

impl Default for SeriesParallelPortStyle {
    fn default() -> Self {
        SeriesParallelPortStyle::Centered
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SeriesParallelOptions {
    pub vertical_alignment: Alignment,
    pub from_sketch: bool,
    pub node_edge_distance: f64,
    pub edge_edge_distance: f64,
    pub consider_node_labels: bool,
    pub place_edge_labels: bool,
    pub port_style: SeriesParallelPortStyle,
    pub min_first_segment_length: f64,
    pub min_last_segment_length: f64,
    pub min_edge_length: f64,
    pub routing: RoutingStyle,
    pub octilinear_segment_length: f64,
    pub min_polyline_distance: f64,
    pub min_slope: f64,
    pub route_edges_in_flow: bool,
    /// If true, fall back to the generic hierarchical layout for non-series-
    /// parallel input instead of returning `LayoutError::NotSeriesParallel`.
    pub fallback_to_hierarchical: bool,
}

impl Default for SeriesParallelOptions {
    fn default() -> Self {
        Self {
            vertical_alignment: Alignment::Center,
            from_sketch: false,
            node_edge_distance: 15.0,
            edge_edge_distance: 10.0,
            consider_node_labels: false,
            place_edge_labels: false,
            port_style: SeriesParallelPortStyle::Centered,
            min_first_segment_length: 15.0,
            min_last_segment_length: 15.0,
            min_edge_length: 20.0,
            routing: RoutingStyle::Orthogonal,
            octilinear_segment_length: 20.0,
            min_polyline_distance: 15.0,
            min_slope: 0.1,
            route_edges_in_flow: true,
            fallback_to_hierarchical: false,
        }
    }
}

// ---------------------------------------------------------------------------
// Edge routing, labeling, partial, components, random, tabular
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoutingScope {
    AllEdges,
    SelectedEdges,
    EdgesAtSelectedNodes,
    BusesWithSelectedEdges,
    BusesAdjacentSelectedNodes,
}

impl Default for RoutingScope {
    fn default() -> Self {
        RoutingScope::AllEdges
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MonotonicRestriction {
    None,
    Horizontal,
    Vertical,
    Both,
}

impl Default for MonotonicRestriction {
    fn default() -> Self {
        MonotonicRestriction::None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BusMembership {
    None,
    SingleBus,
    DefinedByColor,
    DefinedByLabel,
    DefinedByConnectedComponents,
}

impl Default for BusMembership {
    fn default() -> Self {
        BusMembership::None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PolylineRouting {
    Polyline,
    Orthogonal,
    Octilinear,
    Curved,
}

impl Default for PolylineRouting {
    fn default() -> Self {
        PolylineRouting::Polyline
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoutingOptimization {
    Balanced,
    MinimizeBends,
    MinimizeCrossings,
}

impl Default for RoutingOptimization {
    fn default() -> Self {
        RoutingOptimization::Balanced
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChannelPathFinding {
    HighQuality,
    HighPerformance,
}

impl Default for ChannelPathFinding {
    fn default() -> Self {
        ChannelPathFinding::HighQuality
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurveConnectionStyle {
    Default,
    Organic,
}

impl Default for CurveConnectionStyle {
    fn default() -> Self {
        CurveConnectionStyle::Default
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RoutingOptions {
    pub scope: RoutingScope,
    pub min_edge_distance: f64,
    pub min_node_distance: f64,
    pub use_custom_node_distance: bool,
    pub custom_node_distance: f64,
    /// Extra distance an edge keeps from the border of its endpoint nodes.
    pub min_edge_to_endpoint_border_distance: f64,
    pub grid: bool,
    pub grid_spacing: f64,
    pub monotonic: MonotonicRestriction,
    pub enforce_monotonic: bool,
    /// 0 = space driven, 1 = center driven.
    pub prefer_center: f64,
    pub bend_cost: f64,
    pub crossing_cost: f64,
    pub node_overlap_cost: f64,
    pub local_crossing_minimization: bool,
    pub reroute_crossing_edges: bool,
    pub use_existing_bends: bool,
    pub route_only_necessary: bool,
    pub route_through_existing_bends: bool,
    pub bus_membership: BusMembership,
    pub preferred_segment_count: usize,
    pub min_segment_length: f64,
    pub min_bus_connections: usize,
    pub bundling_strength: f64,
    pub bundling_quality: f64,
    pub smoothness: f64,
    pub curve_tension: f64,
    pub curve_connection: CurveConnectionStyle,
    pub u_turn_symmetry: f64,
    pub optimization: RoutingOptimization,
    pub polyline_routing: PolylineRouting,
    pub first_segment_length: f64,
    pub last_segment_length: f64,
    pub octilinear_segment_length: f64,
    pub consider_node_labels: bool,
    pub place_edge_labels: bool,
    pub enable_rerouting: bool,
    pub channel_path_finding: ChannelPathFinding,
}

impl Default for RoutingOptions {
    fn default() -> Self {
        Self {
            scope: RoutingScope::AllEdges,
            min_edge_distance: 12.0,
            min_node_distance: 12.0,
            use_custom_node_distance: false,
            custom_node_distance: 12.0,
            min_edge_to_endpoint_border_distance: 0.0,
            grid: false,
            grid_spacing: 20.0,
            monotonic: MonotonicRestriction::None,
            enforce_monotonic: false,
            prefer_center: 0.5,
            bend_cost: 1.0,
            crossing_cost: 1.5,
            node_overlap_cost: 100.0,
            local_crossing_minimization: true,
            reroute_crossing_edges: false,
            use_existing_bends: false,
            route_only_necessary: false,
            route_through_existing_bends: false,
            bus_membership: BusMembership::None,
            preferred_segment_count: 4,
            min_segment_length: 20.0,
            min_bus_connections: 2,
            bundling_strength: 0.5,
            bundling_quality: 0.5,
            smoothness: 0.5,
            curve_tension: 0.5,
            curve_connection: CurveConnectionStyle::Default,
            u_turn_symmetry: 0.5,
            optimization: RoutingOptimization::Balanced,
            polyline_routing: PolylineRouting::Polyline,
            first_segment_length: 15.0,
            last_segment_length: 15.0,
            octilinear_segment_length: 20.0,
            consider_node_labels: false,
            place_edge_labels: false,
            enable_rerouting: true,
            channel_path_finding: ChannelPathFinding::HighQuality,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LabelOptimizationStrategy {
    None,
    Balanced,
    EdgeOverlap,
    NodeOverlap,
    LabelOverlap,
}

impl Default for LabelOptimizationStrategy {
    fn default() -> Self {
        LabelOptimizationStrategy::Balanced
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeLabelModel {
    Free,
    Best,
    AsIs,
    CenterSlider,
    SideSlider,
    Centered,
    ThreePos,
    TwoPos,
}

impl Default for EdgeLabelModel {
    fn default() -> Self {
        EdgeLabelModel::Free
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct LabelOptions {
    pub place_node_labels: bool,
    pub place_edge_labels: bool,
    pub selected_only: bool,
    pub consider_invisible: bool,
    pub use_optimization: bool,
    pub optimization_strategy: LabelOptimizationStrategy,
    pub allow_node_overlaps: bool,
    pub allow_edge_overlaps: bool,
    pub use_postprocessing: bool,
    pub edge_label_model: EdgeLabelModel,
    /// Rotate edge labels to follow their associated edge segment.
    pub auto_rotate: bool,
}

impl Default for LabelOptions {
    fn default() -> Self {
        Self {
            place_node_labels: true,
            place_edge_labels: true,
            selected_only: false,
            consider_invisible: false,
            use_optimization: false,
            optimization_strategy: LabelOptimizationStrategy::Balanced,
            allow_node_overlaps: false,
            allow_edge_overlaps: true,
            use_postprocessing: false,
            edge_label_model: EdgeLabelModel::Best,
            auto_rotate: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PartialRouting {
    AutoDetect,
    StraightLine,
    Polyline,
    Orthogonal,
    Organic,
}

impl Default for PartialRouting {
    fn default() -> Self {
        PartialRouting::AutoDetect
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PartialPlacement {
    ConnectedNodesAsUnit,
    EachNodeSeparately,
    Clustering,
    AllNodesAsUnit,
}

impl Default for PartialPlacement {
    fn default() -> Self {
        PartialPlacement::ConnectedNodesAsUnit
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UnitLayout {
    Hierarchical,
    Organic,
    Circular,
    Orthogonal,
    AsIs,
}

impl Default for UnitLayout {
    fn default() -> Self {
        UnitLayout::Hierarchical
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PreferredPlacement {
    CloseToNeighbors,
    CloseToInitialPosition,
}

impl Default for PreferredPlacement {
    fn default() -> Self {
        PreferredPlacement::CloseToNeighbors
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PartialOrientation {
    AutoDetect,
    TopToBottom,
    LeftToRight,
    BottomToTop,
    RightToLeft,
    None,
}

impl Default for PartialOrientation {
    fn default() -> Self {
        PartialOrientation::AutoDetect
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PartialCriteria {
    Selection,
    ElementColor,
}

impl Default for PartialCriteria {
    fn default() -> Self {
        PartialCriteria::Selection
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct PartialOptions {
    pub edge_routing: PartialRouting,
    pub placement_strategy: PartialPlacement,
    pub unit_layout: UnitLayout,
    pub preferred_placement: PreferredPlacement,
    pub minimal_node_distance: f64,
    pub orientation: PartialOrientation,
    pub align_nodes: bool,
    pub consider_edge_direction: bool,
    pub criteria: PartialCriteria,
    pub criteria_color: Option<String>,
}

impl Default for PartialOptions {
    fn default() -> Self {
        Self {
            edge_routing: PartialRouting::AutoDetect,
            placement_strategy: PartialPlacement::ConnectedNodesAsUnit,
            unit_layout: UnitLayout::Hierarchical,
            preferred_placement: PreferredPlacement::CloseToNeighbors,
            minimal_node_distance: 30.0,
            orientation: PartialOrientation::AutoDetect,
            align_nodes: true,
            consider_edge_direction: false,
            criteria: PartialCriteria::Selection,
            criteria_color: None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComponentStyle {
    NoArrangement,
    MultipleRows,
    SingleRow,
    SingleColumn,
    PackedRectangle,
    CompactRectangle,
    PackedCircle,
    CompactCircle,
}

impl Default for ComponentStyle {
    fn default() -> Self {
        ComponentStyle::PackedRectangle
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ComponentOptions {
    pub style: ComponentStyle,
    pub remove_overlaps: bool,
    pub from_sketch: bool,
    pub use_screen_aspect_ratio: bool,
    /// Width / height ratio used by rectangular packings.
    pub aspect_ratio: f64,
    pub inter_component_spacing: f64,
    pub grid: bool,
    pub grid_spacing: f64,
}

impl Default for ComponentOptions {
    fn default() -> Self {
        Self {
            style: ComponentStyle::PackedRectangle,
            remove_overlaps: true,
            from_sketch: false,
            use_screen_aspect_ratio: false,
            aspect_ratio: 1.5,
            inter_component_spacing: 40.0,
            grid: false,
            grid_spacing: 20.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RandomOptions {
    /// Explicit drawing area width.  None derives an area from the graph.
    pub width: Option<f64>,
    pub height: Option<f64>,
    pub origin: Option<Point>,
    /// Used when width/height are not given.
    pub aspect_ratio: f64,
    pub selected_only: bool,
    /// If false, nodes are placed on a jittered grid without overlaps.
    pub allow_overlaps: bool,
}

impl Default for RandomOptions {
    fn default() -> Self {
        Self {
            width: None,
            height: None,
            origin: None,
            aspect_ratio: 1.5,
            selected_only: false,
            allow_overlaps: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TabularMode {
    AutoSize,
    SingleRow,
    SingleColumn,
    FixedSize,
    ExistingTable,
    FromSketch,
}

impl Default for TabularMode {
    fn default() -> Self {
        TabularMode::AutoSize
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct TabularOptions {
    pub mode: TabularMode,
    /// Used for `FixedSize`.  Zero means "derive automatically".
    pub row_count: usize,
    pub column_count: usize,
    pub vertical_alignment: Alignment,
    pub horizontal_alignment: HorizontalAlignment,
    pub consider_node_labels: bool,
    pub consider_edges: bool,
    pub cell_inset: f64,
    pub min_row_height: f64,
    pub min_column_width: f64,
}

impl Default for TabularOptions {
    fn default() -> Self {
        Self {
            mode: TabularMode::AutoSize,
            row_count: 0,
            column_count: 0,
            vertical_alignment: Alignment::Center,
            horizontal_alignment: HorizontalAlignment::Center,
            consider_node_labels: false,
            consider_edges: false,
            cell_inset: 10.0,
            min_row_height: 40.0,
            min_column_width: 80.0,
        }
    }
}

// ---------------------------------------------------------------------------
// Swimlanes / flowchart / BPMN / SBGN / family tree / tree map
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SwimlaneOptions {
    pub min_insets: f64,
    pub compact_swimlanes: bool,
    pub min_node_distance: f64,
    pub preferred_edge_length: f64,
    pub iterations: usize,
    pub layer_assignment: LayerAssignment,
    pub routing: RoutingStyle,
    pub from_sketch: bool,
    pub selected_only: bool,
    pub consider_node_labels: bool,
    pub allow_overlaps: bool,
}

impl Default for SwimlaneOptions {
    fn default() -> Self {
        Self {
            min_insets: 12.0,
            compact_swimlanes: true,
            min_node_distance: 20.0,
            preferred_edge_length: 90.0,
            iterations: 320,
            layer_assignment: LayerAssignment::Optimal,
            routing: RoutingStyle::Orthogonal,
            from_sketch: false,
            selected_only: false,
            consider_node_labels: false,
            allow_overlaps: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BranchDirection {
    DirectionWithTheFlow,
    DirectionFlatwise,
    DirectionLeftInFlow,
    DirectionRightInFlow,
    DirectionUndefined,
}

impl Default for BranchDirection {
    fn default() -> Self {
        BranchDirection::DirectionWithTheFlow
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InEdgeGrouping {
    All,
    Optimized,
    None,
}

impl Default for InEdgeGrouping {
    fn default() -> Self {
        InEdgeGrouping::Optimized
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct FlowchartOptions {
    pub positive_branch_label: String,
    pub negative_branch_label: String,
    pub positive_branch_direction: BranchDirection,
    pub negative_branch_direction: BranchDirection,
    pub in_edge_grouping: InEdgeGrouping,
    pub allow_flatwise_edges: bool,
    pub minimum_node_distance: f64,
    pub minimum_edge_distance: f64,
    pub minimum_pool_distance: f64,
    pub lane_insets: f64,
}

impl Default for FlowchartOptions {
    fn default() -> Self {
        Self {
            positive_branch_label: "Yes".to_string(),
            negative_branch_label: "No".to_string(),
            positive_branch_direction: BranchDirection::DirectionWithTheFlow,
            negative_branch_direction: BranchDirection::DirectionFlatwise,
            in_edge_grouping: InEdgeGrouping::Optimized,
            allow_flatwise_edges: true,
            minimum_node_distance: 30.0,
            minimum_edge_distance: 15.0,
            minimum_pool_distance: 30.0,
            lane_insets: 15.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BpmnLayoutMode {
    FullLayout,
    RouteSelectedEdges,
    IntegrateSelectedElements,
    UseDrawingAsSketch,
}

impl Default for BpmnLayoutMode {
    fn default() -> Self {
        BpmnLayoutMode::FullLayout
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct BpmnOptions {
    pub mode: BpmnLayoutMode,
    /// True chooses Left-to-Right for lane tables and Top-to-Bottom otherwise.
    pub automatic_orientation: bool,
    pub minimum_node_distance: f64,
    pub minimum_edge_distance: f64,
    pub minimum_pool_distance: f64,
    pub lane_border_inset: f64,
}

impl Default for BpmnOptions {
    fn default() -> Self {
        Self {
            mode: BpmnLayoutMode::FullLayout,
            automatic_orientation: true,
            minimum_node_distance: 30.0,
            minimum_edge_distance: 15.0,
            minimum_pool_distance: 30.0,
            lane_border_inset: 15.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SbgnOptions {
    /// Use the classic orthogonal layout style instead of the hierarchical
    /// style.
    pub use_orthogonal_style: bool,
    pub minimum_node_distance: f64,
    pub minimum_first_segment_length: f64,
    pub minimum_last_segment_length: f64,
    pub fix_content_of_complexes: bool,
}

impl Default for SbgnOptions {
    fn default() -> Self {
        Self {
            use_orthogonal_style: false,
            minimum_node_distance: 30.0,
            minimum_first_segment_length: 15.0,
            minimum_last_segment_length: 15.0,
            fix_content_of_complexes: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FamilySortOrder {
    DoNotSort,
    FemalePreferLeft,
    FemaleAlwaysLeft,
    MalePreferLeft,
    MaleAlwaysLeft,
}

impl Default for FamilySortOrder {
    fn default() -> Self {
        FamilySortOrder::DoNotSort
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct FamilyTreeOptions {
    pub family_color: String,
    pub male_color: String,
    pub female_color: String,
    pub single_direct_below: bool,
    pub families_always_below: bool,
    pub node_alignment: Alignment,
    pub sort_by_sex: FamilySortOrder,
    pub distance_between_partners: f64,
    pub distance_between_siblings: f64,
    pub family_offset: f64,
    pub distance_between_generations: f64,
    pub segment_before_branch: f64,
    pub segment_after_branch: f64,
    pub separate_components: bool,
    pub component_distance: f64,
    pub component_style: ComponentStyle,
    pub component_aspect_ratio: f64,
}

impl Default for FamilyTreeOptions {
    fn default() -> Self {
        Self {
            family_color: "#000000".to_string(),
            male_color: "#ffcc99".to_string(),
            female_color: "#ccccff".to_string(),
            single_direct_below: true,
            families_always_below: false,
            node_alignment: Alignment::Top,
            sort_by_sex: FamilySortOrder::DoNotSort,
            distance_between_partners: 40.0,
            distance_between_siblings: 40.0,
            family_offset: 10.0,
            distance_between_generations: 40.0,
            segment_before_branch: 40.0,
            segment_after_branch: 20.0,
            separate_components: true,
            component_distance: 40.0,
            component_style: ComponentStyle::MultipleRows,
            component_aspect_ratio: 1.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TreeMapWeight {
    FromCurrentNodeSize,
    FromLabelText,
    Uniform,
}

impl Default for TreeMapWeight {
    fn default() -> Self {
        TreeMapWeight::FromCurrentNodeSize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TreeMapTiling {
    Squarified,
    SliceAndDice,
}

impl Default for TreeMapTiling {
    fn default() -> Self {
        TreeMapTiling::Squarified
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TreeMapOrder {
    DescendingByWeight,
    AscendingByWeight,
}

impl Default for TreeMapOrder {
    fn default() -> Self {
        TreeMapOrder::DescendingByWeight
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TreeMapLeafOrder {
    Trailing,
    Leading,
    Mixed,
}

impl Default for TreeMapLeafOrder {
    fn default() -> Self {
        TreeMapLeafOrder::Trailing
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct TreeMapOptions {
    pub weight_mode: TreeMapWeight,
    pub tiling: TreeMapTiling,
    /// Target width / height ratio for Squarified tiling.
    pub aspect_ratio: f64,
    pub order_policy: TreeMapOrder,
    pub leaf_order: TreeMapLeafOrder,
    pub preferred_width: f64,
    pub preferred_height: f64,
    pub spacing: f64,
    pub minimum_node_width: f64,
    pub minimum_node_height: f64,
    /// Obey group insets when allocating nested rectangles.
    pub obey_insets: bool,
}

impl Default for TreeMapOptions {
    fn default() -> Self {
        Self {
            weight_mode: TreeMapWeight::FromCurrentNodeSize,
            tiling: TreeMapTiling::Squarified,
            aspect_ratio: 1.0,
            order_policy: TreeMapOrder::DescendingByWeight,
            leaf_order: TreeMapLeafOrder::Trailing,
            preferred_width: 600.0,
            preferred_height: 600.0,
            spacing: 5.0,
            minimum_node_width: 10.0,
            minimum_node_height: 10.0,
            obey_insets: true,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct OneClickOptions {
    /// Apply the generic label placement stage after the chosen layout and
    /// before optional routing.
    pub refine_labels: bool,
    /// Route non-orthogonal edge families (straight/organic) with the organic
    /// router if edges cross nodes.
    pub avoid_edge_node_overlaps: bool,
}

impl Default for OneClickOptions {
    fn default() -> Self {
        Self {
            refine_labels: true,
            avoid_edge_node_overlaps: true,
        }
    }
}

/// The complete option set accepted by every entry point.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct LayoutOptions {
    pub seed: u64,
    pub orientation: Orientation,
    /// General node-to-node distance used when a family does not expose a more
    /// specific field.
    pub node_distance: f64,
    /// General layer / rank distance.
    pub layer_distance: f64,
    /// General edge-to-edge margin.
    pub edge_distance: f64,
    /// Gap between independently laid out components.
    pub component_spacing: f64,
    /// Export-side padding; layouts themselves are free to start at any origin.
    pub margin: f64,
    /// Node indices treated as selected (for partial/incremental/scope modes).
    pub selected_nodes: Vec<NodeId>,
    /// Edge indices treated as selected.
    pub selected_edges: Vec<EdgeId>,
    /// Node indices that must remain at their current positions.
    pub fixed_nodes: Vec<NodeId>,
    /// How node types are derived for all algorithms that support them.
    pub node_types: NodeTypePolicy,
    pub hierarchical: HierarchicalOptions,
    pub organic: OrganicOptions,
    pub orthogonal: OrthogonalOptions,
    pub circular: CircularOptions,
    pub tree: TreeOptions,
    pub balloon: BalloonOptions,
    pub radial: RadialOptions,
    pub compact_disk: CompactDiskOptions,
    pub series_parallel: SeriesParallelOptions,
    pub routing: RoutingOptions,
    pub label: LabelOptions,
    pub partial: PartialOptions,
    pub components: ComponentOptions,
    pub random: RandomOptions,
    pub tabular: TabularOptions,
    pub swimlane: SwimlaneOptions,
    pub flowchart: FlowchartOptions,
    pub bpmn: BpmnOptions,
    pub sbgn: SbgnOptions,
    pub family_tree: FamilyTreeOptions,
    pub tree_map: TreeMapOptions,
    pub one_click: OneClickOptions,
}

impl Default for LayoutOptions {
    fn default() -> Self {
        Self {
            seed: DEFAULT_SEED,
            orientation: Orientation::TopToBottom,
            node_distance: 30.0,
            layer_distance: 50.0,
            edge_distance: 15.0,
            component_spacing: 40.0,
            margin: 20.0,
            selected_nodes: Vec::new(),
            selected_edges: Vec::new(),
            fixed_nodes: Vec::new(),
            node_types: NodeTypePolicy::None,
            hierarchical: HierarchicalOptions::default(),
            organic: OrganicOptions::default(),
            orthogonal: OrthogonalOptions::default(),
            circular: CircularOptions::default(),
            tree: TreeOptions::default(),
            balloon: BalloonOptions::default(),
            radial: RadialOptions::default(),
            compact_disk: CompactDiskOptions::default(),
            series_parallel: SeriesParallelOptions::default(),
            routing: RoutingOptions::default(),
            label: LabelOptions::default(),
            partial: PartialOptions::default(),
            components: ComponentOptions::default(),
            random: RandomOptions::default(),
            tabular: TabularOptions::default(),
            swimlane: SwimlaneOptions::default(),
            flowchart: FlowchartOptions::default(),
            bpmn: BpmnOptions::default(),
            sbgn: SbgnOptions::default(),
            family_tree: FamilyTreeOptions::default(),
            tree_map: TreeMapOptions::default(),
            one_click: OneClickOptions::default(),
        }
    }
}

impl LayoutOptions {
    /// Create defaults appropriate for a particular layout entry.
    pub fn for_kind(kind: crate::kind::LayoutKind) -> Self {
        let mut o = Self::default();
        use crate::kind::LayoutKind::*;
        match kind {
            OrthogonalUml => {
                o.orientation = Orientation::TopToBottom;
                o.orthogonal.routing = RoutingStyle::Orthogonal;
                o.orthogonal.align_degree_one_nodes = true;
            }
            OrthogonalCompact => {
                o.orthogonal.compact_placement = CompactPlacement::PackedCompactRectangle;
                o.orthogonal.grid = true;
            }
            TreeDirected => {
                o.tree.style = TreeLayoutStyle::Directed;
            }
            TreeBalloon => {
                o.balloon.routing = RoutingStyle::Organic;
            }
            SeriesParallel => {
                o.series_parallel.routing = RoutingStyle::Orthogonal;
            }
            Bpmn => {
                o.bpmn.automatic_orientation = true;
            }
            TreeMap => {
                o.tree_map.weight_mode = TreeMapWeight::FromCurrentNodeSize;
            }
            OneClick => {}
            _ => {}
        }
        o
    }
}
