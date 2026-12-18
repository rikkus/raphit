//! # raphit
//!
//! Raphit is a Rust graph-layout library: **32 algorithms** for layered,
//! organic, orthogonal, circular, tree, radial, table-aware and domain-specific
//! drawing, plus edge routing, label placement, partial layout and component
//! arrangement.
//!
//! The catalog in [`LayoutKind`] is Raphit's own; each variant documents the
//! behaviour and options implemented in this crate.  Raphit is an independent
//! project and is not affiliated with any other graph-layout product.
//!
//! ## Quick start
//!
//! ```
//! use raphit::{apply_layout, Graph, LayoutKind, LayoutOptions, Node, Point};
//!
//! let mut g = Graph::new();
//! let a = g.add_node(Node::at("a", 0.0, 0.0));
//! let b = g.add_node(Node::at("b", 0.0, 0.0));
//! let c = g.add_node(Node::at("c", 0.0, 0.0));
//! g.add_edge(a, b);
//! g.add_edge(a, c);
//! g.add_edge(b, c);
//! let report = apply_layout(&mut g, LayoutKind::Hierarchical, &LayoutOptions::default()).unwrap();
//! assert_eq!(report.effective, LayoutKind::Hierarchical);
//! assert!(g.nodes[a].center.y < g.nodes[b].center.y);
//! ```
//!
//! For edge-routing entries nodes keep their positions and only edges (and
//! optionally labels) are rewritten; for node layouts the dispatcher handles
//! orientation, nested groups and component packing automatically (see the
//! individual module docs for what each stage does).
//!
//! ## Conventions
//!
//! * Node positions are centers; `Rect{x,y}` is top-left anchored.
//! * A non-empty `Edge::route` is a full polyline whose first/last points lie
//!   on the source/target node boundary.  An empty route means
//!   center-to-center for generic tools and is replaced by routers.
//! * All randomness is deterministic for a fixed [`LayoutOptions::seed`].
//! * "Canonical" coordinates are top-to-bottom; orientation-sensitive layouts
//!   may assume the dispatcher already applied the orientation transform.
//!   Calling a module function directly does not apply orientation.
//!
//! See `README.md`, `docs/LAYOUTS.md` and `docs/FIDELITY.md` for details.

pub mod errors;
pub mod geometry;
pub mod graph;
pub mod graphml;
pub mod kind;
pub mod layouts;
pub mod options;
pub mod orientation;
pub mod render;
pub mod rng;
pub mod validation;

pub use errors::{LayoutError, LayoutResult};
pub use geometry::{Insets, Point, Rect};
pub use graph::{Band, Edge, EdgeId, EdgeLabel, Graph, Node, NodeId, NodeLabel, Table, TableId};
pub use kind::{catalog, LayoutInfo, LayoutKind};
pub use options::*;
pub use orientation::{from_canonical, to_canonical};
pub use rng::{Rng, DEFAULT_SEED};

use serde::Serialize;

/// Result metadata returned by [`apply_layout`].
#[derive(Clone, Debug, Serialize)]
pub struct LayoutReport {
    /// The layout that was requested.
    pub requested: LayoutKind,
    /// The layout that actually ran.  Differs from `requested` for
    /// [`LayoutKind::OneClick`], where this is the selected family.
    pub effective: LayoutKind,
    /// Non-fatal notes, e.g. fallbacks applied for a malformed special graph.
    pub warnings: Vec<String>,
}

impl LayoutReport {
    pub fn new(kind: LayoutKind) -> Self {
        Self {
            requested: kind,
            effective: kind,
            warnings: Vec::new(),
        }
    }
}

/// Apply any of the 32 Raphit layouts to `graph`.
///
/// The function validates basic graph integrity, dispatches to the requested
/// implementation, and centralises orientation handling.  It does not call
/// [`Graph::sanitize`] silently: an implementation that produced invalid
/// geometry is a bug and should be caught by tests.
pub fn apply_layout(
    graph: &mut Graph,
    kind: LayoutKind,
    options: &LayoutOptions,
) -> LayoutResult<LayoutReport> {
    let data_issues = validation::hierarchy_and_data_issues(graph);
    if !data_issues.is_empty() {
        return Err(LayoutError::invalid_input(format!(
            "graph is malformed before layout: {}",
            data_issues.join("; ")
        )));
    }
    let mut report = LayoutReport::new(kind);

    // One-click chooses a layout and calls back into this function, so avoid
    // wrapping it in orientation/group logic here.
    if kind == LayoutKind::OneClick {
        let chosen = layouts::one_click::layout(graph, options)?;
        report.effective = chosen;
        return Ok(report);
    }

    if kind == LayoutKind::LabelPlacement {
        layouts::label_placement::layout(graph, options)?;
        return Ok(report);
    }

    if kind.is_edge_router() {
        layouts::routing::dispatch(kind, graph, options)?;
        return Ok(report);
    }

    let orientation = if kind.honors_orientation() {
        options.orientation
    } else {
        Orientation::TopToBottom
    };
    if orientation != Orientation::TopToBottom {
        to_canonical(graph, orientation);
    }

    let result = layouts::dispatch_node_layout(graph, kind, options);
    if orientation != Orientation::TopToBottom {
        // Always restore physical coordinates, even if the layout failed.
        from_canonical(graph, orientation);
    }
    result?;

    if graph
        .nodes
        .iter()
        .any(|n| !n.center.is_finite() || n.width <= 0.0 || n.height <= 0.0)
    {
        return Err(LayoutError::numerical(
            "layout produced non-finite or non-positive node geometry",
        ));
    }
    Ok(report)
}

/// Alias for [`apply_layout`].
pub fn layout(
    graph: &mut Graph,
    kind: LayoutKind,
    options: &LayoutOptions,
) -> LayoutResult<LayoutReport> {
    apply_layout(graph, kind, options)
}

/// Convenience: parse a layout id (or alias) and apply it.
pub fn apply_layout_by_id(
    graph: &mut Graph,
    id: &str,
    options: &LayoutOptions,
) -> LayoutResult<LayoutReport> {
    let kind = LayoutKind::from_id(id)
        .ok_or_else(|| LayoutError::invalid_options(format!("unknown layout id: {id}")))?;
    apply_layout(graph, kind, options)
}

/// A quick structural self-check after layout: all node geometry is finite and
/// positive, no unrelated nodes overlap and groups contain their children.
pub fn is_valid_result(graph: &Graph) -> bool {
    validation::is_structurally_clean(graph)
}
