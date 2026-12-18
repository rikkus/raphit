//! Edge-routing layouts.
//!
//! Eight edge routers are implemented here.  All of them keep the positions
//! and sizes of nodes unchanged; they only rewrite `Edge::route` for the
//! edges selected by `options.routing.scope` (and, when requested, edge-label
//! positions).  Unprocessed edges and labels are never touched.
//!
//! | Layout | kind | implementation |
//! |---|---|---|
//! | Polyline Routing | `RoutePolyline` | `polyline::route_polyline` |
//! | Channel Routing | `RouteChannel` | `channel::route_channel` |
//! | Bus Routing | `RouteBus` | `bus::route_bus` |
//! | Orthogonal Routing | `RouteOrthogonal` | `orthogonal::route_orthogonal` |
//! | Organic Routing | `RouteOrganic` | `organic::route_organic` |
//! | Straight-Line Routing | `RouteStraightLine` | `straight::route_straight_line` |
//! | Edge Bundling | `RouteEdgeBundling` | `bundling::route_edge_bundling` |
//! | Curved Routing | `RouteCurved` | `curved::route_curved` |

pub mod bundling;
pub mod bus;
pub mod channel;
pub mod common;
pub mod curved;
pub mod grid;
pub mod organic;
pub mod orthogonal;
pub mod polyline;
pub mod ports;
pub mod smooth;
pub mod straight;

use crate::errors::{LayoutError, LayoutResult};
use crate::graph::Graph;
use crate::kind::LayoutKind;
use crate::options::LayoutOptions;

/// Dispatch one of the eight edge-routing layout entries.
pub fn dispatch(kind: LayoutKind, graph: &mut Graph, options: &LayoutOptions) -> LayoutResult<()> {
    use LayoutKind::*;
    match kind {
        RouteOrthogonal => orthogonal::route_orthogonal(graph, options),
        RouteChannel => channel::route_channel(graph, options),
        RouteBus => bus::route_bus(graph, options),
        RoutePolyline => polyline::route_polyline(graph, options),
        RouteOrganic => organic::route_organic(graph, options),
        RouteStraightLine => straight::route_straight_line(graph, options),
        RouteEdgeBundling => bundling::route_edge_bundling(graph, options),
        RouteCurved => curved::route_curved(graph, options),
        other => Err(LayoutError::invalid_options(format!(
            "not an edge-routing entry: {}",
            other.id()
        ))),
    }
}
