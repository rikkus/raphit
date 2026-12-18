//! Whole-graph orientation transforms.
//!
//! Most layout implementations are written once for the canonical top-to-bottom
//! direction.  Before such a layout runs, the dispatcher maps the graph into
//! canonical coordinates; afterwards it maps the result back.  This keeps the
//! orientation logic in one place and avoids subtle per-algorithm sign bugs.
//!
//! The map is:
//!
//! | Orientation   | canonical -> physical | physical -> canonical |
//! |---------------|-----------------------|-----------------------|
//! | TopToBottom   | `(x, y)`              | `(x, y)`              |
//! | BottomToTop   | `(x, -y)`             | `(x, -y)`             |
//! | LeftToRight   | `(y, x)`              | `(y, x)`              |
//! | RightToLeft   | `(-y, x)`             | `(y, -x)`             |
//!
//! For horizontal orientations node widths and heights are swapped, routes and
//! label offsets are transformed consistently, and table rows/columns exchange
//! roles.  The transform is lossless.

use crate::geometry::{Insets, Point};
use crate::graph::Graph;
use crate::options::Orientation;

fn insets_to_canonical(insets: Insets, orientation: Orientation) -> Insets {
    match orientation {
        Orientation::TopToBottom => insets,
        Orientation::BottomToTop => {
            // vertical reflection: physical top becomes canonical bottom
            Insets::new(insets.bottom, insets.left, insets.top, insets.right)
        }
        Orientation::LeftToRight => {
            // reflection across the diagonal: physical top becomes canonical left
            Insets::new(insets.left, insets.top, insets.right, insets.bottom)
        }
        Orientation::RightToLeft => {
            // 90 degree rotation with mirroring: canonical top is physical
            // right, canonical left is physical top, canonical bottom is
            // physical left, canonical right is physical bottom.
            Insets::new(insets.right, insets.top, insets.left, insets.bottom)
        }
    }
}

fn insets_from_canonical(insets: Insets, orientation: Orientation) -> Insets {
    match orientation {
        Orientation::TopToBottom => insets,
        Orientation::BottomToTop => {
            Insets::new(insets.bottom, insets.left, insets.top, insets.right)
        }
        Orientation::LeftToRight => {
            Insets::new(insets.left, insets.top, insets.right, insets.bottom)
        }
        Orientation::RightToLeft => {
            // inverse of the RTL mapping above: physical top = canonical left,
            // physical left = canonical bottom, physical bottom = canonical
            // right, physical right = canonical top.
            Insets::new(insets.left, insets.bottom, insets.right, insets.top)
        }
    }
}

/// Map a graph from physical coordinates in `orientation` into canonical
/// top-to-bottom coordinates.  No-op for `TopToBottom`.
pub fn to_canonical(graph: &mut Graph, orientation: Orientation) {
    if orientation == Orientation::TopToBottom {
        return;
    }
    let horizontal = orientation.is_horizontal();
    for node in &mut graph.nodes {
        node.center = orientation.to_canonical_point(node.center);
        let (w, h) = orientation.to_canonical_size(node.width, node.height);
        node.width = w;
        node.height = h;
        node.group_insets = insets_to_canonical(node.group_insets, orientation);
        for label in &mut node.labels {
            let off = orientation.to_canonical_vec(Point::new(label.dx, label.dy));
            label.dx = off.x;
            label.dy = off.y;
            if horizontal {
                std::mem::swap(&mut label.width, &mut label.height);
            }
        }
        if horizontal {
            std::mem::swap(&mut node.row, &mut node.column);
        }
    }
    for edge in &mut graph.edges {
        for p in &mut edge.route {
            *p = orientation.to_canonical_point(*p);
        }
        for label in &mut edge.labels {
            if let Some(p) = &mut label.position {
                *p = orientation.to_canonical_point(*p);
            }
            if horizontal {
                std::mem::swap(&mut label.width, &mut label.height);
            }
        }
    }
    for table in &mut graph.tables {
        if horizontal {
            std::mem::swap(&mut table.rows, &mut table.columns);
        }
        table.insets = insets_to_canonical(table.insets, orientation);
        for band in &mut table.rows {
            band.inset = insets_to_canonical(band.inset, orientation);
        }
        for band in &mut table.columns {
            band.inset = insets_to_canonical(band.inset, orientation);
        }
    }
}

/// Inverse of [`to_canonical`]: map canonical top-to-bottom coordinates back
/// to the physical orientation.
pub fn from_canonical(graph: &mut Graph, orientation: Orientation) {
    if orientation == Orientation::TopToBottom {
        return;
    }
    let horizontal = orientation.is_horizontal();
    for node in &mut graph.nodes {
        node.center = orientation.from_canonical_point(node.center);
        let (w, h) = orientation.from_canonical_size(node.width, node.height);
        node.width = w;
        node.height = h;
        node.group_insets = insets_from_canonical(node.group_insets, orientation);
        for label in &mut node.labels {
            let off = orientation.from_canonical_vec(Point::new(label.dx, label.dy));
            label.dx = off.x;
            label.dy = off.y;
            if horizontal {
                std::mem::swap(&mut label.width, &mut label.height);
            }
        }
        if horizontal {
            std::mem::swap(&mut node.row, &mut node.column);
        }
    }
    for edge in &mut graph.edges {
        for p in &mut edge.route {
            *p = orientation.from_canonical_point(*p);
        }
        for label in &mut edge.labels {
            if let Some(p) = &mut label.position {
                *p = orientation.from_canonical_point(*p);
            }
            if horizontal {
                std::mem::swap(&mut label.width, &mut label.height);
            }
        }
    }
    for table in &mut graph.tables {
        let horizontal = orientation.is_horizontal();
        if horizontal {
            std::mem::swap(&mut table.rows, &mut table.columns);
        }
        table.insets = insets_from_canonical(table.insets, orientation);
        for band in &mut table.rows {
            band.inset = insets_from_canonical(band.inset, orientation);
        }
        for band in &mut table.columns {
            band.inset = insets_from_canonical(band.inset, orientation);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{Edge, Node};

    #[test]
    fn round_trip_restores_everything() {
        let mut g = Graph::new();
        let group = g.add_node(Node::group("g", Point::new(100.0, 50.0), 300.0, 200.0));
        let mut a = Node::at("a", 95.0, 40.0);
        a.width = 80.0;
        a.height = 30.0;
        a.labels
            .push(crate::graph::NodeLabel::new("A", 20.0, 10.0).with_offset(4.0, -3.0));
        a.parent = Some(group);
        let a = g.add_node(a);
        let b = g.add_node(Node::new("b", Point::new(250.0, 180.0), 60.0, 20.0));
        let mut e = Edge::new(a, b);
        e.route = vec![Point::new(1.0, 2.0), Point::new(30.0, 40.0)];
        e.labels.push(
            crate::graph::EdgeLabel::new("e", 12.0, 8.0).with_position(Point::new(10.0, 20.0)),
        );
        g.add_edge_with(e);
        let mut t = crate::graph::Table::new(group);
        t.rows.push(crate::graph::Band::new("r", 40.0));
        t.columns.push(crate::graph::Band::new("c", 80.0));
        g.add_table(t);
        g.nodes[group].table = Some(0);
        g.nodes[a].table = Some(0);
        g.nodes[a].row = Some(0);
        g.nodes[a].column = Some(0);

        for orientation in Orientation::ALL {
            let original = g.clone();
            to_canonical(&mut g, orientation);
            from_canonical(&mut g, orientation);
            assert_eq!(g, original, "round trip failed for {orientation:?}");
        }
    }

    #[test]
    fn left_to_right_rotates_flow() {
        let mut g = Graph::new();
        g.add_node(Node::at("a", 0.0, 100.0));
        g.add_node(Node::at("b", 10.0, 100.0));
        to_canonical(&mut g, Orientation::LeftToRight);
        // physical x becomes canonical y (flow), physical y becomes canonical x
        assert_eq!(g.nodes[0].center, Point::new(100.0, 0.0));
        assert_eq!(g.nodes[1].center, Point::new(100.0, 10.0));
        from_canonical(&mut g, Orientation::LeftToRight);
        assert_eq!(g.nodes[0].center, Point::new(0.0, 100.0));
    }

    #[test]
    fn right_to_left_flow_direction() {
        let mut g = Graph::new();
        g.add_node(Node::at("a", 100.0, 0.0));
        to_canonical(&mut g, Orientation::RightToLeft);
        assert_eq!(g.nodes[0].center, Point::new(0.0, -100.0));
        from_canonical(&mut g, Orientation::RightToLeft);
        assert_eq!(g.nodes[0].center, Point::new(100.0, 0.0));
    }

    #[test]
    fn insets_map_to_the_geometrically_adjacent_edges() {
        let p = Insets::new(1.0, 2.0, 3.0, 4.0); // top, left, bottom, right
        let mut g = Graph::new();
        let grp = g.add_node(Node::group("g", Point::ZERO, 100.0, 60.0).with_insets(p));
        let _ = grp;
        for (o, expected) in [
            (Orientation::TopToBottom, Insets::new(1.0, 2.0, 3.0, 4.0)),
            // vertical flip: top <-> bottom
            (Orientation::BottomToTop, Insets::new(3.0, 2.0, 1.0, 4.0)),
            // transpose/reflection: top <-> left, bottom <-> right
            (Orientation::LeftToRight, Insets::new(2.0, 1.0, 4.0, 3.0)),
            // RTL rotation: physical right -> canonical top, physical top ->
            // canonical left, physical left -> canonical bottom, physical bottom
            // -> canonical right.
            (Orientation::RightToLeft, Insets::new(4.0, 1.0, 2.0, 3.0)),
        ] {
            let mut g = g.clone();
            to_canonical(&mut g, o);
            assert_eq!(g.nodes[0].group_insets, expected, "insets for {o:?}");
            from_canonical(&mut g, o);
            assert_eq!(g.nodes[0].group_insets, p, "inset roundtrip for {o:?}");
        }
    }
}
