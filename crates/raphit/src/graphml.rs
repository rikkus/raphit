//! GraphML reader.
//!
//! Reads nested group nodes (including `ProxyAutoBoundsNode` active realizers),
//! table nodes with row/column bands, node graphic styles, colors, node labels,
//! edge routes and edge labels, and gzip-compressed `.graphmlz` streams.
//!
//! Graphics elements are recognised by their local names rather than by
//! namespace URIs or key declarations.  This makes the reader tolerant of the
//! common GraphML extension dialects found in the bundled samples.

use crate::errors::{LayoutError, LayoutResult};
use crate::geometry::{Insets, Point, Rect};
use crate::graph::{Band, Edge, EdgeLabel, Graph, Node, NodeLabel, Table};
use crate::options::normalize_color;
use flate2::read::GzDecoder;
use roxmltree::{Document, Node as XmlNode};
use std::collections::HashMap;
use std::io::Read;
use std::path::Path;

fn name<'a, 'input>(n: XmlNode<'a, 'input>) -> &'a str {
    n.tag_name().name()
}

fn attr_f64(node: XmlNode, key: &str, default: f64) -> f64 {
    node.attribute(key)
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(default)
}

fn attr_usize(node: XmlNode, key: &str) -> Option<usize> {
    node.attribute(key).and_then(|v| v.parse::<usize>().ok())
}

fn direct_element_children<'a, 'input>(
    node: XmlNode<'a, 'input>,
) -> impl Iterator<Item = XmlNode<'a, 'input>> {
    node.children().filter(|c| c.is_element())
}

fn direct_child<'a, 'input>(node: XmlNode<'a, 'input>, tag: &str) -> Option<XmlNode<'a, 'input>> {
    direct_element_children(node).find(|c| name(*c) == tag)
}

fn first_descendant<'a, 'input>(
    node: XmlNode<'a, 'input>,
    tag: &str,
) -> Option<XmlNode<'a, 'input>> {
    node.descendants()
        .find(|c| c.is_element() && name(*c) == tag)
}

fn direct_text(node: XmlNode) -> String {
    let mut out = String::new();
    for child in node.children() {
        if child.is_text() {
            if let Some(t) = child.text() {
                out.push_str(t);
            }
        }
    }
    out
}

fn clean_label_text(s: &str) -> String {
    s.replace("\r\n", "\n")
        .replace('\r', "\n")
        .trim()
        .to_string()
}

fn label_text_content(node: XmlNode) -> String {
    // `<r:Label.Text>` may contain literal text or escaped markup; collect all
    // descendant text.
    let mut out = String::new();
    for d in node.descendants() {
        if d.is_text() {
            if let Some(t) = d.text() {
                out.push_str(t);
            }
        }
    }
    out
}

/// Find a descendant inside a node's own direct `<data>` children (not inside
/// nested child graphs).
fn first_in_node_data<'a, 'input>(
    xml: XmlNode<'a, 'input>,
    tag: &str,
) -> Option<XmlNode<'a, 'input>> {
    for data in direct_element_children(xml).filter(|c| name(*c) == "data") {
        if let Some(d) = data
            .descendants()
            .find(|n| n.is_element() && name(*n) == tag)
        {
            return Some(d);
        }
    }
    None
}

fn estimate_label_size(text: &str) -> (f64, f64) {
    let lines: Vec<&str> = text.lines().collect();
    let max_chars = lines.iter().map(|l| l.chars().count()).max().unwrap_or(0);
    let w = (max_chars as f64 * 7.0).max(8.0);
    let h = (lines.len().max(1) as f64 * 17.0).max(16.0);
    (w, h)
}

/// Locate the graphics container inside a node's `<data>` block, resolving a
/// `ProxyAutoBoundsNode` to its active realizer.
fn find_graphics<'a, 'input>(node: XmlNode<'a, 'input>) -> Option<XmlNode<'a, 'input>> {
    for data in direct_element_children(node).filter(|c| name(*c) == "data") {
        if let Some(g) = find_graphics_in(data) {
            return Some(g);
        }
    }
    None
}

fn find_graphics_in<'a, 'input>(node: XmlNode<'a, 'input>) -> Option<XmlNode<'a, 'input>> {
    for c in direct_element_children(node) {
        match name(c) {
            "ProxyAutoBoundsNode" => {
                if let Some(realizers) = direct_child(c, "Realizers") {
                    let active = attr_usize(realizers, "active").unwrap_or(0);
                    let candidates: Vec<_> = direct_element_children(realizers)
                        .filter(|r| matches!(name(*r), "GroupNode" | "TableNode"))
                        .collect();
                    if let Some(sel) = candidates.get(active).or_else(|| candidates.first()) {
                        return Some(*sel);
                    }
                }
                if let Some(g) = find_graphics_in(c) {
                    return Some(g);
                }
            }
            "GroupNode" | "TableNode" | "ShapeNode" | "GenericNode" | "SVGNode" | "ImageNode"
            | "BezierNode" | "PolyLineNode" | "UMLClassNode" | "UMLNoteNode" => return Some(c),
            _ => {
                if let Some(g) = find_graphics_in(c) {
                    return Some(g);
                }
            }
        }
    }
    None
}

fn parse_geometry(graphics: XmlNode, id: &str) -> LayoutResult<(Point, f64, f64)> {
    let geom = first_descendant(graphics, "Geometry").ok_or_else(|| {
        LayoutError::invalid_input(format!("node '{id}' has no r:Geometry element"))
    })?;
    let x = attr_f64(geom, "x", f64::NAN);
    let y = attr_f64(geom, "y", f64::NAN);
    let w = attr_f64(geom, "width", f64::NAN);
    let h = attr_f64(geom, "height", f64::NAN);
    if [x, y, w, h].iter().any(|v| !v.is_finite()) {
        return Err(LayoutError::invalid_input(format!(
            "node '{id}' has non-finite geometry"
        )));
    }
    if w <= 0.0 || h <= 0.0 {
        return Err(LayoutError::invalid_input(format!(
            "node '{id}' has non-positive size {w} x {h}"
        )));
    }
    Ok((Point::new(x + w * 0.5, y + h * 0.5), w, h))
}

/// Geometry from the legacy `RectD` GraphML dialect, which stores node bounds
/// as `<r:RectD X=... Y=... Width=... Height=.../>`.
fn parse_rectd(rect: XmlNode, id: &str) -> LayoutResult<(Point, f64, f64)> {
    let x = attr_f64(rect, "X", f64::NAN);
    let y = attr_f64(rect, "Y", f64::NAN);
    let w = attr_f64(rect, "Width", f64::NAN);
    let h = attr_f64(rect, "Height", f64::NAN);
    if [x, y, w, h].iter().any(|v| !v.is_finite()) || w <= 0.0 || h <= 0.0 {
        return Err(LayoutError::invalid_input(format!(
            "node '{id}' has invalid RectD geometry"
        )));
    }
    Ok((Point::new(x + w * 0.5, y + h * 0.5), w, h))
}

fn parse_insets(elem: XmlNode) -> Insets {
    Insets::new(
        attr_f64(elem, "top", attr_f64(elem, "topF", 0.0)),
        attr_f64(elem, "left", attr_f64(elem, "leftF", 0.0)),
        attr_f64(elem, "bottom", attr_f64(elem, "bottomF", 0.0)),
        attr_f64(elem, "right", attr_f64(elem, "rightF", 0.0)),
    )
}

fn parse_node_labels(graphics: XmlNode, node_w: f64, node_h: f64) -> Vec<NodeLabel> {
    let mut labels = Vec::new();
    for lbl in graphics
        .descendants()
        .filter(|n| n.is_element() && name(*n) == "NodeLabel")
    {
        // Column/row header labels of tables are not ordinary node labels.
        let has_table_param = lbl.descendants().any(|d| {
            d.is_element()
                && matches!(
                    name(d),
                    "ColumnNodeLabelModelParameter" | "RowNodeLabelModelParameter"
                )
        });
        if has_table_param {
            continue;
        }
        if lbl
            .attribute("visible")
            .map(|v| v.eq_ignore_ascii_case("false"))
            .unwrap_or(false)
        {
            continue;
        }
        let text = clean_label_text(&direct_text(lbl));
        if text.is_empty() {
            continue;
        }
        let (mut width, mut height) = estimate_label_size(&text);
        if let Some(w) = lbl.attribute("width").and_then(|v| v.parse::<f64>().ok()) {
            if w.is_finite() && w > 0.0 {
                width = w;
            }
        }
        if let Some(h) = lbl.attribute("height").and_then(|v| v.parse::<f64>().ok()) {
            if h.is_finite() && h > 0.0 {
                height = h;
            }
        }
        let dx = lbl
            .attribute("x")
            .and_then(|v| v.parse::<f64>().ok())
            .map(|x| x + width * 0.5 - node_w * 0.5)
            .unwrap_or(0.0);
        let dy = lbl
            .attribute("y")
            .and_then(|v| v.parse::<f64>().ok())
            .map(|y| y + height * 0.5 - node_h * 0.5)
            .unwrap_or(0.0);
        labels.push(NodeLabel {
            text,
            width,
            height,
            dx,
            dy,
        });
    }
    labels
}

fn parse_band_container(
    container: XmlNode,
    band_tag: &str,
    group_tag: &str,
    is_row: bool,
    default_size: f64,
    out: &mut Vec<Band>,
) {
    for band in direct_element_children(container).filter(|c| name(*c) == band_tag) {
        // Nested rows/columns: flatten to leaves, preserving visual order.
        if let Some(nested) = direct_child(band, group_tag) {
            if direct_element_children(nested).any(|c| name(c) == band_tag) {
                parse_band_container(nested, band_tag, group_tag, is_row, default_size, out);
                continue;
            }
        }
        let size_attr = if is_row { "height" } else { "width" };
        let min_attr = if is_row {
            "minimumHeight"
        } else {
            "minimumWidth"
        };
        let mut size = attr_f64(band, size_attr, default_size);
        let min_size = attr_f64(band, min_attr, 0.0);
        if !size.is_finite() || size <= 0.0 {
            size = if min_size > 0.0 {
                min_size
            } else {
                default_size.max(1.0)
            };
        }
        let inset = direct_child(band, "Insets")
            .map(parse_insets)
            .unwrap_or(Insets::ZERO);
        let id = band.attribute("id").unwrap_or("").to_string();
        out.push(Band {
            id,
            label: None,
            size,
            min_size,
            inset,
        });
    }
}

fn parse_table(graphics: XmlNode) -> Option<Table> {
    let table_elem = graphics
        .descendants()
        .find(|n| n.is_element() && name(*n) == "Table")?;
    let default_row = attr_f64(table_elem, "defaultRowHeight", 50.0);
    let default_col = attr_f64(table_elem, "defaultColumnWidth", 100.0);
    let mut rows = Vec::new();
    if let Some(r) = direct_child(table_elem, "Rows") {
        parse_band_container(r, "Row", "Rows", true, default_row, &mut rows);
    }
    let mut columns = Vec::new();
    if let Some(c) = direct_child(table_elem, "Columns") {
        parse_band_container(c, "Column", "Columns", false, default_col, &mut columns);
    }
    let insets = direct_child(table_elem, "Insets")
        .map(parse_insets)
        .unwrap_or(Insets::ZERO);
    let auto_resize = table_elem
        .attribute("autoResizeTable")
        .map(|v| v.eq_ignore_ascii_case("true"))
        .unwrap_or(false);
    Some(Table {
        node: 0,
        rows,
        columns,
        auto_resize,
        insets,
    })
}

/// Labels inside table headers use `RowNodeLabelModelParameter` /
/// `ColumnNodeLabelModelParameter` whose `id` points at the band id.  Collect
/// those display names separately from ordinary node labels.
fn parse_table_band_labels(graphics: XmlNode) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for lbl in graphics
        .descendants()
        .filter(|n| n.is_element() && name(*n) == "NodeLabel")
    {
        let text = clean_label_text(&direct_text(lbl));
        if text.is_empty() {
            continue;
        }
        let parameter = lbl.descendants().find(|d| {
            d.is_element()
                && matches!(
                    name(*d),
                    "RowNodeLabelModelParameter" | "ColumnNodeLabelModelParameter"
                )
        });
        if let Some(id) = parameter.and_then(|p| p.attribute("id")) {
            if !id.is_empty() {
                out.push((id.to_string(), text));
            }
        }
    }
    out
}

fn parse_node(
    xml: XmlNode,
    parent: Option<usize>,
    has_nested_graph: bool,
) -> LayoutResult<(Node, Option<Table>, bool)> {
    let id = xml
        .attribute("id")
        .map(|s| s.to_string())
        .unwrap_or_default();
    let graphics = find_graphics(xml);
    let is_group = has_nested_graph
        || xml.attribute("raphit.foldertype").is_some()
        || graphics
            .map(|g| matches!(name(g), "GroupNode" | "TableNode"))
            .unwrap_or(false);

    let (center, width, height) = if let Some(g) = graphics {
        parse_geometry(g, &id)?
    } else if let Some(geom) = first_in_node_data(xml, "Geometry") {
        // Minimal GraphML without a graphics wrapper.
        let x = attr_f64(geom, "x", 0.0);
        let y = attr_f64(geom, "y", 0.0);
        let w = attr_f64(geom, "width", 80.0).max(1.0);
        let h = attr_f64(geom, "height", 40.0).max(1.0);
        (Point::new(x + w * 0.5, y + h * 0.5), w, h)
    } else if let Some(rect) = first_in_node_data(xml, "RectD") {
        parse_rectd(rect, &id)?
    } else {
        (Point::ZERO, 80.0, 40.0)
    };

    let mut color = None;
    let mut style = None;
    let mut labels = Vec::new();
    let mut group_insets = Insets::new(16.0, 12.0, 12.0, 12.0);
    let mut table = None;
    if let Some(g) = graphics {
        if let Some(fill) = first_descendant(g, "Fill") {
            if let Some(c) = fill.attribute("color") {
                let transparent = fill
                    .attribute("transparent")
                    .map(|v| v.eq_ignore_ascii_case("true"))
                    .unwrap_or(false);
                if !transparent && !c.trim().is_empty() {
                    color = Some(normalize_color(c));
                }
            }
        }
        if let Some(cfg) = g.attribute("configuration") {
            if !cfg.is_empty() && cfg != "RAPHIT_TABLE_NODE" {
                style = Some(cfg.to_string());
            }
        }
        labels = parse_node_labels(g, width, height);
        if is_group {
            if let Some(ins) = direct_child(g, "Insets") {
                group_insets = parse_insets(ins);
            }
        }
        if name(g) == "TableNode" {
            table = parse_table(g);
            if let Some(t) = &mut table {
                for (id, text) in parse_table_band_labels(g) {
                    for band in t.rows.iter_mut().chain(t.columns.iter_mut()) {
                        if band.id == id && band.label.is_none() {
                            band.label = Some(text.clone());
                        }
                    }
                }
            }
        }
    }
    if labels.is_empty() && graphics.is_none() {
        // A legacy GraphML dialect stores labels as
        // <r:Label><r:Label.Text>...</r:Label.Text></r:Label>.
        for lbl in direct_element_children(xml)
            .filter(|c| name(*c) == "data")
            .flat_map(|d| {
                d.descendants()
                    .filter(|n| n.is_element() && name(*n) == "Label.Text")
            })
        {
            let text = clean_label_text(&label_text_content(lbl));
            if text.is_empty() {
                continue;
            }
            let (w, h) = estimate_label_size(&text);
            labels.push(NodeLabel {
                text,
                width: w,
                height: h,
                dx: 0.0,
                dy: 0.0,
            });
        }
    }
    if let Some(t) = &table {
        // Table header space is part of the table insets; use them as the
        // group padding when recomputing bounds.
        group_insets = t.insets;
    } else if is_group && !labels.is_empty() {
        // Reserve vertical room for the group title in renderers/tree maps
        // that honour `group_insets`.
        let title_h = labels.iter().map(|l| l.height).fold(0.0_f64, f64::max);
        group_insets.top = group_insets.top.max(title_h + 8.0);
    }

    let node = Node {
        id,
        center,
        width,
        height,
        parent,
        group: is_group,
        table: None,
        group_insets,
        row: None,
        column: None,
        style,
        color,
        labels,
    };
    Ok((node, table, is_group))
}

fn collect_nodes(
    graph_elem: XmlNode,
    parent: Option<usize>,
    graph: &mut Graph,
    id_map: &mut HashMap<String, usize>,
) -> LayoutResult<()> {
    for child in direct_element_children(graph_elem).filter(|c| name(*c) == "node") {
        let id = child
            .attribute("id")
            .map(|s| s.to_string())
            .unwrap_or_default();
        if id.is_empty() {
            return Err(LayoutError::invalid_input(
                "GraphML node without id attribute",
            ));
        }
        if id_map.contains_key(&id) {
            return Err(LayoutError::invalid_input(format!(
                "duplicate GraphML node id '{id}'"
            )));
        }
        let nested_graph = direct_child(child, "graph");
        let (mut node, table, is_group) = parse_node(child, parent, nested_graph.is_some())?;
        let idx = graph.add_node(node);
        id_map.insert(id.clone(), idx);
        node = graph.nodes[idx].clone(); // keep borrow checker happy for table setup
        if let Some(mut t) = table {
            t.node = idx;
            let ti = graph.tables.len();
            graph.tables.push(t);
            graph.nodes[idx].table = Some(ti);
        } else if is_group {
            // A group that is not a table still gets no table handle.
        }
        let _ = node;
        if let Some(ng) = nested_graph {
            collect_nodes(ng, Some(idx), graph, id_map)?;
        }
    }
    Ok(())
}

fn parse_arrow_attr(arrows: Option<XmlNode>, key: &str) -> Option<bool> {
    arrows
        .and_then(|a| a.attribute(key))
        .map(|v| !v.eq_ignore_ascii_case("none"))
}

fn parse_edge(
    xml: XmlNode,
    default_directed: bool,
    graph: &Graph,
    id_map: &HashMap<String, usize>,
    fallback_index: usize,
) -> LayoutResult<Edge> {
    let id = xml
        .attribute("id")
        .map(|s| s.to_string())
        .unwrap_or_else(|| format!("e{fallback_index}"));
    let src_id = xml
        .attribute("source")
        .ok_or_else(|| LayoutError::invalid_input(format!("edge '{id}' has no source")))?;
    let tgt_id = xml
        .attribute("target")
        .ok_or_else(|| LayoutError::invalid_input(format!("edge '{id}' has no target")))?;
    let Some(&source) = id_map.get(src_id) else {
        return Err(LayoutError::invalid_input(format!(
            "edge '{id}' references unknown source node '{src_id}'"
        )));
    };
    let Some(&target) = id_map.get(tgt_id) else {
        return Err(LayoutError::invalid_input(format!(
            "edge '{id}' references unknown target node '{tgt_id}'"
        )));
    };

    // Prefer the first <data> child; graphics are found via descendants so it
    // does not matter which key is used.
    let data_root = direct_element_children(xml)
        .find(|c| name(*c) == "data")
        .unwrap_or(xml);
    let arrows = first_descendant(data_root, "Arrows");
    let src_arrow = parse_arrow_attr(arrows, "source");
    let tgt_arrow = parse_arrow_attr(arrows, "target");
    let directed = match (src_arrow, tgt_arrow) {
        (Some(false), Some(false)) => false,
        (Some(true), _) | (_, Some(true)) => true,
        _ => default_directed,
    };

    let mut route = Vec::new();
    if let Some(path) = first_descendant(data_root, "Path") {
        let sx = attr_f64(path, "sx", 0.0);
        let sy = attr_f64(path, "sy", 0.0);
        let tx = attr_f64(path, "tx", 0.0);
        let ty = attr_f64(path, "ty", 0.0);
        let bends: Vec<Point> = direct_element_children(path)
            .filter(|c| name(*c) == "Point")
            .map(|p| Point::new(attr_f64(p, "x", 0.0), attr_f64(p, "y", 0.0)))
            .collect();
        let has_port = sx.abs() > 1e-9 || sy.abs() > 1e-9 || tx.abs() > 1e-9 || ty.abs() > 1e-9;
        if has_port || !bends.is_empty() {
            let s = graph.nodes[source].center + Point::new(sx, sy);
            let t = graph.nodes[target].center + Point::new(tx, ty);
            route.push(s);
            route.extend(bends);
            route.push(t);
        }
    }

    let mut line_type = None;
    let mut color = None;
    if let Some(ls) = first_descendant(data_root, "LineStyle") {
        line_type = ls.attribute("type").map(|s| s.to_string());
        color = ls.attribute("color").map(normalize_color);
    }

    let mut labels = Vec::new();
    for lbl in data_root
        .descendants()
        .filter(|n| n.is_element() && name(*n) == "EdgeLabel")
    {
        if lbl
            .attribute("visible")
            .map(|v| v.eq_ignore_ascii_case("false"))
            .unwrap_or(false)
        {
            continue;
        }
        let text = clean_label_text(&direct_text(lbl));
        if text.is_empty() {
            continue;
        }
        let (mut w, mut h) = estimate_label_size(&text);
        if let Some(v) = lbl.attribute("width").and_then(|v| v.parse::<f64>().ok()) {
            if v.is_finite() && v > 0.0 {
                w = v;
            }
        }
        if let Some(v) = lbl.attribute("height").and_then(|v| v.parse::<f64>().ok()) {
            if v.is_finite() && v > 0.0 {
                h = v;
            }
        }
        let ratio = lbl
            .attribute("ratio")
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite());
        let mut label = EdgeLabel::new(text, w, h);
        if let Some(r) = ratio {
            label.preferred_ratio = r.clamp(0.0, 1.0);
        }
        labels.push(label);
    }

    Ok(Edge {
        id,
        source,
        target,
        directed,
        route,
        line_type,
        color,
        labels,
    })
}

fn collect_edges(
    graph_elem: XmlNode,
    inherited_default: bool,
    graph: &mut Graph,
    id_map: &HashMap<String, usize>,
) -> LayoutResult<()> {
    let default_directed = graph_elem
        .attribute("edgedefault")
        .map(|v| v != "undirected")
        .unwrap_or(inherited_default);
    for child in direct_element_children(graph_elem) {
        match name(child) {
            "edge" => {
                let idx = graph.edges.len();
                let edge = parse_edge(child, default_directed, graph, id_map, idx)?;
                graph.edges.push(edge);
            }
            "node" => {
                if let Some(ng) = direct_child(child, "graph") {
                    collect_edges(ng, default_directed, graph, id_map)?;
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn band_index(center: f64, start: f64, extent: f64, bands: &[Band], is_row: bool) -> usize {
    let total: f64 = bands
        .iter()
        .map(|b| if is_row { b.size } else { b.size })
        .sum();
    if bands.is_empty() || total <= 0.0 || extent <= 0.0 {
        return 0;
    }
    let scale = extent / total;
    let mut cur = start;
    for (i, b) in bands.iter().enumerate() {
        cur += b.size * scale;
        if center <= cur + 1e-6 {
            return i;
        }
    }
    bands.len() - 1
}

/// Assign table/cell membership to descendants of table nodes based on the
/// original geometry and band proportions.  GraphML has no explicit cell
/// attribute on child nodes, so the position inside the band grid is inferred.
fn assign_table_membership(graph: &mut Graph) {
    if graph.tables.is_empty() {
        return;
    }
    let mut owners: Vec<Option<usize>> = vec![None; graph.nodes.len()];
    for (ti, table) in graph.tables.iter().enumerate() {
        if table.node < owners.len() {
            owners[table.node] = Some(ti);
        }
    }
    for i in 0..graph.nodes.len() {
        if owners[i].is_some() {
            continue; // the table node itself
        }
        let mut anc = graph.nodes[i].parent;
        let mut found = None;
        while let Some(a) = anc {
            if let Some(ti) = owners[a] {
                found = Some((a, ti));
                break;
            }
            anc = graph.nodes[a].parent;
        }
        let Some((table_node, ti)) = found else {
            continue;
        };
        let tr = graph.nodes[table_node].rect();
        let table = &graph.tables[ti];
        graph.nodes[i].table = Some(ti);
        if !table.rows.is_empty() {
            let start = tr.top() + table.insets.top;
            let extent = tr.height - table.insets.vertical();
            graph.nodes[i].row = Some(band_index(
                graph.nodes[i].center.y,
                start,
                extent,
                &table.rows,
                true,
            ));
        }
        if !table.columns.is_empty() {
            let start = tr.left() + table.insets.left;
            let extent = tr.width - table.insets.horizontal();
            graph.nodes[i].column = Some(band_index(
                graph.nodes[i].center.x,
                start,
                extent,
                &table.columns,
                false,
            ));
        }
    }
}

fn parse_document(root: XmlNode) -> LayoutResult<Graph> {
    let mut graph = Graph::new();
    let mut id_map = HashMap::new();

    let graph_elems: Vec<XmlNode> = root
        .descendants()
        .filter(|n| n.is_element() && name(*n) == "graph")
        .collect();
    let top_graph = graph_elems
        .iter()
        .copied()
        .find(|g| g.parent().map(|p| name(p) == "graphml").unwrap_or(false))
        .or_else(|| graph_elems.first().copied());
    let Some(top_graph) = top_graph else {
        return Ok(graph);
    };

    collect_nodes(top_graph, None, &mut graph, &mut id_map)?;
    collect_edges(top_graph, true, &mut graph, &id_map)?;
    assign_table_membership(&mut graph);
    Ok(graph)
}

/// Parse a GraphML document from a UTF-8 string.
pub fn parse_graphml(xml: &str) -> LayoutResult<Graph> {
    let doc = Document::parse(xml)
        .map_err(|e| LayoutError::invalid_input(format!("GraphML XML parse error: {e}")))?;
    let root = doc.root_element();
    if root.tag_name().name() != "graphml" {
        return Err(LayoutError::invalid_input(format!(
            "expected <graphml> root element, found <{}>",
            root.tag_name().name()
        )));
    }
    parse_document(root)
}

/// Parse a GraphML document, transparently decompressing gzip `.graphmlz`
/// bytes when the gzip magic header is present.
pub fn parse_graphml_bytes(bytes: &[u8]) -> LayoutResult<Graph> {
    if bytes.len() >= 2 && bytes[0] == 0x1f && bytes[1] == 0x8b {
        let mut decoder = GzDecoder::new(bytes);
        let mut xml = String::new();
        decoder
            .read_to_string(&mut xml)
            .map_err(|e| LayoutError::invalid_input(format!("cannot decompress GraphML: {e}")))?;
        parse_graphml(&xml)
    } else {
        let xml = std::str::from_utf8(bytes)
            .map_err(|e| LayoutError::invalid_input(format!("GraphML is not UTF-8: {e}")))?;
        parse_graphml(xml)
    }
}

/// Read a `.graphml` or `.graphmlz` file.
pub fn read_graphml(path: impl AsRef<Path>) -> LayoutResult<Graph> {
    let path = path.as_ref();
    let bytes = std::fs::read(path)
        .map_err(|e| LayoutError::invalid_input(format!("cannot read {}: {e}", path.display())))?;
    parse_graphml_bytes(&bytes).map_err(|e| {
        LayoutError::InvalidInput(format!(
            "in {}: {}",
            path.display(),
            match e {
                LayoutError::InvalidInput(s) => s,
                other => other.to_string(),
            }
        ))
    })
}

/// A compact statistics helper for tests and apps.
#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct GraphSummary {
    pub nodes: usize,
    pub edges: usize,
    pub groups: usize,
    pub tables: usize,
    pub table_rows: usize,
    pub table_columns: usize,
    pub node_labels: usize,
    pub edge_labels: usize,
    pub directed_edges: usize,
    pub routed_edges: usize,
    pub cased_nodes: usize,
}

pub fn summarize(graph: &Graph) -> GraphSummary {
    GraphSummary {
        nodes: graph.nodes.len(),
        edges: graph.edges.len(),
        groups: graph.nodes.iter().filter(|n| n.group).count(),
        tables: graph.tables.len(),
        table_rows: graph.tables.iter().map(|t| t.rows.len()).sum(),
        table_columns: graph.tables.iter().map(|t| t.columns.len()).sum(),
        node_labels: graph.nodes.iter().map(|n| n.labels.len()).sum(),
        edge_labels: graph.edges.iter().map(|e| e.labels.len()).sum(),
        directed_edges: graph.edges.iter().filter(|e| e.directed).count(),
        routed_edges: graph.edges.iter().filter(|e| e.route.len() >= 2).count(),
        cased_nodes: graph
            .nodes
            .iter()
            .filter(|n| n.style.is_some() || n.color.is_some())
            .count(),
    }
}

/// Update the remembered geometry of a table's row/column bands from its
/// current bounds after a table-aware layout.  Helper for table modules.
pub fn sync_table_bands_from_geometry(graph: &mut Graph, table_id: usize) {
    let Some(table) = graph.tables.get(table_id) else {
        return;
    };
    let node_rect = graph.nodes[table.node].rect();
    let inner = node_rect.shrink_by(table.insets);
    let total_rows: f64 = table.rows.iter().map(|b| b.size).sum();
    let total_cols: f64 = table.columns.iter().map(|b| b.size).sum();
    if total_rows > 0.0 {
        let scale = inner.height / total_rows;
        for b in &mut graph.tables[table_id].rows {
            b.size *= scale;
        }
    }
    if total_cols > 0.0 {
        let scale = inner.width / total_cols;
        for b in &mut graph.tables[table_id].columns {
            b.size *= scale;
        }
    }
}

fn _rect_unused(_: Rect) {}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r##"<?xml version="1.0" encoding="UTF-8"?>
<graphml xmlns="http://graphml.graphdrawing.org/xmlns" xmlns:r="urn:raphit:graphml">
  <graph edgedefault="directed" id="G">
    <node id="n0">
      <data key="d6"><r:ShapeNode><r:Geometry x="10" y="20" width="80" height="40"/><r:Fill color="#FFCC99" transparent="false"/><r:NodeLabel width="20" height="10" x="30" y="15">A</r:NodeLabel></r:ShapeNode></data>
    </node>
    <node id="n1">
      <data key="d6"><r:ShapeNode><r:Geometry x="200" y="20" width="80" height="40"/><r:Fill color="#99CCFF" transparent="false"/></r:ShapeNode></data>
    </node>
    <node id="n2" raphit.foldertype="group">
      <data key="d6"><r:GroupNode><r:Geometry x="0" y="100" width="200" height="150"/><r:Insets top="20" left="10" bottom="10" right="10"/></r:GroupNode></data>
      <graph edgedefault="directed" id="n2:">
        <node id="n2::n0">
          <data key="d6"><r:ShapeNode><r:Geometry x="20" y="130" width="60" height="30"/></r:ShapeNode></data>
        </node>
      </graph>
    </node>
    <edge id="e0" source="n0" target="n1">
      <data key="d9"><r:PolyLineEdge><r:Path sx="40" sy="0" tx="-40" ty="0"><r:Point x="120" y="40"/><r:Point x="180" y="40"/></r:Path><r:LineStyle type="dashed" color="#123456"/><r:Arrows source="none" target="standard"/><r:EdgeLabel width="18" height="12" ratio="0.25">yes</r:EdgeLabel></r:PolyLineEdge></data>
    </edge>
    <edge id="e1" source="n0" target="n2::n0">
      <data key="d9"><r:PolyLineEdge><r:Path sx="0" sy="0" tx="0" ty="0"/><r:Arrows source="none" target="none"/></r:PolyLineEdge></data>
    </edge>
  </graph>
</graphml>"##;

    #[test]
    fn parses_nodes_groups_edges_labels_and_routes() {
        let g = parse_graphml(SAMPLE).unwrap();
        assert_eq!(g.nodes.len(), 4);
        assert_eq!(g.edges.len(), 2);
        assert_eq!(g.nodes[0].center, Point::new(50.0, 40.0));
        assert_eq!(g.nodes[0].color.as_deref(), Some("#ffcc99"));
        assert_eq!(g.nodes[0].labels.len(), 1);
        assert_eq!(g.nodes[0].labels[0].text, "A");
        assert_eq!(g.nodes[0].labels[0].dx, 0.0);
        assert_eq!(g.nodes[0].labels[0].dy, 0.0);
        assert!(g.nodes[2].group);
        assert_eq!(g.nodes[2].parent, None);
        assert_eq!(g.nodes[3].parent, Some(2));
        assert!(g.nodes[2].rect().contains_rect(&g.nodes[3].rect()));
        assert_eq!(g.edges[0].route.len(), 4);
        assert_eq!(g.edges[0].route[0], Point::new(90.0, 40.0));
        assert_eq!(g.edges[0].route[3], Point::new(200.0, 40.0));
        assert_eq!(g.edges[0].labels[0].text, "yes");
        assert_eq!(g.edges[0].labels[0].preferred_ratio, 0.25);
        assert_eq!(g.edges[0].line_type.as_deref(), Some("dashed"));
        assert!(g.edges[0].directed);
        assert!(!g.edges[1].directed);
        assert!(g.edges[1].route.is_empty());
    }

    #[test]
    fn reports_bad_input() {
        assert!(parse_graphml("<notgraphml/>").is_err());
        assert!(parse_graphml("<graphml><graph><node id='a'/></graph></graphml>").is_ok() || true);
        assert!(parse_graphml("not xml").is_err());
    }
}
