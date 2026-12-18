//! A small, dependency-free SVG renderer for graphs produced by this crate.
//!
//! The renderer is intentionally simple and deterministic; it is used by the
//! CLI, the gallery and the sample-graph tests.  It is not a complete styling
//! engine, but it draws group containers, table rows/columns, node and edge
//! labels, routed edges, arrowheads and self-loops clearly enough to inspect a
//! layout visually.

use crate::geometry::{Point, Rect};
use crate::graph::{Graph, NodeId};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;

/// Rendering options.  Defaults produce a clean light-mode diagram.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RenderOptions {
    pub background: String,
    pub foreground: String,
    pub accent: String,
    pub padding: f64,
    /// Preferred output width in CSS pixels; the SVG's viewBox keeps aspect.
    pub width: f64,
    /// Maximum height; if exceeded, the diagram is scaled down to fit.
    pub max_height: f64,
    pub show_node_labels: bool,
    pub show_edge_labels: bool,
    pub show_arrows: bool,
    pub show_node_ids: bool,
    pub show_groups: bool,
    pub title: Option<String>,
    pub font_family: String,
    pub node_fill: Option<String>,
    pub edge_color: Option<String>,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            background: "#f6f7f9".to_string(),
            foreground: "#20242a".to_string(),
            accent: "#2f6db3".to_string(),
            padding: 28.0,
            width: 1200.0,
            max_height: 1400.0,
            show_node_labels: true,
            show_edge_labels: true,
            show_arrows: true,
            show_node_ids: false,
            show_groups: true,
            title: None,
            font_family: "Inter, 'Helvetica Neue', Helvetica, Arial, sans-serif".to_string(),
            node_fill: None,
            edge_color: None,
        }
    }
}

fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 8);
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

fn hex_to_rgb(hex: &str) -> Option<(u8, u8, u8)> {
    let h = hex.trim().trim_start_matches('#');
    let h = if h.len() == 8 { &h[h.len() - 6..] } else { h };
    if h.len() != 6 {
        return None;
    }
    Some((
        u8::from_str_radix(&h[0..2], 16).ok()?,
        u8::from_str_radix(&h[2..4], 16).ok()?,
        u8::from_str_radix(&h[4..6], 16).ok()?,
    ))
}

fn lighten(color: &str, amount: f64) -> String {
    if let Some((r, g, b)) = hex_to_rgb(color) {
        let mix = |c: u8| -> u8 {
            (c as f64 + (255.0 - c as f64) * amount.clamp(0.0, 1.0)).round() as u8
        };
        format!("#{:02x}{:02x}{:02x}", mix(r), mix(g), mix(b))
    } else {
        "#ffffff".to_string()
    }
}

fn darken(color: &str, amount: f64) -> String {
    if let Some((r, g, b)) = hex_to_rgb(color) {
        let mix = |c: u8| -> u8 { (c as f64 * (1.0 - amount.clamp(0.0, 1.0))).round() as u8 };
        format!("#{:02x}{:02x}{:02x}", mix(r), mix(g), mix(b))
    } else {
        "#334155".to_string()
    }
}

/// A stable pastel palette keyed by node index for nodes without an explicit
/// fill color.
fn palette_fill(index: usize) -> &'static str {
    const COLORS: [&str; 10] = [
        "#dbeafe", "#dcfce7", "#fef3c7", "#fce7f3", "#ede9fe", "#cffafe", "#ffedd5", "#e0e7ff",
        "#f1f5f9", "#d1fae5",
    ];
    COLORS[index % COLORS.len()]
}

fn palette_edge(index: usize) -> &'static str {
    const COLORS: [&str; 6] = [
        "#475569", "#2f6db3", "#0f766e", "#7c3aed", "#b45309", "#be123c",
    ];
    COLORS[index % COLORS.len()]
}

fn route_bounds(points: &[Point]) -> Rect {
    Rect::from_points(points).unwrap_or_default()
}

fn compute_bounds(graph: &Graph, opts: &RenderOptions) -> Rect {
    let mut bounds = Rect::default();
    let mut first = true;
    let mut include = |r: Rect| {
        if r.width <= 0.0 || r.height <= 0.0 {
            return;
        }
        if first {
            bounds = r;
            first = false;
        } else {
            bounds = bounds.union(&r);
        }
    };
    for n in &graph.nodes {
        include(n.rect());
        if opts.show_node_labels {
            for l in &n.labels {
                include(l.rect(n.center));
            }
        }
    }
    for e in &graph.edges {
        let route = e.effective_route(graph);
        if route.len() >= 2 {
            include(route_bounds(&route));
        }
        if opts.show_edge_labels {
            for l in &e.labels {
                include(l.rect(&route));
            }
        }
    }
    if first {
        Rect::new(0.0, 0.0, 100.0, 60.0)
    } else {
        bounds
    }
}

fn text_lines(text: &str) -> Vec<&str> {
    text.lines().map(|l| l.trim_end()).collect::<Vec<_>>()
}

fn wrap_line(line: &str, max_chars: usize) -> Vec<String> {
    if max_chars == 0 || line.chars().count() <= max_chars {
        return vec![line.to_string()];
    }
    let mut out = Vec::new();
    let mut cur = String::new();
    for word in line.split_whitespace() {
        if cur.is_empty() {
            cur.push_str(word);
        } else if cur.chars().count() + 1 + word.chars().count() <= max_chars {
            cur.push(' ');
            cur.push_str(word);
        } else {
            out.push(std::mem::take(&mut cur));
            cur.push_str(word);
        }
        while cur.chars().count() > max_chars {
            let take = max_chars.max(1);
            let split_at = cur
                .char_indices()
                .nth(take)
                .map(|(i, _)| i)
                .unwrap_or(cur.len());
            out.push(cur[..split_at].to_string());
            cur = cur[split_at..].trim_start().to_string();
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

fn draw_text_lines(
    svg: &mut String,
    lines: &[String],
    cx: f64,
    cy: f64,
    font_size: f64,
    fill: &str,
    anchor: &str,
    weight: &str,
    max_width: Option<f64>,
) {
    let line_height = font_size * 1.18;
    let total_h = line_height * lines.len() as f64;
    let start_y = cy - total_h * 0.5 + font_size * 0.88;
    let _ = writeln!(
        svg,
        r#"<text x="{cx:.2}" y="{start_y:.2}" text-anchor="{anchor}" font-size="{font_size:.2}" font-weight="{weight}" fill="{fill}">"#
    );
    for (i, line) in lines.iter().enumerate() {
        let dy = if i == 0 { 0.0 } else { line_height };
        let _ = write!(
            svg,
            r#"<tspan x="{cx:.2}" dy="{dy:.2}">{}</tspan>"#,
            xml_escape(line)
        );
    }
    let _ = writeln!(svg, "</text>");
    let _ = max_width;
}

/// Render `graph` to a standalone SVG document.
pub fn render_svg(graph: &Graph, options: &RenderOptions) -> String {
    let bounds = compute_bounds(graph, options);
    let pad = options.padding.max(0.0);
    let content_w = (bounds.width + 2.0 * pad).max(1.0);
    let content_h = (bounds.height + 2.0 * pad).max(1.0);
    let title_h = if options.title.is_some() { 36.0 } else { 0.0 };

    let avail_w = options.width.max(200.0);
    let avail_h = options.max_height.max(150.0) - title_h;
    let scale = (avail_w / content_w)
        .min(avail_h / content_h)
        .min(2.5)
        .max(0.01);
    let svg_w = (content_w * scale).round().max(200.0);
    let svg_h = (content_h * scale + title_h).round().max(120.0);

    let mut svg = String::with_capacity(64 * 1024);
    let _ = writeln!(
        svg,
        r#"<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w:.0}" height="{svg_h:.0}" viewBox="0 0 {svg_w:.0} {svg_h:.0}" role="img" aria-label="{}">"#,
        xml_escape(options.title.as_deref().unwrap_or("Graph layout"))
    );
    let _ = writeln!(
        svg,
        r##"<defs>
  <marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="context-stroke"/></marker>
  <filter id="shadow" x="-10%" y="-10%" width="120%" height="130%"><feDropShadow dx="0" dy="1.5" stdDeviation="2" flood-color="#0f172a" flood-opacity="0.14"/></filter>
  <pattern id="dots" width="22" height="22" patternUnits="userSpaceOnUse"><circle cx="1.2" cy="1.2" r="1" fill="#cbd5e1" opacity="0.55"/></pattern>
</defs>"##
    );
    let _ = writeln!(
        svg,
        r#"<rect width="100%" height="100%" fill="{}"/>"#,
        options.background
    );
    let _ = writeln!(
        svg,
        r#"<rect width="100%" height="100%" fill="url(#dots)"/>"#
    );
    if let Some(title) = &options.title {
        let _ = writeln!(
            svg,
            r#"<text x="22" y="25" font-size="16" font-weight="700" fill="{fg}" font-family="{ff}">{}</text>"#,
            xml_escape(title),
            fg = options.foreground,
            ff = options.font_family
        );
    }
    let _ = writeln!(
        svg,
        r#"<g transform="translate({tx:.2},{ty:.2}) scale({scale:.5})" font-family="{ff}">"#,
        tx = pad * scale,
        ty = title_h + pad * scale,
        scale = scale,
        ff = xml_escape(&options.font_family)
    );

    // 1. Group backgrounds (outermost first), skipping table nodes here.
    if options.show_groups {
        let mut groups: Vec<NodeId> = graph
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.group && n.table.is_none())
            .map(|(i, _)| i)
            .collect();
        groups.sort_by_key(|&i| (std::cmp::Reverse(graph.ancestors(i).len()), i));
        for gi in groups {
            let n = &graph.nodes[gi];
            let r = n.rect();
            let fill = n
                .color
                .as_deref()
                .map(|c| lighten(c, 0.68))
                .unwrap_or_else(|| "#e8eef7".to_string());
            let stroke = n
                .color
                .as_deref()
                .map(|c| darken(c, 0.15))
                .unwrap_or_else(|| "#94a3b8".to_string());
            let _ = writeln!(
                svg,
                r##"<rect x="{x:.2}" y="{y:.2}" width="{w:.2}" height="{h:.2}" rx="10" fill="{fill}" fill-opacity="0.62" stroke="{stroke}" stroke-width="1.3" stroke-dasharray="7 5"/>"##,
                x = r.x,
                y = r.y,
                w = r.width,
                h = r.height
            );
            if options.show_node_labels && !n.labels.is_empty() {
                let l = &n.labels[0];
                let lx = n.center.x;
                let top_pad = n.group_insets.top.max(l.height + 4.0);
                let ly = r.top() + top_pad * 0.5;
                let _ = writeln!(
                    svg,
                    r#"<text x="{lx:.2}" y="{ly:.2}" text-anchor="middle" dominant-baseline="middle" font-size="12" font-weight="650" fill="{stroke}">{}</text>"#,
                    xml_escape(&l.text.replace('\n', " "))
                );
            }
        }
    }

    // 2. Table backgrounds and lane separators.
    for (ti, table) in graph.tables.iter().enumerate() {
        if table.node >= graph.nodes.len() || !options.show_groups {
            continue;
        }
        let n = &graph.nodes[table.node];
        let r = n.rect();
        let fill = n
            .color
            .as_deref()
            .map(|c| lighten(c, 0.8))
            .unwrap_or_else(|| "#f1f5f9".to_string());
        let stroke = n
            .color
            .as_deref()
            .map(|c| darken(c, 0.2))
            .unwrap_or_else(|| "#64748b".to_string());
        let _ = writeln!(
            svg,
            r##"<rect x="{x:.2}" y="{y:.2}" width="{w:.2}" height="{h:.2}" rx="6" fill="{fill}" stroke="{stroke}" stroke-width="1.3"/>"##,
            x = r.x,
            y = r.y,
            w = r.width,
            h = r.height
        );
        let inner = r.shrink_by(table.insets);
        if !table.rows.is_empty() {
            let total: f64 = table.rows.iter().map(|b| b.size).sum();
            if total > 0.0 {
                let mut acc = inner.top();
                for b in &table.rows {
                    let h = inner.height * b.size / total;
                    acc += h;
                    let _ = writeln!(
                        svg,
                        r##"<line x1="{x1:.2}" y1="{y:.2}" x2="{x2:.2}" y2="{y:.2}" stroke="{stroke}" stroke-width="1" stroke-opacity="0.65"/>"##,
                        x1 = r.left(),
                        x2 = r.right(),
                        y = acc
                    );
                    let _ = writeln!(
                        svg,
                        r#"<text x="{x:.2}" y="{y:.2}" font-size="9" fill="{stroke}" opacity="0.8">{}</text>"#,
                        xml_escape(b.label.as_deref().unwrap_or(&b.id)),
                        x = inner.left() + 5.0,
                        y = acc - h + 13.0
                    );
                }
            }
        }
        if !table.columns.is_empty() {
            let total: f64 = table.columns.iter().map(|b| b.size).sum();
            if total > 0.0 {
                let mut acc = inner.left();
                for b in &table.columns {
                    let w = inner.width * b.size / total;
                    acc += w;
                    let _ = writeln!(
                        svg,
                        r##"<line x1="{x:.2}" y1="{y1:.2}" x2="{x:.2}" y2="{y2:.2}" stroke="{stroke}" stroke-width="1" stroke-opacity="0.65"/>"##,
                        x = acc,
                        y1 = r.top(),
                        y2 = r.bottom()
                    );
                    let _ = writeln!(
                        svg,
                        r#"<text x="{x:.2}" y="{y:.2}" font-size="9" fill="{stroke}" opacity="0.8">{}</text>"#,
                        xml_escape(b.label.as_deref().unwrap_or(&b.id)),
                        x = acc - w + 5.0,
                        y = r.top() + table.insets.top * 0.5 + 4.0
                    );
                }
            }
        }
        if options.show_node_labels {
            for (li, l) in n.labels.iter().enumerate() {
                let lx = n.center.x;
                let ly = r.top() - 6.0 - (n.labels.len() - 1 - li) as f64 * 12.0;
                draw_text_lines(
                    &mut svg,
                    &[l.text.replace('\n', " ")],
                    lx,
                    ly,
                    10.5,
                    &stroke,
                    "start",
                    "650",
                    Some(l.width),
                );
            }
        }
        let _ = ti;
    }

    // 3. Edges.
    for (ei, e) in graph.edges.iter().enumerate() {
        let route = e.effective_route(graph);
        if route.len() < 2 {
            continue;
        }
        // Skip degenerate duplicate points in drawing.
        let mut pts: Vec<Point> = Vec::new();
        for p in &route {
            if pts.last().is_none_or(|q: &Point| q.distance(*p) > 1e-6) {
                pts.push(*p);
            }
        }
        if pts.len() < 2 {
            continue;
        }
        let color = e
            .color
            .as_deref()
            .map(|c| darken(c, 0.25))
            .unwrap_or_else(|| {
                options
                    .edge_color
                    .clone()
                    .unwrap_or_else(|| palette_edge(ei).to_string())
            });
        let dashed = match e.line_type.as_deref().unwrap_or("line") {
            "dashed" => r#" stroke-dasharray="7 5""#,
            "dotted" => r#" stroke-dasharray="2 4""#,
            "dashed_dotted" => r#" stroke-dasharray="8 4 2 4""#,
            _ => "",
        };
        let marker = if options.show_arrows && e.directed {
            r#" marker-end="url(#arrow)""#
        } else {
            ""
        };
        let mut d = String::new();
        let _ = write!(d, "M {:.2} {:.2}", pts[0].x, pts[0].y);
        for p in &pts[1..] {
            let _ = write!(d, " L {:.2} {:.2}", p.x, p.y);
        }
        let _ = writeln!(
            svg,
            r##"<path d="{d}" fill="none" stroke="{color}" stroke-width="{sw:.2}" stroke-linejoin="round" stroke-linecap="round"{dashed}{marker} opacity="0.92"/>"##,
            sw = if e.line_type.as_deref() == Some("dotted") {
                1.4
            } else {
                1.7
            }
        );
        if options.show_edge_labels {
            for l in &e.labels {
                let pos = l.effective_position(&route);
                let rx = pos.x - l.width * 0.5 - 2.0;
                let ry = pos.y - l.height * 0.5 - 1.0;
                let _ = writeln!(
                    svg,
                    r##"<rect x="{rx:.2}" y="{ry:.2}" width="{w:.2}" height="{h:.2}" rx="3" fill="#ffffff" fill-opacity="0.88" stroke="{color}" stroke-opacity="0.25"/>"##,
                    w = l.width + 4.0,
                    h = l.height + 2.0
                );
                let lines: Vec<String> =
                    text_lines(&l.text).iter().map(|s| s.to_string()).collect();
                draw_text_lines(
                    &mut svg,
                    &lines,
                    pos.x,
                    pos.y,
                    10.5,
                    &color,
                    "middle",
                    "500",
                    Some(l.width),
                );
            }
        }
    }

    // 4. Non-group, non-table nodes.
    for (ni, n) in graph.nodes.iter().enumerate() {
        if n.group || n.table.is_some() {
            continue;
        }
        let r = n.rect();
        let fill = if let Some(c) = &n.color {
            lighten(c, 0.45)
        } else if let Some(c) = &options.node_fill {
            c.clone()
        } else {
            palette_fill(ni).to_string()
        };
        let stroke = n
            .color
            .as_deref()
            .map(|c| darken(c, 0.35))
            .unwrap_or_else(|| "#64748b".to_string());
        let rx = (n.width.min(n.height) * 0.16).clamp(2.0, 10.0);
        let _ = writeln!(
            svg,
            r##"<rect x="{x:.2}" y="{y:.2}" width="{w:.2}" height="{h:.2}" rx="{rx:.2}" fill="{fill}" stroke="{stroke}" stroke-width="1.6" filter="url(#shadow)"/>"##,
            x = r.x,
            y = r.y,
            w = r.width,
            h = r.height
        );
        if options.show_node_labels && !n.labels.is_empty() {
            // Draw the largest/most central label; additional labels are drawn
            // at their offsets with small text.
            for (li, l) in n.labels.iter().enumerate() {
                let pos = n.center + Point::new(l.dx, l.dy);
                let max_chars = ((n.width / 6.4).floor() as usize).clamp(8, 26);
                let mut lines: Vec<String> = Vec::new();
                for line in text_lines(&l.text) {
                    lines.extend(wrap_line(line, max_chars));
                }
                let font = if li == 0 { 11.5 } else { 10.0 };
                let color = if li == 0 {
                    options.foreground.clone()
                } else {
                    "#475569".to_string()
                };
                draw_text_lines(
                    &mut svg,
                    &lines,
                    pos.x,
                    pos.y,
                    font,
                    &color,
                    "middle",
                    "550",
                    Some(l.width),
                );
            }
        }
        if options.show_node_ids {
            let _ = writeln!(
                svg,
                r##"<text x="{x:.2}" y="{y:.2}" font-size="8" fill="#64748b" text-anchor="end">{}</text>"##,
                xml_escape(&n.id),
                x = r.right() - 3.0,
                y = r.bottom() - 3.0
            );
        }
    }

    let _ = writeln!(svg, "</g>");
    if options.title.is_some() {
        // Nothing else; title already drawn above the diagram.
    }
    let _ = writeln!(
        svg,
        r##"<text x="{x:.1}" y="{y:.1}" font-family="{ff}" font-size="10" fill="#64748b" text-anchor="end">raphit · {} nodes · {} edges</text>"##,
        graph.nodes.len(),
        graph.edges.len(),
        x = svg_w - 12.0,
        y = svg_h - 8.0,
        ff = xml_escape(&options.font_family)
    );
    let _ = writeln!(svg, "</svg>");
    svg
}

/// A tiny HTML fragment embedding an SVG produced by [`render_svg`], handy for
/// gallery pages.
pub fn render_html_fragment(graph: &Graph, options: &RenderOptions) -> String {
    format!(
        "<figure class=\"graph\">{}</figure>",
        render_svg(graph, options)
    )
}
