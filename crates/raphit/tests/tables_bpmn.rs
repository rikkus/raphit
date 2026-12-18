//! Integration tests for the table-family layouts:
//! Swimlane > Hierarchic, Swimlane > Organic, Swimlane > Tabular and BPMN.
//!
//! The tests use bundled sample graphs (`testdata/graphml/examples/...`)
//! together with small synthetic tables that exercise rows-only, columns-only,
//! groups inside tables, all four orientations, every tabular mode and every
//! BPMN layout mode.

use raphit::geometry::{Insets, Point, Rect};
use raphit::graphml::read_graphml;
use raphit::validation;
use raphit::{
    apply_layout, Band, Edge, Graph, LayoutError, LayoutKind, LayoutOptions, Node, Orientation,
    Table, TabularMode,
};
use std::collections::BTreeSet;
use std::path::PathBuf;

// ===========================================================================
// Shared helpers
// ===========================================================================

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn sample(rel: &str) -> Graph {
    read_graphml(root().join("testdata/graphml").join(rel)).unwrap()
}

fn assert_clean(g: &Graph, label: &str) {
    let issues = validation::structural_issues(g, 0.75);
    assert!(
        issues.is_empty(),
        "{label}: structural issues:\n  {}",
        issues.join("\n  ")
    );
}

fn assert_orthogonal_routes(g: &Graph, label: &str) {
    let audit = validation::audit(g);
    assert!(
        audit.non_orthogonal_edges.is_empty(),
        "{label}: non-orthogonal edges {:?}",
        audit.non_orthogonal_edges
    );
    assert!(
        audit.route_node_crossings.is_empty(),
        "{label}: routes crossing nodes {:?}",
        audit.route_node_crossings
    );
    assert!(
        audit.route_endpoint_issues.is_empty(),
        "{label}: route endpoints off borders {:?}",
        audit.route_endpoint_issues
    );
    assert!(audit.all_routed, "{label}: some edges lack explicit routes");
}

fn assert_all_routed(g: &Graph, label: &str) {
    for (i, e) in g.edges.iter().enumerate() {
        assert!(e.route.len() >= 2, "{label}: edge {i} has no route");
    }
}

/// Row/column band intervals in physical coordinates.  The central orientation
/// transform mirrors rows for BottomToTop and columns for RightToLeft; the
/// other two orientations keep the band listing order on screen.
fn band_ranges(start: f64, end: f64, sizes: &[f64], from_end: bool) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(sizes.len());
    if from_end {
        let mut cur = end;
        for &s in sizes {
            out.push((cur - s, cur));
            cur -= s;
        }
    } else {
        let mut cur = start;
        for &s in sizes {
            out.push((cur, cur + s));
            cur += s;
        }
    }
    out
}

struct TableBands {
    rows: Vec<(f64, f64)>,
    cols: Vec<(f64, f64)>,
}

fn table_bands(g: &Graph, ti: usize, orientation: Orientation) -> TableBands {
    let t = &g.tables[ti];
    let inner = g.nodes[t.node].rect().shrink_by(t.insets);
    let mirror_rows = orientation == Orientation::BottomToTop;
    let mirror_cols = orientation == Orientation::RightToLeft;
    let row_sizes: Vec<f64> = t.rows.iter().map(|b| b.size).collect();
    let col_sizes: Vec<f64> = t.columns.iter().map(|b| b.size).collect();
    TableBands {
        rows: band_ranges(inner.top(), inner.bottom(), &row_sizes, mirror_rows),
        cols: band_ranges(inner.left(), inner.right(), &col_sizes, mirror_cols),
    }
}

/// Check the table invariants that every table-aware layout must satisfy:
/// * sum(row sizes) == inner height and sum(column sizes) == inner width,
/// * every leaf node stays inside its assigned row/column band,
/// * every table owner contains all its members.
fn check_table_invariants(g: &Graph, orientation: Orientation) -> Vec<String> {
    let mut errs = Vec::new();
    for (ti, t) in g.tables.iter().enumerate() {
        let owner = t.node;
        let r = g.nodes[owner].rect();
        let inner = r.shrink_by(t.insets);
        let rs: f64 = t.rows.iter().map(|b| b.size).sum();
        let cs: f64 = t.columns.iter().map(|b| b.size).sum();
        if !t.rows.is_empty() && (rs - inner.height).abs() > 0.75 {
            errs.push(format!(
                "table {ti}: row sizes sum {rs:.3} != inner height {:.3}",
                inner.height
            ));
        }
        if !t.columns.is_empty() && (cs - inner.width).abs() > 0.75 {
            errs.push(format!(
                "table {ti}: column sizes sum {cs:.3} != inner width {:.3}",
                inner.width
            ));
        }
        let band = table_bands(g, ti, orientation);
        for (i, n) in g.nodes.iter().enumerate() {
            if i == owner || n.table != Some(ti) {
                continue;
            }
            if !g.direct_children(i).is_empty() {
                // Containers are derived from their children; their single
                // row/column metadata is best effort when they span cells.
                if !r.contains_rect_with_tolerance(&n.rect(), 0.75) {
                    errs.push(format!("table {ti}: container {i} not inside table owner"));
                }
                continue;
            }
            if !r.contains_rect_with_tolerance(&n.rect(), 0.75) {
                errs.push(format!("table {ti}: leaf {i} not inside table owner"));
            }
            if let Some(rr) = n.row {
                if let Some(&(a, b)) = band.rows.get(rr) {
                    if n.rect().top() < a - 0.75 || n.rect().bottom() > b + 0.75 {
                        errs.push(format!(
                            "leaf {i} outside row band {rr} [{a:.1},{b:.1}]: y [{:.1},{:.1}]",
                            n.rect().top(),
                            n.rect().bottom()
                        ));
                    }
                }
            }
            if let Some(cc) = n.column {
                if let Some(&(a, b)) = band.cols.get(cc) {
                    if n.rect().left() < a - 0.75 || n.rect().right() > b + 0.75 {
                        errs.push(format!(
                            "leaf {i} outside column band {cc} [{a:.1},{b:.1}]: x [{:.1},{:.1}]",
                            n.rect().left(),
                            n.rect().right()
                        ));
                    }
                }
            }
        }
    }
    errs
}

fn assert_table_invariants(g: &Graph, orientation: Orientation, label: &str) {
    let errs = check_table_invariants(g, orientation);
    assert!(
        errs.is_empty(),
        "{label}: table invariants violated:\n  {}",
        errs.join("\n  ")
    );
}

fn assert_inside_band_margin(g: &Graph, orientation: Orientation, margin: f64, label: &str) {
    for (ti, _t) in g.tables.iter().enumerate() {
        let band = table_bands(g, ti, orientation);
        for (i, n) in g.nodes.iter().enumerate() {
            if n.table != Some(ti) || !g.direct_children(i).is_empty() {
                continue;
            }
            if let Some(rr) = n.row {
                if let Some(&(a, b)) = band.rows.get(rr) {
                    assert!(
                        n.rect().top() >= a + margin - 0.75,
                        "{label}: leaf {i} too close to row top"
                    );
                    assert!(
                        n.rect().bottom() <= b - margin + 0.75,
                        "{label}: leaf {i} too close to row bottom"
                    );
                }
            }
            if let Some(cc) = n.column {
                if let Some(&(a, b)) = band.cols.get(cc) {
                    assert!(
                        n.rect().left() >= a + margin - 0.75,
                        "{label}: leaf {i} too close to column left"
                    );
                    assert!(
                        n.rect().right() <= b - margin + 0.75,
                        "{label}: leaf {i} too close to column right"
                    );
                }
            }
        }
    }
}

fn assert_rows_cols_unchanged(before: &Graph, after: &Graph, label: &str) {
    for i in 0..before.nodes.len() {
        assert_eq!(
            after.nodes[i].row, before.nodes[i].row,
            "{label}: node {i} changed row"
        );
        assert_eq!(
            after.nodes[i].column, before.nodes[i].column,
            "{label}: node {i} changed column"
        );
        assert_eq!(
            after.nodes[i].table, before.nodes[i].table,
            "{label}: node {i} changed table"
        );
        assert_eq!(
            after.nodes[i].parent, before.nodes[i].parent,
            "{label}: node {i} changed parent"
        );
    }
}

fn sample_files() -> Vec<&'static str> {
    vec![
        "examples/bpmn/business.graphml",
        "examples/bpmn/collaboration.graphml",
        "examples/bpmn/different_exception_flows.graphml",
        "examples/bpmn/expanded_subprocess.graphml",
        "examples/bpmn/lanes_segment.graphml",
        "examples/bpmn/lanes_with_information_systems.graphml",
        "examples/bpmn/matrix_lanes.graphml",
        "examples/bpmn/process_normal_flow.graphml",
        "examples/bpmn/simple_bpmn_model.graphml",
        "examples/bpmn/vertical_swimlanes.graphml",
    ]
}

fn table_owner_ids(g: &Graph) -> Vec<usize> {
    g.tables.iter().map(|t| t.node).collect()
}

/// Builder for a synthetic top-level table cluster.  Returns `(graph, owners,
/// table_ids, node_ids)` where `node_ids` are the added leaf nodes.
struct SynthTable {
    g: Graph,
    owner: usize,
    ti: usize,
    nodes: Vec<usize>,
}

impl SynthTable {
    fn new(rows: &[(f64, f64)], cols: &[(f64, f64)], insets: Insets) -> Self {
        let mut g = Graph::new();
        let w = insets.horizontal() + cols.iter().map(|c| c.0).sum::<f64>();
        let h = insets.vertical() + rows.iter().map(|r| r.0).sum::<f64>();
        let owner = g.add_node(Node::group(
            "table",
            Point::new(w * 0.5, h * 0.5),
            w.max(80.0),
            h.max(40.0),
        ));
        let mut t = Table::new(owner);
        t.insets = insets;
        for (i, &(size, min)) in rows.iter().enumerate() {
            t.rows.push(Band {
                id: format!("r{i}"),
                label: None,
                size,
                min_size: min,
                inset: Insets::ZERO,
            });
        }
        for (i, &(size, min)) in cols.iter().enumerate() {
            t.columns.push(Band {
                id: format!("c{i}"),
                label: None,
                size,
                min_size: min,
                inset: Insets::ZERO,
            });
        }
        let ti = g.add_table(t);
        g.nodes[owner].table = Some(ti);
        g.nodes[owner].group_insets = insets;
        Self {
            g,
            owner,
            ti,
            nodes: Vec::new(),
        }
    }

    fn leaf(
        &mut self,
        id: &str,
        row: Option<usize>,
        column: Option<usize>,
        w: f64,
        h: f64,
        x: f64,
        y: f64,
    ) -> usize {
        let mut n = Node::new(id, Point::new(x, y), w, h);
        n.parent = Some(self.owner);
        n.table = Some(self.ti);
        n.row = row;
        n.column = column;
        let idx = self.g.add_node(n);
        self.nodes.push(idx);
        idx
    }

    fn edge(&mut self, a: usize, b: usize) -> usize {
        self.g.add_edge(a, b)
    }
}

// ===========================================================================
// Tabular layout
// ===========================================================================

fn flat_nodes(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        // Deliberately unsorted initial positions: tabular must not rely on them
        // (except for FromSketch).
        let x = ((i * 37) % 5) as f64 * 40.0;
        let y = ((i * 53) % 4) as f64 * 30.0;
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(x, y),
            80.0 + (i % 3) as f64 * 10.0,
            40.0 + (i % 2) as f64 * 10.0,
        ));
    }
    g
}

#[test]
fn tabular_auto_single_row_and_column() {
    // AutoSize: 7 nodes -> 3 columns x 3 rows, filled row-major.
    let mut g = flat_nodes(7);
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::AutoSize;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular auto");
    let y: Vec<f64> = g.nodes.iter().map(|n| n.center.y).collect();
    // nodes 0..=2 share the first row, 3..=5 the second, 6 the third.
    assert!(
        (y[0] - y[1]).abs() < 1e-6 && (y[1] - y[2]).abs() < 1e-6,
        "auto row 0: {y:?}"
    );
    assert!(y[2] < y[3] - 1.0, "auto row 0 above row 1: {y:?}");
    assert!(
        (y[3] - y[4]).abs() < 1e-6 && (y[4] - y[5]).abs() < 1e-6,
        "auto row 1: {y:?}"
    );
    assert!(y[5] < y[6] - 1.0, "auto row 1 above row 2: {y:?}");
    assert!(g.nodes[0].center.x < g.nodes[1].center.x && g.nodes[1].center.x < g.nodes[2].center.x);

    // Single row.
    let mut g = flat_nodes(5);
    o.tabular.mode = TabularMode::SingleRow;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular single row");
    for i in 1..5 {
        assert!(
            (g.nodes[i].center.y - g.nodes[0].center.y).abs() < 1e-6,
            "single row y"
        );
        assert!(
            g.nodes[i].center.x > g.nodes[i - 1].center.x,
            "single row x order"
        );
    }

    // Single column.
    let mut g = flat_nodes(5);
    o.tabular.mode = TabularMode::SingleColumn;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular single column");
    for i in 1..5 {
        assert!(
            (g.nodes[i].center.x - g.nodes[0].center.x).abs() < 1e-6,
            "single column x"
        );
        assert!(
            g.nodes[i].center.y > g.nodes[i - 1].center.y,
            "single column y order"
        );
    }

    // Empty and singleton graphs.
    let mut empty = Graph::new();
    apply_layout(&mut empty, LayoutKind::Tabular, &o).unwrap();
    assert!(empty.nodes.is_empty());
    let mut one = Graph::new();
    one.add_node(Node::new("solo", Point::new(50.0, 60.0), 50.0, 20.0));
    o.tabular.mode = TabularMode::AutoSize;
    apply_layout(&mut one, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&one, "tabular singleton");
}

#[test]
fn tabular_fixed_size_validation() {
    let mut g = flat_nodes(5);
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::FixedSize;
    o.tabular.row_count = 2;
    o.tabular.column_count = 3;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular fixed 2x3");
    let y: Vec<f64> = g.nodes.iter().map(|n| n.center.y).collect();
    assert!(
        (y[0] - y[1]).abs() < 1e-6 && (y[1] - y[2]).abs() < 1e-6,
        "fixed row 0: {y:?}"
    );
    assert!(
        (y[3] - y[4]).abs() < 1e-6 && y[2] < y[3] - 1.0,
        "fixed row 1: {y:?}"
    );

    // Too few cells -> InvalidTable.
    let mut g = flat_nodes(5);
    o.tabular.row_count = 2;
    o.tabular.column_count = 2;
    let err = apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err();
    assert!(
        matches!(err, LayoutError::InvalidTable(_)),
        "expected InvalidTable, got {err:?}"
    );

    // Zero counts derive the missing dimension.
    let mut g = flat_nodes(5);
    o.tabular.row_count = 0;
    o.tabular.column_count = 2;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular derived rows");
    let rows = unique_row_count(&g);
    assert_eq!(rows, 3, "5 nodes in 2 columns need 3 rows");
    let mut g = flat_nodes(5);
    o.tabular.row_count = 2;
    o.tabular.column_count = 0;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular derived columns");
    assert_eq!(unique_row_count(&g), 2);
}

fn unique_row_count(g: &Graph) -> usize {
    let mut ys: Vec<f64> = g
        .nodes
        .iter()
        .map(|n| (n.center.y * 10.0).round() / 10.0)
        .collect();
    ys.sort_by(|a, b| a.total_cmp(b));
    ys.dedup_by(|a, b| (*a - *b).abs() < 0.51);
    ys.len()
}

#[test]
fn tabular_alignment_inset_labels_and_min_sizes() {
    // Two nodes of different sizes in one row: vertical alignment.
    let make = || {
        let mut g = Graph::new();
        g.add_node(Node::new("a", Point::new(0.0, 0.0), 100.0, 30.0));
        g.add_node(Node::new("b", Point::new(0.0, 0.0), 40.0, 80.0));
        g
    };
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::SingleRow;
    o.tabular.cell_inset = 10.0;

    o.tabular.vertical_alignment = raphit::Alignment::Top;
    let mut g = make();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(
        (g.nodes[0].rect().top() - g.nodes[1].rect().top()).abs() < 1e-6,
        "top alignment"
    );
    o.tabular.vertical_alignment = raphit::Alignment::Bottom;
    let mut g = make();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(
        (g.nodes[0].rect().bottom() - g.nodes[1].rect().bottom()).abs() < 1e-6,
        "bottom alignment"
    );
    o.tabular.vertical_alignment = raphit::Alignment::Center;
    let mut g = make();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(
        (g.nodes[0].center.y - g.nodes[1].center.y).abs() < 1e-6,
        "center alignment"
    );

    // Horizontal alignment in a single column.
    let make_col = || {
        let mut g = Graph::new();
        g.add_node(Node::new("a", Point::new(0.0, 0.0), 100.0, 30.0));
        g.add_node(Node::new("b", Point::new(0.0, 0.0), 40.0, 80.0));
        g
    };
    o.tabular.mode = TabularMode::SingleColumn;
    o.tabular.horizontal_alignment = raphit::HorizontalAlignment::Left;
    let mut g = make_col();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(
        (g.nodes[0].rect().left() - g.nodes[1].rect().left()).abs() < 1e-6,
        "left alignment"
    );
    assert!(
        (g.nodes[0].rect().left() - o.tabular.cell_inset).abs() < 1e-6,
        "left aligned at cell inset"
    );
    o.tabular.horizontal_alignment = raphit::HorizontalAlignment::Right;
    let mut g = make_col();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(
        (g.nodes[0].rect().right() - g.nodes[1].rect().right()).abs() < 1e-6,
        "right alignment"
    );

    // Cell inset changes the row spacing and overall height.
    o.tabular.horizontal_alignment = raphit::HorizontalAlignment::Center;
    o.tabular.vertical_alignment = raphit::Alignment::Center;
    o.tabular.mode = TabularMode::SingleColumn;
    let heights = |inset: f64| {
        let mut g = make_col();
        let mut opt = o.clone();
        opt.tabular.cell_inset = inset;
        apply_layout(&mut g, LayoutKind::Tabular, &opt).unwrap();
        g.all_bounds().height
    };
    let h5 = heights(5.0);
    let h25 = heights(25.0);
    // The node bounding box excludes the outer half-gaps, so two nodes one
    // above the other grow by 2 * delta inset (plus the 2 * delta spacing).
    assert!(
        (h25 - h5 - 40.0).abs() < 1e-6,
        "inset spacing: {h5} vs {h25}"
    );

    // Minimum row height / column width.
    let mut g = make_col();
    o.tabular.min_row_height = 100.0;
    o.tabular.cell_inset = 5.0;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular min row height");
    // Row centres are one minimum row height apart.
    assert!(
        (g.nodes[1].center.y - g.nodes[0].center.y - 100.0).abs() < 1e-6,
        "min row height spacing"
    );

    o.tabular.min_row_height = 0.0;
    o.tabular.mode = TabularMode::SingleRow;
    o.tabular.min_column_width = 150.0;
    let mut g = make();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(
        (g.nodes[1].center.x - g.nodes[0].center.x - 150.0).abs() < 1e-6,
        "min column width spacing"
    );

    // Consider node labels: a wide label grows the column and row.
    let labelled = || {
        let mut g = Graph::new();
        let mut a = Node::new("a", Point::ZERO, 60.0, 30.0);
        a.labels
            .push(raphit::NodeLabel::new("a very long label", 240.0, 110.0));
        g.add_node(a);
        g.add_node(Node::new("b", Point::ZERO, 40.0, 40.0));
        g
    };
    o.tabular.mode = TabularMode::SingleRow;
    o.tabular.min_column_width = 0.0;
    o.tabular.cell_inset = 10.0;
    let mut without = labelled();
    o.tabular.consider_node_labels = false;
    apply_layout(&mut without, LayoutKind::Tabular, &o).unwrap();
    let mut with = labelled();
    o.tabular.consider_node_labels = true;
    apply_layout(&mut with, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&with, "tabular labels");
    assert!(
        with.all_bounds().width > without.all_bounds().width + 60.0,
        "label should widen its cell: {} vs {}",
        with.all_bounds().width,
        without.all_bounds().width
    );
    // The taller label row moves the row centre down; node bounding boxes
    // themselves do not include labels.
    assert!(
        with.nodes[0].center.y > without.nodes[0].center.y + 25.0,
        "label should heighten its row: centre y {} vs {}",
        with.nodes[0].center.y,
        without.nodes[0].center.y
    );
}

fn total_edge_length(g: &Graph) -> f64 {
    g.edges
        .iter()
        .map(|e| {
            let a = g.nodes[e.source].center;
            let b = g.nodes[e.target].center;
            (a.x - b.x).abs() + (a.y - b.y).abs()
        })
        .sum()
}

#[test]
fn tabular_consider_edges_reduces_edge_length() {
    // A path whose node indices are deliberately scrambled.
    let order = [0usize, 4, 8, 2, 6, 1, 5, 3, 7];
    let mut g = flat_nodes(9);
    for w in order.windows(2) {
        g.add_edge(w[0], w[1]);
    }
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::AutoSize;
    o.tabular.consider_edges = false;
    let mut naive = g.clone();
    apply_layout(&mut naive, LayoutKind::Tabular, &o).unwrap();
    let naive_len = total_edge_length(&naive);

    o.tabular.consider_edges = true;
    let mut smart = g.clone();
    apply_layout(&mut smart, LayoutKind::Tabular, &o).unwrap();
    let smart_len = total_edge_length(&smart);
    assert_clean(&smart, "tabular consider edges");
    assert!(
        smart_len < naive_len * 0.95,
        "consider_edges should shorten the total edge length: naive {naive_len}, smart {smart_len}"
    );

    // Deterministic rerun.
    let mut again = g.clone();
    apply_layout(&mut again, LayoutKind::Tabular, &o).unwrap();
    assert_eq!(smart, again, "consider_edges must be deterministic");

    // Single row variant: path order should be (nearly) monotone.
    o.tabular.mode = TabularMode::SingleRow;
    let mut naive = g.clone();
    o.tabular.consider_edges = false;
    apply_layout(&mut naive, LayoutKind::Tabular, &o).unwrap();
    let mut smart = g.clone();
    o.tabular.consider_edges = true;
    apply_layout(&mut smart, LayoutKind::Tabular, &o).unwrap();
    assert!(
        total_edge_length(&smart) < total_edge_length(&naive) * 0.9,
        "single-row consider_edges: {} vs {}",
        total_edge_length(&smart),
        total_edge_length(&naive)
    );
}

#[test]
fn tabular_from_sketch_groups_by_overlap() {
    // Scrambled indices; the drawing already resembles a 2x3 table.
    let positions = [
        (400.0, 0.0),   // n0: row 0, col 2
        (0.0, 120.0),   // n1: row 1, col 0
        (0.0, 0.0),     // n2: row 0, col 0
        (200.0, 120.0), // n3: row 1, col 1
        (200.0, 0.0),   // n4: row 0, col 1
        (400.0, 120.0), // n5: row 1, col 2
    ];
    let mut g = Graph::new();
    for (i, (x, y)) in positions.iter().enumerate() {
        g.add_node(Node::new(format!("n{i}"), Point::new(*x, *y), 80.0, 40.0));
    }
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::FromSketch;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular from sketch");
    // Row 0: n2, n4, n0 (in that left-to-right order).
    assert!((g.nodes[2].center.y - g.nodes[4].center.y).abs() < 1e-6);
    assert!((g.nodes[4].center.y - g.nodes[0].center.y).abs() < 1e-6);
    assert!(g.nodes[2].center.x < g.nodes[4].center.x && g.nodes[4].center.x < g.nodes[0].center.x);
    // Row 1: n1, n3, n5.
    assert!((g.nodes[1].center.y - g.nodes[3].center.y).abs() < 1e-6);
    assert!((g.nodes[3].center.y - g.nodes[5].center.y).abs() < 1e-6);
    assert!(g.nodes[1].center.x < g.nodes[3].center.x && g.nodes[3].center.x < g.nodes[5].center.x);
    assert!(
        g.nodes[0].center.y < g.nodes[1].center.y - 10.0,
        "sketch row order preserved"
    );

    // Overlapping sketch items must still be placed without overlap.
    let mut g = Graph::new();
    for i in 0..5 {
        let (x, y) = match i {
            0 => (0.0, 0.0),
            1 => (0.0, 0.0), // exact overlap with node 0
            2 => (200.0, 0.0),
            3 => (0.0, 120.0),
            4 => (0.0, 120.0), // exact overlap with node 3
            _ => unreachable!(),
        };
        g.add_node(Node::new(format!("n{i}"), Point::new(x, y), 60.0, 30.0));
    }
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular from sketch collisions");
}

#[test]
fn tabular_resets_all_edge_routes_and_labels() {
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 100.0, 100.0));
    let c = g.add_node(Node::at("c", 200.0, 0.0));
    let mut e = Edge::new(a, b);
    e.route = vec![Point::new(1.0, 2.0), Point::new(30.0, 40.0)];
    let mut label = raphit::EdgeLabel::new("lbl", 20.0, 10.0);
    label.position = Some(Point::new(15.0, 20.0));
    e.labels.push(label);
    g.add_edge_with(e);
    let mut e2 = Edge::new(b, c);
    e2.route = vec![Point::new(0.0, 0.0), Point::new(5.0, 5.0)];
    g.add_edge_with(e2);
    let mut o = LayoutOptions::default();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular route reset");
    for (i, e) in g.edges.iter().enumerate() {
        assert!(e.route.is_empty(), "edge {i} route should be reset");
    }
    for l in &g.edges[0].labels {
        assert!(l.position.is_none(), "edge label positions should be reset");
    }
    // Other modes reset too.
    o.tabular.mode = TabularMode::SingleRow;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert!(g.edges.iter().all(|e| e.route.is_empty()));
}

#[test]
fn tabular_existing_table_layout_and_alignment() {
    let insets = Insets::new(20.0, 10.0, 5.0, 8.0);
    let mut g = Graph::new();
    let owner = g.add_node(Node::group("table", Point::new(100.0, 100.0), 420.0, 320.0));
    let mut t = Table::new(owner);
    t.insets = insets;
    t.rows.push(Band {
        id: "r0".into(),
        label: None,
        size: 20.0,
        min_size: 60.0,
        inset: Insets::new(0.0, 15.0, 0.0, 0.0),
    });
    t.rows.push(Band {
        id: "r1".into(),
        label: None,
        size: 20.0,
        min_size: 30.0,
        inset: Insets::new(0.0, 15.0, 0.0, 0.0),
    });
    t.columns.push(Band {
        id: "c0".into(),
        label: None,
        size: 20.0,
        min_size: 100.0,
        inset: Insets::new(25.0, 0.0, 0.0, 0.0),
    });
    t.columns.push(Band {
        id: "c1".into(),
        label: None,
        size: 20.0,
        min_size: 50.0,
        inset: Insets::new(25.0, 0.0, 0.0, 0.0),
    });
    let ti = g.add_table(t);
    g.nodes[owner].table = Some(ti);
    g.nodes[owner].group = true;
    g.nodes[owner].group_insets = insets;
    let mut add = |id: &str, r: usize, c: usize, w: f64, h: f64| {
        let mut n = Node::new(id, Point::new(0.0, 0.0), w, h);
        n.parent = Some(owner);
        n.table = Some(ti);
        n.row = Some(r);
        n.column = Some(c);
        g.add_node(n)
    };
    let a = add("a", 0, 0, 60.0, 30.0);
    let b = add("b", 0, 1, 120.0, 40.0);
    let c = add("c", 1, 0, 40.0, 20.0);
    let d = add("d", 1, 1, 80.0, 50.0);
    let mut e = Edge::new(a, b);
    e.route = vec![Point::new(0.0, 0.0), Point::new(10.0, 10.0)];
    g.add_edge_with(e);
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::ExistingTable;
    o.tabular.cell_inset = 8.0;
    o.tabular.horizontal_alignment = raphit::HorizontalAlignment::Left;
    o.tabular.vertical_alignment = raphit::Alignment::Top;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular existing table");
    assert_table_invariants(&g, Orientation::TopToBottom, "tabular existing table");
    assert!(
        g.edges[0].route.is_empty(),
        "ExistingTable resets routes too"
    );

    let band = table_bands(&g, ti, Orientation::TopToBottom);
    let inner = g.nodes[owner].rect().shrink_by(insets);
    // Left/top alignment against the cell content rectangle.
    for (ni, (r, c), w, h) in [
        (a, (0, 0), 60.0, 30.0),
        (b, (0, 1), 120.0, 40.0),
        (c, (1, 0), 40.0, 20.0),
        (d, (1, 1), 80.0, 50.0),
    ] {
        let (rt, _rb) = band.rows[r];
        let (cl, _cr) = band.cols[c];
        let _ = inner;
        let row_inset = g.tables[ti].rows[r].inset;
        let col_inset = g.tables[ti].columns[c].inset;
        let expected_left = cl + row_inset.left + col_inset.left + o.tabular.cell_inset;
        let expected_top = rt + row_inset.top + col_inset.top + o.tabular.cell_inset;
        assert!(
            (g.nodes[ni].rect().left() - expected_left).abs() < 1e-6,
            "left align node {ni}"
        );
        assert!(
            (g.nodes[ni].rect().top() - expected_top).abs() < 1e-6,
            "top align node {ni}"
        );
        assert!((g.nodes[ni].width - w).abs() < 1e-9 && (g.nodes[ni].height - h).abs() < 1e-9);
    }
    // Band minimum sizes are respected.
    assert!(g.tables[ti].rows[0].size >= 60.0 && g.tables[ti].rows[1].size >= 30.0);
    assert!(g.tables[ti].columns[0].size >= 100.0 && g.tables[ti].columns[1].size >= 50.0);

    // Centre/right/bottom alignment: node centres / edges.
    let mut g2 = g.clone();
    o.tabular.horizontal_alignment = raphit::HorizontalAlignment::Right;
    o.tabular.vertical_alignment = raphit::Alignment::Bottom;
    apply_layout(&mut g2, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g2, "tabular existing table right/bottom");
    let band2 = table_bands(&g2, ti, Orientation::TopToBottom);
    for (ni, (r, c)) in [(a, (0, 0)), (b, (0, 1)), (c, (1, 0)), (d, (1, 1))] {
        let (_rt, rb) = band2.rows[r];
        let (_cl, cr) = band2.cols[c];
        let row_inset = g2.tables[ti].rows[r].inset;
        let col_inset = g2.tables[ti].columns[c].inset;
        let expected_right = cr - row_inset.right - col_inset.right - o.tabular.cell_inset;
        let expected_bottom = rb - row_inset.bottom - col_inset.bottom - o.tabular.cell_inset;
        assert!(
            (g2.nodes[ni].rect().right() - expected_right).abs() < 1e-6,
            "right align node {ni}"
        );
        assert!(
            (g2.nodes[ni].rect().bottom() - expected_bottom).abs() < 1e-6,
            "bottom align node {ni}"
        );
    }
}

#[test]
fn tabular_existing_table_rows_only_and_columns_only() {
    // Rows only: one row = one cell.
    let mut g = Graph::new();
    let owner = g.add_node(Node::group("rows", Point::new(0.0, 0.0), 300.0, 120.0));
    let mut t = Table::new(owner);
    t.insets = Insets::new(10.0, 8.0, 6.0, 4.0);
    t.rows.push(Band {
        id: "r0".into(),
        label: None,
        size: 20.0,
        min_size: 40.0,
        inset: Insets::ZERO,
    });
    t.rows.push(Band {
        id: "r1".into(),
        label: None,
        size: 20.0,
        min_size: 40.0,
        inset: Insets::ZERO,
    });
    let ti = g.add_table(t);
    g.nodes[owner].table = Some(ti);
    g.nodes[owner].group_insets = g.tables[ti].insets;
    for (id, r) in [("a", 0usize), ("b", 1usize)] {
        let mut n = Node::new(id, Point::new(0.0, 0.0), 60.0, 30.0);
        n.parent = Some(owner);
        n.table = Some(ti);
        n.row = Some(r);
        g.add_node(n);
    }
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::ExistingTable;
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular existing rows-only");
    assert_table_invariants(&g, Orientation::TopToBottom, "tabular existing rows-only");
    assert!(
        g.nodes[1].rect().bottom() <= g.nodes[2].rect().top(),
        "row 0 above row 1"
    );
    let band = table_bands(&g, ti, Orientation::TopToBottom);
    assert!(g.nodes[1].center.y >= band.rows[0].0 && g.nodes[1].center.y <= band.rows[0].1);
    assert!(g.nodes[2].center.y >= band.rows[1].0 && g.nodes[2].center.y <= band.rows[1].1);

    // Columns only.
    let mut g = Graph::new();
    let owner = g.add_node(Node::group("cols", Point::new(0.0, 0.0), 300.0, 120.0));
    let mut t = Table::new(owner);
    t.insets = Insets::new(6.0, 12.0, 4.0, 10.0);
    t.columns.push(Band {
        id: "c0".into(),
        label: None,
        size: 20.0,
        min_size: 60.0,
        inset: Insets::ZERO,
    });
    t.columns.push(Band {
        id: "c1".into(),
        label: None,
        size: 20.0,
        min_size: 60.0,
        inset: Insets::ZERO,
    });
    let ti = g.add_table(t);
    g.nodes[owner].table = Some(ti);
    g.nodes[owner].group_insets = g.tables[ti].insets;
    for (id, c) in [("a", 0usize), ("b", 1usize)] {
        let mut n = Node::new(id, Point::new(0.0, 0.0), 70.0, 30.0);
        n.parent = Some(owner);
        n.table = Some(ti);
        n.column = Some(c);
        g.add_node(n);
    }
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular existing columns-only");
    assert_table_invariants(
        &g,
        Orientation::TopToBottom,
        "tabular existing columns-only",
    );
    assert!(
        g.nodes[1].rect().right() <= g.nodes[2].rect().left(),
        "column 0 left of column 1"
    );
    let band = table_bands(&g, ti, Orientation::TopToBottom);
    assert!(
        g.nodes[1].rect().left() >= band.cols[0].0 - 0.5
            && g.nodes[1].rect().right() <= band.cols[0].1 + 0.5
    );
    assert!(
        g.nodes[2].rect().left() >= band.cols[1].0 - 0.5
            && g.nodes[2].rect().right() <= band.cols[1].1 + 0.5
    );

    // Two independent tables are laid out and stay separated.
    let mut g = Graph::new();
    let mut owners = Vec::new();
    let mut ids = Vec::new();
    for ti0 in 0..2 {
        let owner = g.add_node(Node::group(
            format!("t{ti0}"),
            Point::new(0.0, 0.0),
            120.0,
            80.0,
        ));
        let mut t = Table::new(owner);
        t.rows.push(Band::new("r", 40.0));
        t.columns.push(Band::new("c", 80.0));
        let ti = g.add_table(t);
        g.nodes[owner].table = Some(ti);
        owners.push(owner);
        let mut n = Node::new(format!("n{ti0}"), Point::ZERO, 50.0, 30.0);
        n.parent = Some(owner);
        n.table = Some(ti);
        n.row = Some(0);
        n.column = Some(0);
        ids.push(g.add_node(n));
    }
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular existing two tables");
    assert!(
        g.nodes[ids[0]].center.x < g.nodes[ids[1]].center.x,
        "tables left to right"
    );
    assert!(
        g.nodes[ids[1]].rect().left() >= g.nodes[owners[0]].rect().right(),
        "tables separated"
    );
}

#[test]
fn tabular_existing_table_errors() {
    // No table at all.
    let mut g = flat_nodes(3);
    let mut o = LayoutOptions::default();
    o.tabular.mode = TabularMode::ExistingTable;
    assert!(matches!(
        apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err(),
        LayoutError::InvalidTable(_)
    ));

    // Table with two nodes in the same cell.
    let mut st = SynthTable::new(&[(60.0, 40.0)], &[(80.0, 50.0)], Insets::ZERO);
    let a = st.leaf("a", Some(0), Some(0), 40.0, 20.0, 0.0, 0.0);
    let b = st.leaf("b", Some(0), Some(0), 40.0, 20.0, 10.0, 0.0);
    let _ = (a, b);
    let mut g = st.g;
    let err = apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err();
    match err {
        LayoutError::InvalidTable(msg) => assert!(
            msg.contains("more than one")
                || msg.contains("one node per cell")
                || msg.contains("cell"),
            "{msg}"
        ),
        other => panic!("expected InvalidTable, got {other:?}"),
    }

    // Node without row/column metadata.
    let mut st = SynthTable::new(&[(60.0, 40.0)], &[(80.0, 50.0)], Insets::ZERO);
    st.leaf("a", Some(0), Some(0), 40.0, 20.0, 0.0, 0.0);
    st.leaf("missing", None, None, 40.0, 20.0, 10.0, 0.0);
    let mut g = st.g;
    assert!(matches!(
        apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err(),
        LayoutError::InvalidTable(_)
    ));

    // Node outside every table.
    let mut st = SynthTable::new(&[(60.0, 40.0)], &[(80.0, 50.0)], Insets::ZERO);
    st.leaf("a", Some(0), Some(0), 40.0, 20.0, 0.0, 0.0);
    let outsider = st.g.add_node(Node::at("outsider", 500.0, 500.0));
    let _ = outsider;
    let mut g = st.g;
    assert!(matches!(
        apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err(),
        LayoutError::InvalidTable(_)
    ));

    // A group node inside a table is rejected (it would share cells).
    let mut st = SynthTable::new(&[(60.0, 40.0), (60.0, 40.0)], &[(80.0, 50.0)], Insets::ZERO);
    let grp = st.g.add_node({
        let mut n = Node::group("grp", Point::new(0.0, 0.0), 50.0, 30.0);
        n.parent = Some(st.owner);
        n.table = Some(st.ti);
        n.row = Some(0);
        n.column = Some(0);
        n
    });
    let mut child = Node::new("child", Point::new(0.0, 0.0), 30.0, 20.0);
    child.parent = Some(grp);
    child.table = Some(st.ti);
    child.row = Some(1);
    child.column = Some(0);
    st.g.add_node(child);
    let mut g = st.g;
    assert!(matches!(
        apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err(),
        LayoutError::InvalidTable(_)
    ));

    // ExistingTable requires cells: a table without rows and columns is invalid.
    let mut g = Graph::new();
    let owner = g.add_node(Node::group("empty", Point::new(0.0, 0.0), 100.0, 80.0));
    let mut t = Table::new(owner);
    t.insets = Insets::ZERO;
    let ti = g.add_table(t);
    g.nodes[owner].table = Some(ti);
    let mut n = Node::new("a", Point::ZERO, 40.0, 20.0);
    n.parent = Some(owner);
    n.table = Some(ti);
    g.add_node(n);
    assert!(matches!(
        apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap_err(),
        LayoutError::InvalidTable(_)
    ));

    // Other tabular modes reject graphs containing table nodes: they would
    // invalidate the fixed cell membership.
    let mut swim = sample("examples/swimlanes.graphml");
    let mut o2 = LayoutOptions::default();
    o2.tabular.mode = TabularMode::AutoSize;
    assert!(matches!(
        apply_layout(&mut swim, LayoutKind::Tabular, &o2).unwrap_err(),
        LayoutError::InvalidTable(_)
    ));
}

#[test]
fn tabular_groups_and_samples() {
    // A top-level group acts as one cell item; its children are arranged
    // recursively and the group box encloses them.
    let mut g = Graph::new();
    let grp = g.add_node(Node::group("grp", Point::new(0.0, 0.0), 100.0, 50.0));
    let c1 = g.add_child(grp, Node::new("c1", Point::ZERO, 60.0, 30.0));
    let c2 = g.add_child(grp, Node::new("c2", Point::ZERO, 50.0, 30.0));
    let solo = g.add_node(Node::new("solo", Point::ZERO, 60.0, 30.0));
    g.add_edge(c1, c2);
    g.add_edge(c2, solo);
    let o = LayoutOptions::default();
    apply_layout(&mut g, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&g, "tabular group");
    assert!(g.nodes[grp].rect().contains_rect(&g.nodes[c1].rect()));
    assert!(g.nodes[grp].rect().contains_rect(&g.nodes[c2].rect()));
    for e in &g.edges {
        assert!(e.route.is_empty());
    }

    // A real 72-node sample: only nodes are placed and routes are reset.
    let mut demo = sample("demos/showcase/layoutstyles/tabular.graphml");
    apply_layout(&mut demo, LayoutKind::Tabular, &o).unwrap();
    assert_clean(&demo, "tabular demo sample");
    assert_eq!(demo.nodes.len(), 72);
    assert!(validation::node_overlaps(&demo, 0.75).is_empty());
    // Determinism.
    let mut again = sample("demos/showcase/layoutstyles/tabular.graphml");
    apply_layout(&mut again, LayoutKind::Tabular, &o).unwrap();
    assert_eq!(demo, again);
}

// ===========================================================================
// Swimlane > Hierarchic
// ===========================================================================

fn run(g: &mut Graph, kind: LayoutKind, options: &LayoutOptions) {
    apply_layout(g, kind, options).unwrap_or_else(|e| panic!("layout failed: {e}"));
}

#[test]
fn hierarchic_swimlanes_sample() {
    let before = sample("examples/swimlanes.graphml");
    let mut g = before.clone();
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    o.orientation = Orientation::TopToBottom;
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic swimlanes");
    assert_rows_cols_unchanged(&before, &g, "hierarchic swimlanes");
    assert_table_invariants(&g, o.orientation, "hierarchic swimlanes");
    assert_orthogonal_routes(&g, "hierarchic swimlanes");
    assert_all_routed(&g, "hierarchic swimlanes");
    assert_inside_band_margin(
        &g,
        o.orientation,
        o.swimlane.min_insets,
        "hierarchic swimlanes",
    );
    // The table owner encloses everything.
    let t = &g.tables[0];
    let table_rect = g.nodes[t.node].rect();
    for (i, n) in g.nodes.iter().enumerate() {
        if i != t.node {
            assert!(
                table_rect.contains_rect_with_tolerance(&n.rect(), 0.75),
                "node {i} outside table"
            );
        }
    }
    // The single table is horizontal; no other nodes exist, so the whole
    // drawing equals the table rectangle.
    let b = g.all_bounds();
    assert!(
        (b.left() - table_rect.left()).abs() < 0.75 && (b.top() - table_rect.top()).abs() < 0.75
    );
    // Determinism.
    let mut again = before.clone();
    run(&mut again, LayoutKind::SwimlaneHierarchic, &o);
    assert_eq!(g, again, "hierarchic must be deterministic");
}

#[test]
fn hierarchic_orientation_and_table_arrangement() {
    let before = sample("examples/bpmn/business.graphml");
    for orientation in Orientation::ALL {
        let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
        o.orientation = orientation;
        let mut g = before.clone();
        run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
        let label = format!("hierarchic business {orientation:?}");
        assert_clean(&g, &label);
        assert_rows_cols_unchanged(&before, &g, &label);
        assert_table_invariants(&g, orientation, &label);
        assert_orthogonal_routes(&g, &label);
        let owners = table_owner_ids(&g);
        assert_eq!(owners.len(), 2);
        let a = g.nodes[owners[0]].rect();
        let b = g.nodes[owners[1]].rect();
        match orientation {
            Orientation::TopToBottom | Orientation::BottomToTop => {
                // Tables form a horizontal line with equal heights.
                assert!(
                    (a.top() - b.top()).abs() < 1.0,
                    "{label}: table tops differ {a:?} {b:?}"
                );
                assert!(
                    (a.height - b.height).abs() < 1.0,
                    "{label}: table heights differ"
                );
                assert!(
                    a.right() <= b.left() + 1.0 || b.right() <= a.left() + 1.0,
                    "{label}: tables overlap"
                );
            }
            Orientation::LeftToRight | Orientation::RightToLeft => {
                // Tables form a vertical line with equal widths.
                assert!(
                    (a.left() - b.left()).abs() < 1.0,
                    "{label}: table lefts differ {a:?} {b:?}"
                );
                assert!(
                    (a.width - b.width).abs() < 1.0,
                    "{label}: table widths differ"
                );
                assert!(
                    a.bottom() <= b.top() + 1.0 || b.bottom() <= a.top() + 1.0,
                    "{label}: tables overlap"
                );
            }
        }
    }
}

#[test]
fn hierarchic_all_orientations_on_swimlanes_and_groups() {
    for rel in [
        "examples/swimlanes.graphml",
        "examples/bpmn/lanes_segment.graphml",
        "examples/bpmn/matrix_lanes.graphml",
    ] {
        let before = sample(rel);
        for orientation in Orientation::ALL {
            let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
            o.orientation = orientation;
            let mut g = before.clone();
            run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
            let label = format!("hierarchic {rel} {orientation:?}");
            assert_clean(&g, &label);
            assert_rows_cols_unchanged(&before, &g, &label);
            assert_table_invariants(&g, orientation, &label);
            assert_orthogonal_routes(&g, &label);
            // Any group inside a table stays containing its children.
            for (i, n) in g.nodes.iter().enumerate() {
                if n.group && n.parent.is_some() && n.table.is_some() {
                    for ch in g.direct_children(i) {
                        assert!(
                            n.rect()
                                .contains_rect_with_tolerance(&g.nodes[ch].rect(), 0.75),
                            "{label}: group {i} misses child {ch}"
                        );
                    }
                }
            }
        }
    }
    // Group span in lanes_segment: the inner group encloses both of its children.
    let mut g = sample("examples/bpmn/lanes_segment.graphml");
    let o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    let grp = g
        .nodes
        .iter()
        .position(|n| n.group && n.parent.is_some())
        .unwrap();
    let kids = g.direct_children(grp);
    assert_eq!(kids.len(), 2);
    for k in kids {
        assert!(g.nodes[grp]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[k].rect(), 0.75));
    }
    assert!(
        g.nodes[grp].parent.is_some(),
        "group keeps its table parent"
    );
}

#[test]
fn hierarchic_no_table_fallback_is_layered() {
    // Pure chain: layers go top to bottom.
    let mut g = Graph::new();
    let mut prev = g.add_node(Node::at("n0", 0.0, 0.0));
    for i in 1..5 {
        let n = g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        g.add_edge(prev, n);
        prev = n;
    }
    let o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic chain");
    assert_orthogonal_routes(&g, "hierarchic chain");
    for i in 1..5 {
        assert!(
            g.nodes[i].center.y > g.nodes[i - 1].center.y + 1.0,
            "chain layer order"
        );
    }

    // Group fallback: expanded subprocess sample has a top-level group.
    let before = sample("examples/bpmn/expanded_subprocess.graphml");
    let mut g = before.clone();
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic grouped fallback");
    assert_orthogonal_routes(&g, "hierarchic grouped fallback");
    assert_rows_cols_unchanged(&before, &g, "hierarchic grouped fallback");
    let grp = g.nodes.iter().position(|n| n.group).unwrap();
    for ch in g.direct_children(grp) {
        assert!(g.nodes[grp]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[ch].rect(), 0.75));
    }
}

#[test]
fn hierarchic_rows_only_and_columns_only_tables() {
    // Rows only: rows are layers, nodes in a row get a horizontal rank.
    let mut st = SynthTable::new(&[(70.0, 40.0), (70.0, 40.0)], &[], Insets::ZERO);
    let a = st.leaf("a", Some(0), None, 60.0, 30.0, 0.0, 0.0);
    let b = st.leaf("b", Some(0), None, 60.0, 30.0, 0.0, 0.0);
    let c = st.leaf("c", Some(1), None, 60.0, 30.0, 0.0, 0.0);
    let d = st.leaf("d", Some(1), None, 60.0, 30.0, 0.0, 0.0);
    st.edge(a, b);
    st.edge(a, c);
    st.edge(b, d);
    st.edge(c, d);
    let mut g = st.g;
    let o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic rows-only");
    assert_orthogonal_routes(&g, "hierarchic rows-only");
    assert_table_invariants(&g, Orientation::TopToBottom, "hierarchic rows-only");
    assert!(
        g.nodes[c].center.y > g.nodes[a].center.y + 1.0,
        "row 0 above row 1"
    );
    assert!(g.nodes[d].center.y > g.nodes[b].center.y + 1.0);
    assert!(
        g.nodes[a].center.x < g.nodes[b].center.x,
        "a before b within row 0"
    );
    assert!(
        g.nodes[c].center.x < g.nodes[d].center.x,
        "c before d within row 1"
    );
    assert!(
        (g.nodes[b].center.x - g.nodes[c].center.x).abs() < 1.0,
        "rank alignment across rows"
    );

    // Columns only: columns are lanes, rank gives y.
    let mut st = SynthTable::new(&[], &[(70.0, 40.0), (70.0, 40.0)], Insets::ZERO);
    let x = st.leaf("x", None, Some(0), 60.0, 30.0, 0.0, 0.0);
    let y = st.leaf("y", None, Some(0), 60.0, 30.0, 0.0, 0.0);
    let z = st.leaf("z", None, Some(1), 60.0, 30.0, 0.0, 0.0);
    st.edge(x, z);
    st.edge(y, z);
    let mut g = st.g;
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic columns-only");
    assert_orthogonal_routes(&g, "hierarchic columns-only");
    assert_table_invariants(&g, Orientation::TopToBottom, "hierarchic columns-only");
    assert!(
        (g.nodes[x].center.y - g.nodes[y].center.y).abs() < 1.0,
        "x,y same rank"
    );
    assert!(g.nodes[z].center.y > g.nodes[x].center.y + 1.0, "z below x");
    assert!(
        g.nodes[z].center.x > g.nodes[x].center.x + 1.0,
        "z in the right column"
    );
}

#[test]
fn hierarchic_options_compact_layers_and_routing() {
    let before = sample("examples/swimlanes.graphml");
    // compact_swimlanes=false keeps the original larger band sizes.
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    o.swimlane.compact_swimlanes = true;
    let mut compact = before.clone();
    run(&mut compact, LayoutKind::SwimlaneHierarchic, &o);
    o.swimlane.compact_swimlanes = false;
    let mut roomy = before.clone();
    run(&mut roomy, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&compact, "hierarchic compact");
    assert_clean(&roomy, "hierarchic roomy");
    assert_table_invariants(&compact, Orientation::TopToBottom, "hierarchic compact");
    assert_table_invariants(&roomy, Orientation::TopToBottom, "hierarchic roomy");
    assert!(
        roomy.nodes[0].width * roomy.nodes[0].height
            > compact.nodes[0].width * compact.nodes[0].height * 1.2,
        "compact_swimlanes should shrink the table: {}x{} vs {}x{}",
        roomy.nodes[0].width,
        roomy.nodes[0].height,
        compact.nodes[0].width,
        compact.nodes[0].height
    );

    // Routing style: Straight produces two-point clipped routes; Polyline uses
    // the obstacle-avoiding polyline router.
    let mut straight = before.clone();
    o.swimlane.compact_swimlanes = true;
    o.swimlane.routing = raphit::RoutingStyle::Straight;
    run(&mut straight, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&straight, "hierarchic straight");
    for (i, e) in straight.edges.iter().enumerate() {
        assert_eq!(
            e.route.len(),
            2,
            "straight edge {i} should be a 2-point route"
        );
    }
    assert!(validation::boundary_endpoint_issues(&straight, 1.0).is_empty());

    let mut poly = before.clone();
    o.swimlane.routing = raphit::RoutingStyle::Polyline;
    run(&mut poly, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&poly, "hierarchic polyline");
    assert_orthogonal_routes(&poly, "hierarchic polyline");
}

#[test]
fn hierarchic_layer_assignment_policies() {
    // a -> b -> c -> d plus a -> d.  Topmost/Optimal puts d below c; BFS puts
    // d in the same layer as b.
    let build = || {
        let mut g = Graph::new();
        for i in 0..4 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        g.add_edge(0, 1);
        g.add_edge(1, 2);
        g.add_edge(2, 3);
        g.add_edge(0, 3);
        g
    };
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    o.swimlane.layer_assignment = raphit::LayerAssignment::Topmost;
    let mut g = build();
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic topmost");
    assert!(
        g.nodes[3].center.y > g.nodes[2].center.y + 1.0,
        "topmost: d below c"
    );

    o.swimlane.layer_assignment = raphit::LayerAssignment::Bfs;
    let mut g = build();
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic bfs");
    assert!(
        (g.nodes[1].center.y - g.nodes[3].center.y).abs() < 1.0,
        "bfs: d shares layer with b"
    );
    assert!(
        g.nodes[2].center.y > g.nodes[1].center.y + 1.0,
        "bfs: c below b"
    );

    // FromSketch on a no-edge graph follows the initial y order.
    let mut g = Graph::new();
    g.add_node(Node::new("top", Point::new(0.0, 0.0), 60.0, 30.0));
    g.add_node(Node::new("mid", Point::new(50.0, 70.0), 60.0, 30.0));
    g.add_node(Node::new("bottom", Point::new(100.0, 140.0), 60.0, 30.0));
    let mut o2 = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    o2.swimlane.from_sketch = true;
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o2);
    assert_clean(&g, "hierarchic from sketch");
    assert!(g.nodes[0].center.y < g.nodes[1].center.y && g.nodes[1].center.y < g.nodes[2].center.y);
    assert_orthogonal_routes(&g, "hierarchic from sketch");
}

#[test]
fn hierarchic_consider_node_labels_and_selected_only() {
    // A huge label grows the cell / table.
    let build = || {
        let mut st = SynthTable::new(&[(50.0, 30.0)], &[(60.0, 40.0)], Insets::ZERO);
        let mut n = Node::new("n", Point::new(0.0, 0.0), 50.0, 30.0);
        n.labels
            .push(raphit::NodeLabel::new("wide label", 260.0, 24.0));
        let idx = st.g.add_node(n);
        st.g.nodes[idx].parent = Some(st.owner);
        st.g.nodes[idx].table = Some(st.ti);
        st.g.nodes[idx].row = Some(0);
        st.g.nodes[idx].column = Some(0);
        st.g
    };
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    o.swimlane.consider_node_labels = false;
    let mut without = build();
    run(&mut without, LayoutKind::SwimlaneHierarchic, &o);
    o.swimlane.consider_node_labels = true;
    let mut with = build();
    run(&mut with, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&with, "hierarchic labels");
    assert_clean(&without, "hierarchic no labels");
    assert!(
        with.nodes[0].width > without.nodes[0].width + 100.0,
        "large label should widen the table: {} vs {}",
        with.nodes[0].width,
        without.nodes[0].width
    );

    // selected_only is accepted and still yields a structurally clean layout.
    let mut g = sample("examples/swimlanes.graphml");
    o.swimlane.consider_node_labels = false;
    o.swimlane.selected_only = true;
    o.selected_nodes = vec![1, 2, 3];
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic selected only");
    assert_orthogonal_routes(&g, "hierarchic selected only");
}

#[test]
fn hierarchic_degenerate_graphs() {
    let o = LayoutOptions::for_kind(LayoutKind::SwimlaneHierarchic);
    // Empty.
    let mut g = Graph::new();
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert!(g.nodes.is_empty());
    // Singleton.
    let mut g = Graph::new();
    g.add_node(Node::new("only", Point::new(0.0, 0.0), 70.0, 30.0));
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic singleton");
    // Disconnected.
    let mut g = Graph::new();
    g.add_node(Node::at("a", 0.0, 0.0));
    g.add_node(Node::at("b", 400.0, 0.0));
    g.add_node(Node::at("c", 0.0, 400.0));
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic disconnected");
    // Self loop and parallel edges.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 200.0));
    g.add_edge(a, a);
    g.add_edge(a, b);
    g.add_edge(a, b);
    g.add_edge(b, a);
    run(&mut g, LayoutKind::SwimlaneHierarchic, &o);
    assert_clean(&g, "hierarchic self-loop/parallel");
    assert_orthogonal_routes(&g, "hierarchic self-loop/parallel");
    assert!(
        g.edges[0].route.len() >= 4,
        "self loop should have a rectangular route"
    );
    assert_eq!(g.edges[1].route.len() >= 2, true);
    assert_eq!(g.edges[2].route.len() >= 2, true);
}

// ===========================================================================
// Swimlane > Organic
// ===========================================================================

#[test]
fn organic_swimlanes_sample() {
    let before = sample("examples/swimlanes.graphml");
    let mut g = before.clone();
    let o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic swimlanes");
    assert_rows_cols_unchanged(&before, &g, "organic swimlanes");
    assert_table_invariants(&g, Orientation::TopToBottom, "organic swimlanes");
    assert_orthogonal_routes(&g, "organic swimlanes");
    assert_all_routed(&g, "organic swimlanes");
    assert_inside_band_margin(
        &g,
        Orientation::TopToBottom,
        o.swimlane.min_insets,
        "organic swimlanes",
    );
    assert!(validation::node_overlaps(&g, 0.75).is_empty());
    // Determinism: same seed => identical drawing.
    let mut again = before.clone();
    run(&mut again, LayoutKind::SwimlaneOrganic, &o);
    assert_eq!(g, again, "organic must be deterministic");
}

#[test]
fn organic_orientation_and_compactness() {
    let before = sample("examples/swimlanes.graphml");
    for orientation in Orientation::ALL {
        let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
        o.orientation = orientation;
        let mut g = before.clone();
        run(&mut g, LayoutKind::SwimlaneOrganic, &o);
        let label = format!("organic swimlanes {orientation:?}");
        assert_clean(&g, &label);
        assert_rows_cols_unchanged(&before, &g, &label);
        assert_table_invariants(&g, orientation, &label);
        assert_orthogonal_routes(&g, &label);
    }

    // Compact swimlanes shrink the bands; the roomy variant keeps the old
    // band sizes as lower bounds.
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
    o.swimlane.compact_swimlanes = true;
    let mut compact = before.clone();
    run(&mut compact, LayoutKind::SwimlaneOrganic, &o);
    o.swimlane.compact_swimlanes = false;
    let mut roomy = before.clone();
    run(&mut roomy, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&compact, "organic compact");
    assert_clean(&roomy, "organic roomy");
    assert_table_invariants(&compact, Orientation::TopToBottom, "organic compact");
    assert_table_invariants(&roomy, Orientation::TopToBottom, "organic roomy");
    let area = |g: &Graph| g.nodes[0].width * g.nodes[0].height;
    assert!(
        area(&roomy) > area(&compact) * 1.2,
        "compact swimlanes should be smaller: {} vs {}",
        area(&roomy),
        area(&compact)
    );
    // Determinism across compactness too.
    let mut roomy_again = before.clone();
    run(&mut roomy_again, LayoutKind::SwimlaneOrganic, &o);
    assert_eq!(roomy, roomy_again, "organic roomy deterministic");
}

#[test]
fn organic_table_arrangement_for_business() {
    let before = sample("examples/bpmn/business.graphml");
    for orientation in [Orientation::TopToBottom, Orientation::LeftToRight] {
        let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
        o.orientation = orientation;
        let mut g = before.clone();
        run(&mut g, LayoutKind::SwimlaneOrganic, &o);
        let label = format!("organic business {orientation:?}");
        assert_clean(&g, &label);
        assert_table_invariants(&g, orientation, &label);
        assert_orthogonal_routes(&g, &label);
        let owners = table_owner_ids(&g);
        let a = g.nodes[owners[0]].rect();
        let b = g.nodes[owners[1]].rect();
        match orientation {
            Orientation::TopToBottom => {
                assert!(
                    (a.top() - b.top()).abs() < 1.0,
                    "{label}: top aligned tables {a:?} {b:?}"
                );
                assert!(
                    a.right() <= b.left() + 1.0 || b.right() <= a.left() + 1.0,
                    "{label}: tables overlap"
                );
            }
            _ => {
                assert!(
                    (a.left() - b.left()).abs() < 1.0,
                    "{label}: left aligned tables {a:?} {b:?}"
                );
                assert!(
                    a.bottom() <= b.top() + 1.0 || b.bottom() <= a.top() + 1.0,
                    "{label}: tables overlap"
                );
            }
        }
    }
}

#[test]
fn organic_rows_only_columns_only_and_allow_overlaps() {
    let make_rows = || {
        let mut st = SynthTable::new(&[(70.0, 40.0), (70.0, 40.0)], &[], Insets::ZERO);
        let a = st.leaf("a", Some(0), None, 60.0, 30.0, 0.0, 0.0);
        let b = st.leaf("b", Some(0), None, 60.0, 30.0, 50.0, 0.0);
        let c = st.leaf("c", Some(0), None, 60.0, 30.0, 100.0, 0.0);
        let d = st.leaf("d", Some(1), None, 60.0, 30.0, 0.0, 80.0);
        let e = st.leaf("e", Some(1), None, 60.0, 30.0, 50.0, 80.0);
        st.edge(a, d);
        st.edge(b, e);
        let _ = (c, d, e);
        st.g
    };
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
    let mut g = make_rows();
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic rows-only");
    assert_table_invariants(&g, Orientation::TopToBottom, "organic rows-only");
    assert_orthogonal_routes(&g, "organic rows-only");
    assert!(validation::node_overlaps(&g, 0.75).is_empty());
    assert!(
        g.nodes[1].center.y < g.nodes[4].center.y,
        "row 0 above row 1"
    );

    // Columns only.
    let mut st = SynthTable::new(&[], &[(70.0, 40.0), (70.0, 40.0)], Insets::ZERO);
    let a = st.leaf("a", None, Some(0), 60.0, 30.0, 0.0, 0.0);
    let b = st.leaf("b", None, Some(0), 60.0, 30.0, 0.0, 50.0);
    let c = st.leaf("c", None, Some(1), 60.0, 30.0, 80.0, 0.0);
    let d = st.leaf("d", None, Some(1), 60.0, 30.0, 80.0, 50.0);
    st.edge(a, c);
    st.edge(b, d);
    let mut g = st.g;
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic columns-only");
    assert_table_invariants(&g, Orientation::TopToBottom, "organic columns-only");
    assert_orthogonal_routes(&g, "organic columns-only");
    assert!(validation::node_overlaps(&g, 0.75).is_empty());
    assert!(
        g.nodes[1].center.x < g.nodes[3].center.x,
        "column 0 left of column 1"
    );

    // Allow overlapping nodes: all three nodes live in the same cell and may
    // overlap; with the default the same table is overlap free.
    let make_cell = || {
        let mut st = SynthTable::new(&[(90.0, 40.0)], &[(100.0, 40.0)], Insets::ZERO);
        let a = st.leaf("a", Some(0), Some(0), 50.0, 30.0, 10.0, 10.0);
        let b = st.leaf("b", Some(0), Some(0), 50.0, 30.0, 20.0, 20.0);
        let c = st.leaf("c", Some(0), Some(0), 50.0, 30.0, 30.0, 30.0);
        let _ = (a, b, c);
        st.g
    };
    o.swimlane.allow_overlaps = false;
    let mut g = make_cell();
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic same cell no overlaps");
    assert!(validation::node_overlaps(&g, 0.5).is_empty());
    assert_table_invariants(&g, Orientation::TopToBottom, "organic same cell");
    o.swimlane.allow_overlaps = true;
    let mut g = make_cell();
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_table_invariants(
        &g,
        Orientation::TopToBottom,
        "organic same cell overlaps allowed",
    );
    assert!(
        !validation::node_overlaps(&g, 0.5).is_empty(),
        "allow_overlaps=true should allow the three same-cell nodes to overlap"
    );
}

#[test]
fn organic_min_distance_and_labels() {
    // A rows-only table with three nodes in one lane: a larger minimal node
    // distance grows the table (and the layout still avoids overlaps).
    let make = || {
        let mut st = SynthTable::new(&[(70.0, 40.0)], &[], Insets::ZERO);
        let a = st.leaf("a", Some(0), None, 60.0, 30.0, 0.0, 0.0);
        let b = st.leaf("b", Some(0), None, 60.0, 30.0, 0.0, 0.0);
        let c = st.leaf("c", Some(0), None, 60.0, 30.0, 0.0, 0.0);
        let _ = (a, b, c);
        st.g
    };
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
    o.swimlane.min_node_distance = 8.0;
    let mut small = make();
    run(&mut small, LayoutKind::SwimlaneOrganic, &o);
    o.swimlane.min_node_distance = 70.0;
    let mut large = make();
    run(&mut large, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&small, "organic small gap");
    assert_clean(&large, "organic large gap");
    assert_table_invariants(&large, Orientation::TopToBottom, "organic large gap");
    assert!(
        large.nodes[0].width > small.nodes[0].width + 80.0,
        "min_node_distance should grow the lane: {} vs {}",
        large.nodes[0].width,
        small.nodes[0].width
    );

    // consider_node_labels grows the cell for a huge label, like the other
    // table layouts.
    let make_labelled = || {
        let mut st = SynthTable::new(&[(50.0, 30.0)], &[(60.0, 40.0)], Insets::ZERO);
        let mut n = Node::new("n", Point::ZERO, 50.0, 30.0);
        n.labels
            .push(raphit::NodeLabel::new("wide label", 240.0, 22.0));
        let idx = st.g.add_node(n);
        st.g.nodes[idx].parent = Some(st.owner);
        st.g.nodes[idx].table = Some(st.ti);
        st.g.nodes[idx].row = Some(0);
        st.g.nodes[idx].column = Some(0);
        st.g
    };
    o.swimlane.min_node_distance = 20.0;
    o.swimlane.consider_node_labels = false;
    let mut without = make_labelled();
    run(&mut without, LayoutKind::SwimlaneOrganic, &o);
    o.swimlane.consider_node_labels = true;
    let mut with = make_labelled();
    run(&mut with, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&with, "organic labels");
    assert!(
        with.nodes[0].width > without.nodes[0].width + 80.0,
        "labels widen organic cells"
    );
}

#[test]
fn organic_no_table_fallback_and_groups() {
    let o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
    // Chain + disconnected node: no tables, still a valid organic drawing.
    let mut g = Graph::new();
    let mut prev = g.add_node(Node::at("n0", 0.0, 0.0));
    for i in 1..6 {
        let n = g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        g.add_edge(prev, n);
        prev = n;
    }
    g.add_node(Node::at("island", 400.0, 400.0));
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic chain");
    assert_orthogonal_routes(&g, "organic chain");
    assert!(validation::node_overlaps(&g, 0.75).is_empty());

    // Grouped samples: the subprocess group stays containing its children.
    for rel in [
        "examples/bpmn/expanded_subprocess.graphml",
        "examples/bpmn/different_exception_flows.graphml",
    ] {
        let before = sample(rel);
        let mut g = before.clone();
        run(&mut g, LayoutKind::SwimlaneOrganic, &o);
        let label = format!("organic {rel}");
        assert_clean(&g, &label);
        assert_orthogonal_routes(&g, &label);
        assert_rows_cols_unchanged(&before, &g, &label);
        for (i, n) in g.nodes.iter().enumerate() {
            if n.group && n.parent.is_none() {
                for ch in g.direct_children(i) {
                    assert!(
                        n.rect()
                            .contains_rect_with_tolerance(&g.nodes[ch].rect(), 0.75),
                        "{label}: group {i} misses child {ch}"
                    );
                }
            }
        }
    }
}

#[test]
fn organic_degenerate_graphs_and_iterations() {
    let mut o = LayoutOptions::for_kind(LayoutKind::SwimlaneOrganic);
    let mut g = Graph::new();
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert!(g.nodes.is_empty());
    let mut g = Graph::new();
    g.add_node(Node::new("only", Point::ZERO, 70.0, 30.0));
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic singleton");
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 200.0, 200.0));
    g.add_edge(a, a);
    g.add_edge(a, b);
    g.add_edge(a, b);
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic self-loop/parallel");
    assert_orthogonal_routes(&g, "organic self-loop/parallel");

    // iterations = 0 still produces a valid, overlap-free finite layout.
    o.swimlane.iterations = 0;
    let mut g = sample("examples/swimlanes.graphml");
    run(&mut g, LayoutKind::SwimlaneOrganic, &o);
    assert_clean(&g, "organic zero iterations");
    assert_table_invariants(&g, Orientation::TopToBottom, "organic zero iterations");
}

// ===========================================================================
// BPMN layout
// ===========================================================================

fn bpmn_options() -> LayoutOptions {
    LayoutOptions::for_kind(LayoutKind::Bpmn)
}

fn pool_owner(g: &Graph, node: usize) -> Option<usize> {
    let owners: BTreeSet<usize> = g
        .tables
        .iter()
        .filter(|t| g.nodes[t.node].parent.is_none())
        .map(|t| t.node)
        .collect();
    let mut cur = Some(node);
    while let Some(i) = cur {
        if owners.contains(&i) {
            return Some(i);
        }
        cur = g.nodes.get(i).and_then(|n| n.parent);
    }
    None
}

#[test]
fn bpmn_full_layout_all_samples() {
    for rel in sample_files() {
        let before = sample(rel);
        let mut g = before.clone();
        let o = bpmn_options();
        run(&mut g, LayoutKind::Bpmn, &o);
        let label = format!("bpmn {rel}");
        assert_clean(&g, &label);
        assert_orthogonal_routes(&g, &label);
        assert_all_routed(&g, &label);
        assert_rows_cols_unchanged(&before, &g, &label);
        assert_table_invariants(&g, Orientation::TopToBottom, &label);
        assert_eq!(g.tables.len(), before.tables.len());
        assert_eq!(g.edges.len(), before.edges.len());
    }
    // The originally overlapping group in different_exception_flows is clean
    // after BPMN layout (already covered by assert_clean, asserted explicitly
    // here so the regression is documented).
    let mut g = sample("examples/bpmn/different_exception_flows.graphml");
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    assert!(validation::node_overlaps(&g, 0.75).is_empty());
    assert!(validation::group_containment_violations(&g, 0.75).is_empty());

    // Determinism on two representative samples.
    for rel in [
        "examples/bpmn/business.graphml",
        "examples/bpmn/simple_bpmn_model.graphml",
    ] {
        let mut a = sample(rel);
        let mut b = sample(rel);
        run(&mut a, LayoutKind::Bpmn, &bpmn_options());
        run(&mut b, LayoutKind::Bpmn, &bpmn_options());
        assert_eq!(a, b, "bpmn deterministic on {rel}");
    }
}

#[test]
fn bpmn_automatic_orientation_is_sensible() {
    // Horizontal lane pools -> LeftToRight: pools are stacked (same left) and
    // sequence flows move left to right.
    let mut g = sample("examples/bpmn/business.graphml");
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    let owners = table_owner_ids(&g);
    assert_eq!(owners.len(), 2);
    let a = g.nodes[owners[0]].rect();
    let b = g.nodes[owners[1]].rect();
    assert!(
        (a.left() - b.left()).abs() < 1.0,
        "LTR pools should share their left edge: {a:?} {b:?}"
    );
    assert!(
        a.bottom() <= b.top() + 1.0 || b.bottom() <= a.top() + 1.0,
        "pool rectangles overlap"
    );
    assert!(
        b.width > 300.0 && a.width > 300.0,
        "pools should be wide for a horizontal flow"
    );

    let mut seq = 0usize;
    let mut forward = 0usize;
    for e in &g.edges {
        if pool_owner(&g, e.source) == pool_owner(&g, e.target)
            && e.directed
            && !e.line_type.as_deref().unwrap_or("").contains("dash")
            && !e.line_type.as_deref().unwrap_or("").contains("dot")
        {
            seq += 1;
            if g.nodes[e.target].center.x > g.nodes[e.source].center.x + 0.5 {
                forward += 1;
            }
        }
    }
    assert!(seq > 10, "expected many sequence flows, got {seq}");
    assert!(
        forward * 10 >= seq * 7,
        "sequence flows should mostly point right: {forward}/{seq}"
    );

    // Gateways stay on the flow: all outgoing sequence flows of a gateway go
    // to the right in LTR.
    for (i, n) in g.nodes.iter().enumerate() {
        if n.style.as_deref().is_some_and(|s| s.contains("Gateway")) {
            for e in &g.edges {
                if e.source == i
                    && pool_owner(&g, e.source) == pool_owner(&g, e.target)
                    && !e.line_type.as_deref().unwrap_or("").contains("dash")
                    && !e.line_type.as_deref().unwrap_or("").contains("dot")
                {
                    assert!(
                        g.nodes[e.target].center.x > n.center.x + 0.5,
                        "gateway {i} has a non-forward sequence flow to {}",
                        e.target
                    );
                }
            }
        }
    }

    // Vertical swimlanes (columns are lanes) -> TopToBottom: every sequence
    // flow points downward.
    let mut g = sample("examples/bpmn/vertical_swimlanes.graphml");
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    assert_eq!(g.tables.len(), 1);
    for (ei, e) in g.edges.iter().enumerate() {
        assert!(
            g.nodes[e.target].center.y > g.nodes[e.source].center.y + 0.5,
            "vertical_swimlanes sequence flow {ei} should point down"
        );
    }

    // Wide table-less process -> LeftToRight: mostly rightward flow.
    let mut g = sample("examples/bpmn/process_normal_flow.graphml");
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    let mut rightward = 0usize;
    for e in &g.edges {
        if g.nodes[e.target].center.x > g.nodes[e.source].center.x + 0.5 {
            rightward += 1;
        }
    }
    assert!(
        rightward >= 5,
        "wide process should be laid out left to right: {rightward}/{}",
        g.edges.len()
    );
}

#[test]
fn bpmn_explicit_orientation_overrides_automatic() {
    // Force TopToBottom on the horizontal lane-pool business sample: the pools
    // are now placed side by side.
    let before = sample("examples/bpmn/business.graphml");
    let mut o = bpmn_options();
    o.bpmn.automatic_orientation = false;
    o.orientation = Orientation::TopToBottom;
    let mut g = before.clone();
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn business forced TTB");
    assert_table_invariants(&g, Orientation::TopToBottom, "bpmn business forced TTB");
    assert_orthogonal_routes(&g, "bpmn business forced TTB");
    let owners = table_owner_ids(&g);
    let a = g.nodes[owners[0]].rect();
    let b = g.nodes[owners[1]].rect();
    assert!(
        (a.top() - b.top()).abs() < 1.0,
        "TTB pools share a top edge: {a:?} {b:?}"
    );
    assert!(
        a.right() <= b.left() + 1.0 || b.right() <= a.left() + 1.0,
        "TTB pools overlap"
    );

    // Force LeftToRight on the vertical swimlanes sample and keep all invariants.
    let before = sample("examples/bpmn/vertical_swimlanes.graphml");
    let mut o = bpmn_options();
    o.bpmn.automatic_orientation = false;
    o.orientation = Orientation::LeftToRight;
    let mut g = before.clone();
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn vertical forced LTR");
    assert_table_invariants(&g, Orientation::TopToBottom, "bpmn vertical forced LTR");
    assert_orthogonal_routes(&g, "bpmn vertical forced LTR");
    assert_rows_cols_unchanged(&before, &g, "bpmn vertical forced LTR");

    // A matrix-lane pool with explicit LTR still respects cells.
    let before = sample("examples/bpmn/lanes_segment.graphml");
    let mut g = before.clone();
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn lanes_segment forced LTR");
    assert_table_invariants(
        &g,
        Orientation::TopToBottom,
        "bpmn lanes_segment forced LTR",
    );
    assert_orthogonal_routes(&g, "bpmn lanes_segment forced LTR");
}

#[test]
fn bpmn_route_selected_edges_mode() {
    let mut base = sample("examples/bpmn/simple_bpmn_model.graphml");
    let mut o = bpmn_options();
    run(&mut base, LayoutKind::Bpmn, &o);
    let full = base.clone();
    assert_orthogonal_routes(&full, "bpmn full before selected routing");

    // Only edge 0 is selected: its old (corrupt) route is replaced, every other
    // route and all node geometry stay exactly as they were.
    o.bpmn.mode = raphit::BpmnLayoutMode::RouteSelectedEdges;
    o.selected_edges = vec![0];
    o.selected_nodes.clear();
    let mut g = base.clone();
    g.edges[0].route = vec![Point::new(0.0, 0.0), Point::new(1.0, 1.0)];
    run(&mut g, LayoutKind::Bpmn, &o);
    for (i, n) in g.nodes.iter().enumerate() {
        assert_eq!(
            n.center, full.nodes[i].center,
            "route-selected moved node {i}"
        );
        assert_eq!(n.width, full.nodes[i].width);
        assert_eq!(n.height, full.nodes[i].height);
    }
    for (i, e) in g.edges.iter().enumerate() {
        if i == 0 {
            assert!(e.route.len() >= 2);
            assert!(e.route != vec![Point::new(0.0, 0.0), Point::new(1.0, 1.0)]);
        } else {
            assert_eq!(
                e.route, full.edges[i].route,
                "non-selected edge {i} route changed"
            );
            assert_eq!(
                e.labels, full.edges[i].labels,
                "non-selected edge {i} labels changed"
            );
        }
    }
    assert_orthogonal_routes(&g, "bpmn route selected edge");

    // Selection by node: all edges incident to node 2 are rerouted; all others
    // are untouched.
    o.selected_edges.clear();
    o.selected_nodes = vec![2];
    let mut g = base.clone();
    let incident: Vec<usize> = (0..g.edges.len())
        .filter(|&ei| g.edges[ei].source == 2 || g.edges[ei].target == 2)
        .collect();
    assert!(!incident.is_empty());
    for &ei in &incident {
        g.edges[ei].route = vec![Point::new(2.0, 2.0), Point::new(3.0, 3.0)];
    }
    run(&mut g, LayoutKind::Bpmn, &o);
    for (i, n) in g.nodes.iter().enumerate() {
        assert_eq!(
            n.center, full.nodes[i].center,
            "node-selected moved node {i}"
        );
    }
    for ei in 0..g.edges.len() {
        if incident.contains(&ei) {
            assert!(
                g.edges[ei].route.len() >= 2
                    && g.edges[ei].route != vec![Point::new(2.0, 2.0), Point::new(3.0, 3.0)]
            );
        } else {
            assert_eq!(
                g.edges[ei].route, full.edges[ei].route,
                "edge {ei} not at selected node changed"
            );
        }
    }
    assert_orthogonal_routes(&g, "bpmn route at selected node");

    // No selection at all -> route everything (nodes stay put).
    o.selected_edges.clear();
    o.selected_nodes.clear();
    let mut g = base.clone();
    for e in &mut g.edges {
        e.route.clear();
    }
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_all_routed(&g, "bpmn route selected all fallback");
    assert_orthogonal_routes(&g, "bpmn route selected all fallback");
    for (i, n) in g.nodes.iter().enumerate() {
        assert_eq!(n.center, full.nodes[i].center);
    }
}

#[test]
fn bpmn_integrate_selected_elements_mode() {
    let mut g = Graph::new();
    for (i, x) in [0.0, 200.0, 400.0, 600.0, 0.0].iter().enumerate() {
        g.add_node(Node::new(format!("n{i}"), Point::new(*x, 0.0), 60.0, 40.0));
    }
    g.add_edge(4, 1);
    g.add_edge(1, 2);
    g.add_edge(2, 3);
    let before = g.clone();
    let mut o = LayoutOptions::default();
    o.bpmn.mode = raphit::BpmnLayoutMode::IntegrateSelectedElements;
    o.bpmn.automatic_orientation = false;
    o.orientation = Orientation::TopToBottom;
    o.selected_nodes = vec![4];
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn integrate selected");
    assert_orthogonal_routes(&g, "bpmn integrate selected");
    for i in 0..4 {
        assert_eq!(
            g.nodes[i].center, before.nodes[i].center,
            "fixed node {i} moved"
        );
        assert_eq!(g.nodes[i].width, before.nodes[i].width);
        assert_eq!(g.nodes[i].height, before.nodes[i].height);
    }
    assert_ne!(
        g.nodes[4].center, before.nodes[4].center,
        "selected node should be integrated"
    );
    assert!(
        validation::node_overlaps(&g, 0.0).is_empty(),
        "integrated node overlaps a fixed node"
    );
    // Edges incident to the integrated node are explicitly routed.
    for (ei, e) in g.edges.iter().enumerate() {
        if e.source == 4 || e.target == 4 {
            assert!(e.route.len() >= 2, "integrated edge {ei} missing route");
        }
    }

    // Empty selection behaves like a full layout.
    let before = sample("examples/bpmn/simple_bpmn_model.graphml");
    let mut integrate = before.clone();
    let mut full = before.clone();
    let mut oi = bpmn_options();
    oi.bpmn.mode = raphit::BpmnLayoutMode::IntegrateSelectedElements;
    let mut of = bpmn_options();
    of.bpmn.mode = raphit::BpmnLayoutMode::FullLayout;
    run(&mut integrate, LayoutKind::Bpmn, &oi);
    run(&mut full, LayoutKind::Bpmn, &of);
    assert_eq!(
        integrate, full,
        "empty-selection integrate should equal full layout"
    );

    // A selected group (expanded subprocess) is moved with its subtree and the
    // resulting drawing stays clean.
    let before = sample("examples/bpmn/expanded_subprocess.graphml");
    let mut g = before.clone();
    let mut o = bpmn_options();
    run(&mut g, LayoutKind::Bpmn, &o);
    let group = g.nodes.iter().position(|n| n.group).unwrap();
    let old_bottom = g
        .nodes
        .iter()
        .map(|n| n.rect().bottom())
        .fold(f64::NEG_INFINITY, f64::max);
    o.bpmn.mode = raphit::BpmnLayoutMode::IntegrateSelectedElements;
    o.selected_nodes = vec![group];
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn integrate group");
    assert_orthogonal_routes(&g, "bpmn integrate group");
    assert!(
        g.nodes[group].rect().bottom() > old_bottom + 1.0 || g.nodes[group].rect().top() > 1.0,
        "selected group should be integrated below the existing drawing"
    );
    for ch in g.direct_children(group) {
        assert!(g.nodes[group]
            .rect()
            .contains_rect_with_tolerance(&g.nodes[ch].rect(), 0.75));
    }
}

#[test]
fn bpmn_use_drawing_as_sketch_mode() {
    // Two rows of two nodes: the sketch clustering must reproduce the rows and
    // order nodes inside a row by their initial x.
    let mut g = Graph::new();
    for (i, (x, y)) in [(0.0, 0.0), (200.0, 0.0), (0.0, 120.0), (200.0, 120.0)]
        .iter()
        .enumerate()
    {
        g.add_node(Node::new(format!("n{i}"), Point::new(*x, *y), 60.0, 40.0));
    }
    g.add_edge(0, 2);
    g.add_edge(1, 3);
    let mut o = LayoutOptions::default();
    o.bpmn.mode = raphit::BpmnLayoutMode::UseDrawingAsSketch;
    o.bpmn.automatic_orientation = false;
    o.orientation = Orientation::TopToBottom;
    let before = g.clone();
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn sketch");
    assert_orthogonal_routes(&g, "bpmn sketch");
    assert!(
        (g.nodes[0].center.y - g.nodes[1].center.y).abs() < 1e-6,
        "sketch row 0"
    );
    assert!(
        (g.nodes[2].center.y - g.nodes[3].center.y).abs() < 1e-6,
        "sketch row 1"
    );
    assert!(
        g.nodes[0].center.y < g.nodes[2].center.y - 1.0,
        "sketch row order"
    );
    assert!(
        g.nodes[0].center.x < g.nodes[1].center.x,
        "sketch order row 0"
    );
    assert!(
        g.nodes[2].center.x < g.nodes[3].center.x,
        "sketch order row 1"
    );
    assert!(
        (g.nodes[0].center.x - g.nodes[2].center.x).abs() < 1e-6,
        "sketch column 0 aligned"
    );
    assert!(
        (g.nodes[1].center.x - g.nodes[3].center.x).abs() < 1e-6,
        "sketch column 1 aligned"
    );
    // Deterministic.
    let mut again = before.clone();
    run(&mut again, LayoutKind::Bpmn, &o);
    assert_eq!(g, again, "sketch mode deterministic");

    // Sketch mode on a real pool sample: clean, deterministic, same cell rules.
    let before = sample("examples/bpmn/simple_bpmn_model.graphml");
    let mut o = bpmn_options();
    o.bpmn.mode = raphit::BpmnLayoutMode::UseDrawingAsSketch;
    let mut a = before.clone();
    let mut b = before.clone();
    run(&mut a, LayoutKind::Bpmn, &o);
    run(&mut b, LayoutKind::Bpmn, &o);
    assert_clean(&a, "bpmn sketch sample");
    assert_orthogonal_routes(&a, "bpmn sketch sample");
    assert_table_invariants(&a, Orientation::TopToBottom, "bpmn sketch sample");
    assert_eq!(a, b, "sketch sample deterministic");
}

#[test]
fn bpmn_pools_message_flows_and_lanes() {
    let before = sample("examples/bpmn/business.graphml");
    let mut g = before.clone();
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    let owners = table_owner_ids(&g);
    assert_eq!(owners.len(), 2);
    let pool_rect =
        |g: &Graph, node: usize| -> Rect { g.nodes[pool_owner(g, node).unwrap()].rect() };
    let mut message_edges = 0usize;
    let mut sequence_edges = 0usize;

    for (ei, e) in g.edges.iter().enumerate() {
        let ps = pool_owner(&g, e.source);
        let pt = pool_owner(&g, e.target);
        let lt = e.line_type.as_deref().unwrap_or("");
        let is_message = ps != pt || lt.contains("dashed");
        let is_assoc = lt.contains("dotted") || !e.directed;
        if is_assoc {
            continue;
        }
        assert!(e.route.len() >= 2, "edge {ei} not routed");
        if is_message {
            message_edges += 1;
            if ps != pt && ps.is_some() && pt.is_some() {
                let a = pool_rect(&g, e.source);
                let b = pool_rect(&g, e.target);
                assert!(
                    a.contains_point(e.route[0]) || a.distance_to_point(e.route[0]) < 1.0,
                    "msg edge {ei} does not start in its source pool"
                );
                assert!(
                    b.distance_to_point(*e.route.last().unwrap()) < 1.0,
                    "msg edge {ei} does not end in its target pool"
                );
                // The message flow has to leave the source pool and enter the
                // other: its interior points must contain a point outside both
                // endpoint node rects (the A* route has a real corridor).
                let outside_node = e.route.iter().any(|p| {
                    !g.nodes[e.source].rect().contains_point(*p)
                        && !g.nodes[e.target].rect().contains_point(*p)
                });
                assert!(outside_node, "msg edge {ei} has a degenerate route");
            }
        } else {
            sequence_edges += 1;
        }
    }
    assert!(
        message_edges >= 5,
        "expected message flows between the two pools, got {message_edges}"
    );
    assert!(
        sequence_edges >= 10,
        "expected sequence flows inside pools, got {sequence_edges}"
    );
    assert_eq!(owners.len(), 2);
    // All flow nodes stay in their original pool.
    for i in 0..g.nodes.len() {
        if g.nodes[i].parent.is_some() && !g.nodes[i].group {
            assert_eq!(
                pool_owner(&g, i),
                pool_owner(&before, i),
                "node {i} left its pool"
            );
        }
    }

    // Collaboration: two pools with a pure message exchange; every message
    // flow is routed orthogonally between the pools.
    let mut g = sample("examples/bpmn/collaboration.graphml");
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    assert_clean(&g, "bpmn collaboration");
    assert_orthogonal_routes(&g, "bpmn collaboration");
    let mut cross = 0usize;
    for e in &g.edges {
        if pool_owner(&g, e.source) != pool_owner(&g, e.target) {
            cross += 1;
            assert!(e.route.len() >= 2);
            assert_eq!(pool_owner(&g, e.source).is_some(), true);
            assert_eq!(pool_owner(&g, e.target).is_some(), true);
        }
    }
    assert!(
        cross > 0,
        "collaboration should contain cross-pool message flows"
    );

    // Associations in lanes_segment are routed as well.
    let mut g = sample("examples/bpmn/lanes_segment.graphml");
    run(&mut g, LayoutKind::Bpmn, &bpmn_options());
    assert_clean(&g, "bpmn lanes_segment");
    assert_orthogonal_routes(&g, "bpmn lanes_segment");
    let assoc = g
        .edges
        .iter()
        .filter(|e| e.line_type.as_deref().is_some_and(|s| s.contains("dotted")))
        .count();
    assert!(assoc > 0, "lanes_segment has dotted associations");
    assert!(g.edges.iter().all(|e| e.route.len() >= 2));
}

#[test]
fn bpmn_degenerate_graphs() {
    let o = bpmn_options();
    let mut g = Graph::new();
    run(&mut g, LayoutKind::Bpmn, &o);
    assert!(g.nodes.is_empty());
    let mut g = Graph::new();
    g.add_node(Node::new("only", Point::ZERO, 70.0, 30.0));
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn singleton");

    // Self loop + parallel edges + a disconnected pair.
    let mut g = Graph::new();
    let a = g.add_node(Node::at("a", 0.0, 0.0));
    let b = g.add_node(Node::at("b", 300.0, 0.0));
    let c = g.add_node(Node::at("c", 600.0, 0.0));
    g.add_edge(a, a);
    g.add_edge(a, b);
    g.add_edge(a, b);
    g.add_edge(b, c);
    run(&mut g, LayoutKind::Bpmn, &o);
    assert_clean(&g, "bpmn self-loop/parallel");
    assert_orthogonal_routes(&g, "bpmn self-loop/parallel");
    assert!(g.edges[0].route.len() >= 4, "self loop needs a loop route");
    assert!(g.edges[1].route.len() >= 2 && g.edges[2].route.len() >= 2);
    assert_ne!(
        g.edges[1].route, g.edges[2].route,
        "parallel edges should get distinct ports"
    );
}
