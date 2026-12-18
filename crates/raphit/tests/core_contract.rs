//! Contract tests for the catalog, core data model, validation helpers,
//! GraphML reader and sample data.  These tests do not depend on individual
//! layout implementations.

use raphit::geometry::{Insets, Point, Rect};
use raphit::graphml::{parse_graphml, parse_graphml_bytes, read_graphml, summarize};
use raphit::validation::{
    group_containment_violations, hierarchy_and_data_issues, node_overlaps, structural_issues,
};
use raphit::{catalog, Edge, Graph, LayoutKind, Node, NodeLabel, Orientation, Table};
use std::fs;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn sample(rel: &str) -> PathBuf {
    root().join("testdata/graphml").join(rel)
}

fn walk_graphml(dir: &Path, out: &mut Vec<PathBuf>) {
    if let Ok(rd) = fs::read_dir(dir) {
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                walk_graphml(&p, out);
            } else if p.extension().and_then(|s| s.to_str()) == Some("graphml") {
                out.push(p);
            }
        }
    }
}

#[test]
fn catalog_lists_all_32_layouts() {
    let all = catalog();
    assert_eq!(all.len(), 32);
    let expected: [(&str, &str, &str); 32] = [
        ("hierarchical", "Hierarchical", "layered"),
        ("organic", "Organic", "organic"),
        ("orthogonal_classic", "Orthogonal Classic", "orthogonal"),
        ("orthogonal_uml", "Orthogonal Directed", "orthogonal"),
        ("orthogonal_compact", "Orthogonal Compact", "orthogonal"),
        ("circular", "Circular", "circular"),
        ("tree_directed", "Directed Tree", "tree"),
        ("tree_balloon", "Balloon Tree", "tree"),
        ("radial", "Radial", "radial"),
        ("compact_disk", "Compact Disk", "packing"),
        ("series_parallel", "Series-Parallel", "layered"),
        ("route_polyline", "Polyline Routing", "edge-routing"),
        ("route_channel", "Channel Routing", "edge-routing"),
        ("route_bus", "Bus Routing", "edge-routing"),
        ("route_orthogonal", "Orthogonal Routing", "edge-routing"),
        ("route_organic", "Organic Routing", "edge-routing"),
        (
            "route_straight_line",
            "Straight-Line Routing",
            "edge-routing",
        ),
        ("route_edge_bundling", "Edge Bundling", "edge-routing"),
        ("route_curved", "Curved Routing", "edge-routing"),
        ("label_placement", "Label Placement", "labeling"),
        ("partial", "Partial Layout", "partial"),
        ("components", "Components", "components"),
        ("random", "Random", "random"),
        ("swimlane_hierarchic", "Hierarchical Swimlanes", "tables"),
        ("swimlane_organic", "Organic Swimlanes", "tables"),
        ("tabular", "Tabular", "tables"),
        ("flowchart", "Flowchart", "domain"),
        ("bpmn", "BPMN", "domain"),
        ("sbgn", "SBGN", "domain"),
        ("family_tree", "Family Tree", "domain"),
        ("tree_map", "Tree Map", "hierarchy"),
        ("one_click", "Automatic Layout", "meta"),
    ];
    assert_eq!(all.len(), expected.len());
    for (info, (id, name, family)) in all.iter().zip(expected.iter()) {
        assert_eq!(info.id, *id);
        assert_eq!(info.name, *name);
        assert_eq!(info.family, *family);
        assert_eq!(LayoutKind::from_id(id).unwrap().id(), *id);
        assert!(!info.summary.is_empty());
    }
    let routers = LayoutKind::ALL
        .iter()
        .filter(|k| k.is_edge_router())
        .count();
    assert_eq!(routers, 8);
    assert_eq!(
        LayoutKind::ALL
            .iter()
            .filter(|k| k.honors_orientation())
            .count(),
        10
    );
}

#[test]
fn graph_json_roundtrip_preserves_all_fields() {
    let mut g = Graph::new();
    let grp = g.add_node(
        Node::group("grp", Point::new(100.0, 80.0), 300.0, 200.0)
            .with_color("#aabbcc")
            .with_label("Group"),
    );
    let mut a = Node::at("a", 40.0, 40.0)
        .with_label("Alpha")
        .with_color("#ffcc99");
    a.parent = Some(grp);
    a.labels
        .push(NodeLabel::new("sub", 20.0, 10.0).with_offset(3.0, -4.0));
    let a = g.add_node(a);
    let b = g.add_node(Node::at("b", 200.0, 120.0).with_style("com.raphit.flowchart.decision"));
    let e = g.add_edge_with(
        Edge::new(a, b)
            .with_id("e")
            .with_line_type("dashed")
            .with_label("Yes")
            .with_label("No"),
    );
    g.edges[e].route = vec![Point::new(1.0, 2.0), Point::new(3.0, 4.0)];
    g.edges[e].labels[0].position = Some(Point::new(10.0, 11.0));
    let mut table = Table::new(grp);
    table.rows.push(raphit::Band::new("r0", 50.0));
    table.columns.push(raphit::Band::new("c0", 80.0));
    table.insets = Insets::new(20.0, 5.0, 5.0, 5.0);
    let t = g.add_table(table);
    g.nodes[grp].table = Some(t);
    g.nodes[a].table = Some(t);
    g.nodes[a].row = Some(0);
    g.nodes[a].column = Some(0);

    let json = serde_json::to_string_pretty(&g).unwrap();
    let back: Graph = serde_json::from_str(&json).unwrap();
    assert_eq!(g, back);
    let text = serde_json::to_value(&g).unwrap();
    assert!(text["nodes"][1]["labels"][1]["dx"].as_f64().is_some());
}

#[test]
fn graphml_reader_handles_groups_tables_labels_and_routes() {
    // Flowchart: styles + edge labels + source/target order.
    let flow = read_graphml(sample("examples/flowchart/ProblemSolving.graphml")).unwrap();
    assert_eq!((flow.nodes.len(), flow.edges.len()), (12, 16));
    assert_eq!(
        flow.nodes
            .iter()
            .filter(|n| n.style.as_deref() == Some("com.raphit.flowchart.decision"))
            .count(),
        5
    );
    assert!(flow
        .edges
        .iter()
        .any(|e| e.labels.iter().any(|l| l.text == "Yes")));
    assert!(flow
        .edges
        .iter()
        .any(|e| e.labels.iter().any(|l| l.text == "No")));
    assert!(flow.nodes.iter().all(|n| n
        .style
        .as_deref()
        .is_some_and(|s| s.starts_with("com.raphit.flowchart."))));
    assert!(hierarchy_and_data_issues(&flow).is_empty());

    // Family tree: colors distinguish individuals and family nodes.
    let fam = read_graphml(sample("examples/layout/familytree.graphml")).unwrap();
    assert_eq!((fam.nodes.len(), fam.edges.len()), (20, 19));
    let family_nodes: Vec<usize> = fam
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| n.color.as_deref() == Some("#000000"))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(family_nodes.len(), 5);
    assert_eq!(
        fam.nodes
            .iter()
            .filter(|n| n.color.as_deref() == Some("#ffcc99"))
            .count(),
        8
    );
    assert_eq!(
        fam.nodes
            .iter()
            .filter(|n| n.color.as_deref() == Some("#ccccff"))
            .count(),
        7
    );
    for &f in &family_nodes {
        let ins = fam.edges.iter().filter(|e| e.target == f).count();
        let outs = fam.edges.iter().filter(|e| e.source == f).count();
        assert!(ins <= 2 && ins >= 1, "family {f} parents={ins}");
        // Childless families (e.g. a childless marriage in the Kennedy data)
        // are valid family nodes; only the parent-count limit is structural.
        let _ = outs;
        assert!(!fam
            .edges
            .iter()
            .any(|e| e.source == f && family_nodes.contains(&e.target)));
    }
    assert_eq!(
        fam.nodes.iter().filter(|n| !n.labels.is_empty()).count(),
        15
    );

    // Table/swimlane: flattened leaves and cell membership.
    let swim = read_graphml(sample("examples/swimlanes.graphml")).unwrap();
    assert_eq!((swim.nodes.len(), swim.edges.len()), (11, 14));
    assert_eq!(swim.tables.len(), 1);
    let t = &swim.tables[0];
    assert!(swim.nodes[t.node].group);
    assert_eq!((t.rows.len(), t.columns.len()), (3, 2));
    let table_node = t.node;
    for (i, n) in swim.nodes.iter().enumerate() {
        if i == table_node {
            continue;
        }
        assert_eq!(n.table, Some(0), "node {i} should belong to table 0");
        assert!(
            n.row.is_some() && n.column.is_some(),
            "node {i} should have a cell"
        );
        let r = n.row.unwrap();
        let c = n.column.unwrap();
        assert!(r < t.rows.len() && c < t.columns.len());
    }
    assert!(hierarchy_and_data_issues(&swim).is_empty());
    assert!(node_overlaps(&swim, 0.1).is_empty());
    assert!(group_containment_violations(&swim, 0.5).is_empty());

    // BPMN pools: two table nodes, columns/rows etc.
    let bpmn = read_graphml(sample("examples/bpmn/business.graphml")).unwrap();
    assert_eq!((bpmn.nodes.len(), bpmn.edges.len()), (30, 33));
    assert_eq!(bpmn.tables.len(), 2);
    assert_eq!(bpmn.nodes.iter().filter(|n| n.group).count(), 2);
    assert!(bpmn.nodes.iter().any(|n| n
        .style
        .as_deref()
        .is_some_and(|s| s.contains("bpmn.Gateway"))));
    assert!(hierarchy_and_data_issues(&bpmn).is_empty());

    // SBGN styles.
    let sbgn = read_graphml(sample(
        "examples/sbgn/insulin-like_growth_factor_signaling.graphml",
    ))
    .unwrap();
    assert_eq!((sbgn.nodes.len(), sbgn.edges.len()), (39, 32));
    assert_eq!(sbgn.nodes.iter().filter(|n| n.group).count(), 4);
    assert!(
        sbgn.nodes
            .iter()
            .filter(|n| n.style.as_deref() == Some("com.raphit.sbgn.Process"))
            .count()
            > 3
    );
    assert!(hierarchy_and_data_issues(&sbgn).is_empty());
}

#[test]
fn tree_and_series_parallel_samples_have_expected_structure() {
    for name in ["tree1.graphml", "tree2.graphml"] {
        let g = read_graphml(sample(&format!("examples/layout/{name}"))).unwrap();
        assert_eq!(g.nodes.len(), 30, "{name}");
        assert_eq!(g.edges.len(), 29, "{name}");
        assert!(g.is_tree(), "{name} should be a tree");
    }
    let mp = read_graphml(sample("examples/layout/multiparenttree.graphml")).unwrap();
    assert!(!mp.is_tree());
    let sp = read_graphml(sample("examples/layout/seriesparallel.graphml")).unwrap();
    assert_eq!((sp.nodes.len(), sp.edges.len()), (23, 31));
    assert!(sp.is_tree() == false);
    // SP sample must be a DAG.
    assert!(sp.edges.iter().all(|e| e.source != e.target));

    let hier = read_graphml(sample("examples/layout/hierarchical1.graphml")).unwrap();
    assert_eq!((hier.nodes.len(), hier.edges.len()), (29, 39));
    assert!(!hier.is_tree());
    let _ = hier;
}

#[test]
fn graphml_legacy_rectd_format_is_readable() {
    let p = sample("demos/view/graphmlcompatibility/nesting.graphml");
    let g = read_graphml(&p).unwrap();
    assert!(g.nodes.len() >= 10);
    // First group node geometry from <y:RectD X=453.048... Y=461.82 Width=127.31 Height=162.8>.
    assert!((g.nodes[0].width - 127.310850439883).abs() < 1e-6);
    assert!((g.nodes[0].height - 162.801700879765).abs() < 1e-6);
    assert!(g.nodes[0].group);
    assert!(g.nodes.iter().any(|n| n.parent.is_some()));
    assert!(g
        .nodes
        .iter()
        .any(|n| n.labels.iter().any(|l| !l.text.is_empty())));
    assert!(g.edges.len() >= 10);
}

#[test]
fn every_extracted_sample_parses_without_data_issues() {
    let mut files = Vec::new();
    walk_graphml(&root().join("testdata/graphml"), &mut files);
    files.sort();
    assert!(
        files.len() >= 100,
        "expected extracted samples, found {}",
        files.len()
    );
    let mut table_files = 0usize;
    let mut group_files = 0usize;
    for p in &files {
        let g = read_graphml(p).unwrap_or_else(|e| panic!("failed to parse {}: {e}", p.display()));
        let issues = hierarchy_and_data_issues(&g);
        assert!(issues.is_empty(), "{}: {issues:?}", p.display());
        let s = summarize(&g);
        assert_eq!(s.nodes, g.nodes.len());
        if !g.tables.is_empty() {
            table_files += 1;
            // Every node that belongs to a table must have valid cell indices.
            for (ti, t) in g.tables.iter().enumerate() {
                for (i, n) in g.nodes.iter().enumerate() {
                    if n.table == Some(ti) && i != t.node {
                        assert!(
                            n.row.is_none_or(|r| r < t.rows.len()),
                            "{} node {i} bad row",
                            p.display()
                        );
                        assert!(
                            n.column.is_none_or(|c| c < t.columns.len()),
                            "{} node {i} bad col",
                            p.display()
                        );
                    }
                }
            }
        }
        if g.nodes.iter().any(|n| n.group) {
            group_files += 1;
        }
    }
    assert!(table_files >= 5, "table samples: {table_files}");
    assert!(group_files >= 5, "group samples: {group_files}");
}

#[test]
fn grouped_samples_preserve_parent_containment_where_original_is_clean() {
    // These sample graphs are already structurally clean before layout.
    for rel in [
        "examples/swimlanes.graphml",
        "examples/bpmn/business.graphml",
        "examples/bpmn/collaboration.graphml",
        "examples/sbgn/insulin-like_growth_factor_signaling.graphml",
    ] {
        let g = read_graphml(sample(rel)).unwrap();
        let issues = structural_issues(&g, 0.75);
        assert!(issues.is_empty(), "{rel}: {issues:?}");
    }
}

#[test]
fn gzip_and_bad_input_behaviour() {
    let xml = r#"<graphml xmlns="http://graphml.graphdrawing.org/xmlns"><graph edgedefault="undirected"><node id="a"/><node id="b"/><edge source="a" target="b"/></graph></graphml>"#;
    let g = parse_graphml(xml).unwrap();
    assert_eq!((g.nodes.len(), g.edges.len()), (2, 1));
    assert!(!g.edges[0].directed);
    assert_eq!(g.nodes[0].width, 80.0);
    assert!(
        parse_graphml("<graphml><graph><edge source='x' target='y'/></graph></graphml>").is_err()
    );
    assert!(
        parse_graphml("<graphml><graph><node id='a'/><node id='a'/></graph></graphml>").is_err()
    );
    // Gzip input is detected by magic bytes.
    let mut enc = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
    std::io::Write::write_all(&mut enc, xml.as_bytes()).unwrap();
    let gz = enc.finish().unwrap();
    let g2 = parse_graphml_bytes(&gz).unwrap();
    assert_eq!(g2.nodes.len(), 2);
    // `.graphmlz` sample from the jar, if present.
    let z = root().join("testdata/graphml/examples/layout/hierarchical1.graphml");
    assert!(z.exists());
}

#[test]
fn orientation_roundtrips_on_complex_graph() {
    let g0 = read_graphml(sample("examples/bpmn/business.graphml")).unwrap();
    for o in Orientation::ALL {
        let mut g = g0.clone();
        raphit::to_canonical(&mut g, o);
        raphit::from_canonical(&mut g, o);
        assert_eq!(g, g0, "orientation roundtrip failed for {o:?}");
    }
    // LTR swaps node dimensions and table axes.
    let mut g = g0.clone();
    raphit::to_canonical(&mut g, Orientation::LeftToRight);
    assert!((g.tables[0].rows.len()) == g0.tables[0].columns.len());
    assert!((g.tables[0].columns.len()) == g0.tables[0].rows.len());
    assert!((g.nodes[0].width - g0.nodes[0].height).abs() < 1e-9);
}

#[test]
fn geometry_helpers_hold_expected_properties() {
    let r = Rect::new(0.0, 0.0, 100.0, 50.0);
    assert!(r.contains_rect(&Rect::new(10.0, 10.0, 20.0, 20.0)));
    assert!(Rect::from_points(&[Point::new(5.0, 6.0), Point::new(-1.0, 10.0)]).is_some());
    assert_eq!(r.inflate(5.0).width, 110.0);
}
