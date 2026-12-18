//! Heuristic-selection tests for the local One-Click Layout dispatcher.

use raphit::graphml::read_graphml;
use raphit::layouts::one_click::choose_layout;
use raphit::validation::structural_issues;
use raphit::{apply_layout, LayoutKind, LayoutOptions};
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn load(rel: &str) -> raphit::Graph {
    read_graphml(root().join("testdata/graphml").join(rel)).unwrap()
}

#[test]
fn heuristic_choices_on_representative_samples() {
    let cases: &[(&str, LayoutKind)] = &[
        (
            "examples/layout/hierarchical1.graphml",
            LayoutKind::Hierarchical,
        ),
        (
            "examples/hierarchy/hierarchy1.graphml",
            LayoutKind::Hierarchical,
        ),
        (
            "examples/layout/orthogonal1.graphml",
            LayoutKind::OrthogonalClassic,
        ),
        ("examples/layout/smartorganic1.graphml", LayoutKind::Organic),
        ("examples/layout/smartorganic2.graphml", LayoutKind::Organic),
        ("examples/layout/circular1.graphml", LayoutKind::Circular),
        (
            "examples/layout/compactdisk.graphml",
            LayoutKind::CompactDisk,
        ),
        ("examples/layout/radial.graphml", LayoutKind::Radial),
        (
            "examples/layout/seriesparallel.graphml",
            LayoutKind::Hierarchical,
        ),
        ("examples/layout/tree1.graphml", LayoutKind::TreeDirected),
        ("examples/layout/tree2.graphml", LayoutKind::TreeDirected),
        (
            "examples/flowchart/ProblemSolving.graphml",
            LayoutKind::Flowchart,
        ),
        (
            "examples/sbgn/insulin-like_growth_factor_signaling.graphml",
            LayoutKind::Sbgn,
        ),
        ("examples/layout/familytree.graphml", LayoutKind::FamilyTree),
        ("examples/swimlanes.graphml", LayoutKind::SwimlaneHierarchic),
        ("examples/bpmn/business.graphml", LayoutKind::Bpmn),
        ("demos/layout/treemap/treemap.graphml", LayoutKind::TreeMap),
    ];
    let opts = LayoutOptions::default();
    for (path, expected) in cases {
        let g = load(path);
        let got = choose_layout(&g, &opts);
        assert_eq!(got, *expected, "choice for {path}");
    }
}

#[test]
fn one_click_reports_and_reproduces_effective_family() {
    let cases = [
        (
            "examples/layout/hierarchical1.graphml",
            LayoutKind::Hierarchical,
        ),
        ("examples/layout/smartorganic1.graphml", LayoutKind::Organic),
        ("examples/layout/circular1.graphml", LayoutKind::Circular),
        (
            "examples/layout/compactdisk.graphml",
            LayoutKind::CompactDisk,
        ),
        ("examples/layout/radial.graphml", LayoutKind::Radial),
        ("examples/layout/tree1.graphml", LayoutKind::TreeDirected),
        (
            "examples/flowchart/ProblemSolving.graphml",
            LayoutKind::Flowchart,
        ),
        (
            "examples/sbgn/insulin-like_growth_factor_signaling.graphml",
            LayoutKind::Sbgn,
        ),
        ("examples/layout/familytree.graphml", LayoutKind::FamilyTree),
        ("examples/swimlanes.graphml", LayoutKind::SwimlaneHierarchic),
        ("examples/bpmn/business.graphml", LayoutKind::Bpmn),
        ("demos/layout/treemap/treemap.graphml", LayoutKind::TreeMap),
    ];
    for (path, expected) in cases {
        let mut g = load(path);
        let opts = LayoutOptions::default();
        let report = apply_layout(&mut g, LayoutKind::OneClick, &opts)
            .unwrap_or_else(|e| panic!("one_click failed on {path}: {e}"));
        assert_eq!(report.requested, LayoutKind::OneClick);
        assert_eq!(report.effective, expected, "effective for {path}");
        let issues = structural_issues(&g, 1.0);
        assert!(issues.is_empty(), "{path}: {}", issues.join("; "));

        let mut g2 = load(path);
        let report2 = apply_layout(&mut g2, LayoutKind::OneClick, &opts).unwrap();
        assert_eq!(report2.effective, expected);
        assert_eq!(g, g2, "one_click not deterministic on {path}");
    }
}

#[test]
fn one_click_on_empty_and_tiny_graphs() {
    for mut g in [raphit::Graph::new()] {
        let r = apply_layout(&mut g, LayoutKind::OneClick, &LayoutOptions::default()).unwrap();
        assert_ne!(r.effective, LayoutKind::OneClick);
        assert!(g.nodes.is_empty());
    }
    let mut g = raphit::Graph::new();
    let a = g.add_node(raphit::Node::at("a", 0.0, 0.0));
    let b = g.add_node(raphit::Node::at("b", 0.0, 0.0));
    g.add_edge(a, b);
    let r = apply_layout(&mut g, LayoutKind::OneClick, &LayoutOptions::default()).unwrap();
    assert_ne!(r.effective, LayoutKind::OneClick);
    assert!(structural_issues(&g, 1.0).is_empty());
}
