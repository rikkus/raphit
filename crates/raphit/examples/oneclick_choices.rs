use raphit::graphml::read_graphml;
use raphit::layouts::one_click::{choose_layout, explain_choice};
use raphit::LayoutOptions;
use std::path::Path;

fn main() {
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/graphml");
    let files = [
        "examples/layout/hierarchical1.graphml",
        "examples/layout/orthogonal1.graphml",
        "examples/layout/smartorganic1.graphml",
        "examples/layout/smartorganic2.graphml",
        "examples/layout/circular1.graphml",
        "examples/layout/circular2.graphml",
        "examples/layout/compactdisk.graphml",
        "examples/layout/radial.graphml",
        "examples/layout/seriesparallel.graphml",
        "examples/layout/tree1.graphml",
        "examples/layout/tree2.graphml",
        "examples/flowchart/ProblemSolving.graphml",
        "examples/sbgn/insulin-like_growth_factor_signaling.graphml",
        "examples/layout/familytree.graphml",
        "examples/swimlanes.graphml",
        "examples/hierarchy/hierarchy1.graphml",
        "demos/layout/treemap/treemap.graphml",
    ];
    let opts = LayoutOptions::default();
    for f in files {
        let g = read_graphml(base.join(f)).unwrap();
        let ch = choose_layout(&g, &opts);
        println!("{:55} -> {:20} ({})", f, ch.id(), explain_choice(&g, &opts));
    }
}
