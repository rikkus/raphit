use raphit::graphml::{read_graphml, summarize};
use raphit::validation::structural_issues;
use std::path::{Path, PathBuf};

fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
    if let Ok(rd) = std::fs::read_dir(dir) {
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                walk(&p, out);
            } else if p.extension().and_then(|s| s.to_str()) == Some("graphml") {
                out.push(p);
            }
        }
    }
}

fn main() {
    let mut files = Vec::new();
    walk(Path::new("testdata/graphml"), &mut files);
    files.sort();
    let mut ok = 0usize;
    let mut err = 0usize;
    for p in &files {
        match read_graphml(p) {
            Ok(g) => {
                ok += 1;
                let s = summarize(&g);
                let issues = structural_issues(&g, 1.0);
                if !issues.is_empty()
                    || p.file_name()
                        .unwrap()
                        .to_string_lossy()
                        .contains("hierarchy1")
                    || p.file_name()
                        .unwrap()
                        .to_string_lossy()
                        .contains("swimlanes")
                    || p.file_name()
                        .unwrap()
                        .to_string_lossy()
                        .contains("familytree")
                {
                    println!("OK {} nodes={} edges={} groups={} tables={} rows={} cols={} labels={}/{} styled={} issues={}",
                        p.display(), s.nodes, s.edges, s.groups, s.tables, s.table_rows, s.table_columns, s.node_labels, s.edge_labels, s.cased_nodes, issues.len());
                    for i in issues.iter().take(5) {
                        println!("    ! {i}");
                    }
                }
            }
            Err(e) => {
                err += 1;
                println!("ERR {}: {e}", p.display());
            }
        }
    }
    println!("TOTAL files={} ok={} err={}", files.len(), ok, err);
}
