//! Gallery-manifest contract test: the 32 published gallery entries are the
//! real, representative end-to-end inputs for every `LayoutKind` in catalog
//! order.  It parses `gallery/manifest.json` itself (rather than a copied
//! list), loads each input (GraphML via the library importer, JSON via
//! serde_json), deserializes the entry's options with
//! `serde_json::from_value::<LayoutOptions>`, runs `apply_layout` and checks
//! the result.
//!
//! The fast metadata checks (`manifest_covers_all_32_entries_in_catalog_order`)
//! run in the normal test suite.  The heavy all-32 layout run is
//! `#[ignore]`d because several gallery inputs are real 30-123 node samples
//! and the orthogonal routers are expensive in a debug build.  Run it with:
//!
//! ```sh
//! cargo test -p raphit --release --test gallery_manifest -- --ignored --nocapture
//! ```
//!
//! Nothing in this file writes to `gallery/`; it is read-only verification.

use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use raphit::graphml::read_graphml;
use raphit::validation::{node_overlaps, structural_issues};
use raphit::{apply_layout, Graph, LayoutKind, LayoutOptions};
use serde::Deserialize;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[derive(Debug, Deserialize)]
struct Manifest {
    schema: String,
    entries: Vec<ManifestEntry>,
}

#[derive(Debug, Deserialize)]
struct ManifestEntry {
    id: String,
    #[allow(dead_code)]
    title: String,
    input: String,
    #[serde(default)]
    options: serde_json::Value,
    #[serde(default)]
    #[allow(dead_code)]
    note: String,
}

fn load_manifest() -> Manifest {
    let path = root().join("gallery/manifest.json");
    let text =
        fs::read_to_string(&path).unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
    serde_json::from_str(&text).unwrap_or_else(|e| panic!("cannot parse manifest JSON: {e}"))
}

fn load_input(rel: &str) -> Graph {
    let path = root().join(rel);
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "json" {
        let text = fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("cannot read json input {}: {e}", path.display()));
        serde_json::from_str::<Graph>(&text)
            .unwrap_or_else(|e| panic!("cannot parse Graph JSON {}: {e}", path.display()))
    } else {
        read_graphml(&path)
            .unwrap_or_else(|e| panic!("cannot read graphml input {}: {e}", path.display()))
    }
}

// ---------------------------------------------------------------------------
// Fast metadata checks (always run)
// ---------------------------------------------------------------------------

#[test]
fn manifest_covers_all_32_entries_in_catalog_order() {
    let manifest = load_manifest();
    assert_eq!(manifest.schema, "raphit-gallery/1", "manifest schema");
    assert_eq!(
        manifest.entries.len(),
        32,
        "manifest must contain all 32 entries"
    );

    let ids: Vec<&str> = manifest.entries.iter().map(|e| e.id.as_str()).collect();
    let expected: Vec<&str> = LayoutKind::ALL.iter().map(|k| k.id()).collect();
    assert_eq!(
        ids, expected,
        "gallery manifest cover is not LayoutKind::ALL in catalog order"
    );

    for (i, entry) in manifest.entries.iter().enumerate() {
        assert_eq!(
            LayoutKind::from_id(&entry.id),
            Some(LayoutKind::ALL[i]),
            "manifest entry {i} id does not round-trip to a LayoutKind"
        );
        assert!(
            !entry.input.is_empty(),
            "manifest entry {} has no input",
            entry.id
        );
        let input_path = root().join(&entry.input);
        assert!(
            input_path.is_file(),
            "manifest input missing: {} ({})",
            entry.input,
            entry.id
        );
        assert!(
            entry.options.is_object(),
            "manifest options for {} are not a JSON object",
            entry.id
        );
        // The options must deserialize into the public LayoutOptions type.
        let parsed: LayoutOptions =
            serde_json::from_value(entry.options.clone()).unwrap_or_else(|e| {
                panic!("manifest options for {} do not deserialize: {e}", entry.id)
            });
        assert_eq!(
            parsed.seed,
            entry
                .options
                .get("seed")
                .and_then(|v| v.as_u64())
                .unwrap_or(parsed.seed)
        );
    }

    // There is no separate `cover` field in the manifest: the entries array is
    // the cover.  The generated summary (if present) must use the same order.
    let summary_path = root().join("gallery/summary.json");
    if summary_path.is_file() {
        let text = fs::read_to_string(&summary_path).expect("gallery/summary.json");
        let summary: serde_json::Value = serde_json::from_str(&text).expect("summary JSON");
        let entries = summary["entries"]
            .as_array()
            .expect("summary entries array");
        let summary_ids: Vec<&str> = entries
            .iter()
            .map(|e| e["id"].as_str().unwrap_or("<missing>"))
            .collect();
        assert_eq!(
            summary_ids, expected,
            "gallery/summary.json cover/order differs from LayoutKind::ALL (stale summary?)"
        );
    }
}

// ---------------------------------------------------------------------------
// Heavy end-to-end run (ignored by default)
// ---------------------------------------------------------------------------

#[test]
#[ignore = "gallery manifest; run in release: cargo test -p raphit --release --test gallery_manifest -- --ignored --nocapture"]
fn gallery_manifest_all_32_entries_layout_clean() {
    let manifest = load_manifest();
    assert_eq!(manifest.entries.len(), 32);
    let started = Instant::now();
    let mut failures: Vec<String> = Vec::new();
    let mut total_nodes = 0usize;
    let mut total_edges = 0usize;
    let mut table_warnings: Vec<String> = Vec::new();

    for (order, entry) in manifest.entries.iter().enumerate() {
        let kind = LayoutKind::from_id(&entry.id).unwrap_or_else(|| {
            panic!(
                "manifest entry {order} has unknown layout id {:?}",
                entry.id
            )
        });
        assert_eq!(
            kind,
            LayoutKind::ALL[order],
            "manifest order mismatch at {order}"
        );

        let input = load_input(&entry.input);
        let options: LayoutOptions = serde_json::from_value(entry.options.clone())
            .unwrap_or_else(|e| panic!("{}: options deserialize: {e}", entry.id));
        let before = input.clone();
        let mut g = input;
        total_nodes += g.nodes.len();
        total_edges += g.edges.len();

        let entry_started = Instant::now();
        let report = match apply_layout(&mut g, kind, &options) {
            Ok(r) => r,
            Err(e) => {
                failures.push(format!("{}: apply_layout failed: {e}", entry.id));
                continue;
            }
        };
        let elapsed = entry_started.elapsed();

        if report.requested != kind {
            failures.push(format!(
                "{}: report.requested {:?} != {kind:?}",
                entry.id, report.requested
            ));
        }
        if kind == LayoutKind::OneClick {
            if report.effective == LayoutKind::OneClick
                || !LayoutKind::ALL.contains(&report.effective)
            {
                failures.push(format!(
                    "{}: one_click effective {:?} is not a non-meta family",
                    entry.id, report.effective
                ));
            }
        } else if report.effective != kind {
            failures.push(format!(
                "{}: report.effective {:?} != {:?}",
                entry.id, report.effective, kind
            ));
        }

        if g.nodes.len() != before.nodes.len() {
            failures.push(format!(
                "{}: node count {} != input {}",
                entry.id,
                g.nodes.len(),
                before.nodes.len()
            ));
        }
        if g.edges.len() != before.edges.len() {
            failures.push(format!(
                "{}: edge count {} != input {}",
                entry.id,
                g.edges.len(),
                before.edges.len()
            ));
        }
        if g.tables.len() != before.tables.len() {
            failures.push(format!(
                "{}: table count {} != input {}",
                entry.id,
                g.tables.len(),
                before.tables.len()
            ));
        }
        let node_ids_ok = g
            .nodes
            .iter()
            .map(|n| n.id.as_str())
            .eq(before.nodes.iter().map(|n| n.id.as_str()));
        if !node_ids_ok {
            failures.push(format!("{}: node ids/order changed", entry.id));
        }
        let edge_keys_ok = g
            .edges
            .iter()
            .map(|e| (e.source, e.target))
            .eq(before.edges.iter().map(|e| (e.source, e.target)));
        if !edge_keys_ok {
            failures.push(format!("{}: edge endpoints/order changed", entry.id));
        }
        if !g
            .nodes
            .iter()
            .all(|n| n.center.is_finite() && n.width > 0.0 && n.height > 0.0)
        {
            failures.push(format!(
                "{}: non-finite or non-positive node geometry",
                entry.id
            ));
        }
        if !g
            .edges
            .iter()
            .all(|e| e.route.iter().all(|p| p.is_finite()))
        {
            failures.push(format!("{}: non-finite route point", entry.id));
        }

        let issues = structural_issues(&g, 1.0);
        if !issues.is_empty() {
            failures.push(format!(
                "{}: {} structural issue(s): {}",
                entry.id,
                issues.len(),
                issues
                    .iter()
                    .take(5)
                    .cloned()
                    .collect::<Vec<_>>()
                    .join(" | ")
            ));
        }
        let overlaps = node_overlaps(&g, 1.0);
        if !overlaps.is_empty() {
            failures.push(format!("{}: node overlaps {overlaps:?}", entry.id));
        }

        // Routers and label placement must not move or resize nodes.
        if kind.is_postprocessor() {
            for (i, (a, b)) in before.nodes.iter().zip(g.nodes.iter()).enumerate() {
                let same = a.center.x.to_bits() == b.center.x.to_bits()
                    && a.center.y.to_bits() == b.center.y.to_bits()
                    && a.width.to_bits() == b.width.to_bits()
                    && a.height.to_bits() == b.height.to_bits();
                if !same {
                    failures.push(format!(
                        "{}: post-processor moved/resized node {i} ({})",
                        entry.id, a.id
                    ));
                }
            }
        }

        // Informational: note sample inputs that are already dirty before the
        // layout (expected for organic/circular/treemap sample inputs).
        let pre_issues = structural_issues(&before, 1.0).len();
        if pre_issues > 0 {
            table_warnings.push(format!(
                "{}: input has {pre_issues} pre-layout structural issue(s) (output is clean)",
                entry.id
            ));
        }

        eprintln!(
            "[gallery {order:>2}/32] {:<24} nodes={:<3} edges={:<3} effective={:<22} {:?}  out={} issues",
            entry.id,
            g.nodes.len(),
            g.edges.len(),
            report.effective.id(),
            elapsed,
            issues.len()
        );
    }

    if !table_warnings.is_empty() {
        eprintln!("NOTE: inherently dirty inputs (cleaned by their layout):");
        for w in &table_warnings {
            eprintln!("  - {w}");
        }
    }
    eprintln!(
        "gallery manifest: {} entries, {} nodes, {} edges, total wall time {:?}",
        manifest.entries.len(),
        total_nodes,
        total_edges,
        started.elapsed()
    );
    assert!(
        failures.is_empty(),
        "gallery manifest failures ({}):\n  {}",
        failures.len(),
        failures.join("\n  ")
    );
}
