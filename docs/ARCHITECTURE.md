# Raphit architecture

This document describes how the library, CLI and gallery fit together and the
conventions shared by all 32 layout algorithms.

## Workspace

```text
crates/raphit/        library crate
crates/raphit-cli/    `raphit` command-line front end
docs/                 algorithm notes, reader guide, testing and design notes
gallery/              manifest + generated JSON/SVG/PNG/report outputs
scripts/              gallery builder, local verification
testdata/graphml/     136 bundled sample graphs used by tests and the gallery
```

`crates/raphit` has no mandatory native dependencies. It uses `serde` for the
JSON model, `roxmltree` for GraphML parsing and `flate2` for `.graphmlz`.

## Modules

| Path | Role |
|---|---|
| `src/lib.rs` | Public entry point `apply_layout`; validation, dispatch, orientation, group wrapping |
| `src/kind.rs` | `LayoutKind` catalog (32 algorithms), ids, names, families, summaries |
| `src/graph.rs` | `Graph`, `Node`, `Edge`, `Table`, `Band`, `NodeLabel`, `EdgeLabel` |
| `src/geometry.rs` | `Point`, `Rect`, `Insets` and clipping/intersection helpers |
| `src/options.rs` | `LayoutOptions` and all per-family option structs and defaults |
| `src/orientation.rs` | Whole-graph orientation transform (canonical top-to-bottom) |
| `src/validation.rs` | Structural, group/table and route audits |
| `src/graphml.rs` | GraphML/GraphMLZ reader |
| `src/render.rs` | Dependency-free SVG renderer |
| `src/rng.rs` | Deterministic SplitMix64 random generator |
| `src/layouts/mod.rs` | Dispatch table plus the generic grouped-layout wrapper |
| `src/layouts/grouped.rs` | Recursive wrapper for nested groups and cross-group edges |
| `src/layouts/<family>.rs` | Layout implementations |
| `src/layouts/routing/` | Eight edge routers: orthogonal, channel, bus, polyline, organic, straight, bundling, curved |

The per-family docs in `docs/algorithms/` describe the algorithm, options,
guarantees and known limits for each module. `docs/LAYOUTS.md` is the reader's
guide to all 32 catalog entries.

## Dispatch pipeline

For a normal node layout, `apply_layout` runs:

1. **Input validation** — invalid node/edge/table references are reported as
   `LayoutError::invalid_input`.
2. **Custom hierarchy handling** — `Partial`, `Swimlane*`, `Tabular`, `Bpmn`,
   `Sbgn`, `FamilyTree`, `TreeMap` and `OneClick` own their hierarchy or are
   meta-entries.
3. **Generic group wrapper** — when the graph has nested groups, the wrapper
   lays out deepest groups first with the same algorithm, recomputes group
   rectangles from children plus `group_insets`, and treats nested groups as
   single items at the parent level. Cross-group edges are routed after
   placement. (See `src/layouts/grouped.rs`.)
4. **Orientation** — for `LayoutKind::honors_orientation()` entries the graph is
   transformed into canonical top-to-bottom coordinates, laid out, then
   transformed back. This centralises width/height swaps, route and label
   transforms, table axes and RTL inset handling.
5. **Layout** — the family implementation.
6. **Post-processing** — `OneClick` selects and runs another family; label
   placement and routers may run as post-processors; optional edge labeling is
   applied where the family provides it.

Calling a module function directly skips orientation and group handling; use
`apply_layout` for normal operation.

`LayoutKind::honors_orientation()` is true for Hierarchical, Organic,
Orthogonal Classic/Directed/Compact, Directed Tree, Series-Parallel, Flowchart,
SBGN and Family Tree. Table-aware layouts (Swimlane, Tabular, BPMN) and Partial
resolve their own orientation. Balloon, Radial, Circular, Compact Disk, Tree
Map, Components, Random, routers and Label Placement ignore orientation.

## Data model

* A node's `center` is its centre point; `node.rect()` is the top-left
  rectangle. Sizes are arbitrary positive widths and heights.
* `Node::parent` forms the hierarchy. `group_insets` is the padding a group
  keeps around its children. A group node must enclose its descendants after
  layout (`group_containment_violations` must be empty).
* `Graph::tables` holds table/swimlane metadata; `Node::{table,row,column}` link
  a node to its table and cell. Rows and columns are flattened in visual order;
  `Band::label` carries a row/column display name.
* `Node::labels` are relative to the node centre (`dx`, `dy`) and move with the
  node. `Node::style`, `color`, `line_type`, `shape` are optional metadata used
  by domain layouts and the renderer. Style identifiers use the `com.raphit.*`
  namespace (for example `com.raphit.flowchart.decision`).
* `Edge::route` is a full polyline when non-empty; its first and last points
  normally lie on the source/target border. An empty route is an implicit
  centre-to-centre line for generic consumers; routers populate routes for all
  processed edges.
* `Edge::labels` have an absolute `position` when placed; `preferred_ratio` is
  the preferred arc-length fraction along the route.

## Conventions

* **Coordinate system**: `+x` right, `+y` down. Angles are radians unless
  noted.
* **Determinism**: the same graph and options yield byte-identical JSON. All
  randomness is derived from `LayoutOptions::seed` with `Rng`; no wall-clock
  cutoffs or unordered-map iteration affect output.
* **Selection**: `selected_nodes`, `selected_edges`, `fixed_nodes` and
  `node_types` scopes are interpreted per family; unselected elements are left
  untouched where the family documents it.
* **Validation**: `structural_issues` checks finite geometry, positive sizes,
  hierarchy/table integrity, no unrelated node overlaps and group/table
  containment. Route audits (orthogonality, border endpoints, unrelated-node
  crossings) apply to the families that promise them.
* **Errors**: precondition failures use typed `LayoutError` variants
  (`not_tree`, `not_series_parallel`, `invalid_table`, …) rather than producing
  invalid geometry.
* **No dummy nodes survive layout**: virtual nodes stay in local helper
  structures. Node/edge indices, ids and payload metadata are preserved (Tree
  Map excepted, where container and leaf rectangles are resized).

## Testing and quality gates

See `docs/TESTING.md`. In short:

```sh
cargo fmt --all -- --check
cargo test --workspace
./scripts/check.sh
```

`check.sh` runs formatting, the workspace tests, a release build, the
release-mode all-32 gallery manifest test, and CLI smoke checks.

## Gallery and fixtures

`gallery/manifest.json` defines 32 representative examples (one per layout)
with inputs and option overrides. `scripts/render_gallery.py` invokes the
release CLI for each entry and writes `gallery/{json,svg,png,reports}`,
`summary.json`, contact sheets and `index.html`. The manifest test
(`crates/raphit/tests/gallery_manifest.rs`) loads the same manifest and asserts
every layout runs and leaves the graph structurally clean.
