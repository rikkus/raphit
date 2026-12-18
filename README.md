# raphit — graph layouts in Rust

Raphit is a Rust graph-layout library and command-line tool. It contains **32
layout algorithms** — layered, organic, orthogonal, circular, tree, radial,
packing, table-aware and domain-specific layouts — plus eight edge routers,
label placement, partial layout and component arrangement.

The crate includes a graph model, a GraphML/JSON reader, invariant validation,
an SVG renderer, a command-line front end, a test suite and a generated
gallery. Everything is implemented in this repository.

![Raphit gallery overview](gallery/overview.png)

Open the interactive gallery at <https://rikkus.github.io/raphit/>. Its
generated HTML lives in [`gallery/index.html`](gallery/index.html).
Per-layout SVG/PNG/JSON outputs, audit reports and contact sheets live in
[`gallery/`](gallery/).

## Layout catalog

The 32 layouts in catalog order, grouped by family:

| # | id | name | family | what it does |
|---|----|------|--------|--------------|
| 1 | `hierarchical` | Hierarchical | layered | Layered layout with cycle removal, dummy nodes, crossing reduction and orthogonal routing |
| 2 | `organic` | Organic | organic | Force-directed organic placement with overlap removal, clustering and node-avoiding edge paths |
| 3 | `orthogonal_classic` | Orthogonal Classic | orthogonal | Orthogonal placement and grid-based routing for general graphs |
| 4 | `orthogonal_uml` | Orthogonal Directed | orthogonal | Directed layered orthogonal layout in UML class-diagram style |
| 5 | `orthogonal_compact` | Orthogonal Compact | orthogonal | Compact orthogonal placement with cost-based routing |
| 6 | `circular` | Circular | circular | Circular/disk partitions with partition trees and edge styles |
| 7 | `tree_directed` | Directed Tree | tree | Tidy layered trees, also with horizontal-vertical and compact styles |
| 8 | `tree_balloon` | Balloon Tree | tree | Quasi-radial balloon layout for trees |
| 9 | `radial` | Radial | radial | Concentric-circle radial layout for general graphs |
| 10 | `compact_disk` | Compact Disk | packing | Size-aware disk packing that minimises the enclosing radius |
| 11 | `series_parallel` | Series-Parallel | layered | Series-parallel recognition, decomposition and recursive drawing |
| 12 | `route_polyline` | Polyline Routing | edge-routing | Cost-based polyline/orthogonal/octilinear/curved edge router |
| 13 | `route_channel` | Channel Routing | edge-routing | Channel-based orthogonal router with quality/performance strategies |
| 14 | `route_bus` | Bus Routing | edge-routing | Shared orthogonal bus backbones and branches |
| 15 | `route_orthogonal` | Orthogonal Routing | edge-routing | Obstacle-avoiding orthogonal edge router |
| 16 | `route_organic` | Organic Routing | edge-routing | Force-directed organic edge paths that avoid nodes |
| 17 | `route_straight_line` | Straight-Line Routing | edge-routing | Straight, clipped edges with all bends removed |
| 18 | `route_edge_bundling` | Edge Bundling | edge-routing | Force-directed edge bundling (FDEB) |
| 19 | `route_curved` | Curved Routing | edge-routing | Bézier curve smoothing for existing polyline routes |
| 20 | `label_placement` | Label Placement | labeling | Node and edge label placement with overlap costs and edge-label models |
| 21 | `partial` | Partial Layout | partial | Arranges selected units around a fixed remainder |
| 22 | `components` | Components | components | Rigid connected-component arrangement in eight packing styles |
| 23 | `random` | Random | random | Seeded random placement in a requested area |
| 24 | `swimlane_hierarchic` | Hierarchical Swimlanes | tables | Hierarchical layout constrained by table rows and columns |
| 25 | `swimlane_organic` | Organic Swimlanes | tables | Organic layout constrained by table cells and lanes |
| 26 | `tabular` | Tabular | tables | Grid/table placement: auto, single row/column, fixed, existing table, sketch |
| 27 | `flowchart` | Flowchart | domain | Flowchart-oriented layered layout with decision-branch directions |
| 28 | `bpmn` | BPMN | domain | BPMN-aware pools, lanes, sequence flows and message flows |
| 29 | `sbgn` | SBGN | domain | SBGN process graphs with complexes, compartments and process alternation |
| 30 | `family_tree` | Family Tree | domain | Generation-based family layout with partnerships and orthogonal branches |
| 31 | `tree_map` | Tree Map | hierarchy | Squarified and slice-and-dice nested proportional rectangles |
| 32 | `one_click` | Automatic Layout | meta | Heuristic that selects and runs a suitable layout family for the graph |

Per-family notes, option tables, guarantees and limitations are in
[`docs/algorithms/`](docs/algorithms/), with a reader's guide in
[`docs/LAYOUTS.md`](docs/LAYOUTS.md).

## Quick start

Prerequisites: a Rust toolchain (1.82+; developed with 1.100) and Cargo. Python
3 with Pillow is only needed to regenerate PNG gallery pages.

```sh
# Build library + CLI in release mode
cargo build --release -p raphit-cli

# Show all 32 layouts with id, name, family and summary
./target/release/raphit list

# Run a layout on a GraphML sample and inspect the SVG
./target/release/raphit run hierarchical \
  testdata/graphml/examples/layout/hierarchical1.graphml \
  -o out.svg --format svg

# JSON output (full geometry, routes, labels) + audit report
./target/release/raphit run orthogonal_classic \
  testdata/graphml/examples/layout/orthogonal1.graphml \
  -o out.json --report out.report.json

# Label placement, partial layout, options, strict verification
./target/release/raphit run label_placement gallery/fixtures/labels.json \
  -o labels.svg --format svg
./target/release/raphit run partial \
  testdata/graphml/examples/layout/hierarchical1.graphml \
  --options '{"selected_nodes":[1,4,16,19,22]}' -o partial.json
./target/release/raphit verify \
  testdata/graphml/examples/layout/orthogonal1.graphml \
  --layout orthogonal_classic --strict
```

`run` accepts either `run <layout> <input>` or
`run --layout <layout> <input>`. Inputs are `.graphml`/`.graphmlz` or JSON
serializations of `Graph` (produced by a previous `--format json` run). Output
format is inferred from the extension or forced with `--format json|svg`.
`--options` accepts a JSON file or inline JSON containing any subset of
[`LayoutOptions`](crates/raphit/src/options.rs); nested fields fall back to
defaults. `--seed`, `--orientation`, `--width`, `--height`, `--title` and
`--show-ids` are convenient overrides. `--report` writes requested/effective
layout, seed, orientation, warnings and the validation audit.

`audit <input>` prints node-overlap, containment, route-orthogonality,
route-through-node, bend and crossing statistics for any graph JSON/GraphML.
`verify` is `run` with strict audit checking. `--strict` treats non-orthogonal
routes as audit failures, so use it with an orthogonal family
(`hierarchical`, `orthogonal_*`, `flowchart`, `bpmn`, `series_parallel`,
`swimlane_hierarchic`); use `run --report` or `audit` for organic, curved or
straight-line outputs whose routes are non-orthogonal by design.

## Library usage

```rust
use raphit::{apply_layout, Edge, Graph, LayoutKind, LayoutOptions, Node, Point};

let mut graph = Graph::new();
let a = graph.add_node(Node::at("a", 0.0, 0.0));
let b = graph.add_node(Node::at("b", 0.0, 0.0));
let c = graph.add_node(Node::at("c", 0.0, 0.0));
graph.add_edge(a, b);
graph.add_edge(a, c);
graph.add_edge(b, c);

let options = LayoutOptions::default();
let report = apply_layout(&mut graph, LayoutKind::Hierarchical, &options)?;
assert_eq!(report.effective, LayoutKind::Hierarchical);

let svg = raphit::render::render_svg(&graph, &Default::default());
```

Key API pieces:

* [`Graph`](crates/raphit/src/graph.rs), `Node`, `Edge`, `NodeLabel`,
  `EdgeLabel`, `Table`/`Band` — center-based node geometry, optional full edge
  routes, nested groups via `Node::parent`, table/swimlane cell coordinates via
  `Node::{table,row,column}`.
* [`LayoutKind`](crates/raphit/src/kind.rs) — the 32 ids with display name,
  family and summary; `catalog()` returns machine-readable rows.
* [`LayoutOptions`](crates/raphit/src/options.rs) — one serde-friendly struct
  with common settings and per-family option groups; every struct implements
  `Default` and supports partial JSON overrides.
* [`apply_layout`](crates/raphit/src/lib.rs) — validates the graph, dispatches,
  applies central orientation transforms, handles group recursion and returns a
  `LayoutReport`.
* [`validation`](crates/raphit/src/validation.rs) — structural and route audits
  used by tests and CLI (`structural_issues`, `node_overlaps`,
  `group_containment_violations`, `audit_orthogonal`, `count_edge_crossings`,
  `bend_count`, …).
* [`graphml`](crates/raphit/src/graphml.rs) — GraphML reader with groups,
  proxy realizers, tables, labels, routes, styles and gzip `.graphmlz`.
* [`render`](crates/raphit/src/render.rs) — dependency-free SVG exporter.
* [`rng`](crates/raphit/src/rng.rs) — deterministic SplitMix64 generator; all
  randomness is governed by `LayoutOptions::seed`.

### Conventions

* A node's `center` is its center; `Rect` uses a top-left origin.
* `Edge::route` is a full polyline when non-empty (first/last point on the
  source/target border). Empty means an implicit center-to-center line for
  generic exporters; routers always populate routes for processed edges.
* Node label offsets `dx,dy` are relative to the node center, so labels move
  with their node. Edge label `position` is absolute; `preferred_ratio` is the
  arc-length fraction along the route.
* Layout functions are deterministic: same graph + same options = byte-identical
  JSON. There are no time-based cut-offs.
* Orientation-sensitive families are implemented once in canonical
  top-to-bottom coordinates; the dispatcher rotates the graph, node sizes,
  labels, routes and table axes according to `options.orientation`.
  Table/BPMN/swimlane/Tabular layouts handle their own axes where needed.
* Nested groups are handled by a generic recursive group wrapper: deepest
  groups first, each group's content laid out with the selected algorithm,
  group rectangles recomputed from children + insets, then the parent level.
  Custom-hierarchy families (Tree Map, Family Tree, SBGN, BPMN, Swimlane,
  Tabular, Partial) manage their own hierarchy.

## Testing

```sh
# Everything
cargo test --workspace

# One family suite (each is an integration test target)
cargo test -p raphit --test hierarchical_family
cargo test -p raphit --test orthogonal
cargo test -p raphit --test routing
cargo test -p raphit --test trees_radial
cargo test -p raphit --test circular_disk_sp
cargo test -p raphit --test organic_misc
cargo test -p raphit --test tables_bpmn
cargo test -p raphit --test family_treemap
cargo test -p raphit --test label_placement
cargo test -p raphit --test partial
cargo test -p raphit --test core_contract
cargo test -p raphit --test grouped
cargo test -p raphit --test one_click
cargo test -p raphit --test cross_cutting

# Full 32-layout gallery manifest (ignored by default; use release)
cargo test --release -p raphit --test gallery_manifest -- --ignored --nocapture

# Full local verification helper (fmt check, tests, release build, gallery, CLI smoke)
./scripts/check.sh
```

Tests are property/invariant driven rather than pixel-golden: no unrelated node
overlaps, group containment, route orthogonality/endpoints/node crossings,
ordering/level assertions, area proportionality, determinism, option behaviour
and degenerate graphs. The bundled sample corpus is **136 graphs** under
[`testdata/graphml/`](testdata/graphml/) with counts in
[`testdata/graphml/manifest.json`](testdata/graphml/manifest.json) and
[`stats.json`](testdata/graphml/stats.json).

The gallery pipeline exercises all 32 layouts on representative samples,
records every audit, and publishes SVG/PNG/JSON:

```sh
cargo build --release -p raphit-cli
<python-with-pillow> scripts/render_gallery.py
```

See [`docs/TESTING.md`](docs/TESTING.md) for the test matrix and observed
results.

## Documentation map

| Document | What it contains |
|---|---|
| [`docs/LAYOUTS.md`](docs/LAYOUTS.md) | Reader's guide to all 32 entries: id, family, algorithm, options, guarantees and limits |
| [`docs/algorithms/`](docs/algorithms/) | Per-family algorithm notes (hierarchical, orthogonal, routing, trees/radial, circular/disk/SP, organic, tables/BPMN, family/tree map, label placement, partial) |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | Crate layout, dispatch pipeline, data model and core conventions |
| [`docs/FIDELITY.md`](docs/FIDELITY.md) | Design notes, defaults and deliberate limits of the implementations |
| [`docs/TESTING.md`](docs/TESTING.md) | Test layers, matrix, sample corpus, validators and verification snapshot |
| [`scripts/check.sh`](scripts/check.sh), [`scripts/render_gallery.py`](scripts/render_gallery.py) | Local verification gate and gallery builder |

## Repository layout

```text
crates/raphit/            library: graph model, options, 32 layouts, I/O, validation, SVG, tests
crates/raphit-cli/        `raphit` command-line tool
docs/                     architecture, per-family algorithm notes, reader guide, testing
gallery/                  manifest, fixtures, generated SVG/PNG/JSON outputs, index.html
scripts/                  gallery builder and local verification
testdata/graphml/         136 bundled sample graphs + manifest/stats
```

## License

Released under the MIT License; see [`Cargo.toml`](Cargo.toml).
