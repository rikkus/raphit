# Testing and verification

Raphit's layouts are tested through property and invariant checks rather than
golden coordinates: the same graph and options must be deterministic, valid and
satisfy the guarantees documented for each family. This document lists the
layers, commands, fixture corpus and a current verification snapshot.

## How to run

```sh
# All workspace tests (unit + integration + doc tests)
cargo test --workspace

# One family suite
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

# All 32 gallery-manifest entries (ignored by default; release recommended)
cargo test --release -p raphit --test gallery_manifest -- --ignored --nocapture

# Full local verification gate
./scripts/check.sh

# Build the complete 32-layout gallery
cargo build --release -p raphit-cli
<python-with-pillow> scripts/render_gallery.py
```

`scripts/check.sh` runs the fmt check, `cargo test --workspace`, a release
build, the release-mode manifest test and two CLI smoke checks.

## Current snapshot

Measured in this workspace on 2026-12-18 (Rust 1.100.1, debug tests):

| Check | Result |
|---|---|
| `cargo test --workspace` | **400 passed, 0 failed, 1 ignored** (about 20 s) |
| Release `gallery_manifest` ignored test | **1 passed**; 32/32 entries, all structurally clean; 1,304 nodes, 1,576 edges |
| `cargo fmt --all -- --check` | clean |
| `cargo check --workspace --all-targets` | warning-free |
| `./scripts/check.sh` | exit 0 (ended by CLI smoke checks) |
| `cargo clippy --workspace --all-targets` | exit 0 with lint/style warnings; not warning-free (optional, not a gate) |

Exact counts can shift as tests are added; the commands above are authoritative.

## Test layers

### 1. Catalog and core contract (`core_contract.rs`, `kind.rs` tests)

* `LayoutKind::ALL` has 32 unique ids in a stable order; `from_id` round-trips.
* Display names and families match the public catalog (`id`, `name`, `family`,
  `summary`).
* 8 edge routers, 10 orientation-aware layouts.
* JSON round-trip preserves nodes, edges, groups, tables, labels, routes,
  styles and colors.
* GraphML reader handles all 136 bundled samples, nested groups, proxy
  realizers, table nodes and cell membership, node/edge labels, explicit routes,
  gzip input, and the legacy `RectD` GraphML dialect.
* Malformed XML, duplicate ids, dangling edges and invalid tables produce typed
  errors.
* Orientation round-trips every field, including RTL inset reflection.
* Structural validation detects overlaps and containment violations; route
  audits detect non-orthogonality, off-border endpoints and routes through
  unrelated nodes.

### 2. Family suites

Each integration target combines targeted invariant tests, option behaviour,
degenerate cases (empty, singleton, no edges, disconnected, self-loops, parallel
edges) and real sample graphs. The test matrix below summarises coverage.

### 3. Cross-cutting and integration suites

* `grouped.rs` — nested groups and group endpoints across 12 node families,
  clean hierarchical/orthogonal group routing, all orientations, determinism.
* `one_click.rs` — heuristic choice on 17 representative samples, effective
  family reporting, structural cleanliness, determinism and empty/tiny graphs.
* `cross_cutting.rs` — independent compact fixtures covering all 32 layouts:
  clean structural output, determinism, node/edge-count and node-identity
  invariants, family-specific checks, tabular modes/errors and README catalog
  consistency. Also checks no-op handling of all 32 layouts on empty/singleton
  and no-edge graphs.
* `gallery_manifest.rs` — fast cover check (32 entries, ids = catalog order) and
  an ignored release test that runs every gallery entry from
  `gallery/manifest.json`, loads its options, and asserts `Ok`, clean
  `structural_issues`, preserved node/edge counts and expected effective kind.

### 4. Sample-graph tests

The bundled sample graphs live in `testdata/graphml/` (`examples/` and `demos/`)
with 136 files, 1,304 nodes and 1,576 edges. `core_contract.rs` walks the whole
corpus and parses each file. Family suites exercise layout-specific samples
(hierarchical, orthogonal, circular, series-parallel, trees, radial, compact
disk, flowchart, SBGN, BPMN, swimlanes, family tree, treemap, labels, partial).
`testdata/graphml/manifest.json` and `stats.json` record paths, sizes, hashes
and structural facts. Three sample inputs are structurally dirty before
layout (`organic`, `circular`, `tree_map` gallery inputs); their outputs are
clean.

### 5. Gallery manifest

`gallery/manifest.json` defines one representative run per catalog entry.
`gallery_manifest.rs` verifies cover and runs all entries. `gallery/summary.json`
records each run's structural and route audit. The gallery builder fails if any
CLI run fails or any entry is not structurally clean.

## What the validators check

| Check | Meaning |
|---|---|
| `structural_issues` | finite geometry, positive node sizes, valid hierarchy/endpoints/table indices, no unrelated node overlaps, parents contain children |
| `node_overlaps` | pairwise rectangle intersection excluding ancestor/descendant pairs |
| `group_containment_violations` | child rectangle not contained in parent rectangle (small tolerance) |
| `non_orthogonal_edges` | segment with both dx and dy > 0.1 px; implicit straight edges count |
| `route_endpoint_issues` | explicit route endpoint outside its node rectangle (tolerance) |
| `route_node_crossings` | route segment intersects the interior of an unrelated node |
| `bend_count` / `count_edge_crossings` | diagnostic geometry metrics |

Node overlaps and containment are checked for every layout. Orthogonality and
no-node-crossing are hard requirements for the orthogonal family and orthogonal
routers (on ordinary graphs), and for routed variants that promise orthogonal
routes (hierarchical, flowchart, BPMN, series-parallel, swimlane-hierarchic).
Organic, radial, tree, circular, straight-line and bundling paths may cross
nodes by design; their tests focus on node placement, endpoints and the
guarantees they do promise.

## Test matrix

| Suite | Layouts | Main assertions |
|---|---|---|
| `hierarchical_family.rs` | hierarchical, flowchart, sbgn | DAG layer order, cycle handling, layer strategies, orientations, crossing sanity, orthogonal/curved route audits, dummy/back/self-loop handling, components, flowchart branch directions, SBGN process alternation and group containment |
| `orthogonal.rs` | orthogonal_classic, orthogonal_uml, orthogonal_compact | clean structure, orthogonal/endpoints/no unrelated-node crossings, no overlaps, UML flow, alignment, compactness, orientations, option variants |
| `routing.rs` | all 8 `route_*` | nodes unmoved; processed edges routed; orthogonal audits; organic avoidance; straight = clipped 2-point; bundling merges compatible edges; curved smoothing; scopes; self-loops/parallel; determinism |
| `trees_radial.rs` | tree_directed, tree_balloon, radial | tree depth/ordering, no overlaps, orientations, child policies, balloon wedge/containment, radial ring membership and sector order, root policies, non-tree fallback, routing styles |
| `circular_disk_sp.rs` | circular, compact_disk, series_parallel | circular membership/partition styles/routes, disk containment and radius sanity, SP recognition/decomposition/ordering/alignment/error for non-SP |
| `organic_misc.rs` | organic, components, random | force layout non-overlap/connectivity/types/avoid-node edges, fixed and from-sketch, all 8 component styles + rigid offsets, random area/seed/determinism |
| `tables_bpmn.rs` | swimlane_hierarchic, swimlane_organic, tabular, bpmn | table cell preservation and containment, lane ordering, tabular modes incl. ExistingTable validation, BPMN pools/lanes/styles/flows, selected routing mode |
| `family_treemap.rs` | family_tree, tree_map | family validation/generations/couples/sort/alignment/orientations/sample; treemap containment/area proportionality/order/tilings/weights/insets/min sizes/hierarchy |
| `label_placement.rs` | label_placement | dense fixture overlap reduction, elements unmoved, internal labels untouched, model regions, selected-only, optimization/determinism, multiple labels |
| `partial.rs` | partial | fixed nodes exact, unit collision-free placement, strategies, orientations, neighbor/initial placement, element-color criteria, selected routing, sample + grouped containment |
| `core_contract.rs` | catalog, I/O, validator, corpus | 32 catalog entries, GraphML parser over 136 samples, group/table/label semantics, orientation round-trips |
| `grouped.rs` | generic wrapper around 12 node families | nested groups and group endpoints, containment, clean hierarchical/orthogonal routes, all orientations, determinism, cross-edge endpoints |
| `one_click.rs` | one_click | heuristic choice on 17 representative samples, effective family/report, structural cleanliness, determinism, empty/tiny cases |
| `cross_cutting.rs` | all 32 + catalog | independent all-32 run/determinism/cleanliness, fixed-node invariants, family-specific invariants, tabular/family preconditions, README catalog consistency |
| `gallery_manifest.rs` | all 32 gallery entries | manifest cover and release run; clean output, preserved counts, expected effective kinds |
| unit tests (`--lib`) | core + helper modules | RNG, orientation, validation, option round-trips, module-level white-box tests (62 total) |

## Limits of verification

* No golden-coordinate comparison: algorithms are independent implementations,
  and tests assert invariants and option sensitivity rather than exact drawings.
* Optimality (minimum crossings, minimum disk radius, globally optimal label
  placement) is not proven; heuristics are documented as such.
* Most tests use compact synthetic fixtures or the bundled sample corpus.
  Performance targets are modest and checked only where documented (for example
  the 120-node orthogonal and dense routing cases).
* Visual quality is reviewed by inspecting the generated gallery; it is not an
  automated pixel test.
