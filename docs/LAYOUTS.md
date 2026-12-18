# Raphit layout guide — all 32 catalog entries

This is the reader's guide to Raphit's 32 layout algorithms, in the order of
`LayoutKind::ALL` and `raphit list`. Each entry gives the catalog number, Rust
and CLI id, display name and family, what the algorithm does, the main
`LayoutOptions` fields, what is guaranteed and audited, and the deliberate
limits. Full algorithm notes and option tables are in the linked family
documents; images and reports are the gallery outputs from
`gallery/manifest.json`.

**Catalog at a glance**

| # | id | Name | Family |
|---|---|---|---|
| 1 | `hierarchical` | Hierarchical | `layered` |
| 2 | `organic` | Organic | `organic` |
| 3 | `orthogonal_classic` | Orthogonal Classic | `orthogonal` |
| 4 | `orthogonal_uml` | Orthogonal Directed | `orthogonal` |
| 5 | `orthogonal_compact` | Orthogonal Compact | `orthogonal` |
| 6 | `circular` | Circular | `circular` |
| 7 | `tree_directed` | Directed Tree | `tree` |
| 8 | `tree_balloon` | Balloon Tree | `tree` |
| 9 | `radial` | Radial | `radial` |
| 10 | `compact_disk` | Compact Disk | `packing` |
| 11 | `series_parallel` | Series-Parallel | `layered` |
| 12 | `route_polyline` | Polyline Routing | `edge-routing` |
| 13 | `route_channel` | Channel Routing | `edge-routing` |
| 14 | `route_bus` | Bus Routing | `edge-routing` |
| 15 | `route_orthogonal` | Orthogonal Routing | `edge-routing` |
| 16 | `route_organic` | Organic Routing | `edge-routing` |
| 17 | `route_straight_line` | Straight-Line Routing | `edge-routing` |
| 18 | `route_edge_bundling` | Edge Bundling | `edge-routing` |
| 19 | `route_curved` | Curved Routing | `edge-routing` |
| 20 | `label_placement` | Label Placement | `labeling` |
| 21 | `partial` | Partial Layout | `partial` |
| 22 | `components` | Components | `components` |
| 23 | `random` | Random | `random` |
| 24 | `swimlane_hierarchic` | Hierarchical Swimlanes | `tables` |
| 25 | `swimlane_organic` | Organic Swimlanes | `tables` |
| 26 | `tabular` | Tabular | `tables` |
| 27 | `flowchart` | Flowchart | `domain` |
| 28 | `bpmn` | BPMN | `domain` |
| 29 | `sbgn` | SBGN | `domain` |
| 30 | `family_tree` | Family Tree | `domain` |
| 31 | `tree_map` | Tree Map | `hierarchy` |
| 32 | `one_click` | Automatic Layout | `meta` |

`raphit list` prints the same number, id, name and family columns;
`raphit list --json` and `raphit catalog-json` expose the catalog to tools.

**Conventions**

* Option names are `LayoutOptions` paths. Shared top-level options are `seed`,
  `orientation`, `node_distance`, `layer_distance`, `edge_distance`,
  `component_spacing`, `margin`, `selected_nodes`, `selected_edges`,
  `fixed_nodes`, `node_types`; defaults/enums are in
  [`options.rs`](../crates/raphit/src/options.rs).
* *Structural clean* means `validation::structural_issues` is empty — finite
  geometry, positive sizes, no unrelated node overlap, valid hierarchy/tables
  and route endpoints. It does **not** mean every edge is orthogonal or
  node-free; each family is audited against its own contract (for example
  Compact Disk and Random deliberately do no edge routing).
* Orientation: Hierarchical, Organic, the three Orthogonal layouts, Directed
  Tree, Series-Parallel, Flowchart, SBGN and Family Tree honour all four
  orientations through a central canonical (top-to-bottom) transform. Circular,
  Balloon Tree, Radial, Compact Disk, Tree Map, Components, Random, the
  routers and Label Placement are rotationally symmetric or fixed-axis and
  ignore it. BPMN/Swimlane/Tabular resolve orientation themselves; Partial uses
  `partial.orientation`. `orientation` is a top-level option throughout.
* Re-run any entry with `raphit verify <graph> --layout <id> --strict`, or
  compare with `gallery/reports/<id>.json` (`audit` block). Per-family test
  suites are listed in [TESTING.md](TESTING.md).

---

## 1. Hierarchical — family `layered`

### 1. Hierarchical — `hierarchical` · family `layered`
**Algorithm.** Full Sugiyama-style layered pipeline: feedback-arc cycle removal,
layer assignment (`optimal`, `topmost`, `bfs`, `from_sketch`), dummy nodes and
barycenter crossing minimisation with restarts, isotonic (PAVA) x-coordinates
with straight chains/degree-one alignment, layer bands and channel/track
planning, then style-specific routes. Handles disconnected components,
self-loops, parallel edges and selected-only/incremental anchoring.
**Key options.** `hierarchical.layer_assignment`, `hierarchical.routing`,
`hierarchical.layer_alignment`, `layer_distance`, `node_distance`,
`hierarchical.layout_components_separately`, `hierarchical.component_arrangement`,
`hierarchical.consider_edge_direction`, `hierarchical.from_sketch`,
`hierarchical.incremental`, `hierarchical.selected_only`,
`hierarchical.automatic_edge_grouping`, `hierarchical.automatic_bus_routing`,
`hierarchical.consider_node_labels`, `hierarchical.edge_labeling`,
`hierarchical.grid`/`grid_spacing`.
**Guarantees / validation.** No unrelated overlaps; forward edges respect layer
order; every edge has an explicit border-ended route; default orthogonal routing
passes `audit_orthogonal` (0 route/node crossings); deterministic. Covered by
`tests/hierarchical_family.rs` (44 tests, incl. 250-node DAG).
**Known limitations.** A local-improvement layer assigner rather than exact
network-simplex/Brandes–Köpf; bus grouping and symmetry are approximations;
`fixed_nodes` is not interpreted (use incremental/`selected_only`); integrated
(space-reserving) edge labeling is not implemented — labels are placed after
routing and can overlap in dense graphs.
[Algorithm notes](algorithms/hierarchical.md) · [gallery](https://rikkus.github.io/raphit/#hierarchical) · [report](https://rikkus.github.io/raphit/reports/hierarchical.json)

---

## 2. Organic — family `organic`

### 2. Organic — `organic` · family `organic`
**Algorithm.** Deterministic force-directed layout (Fruchterman–Reingold /
spring-electrical hybrid): phyllotaxis/sketch initialisation, rectangle-aware
repulsion, springs targeting `preferred_edge_length`, weak gravity, Louvain-style
clustering and substructure regularisation (cycles/paths/stars/trees), overlap
removal and shelf packing of components. Edges then get clipped straight routes
or obstacle-avoiding grid-A* routes when `avoid_node_edge_overlaps` is on;
optional flow alignment.
**Key options.** `organic.iterations`, `organic.quality`,
`organic.preferred_edge_length`, `organic.compactness`, `organic.gravity`,
`organic.natural_clustering`, `organic.clustering_strength`,
`organic.avoid_node_edge_overlaps`, `organic.allow_overlaps`,
`organic.from_sketch`, `organic.selected_only`, `organic.separate_components`,
`organic.use_existing_bends`; `node_types`, `fixed_nodes`, `selected_nodes`,
`seed`.
**Guarantees / validation.** With `allow_overlaps=false` (default) no unrelated
node overlaps; fixed/unselected nodes keep exact centres; deterministic;
node-free routes where the geometry leaves a corridor; exercised by
`tests/organic_misc.rs`.
**Known limitations.** Force heuristic — no optimality or exact substructure
matrix; Louvain is one local phase; component packing is heuristic; parallel
edges may share routes; edge-label positions are cleared; default iterations are
a quality-scaled budget (about 427). On dense samples the auto-fit gallery image
makes labels tiny (~3 px).
[Algorithm notes](algorithms/organic.md) · [gallery](https://rikkus.github.io/raphit/#organic) · [report](https://rikkus.github.io/raphit/reports/organic.json)

---

## 3–5. Orthogonal — family `orthogonal`

### 3. Orthogonal Classic — `orthogonal_classic` · family `orthogonal`
**Algorithm.** Undirected, connectedness-aware layered orthogonal layout:
per-component BFS layering, barycenter ordering and isotonic x-assignment.
Substructure recognisers arrange simple cycle components as rectangular rings,
paths as straight chains and trees as layered trees; components are shelf
packed. All edges are routed by the shared coordinate-compressed orthogonal grid
router with stubs, ordered ports, bend/crossing/overlap/halo costs and A* (or
pattern) search.
**Key options.** `orthogonal.style`, `orthogonal.use_substructures`,
`orthogonal.tree_style`/`chain_style`/`cycle_style`,
`orthogonal.uniform_port_assignment`, `orthogonal.grid`/`grid_spacing`,
`orthogonal.path_finding_high_quality`, `orthogonal.bend_cost`,
`orthogonal.edge_crossing_cost`, `orthogonal.node_overlap_cost`,
`orthogonal.space_driven_ratio`, `orthogonal.from_sketch`,
`orthogonal.aspect_ratio`, `orientation`.
**Guarantees / validation.** No overlaps; every route is orthogonal with border
endpoints and avoids unrelated nodes; deterministic; `audit_orthogonal` clean;
`tests/orthogonal.rs`.
**Known limitations.** Constructive placement and grid routing rather than
planarisation/visibility machinery; substructure detection is conservative;
weighted/capped A* is not globally optimal; `orthogonal.routing` is always
orthogonal; edge labels are not placed; Node Boxes/Mixed styles are approximate
shelf/grid packings.
[Algorithm notes](algorithms/orthogonal.md) · [gallery](https://rikkus.github.io/raphit/#orthogonal_classic) · [report](https://rikkus.github.io/raphit/reports/orthogonal_classic.json)

### 4. Orthogonal Directed — `orthogonal_uml` · family `orthogonal`
**Algorithm.** Direction-driven layered orthogonal layout: active directed
edges are ranked with feedback-arc-set cycle removal then longest-path
layering; backward edges are ignored for rank and routed around the layers.
Within-layer order is barycenter/sketch based, x is PAVA + chain straightening,
and the shared grid router produces the orthogonal routes; optional
`automatic_edge_grouping` gives shared ports/stubs.
**Key options.** `orthogonal.directed_only`, `orthogonal.automatic_edge_grouping`,
`orthogonal.use_substructures`, `orthogonal.uniform_port_assignment`,
`orthogonal.grid`, `orthogonal.bend_cost`, `orthogonal.edge_crossing_cost`,
`orthogonal.node_overlap_cost`,
`orthogonal.path_finding_high_quality`, `orthogonal.from_sketch`, `orientation`.
**Guarantees / validation.** For DAGs every active directed edge points down in
canonical order (and in the requested orientation after transform);
orthogonal, border-ended, node-free routes; no overlaps; deterministic;
`tests/orthogonal.rs`.
**Known limitations.** Cycles are represented by feedback edges routed against
the flow; only `directed` edges influence ranks while `directed_only=true`;
compass/UML details are heuristic; labels are not placed. The GraphML reader
imports the class-name label of `UMLClassNode` (the gallery image shows
Employee, Lecturer, …), but UML attribute/method compartments are not modelled
by the graph/data model.
[Algorithm notes](algorithms/orthogonal.md) · [gallery](https://rikkus.github.io/raphit/#orthogonal_uml) · [report](https://rikkus.github.io/raphit/reports/orthogonal_uml.json)

### 5. Orthogonal Compact — `orthogonal_compact` · family `orthogonal`
**Algorithm.** Packing-first orthogonal layout: nodes are ordered by BFS (or
sketch), shelf-packed with `orthogonal.compact_placement` (`rows` or
first-fit-decreasing `packed_compact_rectangle`) at an aspect-ratio-driven target
width, optionally snapped to the grid, then all edges are routed by the shared
cost-based orthogonal router (A* or pattern mode). Layer structure and the
Classic substructure options do not affect the packing.
**Key options.** `orthogonal.compact_placement`, `orthogonal.aspect_ratio`,
`orthogonal.grid`/`grid_spacing`, `orthogonal.min_first_segment_length`,
`orthogonal.min_last_segment_length`,
`orthogonal.min_segment_length`, `orthogonal.bend_cost`,
`orthogonal.edge_crossing_cost`, `orthogonal.node_overlap_cost`,
`orthogonal.space_driven_ratio`, `orthogonal.path_finding_high_quality`,
`orthogonal.from_sketch`,
`orthogonal.use_view_aspect_ratio`.
**Guarantees / validation.** No node overlaps; all routes orthogonal, border-ended
and node-free; deterministic; smaller area than layered layouts on branching /
disconnected graphs.
**Known limitations.** Packing + cost-based routing rather than a divide-and-
conquer compact strategy; branch structure is not used; minimum segment
lengths are soft hints; dense graphs can produce visually busy routing (the
gallery sample has 132 bends and 37 crossings).
[Algorithm notes](algorithms/orthogonal.md) · [gallery](https://rikkus.github.io/raphit/#orthogonal_compact) · [report](https://rikkus.github.io/raphit/reports/orthogonal_compact.json)

---

## 6–11. Circular, packing, tree and radial — families `circular`, `tree`, `radial`, `packing`, `layered`

### 6. Circular — `circular` · family `circular`
**Algorithm.** Partitions the graph (`single_cycle`, `bcc_compact`,
`bcc_isolated`, `custom_groups`), orders each partition around its boundary and
lays it out in one of four styles (`circle`, `disk`, `organic_disk`,
`compact_disk`). A collision-aware radial BFS partition tree arranges the
partitions; every edge gets a full polyline using per-context edge styles
(interior / inter-partition / circle), routing policy (straight, curved,
exterior arcs, bundled) and arc parameters.
**Key options.** `circular.partition`, `circular.partition_style`,
`circular.edge_routing`, `circular.edge_style_interior`,
`circular.edge_style_inter`, `circular.edge_style_circle`,
`circular.edge_to_edge_distance`, `circular.circle_distance`,
`circular.auto_radius`/`fixed_radius`, `circular.min_node_distance`,
`circular.enable_edge_bundling`, `circular.bundling_strength`,
`circular.from_sketch`, `circular.selected_only`, `circular.allow_overlaps`,
`circular.partition_spacing`.
**Guarantees / validation.** Every node belongs to exactly one partition;
partition bounding circles are separated; explicit border-ended routes; no
overlaps by default; circle radius / BCC invariants; deterministic;
`tests/circular_disk_sp.rs`.
**Known limitations.** BFS spanning partition tree and heuristic partition
placement rather than an exact radial tree; inter-partition straight routes can
pass through nodes (1 route/node crossing in the gallery); node label placement
is not implemented; bundling is a midpoint-pull approximation; `selected_only`
places the selection separately.
[Algorithm notes](algorithms/circular_disk_sp.md) · [gallery](https://rikkus.github.io/raphit/#circular) · [report](https://rikkus.github.io/raphit/reports/circular.json)

### 7. Directed Tree — `tree_directed` · family `tree`
**Algorithm.** One root per component by `root_policy`, BFS spanning forest,
layering by `child_placement`, contour-merging tidy x-placement with variable
node sizes and stacked-leaf/child-alignment handling; components are shelf
packed. Tree edges use straight or orthogonal routing per `routing` /
`orthogonal_edge_routing`; all non-tree edges use `tree.routing`. Styles
`directed`, `horizontal_vertical` and `compact` share the engine.
**Key options.** `tree.style`, `tree.root_policy`, `tree.child_placement`,
`tree.port_style`, `tree.routing`, `tree.orthogonal_edge_routing`,
`tree.child_alignment`, `tree.enforce_global_layering`, `tree.from_sketch`,
`tree.act_on_selection_only`, `tree.horizontal_spacing`, `tree.vertical_spacing`,
`tree.allow_multi_parent`, `tree.bundling_strength`.
**Guarantees / validation.** No unrelated overlaps; children on later layers than
their parent; tidy tree with no node-crossing straight tree edges (orthogonal
mode audited clean where the grid limit allows); deterministic;
`tests/trees_radial.rs`.
**Known limitations.** General/multi-parent graphs are reduced to one BFS parent
per node (twin blocks are not rebuilt; `allow_multi_parent` is accepted but does
not change this); labels are not reserved by the layout; HV/Compact are
approximations; for >110 nodes exact orthogonal A* is disabled and fallbacks may
be used.
[Algorithm notes](algorithms/trees_radial.md) · [gallery](https://rikkus.github.io/raphit/#tree_directed) · [report](https://rikkus.github.io/raphit/reports/tree_directed.json)

### 8. Balloon Tree — `tree_balloon` · family `tree`
**Algorithm.** Root choice + BFS forest; size-aware subtree weights allocate
nested angular wedges (root sector, capped child wedge); child radii use the
parent/child support extents plus `minimal_edge_length`; collision relaxation
pushes outer nodes along their rays; optional interleaving, chain straightening
and node-labelling modes. Non-tree edges use `balloon.routing`.
**Key options.** `balloon.root_policy`, `balloon.preferred_child_wedge_degrees`,
`balloon.preferred_root_wedge_degrees`, `balloon.minimal_edge_length`,
`balloon.compactness_factor`, `balloon.straighten_chains`,
`balloon.place_children_interleaved`, `balloon.node_labeling`,
`balloon.routing`, `balloon.place_edge_labels`, `balloon.from_sketch`,
`balloon.act_on_selection_only`, `balloon.allow_overlaps`.
**Guarantees / validation.** Children stay in nested wedges; parent/child boxes
do not overlap; no unrelated overlaps default; deterministic; label collision
bounds when `node_labeling` is on; `tests/trees_radial.rs`.
**Known limitations.** Heuristic wedge/radius allocation, not an exact
compactness optimum; non-tree edges are routed by generic styles; straight tree
edges can cross an unrelated node (1 in the gallery); labels are not rotated;
multi-parent graphs use a spanning tree.
[Algorithm notes](algorithms/trees_radial.md) · [gallery](https://rikkus.github.io/raphit/#tree_balloon) · [report](https://rikkus.github.io/raphit/reports/tree_balloon.json)

### 9. Radial — `radial` · family `radial`
**Algorithm.** Chooses centers (`center_policy`: directed root, centrality,
weighted centrality, selected nodes), builds a multi-source BFS forest and
assigns circles (`distance_from_center`, `hierarchic`, `dendrogram`); size-aware
angular sectors are nested by subtree weight and radii are solved inside out for
non-overlap. Edge routing is `straight`, `arc`, `curved`, `radial_polyline` or
`bundled`.
**Key options.** `radial.center_policy`, `radial.circle_assignment`,
`radial.routing`, `radial.min_circle_distance`, `radial.min_node_distance`,
`radial.min_sector_distance`, `radial.max_child_sector_degrees`,
`radial.edge_smoothness`, `radial.bundling_strength`, `radial.from_sketch`,
`radial.selected_only`, `radial.allow_overlaps`.
**Guarantees / validation.** Center at origin (single center); ring membership
per strategy (e.g. Hierarchic has no same-circle edge, Dendrogram leaves on the
outermost ring); no overlaps default; nested sectors; explicit border-ended
routes; deterministic; `tests/trees_radial.rs`.
**Known limitations.** Radial edge routing does not avoid unrelated nodes; no
node-labeling option is exposed; heuristic sector/radius
packing; multi-center selection can be separated under Hierarchic to avoid
same-ring edges.
[Algorithm notes](algorithms/trees_radial.md) · [gallery](https://rikkus.github.io/raphit/#radial) · [report](https://rikkus.github.io/raphit/reports/radial.json)

### 10. Compact Disk — `compact_disk` · family `packing`
**Algorithm.** Packs arbitrary node rectangles (inflated by `min_node_distance`)
into a small disk: golden-angle spiral and disk-row seeds, radial contraction,
shrink-and-repair compaction, node-type cluster packing; keeps the candidate
with the smallest radius about its bounding-box centre. A post-pass installs
clipped straight border-to-border routes and small self-loops; edges do not
influence the packing.
**Key options.** `compact_disk.from_sketch`, `compact_disk.min_node_distance`,
`compact_disk.allow_overlaps`, `compact_disk.max_iterations`,
`compact_disk.padding`, `node_types`, `seed`, `margin`.
**Guarantees / validation.** All node corners lie inside the disk radius around
the bounding-box centre; no overlaps and a gap of at least `min_node_distance`
by default; deterministic; `tests/circular_disk_sp.rs`.
**Known limitations.** Radius is measured from the bounding-box centre, not the
true minimal enclosing circle; no edge routing — straight edges can cross nodes
(96 route/node crossings in the gallery); no node-label modes; `from_sketch`
uses an uncompacted angular ring seed; very large graphs can need a lower
`max_iterations`.
[Algorithm notes](algorithms/circular_disk_sp.md) · [gallery](https://rikkus.github.io/raphit/#compact_disk) · [report](https://rikkus.github.io/raphit/reports/compact_disk.json)

### 11. Series-Parallel — `series_parallel` · family `layered`
**Algorithm.** Recognises two-terminal directed series-parallel components by
parallel/series reduction into an SP expression tree; non-SP components return
`NotSeriesParallel` (unless `fallback_to_hierarchical`). Recursively places the
SP tree with the source above the sink, series chains in flow order and parallel
branches side by side, aligns branch content, then routes edges (orthogonal,
polyline/octilinear, straight, curved; organic/bundled map to orthogonal).
**Key options.** `series_parallel.vertical_alignment`,
`series_parallel.from_sketch`, `series_parallel.routing`,
`series_parallel.port_style`, `series_parallel.route_edges_in_flow`,
`series_parallel.fallback_to_hierarchical`, `series_parallel.node_edge_distance`,
`series_parallel.edge_edge_distance`,
`series_parallel.min_first_segment_length`,
`series_parallel.min_last_segment_length`,
`series_parallel.min_edge_length`, `series_parallel.consider_node_labels`,
`series_parallel.place_edge_labels`.
**Guarantees / validation.** Rejects self-loops, multiple sources/sinks, cycles
and non-SP components with a reason; all edges point down in canonical order;
no overlaps; orthogonal audit clean; deterministic; `tests/circular_disk_sp.rs`.
**Known limitations.** TTSP only — undirected edges are treated as directed
source→target, and multi-source/sink components are rejected rather than split;
no global crossing minimisation; Polyline/Octilinear are chamfered orthogonal
paths, not a general minimum-bend search; labels only placed at preferred ratio.
[Algorithm notes](algorithms/circular_disk_sp.md) · [gallery](https://rikkus.github.io/raphit/#series_parallel) · [report](https://rikkus.github.io/raphit/reports/series_parallel.json)

---

## 12–19. Edge routing — family `edge-routing`

All eight routers keep **node geometry fixed** and rewrite `Edge::route` only
for the edges selected by `routing.scope` (all, selected edges, edges at
selected nodes or whole buses). Processed edges get explicit full polylines with
border endpoints; unprocessed edges, routes and labels are untouched.
`routing.place_edge_labels` repositions labels of processed edges at their
preferred arc-length ratio. The shared cost/scope machinery is documented in
[routing.md](algorithms/routing.md).

### 12. Polyline Routing — `route_polyline` · family `edge-routing`
**Algorithm.** Style chosen by `routing.polyline_routing`: `orthogonal` uses the
shared lattice A* router; `octilinear` runs 8-direction A* (0°/45°/90° segments);
`polyline` is the default octilinear A* result with merged bends; `curved` routes
orthogonally then applies cubic-Bézier smoothing. Optional
`route_through_existing_bends` treats old interior points as mandatory waypoints,
and `bus_membership` reroutes bus groups through shared trunks.
**Key options.** `routing.polyline_routing`, `routing.scope`,
`routing.optimization`, `routing.monotonic`/`enforce_monotonic`,
`routing.bend_cost`, `routing.crossing_cost`, `routing.node_overlap_cost`,
`routing.grid`/`grid_spacing`, `routing.route_through_existing_bends`,
`routing.bus_membership`, `routing.enable_rerouting`,
`routing.first_segment_length`/`last_segment_length`,
`routing.consider_node_labels`, `routing.place_edge_labels`.
**Guarantees / validation.** Nodes unchanged; processed edges explicit,
border-ended and obstacle-free; Polyline/Octilinear slopes are 0, ∞ or ±1;
deterministic; `tests/routing.rs` (36 tests).
**Known limitations.** Weighted heuristic, not optimal; "Polyline" does not
introduce arbitrary angles; waypoint legs are routed independently (monotonic
restrictions ignored there); `orthogonal` is the only guaranteed-axis style.
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_polyline) · [report](https://rikkus.github.io/raphit/reports/route_polyline.json)

### 13. Channel Routing — `route_channel` · family `edge-routing`
**Algorithm.** A genuine channel router: node projections are merged into free
vertical/horizontal channel gaps (plus outer channels); up to four lanes per
channel carry edge paths between port connectors. `channel_path_finding=high_quality`
runs A* on the channel graph; `high_performance` evaluates straight/L/Z/U
patterns first; if no channel path exists the edge falls back to the orthogonal
lattice router.
**Key options.** `routing.channel_path_finding`, `routing.scope`,
`routing.grid`/`grid_spacing`, `routing.bend_cost`, `routing.crossing_cost`,
`routing.node_overlap_cost`, `routing.monotonic`, `routing.min_edge_distance`,
`routing.min_node_distance`, `routing.consider_node_labels`,
`routing.place_edge_labels`.
**Guarantees / validation.** Processed routes orthogonal, border-ended and
node-free; lanes are not shared; deterministic; fallback keeps the contract.
**Known limitations.** On dense/irregular layouts the corridors produce many
long parallel runs and crossings (gallery: 153 bends, 25 crossings); pattern
mode differs from A*; no port balancing or bend optimality guarantee; fallback to
the orthogonal router.
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_channel) · [report](https://rikkus.github.io/raphit/reports/route_channel.json)

### 14. Bus Routing — `route_bus` · family `edge-routing`
**Algorithm.** Groups edges into buses (`bus_membership`; `none` = one bus for
this entry), computes A* seed routes, then selects horizontal/vertical trunk
lanes in free gaps and attaches ordered perpendicular branches from/to node
borders; up to `preferred_segment_count` trunks that each cover at least
`min_bus_connections` edges are kept, the rest fall back to A*.
**Key options.** `routing.bus_membership`, `routing.preferred_segment_count`,
`routing.min_segment_length`, `routing.min_bus_connections`, `routing.scope`,
`routing.crossing_cost`, `routing.grid`/`grid_spacing`, distances,
`routing.consider_node_labels`, `routing.place_edge_labels`.
**Guarantees / validation.** Nodes fixed; processed routes orthogonal,
border-ended and node-free; trunk overlap within a bus is intentional; edges
outside a bus never share collinear routes; deterministic.
**Known limitations.** No forced common hub point; blocked branches fall back to
A*; on a large multi-edge graph treated as one bus the trunk fan can become a
dense comb (the gallery therefore uses the 29-node hierarchical sample, where
the backbone reads clearly).
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_bus) · [report](https://rikkus.github.io/raphit/reports/route_bus.json)

### 15. Orthogonal Routing — `route_orthogonal` · family `edge-routing`
**Algorithm.** Sparse uniform lattice A* over `(x, y, direction)` states with
bend, crossing, node-halo/overlap and centre/space costs; ports are assigned to
natural sides with optional local crossing minimisation; attempts include a
full-grid fallback, and a bounded reroute pass can move crossing edges.
Self-loops and parallel edges receive dedicated ports/loops.
**Key options.** `routing.scope`, `routing.grid`/`routing.grid_spacing`,
`routing.bend_cost`, `routing.crossing_cost`, `routing.node_overlap_cost`,
`routing.prefer_center`, `routing.local_crossing_minimization`,
`routing.reroute_crossing_edges`, `routing.monotonic` /
`routing.enforce_monotonic`, `routing.min_node_distance` /
`routing.use_custom_node_distance`, first/last segment lengths,
`routing.consider_node_labels`, `routing.place_edge_labels`.
**Guarantees / validation.** Every processed route orthogonally connects exact
border endpoints and avoids unrelated nodes; routes are separated on lattice
edges where ports allow; deterministic.
**Known limitations.** Lattice-based (not continuous) and weighted/capped, so not
globally optimal; crowded node sides may place ports closer than
`routing.min_edge_distance`; rerouting is best effort.
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_orthogonal) · [report](https://rikkus.github.io/raphit/reports/route_orthogonal.json)

### 16. Organic Routing — `route_organic` · family `edge-routing`
**Algorithm.** For each processed edge: start from a feasible seed (existing
route with `use_existing_bends`, else an orthogonal A* route or straight clip),
resample, relax interior points with spring/Laplacian forces and strong
node-rectangle repulsion, then smooth with a centripetal Catmull-Rom spline and
validate; invalid smoothing falls back to the relaxed or seed route.
`route_only_necessary` skips edges whose current route is already clear.
**Key options.** `routing.scope`, `routing.use_existing_bends`,
`routing.route_only_necessary`, `routing.min_node_distance` /
`routing.use_custom_node_distance`, `routing.min_edge_distance`,
deterministic iteration caps (no wall-clock options), `routing.place_edge_labels`.
**Guarantees / validation.** Nodes fixed; no unrelated-node crossings whenever a
feasible route exists; explicit border-ended routes; deterministic.
**Known limitations.** Deterministic force relaxation, not simulated annealing;
no edge–edge repulsion; tight corridors return the seed (valid but not organic);
does not do bus routing.
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_organic) · [report](https://rikkus.github.io/raphit/reports/route_organic.json)

### 17. Straight-Line Routing — `route_straight_line` · family `edge-routing`
**Algorithm.** Every processed non-loop edge becomes the two-point line clipped
to the source and target node borders; all existing bends are discarded.
Self-loops become small loops; optional label placement follows the new route.
**Key options.** `routing.scope`, `routing.place_edge_labels`; selection via
`selected_nodes` / `selected_edges`.
**Guarantees / validation.** Straight border-ended routes, nodes fixed,
deterministic; structure remains clean.
**Known limitations.** Deliberately no obstacle avoidance — routes routinely
cross unrelated nodes (11 in the gallery, plus 33 non-orthogonal edges); that is
the point of "remove bends", not a defect.
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_straight_line) · [report](https://rikkus.github.io/raphit/reports/route_straight_line.json)

### 18. Edge Bundling — `route_edge_bundling` · family `edge-routing`
**Algorithm.** Deterministic FDEB: edges start as straight clipped chords,
are sampled, and compatible edges attract each other through springs/Laplacian
smoothing over bounded iterations; results are reparameterised and sampled with
a centripetal Catmull-Rom spline. `bundling_strength`/`bundling_quality` scale
the step and sampling/iteration counts.
**Key options.** `routing.bundling_strength`, `routing.bundling_quality`,
`routing.scope`, `routing.place_edge_labels`, `seed`.
**Guarantees / validation.** Nodes fixed; processed edges get explicit smooth
border-to-border routes; deterministic for a fixed seed; parallel edges bundle
identically.
**Known limitations.** Simplified FDEB (compatibility on straight chords, not
local tangents); no obstacle avoidance and bundling may overlap nodes (24
route/node crossings in the gallery); existing bends are ignored; the 123/243
sample is dense (15,326 bends).
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_edge_bundling) · [report](https://rikkus.github.io/raphit/reports/route_edge_bundling.json)

### 19. Curved Routing — `route_curved` · family `edge-routing`
**Algorithm.** A smoothing stage over an existing polyline (or a clipped straight
route if none): endpoints are anchored to the node borders, then corners are
replaced by cubic-Bézier arcs (`curve_connection=default`) or a centripetal
Catmull-Rom spline (`curve_connection=organic`). `smoothness`, `curve_tension`
and `u_turn_symmetry` control rounding; results are sampled back to polylines.
**Key options.** `routing.curve_connection`, `routing.smoothness`,
`routing.curve_tension`, `routing.u_turn_symmetry`, `routing.scope`,
`routing.place_edge_labels`.
**Guarantees / validation.** Nodes fixed; endpoints stay exactly on the borders;
explicit smooth routes; deterministic.
**Known limitations.** No obstacle avoidance — rounding may cut corners relative
to the input polyline; `route_through_existing_bends` is ignored; tension and
symmetry apply only to the default connection style.
[Algorithm notes](algorithms/routing.md) · [gallery](https://rikkus.github.io/raphit/#route_curved) · [report](https://rikkus.github.io/raphit/reports/route_curved.json)

---

## 20. Label Placement — family `labeling`

### 20. Label Placement — `label_placement` · family `labeling`
**Algorithm.** Moves labels only. External node labels get candidate rings
around the node; edge labels get candidates by arc-length fraction and
perpendicular offset according to `edge_label_model`. Greedy placement (largest
labels first) minimises preference plus label–label, node and unrelated-edge
overlap costs, followed by optional coordinate-descent passes. Centred/internal
node labels and `AsIs` labels stay fixed.
**Key options.** `label.place_node_labels`, `label.place_edge_labels`,
`label.selected_only`, `label.use_optimization`,
`label.optimization_strategy`, `label.allow_node_overlaps`,
`label.allow_edge_overlaps`, `label.use_postprocessing`,
`label.edge_label_model`, `label.auto_rotate`; `selected_nodes`,
`selected_edges`.
**Guarantees / validation.** Node centres/sizes, edge routes and hierarchy are
never changed; internal labels are untouched; the 66-label fixture goes from 5
label–label overlaps to 0 and 22 external-label/node overlaps to ≤2; deterministic.
**Known limitations.** No rotation (`auto_rotate` has no effect); internal vs
external is inferred from geometry; one global edge-label model; no leader lines;
dense unsolvable cases may retain overlaps; label placement cannot fix
pre-existing route/node crossings.
[Algorithm notes](algorithms/label_placement.md) · [gallery](https://rikkus.github.io/raphit/#label_placement) · [report](https://rikkus.github.io/raphit/reports/label_placement.json)

---

## 21–23. Partial, components and random — families `partial`, `components`, `random`

### 21. Partial Layout — `partial` · family `partial`
**Algorithm.** Selects movable nodes (`partial.criteria=selection` from
`selected_nodes`, or element colour), builds units according to
`partial.placement_strategy`, lays each unit out internally with
`partial.unit_layout` (sibling engines on a temporary flat graph, or `as_is`),
then places units as rigid blocks using an anchor (`preferred_placement`),
optional alignment and a deterministic collision-free ring search. Fixed leaf
nodes keep their exact centres; edges touching selected nodes or explicitly
selected edges are rerouted per `partial.edge_routing`.
**Key options.** `partial.criteria`, `partial.criteria_color`,
`partial.placement_strategy`, `partial.unit_layout`, `partial.preferred_placement`,
`partial.minimal_node_distance`, `partial.orientation`, `partial.align_nodes`,
`partial.consider_edge_direction`, `partial.edge_routing`; `selected_nodes`,
`selected_edges`, `fixed_nodes`.
**Guarantees / validation.** Fixed leaves exact; units do not overlap fixed or
other units; internal unit offsets preserved; unrelated routes/labels untouched;
deterministic; grouped best-effort containment; `tests/partial.rs`.
**Known limitations.** Greedy unit placement (no global optimisation); group
handling is best effort and ancestor containers can grow; edge-betweenness
clustering is an approximation; `AutoDetect` orientation is heuristic and may
be `None`.
[Algorithm notes](algorithms/partial.md) · [gallery](https://rikkus.github.io/raphit/#partial) · [report](https://rikkus.github.io/raphit/reports/partial.json)

### 22. Components — `components` · family `components`
**Algorithm.** Computes undirected connected components; each becomes a rigid
block (optional internal overlap repair first) and blocks are arranged with one
of eight styles (`no_arrangement`, `multiple_rows`, `single_row`, `single_column`,
`packed_rectangle`, `compact_rectangle`, `packed_circle`, `compact_circle`).
Every node in a component gets the same translation, so internal offsets and
intra-component routes/labels are preserved; `from_sketch`, `aspect_ratio`,
spacing and grid snapping affect the packing.
**Key options.** `components.style`, `components.remove_overlaps`,
`components.from_sketch`, `components.aspect_ratio`,
`components.inter_component_spacing`, `components.grid`/`grid_spacing`,
`components.use_screen_aspect_ratio`; `component_spacing`.
**Guarantees / validation.** Every node is in exactly one component; component
blocks are separated by `inter_component_spacing`; internal offsets exact for
pure translations; deterministic; `tests/organic_misc.rs`.
**Known limitations.** Does not route edges (components keep their old routes and
can therefore retain route/node crossings — 32 in the gallery); `NoArrangement`
with `remove_overlaps=false` is a no-op; circle packing is greedy;
`use_screen_aspect_ratio` falls back to `aspect_ratio`.
[Algorithm notes](algorithms/organic.md) · [gallery](https://rikkus.github.io/raphit/#components) · [report](https://rikkus.github.io/raphit/reports/components.json)

### 23. Random — `random` · family `random`
**Algorithm.** Seeded random placement inside `random.width` × `random.height`
(or an area derived from the current bounds) starting at `random.origin`. With
`allow_overlaps=false`, a jittered grid (or rejection sampling with fixed nodes)
enforces `node_distance`; `selected_only` moves only selected nodes. Routes and
edge-label positions of edges incident to moved nodes are cleared.
**Key options.** `random.width`, `random.height`, `random.origin`,
`random.aspect_ratio`, `random.selected_only`, `random.allow_overlaps`,
`seed`, `node_distance`, `fixed_nodes`, `selected_nodes`.
**Guarantees / validation.** Deterministic for a given seed; no overlaps and a
gap of at least `node_distance` when the area is feasible; movable nodes inside
the area; fixed nodes untouched; `tests/organic_misc.rs`.
**Known limitations.** Intentionally not a good drawing: ignores edges, makes no
attempt to shorten them and does not route; straight edges can cross nodes
(21 route/node crossings in the gallery); ignores orientation; too-small areas
are best effort; stale routes are cleared.
[Algorithm notes](algorithms/organic.md) · [gallery](https://rikkus.github.io/raphit/#random) · [report](https://rikkus.github.io/raphit/reports/random.json)

---

## 24–29. Tables, flowchart, BPMN and SBGN — families `tables`, `domain`

### 24. Hierarchical Swimlanes — `swimlane_hierarchic` · family `tables`
**Algorithm.** Table-constrained hierarchical layout: top-level table rows are
layers and columns are lateral lanes (rows-only/columns-only tables derive
synthetic ranks/layers from the edge structure). Nodes stay in their original
`(row, column)` cell; nodes sharing a cell get ordered sub-slots; group
containers are recomputed bottom-up. Rows/columns and band sizes are preserved;
tables are equalised in height and placed side by side; the shared table grid
engine and orthogonal router place and route.
**Key options.** `swimlane.min_insets`, `swimlane.compact_swimlanes`,
`swimlane.layer_assignment`, `swimlane.routing`, `swimlane.from_sketch`,
`swimlane.consider_node_labels`, `swimlane.allow_overlaps`,
`swimlane.min_node_distance`, `orientation`.
**Guarantees / validation.** Band sizes tile the table interior; every leaf stays
inside its original row/column band; tables enclose members; unrelated nodes do
not overlap; deterministic; `tests/tables_bpmn.rs`.
**Known limitations.** Only top-level tables constrain the layout;
`selected_only` is accepted but not honoured; non-orthogonal `routing` styles are
mapped onto orthogonal routes; group spans are heuristic; table band ids are
used when a table has no band label; band labels are drawn as wrapped headers;
node labels are not fitted.
[Algorithm notes](algorithms/tables_bpmn.md) · [gallery](https://rikkus.github.io/raphit/#swimlane_hierarchic) · [report](https://rikkus.github.io/raphit/reports/swimlane_hierarchic.json)

### 25. Organic Swimlanes — `swimlane_organic` · family `tables`
**Algorithm.** Sizes table cells from packing requirements (a sub-grid per cell),
seeds nodes inside their cells (deterministic jitter or sketch), runs a
Fruchterman–Reingold-like simulation with repulsion inside cells, edge springs and
gravity, clamping centres to the cell content rectangle each step; overlap
repair/packed fallback follows. Tables containing groups fall back to the
table-constrained hierarchical grid engine.
**Key options.** `swimlane.compact_swimlanes`, `swimlane.min_insets`,
`swimlane.min_node_distance`, `swimlane.preferred_edge_length`,
`swimlane.iterations`, `swimlane.allow_overlaps`, `swimlane.from_sketch`,
`swimlane.consider_node_labels`, `swimlane.routing`, `orientation`.
**Guarantees / validation.** Leaves remain in their original row/column bands;
no overlaps by default; table containment; deterministic; `tests/tables_bpmn.rs`.
**Known limitations.** Heuristic force layout; tables with groups use the
grid fallback; `selected_only` is accepted but not honoured; band labels and
label fitting have the same limitations as Hierarchic.
[Algorithm notes](algorithms/tables_bpmn.md) · [gallery](https://rikkus.github.io/raphit/#swimlane_organic) · [report](https://rikkus.github.io/raphit/reports/swimlane_organic.json)

### 26. Tabular — `tabular` · family `tables`
**Algorithm.** Places every top-level item in a grid: `auto_size` (ceil(√n)
columns), `single_row`, `single_column`, `fixed_size` (`row_count` ×
`column_count`), `from_sketch` (rows/columns from overlapping sketch intervals)
or `existing_table` (use top-level table rows/columns and node cell memberships).
Cell sizes honour `cell_inset`, `min_row_height`, `min_column_width`,
alignment and optional label extents; `consider_edges` tries BFS ordering plus
pairwise-swap improvement; all edge routes and edge-label positions are cleared.
**Key options.** `tabular.mode`, `tabular.row_count`, `tabular.column_count`,
`tabular.horizontal_alignment`, `tabular.vertical_alignment`,
`tabular.consider_node_labels`, `tabular.consider_edges`, `tabular.cell_inset`,
`tabular.min_row_height`, `tabular.min_column_width`, `orientation`.
**Guarantees / validation.** Grid cells do not overlap; `existing_table` rejects
duplicate cells and missing table membership; routes are cleared; deterministic;
`tests/tables_bpmn.rs` (all six modes).
**Known limitations.** Routes are reset, so straight edges may cross nodes (12
route/node crossings in the gallery); table inputs are rejected outside
`existing_table`; edge-aware ordering is a local BFS/swap heuristic; labels are
not fitted.
[Algorithm notes](algorithms/tables_bpmn.md) · [gallery](https://rikkus.github.io/raphit/#tabular) · [report](https://rikkus.github.io/raphit/reports/tabular.json)

### 27. Flowchart — `flowchart` · family `domain`
**Algorithm.** The hierarchical engine plus flowchart semantics: a decision is a
node with a flowchart decision style or out-degree ≥ 2; outgoing edges are
classified Yes/No by their labels (configurable) and steered by branch
direction (with the flow / flatwise / left / right), with flatwise branches
sharing the decision layer; degree-one continuations align under their
predecessors and incoming edges can be grouped (shared target port/track).
**Key options.** `flowchart.positive_branch_label`,
`flowchart.negative_branch_label`, `flowchart.positive_branch_direction`,
`flowchart.negative_branch_direction`, `flowchart.in_edge_grouping`,
`flowchart.allow_flatwise_edges`, `flowchart.minimum_node_distance`,
`flowchart.minimum_edge_distance`, `flowchart.minimum_pool_distance`,
`flowchart.lane_insets`; hierarchical options; `orientation`.
**Guarantees / validation.** Positive branches flow down and negative branches
lie flatwise in the sample; orthogonal, border-ended, node-free routes; no
overlaps; deterministic; `tests/hierarchical_family.rs`.
**Known limitations.** No pool/lane table nodes (flat graph only, so
`lane_insets`/`minimum_pool_distance` only affect component spacing); decision
classification is style/label/out-degree based; conflicting flatwise constraints
fall back to the next layer; integrated edge labeling is not space-reserving.
[Algorithm notes](algorithms/hierarchical.md) · [gallery](https://rikkus.github.io/raphit/#flowchart) · [report](https://rikkus.github.io/raphit/reports/flowchart.json)

### 28. BPMN — `bpmn` · family `domain`
**Algorithm.** BPMN-aware hierarchical layout for top-level pool/table nodes:
in canonical coordinates lanes are columns and rows are flow phases; sequence
flows (directed solid, same pool) are ranked within each row, artifacts/data
objects follow their neighbours, and pools are placed side by side. Subprocess
groups are derived containers; sequence flows, message flows and associations
are all routed by the shared orthogonal A* router. Modes: `full_layout`,
`use_drawing_as_sketch`, `route_selected_edges`, `integrate_selected_elements`;
`automatic_orientation` picks left-to-right for multi-row pools.
**Key options.** `bpmn.mode`, `bpmn.automatic_orientation`,
`bpmn.minimum_node_distance`, `bpmn.minimum_edge_distance`,
`bpmn.minimum_pool_distance`, `bpmn.lane_border_inset`; hierarchy options,
`selected_nodes`/`selected_edges`, `orientation`.
**Guarantees / validation.** Pool/lane membership and band invariants preserved;
no overlaps; containers enclose children; orthogonal routes are clean and
border-ended; deterministic; `tests/tables_bpmn.rs`.
**Known limitations.** BPMN roles are inferred from node styles and line types,
not BPMN DI or full semantics; layer assignment is DFS/longest-path heuristic;
`integrate_selected_elements` is best-effort grid search; only orthogonal routes
are produced; the table's own title is drawn in the top margin and can collide
with a first-row node label (see the gallery's "Interstate Pipeline?"); labels
wider than small nodes are ellipsized.
[Algorithm notes](algorithms/tables_bpmn.md) · [gallery](https://rikkus.github.io/raphit/#bpmn) · [report](https://rikkus.github.io/raphit/reports/bpmn.json)

### 29. SBGN — `sbgn` · family `domain`
**Algorithm.** Classifies SBGN glyphs from their styles (process, macromolecule,
simple chemical, complex/compartment, etc.); species↔process primary arcs drive
a hierarchical flow (recursive cluster layout for complexes and compartments,
optionally keeping complex content fixed) while secondary/catalysis arcs do not
influence ranks. Primary edges are routed orthogonally; secondary arcs are
curved. `use_orthogonal_style` switches to a classic-orthogonal arrangement.
**Key options.** `sbgn.use_orthogonal_style`, `sbgn.minimum_node_distance`,
`sbgn.minimum_first_segment_length`, `sbgn.minimum_last_segment_length`,
`sbgn.fix_content_of_complexes`, `orientation`.
**Guarantees / validation.** Process/species alternation in the hierarchical
flow; group containment and no unrelated overlaps; no route-through-node;
primary routes orthogonal, secondary curves only; deterministic;
`tests/hierarchical_family.rs`.
**Known limitations.** Role/arrow detection is heuristic (no SBGN arc-role
metadata); compartment titles are placed by the renderer at the top of the
resized group rather than by the layout; orthogonal style falls back to layered
layout for grouped graphs; glyph shapes use full rectangles as obstacles.
[Algorithm notes](algorithms/hierarchical.md) · [gallery](https://rikkus.github.io/raphit/#sbgn) · [report](https://rikkus.github.io/raphit/reports/sbgn.json)

---

## 30–31. Family Tree and Tree Map — families `domain`, `hierarchy`

### 30. Family Tree — `family_tree` · family `domain`
**Algorithm.** Interprets the graph as a bipartite individual → family →
individual structure (family nodes are identified by `family_color`); assigns
weighted generations, places families inline between partners, below a
single/older parent, or attached beside a younger parent, orders couples/siblings
with crossing heuristics and optional sex sorting, and routes orthogonal branches
from family nodes to children. Components are packed separately; four
orientations use the central transform.
**Key options.** `family_tree.family_color`, `family_tree.male_color`,
`family_tree.female_color`, `family_tree.single_direct_below`,
`family_tree.families_always_below`, `family_tree.node_alignment`,
`family_tree.sort_by_sex`, `family_tree.distance_between_partners`,
`family_tree.distance_between_siblings`,
`family_tree.distance_between_generations`, `family_tree.family_offset`,
`family_tree.segment_before_branch`, `family_tree.segment_after_branch`,
`family_tree.separate_components`, `family_tree.component_style`,
`family_tree.component_aspect_ratio`.
**Guarantees / validation.** Validates the contract (≤2 parents, only
individual↔family edges, acyclic generations); parents above children, couples
adjacent, children grouped below their family; orthogonal, node-free routes; no
overlaps; deterministic; `tests/family_treemap.rs`.
**Known limitations.** Rigid graph contract (groups ignored); families whose
parents are in different generations attach beside the younger parent rather
than physically between both; sketch positions unused; edge labels not positioned;
long node labels can overflow small nodes; >2 marriages only partially supported.
[Algorithm notes](algorithms/family_treemap.md) · [gallery](https://rikkus.github.io/raphit/#family_tree) · [report](https://rikkus.github.io/raphit/reports/family_tree.json)

### 31. Tree Map — `tree_map` · family `hierarchy`
**Algorithm.** Derives a hierarchy from a directed rooted forest when the graph
is a pure tree; otherwise from nested groups. Leaf weights come from
`weight_mode` (current node area, the first numeric node label, or uniform),
internal weights sum children; children are ordered by `order_policy`/`leaf_order`
and tiled with `squarified` or `slice_and_dice` rectangles honouring spacing,
minimum sizes and group insets. Every node (containers and leaves) is resized so
area is proportional to weight; edges are cleared and never routed.
**Key options.** `tree_map.weight_mode`, `tree_map.tiling`,
`tree_map.order_policy`, `tree_map.leaf_order`, `tree_map.aspect_ratio`,
`tree_map.preferred_width`, `tree_map.preferred_height`, `tree_map.spacing`,
`tree_map.minimum_node_width`, `tree_map.minimum_node_height`,
`tree_map.obey_insets`.
**Guarantees / validation.** Nested rectangles are contained and overlap-free;
area proportionality holds up to gutters/min-size expansion; both tilings and all
weight modes tested; edge routes cleared; deterministic;
`tests/family_treemap.rs`.
**Known limitations.** Labels are not fitted — long labels wrap/overflow rather
than causing cells to grow. The layout leaves group labels at the group centre
(so a generic renderer can hide them under children); the gallery renderer
instead draws group titles in a reserved top inset. The demo GraphML
has no node geometry, so `from_current_node_size` is uniform there — the gallery
uses `gallery/fixtures/treemap.json`, whose node areas encode sqrt(file size in
KB); edges are not routed; min-size expansion can break exact proportionality;
edge-derived hierarchies overwrite `Node::parent`.
[Algorithm notes](algorithms/family_treemap.md) · [gallery](https://rikkus.github.io/raphit/#tree_map) · [report](https://rikkus.github.io/raphit/reports/tree_map.json)

---

## 32. Automatic Layout — family `meta`

### 32. Automatic Layout — `one_click` · family `meta`
**Algorithm.** A transparent local dispatcher over the other 31 entries:
styles select BPMN / SBGN / Flowchart; family colours select Family Tree;
top-level tables select Hierarchical Swimlanes; edgeless grouped graphs select Tree
Map; forests select a tree layout; DAGs select Hierarchical (or Radial for wide
single-source sparse DAGs); ring-like or disconnected graphs select Circular /
Compact Disk; the rest fall to Orthogonal Classic or Organic. It runs the chosen
entry, then optionally refines labels and reroutes some non-orthogonal families
with the organic router; the chosen family is exposed as `LayoutReport::effective`.
**Key options.** `one_click.refine_labels`, `one_click.avoid_edge_node_overlaps`,
plus every normal `LayoutOptions` field (forwarded to the chosen entry and the
optional label/routing stages).
**Guarantees / validation.** Deterministic; always delegates to a real
implementation of one of the 31 entries, inheriting its invariants; the chosen
family is reported (`effective`); on the gallery's acyclic hierarchy it chooses
`hierarchical` (identical audit: 29 nodes, 39 edges, clean).
**Known limitations.** This is a local heuristic, not a remote or downloaded
layout service; a particular classification can be debatable; label
refinement and the organic routing stage are best effort; the choice depends on
styles/colours/tables and topology.
[Design notes](FIDELITY.md) · [gallery](https://rikkus.github.io/raphit/#one_click) · [report](https://rikkus.github.io/raphit/reports/one_click.json)

---

## Family docs at a glance

| Doc | Entries |
|---|---|
| [hierarchical.md](algorithms/hierarchical.md) | hierarchical, flowchart, sbgn |
| [organic.md](algorithms/organic.md) | organic, components, random |
| [orthogonal.md](algorithms/orthogonal.md) | orthogonal_classic, orthogonal_uml, orthogonal_compact |
| [circular_disk_sp.md](algorithms/circular_disk_sp.md) | circular, compact_disk, series_parallel |
| [trees_radial.md](algorithms/trees_radial.md) | tree_directed, tree_balloon, radial |
| [routing.md](algorithms/routing.md) | route_polyline, route_channel, route_bus, route_orthogonal, route_organic, route_straight_line, route_edge_bundling, route_curved |
| [label_placement.md](algorithms/label_placement.md) | label_placement |
| [partial.md](algorithms/partial.md) | partial |
| [tables_bpmn.md](algorithms/tables_bpmn.md) | swimlane_hierarchic, swimlane_organic, tabular, bpmn |
| [family_treemap.md](algorithms/family_treemap.md) | family_tree, tree_map |
| [FIDELITY.md](FIDELITY.md) | Automatic Layout (`one_click`) and cross-cutting design notes |
