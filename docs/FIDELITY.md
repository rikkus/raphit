# Design notes, defaults and limits

This document records Raphit's main design choices and the deliberate limits of
its implementations. Each algorithm is implemented independently in this
repository: exact coordinates, tie-breaking and optimality are not expected to
match any other graph-layout product. Per-family detail lives in
[`docs/algorithms/`](algorithms/).

## Independence and deterministic outputs

* All layouts run on Raphit's own graph model and geometry helpers.
* The same input and `LayoutOptions` produce byte-identical JSON. All randomness
  is derived from `LayoutOptions::seed` through `Rng` (SplitMix64); there are no
  wall-clock cutoffs or unordered-map iteration influences.
* `LayoutOptions::default()` is chosen so every layout gives a readable drawing
  with no special options. Defaults are part of Raphit's API and can be
  overridden per field (or with partial JSON) through the CLI.
* A layout may be an approximation of a well-known technique. Guarantees that
  the implementation actually enforces are listed per family and checked by the
  test suites; "optimal" or "exact" is not claimed where a heuristic is used.

## Shared design decisions

### Orientation

Orientation-sensitive layouts are implemented once for top-to-bottom flow. The
dispatcher transforms the graph into canonical coordinates, applies the layout
and transforms the result back. Node sizes, label offsets, routes, table axes
and group insets are transformed consistently (including right-to-left inset
reflection). Table-aware layouts and Partial resolve orientation themselves;
radially symmetric or fixed-axis layouts (Balloon, Radial, Circular, Compact
Disk, Tree Map, Components, Random, routers, Label Placement) ignore
`options.orientation`.

### Groups

`layouts::grouped` recursively lays out deepest groups with the selected
algorithm, recomputes group rectangles from children plus `group_insets`,
treats nested groups as single items at the parent level, and routes
cross-group edges afterwards. This is a general wrapper, not a dedicated
group-aware algorithm; group-heavy graphs preserve containment and non-overlap
by construction. Tree Map, Family Tree, BPMN, SBGN, Swimlane, Tabular and
Partial handle hierarchy or tables specifically.

### Tables and swimlanes

Only top-level table nodes take part in swimlane/tabular placement. Table cell
membership is inferred from geometry when reading GraphML; row and column bands
are flattened to leaf bands. Row/column display labels and BPMN lane names are
read from band-label metadata. Full table editing features — nested tables,
cell spans, header styles and interactive resizing — are outside the model.

### Labels

The graph model stores node-label offsets relative to the node centre and edge
labels as absolute positions with a preferred arc-length ratio. A label is
treated as internal when it is exactly centred on its node or fully contained
in it; other node labels and edge labels are eligible for automatic placement.
There is no label rotation, leader-line or rich-text attribute in the model;
`auto_rotate` is accepted for option compatibility but has no visual effect.
Label Placement is cost-based and greedy with an optional coordinate-descent
pass, so overlap reduction is not a global optimum guarantee.

### Edges and routing

An empty `Edge::route` means an implicit straight centre-to-centre line for
generic consumers. Routers always write full border-to-border routes for the
edges they process. Discrete-grid routers are not continuous optimisers: they
trade exact shortest paths for deterministic performance and obstacle
avoidance. Organic, curved and bundling routers are heuristic by design; they
do not promise node avoidance unless documented. "Route every edge" can fall
back to a best-effort route when a graph is too crowded for a clean search.

### Selection and fixed elements

`selected_nodes`, `selected_edges`, `fixed_nodes` and `node_types` are honoured
as documented per family. Partial keeps unselected nodes exactly fixed; several
other layouts either ignore or only partially honour selection/fixed scopes
(see each algorithm note). Layouts do not mutate node ids, edge endpoints or
payload metadata; Tree Map is the exception that resizes container and leaf
rectangles, and edge routers rewrites routes/labels only.

## Limits by family

* **Hierarchical**: Eades–Lin–Smyth style cycle removal, layered placement,
  dummy-node crossing reduction, isotonic coordinate assignment and orthogonal
  gap/track routing are implemented. Network-simplex-style layer assignment is
  approximated by median/simplex-like improvement; back-loop/side routing,
  bus grouping and label placement are heuristic. `fixed_nodes` is not
  interpreted in this family. Incremental anchoring and from-sketch order are
  supported; interactive animation is not a goal.
* **Organic**: force model with rectangle-aware repulsion, springs, adaptive
  cooling, overlap removal, component packing and node-avoiding polyline
  routing. Connectivity clustering is a single Louvain-style phase; type
  clustering uses a strong centroid pull. Under `allow_overlaps=true` or
  impossible fixed constraints an obstructed edge may fall back to a clipped
  straight route. Organic routing is polyline, not Bézier-smoothed.
* **Orthogonal Classic / Directed / Compact**: constructive layering/packing
  and a shared weighted orthogonal grid router replace a continuous visibility
  and planarisation pipeline. Substructures (chains, cycles, trees) are
  recognised conservatively. Compact packing is a heuristic; dense random
  placements trade crossings for compact area. `route_all_edges=false` still
  routes every edge. Labels are not placed by this family.
* **Circular**: single-cycle, biconnected-component and custom partitions are
  implemented with circle/disk/compact-disk partition styles. Partition
  assignment, angles and radius sizing are heuristic (binomial search for a
  minimum radius is not a proof of global optimality). Interior straight routes
  may cross nodes by design; exterior and curved routes avoid the circle.
* **Tree / Balloon / Radial**: tidy BFS-forest tree layout, recursive
  horizontal-vertical/compact styles, wedge-based balloon and concentric-ring
  radial layout are implemented with root, child placement, ordering, label and
  routing options. Multi-parent nodes are represented by a spanning forest plus
  non-tree routing; exact multi-parent bus blocks are not reconstructed. Balloon
  and radial routes may cross nodes by design.
* **Compact Disk**: size-aware deterministic packing with radial contraction and
  shrink/repair search. It aims at a small enclosing radius but is not a global
  optimum. Edge routing is not part of this layout (routes are clipped straight
  segments); the test suite checks node containment and spacing.
* **Series-Parallel**: tree/TTSP recognition by series/parallel reduction,
  rejection of non-SP inputs (or configured hierarchical fallback), and
  recursive series/parallel placement with feasible alignment intervals. SP
  routing is orthogonally structured; polyline/octilinear styles are chamfered
  approximations. Self-loops and non-two-terminal structures are rejected.
* **Edge routing**: all eight routers use shared graph/port utilities, weighted
  A* on compressed orthogonal grids or force-relaxed paths, and deterministic
  processing. Channel, bus, polyline, organic, straight, bundling and curved
  styles have distinct behaviours; exact per-port candidates, interactive
  anchors, edge thickness and continuous optimality are not modelled. Edge
  labels are placed on routes only when requested. Straight lines and bundled
  edges may cross nodes; that is inherent to those styles.
* **Label Placement**: free/best/centred/slider/side/three-position/AS-IS edge
  models, cost-based candidate scoring, greedy selection and optional local
  search. No rotation, leader lines or per-label models. External/internal node
  labels are inferred from geometry rather than from an explicit model flag.
* **Partial**: selected/unselected criteria, four unit strategies, five unit
  layouts, placement strategies, alignment and per-routing modes are supported.
  Cluster detection is edge-betweenness approximation; group handling is
  best-effort containment. Fixed nodes never move.
* **Components / Random**: eight rigid component packing styles and seeded
  random area placement are implemented. Circle packing is a greedy
  half-diagonal heuristic; Random without `allow_overlaps=false` can overlap
  nodes by design.
* **Swimlane / Tabular / BPMN**: table membership, band geometry, alignment,
  auto/fixed/existing-table/sketch modes and BPMN pool/lane/flow semantics are
  implemented. Group spans inside tables are best-effort for non-adjacent rows;
  `selected_only` is not honoured by the swimlane layouts. Tables do not route
  edges after Tabular placement: routes are reset. Non-orthogonal routing-style
  options for swimlane layouts are rendered as orthogonal polylines.
* **Flowchart / SBGN**: flowchart decision classification uses style metadata or
  out-degree; branch direction semantics and flatwise handling are implemented.
  SBGN process roles rely on style or structural adjacency; arc-role metadata
  from external formats is not preserved. Cross-boundary edges are collapsed at
  the lowest common ancestor for group arrangement.
* **Family Tree**: family nodes are classified by fill color (customizable),
  generations by weighted longest path, partners and children ordered by
  barycentre sweeps. More than two parents, family–family/individual–individual
  edges and cycles are rejected. Parent placements in different generations
  attach beside the younger parent; more than two marriages cannot all be
  adjacent; edge labels are not placed.
* **Tree Map**: hierarchy comes from groups, or from a directed rooted tree;
  weights are area, first numeric label or uniform; squarified and
  slice-and-dice tilings are supported. Labels are not fitted to rectangles,
  and group headers are not reserved beyond the supplied insets. Compact*
  weights are folded into Packed* behaviour. Edge routes are cleared.
* **Automatic Layout (`one_click`)**: a transparent heuristic dispatcher over
  the other 31 layouts. It classifies graph structure/styles and returns the
  chosen family in `LayoutReport::effective`; it is not guaranteed to choose the
  best layout for every graph. Existing labels are refined with Label Placement
  where applicable, and families without their own routing receive a routing
  pass.

## Option coverage

`LayoutOptions` groups options by family; every struct implements `Default` and
accepts partial JSON overrides. The model covers the options that materially
change each algorithm's output. Hundreds of interactive-dialog properties
(animation, timing, port-constraint objects, per-label model objects, view
metadata and some advanced style matrices) are intentionally not represented;
some advanced concepts are simplified. Each algorithm note lists its options and
notes approximations. Values not present in `LayoutOptions` are not silently
accepted in claim of support.

## Validation and limits of verification

Tests are property/invariant driven: structural validity, non-overlap, group
and table containment, route orthogonality/endpoints/node crossings, ordering,
proportionality, determinism, option sensitivity and degenerate graphs. They do
not compare against golden coordinates or prove global optimality. Visual
inspection is a separate aid through the generated gallery. See
[`TESTING.md`](TESTING.md) for the test layers and current snapshot.
