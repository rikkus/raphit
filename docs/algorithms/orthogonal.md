# Orthogonal layouts — Classic, Directed, Compact

This document describes the three orthogonal catalog entries implemented in
`crates/raphit/src/layouts/orthogonal.rs`:

| Catalog entry | Rust id | Public function |
|---|---|---|
| 3. Orthogonal Classic | `orthogonal_classic` | `layout_classic` |
| 4. Orthogonal Directed | `orthogonal_uml` | `layout_uml` |
| 5. Orthogonal Compact | `orthogonal_compact` | `layout_compact` |

All three share one placement-independent **orthogonal router** and the same
border/port/stub conventions.  Orientation is handled centrally by
`apply_layout`: the module always works in canonical **top-to-bottom**
coordinates (flow `+y`) and the dispatcher maps the result back for
`LeftToRight`, `BottomToTop` and `RightToLeft`.

Nothing is random: every loop iterates over node/edge indices or sorted
coordinates.  `options.seed` is accepted; no decision needs it, so different
seeds give identical output.  `maximal_duration` is ignored (iteration caps are
used instead) to keep the output deterministic.

## Shared geometry and routing

### Node placement is layer/row based

Each placement function produces, for every node, a **layer** (or row) index.
This index is used by the router to pick the border side an edge leaves from:

* source layer < target layer → source **bottom**, target **top**;
* source layer > target layer → source **top**, target **bottom** (a back
  edge / feedback edge, routed around the layers);
* same layer → whichever of **left/right** faces the other node.

Because layers/rows are separated by a spacing of at least
`min_first_segment_length + min_last_segment_length + 4` (Classic/Directed) or
`max(min_first + min_last, min_segment)` (Compact), two facing stubs always
meet or leave a gap, never cross each other:

```
port ──first segment──▶ stub          ... orthogonal path ...          stub ──last segment──▶ port
```

Stubs are perpendicular to the border and their length is
`min_first_segment_length` / `min_last_segment_length`.  In the default
configuration (15/15) the Compact packer uses a 30 px row/column gap so the
minimum lengths are met exactly; a user-specified larger minimum increases the
gaps (Classic/Directed) or is clamped only where the requested packing leaves
less room (Compact).  `min_segment_length` is a cost/spacing hint, not a hard
constraint for intermediate segments: in a dense drawing a short jog can be
unavoidable, and the router prefers longer segments where a choice exists.

### Ports

Ports on a node side are ordered by the coordinate of the other endpoint (so
outgoing edges fan out without crossing each other near the node) and then by
edge index.  `uniform_port_assignment` (default **on**) spreads them evenly over
the usable part of the side; with the option **off** a single port is placed at
the projection of the other endpoint and multiple ports are kept close to their
target coordinates with a minimum separation.  Every edge gets its own port
(parallel edges therefore start at different places); port coordinates are
always clamped inside the side, never at a corner.  For a single uniform port
the node centre is used, which makes aligned nodes connect straight.

`uniform_box_size` is used by the Classic *Node Boxes* styles as a base box
dimension.

### Orthogonal grid router

The router builds a sparse **coordinate-compressed orthogonal grid**:

* all node boundary coordinates;
* the midpoint of every gap between consecutive boundaries (guaranteed free
  lanes between columns / layers);
* three outer lanes on each side of the drawing (escape routes for back edges,
  congestion and tight packings);
* every port and stub coordinate (so border endpoints are exact grid vertices).

Node interiors are **hard obstacles**.  To leave a safety margin against
floating-point and audit tolerances the blocked region is the node rectangle
inflated by 0.75 px, while the validator's interior test shrinks by 0.5 px.
Source and target node interiors are blocked too; only the port→stub segment
(touching the border) is outside the search.  Consequently a route can never
pass through an unrelated node and never re-enters its own endpoints.  A small
epsilon band around each node is a soft *halo* whose traversal cost is scaled
by `node_overlap_cost`.

Search is A* on states `(x index, y index, direction)` over the grid, with
transitions between adjacent x/y coordinates.  Costs:

| Cost | Option | Effect |
|---|---|---|
| segment length | (fixed small weight) | prefers short routes |
| bend | `bend_cost` | turns, including turning out of the source stub or into the target stub |
| edge crossing | `edge_crossing_cost` | each arrival at a vertex already used by a perpendicular route |
| overlap/congestion | derived from `edge_crossing_cost` | re-using an already routed grid edge is expensive, which separates parallel edges and bundles |
| node halo | `node_overlap_cost` | soft penalty per pixel inside the halo around nodes |
| centre / space | `space_driven_ratio` | extra cost per pixel proportional to distance from the bounding centre of the edge; 0 spreads paths over free space, 1 hugs the direct centre |
| initial/final direction | `bend_cost` | the search starts in the outward stub direction and must arrive in the inward target direction |

A* is **weighted**: the heuristic is the Manhattan distance times the length
weight, multiplied by a heuristic factor that grows with graph size (3 for
small graphs up to 12 at 90+ nodes, linear in between).  The fast pattern
route is always evaluated too, and the cheaper of the two routes *under the
same cost model* is kept.  This keeps a 60-node random sample well under a
second in a debug build and a 120-node one within a few seconds, while still
producing bend/crossing-aware routes.  The returned route is therefore a
high-quality shortest-ish path, not guaranteed globally optimal.  A local
search window (bounding box of the two nodes ± about 1.5× the layer gap) keeps
typical searches small; it falls back to the full grid if the local window
yields no path.  Expansion caps (160 000 states in high-quality mode) and a
final cost-free A* safety net guarantee that a route is always produced.  A*
state buffers (distance, parent, generation stamp) are allocated once per
layout and reused for every edge; a generation counter avoids clearing them.

With `path_finding_high_quality = false` the router first evaluates a small
pattern set (straight, two L-shapes, Z-shapes through several intermediate
lanes, and detours via the four outer lanes) against the same cost model and
uses the cheapest valid candidate; it falls back to A* only when no pattern is
obstacle-free.  This is the "high performance" pattern router.

Edges are routed in order of centre distance (shorter edges first), so long
edges have to work around the local routes.  A routed edge is recorded in the
usage maps (occupied transitions and vertices) and influences all later
edges.  Self-loops are routed before everything else: a small rectangle outside
the node, on a free side, with the first/last segment at least the minimum
length; multiple self-loops on one node rotate sides and increase the loop
depth.

### Guarantees

For every finite graph (empty, singleton, disconnected, isolated nodes, self
loops, parallel edges, cycles, arbitrary positive node sizes):

* nodes do not overlap (unrelated nodes keep at least 1 px gap; default
  spacing is much larger);
* every edge has an explicit route with at least two points;
* every segment is axis-aligned;
* the first point lies on the source border and the last on the target border;
* no segment passes through the interior of a node other than (possibly at the
  boundary) its endpoints;
* `raphit::validation::audit_orthogonal` reports no issues and
  `boundary_endpoint_issues` is empty;
* identical input + options give byte-identical output.

### Routing style option

`options.orthogonal.routing` is accepted for compatibility.  All three
orthogonal entries always produce orthogonal routes; `route_all_edges` is
always honoured in the sense that every edge is routed, because a fresh
orthogonal layout cannot leave stale/straight routes behind.

## Classic (`layout_classic`)

Classic is the general-purpose orthogonal layouter.  It is **undirected** in
the sense that edges do not determine the layering; directed edges are routed
like any other edge.  (Orthogonal Directed is the direction-driven variant.)

### Pipeline

1. **Style sizing** (`layout style`):
   * `Normal` — keep node sizes.
   * `UniformNodes` — every non-group node is resized to a common
     `(max width, max height)` (at least `uniform_box_size`).
   * `BoxNodes` — every node becomes a box: width/height grow with the number of
     distinct neighbours (`uniform_box_size + k·degree`), capped at 320.
   * `Mixed` — all nodes get the same box size derived from the maximum degree.
   * `FixedBoxNodes`, `FixedMixed` — sizes are unchanged.
2. **Placement**:
   * `Normal` and `UniformNodes` use the connectedness-aware layered placement
     below.
   * Box-like styles (`BoxNodes`, `Mixed` and their size-fixed variants) use a
     box arrangement: first-fit decreasing-height shelf packing (width chosen
     for a ~1.4 aspect ratio) for the `BoxNodes` styles, or a uniform cell grid
     for the `Mixed` styles.  This constructive box arrangement gives visibly
     different drawings from `Normal`.
3. **Routing** (shared grid router).

### Connectedness-aware layered placement

The graph is split into weakly connected components (ignoring self loops).
Each component is laid out independently and components are packed as blocks
into rows (blocks sorted by height, row width chosen for a ~1.6 aspect).

For a component, before layered placement, when `use_substructures` is on and
`from_sketch` is off:

* a **simple cycle** of at least `min_cycle_size` nodes
  (`cycle_style != None`) is placed on the perimeter of a rectangle
  (`CircularNodesAtCorners`: nodes occupy the grid corners; `CircularBendsAtCorners`:
  the four corner cells are left empty so bends sit at the corners).  The
  rectangle shape (columns × rows) is chosen to be near a 1.4 aspect ratio;
  column/row spacing uses the maximum node size in each column/row plus the
  layer gap, so nodes never overlap.  Cycle edges are then routed along the
  ring sides.
* a **simple path** of at least `min_chain_size` nodes (`chain_style != None`)
  becomes a straight vertical chain, ordered from one endpoint to the other.
* a **tree** of at least `min_tree_size` nodes (`tree_style != None`) uses
  layered tree placement (BFS from the highest-degree root).  `tree_style ==
  Layered` uses the normal spacing; `Compact` uses 0.8× spacing (still at
  least the minimum segment sums) for a tighter tree.
* anything else (and every component when substructures are off or from-sketch
  is on) uses the general layered placement.

Inside a layered component:

1. **Ranks** — BFS distance from the highest-degree node (ties: smallest
   index).  This is the "visibility / layer assignment" constructive step:
   adjacent layers are separated by `v_gap`, columns inside a layer by `h_gap`.
   Edges inside a layer or back to an earlier layer are allowed and routed
   orthogonally.
2. **Within-layer order** — initial order by index (or by sketch x), then four
   barycenter sweeps (down/up) over the adjacency to reduce crossings.
3. **X coordinates** — least-squares placement under order constraints:
   each layer's ordered nodes are placed at centres closest to their targets
   while respecting `node_width/2 + h_gap + node_width/2` separation and the
   fixed order.  This is solved exactly per layer by
   pool-adjacent-violators (PAVA) with offset constraints, iterated 10 times
   with targets = average neighbour x.  Additional target overrides:
   * **chain straightening** — maximal degree-two node chains (internal nodes
     between branch/leaf endpoints, length ≥ `min_chain_size`, when
     `use_substructures` and `chain_style != None`) all target the chain mean
     x, so embedded chains become straight columns;
   * **degree-one alignment** (`align_degree_one_nodes`) — a degree-one node
     targets its neighbour's x; sibling leaves of the same neighbour get
     symmetric targets around the neighbour, so they line up evenly.  With
     the option off, degree-one nodes are blended toward their initial
     sequential position instead and are not specially centred;
   * isolated nodes and nodes without neighbours keep their sequential
     position.
4. **Y coordinates** — layer bands top to bottom; every node is vertically
   centred in its layer; band height is the tallest node in the layer.
5. If `grid` is on, centres are snapped to multiples of `grid_spacing`
   (layer y centres and per-layer x sequentially while preserving the order
   and minimum spacing).  Block packing offsets and the final margin
   translation are rounded to grid multiples too, so the guarantee holds for
   disconnected graphs and every orientation.  With grid on, routes that leave
   from centre ports lie on grid lines; arbitrary node widths mean this cannot
   be guaranteed for every port — it holds only where the terminal nodes permit
   suitable port assignments.

`from_sketch` replaces the BFS rank assignment by splitting nodes sorted by
their input y (and x) into as many layers as BFS would produce, keeps the
sketch x order inside each layer and uses the sketch x as PAVA target (no
barycenter sweeps), so the orthogonalized drawing stays close to the sketch.
Substructure special cases are skipped in sketch mode.

## Orthogonal Directed (`layout_uml`)

Orthogonal Directed (id `orthogonal_uml`) is the directed, layered orthogonal
layout, aimed at UML class-diagram-style drawings.  It shares the port, stub
and grid router with Classic but its placement is **direction driven**.

1. **Directed rank assignment.**  For each component, "active directed" edges
   are those with `Edge::directed == true` when `directed_only` is on
   (default); when `directed_only` is off, *every* non-loop edge is treated as
   directed.  If there is at least one active directed edge, ranks are computed
   as:
   * **cycle removal** — Eades–Lin–Smyth greedy feedback-arc-set ordering
     (repeatedly take sources, sinks, else the node with maximum
     out-degree − in-degree; deterministic tie-breaking by index);
   * **longest-path layering** over the forward edges (each forward edge
     `u→v` gets `rank[v] ≥ rank[u] + 1`);
   * backward edges ("feedback edges") are ignored for ranking and routed
     around the layers by the grid router (they leave from the top side and
     enter through the bottom side); they do not break the flow of DAG edges.
   Components without any active directed edge fall back to the undirected BFS
   layering (same as Classic); fully undirected graphs therefore still get a
   sensible layered drawing.  Isolated nodes land in layer 0.
2. **Within-layer order** — barycenter sweeps over the undirected adjacency
   (or sketch x order with `from_sketch`).
3. **X coordinates** — the same PAVA/neighbour-average assignment as Classic
   with chain straightening and degree-one alignment.  Directed path
   components are ordered from the source endpoint (so flow is downward).
4. **Y coordinates** — layer bands as in Classic, so for every DAG edge the
   target is strictly below the source.  Only same-layer edges are horizontal.
5. **Substructures** — when `use_substructures` is on: simple cycle components
   become rectangular rings (useful for inheritance cycles / undirected
   cycles), simple path components become straight columns ordered with the
   directed flow where possible, and undirected tree components use tree
   layering.
6. **Automatic edge grouping** — `automatic_edge_grouping` makes directed edges
   that share a source or target node use a common centre port and a slightly
   longer common stub, so the first/last segment is shared bus-style.  For
   ordinary (non-grouped) edges every edge has its own port.

`directed_only = true` (default) and a pure DAG guarantee
`flow_violations(graph, TopToBottom, tol).is_empty()`; the same holds for all
dispatcher orientations (the physical flow direction follows the requested
orientation).  Cycles are handled by removing feedback edges; a feedback edge
may of course point against the main flow.

## Compact (`layout_compact`)

Compact is a packing-first orthogonal layout.  Its placement is intentionally
independent of the layer structure:

1. Nodes are ordered by a BFS over components from a highest-degree root
   (so connected nodes end up adjacent in the packing); with `from_sketch`
   the input y/x order is used instead.
2. **Packing** (`compact_placement`):
   * `Rows` — sequential rows filled up to a target width
     `sqrt(total_area · aspect_ratio)`; rows keep the BFS order.
   * `PackedCompactRectangle` — first-fit decreasing-height shelf packing:
     nodes are sorted by height/width descending and placed into the first
     shelf with room; nine candidate widths around the aspect target are tried
     and the one minimizing `area · (1 + 0.25·|ln(actual/target aspect)|)` is
     chosen.  Short nodes fill gaps in earlier shelves, which makes the
     bounding rectangle noticeably more compact than plain rows.
   The gap between nodes is
   `max(min_first_segment_length + min_last_segment_length, min_segment_length, 16)`,
   so with defaults it is 30 px.
3. **Aspect ratio** — `options.orthogonal.aspect_ratio` (width/height,
   clamped to 0.25..4.0) drives the row target widths.  `use_view_aspect_ratio`
   is accepted but there is no view in the library, so `aspect_ratio` is used.
4. **Grid** — `options.for_kind(OrthogonalCompact)` sets `grid = true`; every
   row y centre and node x centre is snapped upward to a multiple of
   `grid_spacing` while preserving non-overlap and the gap.  `grid = false`
   turns the snapping off.
5. **Routing** — all edges are routed by the shared cost-based grid router
   with the compact-specific costs: `bend_cost`, `node_overlap_cost`,
   `edge_crossing_cost`, `space_driven_ratio`, minimum segment/first/last
   lengths and the `path_finding_high_quality` choice between A* and the
   pattern router.  Port sides come from the row index (same row → left/right,
   different rows → top/bottom), which matches the row packing geometry and
   guarantees that facing stubs do not cross.
6. **Compactness** — because packing ignores the layered structure and uses
   the minimum gap that still respects the stub lengths, the bounding area is
   typically much smaller than Classic on branching/disconnected graphs (e.g.
   a star of 80 nodes is roughly 3× smaller in area).  On a pure path Classic
   may be comparable because a layered path is already a straight thin column.
   The exact area depends on node sizes and the aspect ratio target.

Substructure options (`use_substructures`, tree/chain/cycle styles), sketch mode
and the Classic box styles do not influence Compact's packing: compact packing
is deliberately a different placement strategy.  `from_sketch` only controls
the node order used by the packer.

## Known limitations / deliberate deviations

* **Constructive, not optimal.**  Exact coordinates and a network-simplex /
  quality-time trade-off are not reproduced.  The constructive layered engine,
  isotonic x-assignment, ring/chain substructures and grid router are Raphit's
  own implementation of the semantics described above.
* **Substructure detection** is deliberately conservative: whole simple
  components are handled as cycle rings, paths as straight chains and trees by
  layered tree placement; embedded chains are straightened via degree-two
  chain detection.  More general "mixed" substructures (a cycle attached to a
  tree, overlapping chains) are not specially re-arranged, and the
  `Wrapped*`/`Compact`/`Circular*` styles are mapped to the straight/ring
  variants respectively.  `min_tree_size`, `min_chain_size`, `min_cycle_size`
  gate detection.
* **Node Boxes / Mixed** are approximated by shelf packing / uniform cell
  grids (plus the documented resizing); the `Mixed` non-orthogonal last
  segment for equal-sized nodes is not used because every route must remain
  orthogonal.
* **A* is weighted** (heuristic factor 3–12 growing with graph size, pattern
  route kept when cheaper, capped per edge); routes are valid and
  bend/crossing-aware but not proven globally optimal.  In very dense random
  graphs the generic layout has many crossings (the router mitigates them
  heuristically; layered crossing minimisation is barycenter-only).
* **Minimum segment length** is a soft preference for intermediate segments;
  first and last segment lengths are enforced by the spacing/stub geometry
  unless the user requests a minimum larger than the packing gap allows
  (Compact) or a stub would hit a neighbouring node.
* **`route_all_edges = false`** cannot leave edges unrouted in a fresh layout;
  all edges are always routed.  `routing` style is always orthogonal.
* **Groups** are handled by the shared `grouped.rs` wrapper; the flat core
  treats group nodes as ordinary rectangles.  Group containment and nested
  layout are the wrapper's responsibility (it may still be a placeholder when
  this module is reviewed).
* **Labels** are not placed; node labels move with their nodes automatically.
  Edge label positions (when explicitly set by the input) are translated with
  the graph but not otherwise considered.
* **`use_view_aspect_ratio`** falls back to `aspect_ratio` (no viewer exists in
  the library).
* **Determinism and seed**: output does not depend on `options.seed`.
* **Edge deletion/indices**: node/edge indices, ids, labels and attributes are
  preserved; only centres, sizes (Classic styles) and routes are written.

## Tests

`crates/raphit/tests/orthogonal.rs` (18 tests, under a second in a debug
build) covers:

* structural validity and a clean `audit_orthogonal` (orthogonality, border
  endpoints, no route-node crossings, explicit routes for every edge) for all
  three entries on paths, trees, DAGs, cycles, grids, seeded random graphs,
  self-loops, parallel edges, disconnected and multi-width/height graphs;
* `flow_violations` empty for Orthogonal Directed on DAGs, including all four
  orientations;
* all orientation variants through `apply_layout` for all three entries;
* classic styles (sizing/placement), grid snapping, degree-one alignment,
  from-sketch, substructure styles, uniform ports and minimum segment options;
* compact placement strategies, aspect-ratio response, compactness versus
  Classic, grid snapping, high-quality vs pattern routing and cost options;
* determinism (byte-identical JSON rerun) and degenerate inputs;
* distinct routes for parallel edges and self-loop geometry;
* a modest performance guard: a 60-node random graph finishes quickly for all
  three entries (generous wall-clock bound to avoid flakiness).

Run them with:

```sh
export PATH="$PWD/.tools/cargo/bin:$PATH"
export CARGO_HOME="$PWD/.tools/cargo" RUSTUP_HOME="$PWD/.tools/rustup"
cargo test -p raphit --test orthogonal
```
