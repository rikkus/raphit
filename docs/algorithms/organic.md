# Organic, Components, and Random layouts

This document describes three node layouts implemented in
`crates/raphit/src/layouts/organic.rs`, `components.rs`, and `random.rs`:

| Catalog entry | Rust id | module |
|---|---|---|
| 2. Organic | `organic` | `organic::layout` |
| 22. Components | `components` | `components::layout` |
| 23. Random | `random` | `random::layout` |

All three use the shared data model from `crates/raphit/src/graph.rs`
(node centres, rectangle extents, relative node labels, absolute edge-label
positions) and the deterministic `Rng` from `src/rng.rs`.  They are dispatched
through `apply_layout` in `src/lib.rs`, which handles orientation for Organic
and the generic recursive group wrapper for all three.  Components is *not* a
custom-hierarchy layout, so when the graph contains groups the generic wrapper
calls its core once per level on virtual items; the core itself always sees a
flat graph.

---

## 1. Organic

### 1.1 Pipeline

1. **Scope.**  Determine the movable nodes: all nodes minus
   `LayoutOptions::fixed_nodes`; with `OrganicOptions::selected_only`, only
   `selected_nodes` **plus their immediate neighbours** are movable and every
   other node is pinned.  An empty selection is a no-op.  When at least one
   node is pinned the layout runs as one global simulation (component packing
   is disabled because it would move pinned nodes).
2. **Topology analysis.**  Detect simple cycles, maximal chains (degree-2
   nodes), stars (roots with degree-1 leaves), and pure cycle / path / star /
   tree components.  Type keys are derived through
   `LayoutOptions::node_types` (`DefinedByColor` uses `Node::color`,
   `DefinedByLabel` the first node label).  A Louvain-style modularity pass
   finds dense communities on the undirected topology.
3. **Initialisation.**
   * `from_sketch = true`: current centres are kept.  If all movable nodes of a
     component are coincident the sketch has no direction, so the deterministic
     initialisation below is used instead (rotation/reflection normalisation).
   * Otherwise: pure cycles start on a circle sized for the preferred edge
     length, pure paths on a straight line, pure stars with evenly spread
     leaves, tree components with a radial tree layout (root = highest degree),
     and general components on a golden-angle **phyllotaxis** spiral seeded by
     `Rng::for_domain(seed, DOMAIN_INIT)`.
4. **Force simulation** (Fruchterman–Reingold / spring-electrical hybrid):
   * *Repulsion*: every pair of nodes, with the actual node rectangles accounted
     for via their support function along the connecting direction.  The
     effective distance is the border distance plus a node-size halo, so
     repulsion acts on borders rather than centres and larger nodes push
     farther.  Force magnitude `k₀² / d_eff`.
   * *Attraction*: every edge (parallel edges counted separately) is an
     FR spring `gain · d² / target`, where `target = preferred edge length +
     support(u) + support(v)` — i.e. the preferred length is measured border to
     border.
   * *Gravity*: a weak force towards the centroid (`OrganicOptions::gravity`).
     `0` disables it; larger values keep the drawing tighter.
   * *Natural clustering* (`natural_clustering`, `clustering_strength`): nodes
     sharing a type key are pulled towards their type centroid; nodes sharing a
     modularity community receive a weaker pull.  Trivial groups (all nodes, or
     singletons) are ignored.  A type/community spring only acts when at least
     two nodes of the same group are present in the laid-out unit.
   * *Substructure regularisation*: degree-2 chain nodes are pulled onto the
     line through their neighbours; cycle nodes are pulled towards a common
     ring; star leaves are spread evenly over a ring around their root whose
     radius respects node sizes.  Strength is derived from
     `natural_clustering` / `clustering_strength` (`0` when clustering is off).
   * *Flow bias*: directed edges get a weak downward nudge along canonical
     `+y` (skipped for sketches).  After the simulation (and only when nothing
     is pinned and no sketch is used) the whole component is rigidly rotated so
     that the mean direction of its directed edges points down.  The dispatcher's central orientation
     transform then maps "down" to the requested physical direction.  Graphs
     whose directed edges have no common direction (e.g. directed cycles, or
     symmetric stars) keep their orientation.
   * *Cooling*: displacements are capped by a temperature that decays
     geometrically from `0.32·k₀` to `0.0015·k₀`; it cools faster once the
     layout almost stops moving and the loop stops early when movement is
     negligible (`adaptive cooling`).
   * `compactness` scales the target edge length from `1.35×` (airy) down to
     `0.65×` (compact) at the same `preferred_edge_length`.  `quality` scales
     the default iteration count (and therefore the cooling schedule);
     explicitly setting `iterations` (to anything other than the default 350
     or 0) overrides that scaling.  `iterations = 0` means "use the default".
   * `allow_overlaps = false` does **not** only rely on repulsion: after the
     simulation an iterative minimum-translation separation pass uses the real
     node rectangles and enforces a gap of `LayoutOptions::node_distance`
     (default 30).  Both nodes move by half of the overlap, which preserves the
     relative layout as much as possible; fixed nodes never move.  A
     deterministic right-sweep fallback guarantees separation even in very
     dense cases (apart from pre-existing overlaps between two fixed nodes,
     which cannot be resolved without moving them).  With `allow_overlaps =
     true` this pass is skipped and slight overlaps are permitted.
5. **Disconnected components.**  With `separate_components = true`, no pinned
   nodes and no sketch, every connected component (isolated nodes included) is
   laid out in its own local frame and its bounding box is treated as a rigid
   block.  Blocks are sorted by area (ties by height/index) and shelf-packed
   with a target width chosen for an approximate 3:2 aspect using
   `LayoutOptions::component_spacing` as the gap.  The final node-overlap pass
   also runs across component boundaries, so a component spacing smaller than
   `node_distance` cannot create node overlaps.
6. **Edge routing.**  Every edge gets an explicit polyline route.
   * Endpoints are clipped to the source and target node borders; self-loops
     get a four-point loop on the node border (right side by default; other
     sides/depths are chosen when an obstacle is in the way).
   * `avoid_node_edge_overlaps = false`: the clipped straight segment is used.
   * `avoid_node_edge_overlaps = true`: a straight route is used when it does
     not cross any unrelated node (shrunk by the 0.5 px validation margin).
     Otherwise a grid A* search is run in a local region around the straight
     segment (falling back to the whole scene) with all node rectangles inflated
     by an 8 px clearance; diagonal moves may not cut corners and cells are
     blocked conservatively (a cell is blocked when it overlaps an inflated
     rectangle).  The path is shortened with a line-of-sight pass and then
     validated; if no detour can be found (possible only when nodes overlap so
     much that no path exists) the clipped straight route is used as a
     best-effort fallback.  This guarantees no route-through-node crossings for
     routable (in particular overlap-free) drawings.
   * `use_existing_bends = true`: the previous route's interior points are
     expressed in the old source→target frame and mapped onto the new clipped
     baseline; the resulting bent route is used when it is valid (and does not
     cross a node when avoidance is on).
   * Edge-label absolute positions are cleared because routes change; labels
     fall back to their preferred ratio on the new route.  Node labels are
     relative and move with their nodes untouched.
7. **Finalisation.**  Node centres are written back; the edge routes are stored
   as full polylines whose first/last points lie on the endpoint borders.

### 1.2 Options honoured

| option | effect |
|---|---|
| `organic.iterations` | force iterations (0 = default); explicit non-default values override quality scaling |
| `organic.preferred_edge_length` | border-to-border spring target |
| `organic.allow_overlaps` | skip the overlap-removal pass when true |
| `organic.avoid_node_edge_overlaps` | straight clipped routes vs. obstacle-avoiding grid-A* routes |
| `organic.compactness` | scales target edge length / area (1.35× .. 0.65×) |
| `organic.natural_clustering` | enables type/community attraction and substructure regularisation |
| `organic.clustering_strength` | strength of type/community attraction and substructure regularisation |
| `organic.quality` | scales the default iteration count (and cooling) |
| `organic.from_sketch` | use current positions; coincident sketches fall back to deterministic init; disables component packing and flow rotation |
| `organic.selected_only` | selected nodes + neighbours movable, everything else pinned |
| `organic.separate_components` | per-component local layout + shelf packing |
| `organic.gravity` | centering force; 0 disables it |
| `organic.use_existing_bends` | reuse previous bend offsets where valid |
| `options.node_distance` | minimum node gap for overlap removal |
| `options.component_spacing` | shelf gap between separately laid-out components |
| `options.fixed_nodes` | nodes pinned in every stage |
| `options.node_types` | colour/label based node types for natural clustering |
| `options.selected_nodes` | selection for `selected_only` |
| `options.seed` | deterministic initialisation / RNG domain |
| `options.orientation` | handled centrally: canonical layout is +y then rotated by the dispatcher |

### 1.3 Guarantees and limitations

* Deterministic for fixed graph + options: all randomness comes from
  `Rng::for_domain(seed, DOMAIN_INIT)`; no hash-map iteration order is used for
  layout decisions; there are no time-based cut-offs.
* `allow_overlaps = false`: no unrelated node overlaps at the end (all
  endpoints of the final pass are separated with `node_distance` gap, except
  fixed–fixed pairs which were already overlapping).  `allow_overlaps = true`
  may leave overlaps.
* `avoid_node_edge_overlaps = true`: no route segment enters an unrelated node
  rectangle (validated with the standard 0.5 px margin) whenever node
  rectangles leave a corridor.  With `allow_overlaps = true` (or pre-existing
  overlaps among fixed nodes) geometry can make routing impossible; the
  straight route is then used as a documented fallback.
* Fixed nodes and unselected nodes in `selected_only` mode keep their exact
  centres.  Component packing is not applied when pinned nodes exist.
* Pure cycles/paths/stars and trees get recognisable substructure geometry;
  other substructures (parallel bundles, nested cycles, arbitrary stars inside
  larger graphs) only get the regularisation forces, not a dedicated layout.
* The Louvain step is a single local-moving phase (no aggregation levels), so
  it is a lightweight community heuristic, not an exact modularity optimum.
* Component packing uses a heuristic shelf packer (not an exact rectangle
  packer).  `preferred_edge_length` is a target, not a hard constraint: dense
  graphs stretch edges as in any FR layout; the spring gain (1.35) and
  compactness scale keep drawings reasonably compact.
* A sketch's *exact* coordinates are not preserved (forces still act); it is
  used as initialisation (and an all-coincident sketch triggers deterministic
  initialisation).  A sketch is never rotated by the orientation flow alignment.
* Flow alignment is a rigid rotation of the final layout using the mean
  directed-edge direction; it is skipped when edges have no clear common
  direction or when nodes are pinned.  It cannot make every edge point
  downward in a cyclic graph.
* The output origin is not normalised; coordinates may be negative and can
  depend on the input positions only through `from_sketch` (otherwise the
  original centroid is used for placement).
* Routing is polyline (no Bézier smoothing).  Parallel edges between the same
  endpoints may share a route.  Edge-label positions are intentionally cleared.

### 1.4 Complexity

With `n` nodes and `m` edges, per iteration the force loop is `O(n² + m)`.
Default iterations are 427 (quality 0.7 × 350 default); overlap removal is
`O(n²)` per pass with a bounded number of passes and a linear-sweep fallback.
Obstacle routing runs only for obstructed edges, on a local grid (≤ ~12k cells
target, capped at 400×400).  Debug-build timings on this machine: a 64-node /
123-edge graph ≈ 0.12 s, a 123-node / 250-edge graph ≈ 0.5 s including routing.

---

## 2. Components

### 2.1 Pipeline

1. Compute the undirected connected components with
   `Graph::connected_components` (isolated nodes count as components; the order
   is by smallest node index).
2. With `remove_overlaps = true`, clear node-level overlaps *inside* a
   component first (minimum-translation separation with a 0.5 px gap; a no-op
   for non-overlapping input, so relative offsets are then preserved exactly).
   This is an optional safety net; it never moves nodes between components.
3. Each component becomes a rigid `PackBlock` with its current bounding box and
   its original centroid.  The packer returns a target top-left per block; every
   node in the component is translated by the same delta.  Internal offsets are
   therefore exact (within floating-point) for all pure translations.
4. Style-specific arrangement:

   | style | geometry |
   |---|---|
   | `NoArrangement` | with `remove_overlaps = false` nothing moves (routes and labels untouched); with `true` overlapping component boxes are separated minimally with `inter_component_spacing` |
   | `MultipleRows` | shelf rows; target width chosen from deterministic candidates to approximate `aspect_ratio` |
   | `SingleRow` | one row, top-aligned, left-to-right |
   | `SingleColumn` | one column, left-aligned, top-to-bottom |
   | `PackedRectangle` | shelf packing (area-descending order) with aspect-optimised width |
   | `CompactRectangle` | skyline bottom-left packing with aspect-optimised width; the tighter of skyline and the `PackedRectangle` result is kept, so it is never larger in area |
   | `PackedCircle` | greedy tangent placement of bounding circles (radius = half diagonal) on rings around the first block |
   | `CompactCircle` | same circle packer, additionally trying radius/area/height/width-sorted orders and keeping the tightest bounding box; never larger than `PackedCircle` |

   Every style except `NoArrangement` places all component bounding boxes at
   least `inter_component_spacing` apart by construction.  Circle packs use
   centre distances `r_a + r_b + spacing`, which implies the same gap for the
   axis-aligned bounding boxes.  Rectangle/shelf packers use footprints of
   `size + spacing`.
5. `from_sketch` makes the order follow the current component centres: rows and
   rectangles sort by (y, x), single row by x, single column by y, circles by
   polar angle around the original centroid (ties by radius then index).
6. `aspect_ratio` is used for the shelf/skyline width selection (and the
   single-dimension default for the target width).  `use_screen_aspect_ratio`
   has no screen to consult in a library, so `aspect_ratio` is used either way
   (documented behaviour).
7. `grid = true` with `grid_spacing = g > 0`:
   * shelf rows, single row/column and skyline packing quantise footprints and
     row increments up to multiples of `g`, so top-left corners land on the
     grid and gaps stay ≥ spacing without a repair step;
   * circle packing snaps top-left corners to the nearest grid multiple and
     then runs a deterministic right-sweep repair (only moving blocks right by
     grid steps) to restore the spacing;
   * `NoArrangement` + `remove_overlaps` snaps and repairs after separation
     (for a single component there is nothing to snap; `NoArrangement` with
     `remove_overlaps = false` ignores the grid entirely because it is a
     no-op).
8. Edge geometry: an edge whose endpoints received the same translation delta
   (every edge inside a component after a pure rigid translation, including
   self-loops) has its explicit route and edge label positions translated by
   that delta.  Edges whose endpoints moved differently — this can happen after
   an internal node-overlap repair, which moves individual nodes — have their
   route cleared and label positions reset to `None`, so exporters fall back to
   straight centre-to-centre lines.  Components does not otherwise route edges.
   If nothing moved, routes/labels are untouched.

### 2.2 Options honoured

`components.style` (all eight `ComponentStyle` variants), `remove_overlaps`,
`from_sketch`, `use_screen_aspect_ratio` (ignored in favour of
`aspect_ratio`), `aspect_ratio`, `inter_component_spacing` (falling back to
top-level `component_spacing` when it is left at its default 40),
`grid`, `grid_spacing`.  `options.seed` is not needed (the arrangement is fully
deterministic without randomness).

### 2.3 Guarantees and limitations

* Every node belongs to exactly one component and is only translated by its
  component's delta; internal offsets are preserved exactly whenever no
  internal node overlap had to be repaired.
* With `remove_overlaps = true` (or any explicit arrangement style), the final
  component bounding boxes are disjoint and at least the configured spacing
  apart; when the graph contains no internal node overlaps this also means no
  unrelated node overlaps (structural validation clean).  `NoArrangement` with
  `remove_overlaps = false` intentionally leaves overlaps untouched.
* `SingleRow`/`SingleColumn` really put all components in one row/column;
  `MultipleRows` may yield one row if the aspect target favours it (e.g. a
  single component).
* A single component is never moved by the arrangement styles (there is nothing
  to arrange); `remove_overlaps` can still repair internal node overlaps.
* `grid` on circle styles may distort the circular arrangement (the repair
  sweep only moves right); all top-left coordinates remain grid multiples and
  all gaps are respected.
* The rectangle packer is a shelf/skyline heuristic, not an optimal rectangle
  packer.  Circle packing is the greedy tangent heuristic described above, so
  bounding-box area is naturally larger than rectangle packing; the `Compact`
  variants are never worse than their `Packed` counterparts.
* `from_sketch` influences *ordering* (and angular order for circles), not the
  exact coordinates; the arrangement itself is recomputed.
* Orientation is not handled here (Components does not honour
  `options.orientation`); it only rearranges components.
* No randomness is used, so `seed` has no effect.  Runtime is `O(n²)` for the
  overlap checks plus small packer loops.

---

## 3. Random

### 3.1 Pipeline

1. **Scope.**  Movable nodes are all nodes minus `options.fixed_nodes`; with
   `random.selected_only = true` only `options.selected_nodes` (intersected
   with non-fixed nodes) move.  No selection or only fixed nodes → no-op.
2. **Drawing area.**  `random.width` / `random.height` are used when given
   (non-finite or non-positive values are ignored).  If only one dimension is
   given the other follows from `aspect_ratio`; if neither is given the area is
   derived from the current content bounds (`existing area × 1.21`) and from the
   sum of movable node areas (`× 2.4` when overlaps are allowed, `× 4.5`
   otherwise), scaled to `aspect_ratio` and grown so that at least one
   jittered-grid layout fits.  `origin` is the top-left of the area; when it is
   absent the area is centred on the current content bounds centre.
3. **Placement.**
   * `allow_overlaps = true`: sample every movable centre uniformly in the
     per-node feasible range `[area.left + w/2, area.right - w/2] × [top + h/2,
     bottom - h/2]` (falling back to the area centre when a node is larger than
     the area), so each node rectangle stays inside the area whenever it fits.
   * `allow_overlaps = false`: `node_distance` is used as the desired gap.
     * With no fixed nodes, a **jittered grid** is tried: the (cols, rows) pair
       whose cells fit the largest node and leave the most slack is selected,
       nodes are shuffled into cells and each centre is sampled inside the slack
       of its cell.  This guarantees both in-area rectangles and a gap of at
       least `node_distance` between any two nodes.  If the gap does not fit,
       the grid is retried with gap 0; if no grid fits, deterministic rejection
       sampling is used.
     * With fixed nodes, rejection sampling treats them as obstacles.  It
       samples random positions inside the feasible range and accepts the first
       one honouring the gap; it retries with gap 0 and finally places the node
       randomly (best effort) if the area is infeasible.
     * Fixed nodes are never moved (even if they lie outside the area).
4. **Post-processing.**  For every edge incident to a moved node the route is
   cleared and the edge-label absolute positions are reset to `None` (edges
   between untouched nodes keep their route and labels in `selected_only`
   mode).  Node labels are relative and unchanged.  Node sizes and topology are
   untouched.

### 3.2 Options honoured

`random.width`, `random.height`, `random.origin`, `random.aspect_ratio`,
`random.selected_only`, `random.allow_overlaps`; top-level `seed`,
`selected_nodes`, `fixed_nodes`, `node_distance`.

### 3.3 Guarantees and limitations

* Deterministic for a given seed (SplitMix64, `Rng::for_domain(seed,
  DOMAIN_RANDOM)` in a fixed node order); different seeds produce different
  placements (the first sampled coordinate differs unless an area dimension is
  degenerate).
* `allow_overlaps = true`: all centres are within the area and node rectangles
  are inside when they fit; overlaps are expected and allowed.
* `allow_overlaps = false`: no node overlaps and, for the grid/rejection paths,
  a gap of at least `node_distance` is kept; all movable nodes stay inside the
  area.  If the user-supplied area is too small to fit all nodes, placement is
  best effort (nodes are clamped inside the area, overlaps may remain) —
  "when feasible".
* Explicit `width`/`height` are never enlarged.  A node larger than the area is
  centred inside it and will stick out.
* `selected_only` with an empty selection is a no-op; unselected nodes and
  explicit fixed nodes keep their exact centres and their edges are untouched.
* Random is intentionally not a good layout: it makes no attempt to shorten
  edges or distribute nodes evenly.  It ignores orientation and does not route
  edges (stale routes are cleared; exporters draw straight lines).
* Edge-label positions that were previously set are lost; labels fall back to
  their preferred ratio.  Node labels are unchanged.

---

## 4. Test coverage

`crates/raphit/tests/organic_misc.rs` exercises all three layouts through
`apply_layout` and the public `validation` helpers:

* Organic: structural validity and no unrelated overlaps, deterministic
  reruns, shorter connected edges, disconnected-component packing, from-sketch
  preservation and coincident-sketch fallback, exact fixed nodes, selected-only
  scope, node-type clustering, obstacle-avoiding routes (with a controlled
  crossing case), `allow_overlaps` toggle, quality/iterations, self-loops and
  parallel edges, empty/singleton/disconnected inputs, orientation rotation
  (transposition of an LTR result), substructure shape checks (cycle ring,
  straight chain, star ring) and 64/123-node runtime checks.
* Components: all eight styles with 4–6 components, component bounding-box
  disjointness and spacing, exact internal offsets, row/column/rectangle/circle
  geometry, compactness (compact variants not larger than packed), aspect
  ratio, from-sketch ordering, grid snapping and gaps, NoArrangement
  preservation/separation, internal-overlap repair, empty and singleton inputs,
  and determinism.
* Random: in-area centres/rectangles for explicit areas, default-origin
  centring, derived areas, same-seed determinism and seed sensitivity,
  overlap-free jittered-grid placement with spacing, the `allow_overlaps`
  toggle, `selected_only` (untouched nodes/edges), fixed nodes, width/height/
  origin combinations, route/label clearing, and empty/singleton inputs.
