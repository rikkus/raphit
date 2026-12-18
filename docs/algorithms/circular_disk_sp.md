# Circular, Compact Disk and Series-Parallel layouts

This document describes the design, guarantees and deliberate limitations of
the three catalog entries implemented in:

* 6. **Circular** (`circular`) — `crates/raphit/src/layouts/circular.rs`
* 10. **Compact Disk** (`compact_disk`) — `crates/raphit/src/layouts/compact_disk.rs`
* 11. **Series-Parallel** (`series_parallel`) — `crates/raphit/src/layouts/series_parallel.rs`

Integration tests live in `crates/raphit/tests/circular_disk_sp.rs`; the
modules also contain unit tests for their internal algorithms (BCC
decomposition, crossing count, SP recognition/reconstruction, packing gaps,
…).  All three entries are dispatched through `raphit::apply_layout` and
accept the corresponding option structs from `options.rs`
(`CircularOptions`, `CompactDiskOptions`, `SeriesParallelOptions`).

`Circular` and `CompactDisk` do not use the central orientation transform (a
circular/disk drawing is rotationally symmetric); `SeriesParallel` receives
canonical top-to-bottom coordinates and only implements `+y` flow — the
dispatcher rotates the result for the other three orientations.

---

## 1. Circular

### 1.1 Pipeline

1. **Partitioning** (`CircularPartition`).
2. **Local partition layout** (`CircularPartitionStyle`): node ordering, radius
   computation and per-partition node coordinates.
3. **Partition tree**: a radial BFS spanning tree over the partition adjacency
   graph, collision-aware placement of the partition bounding circles and
   shelf packing of separate partition components.
4. **Edge routing**: explicit full polylines for every edge, using the three
   edge style settings, the routing policy and the exterior-arc parameters.
5. Optional **edge bundling**.
6. Translation to the drawing origin (`options.margin`).

### 1.2 Partitioning

| Policy | Behaviour |
|---|---|
| `SingleCycle` | All nodes form one partition. |
| `BccCompact` | Vertex-biconnected blocks (Tarjan, edge-stack DFS on the undirected view). Articulation vertices (belonging to > 1 block) are assigned exclusively to their **largest** block (ties: lowest block index); isolated nodes and nodes without non-loop edges get singleton partitions. Blocks that become empty after articulation assignment are dropped. |
| `BccIsolated` | Same blocks, but every articulation vertex becomes its own singleton partition; each block keeps only its non-articulation nodes (empty blocks are dropped). |
| `CustomGroups` | Partitions are the custom groups: node `parent` if any node has a parent; otherwise `table` membership if any node belongs to a table; otherwise node **types** (`options.node_types`: colour / first label); with none of these available the graph falls back to `SingleCycle`. |

Notes:

* Self-loops are ignored for biconnectivity.  Parallel edges are full members of
  a block (two parallel edges form a two-node block); the edge-stack DFS skips
  only the tree edge id, so a parallel edge back to the parent is handled as a
  back edge.
* Node indices keep the original graph indices; no nodes are added or removed.
* Through `apply_layout`, the generic grouped wrapper flattens groups before a
  flat layout core runs; in that path `CustomGroups` can use node types/tables.
  Calling `circular::layout` directly with parent hierarchies also honours
  `parent` grouping.
* Partition membership covers every node exactly once; the per-partition order
  is deterministic (sorted node indices).

### 1.3 Node ordering around a partition

`order_subset` produces the cyclic (or perimeter) order of a set of partition
members:

* **`from_sketch = true`**: nodes are sorted by the angle of their current
  centre around the partition centroid (ties by local index).  The ring/circle
  start angle is the sketch angle of the first node, so the orientation of the
  sketch is kept.  Node-type grouping is not applied in this mode (sketch order
  wins).
* **otherwise**: an explicit crossing-minimisation heuristic:
  * Build the undirected partition-internal adjacency; candidate orders are
    (a) BFS orders seeded at up to three highest-degree nodes with
    degree-sorted neighbour lists, (b) degree-descending order, (c) index
    order, (d) an "external neighbour signature" order (nodes adjacent to the
    same neighbouring partitions become consecutive; useful for boundary
    nodes).
  * Each candidate is scored by the number of crossing chords (edges sharing
    an endpoint are ignored).  The best candidate is refined with up to eight
    circular barycenter sweeps: each node moves to the circular mean of its
    neighbours' angular positions when that reduces the crossing count.
  * **Node types** (`options.node_types`, colour or label) are then applied as
    a stable grouping: the order is stable-sorted by type id, so equal-type
    nodes are contiguous on the circle (within a type the crossing-minimising
    order is kept).

For `Disk` partitions only the boundary nodes participate in the perimeter
order; interior nodes are packed separately.

### 1.4 Partition styles

Let `rho_i = hypot(w_i, h_i) / 2` be the circumscribed radius of a node and
`gap` the effective minimum node distance:
`gap = circular.min_node_distance >= 0 ? circular.min_node_distance :
options.node_distance`, set to 0 when `allow_overlaps` is on.

#### Circle

All partition nodes lie on the circumference of one circle with centre distance
`r` from the partition centre.  For a fixed order, the angular requirement of a
consecutive pair is
`2 * asin(min(1, (rho_i + rho_j + gap) / (2r)))`.
The minimal radius `r_min(gap)` is found by binary searching the smallest `r`
for which the sum of the required angles is at most `2π` (with `r >= rho_i`).
`auto_radius` uses `r_min(gap)`; a fixed radius uses
`r = max(fixed_radius, r_min(0))`, so a too-small fixed radius is enlarged
rather than producing overlaps.  The angular slack `2π - Σ required` is
distributed uniformly between consecutive nodes.  Using circumscribed radii
guarantees that consecutive node rectangles are at least `gap` apart (hence
no overlaps); non-consecutive pairs are also separated in practice and are
covered by the tests' overlap audit.

#### Disk

* Boundary nodes are the partition members that have at least one edge to a
  node in another partition.  They are placed on a perimeter circle exactly as
  in `Circle` (same `min_ring_radius`/`ring_positions` machinery).
* Interior nodes are packed first with the compact-disk packer
  (`compact_disk::pack_rects`, spiral seed, `from_sketch` ring seed).  The
  resulting interior pack is centred on the partition centre and has bounding
  radius `R_int`.
* The perimeter radius is enlarged until the interior fits:
  `r_b >= R_int + gap + max_boundary_support`, where `support` is the radial
  half-extent `|cos θ|·w/2 + |sin θ|·h/2` of a boundary rectangle at its
  perimeter angle.  The loop recomputes angles/support until stable.  Thus the
  boundary rectangle's nearest point to the centre is at least `R_int + gap`
  away from the interior pack — no interior node can overlap a boundary node.
* `perimeter_order` (for neighbour routing) is the boundary order; `CircleRadius`
  metadata stores `r_b`.
* If there are no boundary nodes, `Disk` behaves like `OrganicDisk`.  If all
  nodes are boundary nodes it behaves like `Circle`.
* With `from_sketch`, boundary and interior order are both taken from the
  sketch angles.

#### OrganicDisk and CompactDisk

All partition nodes are packed inside a disk using the shared packer from
`compact_disk.rs`:

* `OrganicDisk`: placement order is the connectivity/barycenter order
  (`from_sketch`: sketch angle order).  It uses the *organic* packer mode:
  golden-angle spiral seed, radial contraction and shrink-and-repair
  compaction (no disk-row candidate), which gives a force-directed/organic
  look.  With `from_sketch` the ring seed is used.
* `CompactDisk`: placement order is decreasing circumscribed size (or sketch
  angle with `from_sketch`).  It uses the full compact packer: spiral seed,
  disk-row candidate, radial contraction and compaction; the spiral start
  angle is offset by 1.7 rad from the organic run so the two styles remain
  distinguishable even for equal-sized nodes.  Node types are clustered by the
  packer when enabled.
* `Disk` interiors (and the no-boundary / all-boundary fallbacks) use the
  organic mode; `from_sketch` switches them to the ring seed.
* The partition bounding circle is the disk around the bounding-box centre with
  radius equal to the maximum corner distance of the packed nodes.

The partition's bounding radius `R` is always the maximum distance from the
partition centre to any of its node corners.  Partition circles are separated
by their bounding radii plus the tree gap, so **nodes of different partitions
never overlap**.

### 1.5 Partition tree (radial arrangement)

Partition adjacency is derived from all graph edges whose endpoints lie in
different partitions (undirected, deduplicated).

1. Connected components of the partition graph are processed separately.
2. For each component a root is chosen: highest partition degree, then largest
   partition (node count), then lowest partition id.
3. A BFS spanning tree is built.  Subtree weights are node counts.
   * Children are ordered by sketch angle around the parent when
     `from_sketch`, otherwise by decreasing subtree weight (ties by partition
     index).
   * The root's children get the whole circle (`2π`), starting at the sketch
     angle of the first child (from sketch) or at `-π/2` (top).
   * A non-root node's children are distributed in the wedge
     `min(preferred_child_wedge_degrees, 2·max_deviation_angle)` around the
     direction from its parent (the root always gets the full circle).
4. **Collision-aware placement**: each child is tried at its target angle and
   increasing deviations (3° steps, within the wedge first and then the full
   circle as a fallback), at radius `d0`, `d0 + inc`, … where
   * `d0 = R_parent + R_child + tree_gap`, or with
     `place_children_common_radius`:
     `d0 = R_parent + max_child_radius + tree_gap` for all children of a parent;
   * `tree_gap = max(partition_spacing, min_tree_edge_length) · compactness_factor`
     (clamped compactness 0.05..5; ×0.2 when `allow_overlaps`).
   The first position at which the new bounding circle is at least
   `R_child + R_other + tree_gap` away from all previously placed partitions
   is accepted.  A deterministic fallback places the child radially outward far
   enough to clear every placed disc.  This keeps the radial structure while
   guaranteeing that partition bounding circles do not overlap (hence no
   inter-partition node overlaps) even for large/tiny partitions.
5. Separate partition components are packed by shelf packing (sorted by height
   then width) with a gap derived from `component_spacing`/`partition_spacing`.
6. Node centres are `partition_centre + local_position`.  The whole drawing is
   translated so its bounding box starts at `options.margin`.

### 1.6 Edge routing

Every edge gets an explicit full polyline.  Endpoints are always on the border
of the endpoint nodes (`clip_endpoint_to_rect`), including self-loops,
parallel edges and curved/arc routes.  Parallel edges between the same node
pair get perpendicular offsets (`edge_to_edge_distance`, at least 2 px) for
straight styles; self-loops are drawn as small rectangular loops outside the
node (stacked outward for multiple loops).

An edge is classified as:

* **self-loop** — source == target;
* **inter-partition** — endpoints in different partitions → uses
  `edge_style_inter` (Straight = clipped straight, Curved = quadratic Bézier
  with a perpendicular control offset; several bend candidates are tried and
  the first one that does not hit a third node is used);
* **circle-neighbour** — both endpoints are consecutive in the partition's
  `perimeter_order` → uses `edge_style_circle`:
  * `Straight`: clipped chord;
  * `Curved`: quadratic Bézier bowed towards the partition centre;
  * `CurvedOnCircle`: an arc at `partition_radius + 2 + 0.02·curve_length`
    between the two nodes' radial angles, joined to the node borders by short
    radial segments (a route bowing outside the rim);
* otherwise **intra-partition** — exterior or interior according to the
  routing policy.

Routing policy (`edge_routing`):

| Policy | Behaviour |
|---|---|
| `Interior` | Non-neighbour intra-partition edges use `edge_style_interior` inside the partition. |
| `Exterior` | Every non-neighbour intra-partition edge is drawn as an exterior arc; circle-neighbour edges keep the circle style. |
| `Automatic` | An edge becomes exterior when (a) both endpoints are on the perimeter and the straight chord passes within `0.45·circle_radius` of the partition centre, or (b) the clipped straight route would pass through an unrelated node.  Otherwise interior. |
| `SelectedExterior` | Edges in `options.selected_edges` are exterior; the remaining non-neighbour edges are interior (straight/curved as above). |

**Exterior arcs** are the visible "bow outside the partition circle" feature:

* The arc radius is `partition_radius + lane_offset`, where `partition_radius`
  is the maximum corner distance from the partition centre.  This is outside
  every node of the partition.
* `lane_offset = base + lane · step`, with
  `base = circle_distance` (clamped to the clearance to the nearest other
  partition's bounding circle), and `step = min(edge_to_edge_distance,
  (allowed - base) / (lanes - 1))`.  Edges of a partition are sorted by
  angular span (shortest innermost) and then edge index, so arcs form
  non-crossing lanes where possible and stay clear of the neighbouring
  partitions' bounding circles.
* Each endpoint fan gets an angular offset:
  `(rank - (k-1)/2) · preferred_angle_degrees` (rank among the node's
  exterior edges sorted by other-endpoint angle).  With 0° all exterior edges
  start radially and overlap; a larger angle fans them out.
* `curve_length` is the distance of the quadratic Bézier control point used to
  join the border endpoint to the arc start/end, and `smoothness ∈ [0,1]`
  controls the number of sample points on the arc and on the connectors (more
  smoothness → more bend points).
* The arc runs the short way around the partition between the (fanned)
  endpoint angles; route points grow outwards from the source border, follow
  the arc, and curve back to the target border.

Interior `Curved` routes pull their Bézier control point 55% towards the
partition centre and fall back to a straight chord when the curve would hit
another node.  Circle-neighbour `Curved`/`CurvedOnCircle` routes likewise fall
back to the straight chord on collision.

**Bundling** (`enable_edge_bundling`, `bundling_strength ∈ [0,1]`): edges are
grouped by partition pair (inter-partition edges) or by partition (intra edges
of one partition).  For each group with ≥ 2 edges the mean of all midpoints is
computed and every route is resampled into 10 arc-length samples whose points
are pulled towards the mean with a triangular weight (maximum at the midpoint,
zero at the endpoints) and factor `0.75 · strength`.  Endpoints are unchanged.
This makes the middle parts of the group share a common trunk.  Bundling is a
lightweight midpoint-pull approximation rather than force-directed FDEB, and is
deliberately opt-in.

All "does this route hit another node" checks used by the automatic
classification, curved-route fallbacks and exterior-arc candidate selection
shrink the obstacle rectangles by 0.25–0.3 (the shared `route_node_crossings`
audit uses 0.5), i.e. the router is slightly *more* conservative than the
audit.  On the bundled sample graphs this yields zero route/node crossings.

Edge labels (if any) are placed at `preferred_ratio` along the final route;
node labels are relative to node centres and move automatically.

### 1.7 `selected_only`

With `circular.selected_only = true` and a non-empty proper subset in
`options.selected_nodes`, only the selected nodes (plus edges whose two
endpoints are selected) are laid out: a temporary flat graph containing the
selection is laid out with the same circular algorithm and copied back;
edges with both endpoints unselected are left untouched.  To guarantee no
overlap with fixed nodes, the selection's bounding box is translated below the
fixed nodes' bounding box (gap `max(component_spacing, node_distance, 20)`).
Edges touching a moved selected node are re-routed as clipped straight lines.
This is a scoped subgraph layout, not an interactive partial-layout
optimisation: the selection is not kept near its old position, and
cross-boundary edges are simple straight segments.

### 1.8 Circular options

| Option | Effect |
|---|---|
| `partition` | Partitioning policy (see 1.2). |
| `partition_style` | Circle / Disk / OrganicDisk / CompactDisk (see 1.4). |
| `auto_radius`, `fixed_radius` | Automatic minimal radius or a fixed radius (enlarged if needed to avoid overlaps). With a fixed radius the angular gaps use `gap = 0` (the minimum node distance is ignored in that case). |
| `min_node_distance` | Border-to-border gap on the rim and inside packed partitions; negative sentinel → `options.node_distance`. |
| `edge_style_interior`, `edge_style_inter`, `edge_style_circle` | Styles for the three edge classes (`CurvedOnCircle` only meaningful for circle neighbours; it is treated as Curved for the other classes). |
| `edge_routing` | Interior / Automatic / Exterior / SelectedExterior. |
| `edge_to_edge_distance` | Parallel-edge offset and exterior arc lane spacing. |
| `circle_distance` | Clearance between the partition bounding circle and exterior arcs. |
| `preferred_angle_degrees` | Fan-out angle between exterior edges at the same node. |
| `curve_length` | Bézier connector length for exterior arcs; small factor for the on-circle arc radius. |
| `smoothness` | 0..1; more samples/bends on curved and exterior routes. |
| `enable_edge_bundling`, `bundling_strength` | Midpoint bundling (see 1.6). |
| `from_sketch` | Sketch angle order, sketch start angle, sketch child ordering. |
| `selected_only` | Act on `options.selected_nodes` only (see 1.7). |
| `partition_spacing`, `min_tree_edge_length`, `compactness_factor` | Determine the tree gap `max(partition_spacing, min_tree_edge_length) · compactness_factor`. |
| `preferred_child_wedge_degrees`, `max_deviation_angle` | Angular wedge for children of a non-root partition. |
| `allow_overlaps` | Relaxes partition and node gaps (tree gap ×0.2, node gap 0); the implementation still resolves collisions, so rectangles do not actually overlap. |
| `place_children_common_radius` | All children of a parent at the same centre distance (`R_parent + max child radius + gap`) vs individual `R_parent + R_child + gap`. |

### 1.9 Circular guarantees and limitations

**Guarantees**

* All node geometry finite, positive sizes preserved; node order/ids preserved.
* No overlapping node rectangles for default (`allow_overlaps = false`)
  settings and for the tested fixed-radius cases (fixed radii are enlarged
  when too small).  Partition bounding circles are separated by `tree_gap`
  (or `tree_gap·0.2` with `allow_overlaps`), so partitions never overlap.
* `Circle` style: every partition node centre is exactly at distance `r` from
  the partition centre; `Disk`: boundary nodes on the rim, interior strictly
  inside; `OrganicDisk`/`CompactDisk`: all corners within the partition
  bounding radius.
* Every edge gets a full explicit polyline whose first/last points lie on the
  source/target node borders (checked for all routing policies/styles in the
  tests).  Exterior arcs bow outside the partition bounding circle by
  `circle_distance` and lane offsets; smoothness changes the number of points.
* Deterministic: index-order decisions, `Rng::for_domain(seed, tag)` only for
  the initial base angle on non-sketch runs.  Same graph + options ⇒
  byte-identical JSON.
* Degenerates: empty graph, one node, isolated nodes, trees, disconnected
  graphs, self-loops, parallel edges and multiple biconnected blocks are
  handled.

**Limitations**

* The partition-level radial tree is a BFS spanning tree with greedy
  collision-aware placement; it does not implement star-substructure handling
  or a global compactness search.  ("separate node types for substructure
  detection" is not exposed in the options struct.)
* `from_sketch` preserves cyclic order, start orientation and child order; it
  does not attempt to keep exact coordinates or to preserve the root
  partition's full internal layout.
* Interior straight routes may pass through other nodes in explicitly
  `Interior` mode (the style says "simple straight lines"); `Automatic`
  promotes such edges to exterior arcs, and curved styles fall back to chords
  when they hit nodes.  Inter-partition straight routes can cross intermediate
  partitions/nodes in dense drawings; curved inter-partition routes try
  several bends but are not a general obstacle router.
* Edge bundling is a midpoint-pull approximation, not force-directed bundling.
* Node label placement (ray-like, horizontal, …) is not implemented — labels
  keep their node-relative offsets.  Edge labels are moved to the
  preferred ratio along the new route.
* `selected_only` places the selection in a separate region; it does not try
  to keep the selection close to its old position.
* Biconnected blocks are vertex-biconnected blocks (standard "BCC": nodes that
  share two edge-disjoint paths).  Articulation vertices are assigned to the
  largest block (ties: lowest index).

---

## 2. Compact Disk

### 2.1 Objective

Pack arbitrary-sized axis-aligned node rectangles into a smallest possible
disk: every node corner should be within the disk radius `R` of the disk
centre, and the disk radius should be small while respecting the minimum
node distance.  Edges play no role — there is no edge-routing stage.  After
packing we install clipped straight routes and self-loop polylines so no
stale route survives.

### 2.2 Algorithm

The packer works on **inflated rectangles** `(w + gap, h + gap)`:
two inflated rectangles must not overlap.  For axis-aligned rectangles this is
equivalent to requiring at least `gap` border-to-border distance along the x
or y axis (sufficient for the rounded Euclidean border distance as well), so
the minimum node distance is strictly guaranteed.  `gap = min_node_distance`
(or 0 with `allow_overlaps`).

1. **Seeds.**
   * *Golden-angle spiral*: nodes are visited in placement order (default:
     decreasing circumscribed radius, so large nodes go first; `from_sketch`:
     angular order).  Node 0 is at the origin.  Each following node tries
     positions on expanding rings (`r = ring · radial_step`, angle samples
     with a golden-angle offset) and takes the first position where its
     inflated rectangle is disjoint from all previously placed ones.  A
     guaranteed far-right fallback exists if the candidate budget is
     exhausted.  This produces a round, size-aware packing.
   * *Disk rows*: fill horizontal rows from top to bottom; a row's capacity is
     the chord length `2·sqrt(R² - y_center²)` at the row's vertical centre,
     the row is centred horizontally, and rows use the maximum node height
     plus `gap`.  Binary search finds the smallest feasible `R`.  Rows are
     short near the top/bottom and long in the middle, so the outline is a
     disk rather than a rectangle with filled corners.
   * `from_sketch` uses a **ring seed** instead: nodes are placed at equal
     angular steps around the origin in the sketch's angular order, and the
     ring radius is binary-searched until all inflated rectangles are
     disjoint.  No contraction is applied in this mode, so the angular order
     and rotation of the sketch are preserved exactly.

   `CompactDisk` (and the standalone compact disk layout) use both seed
   families and keep the candidate with the smaller enclosing radius.
   `OrganicDisk` / `Disk` interiors use only the spiral seed.  In typed
   packing each type cluster is packed with the same mode, then the cluster
   bounding discs are packed with the same seed family and the gap.
   Because the disk-row candidate is independent of the start angle, the
   `seed` option only rotates the spiral candidate; different seeds may
   therefore produce identical compact packings (the tests assert determinism
   for a fixed seed only).
2. **Radial contraction** (spiral/disk-row seeds): each node is moved along
   its own radial line towards the origin as far as all inflated-rectangle
   constraints allow.  The maximal collision-free step is found analytically
   by ray/slab intersection with every other inflated rectangle; the
   invariant "inflated rectangles disjoint" is preserved by every move.
   Outer nodes move first in each pass; passes repeat until no node moves or
   `max_iterations` is reached.
3. **Shrink-and-repair compaction**: starting from the best contracted seed,
   every iteration uniformly scales all centres towards the bounding-box
   centre by a small factor and then resolves the resulting overlaps by
   pushing pairs apart along their minimum-overlap axis (deterministic pair
   order, several repair passes).  Accepted steps are overlap-free and reduce
   the enclosing radius; a rejected step retries with half the scale factor.
   This rounds off remaining corners and tightens the disk.  Up to
   `max_iterations` (capped at 400) iterations are performed.
   The candidate with the smallest enclosing radius (spiral, disk rows,
   compacted) wins.
4. **Node types** (`options.node_types`): nodes are grouped by type
   (preserving the order in which the groups occur in the placement order).
   Each group is packed separately (same seed/contraction) into a cluster
   bounding disc; the cluster discs are packed with the same machinery (using
   their radii and the gap), and the local node positions are translated to the
   cluster centre.  Equal-type nodes therefore end up close together; the gap
   guarantee is preserved because cluster discs are separated by `gap`.
5. **Centring / radius / padding**: the packed rectangles are centred on
   their bounding-box centre.  The bounding-box centre is used as the disk
   centre and `R` is the maximum corner distance from it (so
   `validation::inside_disk(g, bbox_center, R, 0)` holds).  The drawing is
   then shifted so the bounding-box centre is at
   `(margin + padding + R, margin + padding + R)`: the implied disk boundary
   is at `margin` from the origin, and `padding` is the clearance between the
   outermost node border and that boundary.  Hence changing `padding` shifts
   the drawing without changing its relative shape.
6. **Edges**: no routing optimisation.  Clipped straight border-to-border
   routes (self-loops get a small rectangular loop) and edge-label positions
   at `preferred_ratio` are installed as a post-pass.  Edge labels follow the
   new route; node labels are relative offsets and follow their node.

### 2.3 Options

| Option | Effect |
|---|---|
| `from_sketch` | Angular ring seed in sketch order (ring radius binary search; no contraction). |
| `min_node_distance` | Guaranteed border-to-border gap via inflated rectangles (set to 0 by `allow_overlaps`). |
| `allow_overlaps` | Relaxes the gap to 0.  The construction still avoids actual overlaps in practice and always returns overlap-free output for the tested cases; it just packs more tightly. |
| `max_iterations` | Cap on contraction passes / shrink-and-repair iterations.  More iterations never make the disk larger (tested); 0 skips contraction and compaction. |
| `padding` | Extra clearance between the outermost node border and the implied disk boundary; shifts the drawing. |
| `options.node_types` | Cluster nodes of the same colour/label together. |
| `options.margin` | Outer drawing margin (translation only). |
| `options.seed` | Rotates the non-sketch spiral candidate (the only place randomness enters).  Fixed seed ⇒ identical output; since the disk-row candidate is seed-independent, another seed may yield the same packing. |

### 2.4 Guarantees and limitations

**Guarantees**

* All nodes inside the disk around the bounding-box centre with radius equal
  to the maximum corner distance; finite, positive geometry.
* No unrelated node overlaps.  With `allow_overlaps = false` the pairwise
  border-to-border distance is at least `min_node_distance` (verified for
  huge/tiny/variable sizes in tests).
* Deterministic for a fixed option set; seed only rotates non-sketch seeds.
* `from_sketch` preserves the cyclic angular order of the sketch.
* Node types are visibly clustered (same-type mean distance < cross-type mean
  distance in tests).
* Radius improves on a naive `ceil(sqrt(n))`-column grid for the 20-node
  80×40 benchmark used in the tests, and the 20-node packing leaves the
  bounding-box corners empty (it is not a filled rectangle).
* Degenerates: empty, single node, one type, collinear sketch, huge/tiny
  sizes.

**Limitations**

* The objective is the radius of the disk centred at the bounding-box centre,
  not the true minimum enclosing circle of the rectangles.  The bounding-box
  centre is a deterministic, cheap proxy for the disk centre.
* The rectangle model uses inflated axis-aligned boxes; diagonal gaps are
  therefore slightly conservative compared with the exact rounded
  border-to-border distance.
* No node label modes (horizontal / ray-like / generic labeling) are
  implemented; node labels just follow the node.  `consider_node_labels` is
  not part of `CompactDiskOptions`.
* Edge routing is only the clipped straight post-pass described above (the
  layout itself does no edge routing); edges do not influence the packing
  at all (verified in a test).
* 86-node and larger graphs work, but the spiral candidate search is O(n²) per
  node in the worst case (candidate budget capped); row seeds and the
  contraction/repair phases are O(n²) per pass.  The default 400 iterations
  are fast for typical compact-disk sample sizes; very large graphs should
  lower `max_iterations` if needed.
* For `from_sketch` the ring seed is not compacted (to preserve angular order
  exactly), so it can be less dense than a sketch-agnostic run.  With node
  types + `from_sketch`, groups are ring-seeded and cluster-packed.

---

## 3. Series-Parallel

### 3.1 Recognition and decomposition

A **two-terminal series-parallel (TTSP)** graph is built from edges by series
and parallel composition.  For each weak component we require:

* no self-loops (rejected anywhere in the graph);
* exactly one vertex with in-degree 0 (source) and one with out-degree 0
  (sink); all edges are treated as directed from `source` to `target`
  (`Edge::directed` is not required — undirected/mixed edges are laid out as
  if directed);
* the component is acyclic (Kahn topological sort visits all nodes);
* the directed multigraph is reducible to a single `source → sink` arc by:
  * **parallel reduction**: all alive arcs with the same `(u, v)` are replaced
    by one arc carrying a `Parallel { branches }` node (multi-edges are simply
    leaf branches);
  * **series reduction**: a non-terminal vertex `v` with exactly one alive
    incoming arc `u → v` and one alive outgoing arc `v → w` is replaced by an
    arc `u → w` carrying a `Series { left, right, mid: v }` node.

  Reductions are applied in deterministic passes (parallel first, then the
  lowest-index series vertex) with an iteration guard.  A single remaining
  `source → sink` arc is the SP expression tree; otherwise the component is
  not series-parallel.

The SP arena (`SpExpr`) stores, for each tree node, its source and sink node,
its kind, the minimum original edge index (stable tie-break) and the sorted
set of all original nodes in the subexpression.  Leaves are original edges.

Rejections return `LayoutError::NotSeriesParallel` with a reason mentioning
the component, the number of sources/sinks, a directed cycle, a self-loop or
"stuck after series/parallel reduction".  The recogniser is unit-tested on
chains, diamonds, nested SP graphs, parallel edges, the Wheatstone bridge, the
transitively oriented K4, directed cycles, self-loops and multiple-source
graphs.  Unit tests reconstruct the leaf edge set / node set from the tree.

If recognition fails and `series_parallel.fallback_to_hierarchical` is true,
the module calls `hierarchical::layout(graph, options)` and returns its
result; otherwise the error is returned.

### 3.2 Recursive placement (canonical top-to-bottom)

`SpEngine::place` returns a map `node → point` and a height; every expression
has its **source at `(0, 0)`** and its **sink at `(0, height)`** in its local
frame.

* **Leaf edge `u → v`**:
  `height = eh(u)/2 + eh(v)/2 + flow_gap`;
  `u = (0,0)`, `v = (0,height)`.
* **Series `A ; B`**: place both; shift every node of `B` (except the shared
  mid vertex, which coincides) by `(0, height_A)`; `height = h_A + h_B`.
  A and B only share the mid terminal, so their non-shared nodes occupy
  disjoint y bands.
* **Parallel `A₁ | … | A_k`**: all branches share source and sink.
  * Place each branch independently (`h_i`).  `H = max h_i`.
  * **Vertical alignment** of branch *content* (all nodes except the shared
    source/sink): each branch has content bounds `[top_i, bottom_i]` computed
    with effective sizes.  For each branch the allowed shift interval is
    `[lo_i, hi_i]` with `lo_i = eh(s)/2 + flow_gap - top_i` and
    `hi_i = H - eh(t)/2 - flow_gap - bottom_i` (keep at least `flow_gap`
    between content and the shared source/sink).  The alignment metric is the
    content top (`Top`), content centre (`Center`) or content bottom
    (`Bottom`); the attainable range of that metric is
    `[metric_i + lo_i, metric_i + hi_i]`.  A common target is chosen from the
    intersection of all branches' ranges (midpoint; if the intersection is
    empty, the tallest branch's metric), and each branch is shifted by
    `clamp(target - metric_i, lo_i, hi_i)`.  Content is only translated —
    node sizes are never scaled.  Since `h_i ≤ H`, the natural layout always
    fits; the tallest branch gets the full height, shorter branches stretch
    their source/first and last/sink segments according to the alignment.
    (This feasible-interval formulation is what makes `Center` and `Bottom`
    actually attainable when one branch is already at its minimum margins.)
  * **Horizontal slots**: branch internal horizontal extents `[l_i, r_i]`
    (effective widths) are placed in disjoint slots to the left and right of
    the shared terminal column.  The split between left and right groups is
    chosen (deterministically) to minimise the larger group width.  The
    terminal column band has half-width `max(eh(s)/2, eh(t)/2)`; a band gap
    `max(node_distance, edge_edge_distance)` separates it from the slots, and
    the same gap separates adjacent branch slots.  Zero-width branches
    (direct edges) get a zero-width slot.
  * Shared source is placed at `(0,0)`, shared sink at `(0,H)`; all branch
    internals are merged at their shifted positions.
  * Result: branches are side by side, share the terminals, and no rectangles
    overlap: internals of a branch keep their relative geometry, branches are
    in disjoint x slots, and vertical alignment keeps content between the
    terminals with the required clearance.

Effective sizes:

* `consider_node_labels = false`: actual node width/height.
* `true`: the node's envelope including all node label rectangles (relative
  offsets `dx, dy`), symmetric about the node centre.  Spacing and obstacle
  checks use the envelope; routes still start/end on the real node border.

`flow_gap` is derived from the options:

```
flow_gap = max(node_distance, min_edge_length, first + last + edge_gap,
               first + edge_gap, last + edge_gap, node_edge_distance)
first = min_first_segment_length, last = min_last_segment_length,
edge_gap = edge_edge_distance
```

This is used as the vertical layer gap (leaf heights, parallel content
clearance) so that routing channels fit without hitting nodes and the
first/last segment minima can always be met.

### 3.3 Components

Weak components with edges are recognised/laid out independently: each gets
its own SP tree and `place` result.  Single-node components are isolated
placements.  Component bounding boxes are shelf-packed (sorted by first node
index; target row width `sqrt(total area)·1.5`; gap
`max(component_spacing, node_distance)`), then the whole drawing is shifted
so its top-left border is at `options.margin`.  A collection of SP graphs and
isolated nodes is therefore supported; components do not overlap.

### 3.4 Routing

Every edge gets an explicit full polyline on node borders (orthogonal by
default).  The router is SP-tree aware — it derives a routing context for each
leaf edge by walking up its ancestors to the lowest `Parallel` node at which
the edge touches a shared terminal:

| Context | Meaning | Orthogonal route |
|---|---|---|
| `Direct(P)` | leaf branch `P.source → P.sink` | Through the central band: one centered vertical edge, or separated lanes.  With `Centered` ports and `k > 1` direct edges: start at the centre bottom, fan at `s.bottom + min_first` to distinct lane x positions inside the terminal band (spacing `min(edge_edge_distance, usable/(k-1))`), run down to `t.top - min_last`, fan back.  With `Distributed` ports: use the distributed anchors and a mid-height horizontal channel. |
| `Top(P)` | `s = P.source →` internal node | Top band: `[start, (sx, s.bottom+first), (tx, ·), (tx, t.top)]` — vertical first segment, horizontal bus channel below the source, vertical entry into the target top. |
| `Bottom(P)` | internal node `→ t = P.sink` | Bottom band: `[start, (sx, t.top-last), (tx, ·), (tx, t.top)]`. |
| `Vertical` | everything else | Source and target are horizontally aligned by construction → straight vertical segment.  (A collision-checked Z fallback is used if not aligned.) |

Why this is collision-free: every block of internal nodes is at least
`flow_gap` away from the shared terminal's border; `flow_gap ≥ first + edge_gap`
and `≥ last + edge_gap`, so the top/bottom bus channels lie in free bands above
or below all branch content.  Branch slots are disjoint around the terminal
band, so the vertical parts cannot hit another branch's nodes.  Direct lanes
stay inside the terminal column band.  As a safety net every orthogonal route
is checked against all unrelated node rectangles; on a collision a
collision-checked Z route with candidate channels (`s.bottom+first`,
`t.top-last`, mid, 30%, 70%) is used, and finally the mid channel.  All these "hits another node" checks
shrink the obstacle rectangles by 0.3 while the shared route/nodes audit uses
0.5, so a route accepted as clear by the router is also clear by the audit.
The SP sample graphs (`testdata/graphml/demos/showcase/layoutstyles/seriesparallel.graphml`
and `testdata/graphml/examples/layout/seriesparallel.graphml`) are verified with
a clean `audit_orthogonal`.

Ports (`port_style`):

* `Centered`: all edges connect at the node centre's x on the bottom (out) or
  top (in) side.
* `Distributed`: outgoing edges are sorted by target x (ties edge index) and
  evenly distributed within 88% of the node width on the bottom side; incoming
  edges are sorted by source x and distributed on the top side.  A single edge
  stays centred.  (The band keeps the ports inside the node's width.)

`route_edges_in_flow = true` (default) means every edge leaves the source
bottom and enters the target top.  With `false` some edges may use side ports
to reduce bends:

* `Top` context edge whose target x differs from the source centre x: start
  at the source's left/right border at the source's centre y, go horizontally
  to the target port x, then down to the target top (1 bend instead of 2).
  Only used when the horizontal segment is at least `min_first_segment_length`
  and the candidate route clears all unrelated nodes.
* `Bottom` context edge whose source port lies outside the target's x range:
  go down from the source bottom port to the target's centre y, then
  horizontally into the target's near side border (1 bend).  Requires the
  horizontal last segment ≥ `min_last_segment_length` and a clear route.
* Otherwise the normal flow route is kept.  Nodes are never moved by this
  option.

`RoutingStyle`:

* `Orthogonal` (default): the routes above; the audit (`audit_orthogonal`)
  is clean (all orthogonal, all explicit, endpoints on borders, no
  route-through-node) for the tested graphs.
* `Polyline`: the orthogonal route with each corner replaced by a diagonal
  chamfer.  The chamfer cuts are derived from `min_polyline_distance` and
  `min_slope` (the outgoing cut is scaled by `1/min_slope`, clamped 0.4..2.5
  so slopes stay reasonable); cuts are limited to 45% of adjacent segments and
  never reduce the first/last segment below `min_first_segment_length` /
  `min_last_segment_length`.  If the chamfered route would hit a node, the
  orthogonal route is used instead.  This is a polyline with a limited number
  of bends, not a full visibility-graph polyline optimiser.
* `Octilinear`: chamfer with equal cuts of `octilinear_segment_length`
  (clamped to 45% of the adjacent segments and to the first/last segment
  minima), yielding 45° diagonals plus axis-aligned segments.  Collision
  fallback as for Polyline.  All segments are verified axis-aligned or at 45°.
* `Straight`: clipped straight line between the node centres (no obstacle
  avoidance; a style the user explicitly asked for).
* `Curved`: quadratic Bézier between the orthogonal route's border endpoints
  with a perpendicular control offset.
* `Organic` / `Bundled`: treated as the orthogonal route (not a general
  organic router; the SP-specific style set is Orthogonal/Polyline/Octilinear).

`min_edge_length` is enforced through `flow_gap` (direct-edge border gap ≥
`max(node_distance, min_edge_length, first+last+edge_gap, …)`).
`edge_edge_distance` also sets the lane step for direct parallel edges and the
top/bottom band channel clearance.  `octilinear_segment_length` controls the
chamfer length (tested to change routes).  `min_first_segment_length` and
`min_last_segment_length` are respected by the orthogonal routes (tested);
chamfered polyline/octilinear routes preserve them by construction.  The
`route_edges_in_flow=false` side routes keep the first/last segment minima.

**Edge labels**: with `place_edge_labels = true`, each edge label gets
`position = point_at_fraction(route, preferred_ratio)`; with `false` existing
label positions are cleared (so exporters derive a default from the new
route).  Node labels follow their nodes; `consider_node_labels` reserves
their envelope in placement.

### 3.5 Options

| Option | Effect |
|---|---|
| `vertical_alignment` (`Top`/`Center`/`Bottom`) | Alignment of parallel branch content boxes (see 3.2). |
| `from_sketch` | Sort parallel branches by the mean sketch x of their internal nodes (or route midpoint x for direct edges, else edge index).  Does not change the series order (flow order is fixed by the graph). |
| `node_edge_distance` | Included in `flow_gap` (clearance for routing); also widens the space around parallel content. |
| `edge_edge_distance` | Lane spacing for direct parallel edges; band/channel clearance; horizontal gap between parallel branch slots and terminal column. |
| `consider_node_labels` | Label envelopes are used as effective node sizes for spacing / obstacles. |
| `place_edge_labels` | Placed at the preferred ratio along the route; otherwise cleared. |
| `port_style` | `Centered` vs `Distributed` (see 3.4). |
| `min_first_segment_length`, `min_last_segment_length` | Channel distances and minima (see 3.2/3.4). |
| `min_edge_length` | In `flow_gap`: minimum direct-edge border gap. |
| `routing` | Orthogonal / Polyline / Octilinear / Straight / Curved (Organic, Bundled → orthogonal). |
| `octilinear_segment_length` | Chamfer length for octilinear routes. |
| `min_polyline_distance`, `min_slope` | Chamfer cut and slope guidance for polyline routes. |
| `route_edges_in_flow` | Side-port routing where it reduces bends and is safe. |
| `fallback_to_hierarchical` | On non-SP input call `hierarchical::layout`; otherwise `LayoutError::NotSeriesParallel`. |
| `options.node_distance`, `options.node_type*` | Node-to-node spacing; node types are not used for SP layout. |
| `options.orientation` | Handled centrally: the module always works in canonical top-to-bottom coordinates. |
| `options.component_spacing` | Shelf gap between disconnected components. |
| `options.seed` | Unused (the layout is fully deterministic). |

### 3.6 Guarantees and limitations

**Guarantees**

* Recogniser: accepts exactly the graphs reducible by series/parallel
  reductions plus isolated nodes; rejects self-loops, multiple sources/sinks,
  directed cycles and non-SP components (Wheatstone, K4, …) with
  `NotSeriesParallel`; fallback flag delegates to the hierarchical layout.
* Layout: every edge points down (canonical `+y`); source above sink; series
  chains in flow order; parallel branches side-by-side sharing source/sink;
  no overlapping node rectangles; variable node sizes handled.
* Routing: all edges have explicit full polylines; default orthogonal routes
  are axis-aligned with border endpoints and no unrelated node crossings
  (`audit_orthogonal` clean); Polyline/Octilinear use chamfered variants that
  preserve endpoint/border and node-avoidance (falling back to the orthogonal
  route when needed); octilinear segments are axis-aligned or 45°.
* `route_edges_in_flow=true` default; `false` reduces bends in tested graphs
  and never moves nodes.  Port styles, alignment, from-sketch ordering, label
  options and distance options all have observable, tested effects.
* Deterministic; empty/singleton/two-node/disconnected/multi-edge/self-loop
  cases handled; orientation variants via the dispatcher.
* Disconnected collections are shelf-packed without component overlap.

**Limitations**

* Recognition is the classic series/parallel reduction, which matches
  two-terminal directed SP graphs.  Undirected edges are treated as directed
  source→target (no direction inference).  Components with multiple sources or
  sinks are rejected rather than decomposed into a collection.
* The layout is a recursive SP-tree construction, not a full
  hierarchical-style series-parallel optimiser: there is no global crossing
  minimisation across nested parallel compositions beyond recursive branch
  ordering, and no octilinear/polyline geometric length optimisation.
* From-sketch only orders parallel branches; the recursive geometry is
  otherwise rebuilt.
* `Polyline`/`Octilinear` are chamfered orthogonal routes rather than a
  general minimum-bend path search; `min_polyline_distance`/`min_slope` are
  used as chamfer guidance and cannot always be met if adjacent segments are
  short (the orthogonal route is used as fallback).  `Curved`, `Organic` and
  `Bundled` are best-effort mappings, not dedicated routers.
* `route_edges_in_flow=false` only takes side exits where a simple collision
  check proves them safe; complex topologies may keep the flow routes.
* Parallel branches are split into left/right groups around the terminal
  column; a branch is never placed directly over the shared terminal column
  (conservative, avoids terminal overlaps).
* Edge labels are only placed at their preferred ratio on the route; no
  integrated label placement/overlap avoidance (node labels are merely
  reserved as envelopes).
* `vertical_alignment` is implemented as alignment of branch *content*
  boxes (excluding shared terminals) with clamping to keep clearances; with
  shared source and sink the terminals themselves always align at the top and
  bottom of the composition.
* Node types are ignored by the SP layout (they are not part of the
  `SeriesParallelOptions` semantics); `options.node_types` has no effect here.
* Connection to the hierarchical fallback depends on `hierarchical::layout`
  being available in the crate (it is a sibling module; in an isolated module
  build the fallback may surface that module's error instead of a result, but
  it never returns `NotSeriesParallel`).

---

## 4. Testing summary

`crates/raphit/tests/circular_disk_sp.rs` (through `apply_layout` and
`validation` helpers) covers, among others:

* Circular: empty/single/isolated, circle membership and exact auto radius,
  fixed radius and too-small expansion, variable sizes + minimum gap,
  BCC Compact vs Isolated, CustomGroups from node types, all four partition
  styles (Disk boundary vs interior, Organic/Compact disk roundness),
  Interior/Automatic/Exterior/SelectedExterior policies, exterior bowing,
  circle-edge Straight/Curved/CurvedOnCircle, `preferred_angle_degrees`,
  `curve_length`, `smoothness`, `circle_distance`, `edge_to_edge_distance`,
  bundling (midpoint pull), from-sketch order, node-type grouping,
  `selected_only` (fixed nodes unchanged, selection moved clear), `allow_overlaps`,
  tree-backbone options (common radius, spacing, compactness, wedge, deviation),
  self-loops/parallel edges, determinism JSON.
* Compact Disk: inside-disk/no-overlap/min-gap checks, radius vs naive grid
  and corner-emptiness (roundness), from-sketch angular order, node-type
  clustering, min distance / allow_overlaps / padding / max_iterations / seed,
  huge/tiny/single/empty, edge independence, determinism.
* Series-Parallel: empty/single/two-node, chain flow order + gaps, diamond,
  parallel lanes + direct/mixed branches, nested SP, all three vertical
  alignments, four orientations, non-SP errors (Wheatstone, K4, cycle,
  self-loop, multiple sources) + fallback, disconnected collection, routing
  styles (orthogonal audit clean, polyline + octilinear geometry),
  `route_edges_in_flow=false` bend reduction, port styles, from-sketch branch
  order, distance/segment options, label options, undirected edges,
  determinism.

Sample-graph tests (when `testdata/graphml` is present): the three circular
samples under `testdata/graphml/` (`demos/showcase/layoutstyles/circular.graphml`
and `examples/layout/circular1.graphml`, `circular2.graphml`) are structurally
clean, fully routed, border-anchored and free of route-through-node crossings
with the default Automatic policy (67/57/97 nodes, 80/65/126 edges); both
series-parallel samples (23 nodes, 31 edges) pass the orthogonal audit with
clean flow; `testdata/graphml/examples/layout/compactdisk.graphml` (86 nodes)
produces an overlap-free, gap-respecting (≥ 20), round disk (R ≈ 291 vs a
554.7 10×9 grid, no node centres in the bbox corners).

Unit tests inside the modules cover the BCC blocks (articulation assignment,
parallel edges), crossing count, SP recognition/reconstruction, packing
gap/radius, angular-order preservation and type-cluster closeness.
