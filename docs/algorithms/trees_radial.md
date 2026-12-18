# Tree, Balloon and Radial layouts

This document describes the design, guarantees and deliberate limitations of:

* 7. **Directed Tree** (`tree_directed`) — `crates/raphit/src/layouts/tree.rs`
  (including the `horizontal_vertical`, `compact` and `balloon` styles)
* 8. **Balloon Tree** (`tree_balloon`) — `crates/raphit/src/layouts/balloon.rs`
* 9. **Radial** (`radial`) — `crates/raphit/src/layouts/radial.rs`

Integration tests live in `crates/raphit/tests/trees_radial.rs` (30 tests).
All three entries are dispatched through `raphit::apply_layout` and use
`TreeOptions`, `BalloonOptions` and `RadialOptions` from `options.rs`.

`TreeDirected` is orientation-sensitive: the dispatcher converts the graph to
canonical top-to-bottom coordinates before `tree::layout` and maps the result
back.  The module never reads `options.orientation`.  Balloon and Radial are
rotationally symmetric; the dispatcher does **not** transform them and the
modules ignore the option (tested: all four orientations give byte-identical
output for Balloon and Radial).

---

## 0. Shared infrastructure (in `tree.rs`, `pub(crate)`)

### Deterministic spanning forest

`bfs_forest(graph, components, roots_per_component, prefer_directed)` builds a
BFS spanning forest.  `ordered_neighbors` orders incident edges for a node by
class — **directed outgoing**, then **undirected**, then **directed incoming** —
and by edge index inside a class.  That reproduces a directed rooted tree
exactly (every parent is reached through its outgoing tree edge); for general
graphs/cycles an incoming edge may be used, in which case the routed tree edge
is reversed so its polyline still starts at its real source.  One edge per
discovered node is marked `tree_edge`; the rest (parallel edges, self-loops,
extra parent edges, chords) are non-tree edges.

`BfsForest` records `parent`, `parent_edge`, `children`, `depth`, `comp_order`,
`components`, `comp_of` and `tree_edge`.  Root and neighbor ties are broken by
index, so everything is deterministic (no hash iteration is used anywhere in
the three modules).

### Root / center policies

`roots_for_policy` is shared by tree and balloon and reused for Directed /
Centrality / WeightedCentrality radial centers:

| Policy | Choice per connected component |
|---|---|
| `DirectedRoot` | Indegree-zero nodes (directed edges only) are candidates; choose the one with the largest directed reach, then outdegree, then lowest index.  With no source (cycle) choose the most source-like node `max(out − in)`.  In an undirected component all indegrees are zero; the highest (undirected) outdegree wins. |
| `CenterRoot` | Minimum eccentricity computed by BFS on the undirected graph; ties: higher degree, lower index. |
| `WeightedCenterRoot` | Maximum unnormalised betweenness centrality (Brandes, undirected graph; for a tree this is the number of node pairs whose path crosses the node), ties: lower eccentricity, higher degree, lower index. |
| `SelectedRoot` | First selected node of the component; components without a selected node fall back to `DirectedRoot`. |

For `Radial` the mapping is `Directed → DirectedRoot`, `Centrality →
CenterRoot`, `WeightedCentrality → WeightedCenterRoot`; `SelectedNodes` puts
**all** selected nodes of a component on the innermost circle and falls back to
`DirectedRoot` for components without a selection.  With `SelectedNodes` and
more than one selected node, the selected nodes share the innermost ring (its
radius becomes positive); under `Hierarchic`, if two selected nodes are joined
by an edge, the later one is moved out one circle to preserve the “no
same-circle edge” guarantee (documented exception).

### Node types

`options.node_types` (colour or first label) is applied as a stable grouping of
each parent's children after the sketch/BFS order: children of the same type
become consecutive while the order inside a type is preserved.  This is used by
tree, balloon and radial.

### Generic routing helpers

* `straight_route_for` — center-to-center segment clipped to both borders; a
  small rectangular self-loop for `source == target`.
* `bundle_route` — quadratic Bezier from source border to target border pulled
  towards an anchor by `0.85 · strength`; used for `RoutingStyle::Bundled`
  (anchor = LCA of the endpoints for tree/balloon, component center for radial).
* `OrthoGrid` — sparse visibility grid:
  * coordinates: every node's `left − margin`, `right + margin`, `center.x`
    (and the vertical counterparts), plus an outer ring twice the margin
    outside the whole drawing;
  * blocked points are strictly inside inflated rectangles; blocked horizontal
    and vertical edges are computed with difference arrays from the obstacle
    rectangles, so boundary lanes at exactly `±margin` stay usable;
  * A* over `(cell, direction)` states with a Manhattan heuristic and a bend
    penalty of 10 px; ports are the four side centres, connected to the
    inflated-rectangle boundary points;
  * the grid is built once per layout and reused (generation-stamped scratch
    arrays).
* `try_candidate` (in the shared `Router`) — fast L/Z path candidates between
  all facing/outward port stubs, validated against every node rectangle.  It is
  tried before the grid and is the fallback for very large graphs.
* `organic_route` — straight when no unrelated node is crossed; otherwise the
  obstacle-free grid/candidate path with its corners rounded by small quadratic
  arcs.  This avoids node crossings in the common case while staying smooth.
* `place_edge_labels` — sets each edge label's absolute `position` near its
  `preferred_ratio` along the route, offset above/left of the local tangent.

**Performance guard.** Exact A* is used only when the graph has at most
**110 nodes** (the grid has `(3n+2)²` points).  Larger graphs use the L/Z
candidate router, and if no candidate is obstacle-free the route falls back to
a straight clipped segment.  Tree edges (all layouts) and orthogonal routes on
typical/sampled graphs up to ~100 nodes are obstruction-free; on very large
dense graphs some non-tree orthogonal edges may cross nodes.  This keeps a
250-node / 500-edge stress graph in the ~0.2–0.25 s range in a debug build
(instead of ~37 s for the full grid).

### Selection-only

When `act_on_selection_only` / `selected_only` is enabled and the selection is a
proper non-empty subset, the induced subgraph on the selected nodes is laid out
with the same options and copied back translated so its centroid matches the
original selected centroid.  Unselected nodes and edges keep their coordinates
and routes.  Container parent links are cleared in the temporary subgraph.
Touched and untouched nodes can therefore overlap: only the selected subgraph
is laid out.

---

## 1. Directed Tree (`tree_directed`)

### 1.1 Pipeline

1. Snapshot initial centres (for `from_sketch`), selection flags.
2. Build connected components (largest first for the compact/HV packer; sketch
   order for the directed style), choose one root per component, build the BFS
   spanning forest.
3. Assign a **layer** to every node and a **layer band** (max node height +
   vertical gap) to every layer.
4. Place x coordinates with a contour-merging tidy-tree pass (variable node
   sizes; long-leaf corridors; stacked leaves).
5. Shelf-pack components (`component_spacing`, start at `options.margin`) so
   their bounding boxes never overlap.
6. Route spanning-tree edges according to the port/orthogonal options; route
   all remaining edges with `tree.routing`.
7. Reversing edges discovered against their direction (see §0).

### 1.2 Layer assignment (`ChildPlacement`)

| Policy | Layers |
|---|---|
| `SiblingsInSameLayer` (default) | layer = tree depth; siblings share the band. |
| `AllLeavesSameLayer` | internal nodes at their depth, leaves at the maximum depth `D` (dendrogram style). |
| `LeavesStacked` / `…Left` / `…Right` | If **all** children of a node are leaves, they are assigned consecutive layers `L+1 … L+k` and placed in a vertical column left / right / alternating around the parent's bus axis.  Mixed (leaf + internal) child sets fall back to ordinary depth layering. |
| `enforce_global_layering = true` | Forces layer = depth for every node, overriding all placement policies (multi-parent/stacking disabled). |

`child_alignment` (Top/Center/Bottom) aligns node boxes inside each layer band:
top borders equal, centres equal, or bottom borders equal.  `horizontal_spacing`
is the gap between adjacent subtrees, `vertical_spacing` the gap between layer
bands (falling back to `options.node_distance` / `options.layer_distance` when
the tree fields are not positive).  For orthogonal tree edges the vertical gap
is at least `min_first_segment_length + min_last_segment_length`.

### 1.3 Tidy x-placement

A Reingold–Tilford / Walker-style contour merge:

* A `Contour` is a sorted sparse list `(layer, left, right)`.
* Children are placed in sibling order (sketch order when `from_sketch`, else
  BFS/edge order).  Each new child subtree is shifted right until, on every
  layer where both contours exist, `left_contour.right + horizontal_spacing <=
  child.left`.
* The parent is centred over the midpoint of its first and last normal child.
* Node sizes are real rectangles; the contour spans the full node width.
* **AllLeavesSameLayer**: a leaf at depth `d` on layer `D` contributes its box
  to every layer `d..=D`; the corridor at the leaf's x is therefore kept empty
  on intermediate layers and the long tree edge is routed orthogonally down
  that corridor.
* **Stacked leaves**: attached after the parent x is known (left column right
  edges at `axis − stack_gap`, right column left edges at `axis + stack_gap`,
  where `stack_gap = max(horizontal_spacing, min_last_segment_length)`), and a
  bus-axis corridor of `±stack_gap` is added to every stacked leaf layer.
  Stacked leaf edges are always orthogonal bus routes
  (`parent bottom → down the axis → leaf border`), independent of the
  orthogonal option.
* Root-only and singleton components are handled by the same code; empty layers
  cannot occur because layer values are assigned consecutively.

### 1.4 Ports and tree-edge routing

`use_orthogonal = tree.orthogonal_edge_routing || tree.routing == Orthogonal`.
With orthogonal routing all tree edges are **bus-like orthogonal**:

* straight mode uses clipped straight segments;
* `NodeCentered`: centre-to-centre line clipped to both borders;
* `BorderCentered`: source at the parent's bottom-border centre, target at the
  child's top-border centre;
* `BorderDistributed` / `ConsiderPortConstraints`: outgoing tree ports are
  distributed uniformly along the parent's bottom border in child order;
  target at the child's top-border centre (the graph model has no
  port-constraint data on `Node`, so `ConsiderPortConstraints` behaves as
  distributed);
* orthogonal edges use the free layer gap: `parent port → bus y → child x →
  child top`.  The bus fraction follows `edge_bus_alignment`
  (Top 0.3 / Center 0.5 / Bottom 0.7) and is clamped so the first/last segments
  meet the configured minima whenever the gap allows.  `TreeRouting` uses the
  layer-band bottom and next band top, so bus segments never hit nodes; for
  long leaf edges the bus sits directly below the parent layer and the vertical
  part follows the reserved corridor.
* Self-loops / parallel edges are non-tree and routed by the generic router.
* `NodeCentered` is approximated by centre-direction border attachment (the
  endpoint is still on the border, honouring the crate's border-endpoint
  contract instead of ending in the node centre).

### 1.5 Styles exposed by the same entry

* **HorizontalVertical** — recursive block layout: children are placed in a
  horizontal row below an unselected node, or a vertical column to the right
  of a selected node (`options.selected_nodes`; with no selection everything is
  horizontal).  Child subtrees are packed with `horizontal_spacing` /
  `vertical_spacing` (at least `min_first + min_last`), the parent is centred
  over the row/column.  Tree edges are orthogonal buses through a gap
  immediately beside the parent (half the spacing), so no node can be crossed.
  Non-tree edges use `tree.routing`.
* **Compact** — the same block layout, but when no node is selected each
  subtree compares its horizontal-row and vertical-column bounding boxes and
  chooses the orientation whose log aspect ratio is closer to the target.
  Target = initial drawing width/height if `use_aspect_ratio`, else
  `compact_aspect_ratio`.  If a selection exists, selected nodes use vertical
  columns exactly like HV.  This is a heuristic compact orthogonal tree layout,
  not an exact compact placer.
* **Balloon** — delegates to the balloon core (root policy, routing,
  bundling, from_sketch, overlaps) with mapped options:
  `preferred_child_wedge = 120°`, `minimal_edge_length = max(2·vertical_spacing, 40)`.
  This is an approximate mapping of the `balloon` tree style.

### 1.6 Option coverage (Directed Tree)

Handled: `style`, `root_policy`, `routing`, `min_first_segment_length`,
`min_last_segment_length`, `port_style`, `orthogonal_edge_routing`,
`edge_bus_alignment`, `child_alignment`, `child_placement`,
`enforce_global_layering`, `from_sketch`, `act_on_selection_only`,
`bundling_strength`, `horizontal_spacing`, `vertical_spacing`,
`use_aspect_ratio`, `compact_aspect_ratio`, `allow_multi_parent` (accepted),
`allow_overlaps` (accepted).

Accepted but not acted on (documented limitations): `consider_node_labels`,
`consider_edge_labels`, `allow_overlaps` (the tidy layout never overlaps
anyway), `allow_multi_parent` beyond the spanning-tree fallback.

### 1.7 Guarantees and limitations

Guaranteed and tested:

* no unrelated node overlaps; finite positive geometry; ids/sizes/edges kept in
  order; deterministic output;
* every non-root node is on a strictly larger layer than its parent for the
  chosen tree edges; same-depth nodes share a y band when `enforce_global_layering`
  (or default `SiblingsInSameLayer`);
* all four orientations flow in the requested main direction (dispatcher);
* tree edges are border-ended; with straight routing no unrelated node is
  crossed; with orthogonal routing (flag or routing) **all** edges are
  orthogonal and no node is crossed for graphs up to the grid limit; self-loops
  and parallel edges have explicit routes;
* non-tree edge routing styles: Straight (clipped), Orthogonal (candidate +
  grid A*), Organic (obstacle-free rounded path or straight), Bundled
  (quadratic towards LCA), Polyline/Curved (organic approximation);
* leaf placement, stacked leaves, child alignment, ports, from_sketch sibling
  order, root policies, forests and degenerates.

Deliberate limitations:

* Multi-parent **twin blocks** (multiple nodes with identical predecessors and
  successors placed side by side with bus edges) are not reconstructed as
  blocks.  A general graph or multi-parent DAG is reduced to one BFS parent per
  node; extra parent edges are non-tree edges routed per `routing`.
  `allow_multi_parent` is accepted but does not change this.
* Node/edge labels are not considered by the tree layout (no size reservation).
* `Compact` and HV are approximate subtree placers; the `balloon` tree style is
  mapped onto the Balloon Tree implementation.
* For graphs with more than 110 nodes exact orthogonal A* is disabled (see §0);
  non-tree orthogonal edges may then fall back to L/Z candidates/straight.

---

## 2. Balloon Tree (`tree_balloon`)

### 2.1 Pipeline

1. Components sorted largest-first; choose one root per component
   (`RootPolicy`); BFS forest with directed preference.
2. Children sorted by initial polar angle around the parent's initial centre
   when `from_sketch`, else BFS order; then node-type grouping.
3. Top-down angular sectors and radii:
   * weights: `node_size_weight(w,h) + 0.9 · Σ child weights`, where
     `node_size_weight = clamp(sqrt(w·h)/50, 0.5, 12)` — leaf count and node
     dimensions both drive the allocation;
   * root: sector = `preferred_root_wedge` centred at −90°; root children
     partition that sector by weight (+ padding `0.30·total/k` so no child gets
     a zero-angle wedge).  Root angle = sector centre;
   * every other node: its children partition a wedge of
     `min(preferred_child_wedge, own_sector_width)` centred on the node's radial
     angle.  Child sectors are sub-sectors of the parent's sector, so every
     subtree is nested in a disjoint angular wedge;
   * a sole child normally sits at the wedge centre (radial alignment).  With
     `from_sketch` and `straighten_chains = false` it follows the initial
     direction, clamped inside the wedge (and its own sector shrinks
     symmetrically so containment still holds).  With
     `straighten_chains = true` sole children always align with the parent's
     radial direction — this is what makes a skewed chain collinear;
   * child radius = parent radius + `max(target, support(parent, dir) +
     support(child, dir) + 4)`, where `target = max(minimal_edge_length,
     minimal_edge_length·compactness_factor)` and `support` is the AABB support
     function along the child's direction.  This makes parent-child boxes
     non-overlapping and respects the minimal edge length;
   * `place_children_interleaved`: odd-indexed children receive an extra
     `0.5·target` radial offset (a conservative interleaving/compaction
     heuristic).
4. Node labels (depending on `node_labeling`) are positioned relative to node
   centres; visual bounds = node rect ∪ label rects when labeling is active.
5. **Collision relaxation** (unless `allow_overlaps`): for every overlapping
   pair, the outer node (larger radius; ties: larger depth, then index) is
   pushed outward along its ray to the exact radius where the centre distance
   equals the sum of the two visual half-diagonals + 4 px (quadratic solution
   in the fixed-angle geometry); descendants are cascaded outward so the
   parent-child minimum step is preserved.  Angles never change, so all wedge
   invariants survive.  After 500 rounds a uniform 8% radius-scaling fallback
   (up to 240 rounds) guarantees convergence.
6. Largest component keeps its root at the origin; other components are
   shelf-packed beside it.  Tree edges are straight clipped radial segments;
   non-tree edges use `balloon.routing` (Straight, Organic, Orthogonal,
   Bundled; Polyline/Curved → organic, Octilinear → orthogonal).  If
   `place_edge_labels`, edge labels get explicit positions along the routes.

### 2.2 Node labels

* `None`: untouched; labels are not part of collision bounds.
* `Horizontal`: label boxes stacked and horizontally centred on the node;
  included in collision bounds.
* `RayLikeLeaves`: labels of non-root leaves are placed outside the node along
  its outward radial direction (support-function distance + 5 px), stacked
  perpendicular to the ray; text stays horizontal (no rotation field exists).
  Non-leaf/root labels are centred.  All labels are in the collision bounds.
* `ConsiderPosition`: offsets preserved; labels enter the collision bounds so
  node/label or label/label boxes do not overlap.

### 2.3 Guarantees and limitations

Guaranteed and tested on trees / forests:

* root at the origin for the primary component; finite positive geometry;
  determinism;
* no unrelated node (or active label) overlaps when `allow_overlaps = false`;
* parent-child centre distance ≥ `minimal_edge_length`; the wedge of every
  node's children is bounded by the root wedge (root) or preferred child wedge
  (non-root); child subtrees of the root occupy disjoint unwrapped sectors;
  children have increasing angle in allocation order;
* all edges are border-ended and explicit; tree edges are straight radial
  segments; general-graph non-tree edges follow the selected routing style
  (Orthogonal for n ≤ 110 avoids nodes; Bundled is sampled toward the LCA);
* root policies, from_sketch circular order, preferred wedges, minimal edge
  length, compactness factor, interleaving, straighten_chains, all label
  styles, place_edge_labels, allow_overlaps, forests and degenerates work;
* orientation is ignored (byte-identical for all four requests).

Limitations:

* Interleaving and `straighten_chains` are approximations as described above;
  a chain that is already radial is unaffected by the flag when `from_sketch`
  is off.
* Ray-like labels are horizontal text placed radially, not rotated.
* Multi-parent general graphs use the spanning tree; extra edges are non-tree.
* Non-tree orthogonal routing follows the shared 110-node A* guard.
* For forests, only the primary (largest) component is centred on the origin;
  secondary components are shelf-packed so their roots are not at the origin.

---

## 3. Radial (`radial`)

### 3.1 Pipeline

1. Components sorted largest-first; centers per component by `center_policy`
   (see §0), with `SelectedNodes` placing all selected nodes of a component on
   the innermost circle.
2. Multi-source BFS forest from the centers (directed preference); depth is
   undirected shortest-path distance from the center set.
3. **Circle assignment** (`circle_assignment`), then compress used ring values
   to dense circle indices while preserving order:
   * `DistanceFromCenter`: ring = BFS depth.  Edges connect same or adjacent
     circles.
   * `Hierarchic`: BFS-order greedy layering.  The lower bound is
     `max(ring(parent) + 1, BFS depth)`; the smallest ring at or above the
     bound not already used by a placed neighbour is chosen.  Therefore every
     edge connects different circles, and every tree parent is inside its
     children.  For a tree this equals BFS layering.
   * `Dendrogram`: `D` = maximum BFS depth.  Nodes without a neighbour at
     depth+1 are “outer leaves” and get ring `D`; every other node gets
     `min(ring of outer neighbours) − 1` (never below its BFS depth); centers
     are forced to 0.  Hence all leaves are on the outermost circle and every
     inner node is before all its outer neighbours.
4. **Angular sectors** (BFS-tree hierarchy, weighted by the same size-aware
   subtree weight as Balloon):
   * single center: center angle = −90°, root sector = full circle; its
     children partition a wedge of `min(max_child_sector, 2π)` centred on that
     angle;
   * multiple centers: the full circle is partitioned among root subtrees by
     weight; each root angle is the centre of its sector;
   * every node's children partition a wedge of
     `min(max_child_sector, own_sector_width)` centred on the node's radial
     angle (padding `0.30·total/k`); child sectors are sub-sectors of the
     parent's, so nodes on the same circle occupy disjoint sectors and the
     circular order of children is the allocation order (BFS or
     `from_sketch` polar order around the initial parent position, then node
     type grouping).
5. **Circle radii** computed from the inside out, using the node
   circumscribed radius `r_i = ½·hypot(w_i, h_i)` as a safe bound:
   * `R_l ≥ R_{l−1} + min_circle_distance`;
   * same-circle pairs: `2·R_l·sin(Δθ/2) ≥ r_i + r_j + min_node_distance`
     (plus `min_sector_distance` on the outermost circle of a Dendrogram
     layout for nodes with different BFS parents);
   * inner circle pairs (for every node on ring `l` and every node on a
     smaller ring): solve the quadratic for the smallest outer radius with
     centre distance `≥ r_i + r_j + min_node_distance`
     (`R ≥ r_inner·cosΔ + sqrt(need² − r_inner²·sin²Δ)`);
   * choose the maximum of those lower bounds.  A single center on ring 0 has
     radius exactly 0 (origin).  `allow_overlaps` skips the same/cross-circle
     constraints and keeps only the `min_circle_distance` steps.
6. Largest component centered on the origin; secondary components shelf-packed
   to the right/below.  Edge routing per `radial.routing` (below).

### 3.2 Edge routing (applies to all edges)

* **Straight** — 2-point border-clipped segment.
* **Arc** — quadratic Bezier between border points; control = chord midpoint +
  outward perpendicular × `(0.22 + 0.16·smoothness)·chord + 0.1·min_edge_distance`;
  sampled into `4 + 12·smoothness` segments (10 by default → 11 points).
* **Curved** — cubic Bezier; controls displaced outward along the chord and
  perpendicular (`0.30` of chord length each); sampled into `10 + 10·smoothness`
  segments.
* **RadialPolyline** — radial segment out to the mid radius, a sampled circular
  arc at that radius (`3 + 7·smoothness` intermediate points), then a radial
  segment to the target; endpoints are border-clipped towards the first/last
  intermediate point.
* **Bundled** — quadratic Bezier pulled towards the component anchor (mean of
  the center nodes, i.e. the component origin) by `0.85·bundling_strength`;
  higher strength moves interior samples closer to the center.
* Self-loops get the shared rectangular loop.  `edge_smoothness` controls the
  point count of Arc/Curved/RadialPolyline; higher smoothness strictly increases
  Arc point counts (tested).  Radial routes do not attempt obstacle avoidance;
  tree edges in BFS layering normally stay clear because they follow the nested
  sectors.

### 3.3 Guarantees and limitations

Guaranteed and tested:

* center node at the origin (single center); centers/selected nodes on the
  innermost circle; `DistanceFromCenter` nodes with the same BFS distance share
  a radius and consecutive ring radii differ by ≥ `min_circle_distance`;
  `Hierarchic` has no edge whose endpoints share a circle; `Dendrogram` leaves
  share the outermost radius and every parent is strictly inside its children;
* no node overlaps (unless `allow_overlaps`), nodes on the same ring are at
  least `min_node_distance` apart (via the circle-of-safety bound), cross-ring
  pairs are separated; finite geometry and determinism for all strategies and
  center policies;
* children lie in the `max_child_sector`-bounded wedge of their parent's radial
  direction, in BFS/sketch order; sector totals are nested; root children of a
  single center fan around −90° within the maximal sector;
* routing styles produce the expected shape: Straight = 2 points, Arc/Curved/
  RadialPolyline/Bundled > straight; Arc point count grows with edge
  smoothness; higher bundling strength reduces mean distance to the center;
  all routes are border-ended and explicit;
* `from_sketch`, selection-only subset layout, disconnected graphs, isolates,
  parallel edges, self-loops and empty/singleton/two-node graphs; orientation
  is ignored (identical JSON for all four orientations).

Limitations:

* `RadialOptions` has no node labeling field, so node labels are left
  untouched; node-type grouping is implemented as child ordering.
* `min_edge_distance` is only used as a small additive in the Arc bulge; it is
  not enforced as a strict edge-to-edge separation on a circle.
* Multiple selected centers under `Hierarchic` can be separated if two selected
  nodes are adjacent (to keep “no same-circle edges”); under other strategies
  they share the innermost circle.
* The radial edge routing styles do not avoid unrelated nodes (by design); only
  the tree edges in the default BFS layering are normally node-free.
* Selections/`selected_only` follow the generic subset semantics of §0 and may
  overlap fixed nodes.

---

## 4. Tests

`crates/raphit/tests/trees_radial.rs` (30 integration tests, all through
`apply_layout`) covers:

* **Tree Directed**: tidy layers for every orientation (flow direction, same
  depth = same y, no node crossings, border routes); root policies; from_sketch
  sibling order vs BFS; all child placement policies (siblings, dendrogram
  leaves, stacked left/right/both including same-x columns and orthogonal
  buses); enforce_global_layering; child alignment top/center/bottom; all port
  styles; orthogonal bus routing with chords (every edge axis-aligned and
  node-crossing free); routing styles Straight/Organic/Orthogonal/Bundled/
  Polyline/Curved; DAG/multi-parent and cycle fallbacks (with
  `allow_multi_parent` true/false); HV/Compact/Balloon tree styles, aspect
  ratio effect, selected columns; parallel edges, self-loops, empty, singleton,
  two nodes and forests; determinism and id/size/edge preservation.
* **Balloon**: root policies; parent-child minimal distance; root/child wedge
  bounds, nested disjoint root subtrees, BFS order; preferred root/child wedge,
  minimal edge length, compactness, interleaving, allow_overlaps;
  from_sketch circular order; straighten_chains (collinear vs skewed chain);
  all non-tree routing styles; node label styles (Horizontal, RayLikeLeaves,
  ConsiderPosition) and edge label placement; general graphs, forests,
  degenerates, parallel/self-loop; determinism; orientation ignored.
* **Radial**: all center policies (directed/centrality/weighted/selected single
  and multiple); BFS circle membership + circle spacing + same-ring node
  distance; Hierarchic no same-circle edges; Dendrogram leaves outer and parent
  order; sector order/max child sector; from_sketch angular order; all five
  routing styles, Arc segment count > straight, smoothness monotonicity,
  bundling strength effect; forests, degenerates, parallel/self-loop,
  selection-only; center at origin; node-type grouping; determinism; orientation
  ignored; every routing style valid for each assignment/center policy pair.
* Grouped graphs (generic grouped wrapper): grouped tree/balloon/radial layouts
  keep children contained and preserve group/edge counts.
* Cross-cutting: `structural_issues`, `node_overlaps`, `route_endpoint_issues`
  (strict border mode), `non_orthogonal_edges` and `route_node_crossings` from
  the public validation module.

Run:

```sh
export PATH="$PWD/.tools/cargo/bin:$PATH" CARGO_HOME="$PWD/.tools/cargo" RUSTUP_HOME="$PWD/.tools/rustup"
cargo test -p raphit --test trees_radial
cargo test -p raphit --lib
```

## 5. Follow-ups

* Twin multi-parent bus blocks (Directed Tree) and an exact compact placer.
* Optional label-size reservation for tree/HV/Compact and radial node labels.
* Optional incremental/local orthogonal search for very large graphs.
* Exact `min_edge_distance` edge-to-edge separation for same-circle radial
  edges.
