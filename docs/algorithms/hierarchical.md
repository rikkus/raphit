# Hierarchical, Flowchart and SBGN layouts

This document describes the layered engine and the three catalog entries that
use it, as implemented in this crate:

| Catalog entry | Rust id | Public function | File |
|---|---|---|---|
| 1. Hierarchical | `hierarchical` | `layouts::hierarchical::layout` | `src/layouts/hierarchical.rs` |
| 27. Flowchart | `flowchart` | `layouts::flowchart::layout` | `src/layouts/flowchart.rs` |
| 29. SBGN | `sbgn` | `layouts::sbgn::layout` | `src/layouts/sbgn.rs` |

All three use the same internal layered engine (`LayeredSettings` +
`layout_layered` in `hierarchical.rs`).  Flowchart adds decision/branch
constraints on top of it; SBGN adds SBGN glyph classification, recursive
cluster layout and its own obstacle-avoiding router.

`Hierarchical`, `Flowchart` and `SBGN` are all `honors_orientation`: the
dispatcher maps the whole graph into canonical **top-to-bottom** coordinates
before calling the module and maps the result back afterwards.  The modules
never read `options.orientation`; a left-to-right drawing is literally the
top-to-bottom drawing rotated by the dispatcher.  `SBGN` adds
`sbgn.use_orthogonal_style`, which switches it to a classic-orthogonal
arrangement instead of the hierarchical flow.

Everything is deterministic: same graph + same `LayoutOptions` produces
byte-identical output.  Iteration order is always node/edge index or a sorted
`BTreeMap`; randomness uses `Rng::for_domain(seed, tag)` and is only used for
restarting the crossing minimisation.  `maximal_duration` is ignored (fixed
iteration caps are used instead).

---

## 1. Hierarchical — pipeline

```
cycle removal → layer assignment → dummy vertices → crossing minimisation
→ ordering hints → x coordinates (isotonic regression) → channel/track plan
→ y coordinates → orthogonal routes → style post-processing → labels → origin
```

### 1.1 Cycle removal

Self-loops are set aside.  The remaining edges form a mixed graph:

* fixed edges: directed edges (or *all* edges when
  `hierarchical.consider_edge_direction == false`, in which case every edge is
  treated as a directed hierarchical edge);
* flexible edges: undirected arrows when `consider_edge_direction` is true.

A greedy **feedback-arc set** (Eades–Lin–Smyth) is computed on the fixed
edges: repeatedly remove sinks (push to the right stack) and sources (push to
the left stack); when neither exists pick the node with maximum
`out_degree - in_degree`.  The resulting total order orients every fixed edge
forward (or drops/reverses it if it points backwards), and every flexible edge
is oriented from its earlier to its later endpoint.  The result is acyclic.

`from_sketch`/incremental mode still uses original edge directions (a directed
edge always points from source to target); the sketch coordinates only decide
layering and in-layer ordering (see §1.2, §1.7).

### 1.2 Layer assignment

The edge set is the DAG from §1.1.  Before ranking, Flowchart's same-layer
constraints are applied: constrained node pairs are merged with a union-find;
a constraint is accepted only if contracting its pair keeps the group graph
acyclic.  Conflicting constraints are dropped (the target falls back to a
later layer).  Edges inside a group become same-layer (flat) edges.

`LayerAssignment` policies operate on the (possibly contracted) DAG.  Edge
weights are the number of original DAG edges between two groups, so the
"optimal" objective is the unweighted sum of original edge lengths.

| Policy | Behaviour |
|---|---|
| `Topmost` | longest path from the sources (`layer(v) = max(layer(pred)+1)`).  Every node is as high as its predecessors allow. |
| `TightTree` | `Topmost`, followed by **tight-component cut shifts**: components connected by length-1 edges are shifted up/down by one while the total edge length decreases (network-simplex cut-value idea). |
| `Optimal` | `Topmost`, then alternating weighted-median moves (each node jumps to the weighted median of its neighbours' layers, clamped to the feasible `[max(pred)+1, min(succ)-1]` interval) and tight-component shifts, until no improvement or a cap.  This is a network-simplex-style local optimum of the total edge length: e.g. a node with many successors at a deep layer is pushed down next to them. |
| `Bfs` | Undirected BFS distances from all sources (or from `options.selected_nodes` if any are selected, which are placed in the first layer).  All edges then span at most one layer; same-layer and upward edges are allowed and routed as flat/back edges. |
| `FromSketch` | Nodes are clustered into layers by the y-overlap of their initial bounding boxes (with a 4 px halo): nodes sharing a horizontal line share a layer.  The DAG is then enforced topologically (a node is pushed down if an edge would point up). |

`hierarchical.from_sketch = true` (or incremental mode, or
`layer_assignment == FromSketch`) switches to sketch layering *and* sketch
in-layer ordering (nodes sorted by their initial x).  Layers are compressed
(no empty layer indices).

For `Bfs` and `FromSketch` same-layer edges are legitimate and are routed by
the flat-edge machinery (§1.5).

### 1.3 Dummy vertices and crossing minimisation

Every forward edge (`layer(source) < layer(target)`) gets one **dummy item**
per intermediate layer; the chain `source → dummy₁ → … → target` is split into
unit-length segments used for ordering.  Back edges and flat edges do not
participate in crossing minimisation (they are routed around the side / in
place).

Ordering:

1. Initial order: node index (or initial x for sketch mode), dummies in
   creation order (interpolated x in sketch mode).
2. Repeated **barycenter sweeps** downward (layer by layer, key = mean
   position of neighbours in the layer above) and upward, with ties broken by
   the current position and then item id.
3. **Adjacent transposition** passes: each adjacent pair in a layer is
   swapped if the exact crossing delta (computed from sorted neighbour
   positions with binary search) is negative.  High-degree pairs with a
   product workload above 40 000 are skipped to bound the cost.
4. Crossing counts use Fenwick-tree inversion counting between adjacent
   layers, O(E log V); the best ordering over all rounds/restarts is kept.
5. `randomization_rounds` seeded shuffles of each layer restart the sweeps.
   Rounds and restarts are capped for very large drawings (e.g. > 6 000
   dummy-expanded items) so the runtime stays predictable.

### 1.4 Ordering hints (used by Flowchart)

* `align_hints: (anchor, target)` — remove the target's item from its layer
  and re-insert it at the anchor's index.  We use it for with-the-flow branch
  targets and for degree-1 continuations, producing the vertical flowchart
  spine.
* `adjacency_hints: (anchor, target, side)` — insert a same-layer target
  immediately left/right of its anchor (Flatwise branches).

Hints are applied after crossing minimisation (deterministic, in list order)
and before x assignment.

### 1.5 X coordinate assignment

Layer order is fixed at this point.  Horizontal placement is a weighted
**isotonic regression** (`pool-adjacent-violators`) per layer:

* Constraint: `x[i+1] - x[i] >= half_width(i) + hgap + half_width(i+1)`, where
  `hgap = max(node_distance, min_edge_distance, edge_distance)` (and dummies
  have width 0, so a dummy lane is at least `hgap` away from real nodes).
* Targets: the median of the neighbours' x positions in the adjacent layer,
  blended 85/15 with the current x (damping).  Layer 0 keeps its left-packed
  initial order as the anchor.
* A few down/up sweeps (`coordinate_iterations`, default 12, capped) converge
  to a median-aligned drawing: chains are straight, diamonds symmetric.
* **Symmetric placement** (`hierarchical.symmetric_placement`, default on):
  a final pass centres each layer's bounding box on the drawing axis, but only
  when that does not increase the local squared alignment energy — so it
  balances a symmetric drawing without destroying parent/child alignment.
* **Incremental anchors**: in incremental/selected-only mode the *unselected*
  nodes get their old x as a strongly weighted target (weight 8) so they stay
  put while selected nodes are integrated.
* **Grid** (`hierarchical.grid`): x centres are snapped to multiples of
  `grid_spacing` while re-establishing the spacing constraint (a violated snap
  is rounded up to the next grid line).  The y anchors are snapped
  analogously after layer heights are known; the final origin translation is
  quantised to the grid so the snapped coordinates stay on the grid.

### 1.6 Y coordinates, layer alignment and routing channels

Layer bands have height `max(2 * half_height)` where `half_height` accounts
for node labels when `consider_node_labels` is on.  Node y inside its band is
the top border, centre or bottom border depending on `layer_alignment`.

Gap heights are **not fixed**: after x assignment and port planning, every
inter-layer gap knows how many horizontal edge tracks it must host:

```
margin      = max(edge_distance, min_first_segment, min_last_segment)
track_gap   = max(min_edge_distance, 2)
base_gap    = max(layer_distance, min_edge_length, 2*margin)
gap_height  = max(base_gap, 2*margin + (tracks-1)*track_gap)
```

The top/bottom outer channels (used by back edges that enter the first layer
or leave the last one) have the same construction and are zero-height when
unused.  Tracks are spread inside the gap, at least `margin` away from the
node bands, so every first/last segment respects the minimum segment length.

### 1.7 Orthogonal routing model

Every edge is classified after layering:

| Class | Condition | Route |
|---|---|---|
| Forward | `layer(src) < layer(dst)` | bottom port → channel track per layer gap → top port; vertical segments follow the dummy lanes. |
| Back | `layer(src) > layer(dst)` | bottom port → a gap/bottom track → **side lane** outside all nodes → top track of the target's gap → top port. |
| Flat | same layer | direct horizontal border-to-border if no real node lies between; otherwise a detour through the gap below (or above for the last layer). |
| Self loop | `src == dst` | 4-point loop on the side with the most clearance (right/left/top/bottom), depth derived from the actual clearance. |
| Invalid | out-of-range endpoint | left alone (the dispatcher rejects such input earlier). |

**Ports.**  For every node, outgoing bottom ports and incoming top ports are
sorted by the x of the next/previous waypoint (dummy or target) and spread
evenly across the usable border (15 % inset, max 12 px); a single port sits at
the centre.  Flat direct edges use a common y inside the layer's vertical
stripe, separated by up to `min_edge_distance`.

**Transitions and tracks.**  For each gap, every edge whose consecutive
waypoints differ in x contributes a *transition* `(x_from, x_to)`.  Each
non-grouped transition gets its own track, so horizontal segments never
overlap.  A forward edge's vertical segments pass through the layer bands
only at dummy lanes (clear of real nodes by `hgap`); horizontal segments only
live in the gaps.  This is what makes the orthogonal routes node-free by
construction:

* back edges run on lanes at `min_x - clearance - k*track_gap` (left) or
  `max_x + clearance + k*track_gap` (right), chosen by the midpoint of the
  two endpoints relative to the drawing axis;
* flat detours use one extra track in the gap below (or above) the layer;
* self loops measure the actual clearance on all four sides.

**Edge grouping / bus.**  With `automatic_edge_grouping`, all forward outgoing
edges of a node share one source port (the node centre) and the first-gap
track; all forward incoming edges of a node share one target port and the
last-gap track.  `automatic_bus_routing` applies the same rule for fans of at
least three edges.  This produces a visible shared trunk / shared fan-in
segment.  It is a lightweight bus treatment, not a full grid-component planner.

**Styling.**  The orthogonal polyline is post-processed per
`hierarchical.routing`:

* `Orthogonal` — as built.
* `Polyline` — greedy line-of-sight simplification: from the current point,
  jump to the farthest later point whose straight segment does not cut any
  node interior (checked against every node, including the edge's own
  endpoints).
* `Octilinear` — every right-angle corner is cut by a 45° diagonal of at most
  `min(leg)*0.45` and `0.8*edge_distance`; cuts at the first/last corner are
  limited further so `min_first_segment` / `min_last_segment` are respected.
  The chord is accepted only if it is node-free.
* `Curved` — corners are replaced by sampled quadratic Bézier arcs (same
  clearance/segment-length caps).
* `Straight` (`RoutingStyle::Straight`) — direct border-clipped segment
  (cannot avoid nodes by definition).
* `Organic` / `Bundled` fall back to the curved style.

If a non-orthogonal candidate would hit an unrelated node the orthogonal
route is kept, so `Polyline`, `Octilinear` and `Curved` never introduce
node crossings.

**Labels.**  With `hierarchical.edge_labeling`, labels without an explicit
position get `position = point at preferred_ratio along the route`, offset
perpendicular to the segment (above a horizontal segment, right of a vertical
one) so they do not sit on the line.  Explicit label positions are preserved.
`consider_node_labels` reserves the label extents in the node slots (widths
and layer band heights); the label offsets themselves are untouched.
`edge_label_model` is accepted but not interpreted beyond the ratio.

**Minimum segment lengths.**  First and last segments of every orthogonal
route are at least
`max(edge_distance, min_first_segment_length, min_last_segment_length)` long
except where the source/target border stubs are shorter by construction (a
flat direct edge's half gap is `node_distance`, which is larger than the
default minima); self loops use the clearance-derived depth.  Intermediate
segments are bounded by the track geometry.

### 1.8 Disconnected components

`layout_components_separately` (default true) lays out each weakly connected
component independently and packs the results (component bounds include edge
routes, labels and back-edge lanes):

| `ComponentStyle` | Packing |
|---|---|
| `SingleRow` | left-to-right, top aligned |
| `SingleColumn`, `NoArrangement` | top-to-bottom |
| `MultipleRows` | shelf packing with a wide (`~2.5`) target aspect |
| `PackedRectangle` | shelf packing, target aspect 1.5, tall components first |
| `CompactRectangle` | shelf packing, target aspect 1.0, large-area components first |
| `PackedCircle` | component centres on one circle, radius from adjacent bounding circles |
| `CompactCircle` | same, radii sorted descending for a tighter circle |

With `layout_components_separately = false` the whole graph is layered jointly
(disconnected nodes share layers and may end up in different components'
columns).

### 1.9 Incremental / selected-only

When `hierarchical.incremental` or `selected_only` is set, `selected_nodes` is
non-empty and does not cover all nodes:

* the unselected nodes' current y coordinates define the sketch layers and
  their current x is the initial order;
* their current x is a strong anchor target during isotonic placement;
* after routing, the drawing is translated so the centroid of the unselected
  nodes equals its old value;
* if the result is structurally invalid the layout falls back to a fresh
  layered pass (never trade validity for stability).

Adding a new selected node downstream of an existing node integrates it on
the correct layer while the old nodes move only a few pixels.  With an empty
(or full) selection, `incremental` simply behaves like `from_sketch`.

`options.fixed_nodes` is not interpreted by this family (use incremental
selection to keep nodes stable); it is documented as a limitation.

---

## 2. Flowchart — hierarchical + branch constraints

`flowchart::layout` builds a `LayeredSettings` from the hierarchical options
(orthogonal routing, centre alignment, symmetric placement off,
`consider_edge_direction = false`, flowchart distances) and adds four things:

### 2.1 Decision detection

A node is a decision if its `style` contains a flowchart decision glyph
(`com.raphit.flowchart.decision`, case insensitive; also `*.decision`), **or**
if it has two or more outgoing edges.  Only decisions with at least two
outgoing edges take part in branch handling.

### 2.2 Branch classification

Outgoing edges of a decision are matched, trimmed and case-insensitively,
against `flowchart.positive_branch_label` (default `"Yes"`) and
`flowchart.negative_branch_label` (default `"No"`).  Missing labels are filled
heuristically:

1. if no edge matched the positive label, the first unmatched edge becomes
   positive;
2. if no edge matched the negative label, the next unmatched edge becomes
   negative;
3. any remaining unmatched edges follow the positive direction.

So an unlabeled fork gets "first = with flow, second = flatwise", and an
explicitly labelled decision is routed exactly as labelled.

### 2.3 Branch directions

`BranchDirection` is relative to the canonical top-to-bottom orientation.
"Left in Flow" is the left-hand side when looking along the flow, i.e.
**screen-right** for top-to-bottom flow.

| Direction | Effect in canonical TTB |
|---|---|
| `DirectionWithTheFlow` | target goes to the next layer (align hint under the decision). |
| `DirectionFlatwise` | target shares the decision layer, adjacent to it.  The first flexible flat branch goes right, the second left, later ones alternate. |
| `DirectionLeftInFlow` | same layer, immediately **right** of the decision. |
| `DirectionRightInFlow` | same layer, immediately **left** of the decision. |
| `DirectionUndefined` | no constraint; the layering decides. |

Same-layer requests are emitted as `same_layer` pairs plus adjacency hints.
`allow_flatwise_edges = false` turns every flatwise-style direction into a
with-the-flow branch.

If two same-layer constraints conflict (contracting both would create a cycle
in the DAG — for example one decision's flatwise target is reachable from the
other's), the engine drops the later constraint: the target falls back to the
next layer without error, and the adjacency hint is ignored because the nodes
are no longer on one layer.

Degree-1 continuations (`in-degree == out-degree == 1`) also get an align
hint, applied before the branch hints; together they produce the straight
vertical flowchart spine and a positive successor aligned under its decision.

### 2.4 In-edge grouping and distances

* `in_edge_grouping = Optimized` (default): incoming forward edges of a node
  are grouped (one shared target port, one shared track in the last gap) when
  the node has **3 or more** incoming edges.  `All` groups from 2; `None`
  disables.  Grouping is visible in the routes: all grouped edges end in the
  same point on the target border.
* `minimum_node_distance` → horizontal node gap (`node_gap`).
* `minimum_edge_distance` → node/edge clearance, track separation and the
  minimum first/last segment floor.
* `minimum_pool_distance` and `lane_insets` → gap between independently laid
  out components (`component_spacing = max(component_spacing,
  minimum_pool_distance + lane_insets)`).  The flat graph model has no
  swimlane/pool table nodes for a flowchart to inset, so these two options
  control the spacing between disconnected flowchart "pools".
* `hierarchical.min_first_segment_length`, `min_last_segment_length`,
  `min_edge_length`, `layer_distance`, `component_arrangement`,
  `layout_components_separately`, `edge_labeling`, `consider_node_labels`,
  `from_sketch`, `incremental`, `selected_only` and
  `automatic_edge_grouping`/`automatic_bus_routing` are honoured through the
  shared settings; `hierarchical.routing` is overridden to orthogonal because
  the Flowchart algorithm is an orthogonal layout.

`testdata/graphml/examples/flowchart/ProblemSolving.graphml` (5 decision glyphs,
12 nodes / 16 edges) is a good regression sample: all five negative "No"
branches end on the same layer as their decision and the "Yes" branches flow
downwards.

---

## 3. SBGN — process graph layout

`sbgn::layout` has two styles selected by `sbgn.use_orthogonal_style`:

* **hierarchical** (default): production/consumption edges drive the flow,
  secondary arcs are curved and never influence ranks;
* **orthogonal** (`use_orthogonal_style = true`):
  a classic-orthogonal-like arrangement.  For **flat** graphs the crate's
  `orthogonal::layout_classic` is tried first (with the SBGN distances) and
  its result is accepted only when it is structurally clean, fully routed and
  orthogonally clean; otherwise (and for grouped graphs, which `layout_classic`
  does not support) the recursive layered fallback is used with **all** edges
  and `Bfs` layering, producing fully orthogonal routes.

### 3.1 Glyph classification

* A node is a **process** if its `style` contains `sbgn.process` (case
  insensitive).  If no process style exists *and* the graph has no SBGN styles
  at all, a structural fallback marks nodes with both incoming and outgoing
  edges and a branching degree (`in>=2 || out>=2`) as processes; if none
  qualify, all nodes with in/out edges are processes.
* Every other node is a species-like entity (macromolecule, simple chemical,
  phenotype, operator, empty set, submap, …).  Group nodes are handled by the
  hierarchy, not by the glyph classifier.
* **Primary (production/consumption)** edges: edges touching a process.
  In the SBGN notation, production arcs have a `delta` head (directed), while
  consumption arcs have no arrowhead (undirected); catalysis / stimulation /
  modulation arcs from a species into a process have an arrowhead
  (`white_circle`, `white_delta`, `white_diamond`, …).  Therefore:
  * if the graph contains any undirected edge: process→species (and
    process→process) edges are primary; a species→process edge is primary
    only when it is **undirected** (no arrowhead, consumption), and a
    directed incoming edge is secondary;
  * if every edge is directed (generic test graph without arrow information):
    every process-adjacent edge is primary, so `species → process → species`
    still alternates layers.
  * edges with no process endpoint are always secondary.
* Secondary arcs are the catalysis/regulation/other edges.  They are excluded
  from layer assignment, crossing minimisation and the recursive item graph;
  they are routed afterwards and (in the default style) drawn as smooth curves.

### 3.2 Recursive cluster layout

SBGN owns its hierarchy (`uses_custom_hierarchy`); groups are processed
bottom-up:

1. For a container `g`, if `fix_content_of_complexes` is on and `g` is
   complex-like (style contains `sbgn.complex`, or none of its descendants is
   a process), its content is **disconnected** (no edge has both endpoints
   inside `g`) and the current content is already overlap-free, the content
   keeps its current relative positions, `g` is resized around it and
   re-centred on the local origin.  Nothing inside is re-arranged.  (If the
   content currently overlaps itself the option is ignored and the complex is
   laid out normally so the result stays structurally valid.)
2. Otherwise each child container is arranged first.  After that, children are
   items; primary edges are collapsed onto the direct children of this
   container at their lowest common ancestor: every primary edge whose
   endpoints map to two different direct children becomes an edge of a
   temporary item graph.
3. The temporary graph is laid out with the layered engine (no
   grouping/sketch; node gap = `minimum_node_distance`, layer gap =
   `options.layer_distance`, optimal ranking, dummy vertices, crossing
   minimisation, isotonic placement, component packing).
4. Items move into place (containers translate their whole subtree).
5. The container is resized to `bounds(children).expand_by(group_insets) + 1`
   padding and re-centred at the local origin; the parent level then sees it
   as one fixed-size item.  Group labels are not resized.

This guarantees:

* every group rectangle encloses all its descendants (strictly, with its
  `group_insets` plus 1 px rounding margin),
* nested groups are laid out before their parents, so containment is
  recursive,
* unrelated nodes/groups never overlap (the parent level treats each group
  as one non-overlapping item),
* a complex's content stays together (it is one item at the parent level),
* cross-boundary edges are collapsed to the group at the LCA level, and edges
  that attach to a group as a glyph use the group rectangle as their endpoint.

`fix_content_of_complexes` only takes effect for disconnected complex-like
content; a connected complex (or a compartment containing processes) is laid
out normally.

### 3.3 Global obstacle-avoiding routing

After arrangement, **all** edges are routed on the final grouped geometry.
For each edge the obstacle set is every node rectangle except proper ancestors
of its endpoints (containers are allowed to be crossed by the edges of their
descendants; endpoints and descendants are obstacles so routes do not cut
through children of a group endpoint).

1. **Candidate ports.**  For each side of the source/target node three border
   points (at 25 %, 50 %, 75 % of the side) with an outward exit point at
   `clr` distance; `clr = clamp(0.25*minimum_node_distance, 3, 8)`.  Port cost
   prefers the side facing the other endpoint; primary edges prefer
   top/bottom ports; already-used ports cost extra.
2. **Fast L search.**  All source × target candidate pairs are tried with both
   L-shaped connections (`H then V`, `V then H`).  A connection is accepted
   only if both segments are clear of all obstacle interiors.  Cost = lengths
   + port costs + bend penalties + occupancy penalties.  Most primary edges
   are routed here.
3. **A\* on a per-edge Hanan-style grid.**  When no L route is clear, a grid
   is built from `obstacle.left-clr`, `right+clr`, `top-clr`, `bottom+clr`,
   the candidate exit coordinates and an outer frame.  A* expands
   `(grid vertex, incoming axis)` states with Manhattan heuristic to the
   target rectangle, bend penalty 14 and occupancy penalty 28.  A state cap
   (260 000 expansions) bounds the worst case.
4. **Occupancy.**  Segments already used by previous edges (quantised
   coordinates) are penalised so parallel edges and fans separate; ports used
   by an edge are penalised for the next one.
5. **Self loops** use a 4-point loop on the side with the most clearance
   (ignoring ancestors/descendants).

Routes are simplified (duplicate and collinear points removed).  Every route
starts and ends exactly on the endpoint node border; all segments are
axis-aligned.  Primary edges are always orthogonal.  When
`use_orthogonal_style` is false, secondary routes are rounded with sampled
quadratic Bézier corners (radius `0.6*clr`); if a rounded route would cut a
node the orthogonal guide is kept.  With `use_orthogonal_style = true`, every
route is kept orthogonal.

`minimum_node_distance` sets the layout spacing and the routing clearance;
`minimum_first_segment_length` / `minimum_last_segment_length` size the layer
gaps and the first/last straight segments (via the port exit stubs and the
layer margins).

### 3.4 Known limitations (SBGN)

* Role detection is structural + arrow-presence based because the graph model
  does not carry SBGN arc roles.  A `species → process` edge drawn with an
  arrowhead is treated as regulatory; a consumption arc is expected to be
  undirected (no arrowhead), as in a conventional SBGN process graph.  Graphs
  that mark every edge directed cannot distinguish consumption from catalysis
  and treat all process-adjacent edges as primary.
* Cross-boundary edges are collapsed at the LCA for arrangement, but the
  *inner* node position is not additionally constrained toward the boundary
  where the edge exits; the grid router connects the actual endpoints.
* Complex detection without a `sbgn.complex` style falls back to "all
  descendants are non-process"; a compartment that contains no process would
  be treated as complex-like for `fix_content_of_complexes`.
* `fix_content_of_complexes` preserves relative positions exactly; the outer
  group is resized/repositioned around them.
* A* uses the whole node bounding box (not rounded glyph shapes), so routes
  clear the rectangle of a glyph.
* The orthogonal style uses `orthogonal::layout_classic` only for flat
  graphs and only when its result passes the structural/orthogonal audits; a
  grouped graph uses the layered fallback.

---

## 4. Option mapping summary

### Hierarchical

| Option | Where used |
|---|---|
| `hierarchical.routing` | style post-processing (§1.7) |
| `hierarchical.layer_assignment` | §1.2 |
| `hierarchical.symmetric_placement` | symmetry centring pass (§1.5) |
| `hierarchical.layout_components_separately`, `component_arrangement` | §1.8 |
| `hierarchical.backloop_routing` | back edges are always routed around the side; the flag is accepted (no through-node back routing is ever produced) |
| `hierarchical.automatic_edge_grouping`, `automatic_bus_routing` | shared ports/tracks (§1.7) |
| `hierarchical.consider_edge_direction` | fixed vs flexible edges in cycle removal (§1.1) |
| `hierarchical.layer_alignment` | top/centre/bottom alignment inside a layer band (§1.6) |
| `hierarchical.min_first_segment_length`, `min_last_segment_length`, `min_edge_length`, `min_edge_distance` | gap/track/segment geometry (§1.6/§1.7) |
| `hierarchical.grid`, `grid_spacing` | grid snapping (§1.5/§1.6) |
| `hierarchical.from_sketch`, `incremental`, `selected_only` + `selected_nodes` | sketch layering/ordering and anchored incremental placement (§1.2/§1.9) |
| `hierarchical.straighten_chains` | aligned through the median/isotonic placement (no separate pass) |
| `hierarchical.consider_node_labels` | label extents in node slots (§1.5/§1.6) |
| `hierarchical.edge_labeling` | label positions on routes (§1.7) |
| `hierarchical.edge_label_model` | accepted; only `preferred_ratio` is used |
| `hierarchical.crossing_minimization_rounds`, `coordinate_iterations`, `randomization_rounds` | iteration budgets (§1.3/§1.5) |
| `node_distance`, `layer_distance`, `edge_distance`, `component_spacing`, `seed` | horizontal gap, layer gap, clearance, component gap, restart RNG |
| `selected_nodes` | BFS seeds / incremental anchors |

### Flowchart

`minimum_node_distance`, `minimum_edge_distance`,
`minimum_pool_distance` + `lane_insets` (component/"pool" gap),
`positive/negative_branch_label`,
`positive/negative_branch_direction`, `in_edge_grouping`,
`allow_flatwise_edges`; plus the hierarchical options listed in §2.4.
`lane_insets` widens the component ("pool") spacing; see §2.4.

### SBGN

| Option | Where used |
|---|---|
| `sbgn.use_orthogonal_style` | classic-orthogonal-like style (§3, §3.3) |
| `sbgn.minimum_node_distance` | layout item gap + routing clearance |
| `sbgn.minimum_first_segment_length`, `minimum_last_segment_length` | layer margins / first-last segment floor |
| `sbgn.fix_content_of_complexes` | §3.2 |
| `orientation` | handled by the dispatcher (SBGN honours orientation) |
| `layer_distance`, `component_spacing`, `seed` | layered fallback placement |

---

## 5. Guarantees checked by the test-suite

`tests/hierarchical_family.rs` asserts (44 tests, including deterministic
randomized sweeps):

* **Hierarchical** — layered DAG order and exact ranks; no overlaps; explicit
  routes for every edge; orthogonal audit clean (no non-orthogonal segment, no
  endpoint issue, no route/node crossing); node/layer distance minima;
  Top/Center/Bottom alignment; all four orientations (`flow_violations`
  empty); cycles get outside-routed back edges; self-loops and parallel edges
  are separate and border-anchored; empty/singleton/two-node graphs; all five
  layer-assignment policies, including a case where `Optimal` strictly beats
  `Topmost` in total edge length and BFS same-layer edges; from-sketch
  layering/ordering; incremental/selected-only stability and centroid
  preservation; Polyline / Octilinear / Curved validity and geometric
  properties; grid snapping; edge labeling; consider_node_labels; edge/bus
  grouping; symmetric diamond; every `ComponentStyle` packs components
  without overlap and without node/route crossing; determinism (byte-identical
  serialisation); a seeded 250-node / 500-edge DAG in < 2 s (measured ~100 ms
  in a debug build) with a clean orthogonal audit.
* **Flowchart** — positive branch below, negative branch flatwise to the
  side, positive aligned under the decision; direction options
  (WithTheFlow / LeftInFlow / RightInFlow / positive Flatwise) change the
  shape accordingly; `allow_flatwise_edges = false` removes flat edges;
  case-insensitive labels, custom labels and missing/label-free fallback;
  outdegree decision fallback; in-edge grouping Optimized vs None vs All;
  conflicting flatwise constraints fall back without error; empty/singleton
  and determinism; `ProblemSolving.graphml` (5 decisions, all No branches
  flatwise, all Yes branches down) and `StudentRegistration.graphml`.
* **Randomized sweeps** — seeded random graphs (up to 12 nodes, cycles,
  self-loops, parallel and undirected edges, random sizes/initial positions)
  under random routing styles, layer policies, alignments, grid/sketch/label
  options for Hierarchical; random flowchart graphs across all branch
  directions/label sets/in-edge-grouping/flatwise settings; random nested
  SBGN group trees with random styles, roles and edge directions.  Each run
  checks `Ok`, structural cleanliness, explicit routes, border endpoints,
  orthogonal-and-node-free routes (or octilinearity), containment and
  byte-identical re-runs.
* **SBGN** — species→process→species layer alternation; orthogonal primary
  routes and a curved catalysis route that does not force a rank; LTR
  orientation; style-less process fallback; nested compartment/complex
  containment (tolerance 0), no unrelated overlaps, all routes valid and
  node-free; nested complex content stays together; `fix_content_of_complexes`
  preserves disconnected content exactly and relaxes for connected content;
  orthogonal style for flat and grouped graphs; both real SBGN samples
  (containment, node-free routes, primary edges orthogonal and downward,
  secondary edges are the only curves); empty/singleton/self-loop and
  determinism.

## 6. Deliberate deviations / limitations (all layouts)

* Instead of network-simplex layer assignment and Brandes–Köpf alignment, the
  engine uses a local-improvement + isotonic-regression equivalent with the
  same structural guarantees (close-to-optimal total edge length, no
  overlaps, median alignment, symmetry).
* `backloop_routing = false` does not allow back edges through nodes; they
  still use side lanes (a through-node route would violate the no-crossing
  invariant).
* `straighten_chains` is realised by the median/isotonic placement rather than
  a separate chain-straightening stage.
* `automatic_bus_routing` is a shared-port/shared-track bus, not a full
  grid-component/bus layout.
* `edge_label_model` values (`Best`, `AsIs`, `CenterSlider`, …) are not
  distinguished; labels use their `preferred_ratio` and are offset off the
  line.  Integrated (space-reserving) edge labeling is not implemented —
  labels are placed after routing and may overlap in dense drawings.
* `fixed_nodes` is not interpreted by the hierarchical family (incremental
  selection is the supported way to keep nodes stable).
* Node labels only influence spacing when `consider_node_labels` is set.
* `maximal_duration` is ignored for determinism (iteration caps instead).
* Flowchart `lane_insets` and `minimum_pool_distance` only affect component
  ("pool") spacing; there are no pool/lane table nodes in the flat flowchart
  input.
* Routing styles `Organic` / `Bundled` fall back to `Curved`; `Straight` is a
  direct clipped segment and may cross nodes.
* SBGN role heuristics and the orthographic-style fallback are documented in
  §3.4.
