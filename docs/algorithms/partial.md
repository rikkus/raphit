# Partial Layout (`partial`)

Catalog entry 21. Implementation: `crates/raphit/src/layouts/partial.rs`.

## Pipeline

1. **Selection**
   * `partial.criteria = Selection` uses `LayoutOptions::selected_nodes`.
   * `partial.criteria = ElementColor` selects nodes whose normalized fill color
     equals `partial.criteria_color`. If no color is given, the color of the
     first selected node is used as fallback.
   * Selecting a group selects its descendants (the group itself stays a
     container). `LayoutOptions::fixed_nodes` and their descendants are always
     removed from the movable set.
   * A selection containing only group containers is expanded to its leaf
     descendants; groups themselves are never treated as movable leaf blocks.
2. **Units** (`partial.placement_strategy`)
   * `EachNodeSeparately` — one unit per movable node.
   * `ConnectedNodesAsUnit` — weakly connected components of the subgraph
     induced by the movable nodes (paths through fixed nodes do not join
     units).
   * `AllNodesAsUnit` — every selected node in one unit.
   * `Clustering` — Girvan–Newman style edge-betweenness clustering on the
     movable-induced graph. Brandes betweenness is recomputed, the highest
     score edge is removed and components are tracked until about
     `ceil(sqrt(n/2))` clusters exist (capped at `n`). If no split is found,
     connected components are used.
3. **Unit internal layout** (`partial.unit_layout`)
   * `Hierarchical`, `Organic`, `Circular` and `Orthogonal` build a temporary
     flat graph containing only that unit's nodes and internal edges and call
     the corresponding implementation through `apply_layout` with a neutral
     option clone (no selection, no fixed anchors, requested orientation).
     The returned drawing is translated so its bounding-box center is the
     origin.
   * `AsIs` keeps the unit's current relative positions.
   * If a unit's internal layout returns an error, its original relative
     positions are used (the unit can still be placed rigidly); this keeps
     partial layout robust for unusual unit graphs.
4. **Unit placement**
   * **Anchor**
     * `CloseToInitialPosition`: the original bounding-box center of the unit.
     * `CloseToNeighbors`: mean of the fixed neighbours' centers. If
       `consider_edge_direction` is true, >1 boundary edge and an orientation
       is known, the anchor is placed beyond the neighbour's border along the
       flow axis: fixed → unit places the unit *after* the fixed node (below
       for TTB, right for LTR, …), unit → fixed places it *before*.
     * Orientation resolution: `partial.orientation` if explicit; `AutoDetect`
       estimates the dominant direction of fixed nodes' edge routes (falling
       back to center deltas) and returns TTB/BTT/LTR/RTL only when one axis
       clearly dominates; `None` disables directional anchoring.
   * **Alignment** (`align_nodes`): additional candidate anchors align the
     unit's center, its top/left, bottom/right edges with nearby fixed
     neighbours' center or sides. Candidates are deduplicated implicitly by
     cost.
   * **Collision-free search**: around every candidate anchor the algorithm
     searches deterministic 16-direction rings (step = `max(minimal_node_distance,
     12)`) for the nearest/lowest-cost translation whose unit bounding box
     does not overlap any fixed node rectangle inflated by
     `minimal_node_distance` or any previously placed unit. Units with more
     fixed neighbours are placed first (ties: larger area, then node index).
     The cost is distance from the anchor + a small original-position term +
     neighbour proximity + direction penalties, so the result stays close to
     the preferred target while respecting orientation.
   * Units are rigid blocks: their internal relative offsets are preserved
     exactly during placement.
5. **Groups**: all nodes that cannot move (except ancestor containers of
   selected nodes) are obstacles. After placement, ancestor group rectangles
   of moved nodes are recomputed bottom-up from their children plus
   `group_insets`, preserving containment. Those containers can therefore
   change size/center; all non-selected leaf nodes stay exactly fixed. This is
   deliberately best-effort: partial layout of selected leaves across group
   boundaries is not a full recursive group layout.
6. **Edge routing**
   * Target edges are all edges touching a movable node plus explicitly
     selected edges (`options.selected_edges`). Other edges — including their
     routes and labels — are left byte-identical.
   * `partial.edge_routing`: `StraightLine`, `Orthogonal`, `Polyline`,
     `Organic` call the corresponding router with `RoutingScope::SelectedEdges`
     and the target edge list. `AutoDetect` treats the graph as orthogonal when
     at least 85 % of the existing explicit route segments are axis-aligned,
     otherwise straight-line.
   * If the shared router fails for unexpected input, a deterministic clipped
     straight route (or a small orthogonal self-loop) is used, so the partial
     entry still returns a valid drawing.
   * Routed edge labels lose stale absolute positions (`position = None`) so
     exporters derive a midpoint location from the new route.

## Options

| Option | Default | Effect |
|---|---|---|
| `criteria` | `Selection` | selection source |
| `criteria_color` | `None` | for `ElementColor` |
| `placement_strategy` | `ConnectedNodesAsUnit` | unit construction |
| `unit_layout` | `Hierarchical` | internal unit arrangement |
| `preferred_placement` | `CloseToNeighbors` | anchor target |
| `minimal_node_distance` | `30` | gap to obstacles and between units |
| `orientation` | `AutoDetect` | flow direction for anchoring / unit layout |
| `align_nodes` | `true` | alignment anchors |
| `consider_edge_direction` | `false` | direction-sensitive anchor and penalty |
| `edge_routing` | `AutoDetect` | post-routing style |

`LayoutOptions::fixed_nodes` is always respected. `selected_edges` is honoured
even when no node is selected (selected edges alone are rerouted).

## Guarantees / tests

Tests (`crates/raphit/tests/partial.rs` and module unit tests) verify:

* Every fixed leaf node keeps its exact center; unrelated edges keep their
  exact route and edge labels.
* Selected units move, do not overlap fixed nodes or other units and preserve
  their internal relative offsets (AsIs test).
* Connected cluster, each-node, all-as-unit and clustering strategies all
  produce structurally clean graphs.
* TTB/BTT/LTR/RTL orientation places a selected successor on the expected side
  of its fixed predecessor.
* `CloseToNeighbors` ends up closer to a fixed neighbour than
  `CloseToInitialPosition` when the initial position was far away.
* Element-color selection moves only nodes of that color.
* No selection is a byte-identical no-op.
* Explicit edge selection and AutoDetect routing: selected edge routes are
  orthogonal/straight as expected; unselected routes are unchanged.
* The selected cluster of
  `testdata/graphml/examples/layout/hierarchical1.graphml` and a grouped graph
  keep containment and structural validity.
* Deterministic reruns; empty graphs.

## Known limitations

* Group handling is best-effort as described above; a selected group's
  container can be resized and moved, and partial selection across groups is
  not a fully recursive group-layout problem. Non-selected leaf nodes are
  never moved, but a non-selected container ancestor can grow.
* Units are placed one at a time with a greedy search; there is no global
  simulated annealing of unit positions. For very large selections this can
  produce larger gaps than more advanced placement strategies.
* `Clustering` uses unweighted edge betweenness (ignoring existing routes and
  edge thickness); it is a practical clustering heuristic.
* `AutoDetect` orientation infers from fixed edges; graphs with no fixed edges
  get `None` (no directional preference).
* Internal unit layouts operate on temporary flat graphs, so unit-internal
  nested groups are not preserved as clusters (groups are outside the movable
  leaf set).
