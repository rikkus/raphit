# Edge routing (8 entries)

Implementation: `crates/raphit/src/layouts/routing/`.
Tests: `crates/raphit/tests/routing.rs` (36 integration tests through
`apply_layout`).
Entry point: `routing::dispatch(kind, graph, options)`; called from
`apply_layout` for every `LayoutKind::Route*`.

All eight routers keep **all node geometry fixed** (centres, sizes, ids,
hierarchy, tables and node labels are never touched).  They rewrite
`Edge::route` for the processed edges and may place `EdgeLabel::position` when
`routing.place_edge_labels` is set.  Unprocessed edges and their labels are
byte-identical.

| Catalog entry | `LayoutKind` | Module |
|---|---|---|
| 12. Polyline Routing | `RoutePolyline` | `polyline.rs` |
| 13. Channel Routing | `RouteChannel` | `channel.rs` |
| 14. Bus Routing | `RouteBus` | `bus.rs` |
| 15. Orthogonal Routing | `RouteOrthogonal` | `orthogonal.rs` |
| 16. Organic Routing | `RouteOrganic` | `organic.rs` |
| 17. Straight-Line Routing | `RouteStraightLine` | `straight.rs` |
| 18. Edge Bundling | `RouteEdgeBundling` | `bundling.rs` |
| 19. Curved Routing | `RouteCurved` | `curved.rs` |

## Module map

| File | Responsibility |
|---|---|
| `mod.rs` | dispatch table |
| `common.rs` | scope/bus selection, effective distances, obstacle sets, clipping, self-loops, route cleanup, edge-label placement, low-level segment/rectangle predicates |
| `ports.rs` | endpoint port assignment (natural side, local-crossing ordering, port candidates, grid-aligned candidates) |
| `grid.rs` | coordinate grids, blocked masks, occupancy, connector generation, A* and channel pattern search |
| `orthogonal.rs` | orthogonal lattice router, attempt cascade, reroute pass, initial routes for organic, channel fallback |
| `channel.rs` | orthogonal channel decomposition/lane router (A* and pattern search) |
| `bus.rs` | bus grouping, trunk selection, U-shaped backbone routes, bus membership helper |
| `polyline.rs` | orthogonal/octilinear/curved polyline styles, waypoint routing, bus membership, rerouting |
| `organic.rs` | force-directed relaxation of an obstacle-free seed + spline sampling |
| `bundling.rs` | FDEB edge bundling |
| `curved.rs` | cubic-Bezier / Catmull-Rom smoothing stage |
| `smooth.rs` | arc-length resampling, cubic Bezier, centripetal Catmull-Rom, rounded corners, smoothing |
| `straight.rs` | clipped straight-line router |

## Scope and common option semantics

### Scope (`routing.scope`, top-level selection)

`options.selected_nodes` / `options.selected_edges` identify selection.

| Scope | Processed edges |
|---|---|
| `AllEdges` | every edge |
| `SelectedEdges` | edges in `selected_edges` |
| `EdgesAtSelectedNodes` | edges with a selected source or target |
| `BusesWithSelectedEdges` | all edges of every bus containing a selected edge |
| `BusesAdjacentSelectedNodes` | all edges of every bus adjacent to a selected node |

Bus-based scopes build bus membership with `routing.bus_membership`; an
undefined membership (`None`) behaves as one single bus for scope resolution
(matching this entry's default in the bus-style router).  A selected-only scope
with an empty selection processes **nothing** and leaves the graph
byte-identical.

### Effective distances

`Distances::from_options` derives the mandatory clearances:

* `min_node_distance` -- or `custom_node_distance` when
  `use_custom_node_distance` is set -- inflates every obstacle node.
* `min_edge_distance` is used as the effective edge clearance, with the
  top-level `LayoutOptions::edge_distance` acting as a floor.
* top-level `LayoutOptions::node_distance` widens the outer escape margin
  around the drawing (and is not allowed to shrink the node clearance).
* In grid mode the grid spacing plays the role of the minimum edge distance:
  lattice/channel lanes are `grid_spacing` apart and the paths are aligned to
  multiples of the spacing.
* `first_segment_length` / `last_segment_length` and
  `min_edge_to_endpoint_border_distance` define the requested border stub
  lengths.  A minimal stub (border distance, at least 2 units) is offered as a
  fallback whenever the requested stub would hit an obstacle; the option is
  honoured "where space allows".
* `options.seed` drives the organic lateral jitter and the edge iteration order
  inside each bundling iteration.  Everything is deterministic for a fixed
  seed.

`options.routing.consider_node_labels` adds the label rectangles of *unrelated*
obstacle nodes (inflated by half the node clearance) as routing obstacles in
the orthogonal family and the organic router.

### Obstacles and groups

Nodes are rectangular obstacles inflated by the node clearance.  For an edge:

* the source and target nodes are exempt (the route starts/ends on their
  borders);
* ancestor containers of an endpoint and descendants of an endpoint group are
  exempt, because the route has to enter/leave through them;
* every other node -- including unrelated group nodes -- is an obstacle.

This matches `validation::route_node_crossings`.  Unrelated group nodes are
normal obstacles; edges between nodes in the same group route inside the
group.  Disconnected graphs, isolated nodes and groups with no processed edges
are handled without special cases.

### Endpoints, self-loops, labels

* A processed edge always gets an explicit polyline (`route.len() >= 2`,
  finite).  First point lies on the source border and last point on the target
  border (all lattice-family ports and connectors are generated from exact
  border points; curved endpoints are anchored when an input polyline started
  at a node centre).
* Self-loops become small orthogonal loops around the node (all four
  rotations are tried; the first one clear of inflated obstacles wins).  The
  curved, organic and bundling routers smooth/round those loops.  Parallel
  self-loops receive progressively larger radii (slot index).
* Parallel edges receive distinct port candidates, so their routes are
  separated by at least the lattice spacing in the interior (the bus router may
  intentionally share trunks).
* Edge labels: when `routing.place_edge_labels` is set, each label of a
  processed edge is moved to `preferred_ratio` (arc length, clamped to 0..1) of
  the new route unless it already lies on the route (within 2 units), in which
  case its existing position is kept.  Otherwise labels are untouched.
* Unprocessed edges' routes and labels are never written.

## Shared lattice search (`grid.rs`)

### Coordinates, blocked masks

* `Coords` holds sorted `xs`/`ys`.  The free orthogonal router uses a uniform
  lattice; the channel router uses obstacle-free channel lane coordinates.
* `build_blocked(coords, obstacle_rects, with_diagonals)` marks vertices and
  horizontal/vertical lattice edges that enter the **open** interior of an
  inflated rectangle.  Touching a clearance boundary is legal.  For the
  octilinear mode it also builds diagonal-edge masks and applies a corner-cut
  rule (a diagonal may not cut through a cell whose adjacent orthogonal edge is
  blocked).
* The lattice spacing is chosen so adjacent parallel interior tracks are at
  least `min_edge_distance` apart.  Lattice cell count is capped (~60k); very
  wide coordinate ranges coarsen the spacing automatically (grid mode keeps
  multiples of `grid_spacing`).
* The lattice origin is snapped to a multiple of the spacing, so in grid mode
  all lattice vertices are on the `(0,0)`-anchored grid.

### Occupancy and crossing model

`Occupancy` stores an 8-bit direction mask per vertex (`occ`) plus diagonal
cell bits.  For every routed lattice segment the direction is set at both
ends.  While routing a new edge:

* sharing a lattice edge is forbidden (no collinear interior overlap);
* turning at a vertex used by another route is forbidden;
* going straight through a vertex used perpendicularly by another route is a
  proper **crossing** and costs `crossing_cost`; diagonal-diagonal crossings
  inside a lattice cell are likewise detected via the diagonal cell bits;
* start and goal vertices must be unoccupied, and a zero-move path may not
  retrace its source connector backwards;
* immediately reversing along the edge just used is forbidden (removes
  spurs).

The first and last segments leave the border perpendicular to the chosen side
and reach the first lattice vertex through a connector (an L-shape or, when
the port coordinate lies on a grid line, a straight segment).  Connectors are
validated against the obstacle rectangles.  Candidate connectors that reuse a
border port or overlap an existing connector collinearly are rejected.  Each
connector is annotated with its arrival direction; port/side offset penalties,
first/last segment lengths and grid-alignment penalties are part of its cost.

### Cost model

`CostModel::from_options` scales the option values to search costs (length is
in drawing units, one bend ~ 12 units by default):

* `bend_cost` -- per 90-degree direction change (also used for connector
  bends);
* `crossing_cost` -- per proper crossing;
* `node_overlap_cost` -- only used in soft fallback mode and for invalid
  connector penalties; normal search forbids blocked vertices outright;
* `prefer_center` (0..1) -- a small per-unit penalty proportional to distance
  from the straight centre line (centre-driven search; low values leave the
  route to the shortest/least occupied path);
* `optimization` (`balanced`, `minimize_bends`, `minimize_crossings`) scales
  the bend/crossing weights (bends x2.5 for `MinimizeBends`, crossings x3 for
  `MinimizeCrossings`, etc.);
* `octilinear_segment_length` penalises long diagonal segments in
  octilinear/polyline mode.

### Monotonic restrictions

`MonotonicRules::from_options` resolves `routing.monotonic` against the
endpoint centres:

* `Horizontal`: horizontal moves may only go source->target, and the route must
  start and end with a horizontal segment (source/target sides are restricted
  to the facing left/right side; if the horizontal span is zero the horizontal
  restriction and side requirement are relaxed rather than making the edge
  impossible).
* `Vertical`: symmetric.
* `Both`: both axes are direction-restricted; there is no start/end side
  requirement.
* `enforce_monotonic = false`: the strict monotonic attempt is tried first and,
  if no monotonic path exists, the router falls back to an unrestricted route.
* `enforce_monotonic = true`: if the hard monotonic search fails the router
  retries with soft obstacles, then without the start/end side requirement
  (still direction-monotonic), then ignoring occupancy / obstacles.  The final
  best-effort fallback is unrestricted, so a route is always produced.

### A* and attempt cascade

State = `(vertex, last_direction)` (8 directions; orthogonal mode only uses
N/E/S/W).  Heap key = `g + h`; `h` is Manhattan for orthogonal mode and
octile distance for octilinear mode.  Crossings, bends, diagonal cell
crossings, overlap penalties and centre preference are accumulated on each
transition.  Expansion is bounded (350k-450k popped states); a route is always
returned through the fallback ladder:

1. strict monotonic, hard obstacles (if a monotonic restriction is active);
2. unrestricted hard obstacles;
3. hard obstacles with occupancy ignored (free ports/lanes);
4. soft obstacles (node-overlap cost), occupancy respected;
5. soft with occupancy ignored;
6. soft with obstacles ignored;
7. `fallback_orthogonal_route`: an orthogonal best-effort path with border
   endpoints (may cross nodes only if every search failed).

Steps 3-6 keep hard obstacle avoidance ahead of any node overlap, so a crowded
graph never starts cutting through nodes merely because its occupancy is
dense.  Every attempt uses port/stub candidates tried in parallel by A* (the
cost of the connector is part of the initial state / goal cost, so port
choice, first/last segment lengths and side penalties are optimised jointly).

### Rerouting

* `reroute_crossing_edges` (orthogonal): after the first pass, up to 10
  processed edges with the highest crossing counts are retried against the
  occupancy of all other edges; a new route is accepted only when it reduces
  that edge's crossing count.
* `enable_rerouting` (polyline): for the orthogonal style it maps to the same
  crossing reroute pass; for octilinear/polyline it retries up to 6 crossed
  edges in the same way.  The runs are deterministic.

## 1. Orthogonal Routing (`route_orthogonal`)

* Uniform sparse lattice (`build_lattice_coords`): spacing is
  `grid_spacing` in grid mode, otherwise `max(min_edge_distance,
  edge_distance)` (at least 8), capped at ~60k cells.
* `PortAssignments` assigns each processed endpoint to its natural side
  (dominant axis towards the other endpoint).  With
  `local_crossing_minimization` the endpoints on each node side are sorted by
  the other endpoint's coordinate and given distinct port slots in that order;
  candidates include the assigned slot and its neighbours on the natural side
  and the centre slot of every other side.  Without local minimisation every
  side gets its centre slot.  With grid routing, grid-aligned tangent
  candidates are added and non-grid connectors carry a large penalty so bends
  land on grid lines whenever possible.
* Edge order is increasing straight-line length (ties by edge index);
  self-loops are routed first as small loops.
* Hard guarantee on normal inputs: every processed route is orthogonal, has
  border endpoints and avoids all inflated node rectangles.  Lattice occupancy
  forbids shared lattice edges and corner touching, so routes are separated by
  at least one lattice spacing in the interior wherever ports allow.
* Options: full `RoutingOptions` set described above, including
  `use_custom_node_distance` / `custom_node_distance`, `grid`,
  `grid_spacing`, `monotonic` / `enforce_monotonic`, `bend_cost`,
  `crossing_cost`, `node_overlap_cost`, `prefer_center`,
  `local_crossing_minimization`, `reroute_crossing_edges`,
  `consider_node_labels`, `first_segment_length`, `last_segment_length`,
  `min_edge_to_endpoint_border_distance`, `place_edge_labels`.
* Limitation: the search is lattice-based (not continuous); `prefer_center`
  is a small center-line attraction, not a full space-driven weighting;
  ports/connectors near a crowded node side can be closer than
  `min_edge_distance` when there is not enough side length.

## 2. Channel Routing (`route_channel`)

Genuine channel router, distinct from the free orthogonal lattice:

1. **Channel decomposition** (`build_channel_coords`): node rectangles
   inflated by the node clearance are projected onto the x and y axes, merged,
   and the gaps between merged projections become vertical/horizontal channels
   (plus outer channels around the bounding box).  Every lane coordinate lies
   in a gap free of node projections, so all channel vertices and lane
   segments are obstacle-free by construction.
2. **Lanes**: up to four parallel lanes per channel, spaced by at least the
   edge clearance; with grid routing only grid-multiple lanes are used.  Lane
   sets can be thinned automatically if the channel product would exceed the
   40k-cell cap.
3. **Port attachment**: endpoint ports are connected to the nearest channel
   lane through orthogonal connectors (validated against obstacles; the same
   connector machinery as the orthogonal router).
4. **Path finding**:
   * `channel_path_finding = HighQuality` -- A* over the channel grid using
     the shared cost model, occupancy and monotonic rules.
   * `channel_path_finding = HighPerformance` -- `pattern_search`: for the 16
     cheapest connector pairs it enumerates straight, L, Z (through every
     horizontal or vertical channel) and U (outer channel) patterns, evaluates
     their length, bends, crossings and occupancy conflicts exactly, and picks
     the cheapest conflict-free pattern.  If no pattern fits it falls back to
     A* (still on the channel graph).
5. **Fallback**: an edge that cannot be connected through channels falls back
   to `orthogonal::route_edge_fallback` (single-edge orthogonal lattice
   search).  If even the channel decomposition is empty the whole call falls
   back to the orthogonal router per edge.

Options: `scope`, `channel_path_finding`, `min_edge_distance`, `grid`,
`grid_spacing`, `bend_cost`, `crossing_cost`, `node_overlap_cost`,
`monotonic`/`enforce_monotonic`, `min_node_distance`/
`use_custom_node_distance`/`custom_node_distance`,
`consider_node_labels`, labels, first/last segment lengths.

Guarantees: processed routes are orthogonal, border endpoints, avoid nodes
(hard), and do not share channel lanes.  `Grid` mode places all bends on grid
lines.  High-performance mode uses the documented pattern approach; its routes
differ from high-quality A* output.  The channel router is not an alias of the
orthogonal router: its lane coordinates come from channel gaps and its search
graph is the channel intersection grid.

## 3. Bus Routing (`route_bus`)

1. **Bus membership**: `none` means a single bus for this entry;
   `single_bus`, `defined_by_color`, `defined_by_label` and
   `defined_by_connected_components` are supported.  Bus-based scopes select
   whole buses.
2. **Initial routes / fallback**: the orthogonal lattice router computes a
   robust A* route for every processed edge first.  These routes are kept for
   edges for which no valid bus route can be built.
3. **Backbone selection**: for each bus (group of >= `min_bus_connections`
   non-loop edges) candidate trunks are horizontal or vertical lanes in the
   free gaps between inflated node rows/columns (including outer channels).
   `preferred_segment_count` bounds how many parallel trunks may be selected;
   `min_segment_length` filters trunks whose branch attachment span is too
   short.  In grid mode trunks/branch ports must be grid coordinates.
4. **Routing**: every bus edge leaves its source with a short perpendicular
   branch from an ordered port on the trunk-facing side, travels along the
   trunk lane, and branches to the target border.  Branch ports on a node side
   are ordered by the other endpoint's coordinate.  Edges assigned to the same
   trunk overlap along the same horizontal/vertical lane wherever their
   intervals intersect, giving the shared "backbone" look.
   `crossing_cost` biases trunk selection against routes crossing other edges;
   `node_overlap_cost` is part of route validation (invalid routes rejected).
5. **Recombination / selection**: candidate lane plans are sorted by number of
   valid edges covered, then cost; up to `preferred_segment_count` lanes are
   chosen if each contributes at least `min_bus_connections` new edges.
   Edges not covered by a selected trunk fall back to their A* route.
6. **Validation**: a bus route is accepted only if it avoids all inflated node
   obstacles and does not collinearly overlap routes of edges outside the
   group.  (Within the group, trunk overlap is intentional.)

Options: `bus_membership` (default single bus for this entry), `scope`,
`preferred_segment_count`, `min_segment_length`, `min_bus_connections`,
`crossing_cost`, `min_node_distance`, `min_edge_distance`, `grid`,
`grid_spacing`, `node_overlap_cost`, `consider_node_labels`, labels.

Limitations: bus branches are straight perpendicular segments; if a branch is
blocked by an unrelated node the edge keeps its A* route (fallback), so on
irregular layouts a subset of edges may not share a trunk.  There is no
hub-forced common point: shared corridors are the intersections of edge
intervals along the same trunk lane.  `preferred_segment_count` is an upper
bound on selected parallel trunks, not a guarantee that all are used.

## 4. Polyline Routing (`route_polyline`)

`routing.polyline_routing` selects the style:

| Style | Algorithm |
|---|---|
| `Orthogonal` | shared orthogonal lattice router (`compute_orthogonal_routes`) |
| `Octilinear` | 8-direction A* over the uniform lattice |
| `Polyline` (default) | octilinear A* (orthogonal and 45-degree segments; merged bends) |
| `Curved` | orthogonal base routing then shared cubic-Bezier smoothing |

Octilinear A*:

* neighbours are the 8 directions (45-degree diagonals allowed); blocked
  masks include diagonals and the corner-cut rule;
* state/occupancy uses 8 direction bits; crossing handling matches the
  orthogonal search; diagonal-diagonal cell crossings are detected;
* heuristic is octile distance; cost includes bend, crossing, overlap
  (soft), centre preference and `octilinear_segment_length` penalty
  (`Prefer shorter diagonals`);
* output segments therefore have slopes 0, infinity, +1 or -1 only (tested).

All styles support `scope`, `optimization`, `monotonic`/`enforce_monotonic`,
minimum distances, first/last segment lengths, grid routing, monotonic
restrictions, `consider_node_labels`, `place_edge_labels` and
`enable_rerouting`.

Additional options:

* `route_through_existing_bends`: existing interior route points (captured
  before routing) are mandatory waypoints.  Each leg between waypoints is
  routed with A* on the same lattice; waypoints are attached through
  free-point L-connectors and therefore appear exactly in the result (in
  order).  Works for the orthogonal and octilinear/polyline styles.  Not
  meaningful for `Curved` (rounding would remove the bends), so it is ignored
  there.  Waypoint legs are routed independently (no occupancy bookkeeping
  between legs of the same edge), and monotonic restrictions are not enforced
  in waypoint mode.
* `route_only_necessary`: organic-only option (see below).
* `bus_membership` (`None`, `SingleBus`, `DefinedByColor`,
  `DefinedByLabel`): edges of the same bus are rerouted through the shared
  orthogonal bus backbone builder (`bus::try_bus_routes_for_group`), using the
  current routes of edges outside the group for collision checks.  Bus routes
  are orthogonal and therefore valid octilinear/polyline routes; in `Curved`
  style they are smoothed afterwards.  `None` means no bus routing.
* `enable_rerouting`: bounded crossing-based reroute pass (as described under
  "Rerouting").
* `route_through_existing_bends` waypoint routing ignores `consider_node_labels`
  for the waypoint connector segments.
* The `Polyline` style is the octilinear A* result with merged bends.  It does
  not introduce arbitrary-angle straight segments.

Fallback: if every octilinear attempt fails, the edge receives the orthogonal
best-effort fallback route (which is also a valid octilinear polyline).

## 5. Organic Routing (`route_organic`)

Force-directed per-edge routing, computed independently for each processed
edge:

1. **Feasible seed.**  If `use_existing_bends` is set and the edge already has
   an explicit route, that (border-anchored) polyline is used as the initial
   solution.  Otherwise the edge gets the obstacle-avoiding orthogonal A*
   route from `orthogonal::initial_routes`; a straight clipped route is the
   last fallback.  This makes the router work even in crowded graphs.
2. **Sampling.**  The seed is resampled to 8-36+ points (adaptive spacing,
   capped at 36).  Fixed endpoints remain the border points.  A tiny
   deterministic lateral jitter (`options.seed`) breaks exact symmetries.
3. **Relaxation** (42 iterations): each interior sample receives
   * a contraction force towards the straight chord (`0.075`),
   * a Laplacian smoothing force (`0.48`),
   * strong repulsion from node rectangles inflated by the minimum distance
     plus a safety pad, and a short-range repulsion when close to the pad.
   Samples inside inflated rectangles are projected out; adjacent segments are
   repaired by inserting pushed-out points.  Forces are bounded per iteration
   for stability.
4. **Smoothing and validation.**  A final light Laplacian pass with projection
   is followed by a centripetal Catmull-Rom spline (sampled, capped at 80
   points; nearly straight routes simplify to two points).  The result is
   validated against the **actual** inflated obstacle rectangles.  If the
   spline overshoots into a node, the relaxed samples are used; if those are
   still invalid the obstacle-free seed (or finally the straight clip) is
   kept.  Thus no unrelated-node crossing is produced whenever a feasible
   route exists.

`route_only_necessary`: if an edge's existing route (or its clipped straight
route) already stays clear of all inflated unrelated nodes and has valid
border endpoints, it is skipped unchanged (labels untouched).  Otherwise the
edge is rerouted.  The check uses the node clearance only (not edge-edge
distance).

`use_custom_node_distance`, `min_node_distance` and `min_edge_distance`:
organic uses the node clearance (`min_node_distance` or custom) as its
minimum node-edge distance.  `edge_distance`/`min_edge_distance` do not add
edge-edge repulsion in this router (nodes repel edges; edges do not repel each
other).  Self-loops become rounded loops.  `place_edge_labels` is honoured.

Limitations: this is a deterministic force relaxation (no stochastic
simulated annealing temperature schedule); very tight corridors can make the
smoothed curve invalid, in which case the seed route is returned (valid but
not organic-looking).  Edge-edge repulsion is not modelled.

## 6. Straight-Line Routing (`route_straight_line`)

Every processed non-loop edge becomes exactly the two-point clipped centre
line `clip_segment_to_rects(source.center, source.rect, target.center,
target.rect)`, discarding existing bends.  Self-loops become small loops.
Unprocessed edges and labels stay untouched; `place_edge_labels` is honoured
for processed edges.

## 7. Edge Bundling (`route_edge_bundling`)

Deterministic force-directed edge bundling (FDEB, Holten 2009):

1. Each processed non-loop edge is reduced to the straight line between its
   clipped border endpoints.  **Existing bends are ignored** and **no obstacle
   avoidance is attempted** (bundled routes may overlap nodes).
2. Each edge is sampled into N control points (`N = round(12 + 18*quality)`,
   12..30).
3. Pairwise compatibility = angle^2 * scale * position * length from the
   straight-line direction, length ratio, midpoint distance and length
   similarity; edges sharing an endpoint get a bonus.
4. For a bounded number of iterations (`round(14 + 30*quality)`, 14..46) each
   interior control point receives attraction from the corresponding control
   point of compatible edges (`sum compat * unit`), a Laplacian spring and a
   light chord pull.  Forces are clamped and applied simultaneously;
   endpoints remain the clipped border points.  `bundling_strength` (0..1)
   scales the step and weakens the spring: 0 reproduces straight lines, 1
   produces tight bundles.  `bundling_quality` controls sample count and
   iteration count.  `options.seed` shuffles edge processing order inside
   each iteration (deterministic for a fixed seed).
5. Control points are reparameterised by arc length, lightly smoothed and
   sampled with a centripetal Catmull-Rom spline into a smooth polyline; the
   first/last points are forced back onto the clipped border endpoints.
   Parallel edges (identical endpoints) stay identical and bundle exactly.
   Self-loops are rounded small loops and do not take part in the simulation.

Scope handling: only processed edges participate.  Unprocessed edges are
byte-identical.  `place_edge_labels` is honoured.

Limitations: pairwise compatibility is computed between straight chords (not
local tangents); attractions use corresponding sample indices (not nearest
point on the other polyline); this is a simplified FDEB variant.  Bundling is
allowed to overlap nodes and other edges.

## 8. Curved Routing (`route_curved`)

Post-processing stage: takes the existing polyline route (or a clipped
straight route when the edge has none), anchors its endpoints to the source /
target borders if they were not on them, and replaces the polyline with cubic
Bezier splines sampled back into a polyline.

* `curve_connection = Default`: every interior bend is rounded with a cubic
  Bezier arc.  The tangent at the border follows the original first/last
  segment (the "port and first/last segment" are kept); straight parts remain.
* `curve_connection = Organic`: a centripetal Catmull-Rom spline is fitted
  through all route points with chord-based end tangents, giving a straighter,
  more organic start/end instead of following the first/last segment.
* `smoothness` (0..1): fraction of the adjacent segments consumed by corner
  rounding (and sample density for the spline).
* `curve_tension` (0..1): cubic Bezier handle length (higher = rounder /
  tighter turn).
* `u_turn_symmetry` (0..1): for turns sharper than ~148 degrees the two
  rounding radii are blended toward their average, making hairpin turns
  symmetric.  (Ignored by the `Organic` Catmull-Rom spline.)
* `smoothness`, tension and symmetry are applied to the Default style.  The
  organic connection uses tension to blend the spline toward the chord.

No obstacle avoidance is performed -- the corridor of the input polyline is
kept, except that the sampled curve is not allowed to leave the original
polyline's endpoints.  Self-loops are smoothed like any other route; edges
without an explicit route get a clipped straight two-point route.  Endpoints
stay exactly on the borders.  `place_edge_labels` places labels on the new
smoothed route.

Limitations: Bezier rounding may cut corners relative to the original
polyline (intended); no obstacle/label avoidance; `route_through_existing_bends`
is ignored; `u_turn_symmetry` only affects the Default connection style.

## Performance notes (debug builds, 2026-12 test run)

Measured on the repository machine (`cargo test -p raphit --test routing`,
debug profile):

* 120 nodes / 130 edges, `route_orthogonal`: ~2.5 s, clean audit
  (lattice ~8-15k vertices, spacing 15, expansion cap per edge 450k states).
* 60 nodes / 70 edges: `route_polyline` (octilinear) ~1.6 s,
  `route_channel` ~0.6 s, `route_bus` ~0.8 s, `route_organic` ~0.8 s,
  `route_edge_bundling` ~0.1 s; all clean where required.
* 260 nodes / 260 edges, `route_orthogonal`: ~10 s, clean audit (lattice
  coarsened automatically to stay under 60k cells).
* Full routing test suite: 36 tests, ~4.3 s.

Design choices that keep this bounded:

* sparse coordinate grids (lattice cells capped at 60k; channel grid at 40k);
* occupancy masks make neighbour checks O(1);
* A* expansion caps per edge with the hard/empty-occupancy/soft fallback
  ladder (A* finds a route early for most edges);
* bundling uses same-index attraction (O(E^2 * N) per iteration, not
  O(E^2 * N^2));
* organic relaxes at most 36 samples for 42 iterations with bbox-filtered
  obstacles and caps cached output points;
* channel high-performance pattern search trims connector pairs to 16 and
  enumerates O(Nx+Ny) patterns;
* rerouting is bounded (<=10 orthogonal / <=6 octilinear edges) and only runs
  when enabled.

## Guarantees and known limitations (summary)

Guaranteed for normal inputs:

* nodes never move; unprocessed edges/labels are byte-identical;
* processed edges get full explicit finite routes with border endpoints;
* orthogonal entries: all segments axis-aligned, no unrelated-node crossings,
  no shared collinear interior segments (bus trunk overlap excepted);
* octilinear/polyline: only slopes 0 / infinity / +-1, no node crossings;
* organic: no unrelated-node crossings (min distance honoured where a feasible
  relaxed route exists);
* straight: exact clipped centre lines;
* curved: cubic smoothing, endpoints on borders;
* deterministic for the same graph + options (seed included);
* empty graph / no edges / singleton / self-loop / parallel-edge /
  disconnected inputs never panic and return `Ok(())`.

Known limitations:

* the routers are Raphit's own cost-model approximations rather than exact
  reproductions; the cost model scales option values and `prefer_center` is a
  light attraction heuristic;
* lattice/channel routing is discrete; connectors near crowded node sides can
  be closer than `min_edge_distance` when there is no room;
* bus construction falls back per edge when a straight branch is blocked; not
  every edge in a bus necessarily shares a corridor on irregular layouts;
* organic has no edge-edge repulsion and falls back to its seed in extremely
  tight corridors;
* FDEB is simplified (pairwise straight-chord compatibility, same-index
  attraction) and intentionally does not avoid nodes;
* curve routing intentionally has no obstacle avoidance;
* `route_through_existing_bends` runs waypoint legs independently and ignores
  monotonic restrictions;
* `consider_node_labels` only adds labels of unrelated obstacle nodes;
* `enable_rerouting` is a bounded crossing-based pass, not a full global
  optimizer.
