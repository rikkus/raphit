# Table / swimlane / tabular / BPMN layouts

This document describes the four table and domain catalog entries implemented
by the table family:

| Catalog entry | Rust id | module | tests |
|---|---|---|---|
| 24. Hierarchical Swimlanes | `swimlane_hierarchic` | `layouts::swimlane::layout_hierarchic` | `tests/tables_bpmn.rs` |
| 25. Organic Swimlanes | `swimlane_organic` | `layouts::swimlane::layout_organic` | `tests/tables_bpmn.rs` |
| 26. Tabular | `tabular` | `layouts::tabular::layout` | `tests/tables_bpmn.rs` |
| 28. BPMN | `bpmn` | `layouts::bpmn::layout` | `tests/tables_bpmn.rs` |

Owned source files: `crates/raphit/src/layouts/swimlane.rs`,
`tabular.rs`, `bpmn.rs`, `crates/raphit/tests/tables_bpmn.rs`.
No core file is modified; the modules only use the public/crate data model
(`Graph`, `Node`, `Edge`, `Table`, `Band`, `Insets`, `Rect`) and the shared
`validation`, `orientation` and `rng` modules.

---

## 1. Table representation and invariants

`Graph::tables` holds a `Table` per `TableNode`:

* `Table::node` – index of the owner group node,
* `Table::rows` / `Table::columns` – flattened `Band`s (id, size, min_size,
  inset), in top-to-bottom / left-to-right order,
* `Table::insets` – table header/insets around the band grid,
* `Node::table`, `Node::row`, `Node::column` – the owner and every descendant
  are tagged by the GraphML reader (cell membership is inferred from the
  original geometry and band proportions).

In both swimlane layouts and BPMN, **only top-level table nodes create placement
constraints** (`table.node` has `parent == None`).  A
table nested inside a group, or a table inside another table, is an ordinary
group: its row/column metadata is ignored and its children are laid out like
any other group content.

The family keeps the following invariants (asserted by the tests for every
table sample and every orientation):

1. `sum(row sizes) == table.height - table.insets.vertical()` (when the table
   has rows) and `sum(column sizes) == table.width - table.insets.horizontal()`
   (when it has columns).  This makes the band grid tile the table interior
   exactly, so both `sum` and proportional interpretations agree.
2. Every **leaf** node (`direct_children(node).is_empty()`) stays inside its
   original row band and column band; `Node::row`, `Node::column` and
   `Node::table` are never rewritten.
3. Group containers are **derived**: their rectangle is recomputed bottom-up
   as the bounding box of their direct children expanded by `group_insets`.
   They always enclose their children; a group spanning rows/columns keeps the
   cells of its descendants.
4. Unrelated nodes never overlap (except of course when the user explicitly
   asks for `allow_overlaps = true` in the organic layout).
5. Table owners enclose every member node; top-level tables are placed apart.

### 1.1 Insets and cell content rectangles

The content rectangle of a cell at layer `l` (a row band) and lane `c` (a
column band) is

```
x0 = lane.x0 + lane.inset.left  + layer.inset.left  + pad
x1 = lane.x1 - lane.inset.right - layer.inset.right - pad
y0 = layer.y0 + layer.inset.top  + lane.inset.top  + pad
y1 = layer.y1 - layer.inset.bottom - lane.inset.bottom - pad
```

`pad` starts at `SwimlaneOptions::min_insets` (or BPMN's
`lane_border_inset`) and is raised to at least the largest group inset of the
table, so derived group boxes fit their reserved space.  All four band insets
are honoured: in the repository samples row insets model row/lane headers and
column insets model column headers.  Node sizes and `consider_node_labels` use
the union of the node rectangle and its labels (`effective_extent`); the union
box is centred in its slot/content rectangle and the node centre is offset
accordingly.

### 1.2 Generic grid engine (`place_grid` / `place_grid_with_repair`)

`swimlane.rs` contains a reusable engine used by the hierarchic swimlane
layout (and by the organic layout for tables that contain a group):

* **Layers and lanes.**  A `GridSpec` supplies vertical `layers` (row bands, or
  BPMN flow layers inside a row) and horizontal `lanes` (column bands).  Every
  placement leaf is assigned to one `(layer, lane)` cell plus an ordering hint.
* **Group spans and ordering bias.**  For each direct item of the table owner
  (leaf or group) the engine computes the layer/lane span of its leaf
  descendants.  Leaves belonging to a multi-cell group are ordered *after*
  single-cell leaves (`align = 1`), and:
  * leaves aligned to the same slot across rows make a row-spanning group's box
    contiguous vertically;
  * a lane-spanning group's leaf in its leftmost lane gets a large positive
    sort bias (so it is the last slot of that lane) and its leaf in the
    rightmost lane gets a large negative bias (first slot);
  * the base padding is at least the group insets, so the derived box cannot
    spill into neighbouring cells.
* **Barycenter ordering.**  When `reorder` is true the engine performs three
  sweeps of barycenter ordering (undirected adjacency among placement leaves);
  ordering keys are `(bias, align, item order, barycenter, initial order)`.
  Ties are always broken by node index, so the result is deterministic.
* **Sizing.**  Layer sizes are `max(base, max node extent height + insets +
  2*pad)`; lane sizes are `sum(slot widths) + insets`, where `slot width =
  max extent width in that slot + 2*pad`.  With `compact = true` the base is
  the band's `min_size`; with `compact = false` the incoming `size` is kept as
  a lower bound as well (used by `compact_swimlanes = false`).
  `allow_overlaps = true` collapses all leaves of a cell onto one slot.
* **Placement.**  Leaves are placed in their slot/content rectangle; group
  containers are recomputed bottom-up; the table node is resized to
  `insets + sum(layer/lane sizes)`.
* **Repair.**  If an unrelated pair inside the table overlaps (only possible
  for a derived group box in a pathological span), the engine retries with a
  growing `pad` (`pad = pad*1.4 + 4` for the first attempts, then
  `pad*1.7 + 8`, at most 14 attempts).  Most layouts succeed on the first
  attempt.
* The caller maps the returned layer/lane sizes back to the table's row/column
  bands (for BPMN, a row size is the sum of its flow layers).

### 1.3 Orientation

`SwimlaneHierarchic` and `SwimlaneOrganic` are **not** centrally rotated (they
are in `LayoutKind::uses_custom_hierarchy` and not in `honors_orientation`).
They read `options.orientation` themselves and use the shared
`orientation::to_canonical` / `from_canonical` transforms for the whole
drawing, so all four orientations work:

* TopToBottom: canonical mapping is the identity.
* BottomToTop: rows are mirrored on screen (flow goes bottom-to-top).
* LeftToRight: axes are transposed (columns become layers, rows lanes); the
  layout becomes a vertical line of equal-width tables.
* RightToLeft: transposed + mirrored (columns become layers, rows lanes,
  columns reversed on screen so flow goes right-to-left).

Tables are always placed in a horizontal line (equal height) in canonical
coordinates, which becomes a vertical line (equal width) for LTR/RTL.

**RightToLeft inset compensation.**  `orientation::to_canonical` maps horizontal
insets as a plain transpose (`top <-> left`, `bottom <-> right`).  That is
correct for LTR, but RTL also mirrors x and needs `canonical top = physical
right`, `canonical left = physical top`, `canonical bottom = physical left`,
`canonical right = physical bottom`.  Without compensation the pool/table
header inset would land on the wrong side and cell content would not fit its
band.  The swimlane module snapshots all table/band/group insets, applies the
explicit RTL reflection after `to_canonical`, lays out, and restores the
original physical inset metadata after `from_canonical`.  The same helper is
used by `bpmn::layout` if an explicit RTL orientation is requested.

BPMN accepts Automatic / TopToBottom / LeftToRight and also BottomToTop /
RightToLeft through the same canonical route.

---

## 2. Hierarchical Swimlanes (`swimlane_hierarchic`)

`layouts::swimlane::layout_hierarchic`.

### 2.1 Table-constrained layout

For a top-level table, in canonical coordinates:

* **both rows and columns** – rows are the primary layers (vertical bands) and
  columns are lateral lanes.  A node stays in its `(row, column)` cell; nodes
  sharing a cell are placed side by side in ordered sub-slots.
* **rows only** – rows are the layers.  The lateral position is a hierarchical
  rank computed from the directed edge structure of the table's leaves
  (`LayerAssignment`: longest path for Optimal/Topmost/TightTree, BFS for Bfs,
  sketch clustering for FromSketch / `from_sketch = true`); each rank becomes a
  synthetic lane, so nodes of the same rank align across rows.
* **columns only** – columns are the lanes and the vertical rank is computed
  from the edge structure (the same rank policies); rank bands are synthetic
  layers.
* **no rows and no columns** – one fallback grid cell; nodes become slots.

Rows keep their relative order and band ids; nodes never leave their row or
column.  A group inside the table is a derived container as described in
§1.2; its own `row`/`column` metadata is left untouched but its box may span
several cells when its children do
(`testdata/graphml/examples/bpmn/lanes_segment.graphml` is a repository example:
a subprocess group spans two rows).

After the per-table layout, all top-level tables are equalised to the same
height (canonical) by growing the last layer of shorter tables and re-placing
that table; they are then placed left to right with
`max(min_node_distance, 30)` spacing, top aligned.

### 2.2 Nodes outside tables and grouped fallback

* Free nodes (top-level nodes that are not table owners or table members) are
  laid out by the local layered fallback and placed below the leftmost table,
  left aligned (`tables_bottom + gap`).
* If the graph contains no top-level table, the whole graph uses the local
  layered fallback: recursive groups (bottom-up), DFS cycle breaking, layer
  assignment (`Topmost` longest path, `Bfs` shortest path, `FromSketch` /
  `from_sketch` sketch clustering with forward-edge enforcement, `Optimal` /
  `TightTree` approximated by longest path), five barycenter sweeps, centred
  layer widths and `node_distance` / `layer_distance` gaps.  Group boxes are
  recomputed after each level.

### 2.3 Options

* `orientation` – all four (see §1.3); handled locally.
* `layer_assignment` – synthetic ranks (rows-only / columns-only) and the
  local fallback.
* `routing` – `Orthogonal` (A* router), `Straight` (two-point clipped
  segments), `Polyline`/`Octilinear`/`Curved`/... use the obstacle-avoiding
  orthogonal polyline (no true diagonal/curved shape; documented limitation).
* `min_insets` – base cell padding.
* `compact_swimlanes` – when false incoming band `size`s are lower bounds, when
  true bands shrink to content (+ `min_size`).
* `from_sketch` – initial x order within cells; sketch clustering for the
  ranks; sketch layer seeds + forward-edge enforcement in the fallback.
* `consider_node_labels` – labels grow slots/cells (`effective_extent`).
* `allow_overlaps` – collapses same-cell leaves onto one slot (off by default).
* `selected_only` – accepted; the swimlane layouts are global grid layouts, so
  the selection is not used to pin nodes (documented best-effort limitation).
  Selected nodes are still laid out normally.

---

## 3. Organic Swimlanes (`swimlane_organic`)

`layouts::swimlane::layout_organic`.

### 3.1 Table sizing

The same table model and cell content rectangles are used.  Before the
simulation the bands are sized from **packing requirements**:

* both rows and columns: a cell with `k` leaves gets a `ceil(sqrt(k))` column ×
  `ceil(k/cols)` row sub-grid; cell width/height are `k_cols*max_w +
  (k_cols-1)*min_node_distance`, etc.;
* rows-only: one synthetic lane; each row cell packs its nodes in a single
  horizontal packing line (`k` columns × 1 row);
* columns-only: one synthetic layer; each column cell packs its nodes in a
  single vertical line (1 × `k`).

Layer sizes are the maximum over the cells in the row; lane sizes the maximum
over the cells in the column.  `compact_swimlanes = true` uses `min_size` as
the base, false keeps the incoming band sizes.  `allow_overlaps = true` sizes a
cell for the largest single node only (cells may become smaller).

### 3.2 Force-directed simulation

* Deterministic initialisation: nodes are seeded on the sub-grid of their cell
  (`Rng::for_domain(seed, domain ^ table_index)` jitter); `from_sketch` keeps
  the original positions clamped into the cell.
* `SwimlaneOptions::iterations` (0..2000) steps of a Fruchterman–Reingold-like
  simulation with a decreasing temperature cap:
  * repulsion between nodes **inside the same cell** (`0.5*k²/d`),
  * spring attraction on every edge between table leaves (all edge kinds), with
    desired centre distance `preferred_edge_length + average node half sizes`,
  * weak gravity towards the cell centre,
  * optional natural-cluster / node-type attraction: when
    `OrganicOptions::natural_clustering` is enabled and `LayoutOptions::node_types`
    assigns a key (colour or first label), nodes sharing a key are also pulled
    weakly towards their type centroid (a no-op with `NodeTypePolicy::None`),
  * every node centre is clamped to its cell content rectangle every step.
  Cross-cell edges attract nodes towards shared cell borders automatically.
* After the simulation, per-cell pairwise overlap removal pushes overlapping
  nodes apart along the cheaper axis (margin = `min_node_distance`, up to 120
  passes).  If a cell still overlaps, a deterministic packed sub-grid fallback
  (ordered by the simulated positions) is used; the sizing guaranteed that
  this fits.
* `allow_overlaps = true` skips the overlap repair and the packing sizing.

A table containing a group container falls back to the table-constrained
hierarchic grid engine for that table, because a derived group box needs
reserved space; this guarantees containment and no unrelated overlaps.  All
other tables use the force layout.  The free (non-table) part uses recursive
force layout (`organic_level`: deterministic grid seed or sketch positions,
repulsion/attraction, overlap removal, group boxes bottom-up), independent of
the tables, placed below the table row.

### 3.3 Options

`orientation` (all four via §1.3), `min_insets`, `compact_swimlanes`,
`min_node_distance` (packing gap + overlap margin), `preferred_edge_length`
(spring rest length), `iterations`, `allow_overlaps`, `from_sketch`,
`consider_node_labels`, `routing`, `layer_assignment` (only used by the
hierarchical fallback for grouped tables / the non-table fallback does not use
ranks), plus `options.organic.natural_clustering` and `options.node_types` for
the weak type/cluster attraction.  Deterministic for a fixed seed.

---

## 4. Tabular (`tabular`)

`layouts::tabular::layout`.

### 4.1 Modes

| mode | grid |
|---|---|
| `AutoSize` | `columns = ceil(sqrt(n))`, `rows = ceil(n/columns)` (9 nodes → 3×3) |
| `SingleRow` | 1 × n |
| `SingleColumn` | n × 1 |
| `FixedSize` | given `row_count`/`column_count`; a zero count is derived from `n`; both zero → AutoSize; `rows*columns < n` → `InvalidTable` |
| `FromSketch` | rows = connected components of overlapping y intervals, columns = components of overlapping x intervals; sorted by median centre; collisions get the next free column of the row |
| `ExistingTable` | table rows/columns and node cell assignments from top-level table nodes |

Nodes are assigned to cells deterministically.  For non-sketch modes the
default assignment is row-major in **top-level item** order (`AutoSize`,
`SingleRow`, `SingleColumn`, `FixedSize`); `ExistingTable` uses `Node::row` /
`Node::column`.

### 4.2 Cell sizes, alignment, labels, insets

* `row height = max(min_row_height, max node extent height + 2*cell_inset)`;
  `column width = max(min_column_width, max node extent width + 2*cell_inset)`.
  Empty rows/columns still get their minimum size.
* With `consider_node_labels` the node bounding box is the union of the node
  and all its node-label rectangles (`extent_of`); labels are centred relative
  to the node as in the data model.
* Each node's union box is aligned inside the cell content rectangle
  (cell minus `cell_inset` on all sides): `HorizontalAlignment::{Left,Center,
  Right}` and `Alignment::{Top,Center,Bottom}`.  The node centre is offset by
  the union box's relative offset, so the label box is what gets aligned.
* `consider_edges` (not in `ExistingTable`, and not for `FromSketch`): a
  deterministic BFS ordering is tried as an alternative to the naive row-major
  ordering, then a pairwise-swap local search improves the total Manhattan
  distance of edges in grid coordinates (first-improvement, at most 16 passes,
  up to 96 nodes).  It selects whichever candidate has the lower cost.  On a
  scrambled path this reduces total edge length substantially (tested).
* All edge routes are cleared (`Edge::route = []`) and all absolute edge-label
  positions are reset to `None`: tabular layout only places nodes and resets
  all edge bends.
* Top-level **plain groups** are laid out recursively (near-square for nested
  levels), recompute their box from children + `group_insets`, then act as one
  cell item at the parent level.
* Graphs containing table nodes are rejected in every mode except
  `ExistingTable` with `InvalidTable`: rearranging the contents would
  invalidate the fixed cell membership.  (Deliberate choice: only
  `ExistingTable` preserves the fixed cell membership.)

### 4.3 `ExistingTable`

* Requires at least one top-level table node; a table with neither rows nor
  columns is invalid.  Every node must belong to a top-level table (via
  `Node::table` or descendant fallback); node-level group containers inside a
  table and nodes without the required row/column are rejected with
  `InvalidTable`.
* At most one node per cell is allowed (`(row, column)`; with rows-only the
  column is implicitly 0, with columns-only the row is implicitly 0).  A
  duplicate cell reports both node ids in the `InvalidTable` message.
* Band sizes are `max(band.min_size, node extent + 2*cell_inset + band insets)`;
  nodes are aligned within the cell content rectangle (band insets and
  `cell_inset` included) using the same alignment options.  Band sizes are
  written back; the table node is resized so `insets + bands` encloses the
  whole grid; multiple tables are placed left to right with
  `max(min_node_distance, 20)` spacing.
* Rows-only and columns-only tables are supported (implicit single column/row).
* All routes/label positions are reset here too.

---

## 5. BPMN (`bpmn`)

`layouts::bpmn::layout`.

### 5.1 Orientation

`automatic_orientation`:

* any pool table with more than one row (and no multi-column table) →
  **LeftToRight** (rows are lanes),
* any pool table with more than one column and a single row →
  **TopToBottom** (columns are lanes, as in
  `testdata/graphml/examples/bpmn/vertical_swimlanes.graphml`),
* matrix tables → side with more bands (rows ≥ columns → LTR),
* no tables (or single-cell tables) → aspect ratio of the existing drawing
  (`width > 1.05*height` → LTR, else TTB).

`automatic_orientation = false` uses `options.orientation` (TopToBottom by
default).  The chosen orientation is applied with the same canonical transform
as the swimlane layouts, including the RTL inset compensation.

### 5.2 Pools and flow layers (canonical coordinates, always TTB internally)

After the canonical transform **columns are lanes** and **rows are coarse
phases** (for LTR this is the physical "rows = lanes" view; for TTB the
physical columns are lanes).  For each pool table:

1. Sequence-flow edges are classified: directed solid edges inside the same
   pool.  Dotted or undirected edges are associations, dashed edges are message
   flows, and any solid edge between different pools is a message flow too.
2. Leaves are grouped by canonical row (phase).  Inside each row, sequence
   flows are mapped to local leaf indices, cycles are broken by DFS back edges,
   and `HierarchicalOptions::layer_assignment` assigns layers (longest path /
   BFS / FromSketch).  `UseDrawingAsSketch` uses sketch-layer seeds from the
   initial canonical y and enforces forward edges; non-sketch uses longest path
   by default.
3. BPMN artifacts / data objects that have no sequence flow inside the row are
   placed on the rounded average layer of their neighbours (including the leaf
   descendants of a neighbouring container such as a subprocess group).  This
   keeps dotted-association artifacts next to the activities they belong to.
4. Layers are flattened row by row into virtual layer bands inside the row;
   lane bands are the canonical table columns.  Row band insets become layer
   insets; column header insets are applied once at the top/bottom of the pool
   (not per flow layer) so pools stay compact.
5. The grid engine (§1.2) places the leaves: nodes stay in their original
   `(row, column)` cell, flow layers align nodes vertically, and same-cell nodes
   are ordered in sub-slots.  Row minimum sizes (`Band::min_size`, the
   default lane height) are honoured by giving any remainder to the row's
   last layer and re-running the grid engine.
6. Group subprocesses inside a pool are derived containers (bottom-up box +
   `group_insets`); a group spanning lanes gets the boundary-slot reservation
   described in §1.2.  `lanes_segment.graphml` exercises this path.
7. Pools are placed side by side in canonical coordinates with
   `minimum_pool_distance`; for LTR this becomes a vertical stack of pools.
   Free nodes (not in any pool) use the recursive layered fallback and are
   placed below the pools.

### 5.3 Table-less BPMN graphs and groups

When there are no top-level pools (`process_normal_flow`, `expanded_subprocess`,
`different_exception_flows`, the table-less showcase samples), the recursive
layered fallback lays out top-level leaves and groups:

* groups are laid out first (bottom-up, recursively);
* edges between different top-level items (including group→leaf and
  group→group) are the layering edges; sequence flows are used for layering,
  message/association edges do not affect ranks;
* DFS cycle breaking, layer assignment, barycenter sweeps, centred layers,
  `minimum_node_distance` gaps (and 20px layer gap);
* after placement the group boxes are recomputed bottom-up, which fixes the
  originally overlapping group in
  `testdata/graphml/examples/bpmn/different_exception_flows.graphml`;
* edges are routed afterwards between the actual endpoint nodes, so a group
  endpoint is routed to its border and cross-group edges choose free corridors.

### 5.4 Edge routing

Sequence flows, message flows and associations are all routed by the shared
orthogonal A* router (see §6).  Message flows cross pool borders and use the
gap between pools; other pools/table nodes are obstacles unless they are
ancestors of an endpoint.  Associations (dotted / undirected) are routed the
same simple orthogonal way.  Edge label positions are recomputed from the final
route (`preferred_ratio`).  Self-loops get a small loop on a free side; parallel
edges use distinct port fractions.  `BpmnOptions::minimum_edge_distance` is
used as a spacing parameter for the pool gap/padding heuristics rather than a
hard router constraint.

### 5.5 Modes

* **FullLayout** – layout everything as described, route all edges.
* **UseDrawingAsSketch** – same as FullLayout with sketch layer seeds, initial
  x order inside layers and `from_sketch` for the non-table fallback; fully
  deterministic.  The automatic orientation is still derived from the drawing
  aspect / lane shape.
* **RouteSelectedEdges** – nodes are not moved.  Edges selected through
  `LayoutOptions::selected_edges` plus every edge incident to a selected node
  (`selected_nodes`) are re-routed; all other routes and label positions are
  left byte-identical.  If nothing is selected the mode routes all edges.
* **IntegrateSelectedElements** – unselected nodes keep their positions exactly.
  Selected leaf nodes are moved near their neighbours into free space: a
  deterministic grid search around the neighbours' centroid, checking overlaps
  with every fixed/unrelated node and staying inside a fixed parent group's
  rectangle when there is one (if no spot fits, the node is left untouched).
  A selected top-level group is translated with its whole subtree below the
  existing drawing.  Selected edges and all edges incident to moved/selected
  nodes are re-routed; edges without an explicit route are also routed.  With
  no selection the mode behaves exactly like FullLayout; with only edge
  selection it behaves like RouteSelectedEdges (plus routing missing routes).

---

## 6. Orthogonal A* edge router

`swimlane.rs`: `route_edges_orthogonal`, `route_edges_by_style`.

* **Candidate ports.** For every edge a set of side pairs is tried: the facing
  pair, bottom→top, right→left, top→bottom, left→right (deduplicated).  A port
  is a point on the node border plus an outward stub of `stub` px.  Parallel
  edges (same unordered endpoint pair) get different port fractions
  (`0.5 ± (k-(m-1)/2)/(m+1)`); if no route is found the centre fraction is
  retried.  Self-loops get a rectangular loop on the first side with enough
  clearance (outward 16px).
* **Obstacles.** All nodes that are unrelated to both endpoints (mirroring
  `validation::route_node_crossings` rules), plus the source and target node
  rectangles themselves (unless one endpoint is an ancestor of the other).
  Obstacles are inflated by `clearance = 2px`.
* **Grid.** Coordinates are the obstacle boundaries `±cleared` plus all port
  and stub coordinates plus an outer frame; horizontal/vertical unit steps are
  pre-marked blocked when they cross an inflated obstacle interior (so no
  per-expansion obstacle loop is needed).
* **Search.** A* over `(grid point, incoming direction)` states; a straight
  step costs its length, a 90° turn costs `bend = 20`.  The start state is the
  source stub with the outward normal direction (cost `stub`), and a goal at
  the target stub adds `stub` plus a bend if the arrival direction is not the
  target side's inward normal.  The heuristic is Manhattan distance.  The
  cheapest candidate pair wins; the path is prefixed/suffixed with the border
  points and simplified with `validation::simplify_collinear`.
* **Fallback.** If no port pair finds a path (extremely tight geometry) a
  clipped straight segment is used.  Under normal table/layered layouts every
  edge gets an orthogonal, border-to-border, obstacle-free route
  (`audit_orthogonal` is clean on all repository samples).
* **Styles.** `Orthogonal`, `Polyline`, `Octilinear`, `Curved`, `Organic`,
  `Bundled` all use the orthogonal A* polyline (only orthogonal geometry is
  produced; this is a documented limitation — no diagonal/curved shapes).
  `Straight` uses a two-point segment clipped to the endpoint
  borders (or the self-loop route), as expected for that option.

Complexity is roughly `O(E * (V_grid * log V_grid) * candidate_pairs)` with
`V_grid = O(nodes²)`; the sample BPMN graphs (≤ 30 nodes, ≤ 33 edges) run in a
few milliseconds to ~0.3 s in a debug build.

---

## 7. Tests (`crates/raphit/tests/tables_bpmn.rs`)

34 integration tests cover:

* **Tabular** – all six modes, near-square auto sizing, row-major order,
  fixed-size validation and derived dimensions, all vertical/horizontal
  alignments, cell inset, min row/column sizes, `consider_node_labels`,
  `consider_edges` improvement on a scrambled path + determinism, FromSketch
  overlap clustering and collisions, route/label reset, ExistingTable
  alignment/min sizes/rows-only/columns-only/multiple tables, every
  `InvalidTable` case (missing table, duplicate cell, missing row/col, group
  in table, node outside table, tables in non-ExistingTable modes), recursive
  groups, and the 72-node
  `testdata/graphml/demos/showcase/layoutstyles/tabular.graphml` sample.
* **Swimlane Hierarchic** – `swimlanes.graphml` invariants (cells, bands,
  containment, min insets, orthogonality, all edges routed, determinism);
  `business.graphml` in all four orientations (horizontal/vertical table lines,
  equal size, cell preservation, routes); `lanes_segment.graphml` group span and
  matrix lanes; rows-only/columns-only synthetic tables; compact vs roomy band
  sizes; Straight/Polyline routing; Topmost/BFS/FromSketch layer assignment;
  `consider_node_labels`; `selected_only`; no-table layered fallback on a chain
  and on `expanded_subprocess.graphml`; empty/singleton/disconnected/self-loop/
  parallel-edge graphs.
* **Swimlane Organic** – `swimlanes.graphml` cell invariants, min insets,
  determinism; four orientations; compact vs roomy; business table arrangement
  (horizontal for TTB, vertical for LTR); rows-only/columns-only; same-cell
  `allow_overlaps` on/off; `min_node_distance` growth; `consider_node_labels`;
  recursive no-table organic on a chain and on grouped samples; degenerate and
  zero-iteration cases.
* **BPMN** – all ten `testdata/graphml/examples/bpmn/*.graphml` samples in FullLayout
  (structural cleanliness, cell invariants, row/col/pool preservation, routes
  orthogonal and border-to-border, no route-through-node, determinism);
  automatic orientation checks (business LTR with gateway-forward flows,
  vertical swimlanes TTB, wide table-less process LTR); explicit TTB/LTR
  overrides; the originally overlapping `different_exception_flows.graphml`
  group; message flows across pools and associations in `lanes_segment`;
  RouteSelectedEdges (selected edges and edges at selected nodes only, all
  other routes/labels untouched, nodes fixed, empty selection routes all);
  IntegrateSelectedElements (fixed nodes untouched, selected leaf/group
  integrated without overlap, empty selection equals FullLayout);
  UseDrawingAsSketch (sketch rows/columns/order, determinism, real sample);
  empty/singleton/self-loop/parallel-edge graphs.

Run with:

```sh
export PATH="$PWD/.tools/cargo/bin:$PATH"
export CARGO_HOME="$PWD/.tools/cargo" RUSTUP_HOME="$PWD/.tools/rustup"
cargo test -p raphit --lib
cargo test -p raphit --test tables_bpmn
```

---

## 8. Deliberate limitations / known trade-offs

* **No byte-for-byte reproduction.**  The algorithms implement the behaviour
  and options described in this document; the drawing is Raphit's own clean,
  deterministic output.
* **Group spans inside tables** are handled by the leaf-slot reservation
  heuristic described in §1.2.  It covers the repository samples (a group spanning
  adjacent rows in a single column, or adjacent lanes in a single row).  For a
  group spanning non-adjacent rows *and* unrelated nodes in the skipped row the
  heuristic is best effort: the overlap-repair loop expands the padding, but a
  pathological input could still be tight.  Nested groups are recomputed
  bottom-up; a group box always encloses its children.
* **Swimlane `selected_only`** is accepted but not honoured (these layouts are
  global grid layouts; pinning individual nodes would break band consistency).
  BPMN's IntegrateSelectedElements is a best-effort free-space placement, not a
  constrained incremental layout.
* **BPMN layer quality** uses DFS back-edge cycle breaking and longest path /
  BFS heuristics, not a full back-loop layer assigner or port-balancing
  selector.  Gateways/events sit on flow ranks; phases never cross rows.
* **Routing**: only orthogonal polylines are produced for the non-Straight
  styles; there is no separate polyline/octilinear/curved router.  Message
  flows are routed by the same A* router (they cross pool borders and avoid
  unrelated nodes/pools); no dedicated lane-crossing port balancing.
* **Performance** is targeted at the repository samples (≤ ~70 nodes); the A*
  router is rebuilt per edge and the grid is `O(nodes²)`.  Large graphs are
  correct but may be slower than smaller samples.
