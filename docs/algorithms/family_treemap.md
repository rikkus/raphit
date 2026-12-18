# Family Tree and Tree Map

Two domain/hierarchy layouts from the same module family:

* 30. **Family Tree** (`family_tree`) — `crates/raphit/src/layouts/family_tree.rs`.
* 31. **Tree Map** (`tree_map`) — `crates/raphit/src/layouts/tree_map.rs`.

Integration tests: `crates/raphit/tests/family_treemap.rs` (29 tests).
Options live in `FamilyTreeOptions` / `TreeMapOptions` (`src/options.rs`); their
defaults are family black, male `#ffcc99`, female `#ccccff`, preferred 600×600,
spacing 5, minimum 10×10, squarified, descending, trailing leaves, ...

---

# Family Tree

## Input contract and validation

The layout expects a Gedcom-like **bipartite parent → family → child** graph:

* A node is a **family (marriage) node** iff its fill colour, normalised with
  `normalize_color` (case-insensitive, `#rgb`/`#rrggbb`/ARGB), equals
  `FamilyTreeOptions::family_color` (default `#000000`). Every other node
  (including uncoloured nodes) is an **individual**. `male_color` / `female_color`
  are only used for `sort_by_sex`.
* Edges must be **individual → family** (a parent edge) or **family →
  individual** (a child edge). Any family–family or individual–individual edge
  (including self-loops) is rejected with `LayoutError::InvalidInput`.
* A family may have at most **two distinct parents** (parallel edges do not
  count twice). More than two parents is rejected with a message naming the
  family node and the limit.
* A directed cycle in the parent/family/child graph is rejected with
  `LayoutError::InvalidInput` (generations cannot be assigned). Undirected
  cycles caused by consanguinity are fine.

Allowed without complaint: one-parent families, childless families, families
with no parents at all, isolated individual nodes and isolated family nodes.
Groups / `Node::parent` are not interpreted by this domain layout (the graph
is treated as flat); the tree map is the grouping-aware entry.

For the sample `testdata/graphml/examples/layout/familytree.graphml`
(20 nodes, 19 edges, 5 families, 15 individuals) the prerequisites hold: five
families, two of which have parents in different generations (see below).

## Generations

A weighted longest-path layering runs over the bipartite graph with edge
weights `parent → family = 0` and `family → child = 1`:

* an individual with no parent family is at generation 0;
* a family node has the generation of its **oldest parent** (`max` over the
  parents' generations; 0 when it has no parents);
* an individual is one generation below the oldest of its parent families:
  `gen(child) = max_family(gen(family) + 1)`.

So parents are always strictly above their children, and a child that has two
parent families is placed below both. Generations are compact `0..G`.

## Family placement

For each family node the algorithm picks one of four placements (the family's
*base band* is the generation described above):

| Condition | Placement |
|---|---|
| no parents | **parentless**: family item in band 0, above its children |
| `families_always_below == true` (any parented family) | **below**: a dedicated row between the parents' band and the children |
| one parent and `single_direct_below == true` (default) | **below**, centred under the single parent (vertical parent → family line) |
| one parent and `single_direct_below == false` | **attached**: in the parent's band, beside the parent (to its right where possible) |
| two parents in the same band and `families_always_below == false` | **inline between**: in the parents' band, ordered `[parent, family, parent]` |
| two parents in different generations | **attached** to the younger parent's band; the older parent's edge is routed orthogonally down to it |

`below` rows are top-aligned family nodes placed `max(family_offset, 4)` below
the parents' band (and separated from the child band by the normal generation
distance). `families_always_below` therefore moves *every* parented family
toward the children. `single_direct_below` only affects
one-parent families. A family with parents in different generations cannot
physically sit between both; attaching it next to the younger parent keeps the
drawing compact (the sample has two such childless families, 17 and 19).

## Ordering

Band items are individuals plus the families placed in that band. They are
grouped into **blocks** that preserve couple adjacency:

* inline two-parent family → `[parent, family, parent]`;
* attached family → adjacent to its anchor parent;
* with `families_always_below`, the two partners of a family are adjacent
  without the family node between them;
* parentless families and singles are one-item blocks.

Blocks are assembled by a deterministic walk over the couple/attachment
adjacency graph: the walk starts at an unvisited individual that is the
"left" parent of some family (so input order / sex order is respected), extends
to both ends selecting the best-priority unvisited neighbour, and appends any
leftover chains of the same block (this is how a person with three or more
marriages is handled: at most two families can be physically adjacent; the
others are placed next to the block without duplicating the person).

The parent order used for a family is:

* `DoNotSort` — order of the parent edges;
* `FemaleAlwaysLeft` / `MaleAlwaysLeft` — stable partition with the selected
  sex first;
* `FemalePreferLeft` / `MalePreferLeft` — both parent orders are tried. A
  band-order crossing count (edge pairs spanning the same generation pair) is
  compared; the sex-sorted order is used only when it does not increase that
  count (ties accepted).

Children of every family are ordered in `desired_children`: input edge order for
`DoNotSort`, otherwise a stable sex partition (`female`/`male` first). Note that
children are sorted for *both* "prefer" and "force" modes; only parent sorting
is conditional on crossings.

Block ordering is then refined by **barycenter sweeps**:

1. an initial top-down pass anchors every child block under its parent family
   (using the family's slot in the previous band, or the mean of its parents'
   slots for below families) and preserves the sibling order;
2. three rounds of downward sweeps (sort blocks by the mean slot of their
   parents in the previous band) followed by upward sweeps (mean slot of their
   children and of attached families in the next band);
3. after every sweep, **sibling enforcement** moves the blocks containing a
   family's children into consecutive positions in the desired child order.
   This keeps children grouped under their family and guarantees sex/input
   order even when the barycenters are equal or fluctuate.

Ties are broken by previous block order and then by node index; the whole
process is deterministic and independent of initial coordinates (the sketch
positions are not used as a tie-breaker).

## Coordinates

**Vertical.** Each generation is a band whose height is the tallest item. If
`node_alignment` is `Top` every node's top sits on the band top, `Center`
aligns centres and `Bottom` aligns bottoms (the band height still comes from
the tallest node). Below rows sit `max(family_offset, 4)` under the band and are
top-aligned; the next band is raised so that it is at least
`distance_between_generations` below the band/row and — for every family with
children — far enough below the family to host the child bus:
`branch_y = max(family.bottom + segment_before_branch, band/row bottom)`, and
the child band top is at least `branch_y + segment_after_branch`. This makes
the branch clear of taller same-band neighbours even when
`segment_before_branch == 0`; the option values are treated as minimum
distances, so the layout may force larger ones.

**Horizontal.** Every band is a sequence of items with hard minimum gaps:
`distance_between_partners` around an inline couple / between partners, the
same value between inline partners' rows, `max(family_offset, 4)` between an
attached family and its anchor parent, and `distance_between_siblings` for
everything else (including between below-row families).

Desired positions come from the relation graph: a family wants the midpoint of
its parents (or the anchor parent / parent for attached/single-parent cases)
and its children; an individual wants its parent family and each family it is
the parent of; children want their parent family's x. For every band, let
`C[i]` be the cumulative hard offset (half widths + gaps). With `y[i] = x[i] - C[i]`
the min-gap constraints become `y[i+1] >= y[i]`. **Weighted isotonic regression**
(PAVA, weights `1 + number of targets`) projects the desired positions onto
this feasible set; the new band positions are blended with the previous ones
(`0.65/0.35`, a convex combination so feasibility is preserved) and the process
is repeated 180 times, alternating the effects through parent/family/child
targets. Below-row families are packed the same way (desired = mean parent x,
gap = sibling distance). After every projection, nodes without any target are
used as an **anchor** for their band: the band is translated so their mean
stays at the previous position. This prevents translation-invariant blocks
(such as a parent with an attached single-parent family) from drifting when a
min-gap constraint blocks the desired shift. The sample's children end up
within a fraction of a pixel of their family centre.

No unrelated node overlaps because:
* all items of a band are separated by the PAVA-enforced gaps (using actual
  widths),
* bands are separated by `distance_between_generations` (or more),
* below rows occupy their own vertical slot and are packed with non-overlap
  gaps,
* components are packed with `component_distance`.

## Edge routing

All routes are explicit, orthogonal polylines with border endpoints and no
unrelated-node crossings:

* **Inline / attached parent → family:** horizontal segment from the parent's
  side border to the family's side border at the vertical overlap centre (the
  family node sits between the partners). If a horizontal segment would cross a
  node (possible only when a person with several marriages could not place that
  family adjacent), the route drops to a lane 1 px below the band, goes
  horizontally to the family's column and comes back up into its bottom border.
* **Parent → below family:** from the parent's bottom border down to a lane in
  the middle of the gap between band bottom and family-row top, horizontally to
  the family's centre, then into the family's top border. Both parents share the
  last vertical segment; a single centred parent gets a straight vertical edge.
* **Older parent → attached family (parents in different generations):** if the
  parent is one band above, the edge uses a staggered lane above the family's
  band (`(prev_bottom + band_top) * fraction`, fraction keyed by family index so
  multiple such edges do not overlap collinearly) and drops into the family's
  top border. If it spans more than one band, a **side channel** outside the
  component's bounding box is used (down below the parent's band, across, down,
  back in above the target band/family row). The same side channel is the
  fallback whenever a lane route is blocked.
* **Family → children (bus):** all children of a family share the trunk from
  `(family.center.x, family.bottom)` down to `branch_y`; from there a horizontal
  branch at `branch_y` leads to each child's centre x and drops into the child's
  top border. `branch_y = max(family.bottom + segment_before_branch, row/band
  bottom)`, so the trunk is at least `segment_before_branch` long and the
  horizontal branch clears same-band nodes; the final drop is at least
  `segment_after_branch` long. The common trunk is exactly shared for all
  children; children centred on the trunk get a direct vertical edge. If a
  child is several generations below (only possible when it also belongs to a
  later parent family) and the normal bus would cross a node, a side-channel
  fallback reaches the child's top.
* **Fallbacks:** no path is ever left empty for a valid family edge. Parentless
  families have no parent edges; a childless family has no child edges.

Edge labels are not moved by the layout (use Label Placement); node labels keep
their relative centre offsets.

## Components

With `separate_components` (default `true`), the weakly connected components
are identified (over all edges), each component is laid out independently, and
the component bounding boxes are packed by a local implementation of every
`ComponentStyle`:

| Style | Arrangement |
|---|---|
| `SingleRow`, `NoArrangement` | left to right in component order |
| `SingleColumn` | top to bottom |
| `MultipleRows` | rows in component order, wrapped at `sqrt(total_area * aspect_ratio)` |
| `PackedRectangle`, `CompactRectangle` | height-sorted shelf packing at the same target width |
| `PackedCircle`, `CompactCircle` | sorted greedy outward spiral with full `component_distance` clearance |

`component_distance` is the minimum gap between component bounding boxes and
`component_aspect_ratio` controls the row/packing width. Because the layout is
from scratch, `NoArrangement` uses the deterministic single-row placement
there is no previous component arrangement to preserve. `Compact*` reuse the
`Packed*` placement (holes are not reused). With `separate_components == false`
all components share the same band structure and are aligned by the ordinary
x-relaxation (their root items share band 0).

Finally the whole drawing is translated so its bounding box starts at `(0,0)`.

## Guarantees and tests

`crates/raphit/tests/family_treemap.rs` checks:

* sample layout: no overlaps, all 19 explicit orthogonal routes with border
  endpoints and no route/node crossings, family bands, couples adjacent
  (`[7,16,8]`, `[2,18,3]`, `[0,15,1]`), attached families next to their
  younger parent, children grouped below their family in input order,
  determinism, unchanged node sizes;
* classification by fill colour (custom/lower-cased), >2 parents,
  family–family / individual–individual / self-loop / cycle errors,
  one-parent/childless/isolated validity;
* single-parent centred-below vs beside; `families_always_below`;
  `family_offset`; all `node_alignment` values; partner/sibling/generation
  distances; `segment_before_branch` / `segment_after_branch`;
* all five sex-sorting modes (parents and children order); `Prefer` keeps the
  input parent orientation when sorting would add crossings while `Always`
  forces it;
* a multi-marriage individual (three partners/families) is placed once with
  both families adjacent/below; all eight component styles (gaps, row/column
  alignments, clean routes); all four orientations through `apply_layout`
  (ages flow in the requested direction, sizes restored, routes stay
  orthogonal); empty/singleton/isolated nodes/childless couples.

## Known limitations / deliberate simplifications

* Only the parent/family/child bipartite structure is interpreted; group nodes
  and `Node::parent` are ignored by this domain layout.
* A family whose parents are in different generations is attached beside the
  younger parent instead of physically between both. The sample contains two
  such families.
* Initial (sketch) coordinates are not used; ties are broken by node index and
  previous order.
* The "prefer" sex sorting compares band-order crossing counts (same-span edge
  pairs), not exact geometric crossings of the final routes.
* A person with more than two marriages can be adjacent to at most two family
  nodes; extra families are placed next to the block and their parent edges use
  the orthogonal below-band fallback.
* Edge labels are not positioned. Node labels remain attached to their node
  centres (the layout can make a long label overflow a small node).
* If `distance_between_generations` / segment options are all zero while bands
  are also very tight, some fallback lanes have no room; the layout still
  produces finite, non-overlapping node geometry and orthogonal routes.
* `PackedCircle`/`CompactCircle` use a simple spiral; `CompactRectangle` does
  not reuse internal holes.
* The orientation transform is applied by the dispatcher; calling
  `family_tree::layout` directly always produces top-to-bottom coordinates.

---

# Tree Map

## Hierarchy

The tree map needs a hierarchy. The choice is made in this order:

1. **Directed rooted forest wins.** If all edges are directed, no self-loops,
   every node has in-degree at most one and the underlying undirected graph is
   acyclic (a rooted forest — a single rooted tree when connected), the
   hierarchy is derived from the edges (`parent → child`) and any grouping is
   ignored. Multiple roots are placed under an **implicit synthetic root**:
   they share the outer rectangle as siblings.
2. **Otherwise nested groups.** If the graph has group/parent structure (node
   `group` flag, tables or `parent` links), `Graph::child_lists()` and
   `Graph::top_level()` define the hierarchy. Parent-link cycles / dangling
   parents are rejected. Group insets (`Node::group_insets`) are obeyed when
   `obey_insets` is set; top/left/right/bottom are used exactly as stored
   (`Insets { top, left, bottom, right }`).
3. **Otherwise error.** With no groups and edges that do not form a directed
   rooted forest, `LayoutError::InvalidInput` explains that the graph has
   neither a grouping hierarchy nor a rooted tree. An edgeless ungrouped graph
   is accepted as a forest of singleton roots (and an empty graph is a no-op).

When the hierarchy comes from edges, the derived parent links are **written
back to `Node::parent`** (and previous parent links are cleared, because
grouping is ignored in this case). `Node::group` flags are not changed. This
makes the nested rectangles recognisable as containment for
`validation::group_containment_violations`, `node_overlaps` and renderers, and
tree-map `verify --strict` is clean for edge-tree inputs too. For a graph that
has both grouping and a pure directed tree, the edge tree replaces the old
grouping: grouping is ignored in this case.

## Weights

Weights are **areas** (rectangle area is proportional to weight).

* A **leaf** (no children in the chosen hierarchy; an empty group counts as a
  leaf) gets its weight from `weight_mode`:
  * `FromCurrentNodeSize` — current `width * height`;
  * `FromLabelText` — the first node label whose trimmed text parses entirely
    as a finite floating-point number (`"12"`, `" 2.5 "`, `"1e3"`). If no such
    label exists, or the number is non-positive, the current area is used; if
    that is unusable the weight is `1.0`;
  * `Uniform` — `1.0`.
* An **internal** node's weight is the sum of its children's weights; its own
  size and labels are irrelevant.
* Every leaf weight is clamped to `[1e-9, 1e15]`. If the total weight is still
  non-finite or non-positive, the layout falls back to uniform leaf weights.

Weight ratios are not rescaled (the 10..500 scaling seen in a demo graph is
demo data, not a layout option); extreme ratios are handled by the
min-size/expansion mechanism and, ultimately, by the clamp/iteration caps.

## Ordering

For every parent, its children are ordered by `order_policy` and `leaf_order`
(the top level is treated as a sibling group as well):

* `DescendingByWeight` / `AscendingByWeight` compare **subtree weights**;
* `Trailing` — non-leaf children first, then leaf children, each group sorted by
  weight;
* `Leading` — leaf children first, then non-leaf children;
* `Mixed` — all children sorted together by weight.

Ties are broken by ascending **node index**, so the result is deterministic.
The same ordering is used inside every container, and it defines the sequence in
which cells are laid out (first item top-left for squarified; top-to-bottom for
a slice).

## Tiling

The outer rectangle starts at `preferred_width × preferred_height` (default
600×600). Children of a node are tiled inside its usable rectangle:

* for the root level, the usable rectangle is the outer rectangle itself (so
  the overall bounding box is exactly the preferred size when feasible);
* for the children of a node, first shrink by `group_insets` when the hierarchy
  is group-derived, `obey_insets` is set and the node has `group == true`; then
  shrink by `spacing / 2` on every side.  This gives `spacing` between siblings
  (both in a row and between rows) and `spacing / 2` boundary padding inside
  each container.

**Squarified.** A gap-aware variant of the Bruls–Huizing–van Wijk squarify:

* a row is placed along the dimension that is shorter after the
  aspect-preserving coordinate transform (`row_along_width ↔ width ≤ height *
  aspect_ratio`), so `aspect_ratio` is the target **width / height** of cells;
* for a candidate row of `k` children the item lengths use
  `side - (k-1)·spacing` (in-row gutters).  The row thickness is chosen so that
  the row's item area and the remaining items' area follow their weight ratio,
  taking the `spacing` gap after the row into account:
  `t = side·S·(L-gap) / ((side-(k-1)gap)·(T-S) + side·S)`, where `S` is the row
  weight, `T` the remaining weight, `L` the other dimension; the last row takes
  the remaining length;
* the prefix of children minimising the worst aspect deviation
  `max((w/h)/aspect, aspect/(w/h))` is committed, and the process repeats on the
  remaining rectangle.

For `spacing == 0` this reduces to exact classic squarify: leaf areas are
exactly proportional to weights. With gutters and group insets, ratios are
proportional within the overhead (the tests bound the deviation for a flat
5-leaf map at < 20 %, and use a rank correlation > 0.80 for the deeply nested
`hierarchy1` sample).

**Slice-and-Dice.** Children are stacked linearly with sizes proportional to
weight, separated by `spacing` gutters:

* **slice** (vertical stack: full parent width, heights proportional);
* **dice** (horizontal row: full parent height, widths proportional).

The orientation alternates with depth: top-level nodes and the children of
depth-0 nodes use slice, the next level dice, then slice, ... (`slice = depth %
2 == 0`, where top-level nodes are depth 0).  Values are `content =
dimension - (k-1)·spacing`; everything is exact when `spacing == 0`.

**Containment** is by construction: a group's rectangle is the cell allocated
by its parent and its children are tiled inside the inset/shrunk inner
rectangle. Unrelated nodes never overlap because siblings are disjoint cells and
nested cells are inside their ancestors.

## Minimum sizes, spacing and preferred size

Spacing, `minimum_node_width` and `minimum_node_height` have priority over the
preferred size. After a layout pass the algorithm checks:

* every node's width ≥ minimum width and height ≥ minimum height;
* every pair of siblings (including the top level) is separated by at least
  `spacing` along x or y;
* every child lies inside its parent's rect (and inside the inset rectangle
  when insets are obeyed) and each container's usable rectangle is non-empty;
* no tiling step had to squeeze (negative available side, zero thickness).

If any check fails, the outer rectangle is multiplied by the largest required
factor (clamped to `[1.05, 10⁴]`) and the whole tiling is repeated, up to 40
attempts (and a 10¹² scale cap). Because scaling both dimensions multiplies all
areas, a feasible minimum/spacing configuration is reached quickly. When all
constraints fit at the preferred size the bounding box is exactly
`preferred_width × preferred_height` (verified for both tilings with and without
spacing). If the cap is reached the last placement is used; that only happens
for pathological weight ratios/insets and is documented as a limit rather than
a silent overlap. With a huge `spacing` the outer rectangle simply grows until
the gutters fit.

## Edges and labels

The tree map **does not route edges**. Every `Edge::route` is cleared and
every edge label's `position` is reset to `None`; the graph retains its edges,
endpoints and styling. Node labels keep their `(dx,dy)` offsets from the node
centre; the layout does not fit or hide labels. Group labels therefore sit at
the group centre and are not reserved as a header (group insets can reserve
room).

Because the routes are empty, a generic route audit (for example
`raphit verify graph.graphml --layout tree_map --strict`) reports the
implicit center-to-center lines of a graph that still has edges as
non-orthogonal / crossing nodes. That is expected for this entry — the node
structure is clean (`structural_ok=true`) and the edge routes are deliberately
empty; the tree map does not promise edge routing. For a grouped graph with
edges, a follow-up router (or Label Placement/Edge Routing entry) can route
them afterwards.

## Guarantees and tests

`crates/raphit/tests/family_treemap.rs` verifies:

* `testdata/graphml/examples/hierarchy/hierarchy1.graphml` (119 nodes, 110
  edges, 8 groups): clean structural result, every
  group contains its children, all nodes resized, minimum sizes respected, no
  edge routes, leaf area rank correlation with original-size weights > 0.80,
  determinism;
* the demo `testdata/graphml/demos/layout/treemap/treemap.graphml` (22 nodes,
  5 groups, 0 edges): clean, root
  fills 600×600, every node resized above minimum, multi-leaf group larger than
  the single-leaf group, determinism;
* flat label-weight graphs: exact area ratios for **both** tilings with
  `spacing = 0`; all three weight modes including label-text fallbacks (first
  numeric label, non-numeric / zero / negative → current area);
* Slice-and-Dice alternation (slice at level 0, dice at level 1) and
  descending order; `order_policy` × `leaf_order` (six combinations);
* preferred size exact when feasible, min-size expansion for both tilings,
  expansion for spacing and exact preferred size when minimums fit;
* `spacing` gaps and `spacing/2` padding, area ratios with gutters,
  `group_insets` obeyed/ignored, `obey_insets` flag, aspect-ratio shape change;
* directed rooted tree without groups: edge-derived containment, weights =
  subtree sums, exact leaf areas, cleared routes, materialised parent links;
  multiple roots via the synthetic root; grouping ignored for a pure edge tree;
  grouping used when edges are not a tree;
* invalid inputs: diamond (in-degree 2), directed cycle, undirected edge →
  `InvalidInput` with explanations; edgeless graphs as a forest;
* empty graph, singleton (fills preferred rectangle), two isolated nodes,
  determinism across seeds.

## Known limitations / deliberate simplifications

* **Labels are not fitted.** Node labels stay centred on their nodes and may
  overflow; group labels are not layed out as headers (use `group_insets`).
* Group insets are only obeyed for nodes with `group == true` in the
  group-derived hierarchy; edge-derived hierarchies ignore insets (parent-node
  insets are not used there).
* `CompactRectangle` / `CompactCircle` use the same placement as their
  non-compact counterparts (internal holes are not reused); `PackedCircle`
  is a greedy spiral, not a globally optimal circle packing.
* When the hierarchy is derived from edges, `Node::parent` is overwritten to
  the edge-derived tree (documented above); this is the one place where a
  layout writes hierarchy information. `Node::group` flags are not touched.
* The expansion loop caps its scale at 10¹² and 40 attempts. Extreme weight
  ratios (e.g. 10¹⁵ : 1 with large minimum sizes) may hit the cap; final node
  dimensions are guaranteed positive and finite but containment/minimum
  guarantees may then be approximate.
* Weights are not rescaled/clamped beyond the tiny/huge safety clamp; there is
  no built-in 10..500 weight normalisation (that scaling is demo data, not a
  layout option).
* The whole tree map is rebuilt from scratch; prior positions/sizes are used
  only as `FromCurrentNodeSize` weights.
* The synthetic root for a forest is not a graph node; top-level roots simply
  share the outer rectangle. There is no visible synthetic root rectangle.
