# Label Placement (`label_placement`)

Catalog entry 20. Implementation: `crates/raphit/src/layouts/label_placement.rs`.

## What is placed

The layouter moves **labels only**. Node centers and sizes, edge routes and the
container hierarchy are never changed (verified by tests comparing the graph
before and after).

* **Node labels** are stored as `NodeLabel { dx, dy }` offsets from the node
  center. A label that is exactly centered (`dx = dy = 0`, the common internal
  title case even if the text overflows the node) or whose current rectangle
  lies completely inside its node is treated as an *internal* label and is left
  untouched; only non-internal node labels are placed.
  Labels with a non-zero offset that are not fully inside their node are
  eligible for automatic placement.
* **Edge labels** are stored as absolute `EdgeLabel::position` centers. A
  missing position is derived from `preferred_ratio` along the edge polyline
  (arc-length parameterization). `Edge::effective_straight_route` provides a
  clipped line when no explicit polyline exists.

`LabelOptions::place_node_labels` / `place_edge_labels` turn each class on or
off. With `selected_only = true`, only labels of nodes in
`LayoutOptions::selected_nodes` and edges in `LayoutOptions::selected_edges`
are moved; all other labels remain at their current positions and still count
as obstacles.

## Candidate generation

### External node labels

Candidates are generated in rings around the owning node: eight compass
directions at border distances of 5, 15, 29, 47, 71 and 101 px, plus
along-side shifts (±28 % of the node dimension) for the four cardinal
directions. The label rectangle is placed fully outside the node border with a
5 px gap for cardinal positions, or beyond the corner plus half label size for
diagonal positions. The current external offset is always the first candidate
and carries zero preference penalty; other candidates carry a small cost
proportional to ring distance.

### Edge labels

Candidates are sampled along the edge route at arc-length fractions and offset
perpendicularly from the route. The candidate sets follow `EdgeLabelModel`:

| Model | Allowed fractions | Perpendicular offsets |
|---|---|---|
| `Free` / `Best` | preferred ratio + 0.1 … 0.9 | 0, ±(h/2+3), ±(h/2+12), ±(h/2+25), ±(h/2+41) |
| `Centered` | 0.5 (+0.45, 0.55) | 0, ±(h/2+3) |
| `CenterSlider` | 0.5, 0.4, 0.6, 0.3, 0.7, 0.2, 0.8, 0.1, 0.9 | 0, ±(h/2+3), ±(h/2+13) |
| `SideSlider` | preferred ratio + 0.1 … 0.9 | ±(h/2+3), ±(h/2+12), ±(h/2+25) (never on the line) |
| `ThreePos` | 0.5, 0.25, 0.75 | 0, ±(h/2+3) |
| `TwoPos` | 0.25, 0.75 | 0, ±(h/2+3) |
| `AsIs` | — (label is not moved) | — |

The current `position`, if present, is always considered with zero preference
penalty.

## Cost function

Every label is assigned the minimum-cost candidate. The cost is the sum of:

1. **Preference** — ring distance / fraction deviation from `preferred_ratio`,
   small offset penalty and a bonus for retaining the current position.
2. **Label–label overlap** — `4000 + overlap_area` per overlapping label.
3. **Node overlap** — for external node labels, overlap with the owner is
   weighted at 35 % of the normal node penalty (so a label avoids other nodes
   first); edge labels avoid all nodes. If `allow_node_overlaps = false` the
   weight is `3000 + 0.4·area`; if true it drops to `8 + 0.02·area`.
4. **Edge overlap** — candidate rectangle intersected by an unrelated edge
   route. An edge label may sit on its own edge. If `allow_edge_overlaps =
   false` the weight is 700 per hit; if true (the default) it is 6.
5. **Strategy multipliers** — `OptimizationStrategy::{None, Balanced,
   EdgeOverlap, NodeOverlap, LabelOverlap}` multiply the corresponding
   penalty (×2.8 for the emphasised category).

## Placement order and optimization

1. Labels eligible for placement are collected; internal node labels, `AsIs`
   edge labels, unselected labels and labels of disabled classes become fixed
   obstacles.
2. Items are processed in descending order of label area (ties by original
   order). The greedy pass evaluates every candidate against fixed obstacles
   and already placed labels.
3. If `use_optimization = true`, up to four coordinate-descent passes
   re-evaluate each label against all other currently placed labels; a new
   candidate is accepted only when its cost improves by more than 0.5.
   `use_postprocessing = true` (only meaningful for free edge labels) runs two
   such passes even when optimization is otherwise off.

The result is deterministic; there is no random component.

## Defaults

The defaults in `LabelOptions` are:
`place_node_labels = true`, `place_edge_labels = true`,
`selected_only = false`, `use_optimization = false`, strategy `Balanced`,
`allow_node_overlaps = false`, `allow_edge_overlaps = true`,
`use_postprocessing = false`, `edge_label_model = Best`, `auto_rotate = false`.

## Guarantees and tests

* Node positions/sizes, edge routes and hierarchy are preserved exactly.
* The dense fixture (`gallery/fixtures/labels.json`, 66 labels: 9 nodes ×
  3–4 labels and 15 edges × 2 labels) goes from 5 label–label overlaps to 0 and
  from 22 to at most 2 external-label/node overlaps with default options.
* Internal labels stay centred; `AsIs` edge labels stay at their supplied
  position; `selected_only` leaves other labels byte-identical.
* Every model restricts candidates: e.g. `Centered` stays near the route
  midpoint, `SideSlider` sits off the centreline, `TwoPos` uses the
  25 %/75 % positions.
* Multiple labels on a 140 px edge are spread with zero mutual overlap.
* Determinism holds with and without optimization.

Tests: `crates/raphit/tests/label_placement.rs` plus module unit tests.

## Known limitations

* The data model has no rotation attribute, so `auto_rotate` is accepted but
  has no visual effect; all labels are axis-aligned.
* `NodeLabel` has no explicit internal/external flag. The centered/inside-node
  heuristic documented above is used instead. A label intentionally placed
  internally at a non-zero offset would be treated as external and moved.
* Label models are global (one `EdgeLabelModel` for all edge labels), not
  per-label.
* There is no leader-line or curved-label model; candidates are flat rectangles.
* Dense unsolvable cases may leave residual overlaps (the cost minimises them
  but cannot guarantee zero overlap when labels cannot fit).
