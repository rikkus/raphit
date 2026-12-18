//! Integration tests for the Organic, Components and Random layouts.
//!
//! Everything goes through the public [`apply_layout`] entry point and the
//! public validation helpers, so orientation handling, the generic group
//! wrapper and the option plumbing are exercised as well.

use raphit::validation::{
    node_overlaps, route_endpoint_issues, route_node_crossings, structural_issues,
};
use raphit::*;
use std::time::Instant;

// ---------------------------------------------------------------------------
// Helpers and graph builders
// ---------------------------------------------------------------------------

fn clean(graph: &Graph, what: &str) {
    let issues = structural_issues(graph, 0.75);
    assert!(issues.is_empty(), "{what}: structural issues: {issues:?}");
}

fn all_routed(graph: &Graph, what: &str) {
    for (i, e) in graph.edges.iter().enumerate() {
        assert!(
            e.route.len() >= 2,
            "{what}: edge {i} has no explicit route ({:?})",
            e.route
        );
    }
    let bad = route_endpoint_issues(graph, 1.0, false);
    assert!(bad.is_empty(), "{what}: route endpoint issues {bad:?}");
}

fn centers(graph: &Graph) -> Vec<Point> {
    graph.nodes.iter().map(|n| n.center).collect()
}

fn mean_point(points: &[Point]) -> Point {
    if points.is_empty() {
        return Point::ZERO;
    }
    let n = points.len() as f64;
    Point::new(
        points.iter().map(|p| p.x).sum::<f64>() / n,
        points.iter().map(|p| p.y).sum::<f64>() / n,
    )
}

fn comp_boxes(graph: &Graph) -> Vec<Rect> {
    graph
        .connected_components()
        .iter()
        .map(|c| graph.bounds_of(c))
        .collect()
}

fn min_box_gap(rects: &[Rect]) -> f64 {
    let mut g = f64::INFINITY;
    for i in 0..rects.len() {
        for j in (i + 1)..rects.len() {
            g = g.min(rects[i].gap_to(&rects[j]));
        }
    }
    g
}

fn route_length(graph: &Graph, ei: usize) -> f64 {
    graph.edges[ei]
        .effective_route(graph)
        .windows(2)
        .map(|w| w[0].distance(w[1]))
        .sum()
}

/// A ring of `n` default-sized nodes (directed cycle).
fn ring_graph(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
    }
    for i in 0..n {
        g.add_edge(i, (i + 1) % n);
    }
    g
}

/// A connected sparse graph: ring plus `extra` deterministic chords, with
/// varying node sizes so rectangle-aware forces are exercised.
fn sparse_graph(n: usize, extra: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(0.0, 0.0),
            80.0 + (i % 3) as f64 * 20.0,
            40.0 + (i % 2) as f64 * 20.0,
        ));
    }
    for i in 0..n {
        g.add_edge(i, (i + 1) % n);
    }
    let mut x = 12345u64;
    for _ in 0..extra {
        x = x
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let a = (x >> 33) as usize % n;
        x = x
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let b = (x >> 33) as usize % n;
        if a != b {
            g.add_edge(a, b);
        }
    }
    g
}

/// Six connected components with varied shapes and sizes, originally
/// non-overlapping and with no internal node overlaps.
fn components_graph() -> Graph {
    let mut g = Graph::new();
    let add = |g: &mut Graph, id: &str, x: f64, y: f64, w: f64, h: f64| -> usize {
        g.add_node(Node::new(id, Point::new(x, y), w, h))
    };
    // component 0: two connected nodes
    let a0 = add(&mut g, "a0", 0.0, 0.0, 80.0, 40.0);
    let a1 = add(&mut g, "a1", 100.0, 0.0, 80.0, 40.0);
    g.add_edge(a0, a1);
    // component 1: three-node path
    let b0 = add(&mut g, "b0", 0.0, 100.0, 80.0, 40.0);
    let b1 = add(&mut g, "b1", 100.0, 100.0, 80.0, 40.0);
    let b2 = add(&mut g, "b2", 200.0, 100.0, 80.0, 40.0);
    g.add_edge(b0, b1);
    g.add_edge(b1, b2);
    // component 2: isolated node
    let _c0 = add(&mut g, "c0", 400.0, 0.0, 70.0, 50.0);
    // component 3: four-node cycle
    let d0 = add(&mut g, "d0", 400.0, 140.0, 60.0, 40.0);
    let d1 = add(&mut g, "d1", 500.0, 140.0, 60.0, 40.0);
    let d2 = add(&mut g, "d2", 500.0, 240.0, 60.0, 40.0);
    let d3 = add(&mut g, "d3", 400.0, 240.0, 60.0, 40.0);
    g.add_edge(d0, d1);
    g.add_edge(d1, d2);
    g.add_edge(d2, d3);
    g.add_edge(d3, d0);
    // component 4: two connected nodes with larger sizes
    let e0 = add(&mut g, "e0", 700.0, 100.0, 100.0, 50.0);
    let e1 = add(&mut g, "e1", 820.0, 100.0, 100.0, 50.0);
    g.add_edge(e0, e1);
    // component 5: isolated node
    let _f0 = add(&mut g, "f0", 700.0, 260.0, 50.0, 50.0);
    g
}

/// Two components whose bounding boxes overlap (nodes themselves do not).
fn overlapping_components_graph() -> Graph {
    let mut g = Graph::new();
    let a0 = g.add_node(Node::new("a0", Point::new(0.0, 0.0), 60.0, 30.0));
    let a1 = g.add_node(Node::new("a1", Point::new(0.0, 80.0), 60.0, 30.0));
    let b0 = g.add_node(Node::new("b0", Point::new(40.0, 40.0), 60.0, 30.0));
    let b1 = g.add_node(Node::new("b1", Point::new(40.0, 120.0), 60.0, 30.0));
    g.add_edge(a0, a1);
    g.add_edge(b0, b1);
    g
}

fn assert_rigid_translations(before: &Graph, after: &Graph, tol: f64) {
    let comps = before.connected_components();
    for comp in comps {
        let first = comp[0];
        let d = after.nodes[first].center - before.nodes[first].center;
        for &n in &comp {
            let dn = after.nodes[n].center - before.nodes[n].center;
            assert!(
                (dn.x - d.x).abs() <= tol && (dn.y - d.y).abs() <= tol,
                "component offsets not preserved: node {n} delta {dn:?} vs {d:?}"
            );
        }
    }
}

fn sum_directed_delta(graph: &Graph) -> Point {
    let mut d = Point::ZERO;
    for e in &graph.edges {
        if e.source == e.target || e.source >= graph.nodes.len() || e.target >= graph.nodes.len() {
            continue;
        }
        d += graph.nodes[e.target].center - graph.nodes[e.source].center;
    }
    d
}

// ===========================================================================
// Organic
// ===========================================================================

#[test]
fn organic_basic_quality_routing_and_determinism() {
    let base = sparse_graph(14, 6);
    let mut g1 = base.clone();
    let options = LayoutOptions::default();
    let report = apply_layout(&mut g1, LayoutKind::Organic, &options).unwrap();
    assert_eq!(report.effective, LayoutKind::Organic);
    clean(&g1, "organic basic");
    all_routed(&g1, "organic basic");
    assert!(
        route_node_crossings(&g1, 0.5).is_empty(),
        "default organic (avoid_node_edge_overlaps=true) left node/edge crossings"
    );
    assert!(node_overlaps(&g1, 0.0).is_empty());
    // With allow_overlaps=false the configured minimal node distance is kept.
    for i in 0..g1.nodes.len() {
        for j in i + 1..g1.nodes.len() {
            let gap = g1.nodes[i].rect().gap_to(&g1.nodes[j].rect());
            assert!(
                gap >= options.node_distance - 1e-6,
                "nodes {i} and {j} are {gap:.2} apart, less than node_distance {}",
                options.node_distance
            );
        }
    }

    // Deterministic rerun.
    let mut g2 = base;
    apply_layout(&mut g2, LayoutKind::Organic, &options).unwrap();
    assert_eq!(
        g1, g2,
        "organic layout must be byte-deterministic for a fixed seed"
    );

    // Connected pairs should be substantially closer than average pairs.
    let mut edge_sum = 0.0;
    for i in 0..g1.edges.len() {
        edge_sum += route_length(&g1, i);
    }
    let mean_edge = edge_sum / g1.edges.len() as f64;
    let mut pair_sum = 0.0;
    let mut pair_count = 0usize;
    for i in 0..g1.nodes.len() {
        for j in i + 1..g1.nodes.len() {
            pair_sum += g1.nodes[i].center.distance(g1.nodes[j].center);
            pair_count += 1;
        }
    }
    let mean_pair = pair_sum / pair_count as f64;
    assert!(
        mean_edge < mean_pair * 0.8,
        "edges should be shorter than average node pairs: mean edge route {mean_edge:.1} vs mean pair {mean_pair:.1}"
    );
    // The preferred edge length is 120; FR layouts stretch edges a little, but
    // the mean should stay in a reasonable band.
    assert!(
        mean_edge < 3.0 * options.organic.preferred_edge_length,
        "mean edge route {mean_edge:.1} is unreasonably long"
    );

    // Geometry is finite and bounded (nothing exploded).
    let b = g1.all_bounds();
    assert!(b.is_finite() && b.width > 0.0 && b.height > 0.0);
    assert!(g1.nodes.iter().all(|n| n.center.is_finite()));
}

#[test]
fn organic_separate_components_are_packed() {
    // Four components: triangle, square, pentagon and an isolated node.
    let mut g = Graph::new();
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for (ci, size) in [(0usize, 3usize), (1, 4), (2, 5), (3, 1)] {
        let mut ids = Vec::new();
        for k in 0..size {
            ids.push(g.add_node(Node::new(
                format!("c{ci}_{k}"),
                Point::new(0.0, 0.0),
                70.0 + (k % 2) as f64 * 20.0,
                40.0,
            )));
        }
        if size > 1 {
            for k in 0..size {
                g.add_edge(ids[k], ids[(k + 1) % size]);
            }
        }
        comps.push(ids);
    }
    let base = g.clone();
    let mut o = LayoutOptions::default();
    o.component_spacing = 45.0;
    o.organic.separate_components = true;
    apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
    clean(&g, "organic separate components");
    all_routed(&g, "organic separate components");
    assert!(route_node_crossings(&g, 0.5).is_empty());

    let boxes = comp_boxes(&g);
    assert_eq!(boxes.len(), 4);
    let gap = min_box_gap(&boxes);
    assert!(
        gap >= 45.0 - 1e-6,
        "packed component boxes should respect component_spacing, gap was {gap}"
    );

    // Determinism.
    let mut again = base.clone();
    apply_layout(&mut again, LayoutKind::Organic, &o).unwrap();
    assert_eq!(g, again);

    // With separate_components disabled the layout is a global simulation and
    // differs from the packed arrangement.
    let mut global = base;
    let mut og = o.clone();
    og.organic.separate_components = false;
    apply_layout(&mut global, LayoutKind::Organic, &og).unwrap();
    clean(&global, "organic global components");
    assert_ne!(g, global, "separate_components should change the result");
    assert!(g.edges.iter().all(|e| e.route.len() >= 2));
}

#[test]
fn organic_from_sketch_and_coincident_fallback() {
    // Horizontal path sketch, square nodes.
    let mut g = Graph::new();
    for i in 0..8 {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(i as f64 * 160.0, 0.0),
            50.0,
            50.0,
        ));
    }
    for i in 0..7 {
        g.add_edge(i, i + 1);
    }
    let base = g.clone();
    let mut o = LayoutOptions::default();
    o.organic.from_sketch = true;
    apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
    clean(&g, "organic from sketch");
    all_routed(&g, "organic from sketch");
    let b = g.all_bounds();
    assert!(
        b.width > b.height * 1.5,
        "a horizontal sketch should stay wide (w={:.1}, h={:.1})",
        b.width,
        b.height
    );
    let xs: Vec<f64> = g.nodes.iter().map(|n| n.center.x).collect();
    for i in 1..xs.len() {
        assert!(
            xs[i] > xs[i - 1],
            "sketch x-order should be preserved: {xs:?}"
        );
    }
    // Deterministic.
    let mut again = base.clone();
    apply_layout(&mut again, LayoutKind::Organic, &o).unwrap();
    assert_eq!(g, again);

    // Without a sketch and with directional edges the chain is rotated so its
    // flow points along canonical +y.
    let mut fresh = base.clone();
    apply_layout(&mut fresh, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&fresh, "organic path from scratch");
    let flow = sum_directed_delta(&fresh);
    assert!(
        flow.y > 0.0 && flow.y > flow.x.abs(),
        "directed chain should flow downward: {flow:?}"
    );
    let fb = fresh.all_bounds();
    assert!(
        fb.height > fb.width,
        "flow-rotated chain should be taller than wide (w={:.1}, h={:.1})",
        fb.width,
        fb.height
    );

    // All-coincident sketch: no direction can be inferred, deterministic
    // fallback initialisation must spread the nodes.
    let mut coincident = Graph::new();
    for i in 0..6 {
        coincident.add_node(Node::new(format!("n{i}"), Point::new(0.0, 0.0), 50.0, 50.0));
    }
    for i in 0..5 {
        coincident.add_edge(i, i + 1);
    }
    let mut c1 = coincident.clone();
    apply_layout(&mut c1, LayoutKind::Organic, &o).unwrap();
    clean(&c1, "organic coincident sketch");
    let distinct: std::collections::BTreeSet<(i64, i64)> = c1
        .nodes
        .iter()
        .map(|n| {
            (
                (n.center.x * 100.0).round() as i64,
                (n.center.y * 100.0).round() as i64,
            )
        })
        .collect();
    assert!(
        distinct.len() >= 4,
        "coincident sketch should be spread out"
    );
    let mut c2 = coincident;
    apply_layout(&mut c2, LayoutKind::Organic, &o).unwrap();
    assert_eq!(c1, c2);
}

#[test]
fn organic_fixed_nodes_stay_exactly_put() {
    let mut base = sparse_graph(10, 4);
    for (i, node) in base.nodes.iter_mut().enumerate() {
        node.center = Point::new((i % 4) as f64 * 240.0, (i / 4) as f64 * 180.0);
    }
    let mut g = base.clone();
    let fixed = vec![0usize, 4, 9];
    let orig: Vec<Point> = fixed.iter().map(|&i| base.nodes[i].center).collect();
    let mut o = LayoutOptions::default();
    o.fixed_nodes = fixed.clone();
    apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
    clean(&g, "organic fixed nodes");
    all_routed(&g, "organic fixed nodes");
    assert!(route_node_crossings(&g, 0.5).is_empty());
    for (k, &i) in fixed.iter().enumerate() {
        assert_eq!(
            g.nodes[i].center, orig[k],
            "fixed node {i} moved (exact position required)"
        );
    }
    let moved = (0..g.nodes.len())
        .filter(|i| !fixed.contains(i))
        .any(|i| g.nodes[i].center != base.nodes[i].center);
    assert!(moved, "some non-fixed nodes should be laid out");

    // All nodes fixed -> complete no-op.
    let mut all_fixed = base;
    let mut of = LayoutOptions::default();
    of.fixed_nodes = (0..all_fixed.nodes.len()).collect();
    let snapshot = all_fixed.clone();
    apply_layout(&mut all_fixed, LayoutKind::Organic, &of).unwrap();
    assert_eq!(all_fixed, snapshot, "all-fixed graph must be untouched");
}

#[test]
fn organic_selected_only_moves_selection_and_neighbours() {
    let mut g = Graph::new();
    for i in 0..8 {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(i as f64 * 260.0, ((i * 37) % 5) as f64 * 130.0),
            80.0,
            40.0,
        ));
    }
    for i in 0..7 {
        g.add_edge(i, i + 1);
    }
    let base = g.clone();
    let mut o = LayoutOptions::default();
    o.organic.selected_only = true;
    o.selected_nodes = vec![2];
    // movable = {2} U {1, 3}; all other nodes are pinned.
    let movable = [1usize, 2, 3];
    apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
    clean(&g, "organic selected_only");
    all_routed(&g, "organic selected_only");
    for i in 0..8 {
        if movable.contains(&i) {
            continue;
        }
        assert_eq!(
            g.nodes[i].center, base.nodes[i].center,
            "unselected node {i} (not a neighbour of the selection) moved"
        );
    }
    assert!(
        movable
            .iter()
            .any(|&i| g.nodes[i].center != base.nodes[i].center),
        "selected nodes and/or their neighbours should move"
    );

    // Determinism.
    let mut again = base.clone();
    apply_layout(&mut again, LayoutKind::Organic, &o).unwrap();
    assert_eq!(g, again);

    // Empty selection is a no-op.
    let mut empty = base;
    let mut oe = o.clone();
    oe.selected_nodes = Vec::new();
    let snapshot = empty.clone();
    apply_layout(&mut empty, LayoutKind::Organic, &oe).unwrap();
    assert_eq!(empty, snapshot);
}

#[test]
fn organic_node_types_cluster_together() {
    // A 3x4 grid where every grid edge connects nodes of *different* types, so
    // connectivity alone pulls different types together; same-type closeness
    // must come from the natural clustering force.
    let n = 12usize;
    let build = || -> Graph {
        let mut g = Graph::new();
        for i in 0..n {
            let color = format!("#{:02x}0000", 0x40 + (i % 3) as u8 * 0x40);
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0).with_color(color));
        }
        for i in 0..n {
            let row = i / 4;
            let col = i % 4;
            if col + 1 < 4 {
                g.add_edge(i, i + 1);
            }
            if row + 1 < 3 {
                g.add_edge(i, i + 4);
            }
        }
        g
    };
    let mean_same_diff = |g: &Graph| -> (f64, f64) {
        let mut same = (0.0, 0usize);
        let mut diff = (0.0, 0usize);
        for i in 0..n {
            for j in (i + 1)..n {
                let d = g.nodes[i].center.distance(g.nodes[j].center);
                if g.nodes[i].color == g.nodes[j].color {
                    same.0 += d;
                    same.1 += 1;
                } else {
                    diff.0 += d;
                    diff.1 += 1;
                }
            }
        }
        (same.0 / same.1 as f64, diff.0 / diff.1 as f64)
    };

    let mut clustered = build();
    let mut o = LayoutOptions::default();
    o.node_types = NodeTypePolicy::DefinedByColor;
    apply_layout(&mut clustered, LayoutKind::Organic, &o).unwrap();
    clean(&clustered, "organic clustering");
    all_routed(&clustered, "organic clustering");
    let (same_avg, diff_avg) = mean_same_diff(&clustered);
    assert!(
        same_avg < diff_avg * 0.85,
        "same-type nodes should be closer than different-type nodes: same {same_avg:.1}, diff {diff_avg:.1}"
    );

    let mut plain = build();
    let mut op = LayoutOptions::default();
    op.node_types = NodeTypePolicy::DefinedByColor;
    op.organic.natural_clustering = false;
    apply_layout(&mut plain, LayoutKind::Organic, &op).unwrap();
    let (same_plain, diff_plain) = mean_same_diff(&plain);
    assert!(
        same_avg < same_plain,
        "natural clustering should reduce same-type average distance: {same_avg:.1} vs {same_plain:.1}"
    );
    assert!(
        same_plain > diff_plain * 0.9,
        "plain layout unexpectedly clusters types: {same_plain:.1} vs {diff_plain:.1}"
    );

    // Type policy None ignores colours.
    let mut no_types = build();
    let mut on = LayoutOptions::default();
    on.organic.natural_clustering = true;
    apply_layout(&mut no_types, LayoutKind::Organic, &on).unwrap();
    let (same_notype, _) = mean_same_diff(&no_types);
    assert!(
        same_notype > same_avg,
        "without node_types same-colour nodes should not be pulled together"
    );
}

#[test]
fn organic_avoids_edges_through_nodes() {
    // a -- b is a straight line through c.  Pin a, b and c so the geometry is
    // controlled; d is movable so that the layout (and routing) runs.
    let build = || -> Graph {
        let mut g = Graph::new();
        let a = g.add_node(Node::new("a", Point::new(0.0, 0.0), 80.0, 40.0));
        g.add_node(Node::new("c", Point::new(200.0, 0.0), 80.0, 40.0));
        let b = g.add_node(Node::new("b", Point::new(400.0, 0.0), 80.0, 40.0));
        let _d = g.add_node(Node::new("d", Point::new(600.0, 250.0), 80.0, 40.0));
        g.add_edge(a, b);
        g
    };
    let mut avoid = build();
    let mut o = LayoutOptions::default();
    o.fixed_nodes = vec![0, 1, 2];
    o.organic.avoid_node_edge_overlaps = true;
    apply_layout(&mut avoid, LayoutKind::Organic, &o).unwrap();
    clean(&avoid, "organic edge avoidance");
    all_routed(&avoid, "organic edge avoidance");
    assert!(
        route_node_crossings(&avoid, 0.5).is_empty(),
        "avoiding router let an edge pass through node c: {:?}",
        route_node_crossings(&avoid, 0.5)
    );
    assert!(
        avoid.edges[0].route.len() > 2,
        "the edge a-b should be detoured around c, route was {:?}",
        avoid.edges[0].route
    );
    assert_eq!(avoid.nodes[0].center, Point::new(0.0, 0.0));
    assert_eq!(avoid.nodes[1].center, Point::new(200.0, 0.0));
    assert_eq!(avoid.nodes[2].center, Point::new(400.0, 0.0));
    let endpoints = route_endpoint_issues(&avoid, 1.0, true);
    assert!(
        endpoints.is_empty(),
        "detour endpoints not on borders: {endpoints:?}"
    );

    // With avoidance disabled the straight clipped a-b segment goes through c.
    let mut straight = build();
    let mut os = LayoutOptions::default();
    os.fixed_nodes = vec![0, 1, 2];
    os.organic.avoid_node_edge_overlaps = false;
    apply_layout(&mut straight, LayoutKind::Organic, &os).unwrap();
    all_routed(&straight, "organic straight routes");
    assert_eq!(
        straight.edges[0].route.len(),
        2,
        "straight routes should be two-point polylines"
    );
    assert!(
        route_node_crossings(&straight, 0.5).contains(&(0usize, 1usize)),
        "straight a-b route should cross node c: {:?}",
        route_node_crossings(&straight, 0.5)
    );
}

#[test]
fn organic_allow_overlaps_toggle() {
    // Ten large nodes with a deliberately overlapping sketch; only one force
    // iteration so the simulation alone cannot resolve the initial overlaps.
    let build = || -> Graph {
        let mut g = Graph::new();
        for i in 0..10 {
            g.add_node(Node::new(
                format!("n{i}"),
                Point::new((i % 2) as f64 * 20.0, (i / 2) as f64 * 20.0),
                150.0,
                100.0,
            ));
        }
        for i in 0..10 {
            g.add_edge(i, (i + 1) % 10);
        }
        g
    };
    let mut no_overlaps = build();
    let mut o0 = LayoutOptions::default();
    o0.organic.iterations = 1;
    o0.organic.from_sketch = true;
    o0.organic.allow_overlaps = false;
    apply_layout(&mut no_overlaps, LayoutKind::Organic, &o0).unwrap();
    clean(&no_overlaps, "organic allow_overlaps=false");
    assert!(node_overlaps(&no_overlaps, 0.0).is_empty());

    let mut with_overlaps = build();
    let mut o1 = LayoutOptions::default();
    o1.organic.iterations = 1;
    o1.organic.from_sketch = true;
    o1.organic.allow_overlaps = true;
    apply_layout(&mut with_overlaps, LayoutKind::Organic, &o1).unwrap();
    assert!(
        !node_overlaps(&with_overlaps, 0.0).is_empty(),
        "allow_overlaps=true should permit the one-iteration overlaps"
    );
    assert!(with_overlaps.nodes.iter().all(|n| n.center.is_finite()));
    all_routed(&with_overlaps, "organic allow_overlaps=true");
}

#[test]
fn organic_quality_and_iterations() {
    let base = sparse_graph(12, 5);
    let run = |mut o: LayoutOptions| -> Graph {
        let mut g = base.clone();
        apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
        clean(&g, "organic quality");
        let _ = &mut o;
        g
    };

    let mut low = LayoutOptions::default();
    low.organic.quality = 0.1;
    let mut high = LayoutOptions::default();
    high.organic.quality = 0.95;
    let g_low = run(low.clone());
    let g_high = run(high.clone());
    assert_ne!(
        g_low, g_high,
        "quality should change the default iteration count/result"
    );
    assert!(g_low.nodes.iter().all(|n| n.center.is_finite()));
    assert!(g_high.nodes.iter().all(|n| n.center.is_finite()));

    // Explicit iterations override the quality scaling: with the same explicit
    // iteration count, low and high quality must give identical output.
    let mut q_low = LayoutOptions::default();
    q_low.organic.iterations = 3;
    q_low.organic.quality = 0.05;
    let mut q_high = LayoutOptions::default();
    q_high.organic.iterations = 3;
    q_high.organic.quality = 0.95;
    let g_ql = run(q_low);
    let g_qh = run(q_high);
    assert_eq!(
        g_ql, g_qh,
        "explicit iterations should override quality scaling"
    );

    // Different explicit iteration counts change the result.
    let mut short = LayoutOptions::default();
    short.organic.iterations = 2;
    let mut long = LayoutOptions::default();
    long.organic.iterations = 80;
    assert_ne!(
        run(short),
        run(long),
        "iterations should influence the layout"
    );
}

#[test]
fn organic_use_existing_bends_hint() {
    let mut g = Graph::new();
    for i in 0..3 {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(i as f64 * 180.0, 0.0),
            70.0,
            40.0,
        ));
    }
    g.add_edge(0, 1);
    g.add_edge(1, 2);
    // Give edge 0 a bent previous route (two interior points above the line).
    let bent = vec![
        Point::new(35.0, 0.0),
        Point::new(90.0, -80.0),
        Point::new(140.0, -80.0),
        Point::new(145.0, 0.0),
    ];
    g.edges[0].route = bent.clone();
    let base = g.clone();
    let mut o = LayoutOptions::default();
    o.organic.from_sketch = true;
    o.organic.use_existing_bends = true;
    o.organic.avoid_node_edge_overlaps = false;
    apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
    clean(&g, "organic bends hint");
    all_routed(&g, "organic bends hint");
    assert_eq!(
        g.edges[0].route.len(),
        bent.len(),
        "use_existing_bends should map the old interior bend points: {:?}",
        g.edges[0].route
    );

    let mut plain = base;
    let mut op = LayoutOptions::default();
    op.organic.from_sketch = true;
    op.organic.use_existing_bends = false;
    op.organic.avoid_node_edge_overlaps = false;
    apply_layout(&mut plain, LayoutKind::Organic, &op).unwrap();
    assert_eq!(
        plain.edges[0].route.len(),
        2,
        "without the hint the route is straight"
    );
}

#[test]
fn organic_self_loops_and_parallel_edges() {
    let build = || -> Graph {
        let mut g = Graph::new();
        for i in 0..3 {
            g.add_node(Node::new(format!("n{i}"), Point::new(0.0, 0.0), 80.0, 40.0));
        }
        g.add_edge(0, 0); // self-loop
        g.add_edge(0, 1);
        g.add_edge(0, 1); // parallel edge
        g.add_edge(1, 2);
        g.add_edge(2, 2); // self-loop
        g
    };
    let mut g = build();
    apply_layout(&mut g, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&g, "organic self-loops/parallel");
    all_routed(&g, "organic self-loops/parallel");
    assert!(route_node_crossings(&g, 0.5).is_empty());
    for ei in [0usize, 4] {
        let route = &g.edges[ei].route;
        assert!(
            route.len() >= 4,
            "self-loop route should have at least 4 points: {route:?}"
        );
        let node = &g.nodes[g.edges[ei].source];
        let r = node.rect();
        for p in [route[0], *route.last().unwrap()] {
            assert!(p.x >= r.left() - 1e-6 && p.x <= r.right() + 1e-6);
            assert!(p.y >= r.top() - 1e-6 && p.y <= r.bottom() + 1e-6);
        }
    }
    let boundary = route_endpoint_issues(&g, 1.0, true);
    assert!(
        boundary.is_empty(),
        "route endpoints must lie on the node border: {boundary:?}"
    );
    let mut again = build();
    apply_layout(&mut again, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    assert_eq!(g, again);
}

#[test]
fn organic_degenerate_graphs() {
    // Empty graph.
    let mut empty = Graph::new();
    apply_layout(&mut empty, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    assert!(empty.nodes.is_empty() && empty.edges.is_empty());

    // Single node without edges: nothing should move it.
    let mut single = Graph::new();
    single.add_node(Node::new("only", Point::new(37.0, -11.0), 90.0, 50.0));
    let pos = single.nodes[0].center;
    apply_layout(&mut single, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    assert_eq!(single.nodes[0].center, pos);
    clean(&single, "organic singleton");

    // Two connected nodes.
    let mut two = Graph::new();
    two.add_node(Node::new("a", Point::new(0.0, 0.0), 80.0, 40.0));
    two.add_node(Node::new("b", Point::new(0.0, 0.0), 120.0, 60.0));
    two.add_edge(0, 1);
    apply_layout(&mut two, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&two, "organic two nodes");
    all_routed(&two, "organic two nodes");
    assert!(two.nodes[0].center.distance(two.nodes[1].center) > 100.0);

    // Five isolated nodes: every node is its own component and gets packed.
    let mut isolated = Graph::new();
    for i in 0..5 {
        isolated.add_node(Node::at(format!("i{i}"), 0.0, 0.0));
    }
    let base = isolated.clone();
    apply_layout(
        &mut isolated,
        LayoutKind::Organic,
        &LayoutOptions::default(),
    )
    .unwrap();
    clean(&isolated, "organic isolated nodes");
    let boxes = comp_boxes(&isolated);
    assert_eq!(boxes.len(), 5);
    let gap = min_box_gap(&boxes);
    assert!(
        gap >= 40.0 - 1e-6,
        "packed isolated nodes should be 40 apart, got {gap}"
    );
    let mut again = base;
    apply_layout(&mut again, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    assert_eq!(isolated, again);

    // A single node with a self-loop.
    let mut looped = Graph::new();
    looped.add_node(Node::at("solo", 0.0, 0.0));
    looped.add_edge(0, 0);
    apply_layout(&mut looped, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    all_routed(&looped, "organic singleton self-loop");
    assert!(looped.edges[0].route.len() >= 4);
}

#[test]
fn organic_orientation_transposes_layout() {
    // Square nodes, all with identical initial centres: the canonical input is
    // identical for every orientation, so the LTR result must be the exact
    // transpose of the top-to-bottom result (and BTT / RTL the corresponding
    // reflections).  This exercises the central orientation transform and the
    // canonical +y flow.
    let build = || -> Graph {
        let mut g = Graph::new();
        for i in 0..6 {
            g.add_node(Node::new(format!("n{i}"), Point::new(0.0, 0.0), 40.0, 40.0));
        }
        for i in 0..5 {
            g.add_edge(i, i + 1);
        }
        g
    };
    let mut tt = build();
    apply_layout(&mut tt, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&tt, "organic TT");
    all_routed(&tt, "organic TT");
    let flow = sum_directed_delta(&tt);
    assert!(
        flow.y > 0.0,
        "top-to-bottom organic should flow downward: {flow:?}"
    );

    let mut ltr = build();
    let mut ol = LayoutOptions::default();
    ol.orientation = Orientation::LeftToRight;
    apply_layout(&mut ltr, LayoutKind::Organic, &ol).unwrap();
    clean(&ltr, "organic LTR");
    all_routed(&ltr, "organic LTR");
    let flow_ltr = sum_directed_delta(&ltr);
    assert!(
        flow_ltr.x > 0.0 && flow_ltr.x > flow_ltr.y.abs(),
        "left-to-right organic should flow rightward: {flow_ltr:?}"
    );
    for (i, (a, b)) in tt.nodes.iter().zip(ltr.nodes.iter()).enumerate() {
        assert!(
            (a.center.x - b.center.y).abs() < 1e-6 && (a.center.y - b.center.x).abs() < 1e-6,
            "LTR centre {i} should be the transpose of TT: {:?} vs {:?}",
            a.center,
            b.center
        );
    }
    for (ei, (ea, eb)) in tt.edges.iter().zip(ltr.edges.iter()).enumerate() {
        assert_eq!(
            ea.route.len(),
            eb.route.len(),
            "route point count differs for edge {ei}"
        );
        for (p, q) in ea.route.iter().zip(eb.route.iter()) {
            assert!(
                (p.x - q.y).abs() < 1e-6 && (p.y - q.x).abs() < 1e-6,
                "LTR route for edge {ei} should be the transpose of TT: {p:?} vs {q:?}"
            );
        }
    }

    let mut btt = build();
    let mut ob = LayoutOptions::default();
    ob.orientation = Orientation::BottomToTop;
    apply_layout(&mut btt, LayoutKind::Organic, &ob).unwrap();
    for (a, b) in tt.nodes.iter().zip(btt.nodes.iter()) {
        assert!((a.center.x - b.center.x).abs() < 1e-6);
        assert!((a.center.y + b.center.y).abs() < 1e-6);
    }
    let mut rtl = build();
    let mut or = LayoutOptions::default();
    or.orientation = Orientation::RightToLeft;
    apply_layout(&mut rtl, LayoutKind::Organic, &or).unwrap();
    for (a, b) in tt.nodes.iter().zip(rtl.nodes.iter()) {
        assert!((b.center.x + a.center.y).abs() < 1e-6);
        assert!((b.center.y - a.center.x).abs() < 1e-6);
    }

    // Orientation is honoured rather than ignored: the physical results differ.
    assert_ne!(tt, ltr);
}

#[test]
fn organic_substructure_shapes() {
    // Pure cycle: nodes sit on a common ring.
    let mut cycle = ring_graph(8);
    for n in &mut cycle.nodes {
        n.width = 60.0;
        n.height = 40.0;
    }
    apply_layout(&mut cycle, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&cycle, "organic cycle");
    let c = mean_point(&centers(&cycle));
    let radii: Vec<f64> = cycle.nodes.iter().map(|n| n.center.distance(c)).collect();
    let mean_r = radii.iter().sum::<f64>() / radii.len() as f64;
    let spread = radii.iter().cloned().fold(f64::MIN, f64::max)
        - radii.iter().cloned().fold(f64::MAX, f64::min);
    assert!(
        spread / mean_r < 0.18,
        "cycle nodes should be roughly equidistant from the centre: {radii:?}"
    );

    // Pure path: nodes lie on a straight line (the flow rotation may make it
    // vertical, so measure the perpendicular deviation from the endpoint line).
    let mut path = Graph::new();
    for i in 0..7 {
        path.add_node(Node::new(format!("n{i}"), Point::new(0.0, 0.0), 70.0, 40.0));
    }
    for i in 0..6 {
        path.add_edge(i, i + 1);
    }
    apply_layout(&mut path, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&path, "organic path");
    let p0 = path.nodes[0].center;
    let p6 = path.nodes[6].center;
    let axis = p6 - p0;
    let len = axis.length().max(1.0);
    let max_dev = path
        .nodes
        .iter()
        .map(|n| ((n.center.x - p0.x) * axis.y - (n.center.y - p0.y) * axis.x).abs() / len)
        .fold(0.0_f64, f64::max);
    assert!(
        max_dev < 15.0,
        "chain nodes should be straightened, max deviation was {max_dev:.1}"
    );

    // Pure star: leaves sit on a ring around the root.
    let mut star = Graph::new();
    for i in 0..8 {
        star.add_node(Node::new(format!("n{i}"), Point::new(0.0, 0.0), 60.0, 40.0));
    }
    for i in 1..8 {
        star.add_edge(0, i);
    }
    apply_layout(&mut star, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&star, "organic star");
    let root = star.nodes[0].center;
    let radii: Vec<f64> = (1..8)
        .map(|i| star.nodes[i].center.distance(root))
        .collect();
    let mean_r = radii.iter().sum::<f64>() / radii.len() as f64;
    let spread = radii.iter().cloned().fold(f64::MIN, f64::max)
        - radii.iter().cloned().fold(f64::MAX, f64::min);
    assert!(
        spread / mean_r < 0.3,
        "star leaves should be roughly equidistant from the root: {radii:?}"
    );
    assert!(
        mean_r > 100.0,
        "star leaves should be spread around the root"
    );

    // Tree component: valid and connected.
    let mut tree = Graph::new();
    for i in 0..7 {
        tree.add_node(Node::new(format!("t{i}"), Point::new(0.0, 0.0), 70.0, 40.0));
    }
    for (a, b) in [(0usize, 1usize), (0, 2), (1, 3), (1, 4), (2, 5), (2, 6)] {
        tree.add_edge(a, b);
    }
    apply_layout(&mut tree, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&tree, "organic tree");
    all_routed(&tree, "organic tree");
}

#[test]
fn organic_large_samples_are_valid_and_bounded() {
    let mut g64 = sparse_graph(64, 59);
    let t = Instant::now();
    apply_layout(&mut g64, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    let dt64 = t.elapsed();
    clean(&g64, "organic 64 nodes");
    assert!(node_overlaps(&g64, 0.0).is_empty());
    assert!(route_node_crossings(&g64, 0.5).is_empty());
    all_routed(&g64, "organic 64 nodes");
    assert!(
        dt64.as_secs_f64() < 30.0,
        "64-node organic layout took {dt64:?}"
    );

    let mut g123 = sparse_graph(123, 127);
    let t = Instant::now();
    apply_layout(&mut g123, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    let dt123 = t.elapsed();
    clean(&g123, "organic 123 nodes");
    assert!(node_overlaps(&g123, 0.0).is_empty());
    assert!(route_node_crossings(&g123, 0.5).is_empty());
    all_routed(&g123, "organic 123 nodes");
    assert!(
        dt123.as_secs_f64() < 45.0,
        "123-node organic layout took {dt123:?}"
    );
    eprintln!("organic 64 nodes: {dt64:?}, 123 nodes: {dt123:?}");
}

#[test]
fn organic_preferred_edge_length_compactness_and_gravity() {
    let base = sparse_graph(12, 5);
    let run = |f: &dyn Fn(&mut LayoutOptions)| -> Graph {
        let mut g = base.clone();
        let mut o = LayoutOptions::default();
        f(&mut o);
        apply_layout(&mut g, LayoutKind::Organic, &o).unwrap();
        clean(&g, "organic option scaling");
        g
    };
    let mean_route = |g: &Graph| -> f64 {
        let sum: f64 = (0..g.edges.len()).map(|i| route_length(g, i)).sum();
        sum / g.edges.len().max(1) as f64
    };
    let spread = |g: &Graph| -> f64 {
        let c = mean_point(&centers(g));
        g.nodes.iter().map(|n| n.center.distance(c)).sum::<f64>() / g.nodes.len() as f64
    };

    let short = run(&|o| o.organic.preferred_edge_length = 70.0);
    let long = run(&|o| o.organic.preferred_edge_length = 220.0);
    assert!(
        mean_route(&long) > mean_route(&short) * 1.3,
        "preferred_edge_length should scale edge lengths: {:.1} vs {:.1}",
        mean_route(&long),
        mean_route(&short)
    );
    assert!(long.all_bounds().area() > short.all_bounds().area());

    let airy = run(&|o| o.organic.compactness = 0.0);
    let compact = run(&|o| o.organic.compactness = 1.0);
    assert!(
        mean_route(&compact) < mean_route(&airy) * 0.9,
        "compactness=1 should shorten edges: {:.1} vs {:.1}",
        mean_route(&compact),
        mean_route(&airy)
    );
    assert!(compact.all_bounds().area() < airy.all_bounds().area());

    let loose = run(&|o| o.organic.gravity = 0.0);
    let tight = run(&|o| o.organic.gravity = 0.8);
    assert!(
        spread(&tight) < spread(&loose) * 0.97,
        "gravity should pull the drawing towards its centre: {:.1} vs {:.1}",
        spread(&tight),
        spread(&loose)
    );
}

#[test]
fn organic_grouped_graph_keeps_group_containment() {
    let mut g = Graph::new();
    let grp = g.add_node(Node::group("grp", Point::new(0.0, 0.0), 200.0, 140.0));
    let a = g.add_child(grp, Node::new("a", Point::new(0.0, 0.0), 80.0, 40.0));
    let b = g.add_child(grp, Node::new("b", Point::new(100.0, 0.0), 80.0, 40.0));
    let c = g.add_node(Node::new("c", Point::new(400.0, 0.0), 80.0, 40.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    apply_layout(&mut g, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&g, "organic grouped");
    all_routed(&g, "organic grouped");
    assert!(g.nodes[grp].rect().contains_rect(&g.nodes[a].rect()));
    assert!(g.nodes[grp].rect().contains_rect(&g.nodes[b].rect()));
}

// ===========================================================================
// Components
// ===========================================================================

const ALL_STYLES: [ComponentStyle; 8] = [
    ComponentStyle::NoArrangement,
    ComponentStyle::MultipleRows,
    ComponentStyle::SingleRow,
    ComponentStyle::SingleColumn,
    ComponentStyle::PackedRectangle,
    ComponentStyle::CompactRectangle,
    ComponentStyle::PackedCircle,
    ComponentStyle::CompactCircle,
];

fn components_options(style: ComponentStyle, spacing: f64) -> LayoutOptions {
    let mut o = LayoutOptions::default();
    o.components.style = style;
    o.components.inter_component_spacing = spacing;
    o.components.remove_overlaps = true;
    o
}

#[test]
fn components_all_styles_disjoint_rigid_and_deterministic() {
    let base = components_graph();
    let before_boxes = comp_boxes(&base);
    let spacing = 25.0;
    let mut results = Vec::new();
    for style in ALL_STYLES {
        let mut g = base.clone();
        let o = components_options(style, spacing);
        apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
        let label = format!("components {style:?}");
        clean(&g, &label);

        // Rigid translation of every component, exact within floating point.
        assert_rigid_translations(&base, &g, 1e-7);

        let boxes = comp_boxes(&g);
        assert_eq!(boxes.len(), before_boxes.len());
        let gap = min_box_gap(&boxes);
        assert!(
            gap >= spacing - 1e-6,
            "{label}: component boxes overlap or are too close, min gap {gap}"
        );
        // Every node's bounds stay inside its component box (sanity).
        for (comp, b) in g.connected_components().iter().zip(boxes.iter()) {
            for &n in comp {
                assert!(b.contains_rect_with_tolerance(&g.nodes[n].rect(), 1e-6));
            }
        }
        // Determinism per style.
        let mut again = base.clone();
        apply_layout(&mut again, LayoutKind::Components, &o).unwrap();
        assert_eq!(g, again, "{label}: not deterministic");
        results.push((style, boxes, g));
    }

    let boxes_for = |style: ComponentStyle| -> Vec<Rect> {
        results
            .iter()
            .find(|r| r.0 == style)
            .map(|r| r.1.clone())
            .unwrap()
    };

    // SingleRow: all boxes top-aligned, ordered left-to-right with exact gaps.
    let row = boxes_for(ComponentStyle::SingleRow);
    for w in row.windows(2) {
        assert!(
            (w[0].y - w[1].y).abs() < 1e-6,
            "SingleRow boxes must share a top edge"
        );
        assert!(
            (w[1].x - (w[0].x + w[0].width) - spacing).abs() < 1e-6,
            "SingleRow gap should be the configured spacing"
        );
    }
    // SingleColumn: left-aligned, top-to-bottom.
    let col = boxes_for(ComponentStyle::SingleColumn);
    for w in col.windows(2) {
        assert!(
            (w[0].x - w[1].x).abs() < 1e-6,
            "SingleColumn boxes must share a left edge"
        );
        assert!(
            (w[1].y - (w[0].y + w[0].height) - spacing).abs() < 1e-6,
            "SingleColumn gap should be the configured spacing"
        );
    }
    // MultipleRows: more than one row, boxes within a row share a top edge.
    let multi = boxes_for(ComponentStyle::MultipleRows);
    let mut row_tops: Vec<i64> = multi.iter().map(|b| (b.y * 100.0).round() as i64).collect();
    row_tops.sort_unstable();
    row_tops.dedup();
    assert!(
        row_tops.len() >= 2,
        "MultipleRows should produce several rows: {row_tops:?}"
    );

    // Rectangles: compact variant is never larger than the packed one and both
    // approximate the requested aspect ratio.
    let packed_rect = boxes_for(ComponentStyle::PackedRectangle);
    let compact_rect = boxes_for(ComponentStyle::CompactRectangle);
    let bbox_area = |bs: &[Rect]| -> f64 {
        let mut u = bs[0];
        for b in &bs[1..] {
            u = u.union(b);
        }
        u.width * u.height
    };
    let bbox = |bs: &[Rect]| -> Rect {
        let mut u = bs[0];
        for b in &bs[1..] {
            u = u.union(b);
        }
        u
    };
    let pr = bbox(&packed_rect);
    let cr = bbox(&compact_rect);
    assert!(
        bbox_area(&compact_rect) <= bbox_area(&packed_rect) + 1e-3,
        "CompactRectangle should not be larger than PackedRectangle: {:.0} vs {:.0}",
        bbox_area(&compact_rect),
        bbox_area(&packed_rect)
    );
    assert!(
        ((pr.width / pr.height) / 1.5).ln().abs() < 0.7,
        "PackedRectangle aspect ratio {:.2} is far from 1.5",
        pr.width / pr.height
    );
    assert!(
        ((cr.width / cr.height) / 1.5).ln().abs() < 0.7,
        "CompactRectangle aspect ratio {:.2} is far from 1.5",
        cr.width / cr.height
    );

    // Circles: compact is never larger than packed.
    let packed_circle = boxes_for(ComponentStyle::PackedCircle);
    let compact_circle = boxes_for(ComponentStyle::CompactCircle);
    assert!(
        bbox_area(&compact_circle) <= bbox_area(&packed_circle) + 1e-3,
        "CompactCircle should not be larger than PackedCircle"
    );

    // NoArrangement on an already separated drawing keeps every component where
    // it was (min gap of the input is 60, spacing is 25).
    let no_arr = boxes_for(ComponentStyle::NoArrangement);
    for (a, b) in before_boxes.iter().zip(no_arr.iter()) {
        assert!((a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9);
    }
}

#[test]
fn components_no_arrangement_preserves_or_separates() {
    let base = overlapping_components_graph();
    let before = comp_boxes(&base);
    assert!(
        before[0].overlaps(&before[1]),
        "component boxes should overlap"
    );

    let mut keep = base.clone();
    let mut o0 = components_options(ComponentStyle::NoArrangement, 25.0);
    o0.components.remove_overlaps = false;
    apply_layout(&mut keep, LayoutKind::Components, &o0).unwrap();
    assert_eq!(
        keep, base,
        "NoArrangement without remove_overlaps must be a no-op"
    );

    let mut fix = base.clone();
    let mut o1 = components_options(ComponentStyle::NoArrangement, 25.0);
    o1.components.remove_overlaps = true;
    apply_layout(&mut fix, LayoutKind::Components, &o1).unwrap();
    clean(&fix, "components no-arrangement remove_overlaps");
    assert_rigid_translations(&base, &fix, 1e-7);
    let after = comp_boxes(&fix);
    assert!(
        min_box_gap(&after) >= 25.0 - 1e-6,
        "remove_overlaps should separate the component boxes with the spacing gap"
    );
    assert_ne!(
        fix, base,
        "overlapping components should have been moved apart"
    );

    // A no-op second run: boxes already separated by >= spacing stay put.
    let once = fix.clone();
    apply_layout(&mut fix, LayoutKind::Components, &o1).unwrap();
    assert_eq!(
        fix, once,
        "already separated components should not move further"
    );
    clean(&fix, "components no-arrangement remove_overlaps idempotent");
}

#[test]
fn components_from_sketch_orders_by_original_centres() {
    // Three isolated components, x order 1, 2, 0; y order 1, 2, 0 as well.
    let build = || -> Graph {
        let mut g = Graph::new();
        g.add_node(Node::at("c0", 500.0, 500.0));
        g.add_node(Node::at("c1", 100.0, 100.0));
        g.add_node(Node::at("c2", 300.0, 300.0));
        g
    };
    let base = build();
    // SingleRow, no sketch: component index order (0, 1, 2).
    let mut normal = base.clone();
    let mut o = components_options(ComponentStyle::SingleRow, 20.0);
    apply_layout(&mut normal, LayoutKind::Components, &o).unwrap();
    let box_of = |g: &Graph, node: usize| -> Rect { g.nodes[node].rect() };
    assert!(box_of(&normal, 0).x < box_of(&normal, 1).x);
    assert!(box_of(&normal, 1).x < box_of(&normal, 2).x);

    // SingleRow, from sketch: sorted by original x (1, 2, 0).
    let mut sketch = base.clone();
    o.components.from_sketch = true;
    apply_layout(&mut sketch, LayoutKind::Components, &o).unwrap();
    assert!(box_of(&sketch, 1).x < box_of(&sketch, 2).x);
    assert!(box_of(&sketch, 2).x < box_of(&sketch, 0).x);
    assert_ne!(normal, sketch);

    // SingleColumn, from sketch: sorted by original y (1, 2, 0).
    let mut column = base;
    let mut oc = components_options(ComponentStyle::SingleColumn, 20.0);
    oc.components.from_sketch = true;
    apply_layout(&mut column, LayoutKind::Components, &oc).unwrap();
    assert!(box_of(&column, 1).y < box_of(&column, 2).y);
    assert!(box_of(&column, 2).y < box_of(&column, 0).y);
    clean(&column, "components from sketch column");
}

#[test]
fn components_toplevel_component_spacing_fallback() {
    let base = components_graph();
    // inter_component_spacing is left at its default (40): top-level
    // component_spacing should then be honoured.
    let mut g = base.clone();
    let mut o = components_options(ComponentStyle::SingleRow, 40.0);
    o.component_spacing = 60.0;
    apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
    let gap = min_box_gap(&comp_boxes(&g));
    assert!(
        (gap - 60.0).abs() < 1e-6,
        "top-level component_spacing fallback should give a 60px gap, got {gap}"
    );
    // Setting inter_component_spacing explicitly wins.
    let mut g2 = base;
    let mut o2 = components_options(ComponentStyle::SingleRow, 15.0);
    o2.component_spacing = 90.0;
    apply_layout(&mut g2, LayoutKind::Components, &o2).unwrap();
    let gap2 = min_box_gap(&comp_boxes(&g2));
    assert!(
        (gap2 - 15.0).abs() < 1e-6,
        "explicit inter_component_spacing should win: {gap2}"
    );
}

#[test]
fn components_aspect_ratio_and_screen_ratio_flag() {
    let base = components_graph();
    let run = |aspect: f64, use_screen: bool| -> (Graph, f64) {
        let mut g = base.clone();
        let mut o = components_options(ComponentStyle::PackedRectangle, 25.0);
        o.components.aspect_ratio = aspect;
        o.components.use_screen_aspect_ratio = use_screen;
        apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
        let b = g.all_bounds();
        (g, b.width / b.height)
    };
    let (_, ar_lo) = run(0.5, false);
    let (_, ar_mid) = run(1.5, false);
    let (_, ar_hi) = run(4.0, false);
    assert!(
        ar_hi > ar_mid && ar_mid > ar_lo,
        "aspect_ratio should steer the packed rectangle shape: 0.5 -> {ar_lo:.2}, 1.5 -> {ar_mid:.2}, 4.0 -> {ar_hi:.2}"
    );

    // No screen exists; use_screen_aspect_ratio is documented to use aspect_ratio.
    let (g_false, _) = run(2.0, false);
    let (g_true, _) = run(2.0, true);
    assert_eq!(
        g_false, g_true,
        "use_screen_aspect_ratio should fall back to aspect_ratio"
    );
}

#[test]
fn components_grid_snaps_to_grid_and_keeps_gaps() {
    let base = components_graph();
    let spacing = 25.0;
    let g = 25.0;
    for style in [
        ComponentStyle::MultipleRows,
        ComponentStyle::SingleRow,
        ComponentStyle::SingleColumn,
        ComponentStyle::PackedRectangle,
        ComponentStyle::CompactRectangle,
        ComponentStyle::PackedCircle,
        ComponentStyle::CompactCircle,
    ] {
        let mut graph = base.clone();
        let mut o = components_options(style, spacing);
        o.components.grid = true;
        o.components.grid_spacing = g;
        apply_layout(&mut graph, LayoutKind::Components, &o).unwrap();
        let label = format!("components grid {style:?}");
        clean(&graph, &label);
        assert_rigid_translations(&base, &graph, 1e-7);
        let boxes = comp_boxes(&graph);
        for b in &boxes {
            let qx = (b.x / g).round() * g;
            let qy = (b.y / g).round() * g;
            assert!(
                (b.x - qx).abs() < 1e-6 && (b.y - qy).abs() < 1e-6,
                "{label}: component top-left ({}, {}) is not on the {g}px grid",
                b.x,
                b.y
            );
        }
        let gap = min_box_gap(&boxes);
        assert!(
            gap >= spacing - 1e-6,
            "{label}: grid placement created a gap {gap} smaller than {spacing}"
        );
        let mut again = base.clone();
        apply_layout(&mut again, LayoutKind::Components, &o).unwrap();
        assert_eq!(graph, again, "{label}: not deterministic");
    }
}

#[test]
fn components_remove_overlaps_repairs_internal_node_overlaps() {
    // One component whose nodes overlap initially, plus a clean second
    // component.  With remove_overlaps the internal nodes must be separated
    // before/while the component is arranged.
    let mut g = Graph::new();
    let a = g.add_node(Node::new("a", Point::new(0.0, 0.0), 80.0, 40.0));
    let b = g.add_node(Node::new("b", Point::new(10.0, 0.0), 80.0, 40.0));
    let c = g.add_node(Node::new("c", Point::new(0.0, 10.0), 80.0, 40.0));
    g.add_edge(a, b);
    g.add_edge(b, c);
    let d = g.add_node(Node::new("d", Point::new(500.0, 200.0), 80.0, 40.0));
    let e = g.add_node(Node::new("e", Point::new(620.0, 200.0), 80.0, 40.0));
    g.add_edge(d, e);
    assert!(
        !node_overlaps(&g, 0.0).is_empty(),
        "fixture should start with overlaps"
    );
    let base = g.clone();

    let mut o = components_options(ComponentStyle::SingleRow, 30.0);
    apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
    clean(&g, "components internal overlap repair");
    let boxes = comp_boxes(&g);
    assert!(min_box_gap(&boxes) >= 30.0 - 1e-6);
    // Nodes that started in the same component stay in the same component.
    assert_eq!(g.connected_components(), base.connected_components());

    // Determinism.
    let mut again = base.clone();
    apply_layout(&mut again, LayoutKind::Components, &o).unwrap();
    assert_eq!(g, again);

    // With remove_overlaps disabled the internal overlaps are not repaired
    // (the packing styles still separate the components).
    let mut keep = base;
    o.components.remove_overlaps = false;
    o.components.style = ComponentStyle::NoArrangement;
    let snapshot = keep.clone();
    apply_layout(&mut keep, LayoutKind::Components, &o).unwrap();
    assert_eq!(
        keep, snapshot,
        "NoArrangement + !remove_overlaps leaves internal overlaps"
    );
}

#[test]
fn components_translate_internal_routes_and_labels() {
    let mut g = Graph::new();
    let a = g.add_node(Node::new("a", Point::new(100.0, 100.0), 80.0, 40.0));
    let b = g.add_node(Node::new("b", Point::new(200.0, 100.0), 80.0, 40.0));
    let c = g.add_node(Node::new("c", Point::new(500.0, 300.0), 80.0, 40.0));
    let d = g.add_node(Node::new("d", Point::new(600.0, 300.0), 80.0, 40.0));
    g.add_edge(a, b);
    g.add_edge(c, d);
    let old0 = vec![
        Point::new(140.0, 100.0),
        Point::new(150.0, 70.0),
        Point::new(160.0, 100.0),
    ];
    g.edges[0].route = old0.clone();
    g.edges[0]
        .labels
        .push(EdgeLabel::new("L", 20.0, 10.0).with_position(Point::new(150.0, 85.0)));
    g.edges[1].route = vec![Point::new(540.0, 300.0), Point::new(560.0, 300.0)];
    let base = g.clone();
    let o = components_options(ComponentStyle::SingleRow, 30.0);
    apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
    // Component {a,b} moved by delta; its route and label must move with it.
    let delta = g.nodes[b].center - base.nodes[b].center;
    assert!(
        delta.x != 0.0 || delta.y != 0.0,
        "SingleRow should arrange the blocks"
    );
    for (old, new) in old0.iter().zip(g.edges[0].route.iter()) {
        assert!((new.x - (old.x + delta.x)).abs() < 1e-9);
        assert!((new.y - (old.y + delta.y)).abs() < 1e-9);
    }
    assert_eq!(
        g.edges[0].labels[0].position,
        Some(Point::new(150.0 + delta.x, 85.0 + delta.y))
    );
    // The second component's route is translated by its own delta.
    let delta2 = g.nodes[d].center - base.nodes[d].center;
    assert!((g.edges[1].route[0].x - (540.0 + delta2.x)).abs() < 1e-9);
}

#[test]
fn components_empty_singleton_and_single_component() {
    let mut empty = Graph::new();
    for style in ALL_STYLES {
        let o = components_options(style, 25.0);
        apply_layout(&mut empty, LayoutKind::Components, &o).unwrap();
    }
    assert!(empty.nodes.is_empty());

    // A single isolated node (one component) is left in place by every style.
    for style in ALL_STYLES {
        let mut g = Graph::new();
        g.add_node(Node::new("only", Point::new(123.0, -45.0), 70.0, 40.0));
        let o = components_options(style, 25.0);
        apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
        assert_eq!(
            g.nodes[0].center,
            Point::new(123.0, -45.0),
            "singleton moved for {style:?}"
        );
        clean(&g, "components singleton");
    }

    // A single two-node component: arrangement leaves it where it is.
    for style in ALL_STYLES {
        let mut g = Graph::new();
        g.add_node(Node::new("a", Point::new(10.0, 20.0), 60.0, 30.0));
        g.add_node(Node::new("b", Point::new(90.0, 20.0), 60.0, 30.0));
        g.add_edge(0, 1);
        let o = components_options(style, 25.0);
        apply_layout(&mut g, LayoutKind::Components, &o).unwrap();
        assert_eq!(g.nodes[0].center, Point::new(10.0, 20.0));
        assert_eq!(g.nodes[1].center, Point::new(90.0, 20.0));
        clean(&g, "components two-node single component");
    }
}

// ===========================================================================
// Random
// ===========================================================================

fn random_graph(n: usize) -> Graph {
    let mut g = Graph::new();
    for i in 0..n {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(0.0, 0.0),
            70.0 + (i % 3) as f64 * 15.0,
            40.0 + (i % 2) as f64 * 10.0,
        ));
    }
    for i in 0..n.saturating_sub(1) {
        g.add_edge(i, i + 1);
    }
    g
}

fn rect_inside(inner: &Rect, outer: &Rect, tol: f64) -> bool {
    inner.left() >= outer.left() - tol
        && inner.right() <= outer.right() + tol
        && inner.top() >= outer.top() - tol
        && inner.bottom() <= outer.bottom() + tol
}

#[test]
fn random_explicit_area_contains_rects_and_seed_controls_result() {
    let base = random_graph(12);
    let mut g = base.clone();
    let mut o = LayoutOptions::default();
    o.random.width = Some(700.0);
    o.random.height = Some(450.0);
    o.random.origin = Some(Point::new(10.0, 20.0));
    o.random.allow_overlaps = true;
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    let area = Rect::new(10.0, 20.0, 700.0, 450.0);
    for (i, node) in g.nodes.iter().enumerate() {
        assert!(
            area.contains_point(node.center),
            "node {i} centre outside area: {:?}",
            node.center
        );
        let r = node.rect();
        assert!(
            rect_inside(&r, &area, 1e-6),
            "node {i} rect {r:?} not inside area {area:?}"
        );
        assert!(node.center.is_finite());
    }
    // Node sizes and topology untouched.
    for (a, b) in base.nodes.iter().zip(g.nodes.iter()) {
        assert_eq!(a.width, b.width);
        assert_eq!(a.height, b.height);
    }
    assert_eq!(base.edges.len(), g.edges.len());

    // Same seed -> identical; different seed -> different centres.
    let mut same = base.clone();
    apply_layout(&mut same, LayoutKind::Random, &o).unwrap();
    assert_eq!(
        g, same,
        "random layout must be deterministic for a fixed seed"
    );
    let mut other = base.clone();
    let mut o2 = o.clone();
    o2.seed = o.seed.wrapping_add(7);
    apply_layout(&mut other, LayoutKind::Random, &o2).unwrap();
    assert_ne!(
        centers(&g),
        centers(&other),
        "different seeds should move nodes differently"
    );
}

#[test]
fn random_no_overlap_grid_respects_sizes_and_spacing() {
    let base = random_graph(12);
    let mut g = base.clone();
    let mut o = LayoutOptions::default();
    o.random.width = Some(800.0);
    o.random.height = Some(500.0);
    o.random.origin = Some(Point::new(0.0, 0.0));
    o.random.allow_overlaps = false;
    o.node_distance = 20.0;
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    clean(&g, "random no-overlap");
    assert!(
        node_overlaps(&g, 0.0).is_empty(),
        "allow_overlaps=false must not leave overlaps"
    );
    let area = Rect::new(0.0, 0.0, 800.0, 500.0);
    for (i, node) in g.nodes.iter().enumerate() {
        assert!(
            rect_inside(&node.rect(), &area, 1e-6),
            "node {i} outside explicit area"
        );
    }
    // Every pair keeps the requested gap along at least one axis.
    for i in 0..g.nodes.len() {
        for j in i + 1..g.nodes.len() {
            let a = &g.nodes[i];
            let b = &g.nodes[j];
            let dx = (a.center.x - b.center.x).abs();
            let dy = (a.center.y - b.center.y).abs();
            let need_x = (a.width + b.width) * 0.5 + 20.0;
            let need_y = (a.height + b.height) * 0.5 + 20.0;
            assert!(
                dx >= need_x - 1e-6 || dy >= need_y - 1e-6,
                "nodes {i} and {j} are closer than the requested 20px gap"
            );
        }
    }
    // Determinism and seed sensitivity.
    let mut again = base.clone();
    apply_layout(&mut again, LayoutKind::Random, &o).unwrap();
    assert_eq!(g, again);
    let mut other = base.clone();
    let mut o2 = o.clone();
    o2.seed = o.seed.wrapping_add(99);
    apply_layout(&mut other, LayoutKind::Random, &o2).unwrap();
    assert_ne!(centers(&g), centers(&other));
}

#[test]
fn random_allow_overlaps_true_can_overlap_but_stays_inside() {
    let mut g = Graph::new();
    for i in 0..20 {
        g.add_node(Node::new(format!("n{i}"), Point::new(0.0, 0.0), 70.0, 40.0));
    }
    for i in 0..19 {
        g.add_edge(i, i + 1);
    }
    let base = g.clone();
    let mut o = LayoutOptions::default();
    o.random.width = Some(250.0);
    o.random.height = Some(160.0);
    o.random.origin = Some(Point::new(0.0, 0.0));
    o.random.allow_overlaps = true;
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    let area = Rect::new(0.0, 0.0, 250.0, 160.0);
    for (i, node) in g.nodes.iter().enumerate() {
        assert!(
            area.contains_point(node.center),
            "node {i} centre outside area"
        );
    }
    assert!(
        !node_overlaps(&g, 0.0).is_empty(),
        "20 large nodes in a small area with allow_overlaps=true should overlap"
    );

    // allow_overlaps=false in a feasible area must be overlap-free and inside.
    let mut clean_g = base;
    let mut o2 = o.clone();
    o2.random.allow_overlaps = false;
    o2.random.width = Some(1000.0);
    o2.random.height = Some(700.0);
    apply_layout(&mut clean_g, LayoutKind::Random, &o2).unwrap();
    clean(&clean_g, "random no overlap in feasible area");
    assert!(node_overlaps(&clean_g, 0.0).is_empty());
    let big = Rect::new(0.0, 0.0, 1000.0, 700.0);
    for node in &clean_g.nodes {
        assert!(big.contains_point(node.center));
        assert!(rect_inside(&node.rect(), &big, 1e-6));
    }
}

#[test]
fn random_selected_only_and_fixed_nodes() {
    let mut g = Graph::new();
    for i in 0..8 {
        g.add_node(Node::new(
            format!("n{i}"),
            Point::new(i as f64 * 180.0, (i % 2) as f64 * 140.0),
            70.0,
            40.0,
        ));
    }
    for i in 0..7 {
        g.add_edge(i, i + 1);
    }
    // Pre-existing routes/labels: edge 1-2 touches a moved node, edge 6-7 does not.
    g.edges[1].route = vec![Point::new(190.0, 0.0), Point::new(250.0, 0.0)];
    g.edges[1]
        .labels
        .push(EdgeLabel::new("moved", 20.0, 10.0).with_position(Point::new(220.0, 0.0)));
    g.edges[6].route = vec![Point::new(1090.0, 140.0), Point::new(1150.0, 140.0)];
    g.edges[6]
        .labels
        .push(EdgeLabel::new("kept", 20.0, 10.0).with_position(Point::new(1120.0, 140.0)));
    let base = g.clone();
    let mut o = LayoutOptions::default();
    o.random.width = Some(500.0);
    o.random.height = Some(320.0);
    o.random.origin = Some(Point::new(0.0, 0.0));
    o.random.selected_only = true;
    o.random.allow_overlaps = true;
    o.selected_nodes = vec![1, 2];
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    let moved: [usize; 2] = [1, 2];
    for i in 0..8 {
        if !moved.contains(&i) {
            assert_eq!(
                g.nodes[i].center, base.nodes[i].center,
                "unselected node {i} moved"
            );
        } else {
            assert!(
                g.nodes[i].center.x >= 0.0 && g.nodes[i].center.x <= 500.0,
                "selected node {i} outside area"
            );
        }
    }
    assert!(
        moved
            .iter()
            .any(|&i| g.nodes[i].center != base.nodes[i].center),
        "selected nodes should move"
    );
    // Edge 1-2 is incident to a moved node: route cleared, label position reset.
    assert!(g.edges[1].route.is_empty());
    assert_eq!(g.edges[1].labels[0].position, None);
    // Edge 6-7 is untouched: route and label remain.
    assert_eq!(g.edges[6].route, base.edges[6].route);
    assert_eq!(
        g.edges[6].labels[0].position,
        base.edges[6].labels[0].position
    );

    // Empty selection is a no-op.
    let mut empty = base.clone();
    let mut oe = o.clone();
    oe.selected_nodes = Vec::new();
    apply_layout(&mut empty, LayoutKind::Random, &oe).unwrap();
    assert_eq!(empty, base);

    // Explicit fixed nodes are never moved even when selected_only is off.
    let mut pinned = base.clone();
    let mut op = LayoutOptions::default();
    op.random.width = Some(900.0);
    op.random.height = Some(500.0);
    op.random.origin = Some(Point::new(0.0, 0.0));
    op.random.allow_overlaps = true;
    op.fixed_nodes = vec![0, 3, 5];
    apply_layout(&mut pinned, LayoutKind::Random, &op).unwrap();
    for i in [0usize, 3, 5] {
        assert_eq!(
            pinned.nodes[i].center, base.nodes[i].center,
            "fixed node {i} moved"
        );
    }
    let moved_any = (0..8)
        .filter(|i| ![0usize, 3, 5].contains(i))
        .any(|i| pinned.nodes[i].center != base.nodes[i].center);
    assert!(moved_any);
}

#[test]
fn random_area_derivation_and_partial_dimensions() {
    // A graph with a known content box; the derived area is centred on its centre.
    let base = random_graph(8);
    let bounds = base.all_bounds();
    let center = bounds.center();

    // width only -> height = width / aspect_ratio (1.5 by default)
    let mut g = base.clone();
    let mut o = LayoutOptions::default();
    o.random.width = Some(600.0);
    o.random.allow_overlaps = true;
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    let h = 600.0 / 1.5;
    for n in &g.nodes {
        assert!(
            (n.center.x - center.x).abs() <= 300.0 + 1e-6,
            "width-only area x range violated: {:?}",
            n.center
        );
        assert!(
            (n.center.y - center.y).abs() <= h * 0.5 + 1e-6,
            "width-only area y range violated: {:?}",
            n.center
        );
        assert!(rect_inside(
            &n.rect(),
            &Rect::new(center.x - 300.0, center.y - h * 0.5, 600.0, h),
            1e-6
        ));
    }

    // height only -> width = height * aspect_ratio
    let mut g2 = base.clone();
    let mut o2 = LayoutOptions::default();
    o2.random.height = Some(300.0);
    o2.random.aspect_ratio = 2.0;
    o2.random.allow_overlaps = true;
    apply_layout(&mut g2, LayoutKind::Random, &o2).unwrap();
    for n in &g2.nodes {
        assert!((n.center.x - center.x).abs() <= 300.0 + 1e-6);
        assert!((n.center.y - center.y).abs() <= 150.0 + 1e-6);
    }

    // No explicit dimensions: derived area is at least the existing bounds and
    // an overlap-free placement must be possible.
    let mut g3 = base.clone();
    let mut o3 = LayoutOptions::default();
    o3.random.allow_overlaps = false;
    apply_layout(&mut g3, LayoutKind::Random, &o3).unwrap();
    clean(&g3, "random derived area");
    assert!(node_overlaps(&g3, 0.0).is_empty());
    let b3 = g3.all_bounds();
    assert!(b3.width >= bounds.width * 0.9 && b3.height >= bounds.height * 0.9);
    let mut again = base.clone();
    apply_layout(&mut again, LayoutKind::Random, &o3).unwrap();
    assert_eq!(g3, again);

    // Derived dimensions with an explicit origin: everything starts at the
    // origin and extends right/down.
    let mut g4 = base.clone();
    let mut o4 = LayoutOptions::default();
    o4.random.origin = Some(Point::new(50.0, 70.0));
    o4.random.allow_overlaps = true;
    apply_layout(&mut g4, LayoutKind::Random, &o4).unwrap();
    for n in &g4.nodes {
        assert!(n.center.x >= 50.0 && n.center.y >= 70.0);
    }
}

#[test]
fn random_clears_routes_and_label_positions_and_handles_degenerate_inputs() {
    let mut g = random_graph(5);
    g.edges[0].route = vec![
        Point::new(0.0, 0.0),
        Point::new(10.0, 10.0),
        Point::new(20.0, 0.0),
    ];
    g.edges[0]
        .labels
        .push(EdgeLabel::new("L", 20.0, 10.0).with_position(Point::new(5.0, 5.0)));
    let mut o = LayoutOptions::default();
    o.random.width = Some(400.0);
    o.random.height = Some(300.0);
    o.random.origin = Some(Point::new(0.0, 0.0));
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    for (i, e) in g.edges.iter().enumerate() {
        assert!(
            e.route.is_empty(),
            "edge {i} route should be cleared after random layout"
        );
        for l in &e.labels {
            assert_eq!(l.position, None, "edge label position should be reset");
        }
    }
    clean(&g, "random route clearing");

    // Empty graph.
    let mut empty = Graph::new();
    apply_layout(&mut empty, LayoutKind::Random, &LayoutOptions::default()).unwrap();
    assert!(empty.nodes.is_empty());

    // Singleton: deterministic, inside an explicit area, seed sensitive.
    let build = || -> Graph {
        let mut s = Graph::new();
        s.add_node(Node::new("only", Point::new(0.0, 0.0), 60.0, 30.0));
        s
    };
    let mut s1 = build();
    let mut os = LayoutOptions::default();
    os.random.width = Some(300.0);
    os.random.height = Some(200.0);
    os.random.origin = Some(Point::new(0.0, 0.0));
    os.random.allow_overlaps = false;
    apply_layout(&mut s1, LayoutKind::Random, &os).unwrap();
    let area = Rect::new(0.0, 0.0, 300.0, 200.0);
    assert!(area.contains_point(s1.nodes[0].center));
    assert!(rect_inside(&s1.nodes[0].rect(), &area, 1e-6));
    let mut s2 = build();
    apply_layout(&mut s2, LayoutKind::Random, &os).unwrap();
    assert_eq!(s1, s2);
    let mut s3 = build();
    let mut os3 = os.clone();
    os3.seed = os.seed.wrapping_add(5);
    apply_layout(&mut s3, LayoutKind::Random, &os3).unwrap();
    assert_ne!(centers(&s1), centers(&s3));
}

#[test]
fn random_fixed_nodes_with_overlap_free_grid() {
    let mut g = random_graph(7);
    let mut o = LayoutOptions::default();
    o.random.width = Some(900.0);
    o.random.height = Some(550.0);
    o.random.origin = Some(Point::new(0.0, 0.0));
    o.random.allow_overlaps = false;
    o.node_distance = 20.0;
    o.fixed_nodes = vec![0, 4];
    // Put the fixed nodes inside the area first so rejection sampling actually
    // has to avoid them (their positions must not change).
    g.nodes[0].center = Point::new(200.0, 200.0);
    g.nodes[4].center = Point::new(600.0, 300.0);
    let fixed_pos: Vec<Point> = [0usize, 4].iter().map(|&i| g.nodes[i].center).collect();
    apply_layout(&mut g, LayoutKind::Random, &o).unwrap();
    clean(&g, "random fixed nodes allow_overlaps=false");
    assert!(
        node_overlaps(&g, 0.0).is_empty(),
        "random placement overlapped a fixed node"
    );
    for (k, &i) in [0usize, 4].iter().enumerate() {
        assert_eq!(g.nodes[i].center, fixed_pos[k], "fixed node {i} moved");
    }
    let area = Rect::new(0.0, 0.0, 900.0, 550.0);
    for (i, n) in g.nodes.iter().enumerate() {
        if i == 0 || i == 4 {
            continue;
        }
        assert!(
            rect_inside(&n.rect(), &area, 1e-6),
            "movable node {i} outside area"
        );
    }
}

#[test]
fn organic_connectivity_communities_cluster_together() {
    // Two K4 cliques joined by a single bridge edge: graph connectivity alone
    // already keeps each clique close, and the modularity-based natural
    // clustering force should tighten the cliques further / separate them.
    let build = || -> Graph {
        let mut g = Graph::new();
        for i in 0..8 {
            g.add_node(Node::at(format!("n{i}"), 0.0, 0.0));
        }
        for &(a, b) in &[
            (0, 1),
            (0, 2),
            (0, 3),
            (1, 2),
            (1, 3),
            (2, 3),
            (4, 5),
            (4, 6),
            (4, 7),
            (5, 6),
            (5, 7),
            (6, 7),
            (3, 4),
        ] {
            g.add_edge(a, b);
        }
        g
    };
    let stats = |g: &Graph| -> (f64, f64) {
        let mut intra = (0.0, 0usize);
        let mut inter = (0.0, 0usize);
        for i in 0..8 {
            for j in i + 1..8 {
                let same = (i < 4) == (j < 4);
                let d = g.nodes[i].center.distance(g.nodes[j].center);
                if same {
                    intra.0 += d;
                    intra.1 += 1;
                } else {
                    inter.0 += d;
                    inter.1 += 1;
                }
            }
        }
        (intra.0 / intra.1 as f64, inter.0 / inter.1 as f64)
    };
    let mut on = build();
    apply_layout(&mut on, LayoutKind::Organic, &LayoutOptions::default()).unwrap();
    clean(&on, "organic connectivity clustering");
    let mut off = build();
    let mut o = LayoutOptions::default();
    o.organic.natural_clustering = false;
    apply_layout(&mut off, LayoutKind::Organic, &o).unwrap();
    let (intra_on, inter_on) = stats(&on);
    let (intra_off, inter_off) = stats(&off);
    assert!(
        intra_on < intra_off * 0.98,
        "connectivity clustering should tighten the cliques: {intra_on:.1} vs {intra_off:.1}"
    );
    assert!(
        inter_on > inter_off * 1.02,
        "connectivity clustering should separate the cliques: {inter_on:.1} vs {inter_off:.1}"
    );
    assert_ne!(on, off);
}
