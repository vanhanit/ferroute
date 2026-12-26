// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use proptest::collection::vec;
use proptest::prelude::*;

fn p(x: Coord, y: Coord) -> Point {
    Point::new(x, y)
}

fn star(scale: i64, ox: i64, oy: i64, angles: &[u32], radii: &[u32]) -> Polygon {
    let mut a: Vec<u32> = angles.to_vec();
    a.sort_unstable();
    a.dedup();
    let pts = a
        .iter()
        .enumerate()
        .map(|(i, &t)| {
            let ang = f64::from(t) / f64::from(u32::MAX) * std::f64::consts::TAU;
            let r = (scale / 8 + i64::from(radii[i % radii.len()]) % (scale / 2).max(1)) as f64;
            p(ox + (r * ang.cos()).round() as i64, oy + (r * ang.sin()).round() as i64)
        })
        .collect();
    Polygon::new(pts)
}

fn stair(scale: i64, ox: i64, oy: i64, cols: &[(u8, u8)]) -> Polygon {
    let unit = (scale / 80).max(1);
    let mut xs = vec![0i64];
    for &(w, _) in cols {
        xs.push(xs[xs.len() - 1] + (i64::from(w % 4) + 1) * unit);
    }
    let h = |i: usize| (i64::from(cols[i].1 % 10) + 1) * unit;
    let k = cols.len();
    let mut pts = Vec::new();
    for &x in &xs {
        pts.push(p(ox + x, oy));
    }
    for i in (0..k).rev() {
        pts.push(p(ox + xs[i + 1], oy + h(i)));
        pts.push(p(ox + xs[i], oy + h(i)));
    }
    Polygon::new(pts)
}

fn arb_poly() -> impl Strategy<Value = Polygon> {
    (
        prop_oneof![Just(40i64), Just(1000), Just(1 << 22), Just(1 << 28)],
        -(1i64 << 29)..(1i64 << 29),
        -(1i64 << 29)..(1i64 << 29),
        any::<bool>(),
        vec(any::<u32>(), 3..40),
        vec(any::<u32>(), 1..8),
        vec((any::<u8>(), any::<u8>()), 1..30),
    )
        .prop_map(|(scale, ox, oy, is_star, angles, radii, cols)| {
            if is_star { star(scale, ox, oy, &angles, &radii) } else { stair(scale, ox, oy, &cols) }
        })
}

#[derive(Clone, Debug)]
struct PSel(u8, u32, u32, i8, i8);

fn arb_psel() -> impl Strategy<Value = PSel> {
    (0u8..5, any::<u32>(), any::<u32>(), -3i8..=3, -3i8..=3)
        .prop_map(|(a, b, c, d, e)| PSel(a, b, c, d, e))
}

fn pick(poly: &Polygon, s: &PSel) -> Point {
    let n = poly.pts.len();
    let a = poly.pts[s.1 as usize % n];
    let b = poly.pts[(s.1 as usize + 1) % n];
    let bb = poly.bbox().unwrap().inflate(3);
    let base = match s.0 {
        0 => a,
        1 => p((a.x + b.x).div_euclid(2), (a.y + b.y).div_euclid(2)),
        2 => {
            let t = i64::from(s.2 % 1000);
            p(a.x + (b.x - a.x) * t / 1000, a.y + (b.y - a.y) * t / 1000)
        }
        3 => p(
            bb.min.x + i64::from(s.2) % (bb.max.x - bb.min.x + 1),
            bb.min.y + i64::from(s.1) % (bb.max.y - bb.min.y + 1),
        ),
        // a point on the horizontal line through a vertex, anywhere along x
        _ => p(bb.min.x + i64::from(s.2) % (bb.max.x - bb.min.x + 1), a.y),
    };
    p(base.x + i64::from(s.3), base.y + i64::from(s.4))
}

fn hull_of(poly: &Polygon, a: &PSel, b: &PSel, capsule: bool, r: Coord) -> Hull {
    let (pa, pb) = (pick(poly, a), pick(poly, b));
    if capsule { Hull::capsule(pa, pb, r) } else { Hull::disk(pa, r) }
}

fn clearance_of(sel: u8, v: u32) -> Coord {
    match sel % 3 {
        0 => 0,
        1 => Coord::from(v % 100),
        _ => Coord::from(v % 1_000_000),
    }
}

fn cfg() -> ProptestConfig {
    ProptestConfig::with_cases(2500)
}

proptest! {
    #![proptest_config(cfg())]

    #[test]
    fn contains_matches(poly in arb_poly(), sels in vec(arb_psel(), 1..30)) {
        let idx = PolyIndex::new(&poly);
        for s in &sels {
            let q = pick(&poly, s);
            prop_assert_eq!(idx.contains(q), poly.contains(q), "{:?}", q);
        }
        for &v in &poly.pts {
            prop_assert_eq!(idx.contains(v), poly.contains(v));
        }
    }

    #[test]
    fn hull_queries_match(
        poly in arb_poly(),
        a in arb_psel(), b in arb_psel(),
        capsule in any::<bool>(),
        r in prop_oneof![0i64..50, 0i64..3000, 0i64..1_000_000],
        csel in any::<u8>(), cv in any::<u32>(),
    ) {
        let idx = PolyIndex::new(&poly);
        let h = hull_of(&poly, &a, &b, capsule, r);
        let c = clearance_of(csel, cv);
        prop_assert_eq!(idx.hull_violates(&h, c), poly.hull_violates(&h, c));
        prop_assert_eq!(idx.hull_violates(&h, 0), poly.hull_violates(&h, 0));
        prop_assert_eq!(
            idx.contains_hull_with_clearance(&h, c),
            poly.contains_hull_with_clearance(&h, c)
        );
        let ctr = pick(&poly, &a);
        prop_assert_eq!(idx.contains_disk(ctr, r), poly.contains_disk(ctr, r));
    }

    #[test]
    fn intersects_matches(
        a in arb_poly(), other in arb_poly(),
        mode in 0u8..6, dx in -2i64..=2, dy in -2i64..=2, vi in any::<u32>(), vj in any::<u32>(),
    ) {
        let bb = a.bbox().unwrap();
        let (w, h) = (bb.max.x - bb.min.x, bb.max.y - bb.min.y);
        let b = match mode {
            0 => other,
            1 => a.translated(p(w + dx, dy)),
            2 => a.translated(p(dx, h + dy)),
            3 => {
                let c = bb.center();
                Polygon::new(a.pts.iter().map(|&q| p(c.x + (q.x - c.x) / 2, c.y + (q.y - c.y) / 2)).collect())
            }
            4 => a.translated(p(dx * w / 3, dy * h / 3)),
            _ => {
                let u = a.pts[vi as usize % a.pts.len()];
                let v = a.pts[vj as usize % a.pts.len()];
                a.translated(v - u)
            }
        };
        let (ia, ib) = (PolyIndex::new(&a), PolyIndex::new(&b));
        prop_assert_eq!(ia.intersects(&ib), a.intersects(&b));
        prop_assert_eq!(ib.intersects(&ia), b.intersects(&a));
    }
}

#[test]
fn degenerate_polygons() {
    let h = Hull::disk(p(0, 0), 10);
    for pts in [vec![], vec![p(3, 3)], vec![p(0, 0), p(10, 0)]] {
        let poly = Polygon::new(pts);
        let idx = PolyIndex::new(&poly);
        for q in [p(0, 0), p(5, 0), p(3, 3), p(100, 100)] {
            assert_eq!(idx.contains(q), poly.contains(q));
        }
        for c in [0, 1, 20] {
            assert_eq!(idx.hull_violates(&h, c), poly.hull_violates(&h, c));
            assert_eq!(
                idx.contains_hull_with_clearance(&h, c),
                poly.contains_hull_with_clearance(&h, c)
            );
        }
        assert_eq!(idx.contains_disk(p(0, 0), 1), poly.contains_disk(p(0, 0), 1));
        let sq = Polygon::from_rect(Rect::new(p(-5, -5), p(5, 5)));
        let isq = PolyIndex::new(&sq);
        assert!(!idx.intersects(&isq));
        assert!(!isq.intersects(&idx));
    }
}

#[test]
fn zero_height_bbox() {
    // Three collinear horizontal points: zero-height bbox, no interior.
    let poly = Polygon::new(vec![p(0, 7), p(50, 7), p(100, 7)]);
    let idx = PolyIndex::new(&poly);
    for q in [p(0, 7), p(25, 7), p(100, 7), p(101, 7), p(50, 8), p(50, 6)] {
        assert_eq!(idx.contains(q), poly.contains(q), "{q:?}");
    }
    for r in [0, 1, 5] {
        for c in [0, 1, 10] {
            let h = Hull::capsule(p(40, 0), p(60, 20), r);
            assert_eq!(idx.hull_violates(&h, c), poly.hull_violates(&h, c));
        }
    }
    let other = Polygon::from_rect(Rect::new(p(40, 0), p(60, 7)));
    assert_eq!(idx.intersects(&PolyIndex::new(&other)), poly.intersects(&other));
}

#[test]
fn large_staircase_is_consistent() {
    let cols: Vec<(u8, u8)> =
        (0..3000u32).map(|i| ((i * 7 % 251) as u8, (i * 13 % 241) as u8)).collect();
    let poly = stair(1 << 28, -(1 << 27), 0, &cols);
    let idx = PolyIndex::new(&poly);
    let bb = poly.bbox().unwrap();
    let (w, h) = (bb.max.x - bb.min.x, bb.max.y - bb.min.y);
    for i in 0..400i64 {
        let q = p(bb.min.x + i * 7_919 % w, bb.min.y + i * 104_729 % h);
        assert_eq!(idx.contains(q), poly.contains(q));
        let hull = Hull::disk(q, 500 + i);
        assert_eq!(idx.hull_violates(&hull, 1_000), poly.hull_violates(&hull, 1_000));
    }
}

#[test]
fn a_distance_within_reach_is_that_to_the_nearest_of_all_edges() {
    let cols: Vec<(u8, u8)> =
        (0..300u32).map(|i| ((i * 7 % 251) as u8, (i * 13 % 241) as u8)).collect();
    let poly = stair(1 << 28, -(1 << 27), 0, &cols);
    let idx = PolyIndex::new(&poly);
    let bb = poly.bbox().unwrap();
    let (w, h) = (bb.max.x - bb.min.x, bb.max.y - bb.min.y);
    let mut near = 0;
    for i in 0..400i64 {
        let q = p(bb.min.x + i * 7_919 % w, bb.min.y + i * 104_729 % h);
        let hull = Hull::disk(q, 500 + i);
        let all = poly
            .edges()
            .map(|e| hull.distance(&Hull::capsule(e.a, e.b, 0)))
            .fold(f64::INFINITY, f64::min);
        for within in [1i64, 1 << 12, 1 << 20, 1 << 24] {
            let found = idx.edge_distance(&hull, within);
            if all < within as f64 {
                assert_eq!(found.to_bits(), all.to_bits());
                near += 1;
            } else {
                assert!(found >= within as f64);
            }
        }
    }
    assert!(near > 100, "{near}");
}
