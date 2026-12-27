// SPDX-License-Identifier: AGPL-3.0-only
//! `Polygon::inset`: every side moves inwards by the same distance.
use ferroute_geom::{Point, Polygon};

fn poly(v: &[(i64, i64)]) -> Polygon {
    Polygon::new(v.iter().map(|&(x, y)| Point::new(x, y)).collect())
}

#[test]
fn a_stepped_outline_moves_in_on_every_side() {
    let l = [(0, 0), (4000, 0), (4000, 1000), (2000, 1000), (2000, 3000), (0, 3000)];
    let want = [(10, 10), (3990, 10), (3990, 990), (1990, 990), (1990, 2990), (10, 2990)];
    assert_eq!(poly(&l).inset(10), Some(poly(&want)));
    // The other winding gives the same shape.
    let back = |v: &[(i64, i64)]| poly(&v.iter().rev().copied().collect::<Vec<_>>());
    assert_eq!(back(&l).inset(10), Some(back(&want)));
}

#[test]
fn sides_too_short_for_the_distance_are_refused() {
    assert_eq!(poly(&[(0, 0), (100, 0), (100, 15), (0, 15)]).inset(10), None);
    assert_eq!(poly(&[(0, 0), (100, 0), (200, 0)]).inset(10), None, "no area");
}
