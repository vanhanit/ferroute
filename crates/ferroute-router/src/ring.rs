// SPDX-License-Identifier: AGPL-3.0-only
//! Which lattice nodes a piece of copper keeps other nets off.
//!
//! Copper on the lattice consists of nodes and of steps between them. Two pieces that do not
//! cross come closest at an end of one of them, and the ends of a step are nodes. A node is
//! level with the inside of a step only in one case: with the middle of a diagonal one. So
//! two nets keep their distance if their nodes do ([`disc`]) and no node of one is too close
//! to the [middle](beside) of a diagonal step of the other. Two steps cross only at their
//! middles, and then each has its ends beside the other's.
//!
//! Copper that is not on the lattice (break-outs) has ends of its own, which can be level with
//! the inside of any step: [`guard`].

use crate::grid::{Grid, NodeIdx};
use ferroute_geom::{
    Coord, Dir8, Point, Rect, Segment, point_segment_dist, point_segment_dist_lt,
    segment_segment_dist_lt,
};
use rustc_hash::FxHashSet;

/// Planar steps from one node to another.
pub type Offset = (i32, i32);

/// Lattice nodes on grid layer `l` closer than `dist` to one of `segs`, sorted.
#[must_use]
pub fn around(grid: &Grid, l: u32, segs: &[Segment], dist: Coord) -> Vec<NodeIdx> {
    let mut out = Vec::new();
    for &seg in segs {
        let Some((a0, b0, a1, b1)) = grid.index_range(seg.bbox().inflate(dist)) else {
            continue;
        };
        for j in b0..=b1 {
            for i in a0..=a1 {
                if point_segment_dist_lt(grid.pos_ij(i, j), seg, dist) {
                    out.push(grid.idx(i, j, l));
                }
            }
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

/// The nodes on grid layer `l` to keep other nets off so that no node of theirs is closer than
/// `nodes` to `segs` and no step closer than `steps`, sorted.
///
/// Of a step that comes too close between two nodes that do not, the nearer one is taken. A
/// margin of half a diagonal on all nodes would be safe as well, but it reaches into the
/// break-outs of the neighbours in a fine row of pins.
#[must_use]
pub fn guard(grid: &Grid, l: u32, segs: &[Segment], nodes: Coord, steps: Coord) -> Vec<NodeIdx> {
    let mut out = around(grid, l, segs, nodes);
    let mut taken: FxHashSet<NodeIdx> = out.iter().copied().collect();
    let far = |n: NodeIdx| {
        let p = grid.pos(n);
        segs.iter().map(|&s| point_segment_dist(p, s)).fold(f64::INFINITY, f64::min)
    };
    let margin = grid.pitch - grid.pitch / 4; // more than half a diagonal
    for n in around(grid, l, segs, steps + margin) {
        for d in Dir8::ALL {
            let Some(m) = grid.step(n, d) else { continue };
            let step = Segment::new(grid.pos(n), grid.pos(m));
            if taken.contains(&n)
                || taken.contains(&m)
                || !segs.iter().any(|&s| segment_segment_dist_lt(step, s, steps))
            {
                continue;
            }
            let nearer = if (far(m), m) < (far(n), n) { m } else { n };
            taken.insert(nearer);
            out.push(nearer);
        }
    }
    out.sort_unstable();
    out
}

/// The nodes closer than `dist` to a node of a lattice of the given pitch.
#[must_use]
pub fn disc(pitch: Coord, dist: Coord) -> Vec<Offset> {
    round_node(pitch, dist, |grid, at| around(grid, 0, at, dist))
}

/// [`guard`] round a node: also against the middles of other nets' diagonal steps.
#[must_use]
pub fn disc_guarded(pitch: Coord, nodes: Coord, steps: Coord) -> Vec<Offset> {
    round_node(pitch, nodes.max(steps), |grid, at| guard(grid, 0, at, nodes, steps))
}

fn round_node(
    pitch: Coord,
    reach: Coord,
    nodes: impl Fn(&Grid, &[Segment]) -> Vec<NodeIdx>,
) -> Vec<Offset> {
    let mid = reach.max(0) / pitch + 2;
    let at = Point::new(mid * pitch, mid * pitch);
    let area = Rect::new(Point::ORIGIN, Point::new(2 * at.x, 2 * at.y));
    let grid = Grid::covering(area, pitch, vec![ferroute_board::LayerId(0)]);
    let steps = |k: u32| i32::try_from(i64::from(k) - mid).unwrap_or(0);
    let offset = |n: NodeIdx| {
        let (i, j, _) = grid.coords(n);
        (steps(i), steps(j))
    };
    nodes(&grid, &[Segment::new(at, at)]).into_iter().map(offset).collect()
}

/// How many nodes on either side of a diagonal step, level with its middle, are closer than
/// `dist` to it: the first is half a diagonal away, the next one and a half, and so on.
#[must_use]
pub fn beside_count(pitch: Coord, dist: Coord) -> u32 {
    let (p, d) = (i128::from(pitch), i128::from(dist.max(0)));
    let near = |t: &u32| (i128::from(2 * t + 1) * p).pow(2) < 2 * d * d;
    u32::try_from((0..).take_while(near).count()).unwrap_or(u32::MAX)
}

/// The first `count` nodes on either side of the diagonal step from `n` to `m`, level with its
/// middle, as planar nodes of `grid`.
pub fn beside(
    grid: &Grid,
    (i, j): (u32, u32),
    (x, y): (u32, u32),
    count: u32,
) -> impl Iterator<Item = (u32, u32)> {
    let [i, j, x, y] = [i, j, x, y].map(i64::from);
    let (nx, ny) = (i64::from(grid.nx), i64::from(grid.ny));
    (0..i64::from(count))
        .flat_map(move |t| {
            let (a, b) = (t * (x - i), t * (y - j));
            [(x + a, j - b), (i - a, y + b)]
        })
        .filter(move |&(a, b)| (0..nx).contains(&a) && (0..ny).contains(&b))
        .filter_map(|(a, b)| Some((u32::try_from(a).ok()?, u32::try_from(b).ok()?)))
}
