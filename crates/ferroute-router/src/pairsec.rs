// SPDX-License-Identifier: AGPL-3.0-only
//! Section graph of a differential pair: which P and N pads form a *matching pair* (a coupled
//! section can start or end there) and in which order the coupled sections run.
//!
//! Real pairs have more than two pads per net (series resistor, ESD diode, termination,
//! magnetics): the matching pad pairs are the nodes, a minimum spanning tree over them (by
//! distance) gives the natural chain, and every pad that matches nothing is an *extra* that
//! the ordinary router attaches to the coupled copper as a short single-ended stub.

use ferroute_board::{Board, PadId};
use ferroute_geom::Coord;

/// Largest centre distance between the two pads of a matching pair (nm).
pub const MATCH_REACH: Coord = 6_000_000;

/// A P pad and an N pad that sit next to each other (a coupled section can end there).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PadNode {
    pub p: PadId,
    pub n: PadId,
}

impl PadNode {
    /// Midpoint of the two pad centres in nm (`f64`, for distance ranking only).
    #[allow(clippy::cast_precision_loss)]
    fn mid(&self, board: &Board) -> (f64, f64) {
        let (a, b) = (board.pad_position(self.p), board.pad_position(self.n));
        ((a.x as f64 + b.x as f64) / 2.0, (a.y as f64 + b.y as f64) / 2.0)
    }
}

/// Greedy one-to-one matching of `p_pads` and `n_pads` by increasing distance; pairs farther
/// apart than [`MATCH_REACH`] never match. Deterministic (ties by pad id).
#[must_use]
pub fn matching(board: &Board, p_pads: &[PadId], n_pads: &[PadId]) -> Vec<PadNode> {
    let mut all: Vec<(i128, PadId, PadId)> = Vec::new();
    for &p in p_pads {
        for &n in n_pads {
            let d = board.pad_position(p) - board.pad_position(n);
            let d2 = d.dot(d);
            if d2 <= i128::from(MATCH_REACH) * i128::from(MATCH_REACH) {
                all.push((d2, p, n));
            }
        }
    }
    all.sort_by_key(|&(d, p, n)| (d, p.idx(), n.idx()));
    let (mut used_p, mut used_n) = (Vec::new(), Vec::new());
    let mut out = Vec::new();
    for (_, p, n) in all {
        if used_p.contains(&p) || used_n.contains(&n) {
            continue;
        }
        used_p.push(p);
        used_n.push(n);
        out.push(PadNode { p, n });
    }
    out
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    ferroute_geom::detmath::hypot(a.0 - b.0, a.1 - b.1)
}

/// Minimum spanning tree over the node midpoints (Prim, deterministic): `(a, b)` index pairs.
fn mst(mids: &[(f64, f64)]) -> Vec<(usize, usize)> {
    let mut inside = vec![false; mids.len()];
    let mut edges = Vec::new();
    if mids.is_empty() {
        return edges;
    }
    inside[0] = true;
    for _ in 1..mids.len() {
        let mut best: Option<(f64, usize, usize)> = None;
        for a in (0..mids.len()).filter(|&i| inside[i]) {
            for b in (0..mids.len()).filter(|&i| !inside[i]) {
                let d = dist(mids[a], mids[b]);
                if best.is_none_or(|(bd, _, _)| d < bd) {
                    best = Some((d, a, b));
                }
            }
        }
        let Some((_, a, b)) = best else { break };
        inside[b] = true;
        edges.push((a, b));
    }
    edges
}

/// Visiting orders of the nodes to try, best first:
/// 1. the MST as one chain through *all* nodes (only when the tree is a path),
/// 2. the two farthest nodes; the nodes in between become extras (single-ended stubs).
#[must_use]
pub fn orders(board: &Board, nodes: &[PadNode]) -> Vec<Vec<usize>> {
    if nodes.len() < 2 {
        return Vec::new();
    }
    let mids: Vec<(f64, f64)> = nodes.iter().map(|n| n.mid(board)).collect();
    let mut adj = vec![Vec::new(); nodes.len()];
    for (a, b) in mst(&mids) {
        adj[a].push(b);
        adj[b].push(a);
    }
    let mut out = Vec::new();
    if nodes.len() > 2 && adj.iter().all(|v| v.len() <= 2) {
        let start = (0..nodes.len()).find(|&i| adj[i].len() == 1).unwrap_or(0);
        let (mut chain, mut prev, mut cur) = (vec![start], usize::MAX, start);
        while let Some(&next) = adj[cur].iter().find(|&&x| x != prev) {
            chain.push(next);
            (prev, cur) = (cur, next);
        }
        out.push(chain);
    }
    let mut far: Option<(f64, usize, usize)> = None;
    for a in 0..nodes.len() {
        for b in a + 1..nodes.len() {
            let d = dist(mids[a], mids[b]);
            if far.is_none_or(|(fd, _, _)| d > fd) {
                far = Some((d, a, b));
            }
        }
    }
    if let Some((_, a, b)) = far {
        out.push(vec![a, b]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_geom::Point;

    /// Three 2-pin headers at x = 5, 15, 25 mm (pin 1 = P, pin 2 = N).
    fn board() -> (Board, Vec<PadId>, Vec<PadId>) {
        let mut b = BoardBuilder::new(mm(40), mm(20), 2);
        let (p, n) = (b.net("P"), b.net("N"));
        for (i, x) in [5, 15, 25].iter().enumerate() {
            b.header(&format!("A{i}"), Point::new(mm(*x), mm(5)), 0.0, &[p, n]);
        }
        let board = b.build();
        let pads = |net| -> Vec<PadId> {
            (0..board.pads.len())
                .map(|i| PadId(u32::try_from(i).unwrap()))
                .filter(|&id| board.pad(id).net == net)
                .collect()
        };
        let (pp, nn) = (pads(p), pads(n));
        (board, pp, nn)
    }

    #[test]
    fn matches_nearest_pads_one_to_one() {
        let (b, p, n) = board();
        let m = matching(&b, &p, &n);
        assert_eq!(m.len(), 3);
        for node in &m {
            assert!(b.pad_position(node.p).dist(b.pad_position(node.n)) < 3_000_000.0);
        }
    }

    #[test]
    fn a_path_gives_the_full_chain_then_its_endpoints() {
        let (b, p, n) = board();
        let m = matching(&b, &p, &n);
        let o = orders(&b, &m);
        assert_eq!(o.len(), 2);
        assert_eq!(o[0].len(), 3);
        assert_eq!(o[1].len(), 2);
        let xs: Vec<i64> = o[1].iter().map(|&i| b.pad_position(m[i].p).x).collect();
        assert!(xs.iter().any(|&x| x < mm(10)) && xs.iter().any(|&x| x > mm(20)), "{xs:?}");
    }

    #[test]
    fn two_nodes_give_one_order_and_one_node_none() {
        let (b, p, n) = board();
        let m = matching(&b, &p[..2], &n[..2]);
        assert_eq!(orders(&b, &m).len(), 1);
        assert!(orders(&b, &m[..1]).is_empty());
    }
}
