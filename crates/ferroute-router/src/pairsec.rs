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

/// Shortest tree over the nodes: its links, longest first (ties by node order).
#[must_use]
pub fn links(board: &Board, nodes: &[PadNode]) -> Vec<(usize, usize)> {
    let mids: Vec<(f64, f64)> = nodes.iter().map(|n| n.mid(board)).collect();
    let mut out = mst(&mids);
    out.sort_by(|a, b| {
        dist(mids[b.0], mids[b.1]).total_cmp(&dist(mids[a.0], mids[a.1])).then(a.cmp(b))
    });
    out
}

/// Pads of `pad`'s footprint.
fn part_size(board: &Board, pad: PadId) -> usize {
    board.footprint(board.pad(pad).footprint).pads.len()
}

/// The two nodes a fly-by chain runs between: the two on the largest parts (the driver and the
/// receiver or connector; passives and ESD arrays sit in between), ties by distance, then by
/// index.
fn chain_ends(board: &Board, nodes: &[PadNode], mids: &[(f64, f64)]) -> (usize, usize) {
    let size = |i: usize| part_size(board, nodes[i].p).max(part_size(board, nodes[i].n));
    let mut best: Option<(usize, f64, usize, usize)> = None;
    for a in 0..nodes.len() {
        for b in a + 1..nodes.len() {
            let (k, d) = (size(a).min(size(b)), dist(mids[a], mids[b]));
            if best.is_none_or(|(bk, bd, _, _)| k > bk || (k == bk && d > bd)) {
                best = Some((k, d, a, b));
            }
        }
    }
    best.map_or((0, 0), |(_, _, a, b)| (a, b))
}

/// Visiting orders of the nodes to try, best first; each starts and ends at the
/// [`chain_ends`]:
/// 1. the MST as one chain through *all* nodes (only when the tree is a path between them),
/// 2. every node, in order of its projection onto the line between the ends (fly-by through
///    nodes that sit beside the line),
/// 3. the ends alone; the nodes in between become extras (single-ended stubs).
#[must_use]
pub fn orders(board: &Board, nodes: &[PadNode]) -> Vec<Vec<usize>> {
    if nodes.len() < 2 {
        return Vec::new();
    }
    let mids: Vec<(f64, f64)> = nodes.iter().map(|n| n.mid(board)).collect();
    let (a, b) = chain_ends(board, nodes, &mids);
    let mut adj = vec![Vec::new(); nodes.len()];
    for (x, y) in mst(&mids) {
        adj[x].push(y);
        adj[y].push(x);
    }
    let mut out: Vec<Vec<usize>> = Vec::new();
    if nodes.len() > 2 && adj.iter().all(|v| v.len() <= 2) && adj[a].len() == 1 {
        let (mut chain, mut prev, mut cur) = (vec![a], usize::MAX, a);
        while let Some(&next) = adj[cur].iter().find(|&&x| x != prev) {
            chain.push(next);
            (prev, cur) = (cur, next);
        }
        if cur == b {
            out.push(chain);
        }
    }
    if nodes.len() > 2 {
        let (u, len2) = ((mids[b].0 - mids[a].0, mids[b].1 - mids[a].1), dist(mids[a], mids[b]));
        let t = |i: usize| ((mids[i].0 - mids[a].0) * u.0 + (mids[i].1 - mids[a].1) * u.1) / len2;
        let mut mid: Vec<usize> = (0..nodes.len()).filter(|&i| i != a && i != b).collect();
        mid.sort_by(|&x, &y| t(x).total_cmp(&t(y)).then(x.cmp(&y)));
        let chain: Vec<usize> = std::iter::once(a).chain(mid).chain([b]).collect();
        if !out.contains(&chain) {
            out.push(chain);
        }
    }
    out.push(vec![a, b]);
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
    fn a_node_beside_the_line_is_flown_by_in_projection_order() {
        // Nodes at x = 5, 15, 25 on the row and one at x = 16, 7 mm below: the MST branches.
        let mut b = BoardBuilder::new(mm(40), mm(20), 2);
        let (p, n) = (b.net("P"), b.net("N"));
        for (i, (x, y)) in [(5, 5), (15, 5), (25, 5), (16, 12)].iter().enumerate() {
            b.header(&format!("A{i}"), Point::new(mm(*x), mm(*y)), 0.0, &[p, n]);
        }
        let board = b.build();
        let pads = |net| -> Vec<PadId> {
            (0..board.pads.len())
                .map(|i| PadId(u32::try_from(i).unwrap()))
                .filter(|&id| board.pad(id).net == net)
                .collect()
        };
        let m = matching(&board, &pads(p), &pads(n));
        let o = orders(&board, &m);
        let x = |i: usize| board.pad_position(m[i].p).x;
        assert_eq!(o[0].len(), 4, "{o:?}");
        assert!(
            o[0].windows(2).all(|w| x(w[0]) <= x(w[1]))
                || o[0].windows(2).all(|w| x(w[0]) >= x(w[1]))
        );
        assert_eq!(o.last().map(Vec::len), Some(2));
    }

    #[test]
    fn chains_end_on_the_largest_parts() {
        // A termination node *beyond* the connector: the chain still ends on the connector.
        let mut b = BoardBuilder::new(mm(60), mm(20), 2);
        let (p, n, g) = (b.net("P"), b.net("N"), b.net("G"));
        b.header("J1", Point::new(mm(10), mm(5)), 0.0, &[p, n, g, g]);
        b.header("R1", Point::new(mm(3), mm(5)), 0.0, &[p, n]);
        b.header("U1", Point::new(mm(50), mm(5)), 0.0, &[p, n, g, g]);
        let board = b.build();
        let pads = |net| -> Vec<PadId> {
            (0..board.pads.len())
                .map(|i| PadId(u32::try_from(i).unwrap()))
                .filter(|&id| board.pad(id).net == net)
                .collect()
        };
        let m = matching(&board, &pads(p), &pads(n));
        let o = orders(&board, &m);
        let fp = |i: usize| board.footprint(board.pad(m[i].p).footprint).reference.clone();
        for ord in &o {
            let mut e = [fp(ord[0]), fp(*ord.last().unwrap())];
            e.sort();
            assert_eq!(e, ["J1".to_owned(), "U1".to_owned()], "{o:?}");
        }
    }

    #[test]
    fn two_nodes_give_one_order_and_one_node_none() {
        let (b, p, n) = board();
        let m = matching(&b, &p[..2], &n[..2]);
        assert_eq!(orders(&b, &m).len(), 1);
        assert!(orders(&b, &m[..1]).is_empty());
    }
}
