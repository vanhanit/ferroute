// SPDX-License-Identifier: AGPL-3.0-only
//! Connectivity analysis: union-find over same-net copper that touches on a shared
//! layer (vias / through-hole pads join all their layers), then a minimum spanning
//! "ratsnest" between the islands that contain pads.
//!
//! INV-CONN-1 (connectivity conservation): ferroute only adds copper, so the set of
//! connected pad pairs after a run is a superset of the set before it.

use crate::{BucketGrid, CopperItem, ItemRef};
use ferroute_board::{Board, NetId};
use ferroute_geom::{Point, Rect};
use serde::{Deserialize, Serialize};

/// Two items are considered electrically joined when their copper is closer than this.
/// 0 means they must overlap: like KiCad (`dist² < (r₁ + r₂)²`), copper that merely
/// touches is not connected.
pub const CONTACT_TOLERANCE: i64 = 0;

/// One missing connection (ratsnest line) of a net.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Unconnected {
    pub net: NetId,
    pub a: Point,
    pub b: Point,
}

/// Connectivity summary.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Connectivity {
    /// Nets with at least two pads.
    pub nets_total: usize,
    /// Of those, nets whose pads are all in one island.
    pub nets_complete: usize,
    /// Σ (pads − 1) over nets with ≥ 2 pads: connections needed for completion.
    pub connections_total: usize,
    /// Σ (islands − 1): connections still missing.
    pub connections_missing: usize,
    pub unconnected: Vec<Unconnected>,
}

impl Connectivity {
    /// Routing completion in `[0, 1]` (1.0 when nothing needs routing).
    #[must_use]
    pub fn completion(&self) -> f64 {
        if self.connections_total == 0 {
            return 1.0;
        }
        #[allow(clippy::cast_precision_loss)]
        let r = 1.0 - self.connections_missing as f64 / self.connections_total as f64;
        r
    }
}

/// Disjoint-set forest with path halving and union by size.
#[derive(Debug, Clone)]
pub struct UnionFind {
    parent: Vec<u32>,
    size: Vec<u32>,
}

impl UnionFind {
    #[must_use]
    pub fn new(n: usize) -> Self {
        Self { parent: (0..u32::try_from(n).unwrap_or(u32::MAX)).collect(), size: vec![1; n] }
    }

    pub fn find(&mut self, mut x: u32) -> u32 {
        while self.parent[x as usize] != x {
            let p = self.parent[x as usize];
            self.parent[x as usize] = self.parent[p as usize];
            x = self.parent[x as usize];
        }
        x
    }

    pub fn union(&mut self, a: u32, b: u32) -> bool {
        let (mut ra, mut rb) = (self.find(a), self.find(b));
        if ra == rb {
            return false;
        }
        if self.size[ra as usize] < self.size[rb as usize] {
            std::mem::swap(&mut ra, &mut rb);
        }
        self.parent[rb as usize] = ra;
        self.size[ra as usize] += self.size[rb as usize];
        true
    }
}

/// The copper of one net that touches, joined: `items`, then the pours in
/// [`crate::zones::fill_polys`] order.
fn joined(board: &Board, items: &[CopperItem]) -> UnionFind {
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox.inflate(CONTACT_TOLERANCE)).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);
    let mut uf = UnionFind::new(items.len() + crate::zones::fill_count(board));
    for (i, j) in grid.pairs(&boxes) {
        let (a, b) = (&items[i as usize], &items[j as usize]);
        if a.net != b.net
            || a.net == NetId::NONE
            || !a.joining_layers(board).intersects(b.joining_layers(board))
        {
            continue;
        }
        if a.hull.clearance_violated(&b.hull, CONTACT_TOLERANCE) {
            uf.union(i, j);
        }
    }
    for (a, b) in crate::zones::fill_links(board, items) {
        uf.union(a, b);
    }
    if board.footprints.iter().any(|f| !f.jumpers.is_empty()) {
        let item_of: std::collections::BTreeMap<_, u32> = (0u32..)
            .zip(items)
            .filter_map(|(k, it)| match it.item {
                ItemRef::Pad(p) => Some((p, k)),
                _ => None,
            })
            .collect();
        for w in board.footprints.iter().flat_map(|f| &f.jumpers).flat_map(|g| g.windows(2)) {
            if let (Some(&a), Some(&b)) = (item_of.get(&w[0]), item_of.get(&w[1])) {
                uf.union(a, b);
            }
        }
    }

    uf
}

/// Copper of a net that reaches none of its pads.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Loose {
    pub net: NetId,
    pub at: Point,
}

/// Tracks and vias, with the pour they touch, that are joined to no pad of their net, one
/// entry for each piece. [`analyse`] is about pads only; KiCad lists each such piece as one
/// more unconnected item, but not a piece of pour alone.
#[must_use]
pub fn loose_copper(board: &Board) -> Vec<Loose> {
    let items = crate::copper_items(board);
    let mut uf = joined(board, &items);
    let node = |k: usize| u32::try_from(k).unwrap_or(u32::MAX);
    let is_pad = |i: &CopperItem| matches!(i.item, ItemRef::Pad(_)) && i.net != NetId::NONE;
    let mut padded = vec![false; board.nets.len()];
    let mut seen = std::collections::BTreeSet::new();
    for (k, it) in items.iter().enumerate().filter(|(_, i)| is_pad(i)) {
        padded[it.net.idx()] = true;
        seen.insert(uf.find(node(k)));
    }
    let mut out: std::collections::BTreeMap<u32, Loose> = std::collections::BTreeMap::new();
    for (k, it) in items.iter().enumerate().filter(|(_, i)| padded[i.net.idx()]) {
        let root = uf.find(node(k));
        if !seen.contains(&root) {
            out.entry(root).or_insert(Loose { net: it.net, at: it.bbox.center() });
        }
    }
    let mut out: Vec<Loose> = out.into_values().collect();
    out.sort_by_key(|l| (l.net, l.at));
    out
}

/// Computes connectivity from flattened copper items.
#[must_use]
pub fn analyse(board: &Board, items: &[CopperItem]) -> Connectivity {
    let mut uf = joined(board, items);
    let mut out = Connectivity::default();
    let mut pads_by_net: Vec<Vec<u32>> = vec![Vec::new(); board.nets.len()];
    for (k, it) in items.iter().enumerate() {
        if matches!(it.item, ItemRef::Pad(_)) && it.net != NetId::NONE {
            pads_by_net[it.net.idx()].push(u32::try_from(k).unwrap_or(u32::MAX));
        }
    }
    for (net_idx, pads) in pads_by_net.iter().enumerate() {
        if pads.len() < 2 {
            continue;
        }
        out.nets_total += 1;
        out.connections_total += pads.len() - 1;
        // Islands: representative → member pad items.
        let mut islands: Vec<(u32, Vec<u32>)> = Vec::new();
        for &p in pads {
            let r = uf.find(p);
            match islands.iter_mut().find(|(root, _)| *root == r) {
                Some((_, v)) => v.push(p),
                None => islands.push((r, vec![p])),
            }
        }
        if islands.len() == 1 {
            out.nets_complete += 1;
            continue;
        }
        out.connections_missing += islands.len() - 1;
        let net = NetId(u32::try_from(net_idx).unwrap_or(u32::MAX));
        out.unconnected.extend(island_mst(items, &islands, net));
    }
    out
}

/// Prim's MST over islands with edge weight = closest pad-centre pair between islands.
fn island_mst(items: &[CopperItem], islands: &[(u32, Vec<u32>)], net: NetId) -> Vec<Unconnected> {
    let centre = |k: u32| items[k as usize].hull.bbox().center();
    let closest = |a: &[u32], b: &[u32]| {
        let mut best = (u128::MAX, Point::ORIGIN, Point::ORIGIN);
        for &x in a {
            for &y in b {
                let (px, py) = (centre(x), centre(y));
                let d = (px - py).norm2();
                if d < best.0 {
                    best = (d, px, py);
                }
            }
        }
        best
    };
    let n = islands.len();
    let mut in_tree = vec![false; n];
    in_tree[0] = true;
    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let mut best: Option<(u128, usize, Point, Point)> = None;
        for i in (0..n).filter(|&i| in_tree[i]) {
            for j in (0..n).filter(|&j| !in_tree[j]) {
                let (d, a, b) = closest(&islands[i].1, &islands[j].1);
                if best.is_none_or(|(bd, ..)| d < bd) {
                    best = Some((d, j, a, b));
                }
            }
        }
        if let Some((_, j, a, b)) = best {
            in_tree[j] = true;
            edges.push(Unconnected { net, a, b });
        }
    }
    edges
}

#[cfg(test)]
mod tests {
    use super::{Loose, loose_copper};
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{NetId, Origin};

    #[test]
    fn copper_without_a_pad_is_loose() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (n, bare) = (b.net("N"), b.net("BARE"));
        b.smd2("R1", pt10(60, 100), 0.0, n, NetId::NONE);
        b.track(pt10(52, 100), pt10(30, 100), 200_000, 0, n, Origin::Existing);
        b.via(pt10(200, 100), 600_000, 300_000, n, Origin::Existing);
        b.track(pt10(200, 100), pt10(220, 100), 200_000, 0, n, Origin::Existing);
        // A net without pads connects nothing.
        b.via(pt10(200, 50), 600_000, 300_000, bare, Origin::Existing);
        let got = loose_copper(&b.build());
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(matches!(got[0], Loose { net, .. } if net == n));
    }
}
