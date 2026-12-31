// SPDX-License-Identifier: AGPL-3.0-only
//! Copper that leads nowhere: track ends that touch nothing of their net, and vias that join
//! no two layers.

use crate::{BucketGrid, CopperItem, ItemRef, copper_items};
use ferroute_board::{Board, LayerId, LayerSet, NetId};
use ferroute_geom::{Coord, Hull, Point, Rect, Segment};
use serde::{Deserialize, Serialize};

/// What is at a loose end.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LooseKind {
    /// A track end that touches nothing of its net.
    TrackEnd,
    /// A track end with nothing but a pour of its net round it. It may be there on purpose,
    /// such as a trace that takes a pad into the pour.
    InPour,
    /// A via with copper of its net on one layer at most.
    Via,
}

/// A place where copper leads nowhere ([`loose_ends`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct LooseEnd {
    pub kind: LooseKind,
    pub at: Point,
    /// The track's layer, or the first one of the via.
    pub layer: LayerId,
    pub net: NetId,
    /// The track, arc or via.
    pub item: ItemRef,
}

/// Every track end that no other copper of its net covers, and every via that joins no two
/// layers, sorted.
#[must_use]
pub fn loose_ends(board: &Board) -> Vec<LooseEnd> {
    let items = copper_items(board);
    let boxes: Vec<Rect> = items.iter().map(|i| i.bbox).collect();
    let grid = BucketGrid::new(&boxes, CELL);
    // Other copper of the net on `layers` that `spot` touches.
    let on = |me: ItemRef, net: NetId, layers: LayerSet, spot: &Hull| -> Vec<&CopperItem> {
        let near = grid.query(spot.bbox(), &boxes).into_iter().map(|k| &items[k as usize]);
        near.filter(|i| i.item != me && i.net == net && i.layers.intersects(layers))
            .filter(|i| i.hull.clearance_violated(spot, 1))
            .collect()
    };
    let in_pour = |net: NetId, l: LayerId, spot: &Hull| {
        let of_net = board.zones.iter().filter(|z| z.net == net);
        of_net
            .flat_map(|z| &z.fills)
            .filter(|f| f.layer == l)
            .any(|f| f.polys.iter().any(|p| p.hull_violates(spot, 1)))
    };
    let mut out = Vec::new();
    let tracks = (0..).zip(&board.tracks);
    let arcs = (0..).zip(&board.arcs);
    let ends = tracks
        .map(|(k, t)| (ItemRef::Track(k), t.net, t.layer, t.width, [t.start, t.end]))
        .chain(arcs.map(|(k, a)| (ItemRef::Arc(k), a.net, a.layer, a.width, [a.start, a.end])));
    for (me, net, layer, width, at) in ends.filter(|e| e.1 != NetId::NONE) {
        for (at, root) in [(at[0], at[1]), (at[1], at[0])] {
            let [spot, other] = [at, root].map(|p| Hull::disk(p, touch(width)));
            // What a short piece hangs on is near its end, too, and counts only if it covers it,
            // a track only if the piece does not lead away from it.
            let holds = |i: &&CopperItem| {
                let leads_away = match i.item {
                    ItemRef::Track(k) => {
                        let on = &board.tracks[k as usize];
                        let off =
                            |p: Point| (Segment::new(on.start, on.end).nearest_to(p) - p).norm2();
                        off(at) > off(root)
                    }
                    _ => false,
                };
                i.hull.clearance_violated(&Hull::disk(at, 0), 1) && !leads_away
                    || !i.hull.clearance_violated(&other, 1)
            };
            if !on(me, net, LayerSet::single(layer), &spot).iter().any(holds) {
                let pour = in_pour(net, layer, &Hull::disk(at, 0));
                let kind = if pour { LooseKind::InPour } else { LooseKind::TrackEnd };
                out.push(LooseEnd { kind, at, layer, net, item: me });
            }
        }
    }
    for (k, v) in (0..).zip(&board.vias).filter(|(_, v)| v.net != NetId::NONE) {
        let hull = v.hull();
        let joined = v.layers.iter().filter(|&l| {
            !on(ItemRef::Via(k), v.net, LayerSet::single(l), &hull).is_empty()
                || in_pour(v.net, l, &hull)
        });
        if joined.count() < 2 {
            let layer = v.layers.iter().next().unwrap_or(LayerId(0));
            let item = ItemRef::Via(k);
            out.push(LooseEnd { kind: LooseKind::Via, at: v.pos, layer, net: v.net, item });
        }
    }
    out.sort_unstable();
    out
}

/// Cell size of the search grid.
const CELL: Coord = 1_000_000;

/// How far round its end point a track of that width has to meet other copper: an end that
/// only grazes it with its rim looks loose, and is one edit away from being so.
const fn touch(width: Coord) -> Coord {
    width / 4
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::Origin;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};

    #[test]
    fn ends_and_vias_that_lead_nowhere_are_found() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.header("A", pt10(50, 50), 0.0, &[n]);
        b.header("B", pt10(150, 50), 0.0, &[n]);
        for (a, c, layer) in [
            ((50, 50), (150, 50), 0),
            // Off the middle, over a via to the other layer, and on to nowhere.
            ((100, 50), (100, 100), 0),
            ((100, 100), (120, 100), 1),
            // To a via with nothing on the other layer.
            ((60, 50), (60, 90), 0),
        ] {
            b.track(pt10(a.0, a.1), pt10(c.0, c.1), 250_000, layer, n, Origin::Routed);
        }
        b.via(pt10(100, 100), 600_000, 300_000, n, Origin::Routed);
        b.via(pt10(60, 90), 600_000, 300_000, n, Origin::Routed);
        let got = loose_ends(&b.build());
        let found: Vec<_> = got.iter().map(|l| (l.kind, l.at)).collect();
        assert_eq!(found, [(LooseKind::TrackEnd, pt10(120, 100)), (LooseKind::Via, pt10(60, 90))]);
    }

    /// The end of a stub shorter than its width lies beside the trace it hangs on.
    #[test]
    fn a_stub_is_loose_however_short_it_is() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.header("A", pt10(50, 50), 0.0, &[n]);
        b.header("B", pt10(150, 50), 0.0, &[n]);
        b.track(pt10(50, 50), pt10(150, 50), 250_000, 0, n, Origin::Routed);
        let tip = pt10(100, 50) + Point::new(130_000, 130_000);
        b.track(pt10(100, 50), tip, 250_000, 0, n, Origin::Routed);
        // Short pieces between two others are fine.
        b.track(pt10(150, 50), pt10(150, 100), 250_000, 0, n, Origin::Routed);
        let jog = pt10(150, 100) + Point::new(50_000, 50_000);
        b.track(pt10(150, 100), jog, 250_000, 0, n, Origin::Routed);
        b.header("C", jog + Point::new(0, mm(5)), 0.0, &[n]);
        b.track(jog, jog + Point::new(0, mm(5)), 250_000, 0, n, Origin::Routed);
        let found: Vec<_> = loose_ends(&b.build()).iter().map(|l| l.at).collect();
        assert_eq!(found, [tip]);
    }

    /// The last piece of a trace lies within the width of the one before it: neither holds the
    /// other's end.
    #[test]
    fn a_tiny_last_piece_leads_nowhere() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.header("A", pt10(50, 50), 0.0, &[n]);
        let (last, tip) = (pt10(50, 80), pt10(50, 80) + Point::new(25_000, 25_000));
        b.track(pt10(50, 50), last, 250_000, 0, n, Origin::Routed);
        b.track(tip, last, 250_000, 0, n, Origin::Routed);
        let found: Vec<_> = loose_ends(&b.build()).iter().map(|l| l.at).collect();
        assert_eq!(found, [tip]);
    }
}
