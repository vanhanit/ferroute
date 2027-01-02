// SPDX-License-Identifier: AGPL-3.0-only
//! What the first routing of a board may count on of its pours.
//!
//! It sees them as they were drawn or filled for other copper. Every pad they cover looks
//! joined, and then the new traces cut them up: on a layer full of traces a pour falls into
//! pieces, and pads that were never given a way to their plane have to find one between the
//! finished traces. So, as long as the pours are not cut ([`RouterConfig::uncut_pours`]):
//!
//! * a net with a pour on a layer that traces of other nets avoid counts on that one only;
//! * of every net only the largest piece counts, as when a cut pour is stitched
//!   ([`RouterConfig::stitch_nets`]).

use crate::RouterConfig;
use ferroute_board::{Board, LayerId, NetId, Zone};
use std::borrow::Cow;

/// `board` with the pours to count on, and the nets of which only the largest piece counts.
pub(crate) fn view<'b>(board: &'b Board, cfg: &RouterConfig) -> (Cow<'b, Board>, Vec<NetId>) {
    let mut largest = cfg.stitch_nets.clone();
    // A window on part of the board judges by the copper there is.
    if !cfg.uncut_pours || cfg.area.is_some() {
        return (Cow::Borrowed(board), largest);
    }
    largest.extend(board.zones.iter().filter(|z| gives_way(z)).map(|z| z.net));
    largest.sort_unstable();
    largest.dedup();
    (Cow::Owned(firm(board)), largest)
}

/// `board` without the pours that traces will cut up where their net has a better one.
#[must_use]
pub fn firm(board: &Board) -> Board {
    let quiet: Vec<LayerId> = (0..board.layer_count())
        .map(LayerId)
        .filter(|&l| ferroute_board::policy::layer_cost_factor(board, NetId::NONE, l) > 1.0)
        .collect();
    let filled = |z: &Zone| z.fills.iter().any(|f| quiet.contains(&f.layer) && !f.polys.is_empty());
    let has_plane: Vec<NetId> = board.zones.iter().filter(|z| filled(z)).map(|z| z.net).collect();
    let mut b = board.clone();
    for z in b.zones.iter_mut().filter(|z| gives_way(z) && has_plane.contains(&z.net)) {
        z.fills.retain(|f| quiet.contains(&f.layer));
    }
    b
}

/// Will new traces cut this pour?
fn gives_way(z: &Zone) -> bool {
    z.yields && z.net != NetId::NONE && z.fills.iter().any(|f| !f.polys.is_empty())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::route;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{LayerSet, PadConnection, ZoneFill};
    use ferroute_geom::Polygon;

    fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        Polygon::new(vec![pt10(x0, y0), pt10(x1, y0), pt10(x1, y1), pt10(x0, y1)])
    }

    /// Three ground pads on top, under pours of their net: `(layer, its pieces)` each.
    fn board(pours: &[(u8, Vec<Polygon>)]) -> Board {
        let mut b = BoardBuilder::new(mm(30), mm(20), 4);
        let (q, q2, q3, gnd) = (b.net("Q"), b.net("Q2"), b.net("Q3"), b.net("GND"));
        b.smd2("G1", pt10(60, 50), 0.0, q, gnd);
        b.smd2("G2", pt10(150, 150), 0.0, gnd, q2);
        b.smd2("G3", pt10(240, 50), 0.0, q3, gnd);
        let mut board = b.build();
        for (l, polys) in pours {
            let layer = LayerId(*l);
            board.zones.push(Zone {
                name: String::new(),
                net: gnd,
                layers: LayerSet::single(layer),
                outline: rect(5, 5, 295, 195),
                cutouts: Vec::new(),
                fills: vec![ZoneFill { layer, polys: polys.clone() }],
                clearance: 300_000,
                min_thickness: 250_000,
                priority: 0,
                pad_connection: PadConnection::ThermalRelief,
                thermal_gap: Zone::DEFAULT_THERMAL_GAP,
                thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
                islands: ferroute_board::IslandRemoval::default(),
                yields: true,
                fixed: false,
            });
        }
        board
    }

    fn whole() -> Vec<Polygon> {
        vec![rect(5, 5, 295, 195)]
    }

    /// Ground vias that a routing of `board` adds.
    fn vias(board: &Board, uncut_pours: bool) -> usize {
        let cfg = RouterConfig { uncut_pours, core: crate::Core::Lattice, ..Default::default() };
        let out = route(board, &cfg).expect("routes");
        assert!(out.failed.is_empty(), "{:?}", out.failed);
        out.edit.new_vias.len()
    }

    #[test]
    fn pads_under_a_pour_that_will_be_cut_get_their_way_to_the_plane() {
        let b = board(&[(0, whole()), (1, whole())]);
        assert_eq!(vias(&b, false), 0, "the top pour joins them as it is drawn");
        assert_eq!(vias(&b, true), 3);
        // Without a plane the top pour is the best there is.
        assert_eq!(vias(&board(&[(0, whole())]), true), 0);
    }

    #[test]
    fn only_the_largest_piece_of_a_pour_counts() {
        let pieces = vec![rect(5, 5, 195, 195), rect(205, 5, 295, 195)];
        let b = board(&[(0, pieces)]);
        let copper = |uncut_pours| {
            let cfg = RouterConfig { uncut_pours, ..Default::default() };
            let mut after = b.clone();
            after.apply(&route(&b, &cfg).expect("routes").edit);
            let c =
                ferroute_drc::connectivity::analyse(&after, &ferroute_drc::copper_items(&after));
            c.connections_missing
        };
        assert_eq!(copper(false), 1, "the small piece passes for a plane");
        assert_eq!(copper(true), 0);
    }

    #[test]
    fn pours_that_do_not_give_way_count_as_they_are() {
        let mut b = board(&[(0, whole()), (1, whole())]);
        b.zones.iter_mut().for_each(|z| z.yields = false);
        assert_eq!(vias(&b, true), 0);
    }
}
