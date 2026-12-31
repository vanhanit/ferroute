// SPDX-License-Identifier: AGPL-3.0-only
//! Rows of pins closer together than the lattice pitch: neighbours must be able to leave
//! side by side.

use crate::{RouterConfig, route};
use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::{Board, NetId, PadShape, Side};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Coord, Point};

/// A row of `n` pins 0.5 mm apart, the first at `shift` from a lattice line, each joined to a
/// wide row of pads above it. Tracks and gaps of 0.2 mm, so the lattice pitch is 0.4 mm.
fn row(n: usize, shift: Coord, layers: u8) -> Board {
    let mut b = BoardBuilder::new(mm(24), mm(20), layers);
    let class = &mut b.rules_mut().classes[0];
    (class.track_width, class.clearance) = (200_000, 200_000);
    (class.via_diameter, class.via_drill) = (600_000, 300_000);
    let nets: Vec<NetId> = (0..n).map(|k| b.net(&format!("N{k}"))).collect();
    let pads = |pitch: Coord, w: Coord, h: Coord| -> Vec<PadSpec> {
        nets.iter()
            .enumerate()
            .map(|(k, &net)| PadSpec {
                number: (k + 1).to_string(),
                local_pos: Point::new(pitch * Coord::try_from(k).unwrap(), 0),
                shape: PadShape::Rect { w, h },
                drill: None,
                net,
            })
            .collect()
    };
    let (pins, wide) = (pads(500_000, 250_000, 900_000), pads(1_200_000, 500_000, 500_000));
    b.footprint("U1", Point::new(mm(8) + shift, mm(14)), 0.0, Side::Front, &pins);
    b.footprint("J1", Point::new(mm(4), mm(4)), 0.0, Side::Front, &wide);
    b.build()
}

/// Connections open after the first routing alone, without any repair.
fn open(board: &Board) -> usize {
    let lns = crate::lns::LnsConfig { rounds: 0, ..Default::default() };
    let cfg = RouterConfig { lns, order_rounds: 0, ..Default::default() };
    let out = route(board, &cfg).expect("route");
    let mut after = board.clone();
    after.apply(&out.edit);
    let rep = check(&after, &DrcConfig::default());
    assert_eq!(rep.introduced().count(), 0);
    assert_eq!(out.stats.drc_gate_rips, 0);
    rep.connectivity.connections_missing
}

#[test]
fn neighbours_leave_a_fine_row_side_by_side() {
    for (layers, most) in [(1, 8), (2, 12)] {
        for shift in (0..400_000).step_by(100_000) {
            for n in 2..=most {
                assert_eq!(open(&row(n, shift, layers)), 0, "{n} pins, {layers} layers, {shift}");
            }
        }
    }
}
