// SPDX-License-Identifier: AGPL-3.0-only
//! Other ways to negotiate a board that stays incomplete ([`crate::lean`]).

use crate::lean::{Lean, dir_costs, raster_pitch};
use crate::{RouterConfig, route};
use ferroute_board::builder::{BoardBuilder, mm};
use ferroute_board::{Board, NetId};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Dir8, Point};

#[test]
fn signal_layers_lean_in_turn_and_planes_do_not() {
    let c = dir_costs(Lean::Horizontal, &[false, true, false]);
    let of = |l: usize, d: Dir8| c[l][d.index()];
    assert!(of(0, Dir8::E) < of(0, Dir8::NE) && of(0, Dir8::NE) < of(0, Dir8::N));
    assert!(c[1].iter().all(|&x| x.to_bits() == 1.0f32.to_bits()));
    assert!(of(2, Dir8::S) < of(2, Dir8::SW) && of(2, Dir8::SW) < of(2, Dir8::W));
    let v = dir_costs(Lean::Vertical, &[false, true, false]);
    assert_eq!((v[0], v[2]), (c[2], c[0]));
    assert!(c.iter().flatten().all(|&x| x >= 1.0), "never cheaper than the search's bound");
}

/// Two columns of through-hole pads, joined in mirrored order through a comb of pins that
/// spans the board: `nets` connections for 16 gaps on two layers.
fn comb(nets: usize) -> Board {
    const GAP: i64 = 2_540_000;
    let w = mm(70);
    let mut b = BoardBuilder::new(w, 17 * GAP, 2);
    let class = &mut b.rules_mut().classes[0];
    (class.track_width, class.clearance) = (400_000, 200_000);
    let ids: Vec<NetId> = (0..nets).map(|k| b.net(&format!("N{k}"))).collect();
    b.header("J1", Point::new(w / 2, GAP / 2), 0.0, &[NetId(0); 17]);
    let mirrored: Vec<NetId> = ids.iter().rev().copied().collect();
    for (k, (a, z)) in ids.chunks(16).zip(mirrored.chunks(16)).enumerate() {
        let x = mm(5) * (1 + i64::try_from(k).unwrap());
        b.header(&format!("J2{k}"), Point::new(x, GAP), 0.0, a);
        b.header(&format!("J3{k}"), Point::new(w - x, GAP), 0.0, z);
    }
    b.build()
}

#[test]
fn the_raster_pitch_has_a_line_between_two_pins() {
    let b = comb(16);
    assert_eq!(raster_pitch(&b, 600_000), Some(635_000));
    assert_eq!(raster_pitch(&b, 635_000), None, "it has them already");
    assert_eq!(raster_pitch(&b, 2_000_000), None, "nothing near");
}

fn open(board: &Board, cfg: &RouterConfig) -> usize {
    let out = route(board, cfg).expect("route");
    let mut after = board.clone();
    after.apply(&out.edit);
    let rep = check(&after, &DrcConfig::default());
    assert_eq!(rep.introduced().count(), 0);
    rep.connectivity.connections_missing
}

#[test]
fn a_comb_of_pins_is_passed_on_its_raster() {
    let lns = crate::lns::LnsConfig { rounds: 0, ..Default::default() };
    let b = comb(12);
    let cfg = RouterConfig { lns, ..Default::default() };
    let once = open(&b, &RouterConfig { order_rounds: 0, ..cfg.clone() });
    assert!(once >= 5, "the usual lattice misses most gaps: {once} open");
    assert_eq!(open(&b, &cfg), 0);
}
