// SPDX-License-Identifier: AGPL-3.0-only
//! New traces and the copper their net already has.

use crate::topo::tests::random_board;
use crate::{RouterConfig, route};
use ferroute_board::Origin;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_drc::quality;
use ferroute_geom::rng::Rng;
use ferroute_geom::{Point, Rect};

/// A board that lost some of its traces is routed again: the new ones may join what is left,
/// but neither run over it nor leave it at a sharp angle.
#[test]
fn new_traces_join_old_copper_squarely() {
    let cfg = RouterConfig::default();
    let (mut sharp, mut open) = (0, 0);
    for seed in 0..12 {
        let board = random_board(seed, 12, 2);
        let mut half = board.clone();
        half.apply(&route(&board, &cfg).expect("first").edit);
        assert!(quality::acute_angles(&half).is_empty(), "seed {seed}: before");
        let mut rng = Rng::new(seed);
        half.tracks.retain(|_| !rng.next_u64().is_multiple_of(3));
        half.tracks.iter_mut().for_each(|t| t.origin = Origin::Existing);
        half.vias.iter_mut().for_each(|v| v.origin = Origin::Existing);
        let was = quality::acute_angles(&half).len();
        let again = route(&half, &cfg).expect("again");
        open += again.failed.len();
        half.apply(&again.edit);
        sharp += quality::acute_angles(&half).len().saturating_sub(was);
    }
    assert_eq!((sharp, open), (0, 0), "(sharp angles, open nets)");
}

/// A pad that can be left only from the via beside it, wherever that lies between the nodes
/// of the lattice: a trace bends once on its way there.
#[test]
fn a_via_off_the_lattice_can_be_left() {
    let mut open = Vec::new();
    for k in 0..36 {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (n, o) = (b.net("N"), b.net("O"));
        b.smd2("R1", pt10(50, 100), 0.0, o, n);
        b.smd2("R2", pt10(200, 100), 0.0, n, o);
        let pad = Point::new(5_800_000, mm(10));
        let via = Point::new(7_000_000 + 70_000 * (k % 6), mm(10) + 70_000 * (k / 6));
        b.track(pad, Point::new(pad.x, via.y), 200_000, 0, n, Origin::Existing);
        b.track(Point::new(pad.x, via.y), via, 200_000, 0, n, Origin::Existing);
        b.via(via, 600_000, 300_000, n, Origin::Existing);
        // Nothing may leave the pad or the traces.
        let wall = Rect::new(pt10(49, 80), Point::new(via.x - 200_000, mm(12)));
        b.keepout(wall, true, true);
        let mut board = b.build();
        let r = route(&board, &RouterConfig::default()).expect("route");
        if r.failed.contains(&n) {
            open.push((via.x, via.y));
        }
        board.apply(&r.edit);
        assert!(quality::acute_angles(&board).is_empty(), "{via:?}");
    }
    assert_eq!(open, [], "no way out of these vias");
}
