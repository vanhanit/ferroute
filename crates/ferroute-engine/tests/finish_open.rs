// SPDX-License-Identifier: AGPL-3.0-only
//! Finishing a routed board (`PipelineConfig::only_open`): only what blocks an open
//! connection is routed again.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::ripup::RipupScope;
use ferroute_board::{Board, NetId, Origin, PadShape, Side};
use ferroute_engine::{PipelineConfig, PipelineResult, run};
use ferroute_geom::{Point, Rect};
use ferroute_router::{Accel, RouterConfig};

/// One copper layer: `A` has to cross the board, but the copper of `B` runs from edge to
/// edge although its two pads face each other in the middle. `C` is routed on the left.
fn walled(locked: bool) -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(20), 1);
    let (a, w, c) = (b.net("A"), b.net("B"), b.net("C"));
    let mut pad = |name: &str, x: i64, y: i64, net: NetId| {
        let shape = PadShape::Rect { w: 1_000_000, h: 1_000_000 };
        let p =
            PadSpec { number: "1".into(), local_pos: Point::new(0, 0), shape, drill: None, net };
        b.footprint(name, Point::new(mm(x), mm(y)), 0.0, Side::Front, &[p]);
    };
    pad("A1", 8, 10, a);
    pad("A2", 35, 10, a);
    pad("B1", 20, 8, w);
    pad("B2", 20, 12, w);
    pad("C1", 3, 4, c);
    pad("C2", 3, 16, c);
    let mut line = |x: i64, y: [i64; 2], net: NetId| {
        let at = |y| Point::new(mm(x), y);
        b.track(at(y[0]), at(y[1]), 250_000, 0, net, Origin::Existing);
    };
    line(20, [700_000, mm(8)], w);
    line(20, [mm(8), mm(12)], w);
    line(20, [mm(12), 19_300_000], w);
    line(3, [mm(4), mm(16)], c);
    let mut board = b.build();
    for t in &mut board.tracks {
        t.locked = locked && t.net == w;
    }
    board
}

fn route(board: &Board, only_open: bool) -> PipelineResult {
    let router = RouterConfig { accel: Accel::Cpu, ..RouterConfig::default() };
    run(board, &PipelineConfig { only_open, router, ..PipelineConfig::default() }).expect("run")
}

#[test]
fn only_the_blocking_net_is_routed_again() {
    let board = walled(false);
    assert_eq!(route(&board, false).metrics.connections_missing, 1, "existing copper is fixed");
    let r = route(&board, true);
    assert!(r.metrics.drc_clean);
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.rule_notes);
    // The link between the pads of B comes back as it was: it is not even touched.
    assert_eq!(r.removed.tracks.iter().map(|t| t.idx()).collect::<Vec<_>>(), [0, 2]);
    assert!(r.edit.new_tracks.iter().all(|t| t.net == NetId(1)), "{:?}", r.edit.new_tracks);
    assert!(r.removed.check_invariants(&board, &RipupScope::All).is_ok());
    assert_eq!(r.policy_board.tracks.len(), 2);
    assert!(r.rule_notes.iter().any(|n| n.contains("routing these nets again: A, B")), "{r:?}");
}

#[test]
fn locked_copper_stays_and_so_does_the_board() {
    let board = walled(true);
    let r = route(&board, true);
    assert_eq!(r.metrics.connections_missing, 1);
    assert!(r.removed.is_empty() && r.edit.new_tracks.is_empty());
}

/// A locked via of the net in the way stands where the rules allow none. It stays, and the
/// other copper of its net gives way all the same.
#[test]
fn a_fault_in_locked_copper_does_not_hold_the_rest_of_its_net() {
    let mut b = walled(false);
    let mut with = BoardBuilder::new(mm(40), mm(20), 1);
    let round = Rect::new(Point::new(mm(19), mm(7)), Point::new(mm(21), mm(9)));
    with.keepout(round, false, true);
    with.via(Point::new(mm(20), mm(8)), 600_000, 300_000, NetId(2), Origin::Existing);
    let mut with = with.build();
    with.vias[0].locked = true;
    b.vias = with.vias;
    b.keepouts = with.keepouts;
    let r = route(&b, true);
    assert!(r.drc.violations.iter().all(|v| !v.introduced), "{:?}", r.drc.violations);
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.rule_notes);
    assert!(r.removed.vias.is_empty() && !r.removed.tracks.is_empty());
}
