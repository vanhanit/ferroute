// SPDX-License-Identifier: AGPL-3.0-only
//! The pipeline keeps the router's arcs: a pair's skew meander corners are part of the
//! pair's copper, so dropping them leaves the meander legs disconnected.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::{Board, DiffPair, Mobility, NetId, PadShape, Side};
use ferroute_drc::{DrcConfig, check};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::Point;
use ferroute_router::{Accel, RouterConfig};

fn smd(i: usize, x: i64, net: NetId) -> PadSpec {
    PadSpec {
        number: i.to_string(),
        local_pos: Point::new(x, 0),
        shape: PadShape::Rect { w: 600_000, h: 600_000 },
        drill: None,
        net,
    }
}

/// A pair that turns 90 degrees between two parts: the outer half is longer, so a tight
/// skew limit forces a rounded meander on the shorter half.
fn corner_board() -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(40), 2);
    let (p, n) = (b.net("D+"), b.net("D-"));
    let j1 = b.header("J1", Point::new(mm(5), mm(6)), 0.0, &[p, n]);
    b.mobility(j1, Mobility::Locked);
    b.footprint(
        "U1",
        Point::new(mm(45), mm(30)),
        0.0,
        Side::Front,
        &[smd(1, -700_000, p), smd(2, 700_000, n)],
    );
    let mut board = b.build();
    board.diff_pairs.push(DiffPair {
        p,
        n,
        gap: 200_000,
        width: Some(250_000),
        max_uncoupled: None,
        skew_max: Some(20_000),
        route_uncoupled: false,
        zdiff_mohm: None,
    });
    board
}

#[test]
fn pair_skew_meander_arcs_survive_the_pipeline() {
    let board = corner_board();
    let cfg = PipelineConfig {
        router: RouterConfig { accel: Accel::Cpu, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let res = run(&board, &cfg).expect("routes");
    assert!(!res.edit.new_arcs.is_empty(), "the skew meander's rounded corners were dropped");
    let mut after = board;
    after.apply(&res.edit);
    let rep = check(&after, &DrcConfig::default());
    assert_eq!(rep.connectivity.connections_missing, 0, "{:?}", rep.connectivity);
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
}

/// J1 → U1 pair (47 mm) with a series part R1 whose one pad is on D+ only, 3 mm above the
/// pair behind a GND bar: the pair stage leaves its stub to the ordinary router, which adds
/// length to D+ alone. The pair comes from the board (no rules-file match group).
fn stub_board() -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(30), 2);
    let (p, n, gnd) = (b.net("D+"), b.net("D-"), b.net("GND"));
    let pad = |i: usize, x: i64, y: i64, net| PadSpec {
        number: i.to_string(),
        local_pos: Point::new(x, y),
        shape: PadShape::Rect { w: 600_000, h: 600_000 },
        drill: None,
        net,
    };
    let pads = |a, c| [pad(1, 0, -700_000, a), pad(2, 0, 700_000, c)];
    let j1 = b.footprint("J1", Point::new(mm(5), mm(15)), 0.0, Side::Front, &pads(p, n));
    b.mobility(j1, Mobility::Locked);
    let u1 = b.footprint("U1", Point::new(mm(52), mm(15)), 0.0, Side::Front, &pads(p, n));
    b.mobility(u1, Mobility::Locked);
    let r1 = b.footprint(
        "R1",
        Point::new(mm(30), mm(12)),
        0.0,
        Side::Front,
        &[pad(1, 0, 0, p), pad(2, 0, -1_200_000, gnd)],
    );
    b.mobility(r1, Mobility::Locked);
    let bar = PadSpec {
        number: "1".into(),
        local_pos: Point::new(0, 0),
        shape: PadShape::Rect { w: mm(16), h: 600_000 },
        drill: None,
        net: gnd,
    };
    let w1 = b.footprint("W1", Point::new(mm(30), mm(15) - 1_500_000), 0.0, Side::Front, &[bar]);
    b.mobility(w1, Mobility::Locked);
    let mut board = b.build();
    board.diff_pairs.push(DiffPair {
        p,
        n,
        gap: 200_000,
        width: Some(250_000),
        max_uncoupled: Some(mm(5)),
        skew_max: Some(100_000),
        route_uncoupled: true,
        zdiff_mohm: None,
    });
    board
}

#[test]
fn a_stub_laid_after_the_pair_stage_does_not_leave_the_pair_skewed() {
    let board = stub_board();
    let cfg = PipelineConfig {
        router: RouterConfig { accel: Accel::Cpu, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let res = run(&board, &cfg).expect("routes");
    let pair = &board.diff_pairs[0];
    let len = ferroute_drc::rules::net_lengths(&res.board_after);
    let skew = (len[pair.p.idx()] - len[pair.n.idx()]).abs();
    let flagged = res.constraint_issues.iter().any(|i| i.kind.label() == "skew");
    assert!(
        skew <= pair.skew() && !flagged,
        "skew {skew} nm over {} nm: {:?}",
        pair.skew(),
        res.route.pair_reports
    );
    assert_eq!(res.metrics.introduced_violations, 0);
}
