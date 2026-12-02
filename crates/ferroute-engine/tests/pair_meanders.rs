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
