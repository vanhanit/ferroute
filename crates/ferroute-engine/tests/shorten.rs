// SPDX-License-Identifier: AGPL-3.0-only
//! `--finish --shorten` gives the nets of a finished board shorter ways; `--finish` alone
//! leaves them as they are.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{Board, LayerId, NetId, Origin, Track};
use ferroute_engine::{PipelineConfig, PipelineResult, run};
use ferroute_router::{Core, RouterConfig};

/// Net A runs round the lower half of the board because net B lies on its straight way.
fn detour() -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(30), 1);
    let (a, n) = (b.net("A"), b.net("B"));
    let single: Vec<NetId> = (0..4).map(|i| b.net(&format!("X{i}"))).collect();
    b.smd2("R1", pt10(50, 150), 0.0, single[0], a);
    b.smd2("R2", pt10(350, 150), 0.0, a, single[1]);
    b.smd2("R3", pt10(200, 120), 0.0, n, single[2]);
    b.smd2("R4", pt10(200, 100), 0.0, n, single[3]);
    let mut board = b.build();
    let mut line = |net, points: &[(i64, i64)]| {
        for p in points.windows(2) {
            board.tracks.push(Track {
                start: pt10(p[0].0, p[0].1),
                end: pt10(p[1].0, p[1].1),
                width: 200_000,
                layer: LayerId(0),
                net,
                locked: false,
                origin: Origin::Existing,
            });
        }
    };
    line(a, &[(58, 150), (58, 250), (342, 250), (342, 150)]);
    line(n, &[(192, 120), (192, 200), (150, 200), (150, 100), (192, 100)]);
    board
}

fn length_mm(b: &Board) -> f64 {
    b.tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() / 1e6
}

fn finish(board: &Board, shorten_old: bool) -> PipelineResult {
    let router = RouterConfig { core: Core::Lattice, ..RouterConfig::default() };
    let cfg = PipelineConfig {
        only_open: true,
        shorten_old,
        nudge: None,
        router,
        ..PipelineConfig::default()
    };
    run(board, &cfg).expect("run")
}

#[test]
fn a_finished_board_gets_shorter_only_on_request() {
    let board = detour();
    let plain = finish(&board, false);
    assert!(plain.removed.is_empty() && plain.edit.new_tracks.is_empty(), "nothing is open");
    let short = finish(&board, true);
    assert!(short.metrics.drc_clean);
    assert_eq!(short.metrics.connections_missing, 0);
    let (before, after) = (length_mm(&board), length_mm(&short.board_after));
    assert!(before > 60.0 && after < 34.0, "{before} -> {after} mm");
}

/// A net that is longer than its rule allows needs the shorter way most of all.
#[test]
fn a_net_over_its_length_limit_gets_shorter() {
    let mut board = detour();
    board.nets[1].constraints.length_max = Some(mm(35));
    let r = finish(&board, true);
    assert!(r.constraint_issues.is_empty(), "{:?}", r.constraint_issues);
    assert_eq!(r.metrics.connections_missing, 0);
    // One that has to be long keeps its length.
    board.nets[1].constraints.length_max = None;
    board.nets[1].constraints.length_min = Some(mm(40));
    let r = finish(&board, true);
    assert!(r.constraint_issues.is_empty(), "{:?}", r.constraint_issues);
}
