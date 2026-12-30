// SPDX-License-Identifier: AGPL-3.0-only
//! `board_minimums`: a net that finds no way at the size of its class may go down to the least
//! the board allows, only where that is needed, and the run says so.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{Board, LayerId, Origin, PadId, Track};
use ferroute_engine::{PipelineConfig, PipelineResult, run};
use ferroute_geom::{Coord, Point};

const CLASS: Coord = 300_000;
const LEAST: Coord = 150_000;

/// One layer, cut in two by a wall of other nets' copper with a gap 0.6 mm wide in it, too
/// narrow for a 0.3 mm trace with 0.2 mm on either side.
fn walled() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let (a, wall) = (b.net("A"), b.net("WALL"));
    b.header("J1", pt10(40, 100), 0.0, &[a]);
    b.header("J2", pt10(260, 100), 0.0, &[a]);
    let mut board = b.build();
    let rules = &mut board.rules;
    rules.min_track_width = LEAST;
    for c in &mut rules.classes {
        (c.track_width, c.clearance) = (CLASS, 200_000);
    }
    let x = mm(15);
    for (y0, y1) in [(600_000, mm(10) - 400_000), (mm(10) + 400_000, mm(20) - 600_000)] {
        board.tracks.push(Track {
            start: Point::new(x, y0),
            end: Point::new(x, y1),
            width: 200_000,
            layer: LayerId(0),
            net: wall,
            locked: true,
            origin: Origin::Existing,
        });
    }
    board
}

fn routed(board_minimums: bool) -> PipelineResult {
    run(&walled(), &PipelineConfig { board_minimums, ..PipelineConfig::default() }).expect("run")
}

#[test]
fn a_net_goes_below_its_class_only_where_it_has_to() {
    let plain = routed(false);
    assert_eq!(plain.metrics.connections_missing, 1, "the gap is too narrow for the class");
    let r = routed(true);
    assert_eq!((r.metrics.connections_missing, r.metrics.introduced_violations), (0, 0));
    let long = |width: Coord| -> f64 {
        let of = r.edit.new_tracks.iter().filter(|t| t.width == width);
        of.map(|t| t.start.dist(t.end)).sum::<f64>() / 1e6
    };
    assert!(long(LEAST) > 0.0 && long(LEAST) < 3.0, "{} mm at the least width", long(LEAST));
    assert!(long(LEAST) + long(CLASS) > 21.0 && long(CLASS) > 18.0, "{:?}", r.edit.new_tracks);
    let note = r.rule_notes.iter().find(|n| n.contains("below the sizes")).expect("said");
    assert!(note.contains("A (") && note.contains("at 0.15 mm instead of 0.3"), "{note}");
    assert_eq!(r.board_after.pad(PadId(0)).net, r.edit.new_tracks[0].net);
}

#[test]
fn a_current_keeps_its_width() {
    let mut board = walled();
    let a = board.net_by_name("A").unwrap();
    board.nets[a.idx()].constraints.max_current_ma = Some(1_000);
    let cfg = PipelineConfig { board_minimums: true, ..PipelineConfig::default() };
    let r = run(&board, &cfg).expect("run");
    assert_eq!(r.metrics.connections_missing, 1);
}
