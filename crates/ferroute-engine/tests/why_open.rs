// SPDX-License-Identifier: AGPL-3.0-only
//! Every open connection comes with its reason.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm, pt10};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, Origin, PadConnection, PadShape, Side, Track, Zone,
    ZoneFill,
};
use ferroute_engine::why::{Reason, old_copper_blocks};
use ferroute_engine::{PipelineConfig, RunDeadline, run};
use ferroute_geom::{Point, Polygon, Rect};
use ferroute_router::deadline::Deadline;

/// One layer: `W` crosses the board from edge to edge between the two pads of `A`.
fn board(locked: bool) -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(20), 1);
    let (a, w) = (b.net("A"), b.net("W"));
    let shape = PadShape::Rect { w: 1_000_000, h: 1_000_000 };
    for (name, x, y, net) in
        [("A1", 50, 100, a), ("A2", 350, 100, a), ("W1", 200, 9, w), ("W2", 200, 191, w)]
    {
        let pad = PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape: shape.clone(),
            drill: None,
            net,
        };
        b.footprint(name, pt10(x, y), 0.0, Side::Front, &[pad]);
    }
    let mut board = b.build();
    let width = board.rules.classes[0].track_width;
    board.tracks.push(Track {
        start: pt10(200, 9),
        end: pt10(200, 191),
        width,
        layer: LayerId(0),
        net: w,
        locked,
        origin: Origin::Existing,
    });
    board
}

#[test]
fn an_open_connection_names_the_traces_in_its_way() {
    let b = board(false);
    let res = run(&b, &PipelineConfig::default()).expect("run");
    assert_eq!(res.metrics.connections_missing, 1);
    let w = b.tracks[0].net;
    assert_eq!(res.open.len(), 1);
    // Its way goes across the trace or round behind the pads, which hold no trace.
    assert_eq!(res.open[0].why, Reason::Blocked(vec![w]), "{:?}", res.open);
    assert!(res.open[0].describe(&b).ends_with("traces in the way: W"));
    assert!(old_copper_blocks(&res.open, &res.board_after));
}

#[test]
fn locked_copper_leaves_no_room() {
    let b = board(true);
    let res = run(&b, &PipelineConfig::default()).expect("run");
    assert_eq!(res.open.iter().map(|o| &o.why).collect::<Vec<_>>(), [&Reason::NoRoom]);
    assert!(!old_copper_blocks(&res.open, &res.board_after));
}

/// A copper area drawn across the board is no pour: it does not give way, and neither do the
/// traces beside it get the blame.
#[test]
fn drawn_copper_leaves_no_room() {
    let mut b = board(false);
    let area = Polygon::from_rect(Rect::new(pt10(100, 0), pt10(150, 200)));
    b.zones.push(Zone {
        net: b.tracks[0].net,
        layers: LayerSet::single(LayerId(0)),
        outline: area.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(0), polys: vec![area] }],
        clearance: 0,
        min_thickness: 200_000,
        priority: 0,
        pad_connection: PadConnection::Solid,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Never,
        yields: false,
        fixed: true,
    });
    let res = run(&b, &PipelineConfig::default()).expect("run");
    let a = b.pads[0].net;
    let of_a: Vec<_> = res.open.iter().filter(|o| o.net == a).map(|o| &o.why).collect();
    assert_eq!(of_a, [&Reason::NoRoom]);
}

#[test]
fn a_run_cut_short_says_so() {
    let run_deadline = RunDeadline::new(|| Deadline::new(|| true));
    let cfg = PipelineConfig { run_deadline, ..PipelineConfig::default() };
    let res = run(&board(false), &cfg).expect("run");
    assert_eq!(res.open.iter().map(|o| &o.why).collect::<Vec<_>>(), [&Reason::OutOfTime]);
}
