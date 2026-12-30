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
use ferroute_router::Core;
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
        name: String::new(),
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

/// The middle one of three 0.2 mm wide pins, 0.4 mm apart, and a part of its net. The pin is
/// 0.3 mm from its neighbours' edges: a 0.25 mm trace with 0.2 mm clearance needs 0.325 mm.
fn fine_pitch() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let nets = [b.net("X"), b.net("A"), b.net("Y")];
    let pads: Vec<PadSpec> = (0i64..3)
        .map(|k| PadSpec {
            number: (k + 1).to_string(),
            local_pos: Point::new((k - 1) * 400_000, 0),
            shape: PadShape::Rect { w: 200_000, h: 900_000 },
            drill: None,
            net: nets[usize::try_from(k).expect("small")],
        })
        .collect();
    b.footprint("U1", pt10(60, 100), 0.0, Side::Front, &pads);
    b.smd2("R1", pt10(200, 100), 0.0, nets[1], nets[1]);
    let mut board = b.build();
    board.rules.classes[0].track_width = 250_000;
    board.rules.classes[0].clearance = 200_000;
    board
}

/// Where the trace may not get narrower, the pin is named, however long the run lasted.
#[test]
fn a_trace_too_wide_for_the_pin_is_named() {
    let mut board = fine_pitch();
    let mut wide = PipelineConfig::default();
    wide.router.neck_down = false;
    let late = PipelineConfig {
        run_deadline: RunDeadline::new(|| Deadline::new(|| true)),
        ..wide.clone()
    };
    for cfg in [&wide, &late] {
        let res = run(&board, cfg).expect("run");
        let o = res.open.iter().find(|o| o.why == Reason::TooWide).expect("the pin");
        assert_eq!(o.pin.map(|p| (p.at, p.fits)), Some((pt10(60, 100), 200_000)));
        assert!(o.describe(&res.board_after).contains("at most 0.2 mm fits"));
    }
    board.rules.classes[0].track_width = 200_000;
    let res = run(&board, &wide).expect("run");
    assert!(res.open.is_empty(), "{:?}", res.open);
}

/// Otherwise it leaves the pin as wide as fits there and goes on with its full width.
#[test]
fn a_trace_starts_narrow_only_at_the_pin() {
    let mut board = fine_pitch();
    for core in [Core::Lattice, Core::Topo] {
        let mut cfg = PipelineConfig::default();
        cfg.router.core = core;
        let res = run(&board, &cfg).expect("run");
        assert!(res.open.is_empty() && res.metrics.drc_clean, "{:?}", res.open);
        assert_eq!(res.metrics.constraint_issues, 0);
        let a = board.net_by_name("A").expect("A");
        let long = |t: &Track| ((t.end - t.start).norm2() as f64).sqrt();
        let tracks = || res.edit.new_tracks.iter().filter(|t| t.net == a);
        let (thin, full): (Vec<_>, Vec<_>) = tracks().partition(|t| t.width < 250_000);
        assert!(!thin.is_empty() && thin.iter().all(|t| t.width == 200_000), "{thin:?}");
        assert!(thin.iter().map(|t| long(t)).sum::<f64>() < 2e6, "{thin:?}");
        assert!(full.iter().map(|t| long(t)).sum::<f64>() > 10e6, "{full:?}");
    }
    // Not below the board's minimum, and never where a current sets the width.
    board.rules.min_track_width = 210_000;
    let res = run(&board, &PipelineConfig::default()).expect("run");
    assert_eq!(res.open.len(), 1);
    board.rules.min_track_width = 0;
    let a = board.net_by_name("A").expect("A");
    board.nets[a.idx()].constraints.max_current_ma = Some(100);
    let res = run(&board, &PipelineConfig::default()).expect("run");
    assert!(res.edit.new_tracks.iter().all(|t| t.width >= 250_000));
}

/// `n` pins 0.4 mm apart with one way out, 0.4 mm of room on either side of them, and a
/// resistor of each pin's net on the other side of it.
fn crowded_pins(n: usize) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let nets: Vec<_> = (0..n).map(|k| b.net(&format!("N{k}"))).collect();
    let half = i64::try_from(n - 1).expect("few") * 200_000;
    let pads: Vec<PadSpec> = (0i64..)
        .zip(&nets)
        .map(|(k, &net)| PadSpec {
            number: (k + 1).to_string(),
            local_pos: Point::new(0, k * 400_000 - half),
            shape: PadShape::Rect { w: 900_000, h: 120_000 },
            drill: None,
            net,
        })
        .collect();
    b.footprint("U1", pt10(60, 100), 0.0, Side::Front, &pads);
    b.keepout(Rect::new(pt10(40, 60), pt10(54, 140)), true, true);
    let (top, bottom) = (mm(10) - half - 400_000, mm(10) + half + 400_000);
    b.keepout(Rect::new(pt10(40, 60), Point::new(mm(7), top)), true, true);
    b.keepout(Rect::new(Point::new(mm(4), bottom), pt10(70, 140)), true, true);
    for (k, &net) in (0i64..).zip(&nets) {
        b.smd2(&format!("R{k}"), pt10(200, 40 + 24 * k), 0.0, net, net);
    }
    let mut board = b.build();
    board.rules.classes[0].track_width = 250_000;
    board.rules.classes[0].clearance = 200_000;
    board
}

/// Traces of 0.25 mm with 0.2 mm clearance do not fit side by side out of pins 0.4 mm apart.
#[test]
fn neighbouring_pins_get_narrow_starts() {
    let mut wide = PipelineConfig::default();
    wide.router.neck_down = false;
    let mut open = [0, 0];
    for n in 2..=5 {
        let board = crowded_pins(n);
        for (k, cfg) in [PipelineConfig::default(), wide.clone()].iter().enumerate() {
            let res = run(&board, cfg).expect("run");
            assert!(res.metrics.drc_clean && res.metrics.constraint_issues == 0);
            open[k] += res.metrics.connections_missing;
        }
    }
    let [necks, full] = open;
    assert!(necks + 2 < full, "{necks} open with narrow starts, {full} without");
}
