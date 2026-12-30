// SPDX-License-Identifier: AGPL-3.0-only
//! A refill that cuts pads off their pour gets them re-stitched instead of falling back to
//! obstacle mode: the stitching vias of a ripped board come back.

use ferroute_board::builder::{BoardBuilder, mm};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, NetId, Origin, PadConnection, Zone, ZoneFill,
};
use ferroute_engine::{PipelineConfig, PipelineResult, run};
use ferroute_geom::{Point, Polygon, Rect};
use ferroute_router::{Accel, RouterConfig};

fn cfg() -> PipelineConfig {
    PipelineConfig {
        router: RouterConfig { accel: Accel::Cpu, max_iterations: 20, ..RouterConfig::default() },
        lns_rounds: 0,
        refill_zones: true,
        ..PipelineConfig::default()
    }
}

fn pour(net: NetId, layer: u8) -> Zone {
    let poly = Polygon::from_rect(Rect::new(Point::new(mm(1), mm(1)), Point::new(mm(29), mm(29))));
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(LayerId(layer)),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(layer), polys: vec![poly] }],
        clearance: 200_000,
        min_thickness: 150_000,
        priority: 0,
        pad_connection: PadConnection::Solid,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
    }
}

/// GND pads left and right of a pre-existing vertical F.Cu track (an unrelated net) over GND
/// pours on F.Cu and In1. The stored F.Cu fill still spans the track (stale), so before the
/// refill the pads are joined; afterwards the track cuts the F.Cu pour in two. The stitching
/// vias to In1 are missing (ripped).
fn ripped_stitching() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(30), 4);
    let gnd = b.net("GND");
    let sig = b.net("SIG");
    b.smd2("C1", Point::new(mm(9), mm(15)), 0.0, gnd, NetId::NONE);
    b.smd2("C2", Point::new(mm(21), mm(15)), 0.0, gnd, NetId::NONE);
    b.track(
        Point::new(15_000_000, 500_000),
        Point::new(15_000_000, 29_500_000),
        250_000,
        0,
        sig,
        Origin::Existing,
    );
    let mut board = b.build();
    board.zones.push(pour(gnd, 0));
    board.zones.push(pour(gnd, 1));
    board
}

fn gnd_vias(r: &PipelineResult) -> usize {
    let gnd = r.board_after.net_by_name("GND").expect("net");
    r.board_after.vias.iter().filter(|v| v.net == gnd).count()
}

#[test]
fn restitches_pads_cut_off_by_the_refill() {
    let board = ripped_stitching();
    let r = run(&board, &cfg()).expect("run");
    assert!(
        !r.rule_notes.iter().any(|n| n.contains("kept as obstacles")),
        "pours must stay refilled: {:?}",
        r.rule_notes
    );
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.drc.connectivity.unconnected);
    assert!(
        gnd_vias(&r) >= 2,
        "one stitching via per cut-off pad: {:?} {:?} {:?}",
        r.rule_notes,
        r.board_after.vias.len(),
        r.drc.connectivity
    );
    assert!(r.board_after.zones.iter().all(|z| !z.yields));
}

#[test]
fn restitching_is_deterministic() {
    let board = ripped_stitching();
    let a = run(&board, &cfg()).expect("run");
    let b = run(&board, &cfg()).expect("run");
    assert_eq!(a.edit.new_vias, b.edit.new_vias);
    assert_eq!(a.edit.new_tracks, b.edit.new_tracks);
}

/// As [`ripped_stitching`], but the stored F.Cu fill is already split by the track: the pads
/// sit in islands from the start, so the refill disconnects nothing new.
fn split_from_the_start() -> Board {
    let mut board = ripped_stitching();
    let half = |x0: i64, x1: i64| {
        Polygon::from_rect(Rect::new(Point::new(x0, mm(1)), Point::new(x1, mm(29))))
    };
    board.zones[0].fills = vec![ZoneFill {
        layer: LayerId(0),
        polys: vec![half(mm(1), 14_600_000), half(15_400_000, mm(29))],
    }];
    board
}

#[test]
fn islands_split_from_the_start_are_stitched_too() {
    let r = run(&split_from_the_start(), &cfg()).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.drc.connectivity.unconnected);
}
