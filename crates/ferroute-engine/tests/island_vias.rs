// SPDX-License-Identifier: AGPL-3.0-only
//! A pour island cut off from its net's plane gets a via wherever the island has room, not
//! only beside the pads it holds.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, NetId, Origin, PadConnection, Zone, ZoneFill,
};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::{Polygon, Rect};

fn pour(net: NetId, layer: u8) -> Zone {
    let layer = LayerId(layer);
    let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(595, 195)));
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(layer),
        fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
        outline,
        cutouts: Vec::new(),
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::Solid,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
        thermal_gap: 500_000,
        thermal_bridge_width: 500_000,
    }
}

/// Ground on the front and on In1. A front track cuts the front pour in two; the lower part
/// holds a ground pad. Tracks on the back leave no place for a via below that part but at
/// its far right end, 45 mm from the pad. Two nets are routed already: on a board with most of
/// it still to do, every ground pad would get a via of its own.
fn board() -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(20), 4);
    let (gnd, cut, back) = (b.net("GND"), b.net("CUT"), b.net("BACK"));
    b.smd2("C1", pt10(60, 50), 0.0, gnd, NetId::NONE);
    b.smd2("C2", pt10(60, 150), 0.0, gnd, NetId::NONE);
    b.via(pt10(300, 150), 600_000, 300_000, gnd, Origin::Existing);
    b.track(pt10(5, 100), pt10(595, 100), 200_000, 0, cut, Origin::Existing);
    for k in 0..13 {
        b.track(pt10(5, 5 + 8 * k), pt10(500, 5 + 8 * k), 250_000, 3, back, Origin::Existing);
    }
    for (name, y) in [("D1", 130), ("D2", 170)] {
        let net = b.net(name);
        b.smd2(&format!("{name}a"), pt10(200, y), 0.0, NetId::NONE, net);
        b.smd2(&format!("{name}b"), pt10(240, y), 0.0, net, NetId::NONE);
        b.track(pt10(208, y), pt10(232, y), 200_000, 0, net, Origin::Existing);
    }
    let mut board = b.build();
    board.zones = vec![pour(gnd, 0), pour(gnd, 1)];
    board
}

#[test]
fn an_island_gets_its_via_far_from_its_pad() {
    let board = board();
    let cfg = PipelineConfig::default();
    let r = run(&board, &cfg).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.drc.connectivity.unconnected);
    assert!((r.metrics.completion - 1.0).abs() < 1e-9);
    assert_eq!(r.edit.new_vias.len(), 1);
    assert!(r.edit.new_vias[0].pos.x > mm(50));
}

/// A copper area drawn on the board stays where it is: nothing is routed through it, as if
/// it were a pour that gives way, and a net that cannot get past it is reported open.
#[test]
fn drawn_copper_does_not_give_way_to_a_stitch() {
    let mut board = board();
    for t in board.tracks.iter_mut().filter(|t| t.layer == LayerId(3)) {
        t.end.x = mm(22);
    }
    let hv = NetId(u32::try_from(board.nets.len()).expect("few nets"));
    board.nets.push(ferroute_board::Net { name: "HV".into(), ..board.nets[1].clone() });
    let area = Polygon::from_rect(Rect::new(pt10(120, 5), pt10(200, 95)));
    board.zones.push(Zone {
        outline: area.clone(),
        fills: vec![ZoneFill { layer: LayerId(0), polys: vec![area] }],
        clearance: 0,
        fixed: true,
        ..pour(hv, 0)
    });
    // The pours as KiCad fills them round the area.
    let zone_fills = ferroute_drc::fill::fill_zones(&board).fills;
    board.apply(&ferroute_board::BoardEdit { zone_fills, ..Default::default() });
    let r = run(&board, &PipelineConfig::default()).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 1);
}
