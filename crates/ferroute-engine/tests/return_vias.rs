// SPDX-License-Identifier: AGPL-3.0-only
//! A fast net that changes layer gets a ground via beside it, inside the DRC gate.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm, pt10};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, NetId, PadConnection, PadShape, Side, Zone, ZoneFill,
};
use ferroute_drc::electrical::{AuditConfig, Check, audit};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::{Point, Polygon, Rect};

fn plane(net: NetId, layer: u8) -> Zone {
    let layer = LayerId(layer);
    let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(295, 195)));
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::EMPTY.with(layer),
        fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
        outline,
        cutouts: Vec::new(),
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::default(),
        islands: IslandRemoval::Never,
        yields: false,
        fixed: false,
        thermal_gap: 500_000,
        thermal_bridge_width: 500_000,
    }
}

/// A fast net from the front to `far` of a 4-layer board with ground on both inner layers.
fn board(far: Side) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (gnd, fast) = (b.net("GND"), b.net("FAST"));
    let pad = |net| {
        vec![PadSpec {
            number: "1".into(),
            local_pos: Point::ORIGIN,
            shape: PadShape::Rect { w: 1_000_000, h: 1_000_000 },
            drill: None,
            net,
        }]
    };
    b.footprint("R1", pt10(60, 100), 0.0, Side::Front, &pad(fast));
    b.footprint("R2", pt10(240, 100), 0.0, far, &pad(fast));
    let mut board = b.build();
    board.nets[fast.idx()].constraints.frequency_hz = Some(100_000_000);
    for l in [1, 2] {
        board.zones.push(plane(gnd, l));
    }
    board
}

/// The default pipeline sends a fast net round a slot in its only plane.
#[test]
fn a_fast_net_keeps_to_its_plane() {
    let mut board = board(Side::Front);
    board.zones.truncate(1);
    let slot = [(5, 5), (140, 5), (140, 140), (165, 140), (165, 5), (295, 5), (295, 195), (5, 195)];
    board.zones[0].fills[0].polys = vec![Polygon::new(slot.map(|(x, y)| pt10(x, y)).to_vec())];
    let r = run(&board, &PipelineConfig::default()).expect("routes");
    assert!(r.metrics.drc_clean && r.metrics.connections_missing == 0);
    assert_eq!(r.route.plane_gap_um, 0);
    let found = audit(&r.board_after, &AuditConfig::default());
    assert!(found.iter().all(|f| f.check != Check::ReferenceGap), "{found:?}");
}

fn returns_missing(b: &Board) -> usize {
    audit(b, &AuditConfig::default()).iter().filter(|f| f.check == Check::ReturnVia).count()
}

#[test]
fn a_fast_layer_change_gets_its_return_via() {
    let board = board(Side::Back);
    let off = run(&board, &PipelineConfig { return_vias: false, ..PipelineConfig::default() })
        .expect("routes");
    assert_eq!((off.metrics.connections_missing, returns_missing(&off.board_after)), (0, 1));

    let on = run(&board, &PipelineConfig::default()).expect("routes");
    assert!(on.metrics.drc_clean && on.metrics.connections_missing == 0);
    assert_eq!(returns_missing(&on.board_after), 0);
    assert_eq!(on.metrics.vias, off.metrics.vias + 1);
    assert_eq!(on.edit.new_vias.len(), on.metrics.vias);
    assert!(on.rule_notes.iter().any(|n| n.contains("return current")), "{:?}", on.rule_notes);
    // The edit alone reproduces the finished board.
    let mut again = on.policy_board.clone();
    again.apply(&on.edit);
    assert_eq!(again.vias, on.board_after.vias);
}

/// A capacitor whose ground pin only a trace joins to the next via gets one of its own.
#[test]
fn a_capacitor_gets_its_way_to_the_plane() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (gnd, v33) = (b.net("GND"), b.net("+3V3"));
    b.smd2("C1", pt10(100, 100), 0.0, v33, gnd);
    b.smd2("R1", pt10(240, 100), 180.0, v33, gnd);
    b.track(pt10(108, 100), pt10(200, 100), 200_000, 0, gnd, ferroute_board::Origin::Existing);
    b.via(pt10(200, 100), 600_000, 300_000, gnd, ferroute_board::Origin::Existing);
    let mut board = b.build();
    board.zones.push(plane(gnd, 1));
    let far = |b: &Board| {
        audit(b, &AuditConfig::default()).iter().filter(|f| f.check == Check::Decoupling).count()
    };
    let off = run(&board, &PipelineConfig { capacitor_vias: false, ..PipelineConfig::default() })
        .expect("routes");
    let on = run(&board, &PipelineConfig::default()).expect("routes");
    assert!(on.metrics.drc_clean && on.metrics.connections_missing == 0);
    assert_eq!((far(&off.board_after), far(&on.board_after)), (1, 0));
    assert_eq!(on.metrics.vias, off.metrics.vias + 1);
    assert!(on.metrics.wirelength_mm >= off.metrics.wirelength_mm);
}
