// SPDX-License-Identifier: AGPL-3.0-only
//! A fast net that changes layer gets a ground via beside it, inside the DRC gate.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm, pt10};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, PadConnection, PadShape, Side, Zone, ZoneFill,
};
use ferroute_drc::electrical::{AuditConfig, Check, audit};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::{Point, Polygon, Rect};

/// A fast net from the front to the back of a 4-layer board with ground on both inner layers.
fn board() -> Board {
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
    b.footprint("R2", pt10(240, 100), 0.0, Side::Back, &pad(fast));
    let mut board = b.build();
    board.nets[fast.idx()].constraints.frequency_hz = Some(100_000_000);
    for l in [1, 2] {
        let layer = LayerId(l);
        let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(295, 195)));
        board.zones.push(Zone {
            net: gnd,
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
        });
    }
    board
}

fn returns_missing(b: &Board) -> usize {
    audit(b, &AuditConfig::default()).iter().filter(|f| f.check == Check::ReturnVia).count()
}

#[test]
fn a_fast_layer_change_gets_its_return_via() {
    let board = board();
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
