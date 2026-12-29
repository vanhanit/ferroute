// SPDX-License-Identifier: AGPL-3.0-only
//! `supply_areas`: a routed supply net gets copper areas along its traces, inside the gate.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm, pt10};
use ferroute_board::{Board, NetId, PadShape, Side, Track};
use ferroute_engine::{PipelineConfig, PipelineResult, run};
use ferroute_geom::Point;

/// Two pads each of `supply` and of a signal on a two-layer board.
fn board(supply: &str) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (vcc, sig) = (b.net(supply), b.net("SIG"));
    let pad = |net: NetId| {
        vec![PadSpec {
            number: "1".into(),
            local_pos: Point::ORIGIN,
            shape: PadShape::Rect { w: 1_000_000, h: 1_000_000 },
            drill: None,
            net,
        }]
    };
    for (name, x, y, net) in
        [("C1", 60, 100, vcc), ("C2", 240, 100, vcc), ("R1", 100, 80, sig), ("R2", 200, 80, sig)]
    {
        b.footprint(name, pt10(x, y), 0.0, Side::Front, &pad(net));
    }
    b.build()
}

fn routed(b: &Board, supply_areas: bool) -> PipelineResult {
    run(b, &PipelineConfig { supply_areas, ..PipelineConfig::default() }).expect("run")
}

#[test]
fn a_supply_trace_gets_a_copper_area() {
    let b = board("+5V");
    let plain = routed(&b, false);
    assert!(plain.edit.new_zones.is_empty(), "only on request");
    let r = routed(&b, true);
    assert_eq!(r.edit.new_zones.len(), 1, "{:?}", r.rule_notes);
    assert!(r.edit.check_invariants(&b).is_ok());
    let z = &r.board_after.zones[0];
    assert_eq!(r.board_after.nets[z.net.idx()].name, "+5V");
    assert!(ferroute_router::supply::worth(&r.board_after, z).is_some());
    assert_eq!((r.metrics.introduced_violations, r.metrics.connections_missing), (0, 0));
    // The way itself stays: nothing hangs on the area.
    let ways = |r: &PipelineResult| -> Vec<Track> { r.edit.new_tracks.clone() };
    assert_eq!(ways(&plain), ways(&r));
}

#[test]
fn signals_grounds_and_switch_nodes_get_none() {
    for name in ["DATA", "GND", "BUCK_SW"] {
        assert!(routed(&board(name), true).edit.new_zones.is_empty(), "{name}");
    }
}

/// A ground pour below gives way to the area, and stays one piece.
#[test]
fn a_pour_makes_room_for_the_area() {
    let mut b = board("+5V");
    let gnd = NetId(u32::try_from(b.nets.len()).expect("few"));
    let mut net = b.nets[1].clone();
    net.name = "GND".into();
    b.nets.push(net);
    let outline =
        ferroute_geom::Polygon::from_rect(ferroute_geom::Rect::new(pt10(5, 5), pt10(295, 195)));
    let mut z = routed(&b, true).edit.new_zones.remove(0);
    (z.net, z.priority, z.clearance) = (gnd, 0, 200_000);
    z.fills[0].polys = vec![outline.clone()];
    (z.outline, z.cutouts) = (outline, Vec::new());
    b.zones.push(z);
    let r = routed(&b, true);
    assert_eq!(r.edit.new_zones.len(), 1, "{:?}", r.rule_notes);
    assert!(r.edit.new_zones[0].priority > 0);
    assert_eq!((r.metrics.introduced_violations, r.metrics.connections_missing), (0, 0));
}
