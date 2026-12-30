// SPDX-License-Identifier: AGPL-3.0-only
//! A pad whose thermal relief fixed copper starves gets a spoke of its own. Where no spoke
//! can help, it is cut from the written fill, but not from its net: routed copper joins it to
//! the pour.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, Mobility, NetId, Origin, PadConnection, PadShape,
    Side, Track, Zone, ZoneFill,
};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::{Point, Polygon, Rect};

fn pour(net: NetId, layer: LayerId) -> Zone {
    let poly = Polygon::from_rect(Rect::new(Point::new(mm(1), mm(1)), Point::new(mm(29), mm(19))));
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(layer),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer, polys: vec![poly] }],
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
    }
}

/// GND pours on both layers, joined by a through-hole pad; the GND pad at (15, 10) has the
/// designer's own copper on three sides, so only one of its spokes finds the fill.
fn walled_ground_pad() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (gnd, wall, sig) = (b.net("GND"), b.net("WALL"), b.net("SIG"));
    for (name, net, x, y, drill) in [
        ("J1", gnd, 4, 4, Some(1_000_000)),
        ("U1", gnd, 15, 10, None),
        ("R1", sig, 20, 16, None),
        ("R2", sig, 25, 16, None),
    ] {
        let shape = match drill {
            Some(_) => PadShape::Circle { diameter: 1_700_000 },
            None => PadShape::Rect { w: mm(1), h: mm(1) },
        };
        let pad = PadSpec { number: "1".into(), local_pos: Point::ORIGIN, shape, drill, net };
        let part = b.footprint(name, Point::new(mm(x), mm(y)), 0.0, Side::Front, &[pad]);
        b.mobility(part, Mobility::Locked);
    }
    let mut board = b.build();
    board.zones.push(pour(gnd, LayerId(0)));
    board.zones.push(pour(gnd, LayerId(1)));
    let at = |x: i64, y: i64| Point::new(mm(15) + x, mm(10) + y);
    let corners = [
        at(-900_000, -900_000),
        at(900_000, -900_000),
        at(900_000, 900_000),
        at(-900_000, 900_000),
    ];
    for w in corners.windows(2) {
        board.tracks.push(Track {
            start: w[0],
            end: w[1],
            width: 250_000,
            layer: LayerId(0),
            net: wall,
            locked: true,
            origin: Origin::Existing,
        });
    }
    board
}

/// KiCad 10 finds no starved relief and nothing unconnected on this result.
#[test]
fn a_starved_relief_gets_a_spoke_on_its_open_side() {
    let cfg = PipelineConfig { refill_zones: true, ..PipelineConfig::default() };
    let r = run(&walled_ground_pad(), &cfg).expect("routes");
    assert!(r.rule_notes.iter().any(|n| n.contains("manual spoke added")), "{:#?}", r.rule_notes);
    assert!(r.metrics.drc_clean);
    assert_eq!(r.metrics.connections_missing, 0, "{:#?}", r.rule_notes);
}

#[test]
fn a_pad_isolated_for_a_starved_relief_still_joins_its_pour() {
    let mut board = walled_ground_pad();
    // One more spoke on the open side is not enough for these rules.
    board.rules.min_resolved_spokes = 3;
    let cfg = PipelineConfig { refill_zones: true, ..PipelineConfig::default() };
    let r = run(&board, &cfg).expect("routes");
    assert!(
        r.rule_notes.iter().any(|n| n.contains("isolated from the written fill")),
        "the fixture's relief is starved: {:#?}",
        r.rule_notes
    );
    assert!(r.metrics.drc_clean);
    assert_eq!(r.metrics.connections_missing, 0, "{:#?}", r.rule_notes);
}
