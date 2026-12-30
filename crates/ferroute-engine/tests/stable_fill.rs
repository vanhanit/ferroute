// SPDX-License-Identifier: AGPL-3.0-only
//! KiCad refills the pours itself, so the finished board's connections must survive a fill
//! made from scratch: copper that opens another pour for its own is not a dead end.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::{
    Board, BoardEdit, IslandRemoval, LayerId, LayerSet, Mobility, NetId, Origin, PadConnection,
    PadShape, Side, Track, Zone, ZoneFill,
};
use ferroute_drc::{DrcConfig, check};
use ferroute_engine::{FillMode, PipelineConfig, run};
use ferroute_geom::{Point, Polygon, Rect};

fn pour(net: NetId, x: [i64; 2], priority: u32) -> Zone {
    let (lo, hi) = (Point::new(mm(x[0]), mm(1)), Point::new(mm(x[1]), mm(19)));
    let poly = Polygon::from_rect(Rect::new(lo, hi));
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(LayerId(1)),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(1), polys: vec![poly] }],
        clearance: 200_000,
        min_thickness: 150_000,
        priority,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
    }
}

/// The back is a 3V3 pour with a VCC pour of higher priority on its right half. A 3V3 pad
/// over the VCC pour is fenced in on the front, so it can only leave through the VCC pour.
fn pad_over_another_pour() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (v33, vcc, wall) = (b.net("3V3"), b.net("VCC"), b.net("WALL"));
    for (name, net, x, y, tht) in [
        ("J1", v33, 4, 4, true),
        ("J2", vcc, 26, 4, true),
        ("J3", vcc, 26, 16, true),
        ("U1", v33, 18, 10, false),
    ] {
        let (shape, drill) = if tht {
            (PadShape::Circle { diameter: 1_700_000 }, Some(1_000_000))
        } else {
            (PadShape::Rect { w: mm(1), h: mm(1) }, None)
        };
        let pad = PadSpec { number: "1".into(), local_pos: Point::ORIGIN, shape, drill, net };
        let part = b.footprint(name, Point::new(mm(x), mm(y)), 0.0, Side::Front, &[pad]);
        b.mobility(part, Mobility::Locked);
    }
    let mut board = b.build();
    board.zones.push(pour(v33, [1, 29], 0));
    board.zones.push(pour(vcc, [15, 29], 1));
    let fills = ferroute_drc::fill::fill_zones(&board).fills;
    board.apply(&BoardEdit { zone_fills: fills, ..BoardEdit::default() });
    let at = |x: i64, y: i64| Point::new(mm(18 + x), mm(10 + y));
    let ring = [at(-2, -2), at(2, -2), at(2, 2), at(-2, 2), at(-2, -2)];
    board.tracks.extend(ring.windows(2).map(|w| Track {
        start: w[0],
        end: w[1],
        width: 250_000,
        layer: LayerId(0),
        net: wall,
        locked: true,
        origin: Origin::Existing,
    }));
    board
}

#[test]
fn connections_survive_a_fill_from_scratch() {
    let board = pad_over_another_pour();
    let cfg = PipelineConfig {
        refill_zones: true,
        fill: FillMode::Generate,
        ..PipelineConfig::default()
    };
    let r = run(&board, &cfg).expect("routes");
    assert_eq!(r.metrics.connections_missing, 0, "{:#?}", r.rule_notes);
    let mut done = board;
    done.apply(&r.edit);
    let again = ferroute_drc::fill::fill_zones(&done);
    done.apply(&BoardEdit { zone_fills: again.fills, ..BoardEdit::default() });
    let rep = check(&done, &DrcConfig::default());
    assert_eq!(
        rep.connectivity.unconnected,
        vec![],
        "a fresh fill cuts a pad off: {:#?}",
        r.rule_notes
    );
}
