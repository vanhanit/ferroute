// SPDX-License-Identifier: AGPL-3.0-only
//! Copper graphics (fixed zones): obstacles for every other net, never refilled.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, NetId, Origin, PadConnection, Track, Zone, ZoneFill,
};
use ferroute_drc::refill::refill_zones;
use ferroute_drc::{DrcConfig, ItemRef, ViolationKind, check};
use ferroute_geom::Polygon;

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    Polygon::new(vec![pt10(x0, y0), pt10(x1, y0), pt10(x1, y1), pt10(x0, y1)])
}

fn logo(net: NetId) -> Zone {
    let poly = rect(100, 80, 160, 120);
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(LayerId(0)),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(0), polys: vec![poly] }],
        clearance: 0,
        min_thickness: 0,
        priority: 0,
        pad_connection: PadConnection::None,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Never,
        yields: false,
        fixed: true,
    }
}

fn board(logo_net: NetId) -> (Board, NetId) {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let a = b.net("A");
    let mut board = b.build();
    board.zones.push(logo(logo_net));
    (board, a)
}

fn track(net: NetId, y: i64) -> Track {
    Track {
        start: pt10(60, y),
        end: pt10(220, y),
        width: 250_000,
        layer: LayerId(0),
        net,
        locked: false,
        origin: Origin::Routed,
    }
}

#[test]
fn a_track_crossing_a_no_net_copper_graphic_is_a_short() {
    let (mut board, a) = board(NetId::NONE);
    board.tracks.push(track(a, 100));
    let r = check(&board, &DrcConfig::default());
    let v: Vec<_> = r.violations.iter().filter(|v| v.b == Some(ItemRef::Zone(0))).collect();
    assert_eq!(v.len(), 1, "{:#?}", r.violations);
    assert_eq!(v[0].kind, ViolationKind::Short);
}

#[test]
fn a_track_beside_a_no_net_copper_graphic_needs_the_clearance() {
    let (mut board, a) = board(NetId::NONE);
    // Logo edge at y = 8 mm; the track copper edge sits 0.075 mm away (< default clearance).
    board.tracks.push(track(a, 78));
    let r = check(&board, &DrcConfig::default());
    assert!(r.violations.iter().any(|v| v.b == Some(ItemRef::Zone(0))), "{:#?}", r.violations);
    board.tracks[0] = track(a, 40);
    let r = check(&board, &DrcConfig::default());
    assert!(r.violations.iter().all(|v| v.b != Some(ItemRef::Zone(0))), "{:#?}", r.violations);
}

#[test]
fn a_same_net_track_may_cross_a_net_tagged_graphic() {
    let (mut board, a) = board(NetId::NONE);
    board.zones[0].net = a;
    board.tracks.push(track(a, 100));
    let r = check(&board, &DrcConfig::default());
    assert!(r.violations.iter().all(|v| v.b != Some(ItemRef::Zone(0))), "{:#?}", r.violations);
}

#[test]
fn refill_never_touches_fixed_zones() {
    let (mut board, a) = board(NetId::NONE);
    board.zones[0].net = a;
    board.zones[0].yields = true;
    let other = NetId(a.0 + 1);
    board.tracks.push(track(other, 100));
    let r = refill_zones(&board);
    assert!(r.fills.is_empty(), "{:?}", r.fills);
}
