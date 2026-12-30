// SPDX-License-Identifier: AGPL-3.0-only
//! Copper pours: clearance to other-net copper and connectivity through the fill.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{
    Board, Drill, LayerId, LayerSet, NetId, Origin, PadConnection, PadShape, Rings, Track, Via,
    ViaKind, Zone, ZoneFill,
};
use ferroute_drc::{DrcConfig, ItemRef, ViolationKind, check};
use ferroute_geom::{Hull, Point, Polygon};

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    Polygon::new(vec![pt10(x0, y0), pt10(x1, y0), pt10(x1, y1), pt10(x0, y1)])
}

/// GND pour on F.Cu covering x 2..28, y 12..18 mm with a notch; R1 (GND,GND) and R2
/// (GND,GND) inside it, R3 (A,B) outside (y = 5 mm).
fn board(connect: PadConnection) -> (Board, NetId, NetId, NetId) {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (gnd, a, bn) = (b.net("GND"), b.net("A"), b.net("B"));
    b.smd2("R1", pt10(80, 150), 0.0, gnd, gnd);
    b.smd2("R2", pt10(200, 150), 0.0, gnd, gnd);
    b.smd2("R3", pt10(100, 50), 0.0, a, bn);
    let mut board = b.build();
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::single(LayerId(0)),
        outline: rect(20, 120, 280, 180),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(0), polys: vec![rect(20, 120, 280, 180)] }],
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: connect,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: Default::default(),
        yields: false,
        fixed: false,
    });
    (board, gnd, a, bn)
}

fn track(a: Point, b: Point, net: NetId, layer: u8, origin: Origin) -> Track {
    Track { start: a, end: b, width: 250_000, layer: LayerId(layer), net, locked: false, origin }
}

#[test]
fn track_of_another_net_crossing_a_fill_is_a_violation() {
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    board.tracks.push(track(pt10(150, 100), pt10(150, 140), a, 0, Origin::Routed));
    let r = check(&board, &DrcConfig::default());
    let v: Vec<_> = r.violations.iter().filter(|v| v.b == Some(ItemRef::Zone(0))).collect();
    assert_eq!(v.len(), 1, "{:#?}", r.violations);
    assert_eq!(v[0].kind, ViolationKind::Short);
    assert_eq!(v[0].a, ItemRef::Track(0));
    assert!(v[0].introduced);
}

/// A via of net A without its ring in the pour's layer: the pour owes its hole the hole
/// clearance and nothing to the ring. A track there brings the ring back.
#[test]
fn a_removed_ring_is_no_copper() {
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    board.rules.hole_clearance = 200_000;
    // Fill edge at y = 12 mm: 0.05 mm from the ring, 0.25 mm from the hole.
    let below = |gap: i64| Point::new(15_000_000, 12_000_000 - 200_000 - gap);
    let via = |gap, rings| Via {
        pos: below(gap),
        diameter: 800_000,
        drill: 400_000,
        layers: LayerSet::all(2),
        kind: ViaKind::Through,
        net: a,
        locked: false,
        origin: Origin::Existing,
        rings,
    };
    let near_pour = |b: &Board| -> Vec<ItemRef> {
        let r = check(b, &DrcConfig::default());
        r.violations.iter().filter(|v| v.b == Some(ItemRef::Zone(0))).map(|v| v.a).collect()
    };
    let used = Rings::Used { keep: LayerSet::single(LayerId(1)) };
    let hit = vec![ItemRef::Via(0)];
    board.vias = vec![via(250_000, Rings::Every)];
    assert_eq!(near_pour(&board), hit);
    board.vias = vec![via(150_000, used)];
    assert_eq!(near_pour(&board), hit, "too near the hole");
    board.vias = vec![via(250_000, used)];
    assert_eq!(near_pour(&board), Vec::<ItemRef>::new());
    let mut t = track(below(250_000), pt10(150, 100), a, 0, Origin::Existing);
    board.tracks.push(t.clone());
    assert_eq!(near_pour(&board), hit, "the track needs the ring");
    t.layer = LayerId(1);
    board.tracks = vec![t];
    assert_eq!(near_pour(&board), Vec::<ItemRef>::new());
    // A new fill comes as near, and stays legal.
    let new = ferroute_drc::fill::fill_zones(&board).fills[0].1.clone();
    let reaches = |p: &Polygon| p.hull_violates(&Hull::disk(below(250_000), 0), 460_000);
    assert!(new[0].polys.iter().any(reaches));
    board.zones[0].fills = new;
    assert_eq!(near_pour(&board), Vec::<ItemRef>::new());
}

/// Fill edge at y = 12 mm; a routed track of net `net` whose copper edge is `gap` below it.
fn track_below_fill(net: NetId, gap: i64) -> Track {
    let y = 12_000_000 - gap - 125_000;
    track(Point::new(15_000_000, y), Point::new(25_000_000, y), net, 0, Origin::Routed)
}

#[test]
fn clearance_to_the_fill_edge_is_the_larger_of_rules_and_zone_local_clearance() {
    // KiCad 10 (`DRC_ENGINE::EvalRules`): without an explicit custom rule, the zone's own
    // `(connect_pads (clearance ..))` is max'ed with the net-class clearance.
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    board.rules.classes[0].clearance = 100_000;
    board.tracks.push(track_below_fill(a, 300_000));
    assert!(check(&board, &DrcConfig::default()).is_clean());
    // Gap 0.15 mm: above the 0.1 mm rule but below the zone's own 0.2 mm.
    board.tracks[0] = track_below_fill(a, 150_000);
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
    assert!((r.violations[0].actual - 150_000.0).abs() < 1.0);
    assert_eq!(r.violations[0].required, 200_000);
    // A net class wider than the zone clearance wins.
    board.rules.classes[0].clearance = 250_000;
    board.tracks[0] = track_below_fill(a, 220_000);
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
    assert_eq!(r.violations[0].required, 250_000);
}

#[test]
fn a_matching_custom_clearance_rule_replaces_the_zone_local_clearance() {
    use ferroute_board::custom::{Cond, ConstraintKind, CustomRule, Limits, Severity};
    // KiCad: an explicit (non-implicit) rule wins outright; local clearances are not max'ed.
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    board.rules.classes[0].clearance = 100_000;
    board.rules.custom.push(CustomRule {
        name: "all".into(),
        condition: Cond::True,
        layer: None,
        constraints: vec![(
            ConstraintKind::Clearance,
            Limits { min: Some(120_000), ..Limits::default() },
        )],
        severity: Severity::Error,
    });
    board.tracks.push(track_below_fill(a, 150_000));
    let r = check(&board, &DrcConfig::default());
    assert!(r.is_clean(), "{:#?}", r.violations);
    board.tracks[0] = track_below_fill(a, 110_000);
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
    assert_eq!(r.violations[0].required, 120_000);
}

#[test]
fn other_layers_and_same_net_copper_are_not_in_conflict() {
    let (mut board, gnd, a, _) = board(PadConnection::ThermalRelief);
    board.tracks.push(track(pt10(150, 100), pt10(150, 140), a, 1, Origin::Routed));
    board.tracks.push(track(pt10(120, 130), pt10(180, 130), gnd, 0, Origin::Routed));
    assert!(check(&board, &DrcConfig::default()).is_clean());
}

#[test]
fn existing_violations_are_not_introduced() {
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    board.tracks.push(track(pt10(150, 100), pt10(150, 140), a, 0, Origin::Existing));
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.violations.len(), 1);
    assert!(!r.violations[0].introduced);
}

#[test]
fn pads_inside_a_pour_of_their_net_are_connected() {
    let (mut board, ..) = board(PadConnection::ThermalRelief);
    let with = check(&board, &DrcConfig::default()).connectivity;
    assert_eq!(with.connections_missing, 0, "{with:#?}");
    assert_eq!((with.nets_total, with.nets_complete), (1, 1));
    board.zones.clear();
    let without = check(&board, &DrcConfig::default()).connectivity;
    assert_eq!(without.connections_missing, 3);
}

#[test]
fn pad_connection_none_isolates_pads() {
    let (board, ..) = board(PadConnection::None);
    let c = check(&board, &DrcConfig::default()).connectivity;
    assert_eq!(c.connections_missing, 3);
}

#[test]
fn thru_hole_only_is_about_reliefs_and_joins_smd_pads_solidly() {
    let (mut board, ..) = board(PadConnection::ThruHoleOnly);
    assert_eq!(check(&board, &DrcConfig::default()).connectivity.connections_missing, 0);
    let pad = ferroute_board::PadId(0);
    let connection =
        |b: &ferroute_board::Board| b.zones[0].thermal_for(b, pad, LayerId(0)).connection;
    assert_eq!(connection(&board), PadConnection::Solid);
    board.pads[0].drill = Some(ferroute_board::Drill::round(300_000, true));
    assert_eq!(connection(&board), PadConnection::ThermalRelief);
}

#[test]
fn tracks_and_vias_of_the_net_join_the_fill() {
    let (mut board, gnd, ..) = board(PadConnection::None);
    // R1 pad 2 and R2 pad 1 are tied to the fill by tracks (pad connection is off).
    board.tracks.push(track(pt10(88, 150), pt10(140, 150), gnd, 0, Origin::Routed));
    board.tracks.push(track(pt10(140, 150), pt10(192, 150), gnd, 0, Origin::Routed));
    let c = check(&board, &DrcConfig::default()).connectivity;
    assert_eq!(c.connections_missing, 2, "{c:#?}");
}

#[test]
fn unfilled_zone_contributes_nothing() {
    let (mut board, ..) = board(PadConnection::Solid);
    board.zones[0].fills.clear();
    assert!(board.zones[0].is_unfilled());
    assert_eq!(check(&board, &DrcConfig::default()).connectivity.connections_missing, 3);
}

#[test]
fn concave_fill_is_exact() {
    // L-shaped fill: a track in the notch is fine, one in the arm is not.
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    let l = Polygon::new(vec![
        pt10(20, 120),
        pt10(280, 120),
        pt10(280, 135),
        pt10(60, 135),
        pt10(60, 180),
        pt10(20, 180),
    ]);
    board.zones[0].fills[0].polys = vec![l];
    board.tracks.push(track(pt10(200, 160), pt10(250, 160), a, 0, Origin::Routed));
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.violations.iter().filter(|v| v.b == Some(ItemRef::Zone(0))).count(), 0);
    board.tracks.push(track(pt10(200, 100), pt10(200, 130), a, 0, Origin::Routed));
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.violations.iter().filter(|v| v.b == Some(ItemRef::Zone(0))).count(), 1);
}

#[test]
fn existing_copper_gets_a_micron_of_slack_but_new_copper_does_not() {
    let (mut board, _, a, _) = board(PadConnection::ThermalRelief);
    // Gap 0.1999 mm to the fill edge: KiCad fill rounding for old copper, a violation for new.
    let y = 12_000_000 - 199_900 - 125_000;
    let t = |origin| track(Point::new(15_000_000, y), Point::new(25_000_000, y), a, 0, origin);
    board.tracks.push(t(Origin::Existing));
    assert!(check(&board, &DrcConfig::default()).is_clean());
    board.tracks[0] = t(Origin::Routed);
    assert_eq!(check(&board, &DrcConfig::default()).count(ViolationKind::Clearance), 1);
}

#[test]
fn bare_npth_holes_use_the_rules_not_the_zone_local_clearance() {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::{Drill, PadShape, Side};
    // KiCad tests a hole without copper against a pour with the hole-clearance rule; the
    // zone's own clearance is only max'ed into the copper clearance constraint.
    let gap = 150_000; // between the 0.1 mm rule and the zone's own 0.2 mm
    let d = 1_000_000;
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let gnd = b.net("GND");
    // Hole edge `gap` below the fill edge at y = 12 mm.
    let c = Point::new(10_000_000, 12_000_000 - gap - d / 2);
    let spec = PadSpec {
        number: "".into(),
        local_pos: Point::new(0, 0),
        shape: PadShape::Circle { diameter: d },
        drill: Some(d),
        net: NetId::NONE,
    };
    b.footprint("H1", c, 0.0, Side::Front, &[spec]);
    let mut board = b.build();
    board.rules.classes[0].clearance = 100_000;
    board.rules.hole_clearance = 100_000;
    let (fill_board, ..) = self::board(PadConnection::ThermalRelief);
    board.zones = fill_board.zones;
    board.zones[0].net = gnd;
    let pad = board.footprints[0].pads[0];
    board.pads[pad.idx()].drill = Some(Drill::round(d, false));
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.count(ViolationKind::Clearance), 0, "{:#?}", r.violations);
    // The same pad plated (copper on every layer): the zone's 0.2 mm applies.
    board.pads[pad.idx()].drill = Some(Drill::round(d, true));
    let r = check(&board, &DrcConfig::default());
    assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
    assert_eq!(
        r.violations.iter().find(|v| v.kind == ViolationKind::Clearance).unwrap().required,
        200_000
    );
}

/// KiCad's DRC counts a plated pad on every layer its hole passes, also those it is not drawn
/// on; a track of its own net there still does not join it.
#[test]
fn a_plated_pad_is_in_the_way_on_every_layer() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (a, c) = (b.net("A"), b.net("C"));
    b.smd2("H1", pt10(150, 100), 0.0, a, a);
    let mut board = b.build();
    board.pads.truncate(1);
    let pad = &mut board.pads[0];
    (pad.local_pos, pad.shape) = (Point::ORIGIN, PadShape::Circle { diameter: mm(4) });
    (pad.layers, pad.drill) = (LayerSet::single(LayerId(1)), Some(Drill::round(mm(1), true)));
    let over = |net, y| track(pt10(50, y), pt10(250, y), net, 0, Origin::Routed);
    let clash = |b: &Board| check(b, &DrcConfig::default()).introduced().count();
    board.tracks = vec![over(c, 111)];
    assert_eq!(clash(&board), 1, "over the pad, 0.5 mm from its hole");
    board.pads[0].rings = Rings::Used { keep: LayerSet::EMPTY };
    assert_eq!(clash(&board), 0, "only the hole is left there");
    board.pads[0].rings = Rings::Every;
    board.pads[0].drill = Some(Drill::round(mm(1), false));
    assert_eq!(clash(&board), 0, "an unplated hole");
    board.pads[0].drill = Some(Drill::round(mm(1), true));
    board.tracks = vec![over(a, 100)];
    assert_eq!(clash(&board), 0);
    let loose = ferroute_drc::connectivity::loose_copper(&board);
    assert_eq!(loose.len(), 1, "no ring joins the track to the pad");
}
