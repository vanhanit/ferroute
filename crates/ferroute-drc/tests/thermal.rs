// SPDX-License-Identifier: AGPL-3.0-only
//! KiCad `starved_thermal`: a thermal relief needs `min_resolved_spokes` (2) spokes.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{
    Board, BoardEdit, IslandRemoval, LayerId, LayerSet, NetId, Origin, PadConnection, Track, Zone,
    ZoneFill,
};
use ferroute_drc::refill::refill_zones;
use ferroute_drc::{DrcConfig, ViolationKind, check};
use ferroute_geom::boolean::{bridge, difference, regions_of};
use ferroute_geom::{Point, Polygon};

fn rect_nm(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    Polygon::new(vec![
        Point::new(x0, y0),
        Point::new(x1, y0),
        Point::new(x1, y1),
        Point::new(x0, y1),
    ])
}

/// GND pour (F.Cu, 2..28 x 12..18 mm) with a thermal relief around pad 1 of R1 (pad at
/// x 6.75..7.65, y 14.525..15.475; gap 0.3 mm) and the given spokes (0.4 mm wide):
/// `l` left, `r` right. R2 (GND, x 20) is solidly inside the fill and keeps it connected.
fn board(l: bool, r: bool) -> (Board, NetId) {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (gnd, a) = (b.net("GND"), b.net("A"));
    b.smd2("R1", pt10(80, 150), 0.0, gnd, gnd);
    b.smd2("R2", pt10(200, 150), 0.0, gnd, gnd);
    b.smd2("R3", pt10(100, 50), 0.0, a, a);
    let mut board = b.build();
    let outer = rect_nm(2_000_000, 12_000_000, 28_000_000, 18_000_000);
    let void = rect_nm(6_450_000, 14_225_000, 7_950_000, 15_775_000);
    let mut polys: Vec<Polygon> =
        difference(&regions_of(&[outer]), &[void]).iter().filter_map(bridge).collect();
    if l {
        polys.push(rect_nm(6_400_000, 14_800_000, 6_800_000, 15_200_000));
    }
    if r {
        polys.push(rect_nm(7_600_000, 14_800_000, 8_000_000, 15_200_000));
    }
    let fill: Vec<Polygon> = regions_of(&polys).iter().filter_map(bridge).collect();
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::single(LayerId(0)),
        outline: rect_nm(2_000_000, 12_000_000, 28_000_000, 18_000_000),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(0), polys: fill }],
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
    });
    (board, a)
}

fn starved(board: &Board) -> usize {
    check(board, &DrcConfig::default()).count(ViolationKind::StarvedThermal)
}

/// The router keeps relief spokes free through these corridors: four per thermal pad of a
/// refillable pour, each covering its spoke axis out past the relief gap; none for pours
/// that do not yield (they are obstacles anyway).
#[test]
fn relief_corridors_cover_the_spoke_axes_of_yielding_pours() {
    let (mut board, _) = board(true, true);
    assert!(ferroute_drc::thermal::relief_corridors(&board).is_empty(), "not refillable");
    board.zones[0].yields = true;
    let c = ferroute_drc::thermal::relief_corridors(&board);
    // R1 and R2: two GND pads each (smd2 with GND on both pads), four axes per pad.
    assert_eq!(c.len(), 16);
    let pad = board.pad_ids().next().unwrap();
    let at = board.pad_position(pad);
    // A point on R1.1's right spoke, just past the relief gap, lies in a corridor.
    let probe = Point::new(at.x + 900_000, at.y);
    assert!(c.iter().any(|(l, p)| *l == LayerId(0) && p.contains(probe)));
}

#[test]
fn two_spokes_are_enough() {
    let (board, _) = board(true, true);
    assert_eq!(starved(&board), 0);
}

#[test]
fn one_spoke_is_starved() {
    let (board, _) = board(true, false);
    let rep = check(&board, &DrcConfig::default());
    let v: Vec<_> =
        rep.violations.iter().filter(|v| v.kind == ViolationKind::StarvedThermal).collect();
    assert_eq!(v.len(), 1, "{:#?}", rep.violations);
    assert_eq!(v[0].required, 2);
    assert!((v[0].actual - 1.0).abs() < 1e-9);
}

#[test]
fn the_board_sets_how_many_spokes_a_relief_needs() {
    let (mut one, _) = board(true, false);
    one.rules.min_resolved_spokes = 1;
    assert_eq!(starved(&one), 0, "one spoke is enough when the board asks for one");
    let (mut three, _) = board(true, true);
    three.rules.min_resolved_spokes = 3;
    let rep = check(&three, &DrcConfig::default());
    let v: Vec<_> =
        rep.violations.iter().filter(|v| v.kind == ViolationKind::StarvedThermal).collect();
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].required, 3);
}

#[test]
fn a_pad_without_any_spoke_is_not_reported() {
    // KiCad skips pads the fill does not reach at all; connectivity owns that case.
    let (board, _) = board(false, false);
    assert_eq!(starved(&board), 0);
}

#[test]
fn a_solid_connection_has_no_spokes_to_count() {
    let (mut board, _) = board(true, false);
    board.zones[0].pad_connection = PadConnection::Solid;
    assert_eq!(starved(&board), 0);
}

#[test]
fn pad_and_footprint_overrides_beat_the_zone_connection() {
    // Zone says thermal relief and the pad is starved (one spoke) ...
    let (mut board, _) = board(true, false);
    assert_eq!(starved(&board), 1);
    // ... a solid pad override resolves the connection to solid: not checked.
    board.pads[0].zone_connect = Some(PadConnection::Solid);
    assert_eq!(starved(&board), 0);
    board.pads[0].zone_connect = Some(PadConnection::None);
    assert_eq!(starved(&board), 0);
    // Footprint-level override applies to pads without their own; the pad wins over it.
    board.pads[0].zone_connect = None;
    board.footprints[0].zone_connect = Some(PadConnection::Solid);
    assert_eq!(starved(&board), 0);
    board.pads[0].zone_connect = Some(PadConnection::ThermalRelief);
    assert_eq!(starved(&board), 1);
    // A zone that is solid is overridden back to thermal by the pad.
    board.footprints[0].zone_connect = None;
    board.zones[0].pad_connection = PadConnection::Solid;
    assert_eq!(starved(&board), 1);
}

#[test]
fn thermal_parameters_resolve_pad_then_footprint_then_zone() {
    let (mut board, _) = board(true, false);
    let z = board.zones[0].clone();
    let id = ferroute_board::PadId(0);
    let t = z.thermal_for(&board, id, LayerId(0));
    assert_eq!(
        (t.gap, t.bridge_width),
        (Zone::DEFAULT_THERMAL_GAP, Zone::DEFAULT_THERMAL_BRIDGE_WIDTH)
    );
    board.footprints[0].thermal_gap = Some(300_000);
    board.footprints[0].thermal_bridge_width = Some(400_000);
    board.pads[0].thermal_gap = Some(250_000);
    let t = z.thermal_for(&board, id, LayerId(0));
    assert_eq!((t.gap, t.bridge_width), (250_000, 400_000));
}

/// A wide spoke wraps round a corner of the pad, so the middle of its outline lies under the
/// pad: it still is one spoke, and one is not enough.
#[test]
fn a_spoke_round_a_corner_of_the_pad_is_counted() {
    let (mut board, _) = board(false, false);
    let mut polys = board.zones[0].fills[0].polys.clone();
    polys.push(rect_nm(6_900_000, 14_700_000, 8_000_000, 15_800_000));
    board.zones[0].fills[0].polys = regions_of(&polys).iter().filter_map(bridge).collect();
    assert_eq!(starved(&board), 1);
}

/// Spokes to an island that holds nothing but the pad count only when nothing else does, and
/// KiCad looks for that among the tracks of every layer: a pad with one track on the back
/// that ends above the island has one spoke, not two.
#[test]
fn a_track_on_another_layer_voids_the_spokes_to_an_island_of_the_pad_alone() {
    let (mut board, _) = board(true, true);
    let island = rect_nm(5_500_000, 13_500_000, 8_200_000, 16_500_000);
    let polys = regions_of(&board.zones[0].fills[0].polys);
    let cut = ferroute_geom::boolean::intersection(&polys, &regions_of(&[island]));
    board.zones[0].fills[0].polys = cut.iter().filter_map(bridge).collect();
    board.pads[0].layers = LayerSet(3);
    assert_eq!(starved(&board), 0, "both spokes count as long as they are alone");
    let gnd = board.zones[0].net;
    board.tracks.push(Track {
        start: Point::new(7_200_000, 15_000_000),
        end: Point::new(7_200_000, 16_200_000),
        width: 250_000,
        layer: LayerId(1),
        net: gnd,
        locked: false,
        origin: Origin::Routed,
    });
    assert_eq!(starved(&board), 1);
    // A second track, on the layer of the pour, makes it two.
    let front = Track {
        end: Point::new(8_100_000, 15_000_000),
        layer: LayerId(0),
        ..board.tracks[0].clone()
    };
    board.tracks.push(front);
    assert_eq!(starved(&board), 0);
}

/// Where the fill past the relief gap is a strip too thin for a track to run on into, a
/// manual spoke ends where the relief's own spoke does.
#[test]
fn a_manual_spoke_ends_inside_a_thin_strip_of_fill() {
    let (mut board, _) = board(true, false);
    let pad = board.pad_ids().next().unwrap();
    // Right of the pad the pour is 0.28 mm wide, from the relief gap (0.5 mm) on.
    let x = board.pad_hull(pad).bbox().max.x + 500_000;
    let polys = regions_of(&board.zones[0].fills[0].polys);
    let cut = |x0, x1| rect_nm(x0, 13_000_000, x1, 17_000_000);
    let rest = difference(&polys, &[cut(6_000_000, x), cut(x + 280_000, x + 2_000_000)]);
    board.zones[0].fills[0].polys = rest.iter().filter_map(bridge).collect();
    let ends: Vec<i64> =
        ferroute_drc::thermal::manual_spoke_tracks(&board, 0, LayerId(0), pad, 250_000)
            .iter()
            .map(|t| t.end.x)
            .filter(|&e| e > x)
            .collect();
    assert!(ends.iter().any(|&e| e < x + 155_000), "{ends:?}");
}

#[test]
fn a_same_net_track_into_the_fill_counts_as_a_manual_spoke() {
    let (mut board, _) = board(true, false);
    let gnd = board.zones[0].net;
    board.tracks.push(Track {
        start: Point::new(7_200_000, 15_000_000),
        end: Point::new(7_200_000 + 1_500_000, 15_000_000),
        width: 250_000,
        layer: LayerId(0),
        net: gnd,
        locked: false,
        origin: Origin::Routed,
    });
    assert_eq!(starved(&board), 0);
}

/// The stored fill of [`board`] with a fill blob under the pad (it joins the inner ends of
/// both spokes, as in fills that keep copper below a thermal pad) and, when `walled`, a
/// keep-out wall that stops the *left* spoke at the edge of the relief void: the spoke is
/// then a sliver attached to nothing but the pad. KiCad's refill drops it and reports the
/// pad starved (field audit: C4.2 and U5 of a ferroute-routed board).
fn blob_board(walled: bool) -> Board {
    let (mut board, _) = board(true, true);
    let mut polys = board.zones[0].fills[0].polys.clone();
    polys.push(rect_nm(6_750_000, 14_525_000, 7_650_000, 15_475_000));
    let mut regions = regions_of(&polys);
    if walled {
        regions = difference(&regions, &[rect_nm(5_900_000, 14_000_000, 6_450_000, 16_000_000)]);
    }
    board.zones[0].fills[0].polys = regions.iter().filter_map(bridge).collect();
    board
}

#[test]
fn a_blob_under_the_pad_does_not_connect_a_walled_in_spoke() {
    assert_eq!(starved(&blob_board(false)), 0, "both spokes reach the pour");
    let board = blob_board(true);
    let rep = check(&board, &DrcConfig::default());
    let v: Vec<_> =
        rep.violations.iter().filter(|v| v.kind == ViolationKind::StarvedThermal).collect();
    assert_eq!(v.len(), 1, "{:#?}", rep.violations);
    assert!((v[0].actual - 1.0).abs() < 1e-9);
}

fn refilled(board: &Board) -> (Board, Vec<String>) {
    let mut b = board.clone();
    b.zones[0].yields = true;
    let r = refill_zones(&b);
    let mut after = b;
    after.apply(&BoardEdit { zone_fills: r.fills, ..BoardEdit::default() });
    after.zones[0].yields = false;
    (after, r.notes)
}

fn cut_right_spoke(board: &mut Board, net: NetId) {
    board.tracks.push(Track {
        start: Point::new(8_000_000, 12_500_000),
        end: Point::new(8_000_000, 17_500_000),
        width: 250_000,
        layer: LayerId(0),
        net,
        locked: false,
        origin: Origin::Routed,
    });
}

/// A refill that starves a relief leaves it as KiCad's own refill would (cutting the fill
/// around the pad would not survive a KiCad refill): the oracle reports it, and a manual
/// spoke along a free relief axis — a track KiCad counts as a spoke — resolves it.
#[test]
fn a_starved_relief_stays_visible_and_a_manual_spoke_resolves_it() {
    let (mut board, a) = board(true, true);
    cut_right_spoke(&mut board, a);
    let (after, notes) = refilled(&board);
    assert_eq!(starved(&after), 1, "{notes:?}");
    let pad = after.pad_ids().next().unwrap();
    let cands = ferroute_drc::thermal::manual_spoke_tracks(&after, 0, LayerId(0), pad, 250_000);
    assert!(!cands.is_empty());
    for t in &cands {
        assert_eq!(t.start, after.pad_position(pad), "spokes start at the pad centre");
        assert!((t.end - t.start).is_octilinear());
    }
    // The right axis runs into net A's track (the oracle rejects it); another axis works.
    let fixed = cands.iter().find_map(|t| {
        let mut b = after.clone();
        b.tracks.push(t.clone());
        let rep = check(&b, &DrcConfig::default());
        rep.is_clean().then_some(b)
    });
    let fixed = fixed.expect("a legal manual spoke");
    assert_eq!(starved(&fixed), 0);
    // The track walling the right spoke is what `relief_blockers` names.
    assert_eq!(ferroute_drc::thermal::relief_blockers(&after, 0, LayerId(0), pad), vec![a]);
}

#[test]
fn a_refill_that_keeps_both_spokes_changes_nothing_about_the_relief() {
    let (mut board, a) = board(true, true);
    board.tracks.push(Track {
        start: Point::new(12_000_000, 12_500_000),
        end: Point::new(12_000_000, 17_500_000),
        width: 250_000,
        layer: LayerId(0),
        net: a,
        locked: false,
        origin: Origin::Routed,
    });
    let (after, notes) = refilled(&board);
    assert!(notes.is_empty(), "{notes:?}");
    assert_eq!(starved(&after), 0);
}

#[test]
fn a_relief_that_was_already_starved_is_not_cut_by_the_refill() {
    let (mut board, a) = board(true, false);
    cut_right_spoke(&mut board, a);
    let (_, notes) = refilled(&board);
    assert!(notes.iter().all(|n| !n.contains("starved")), "{notes:?}");
}
