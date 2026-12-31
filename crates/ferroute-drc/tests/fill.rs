// SPDX-License-Identifier: AGPL-3.0-only
//! Generative pour fill: zone area minus negatives, healing removed copper.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{
    Board, BoardEdit, IslandRemoval, Keepout, LayerId, LayerSet, NetId, Origin, PadConnection,
    Track, Zone, ZoneFill,
};
use ferroute_drc::fill::fill_zones;
use ferroute_drc::{DrcConfig, ViolationKind, check};
use ferroute_geom::boolean::{Region, bridge, difference, intersection, offset, regions_of};
use ferroute_geom::{Point, Polygon};

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    Polygon::new(vec![pt10(x0, y0), pt10(x1, y0), pt10(x1, y1), pt10(x0, y1)])
}

fn zone(net: NetId, outline: Polygon) -> Zone {
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(LayerId(0)),
        fills: vec![ZoneFill { layer: LayerId(0), polys: vec![outline.clone()] }],
        outline,
        cutouts: Vec::new(),
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::Solid,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: IslandRemoval::Never,
        yields: false,
        fixed: false,
    }
}

fn track(a: Point, b: Point, net: NetId) -> Track {
    Track {
        start: a,
        end: b,
        width: 250_000,
        layer: LayerId(0),
        net,
        locked: false,
        origin: Origin::Routed,
    }
}

fn generated(board: &Board) -> Board {
    let r = fill_zones(board);
    let mut after = board.clone();
    after.apply(&BoardEdit { zone_fills: r.fills, ..BoardEdit::default() });
    after
}

fn regs(b: &Board, zi: usize) -> Vec<Region> {
    regions_of(&b.zones[zi].fills[0].polys)
}

fn area(regions: &[Region]) -> i128 {
    regions.iter().map(Region::area2).sum()
}

fn hits(b: &Board, zi: usize, p: Point) -> bool {
    regs(b, zi).iter().any(|r| r.contains(p))
}

fn base() -> (Board, NetId, NetId) {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (gnd, a) = (b.net("GND"), b.net("A"));
    (b.build(), gnd, a)
}

fn clean(b: &Board) {
    let rep = check(b, &DrcConfig::default());
    assert!(rep.is_clean(), "{:#?}", rep.violations);
}

#[test]
fn an_empty_board_fills_the_outline_inside_the_edge_clearance() {
    let (mut board, gnd, _) = base();
    board.zones.push(zone(gnd, rect(0, 0, 300, 200)));
    let after = generated(&board);
    let edge = board.rules.edge_clearance;
    let inside = offset(&regions_of(std::slice::from_ref(&board.outline.outer)), -edge);
    let want = intersection(&regions_of(std::slice::from_ref(&board.zones[0].outline)), &inside);
    let (got, want) = (area(&regs(&after, 0)), area(&want));
    assert!((got - want).abs() * 1000 <= want, "{got} vs {want}");
}

#[test]
fn another_nets_track_is_cut_with_clearance() {
    let (mut board, gnd, a) = base();
    board.tracks.push(track(pt10(50, 100), pt10(250, 100), a));
    board.zones.push(zone(gnd, rect(20, 20, 280, 180)));
    let after = generated(&board);
    assert!(!hits(&after, 0, pt10(150, 100)));
    assert!(hits(&after, 0, pt10(150, 140)));
    clean(&after);
}

fn thermal_board(rot: f64) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let gnd = b.net("GND");
    b.smd2("R1", pt10(150, 100), rot, gnd, gnd);
    let mut board = b.build();
    let mut z = zone(gnd, rect(20, 20, 280, 180));
    z.pad_connection = PadConnection::ThermalRelief;
    z.islands = IslandRemoval::Always;
    board.zones.push(z);
    board
}

#[test]
fn thermal_pads_get_a_relief_gap_and_enough_spokes() {
    for rot in [0.0, 45.0] {
        let board = thermal_board(rot);
        let after = generated(&board);
        let pad = board.pad_position(board.pad_ids().next().unwrap());
        assert!(hits(&after, 0, Point::new(pad.x, pad.y + mm(5))), "rot {rot}");
        // The relief gap: no copper right next to the pad corner.
        assert!(!hits(&after, 0, Point::new(pad.x - 300_000, pad.y + 900_000)), "rot {rot}");
        let rep = check(&after, &DrcConfig::default());
        assert!(
            rep.violations.iter().all(|v| v.kind != ViolationKind::StarvedThermal),
            "rot {rot}: {:#?}",
            rep.violations
        );
        assert!(rep.is_clean(), "rot {rot}: {:#?}", rep.violations);
        assert_eq!(rep.connectivity.connections_missing, 0, "rot {rot}");
    }
}

/// KiCad removes necks below the minimum width after it has added the spokes, so a spoke that
/// a track pares down that far is gone in its refill: a relief that counts it is starved.
#[test]
fn a_spoke_pared_down_below_the_minimum_width_goes() {
    let mut board = thermal_board(0.0);
    let pad = board.pad_position(board.pad_ids().next().unwrap());
    let neck = |x: i64| Point::new(pad.x + x, pad.y + 850_000);
    let other = NetId(u32::try_from(board.nets.len()).unwrap());
    board.nets.push(ferroute_board::Net { name: "A".into(), ..board.nets[1].clone() });
    // The spoke spans ±0.25 mm; the track's clearance takes all but 0.15 mm of it.
    board.tracks.push(track(neck(-1_200_000), neck(-225_000), other));
    let after = generated(&board);
    assert!(!hits(&after, 0, neck(175_000)));
    // 0.35 mm left: wide enough.
    board.tracks[0].end = neck(-425_000);
    let after = generated(&board);
    assert!(hits(&after, 0, neck(175_000)));
    clean(&after);
}

/// KiCad ends a spoke half the zone's minimum width past the relief gap, whatever the width
/// of the spoke, so it reaches a strip of fill that is only a little wider than that minimum.
#[test]
fn a_spoke_reaches_a_strip_barely_wider_than_the_minimum() {
    let mut board = thermal_board(0.0);
    board.zones[0].min_thickness = 200_000;
    let ids: Vec<_> = board.pad_ids().collect();
    let pad = board.pad_position(ids[0]);
    let hull = board.pad_hull(ids[0]);
    let relief = hull.bbox().max.y + board.zones[0].thermal_gap;
    let other = NetId(u32::try_from(board.nets.len()).unwrap());
    board.nets.push(ferroute_board::Net { name: "A".into(), ..board.nets[1].clone() });
    // The strip between the relief gap and the track's clearance is 0.23 mm wide.
    let y = relief + 230_000 + 200_000 + 125_000;
    let at = |x: i64| Point::new(pad.x + x, y);
    board.tracks.push(track(at(-3_000_000), at(3_000_000), other));
    let after = generated(&board);
    assert!(hits(&after, 0, Point::new(pad.x, relief + 115_000)), "no strip");
    assert!(hits(&after, 0, Point::new(pad.x, relief - 100_000)), "no spoke");
    clean(&after);
}

/// KiCad keeps the spokes of two pads that reach into each other, even where the gap between the
/// pads has no other fill. A pad with that spoke alone is starved.
#[test]
fn spokes_that_reach_each_other_join_two_pads() {
    let mut board = thermal_board(0.0);
    let pads: Vec<Point> = board.pad_ids().map(|p| board.pad_position(p)).collect();
    let hulls: Vec<_> = board.pad_ids().map(|p| board.pad_hull(p).bbox()).collect();
    let between = Point::new((pads[0].x + pads[1].x) / 2, pads[0].y);
    let gap = hulls[1].min.x - hulls[0].max.x;
    // The reliefs overlap: nothing is left of the pour between the pads.
    board.zones[0].thermal_gap = gap / 2 + 10_000;
    assert!(hits(&generated(&board), 0, between));
    // Farther apart than the spokes reach, with the pour kept out by other copper.
    board.zones[0].thermal_gap = gap / 4;
    let other = NetId(u32::try_from(board.nets.len()).unwrap());
    board.nets.push(ferroute_board::Net { name: "A".into(), ..board.nets[1].clone() });
    let at = |y: i64| Point::new(between.x, between.y + y);
    board.tracks.push(track(at(-1_000_000), at(1_000_000), other));
    assert!(!hits(&generated(&board), 0, between));
}

#[test]
fn solid_pads_touch_the_fill_and_none_pads_are_isolated() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let gnd = b.net("GND");
    b.smd2("R1", pt10(150, 100), 0.0, gnd, gnd);
    let mut board = b.build();
    let mut z = zone(gnd, rect(20, 20, 280, 180));
    z.islands = IslandRemoval::Always;
    board.zones.push(z);
    let solid = generated(&board);
    clean(&solid);
    let pad = board.pad_position(board.pad_ids().next().unwrap());
    assert!(hits(&solid, 0, pad), "fill covers the solid pad");
    board.zones[0].pad_connection = PadConnection::None;
    board.zones[0].islands = IslandRemoval::Never;
    let none = generated(&board);
    assert!(!hits(&none, 0, pad));
    assert!(!hits(&none, 0, Point::new(pad.x, pad.y + 600_000)), "clearance around the pad");
    clean(&none);
}

#[test]
fn cutouts_keepouts_and_the_board_edge_stay_empty() {
    let (mut board, gnd, _) = base();
    let mut z = zone(gnd, rect(0, 0, 300, 200));
    z.cutouts.push(rect(40, 40, 80, 80));
    board.zones.push(z);
    board.keepouts.push(Keepout {
        area: rect(120, 40, 160, 80),
        layers: LayerSet::single(LayerId(0)),
        no_tracks: false,
        no_vias: false,
        no_pads: false,
        no_footprints: false,
        no_pours: true,
        owner: None,
    });
    let after = generated(&board);
    assert!(!hits(&after, 0, pt10(60, 60)));
    assert!(!hits(&after, 0, pt10(140, 60)));
    assert!(hits(&after, 0, pt10(200, 60)));
    let edge = board.rules.edge_clearance;
    assert!(!hits(&after, 0, Point::new(edge / 2, mm(10))));
    assert!(hits(&after, 0, Point::new(edge + 400_000, mm(10))));
}

#[test]
fn the_higher_priority_zone_wins_and_the_lower_keeps_clearance() {
    let (mut board, gnd, a) = base();
    let mut hi = zone(a, rect(20, 20, 160, 180));
    hi.priority = 2;
    board.zones.push(hi);
    board.zones.push(zone(gnd, rect(100, 20, 280, 180)));
    let after = generated(&board);
    assert!(hits(&after, 0, pt10(130, 100)), "higher priority keeps the overlap");
    assert!(!hits(&after, 1, pt10(130, 100)));
    assert!(hits(&after, 1, pt10(200, 100)));
    clean(&after);
}

#[test]
fn unconnected_islands_are_dropped_with_island_removal_always() {
    let (mut board, gnd, a) = base();
    board.tracks.push(track(pt10(140, 10), pt10(140, 190), a));
    let mut z = zone(gnd, rect(20, 20, 280, 180));
    z.islands = IslandRemoval::Always;
    board.zones.push(z);
    let after = generated(&board);
    assert!(regs(&after, 0).is_empty(), "no GND copper to connect either half");
    board.zones[0].islands = IslandRemoval::Never;
    assert_eq!(regs(&generated(&board), 0).len(), 2);
}

#[test]
fn removed_copper_heals() {
    let (mut board, gnd, _) = base();
    board.zones.push(zone(gnd, rect(20, 20, 280, 180)));
    // The stored fill has a hole where a track used to be.
    let holed = difference(&regions_of(&[rect(20, 20, 280, 180)]), &[rect(140, 90, 160, 110)]);
    board.zones[0].fills[0].polys = holed.iter().map(|r| bridge(r).unwrap()).collect();
    assert!(!hits(&board, 0, pt10(150, 100)));
    let after = generated(&board);
    assert!(hits(&after, 0, pt10(150, 100)));
}

#[test]
fn generation_is_deterministic() {
    let (mut board, gnd, a) = base();
    board.tracks.push(track(pt10(50, 100), pt10(250, 120), a));
    board.zones.push(zone(gnd, rect(20, 20, 280, 180)));
    assert_eq!(fill_zones(&board), fill_zones(&board));
}
