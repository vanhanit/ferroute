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

#[test]
fn isolating_a_pad_clears_its_neighbourhood_and_leaves_no_starved_relief() {
    let board = thermal_board(0.0);
    let after = generated(&board);
    let pad = board.pad_ids().next().unwrap();
    let at = board.pad_position(pad);
    assert!(hits(&after, 0, Point::new(at.x, at.y + 500_000)), "a spoke reaches the pad");
    let polys = ferroute_drc::refill::isolate_pad(&after, 0, ferroute_board::LayerId(0), pad);
    let mut iso = after.clone();
    iso.zones[0].fills[0].polys = polys;
    // Nothing of the fill within the relief neighbourhood any more; far copper stays.
    assert!(!hits(&iso, 0, Point::new(at.x, at.y + 500_000)));
    assert!(hits(&iso, 0, Point::new(at.x, at.y + mm(5))));
    assert!(area(&regs(&iso, 0)) < area(&regs(&after, 0)));
    let rep = check(&iso, &DrcConfig::default());
    assert!(rep.violations.iter().all(|v| v.kind != ViolationKind::StarvedThermal));
    assert!(rep.introduced().next().is_none(), "{:#?}", rep.violations);
}
