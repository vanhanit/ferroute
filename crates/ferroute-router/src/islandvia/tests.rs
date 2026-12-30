// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{IslandRemoval, LayerId, LayerSet, PadConnection, Zone, ZoneFill};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Polygon, Rect};

const GND: NetId = NetId(1);

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    Polygon::from_rect(Rect::new(pt10(x0, y0), pt10(x1, y1)))
}

fn pour(layer: u8, polys: Vec<Polygon>) -> Zone {
    let layer = LayerId(layer);
    Zone {
        name: String::new(),
        net: GND,
        layers: LayerSet::single(layer),
        fills: vec![ZoneFill { layer, polys }],
        outline: rect(5, 5, 295, 195),
        cutouts: Vec::new(),
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::Solid,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
        thermal_gap: 500_000,
        thermal_bridge_width: 500_000,
    }
}

/// Two front islands of ground with a pad each over a ground plane on In1, which only the
/// upper one reaches; back tracks up to `covered` (tenths of a mm) block vias in the lower.
fn board(covered: i64) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (gnd, back) = (b.net("GND"), b.net("BACK"));
    assert_eq!(gnd, GND);
    b.smd2("C1", pt10(60, 50), 0.0, gnd, NetId::NONE);
    b.smd2("C2", pt10(60, 150), 0.0, gnd, NetId::NONE);
    b.via(pt10(200, 150), 600_000, 300_000, gnd, Origin::Existing);
    for k in 0..12 {
        b.track(pt10(5, 5 + 8 * k), pt10(covered, 5 + 8 * k), 250_000, 3, back, Origin::Existing);
    }
    let mut board = b.build();
    let islands = vec![rect(5, 5, 295, 90), rect(5, 110, 295, 195)];
    board.zones = vec![pour(0, islands), pour(1, vec![rect(5, 5, 295, 195)])];
    board
}

fn open(b: &Board) -> usize {
    check(b, &DrcConfig::default()).connectivity.connections_missing
}

#[test]
fn an_island_is_joined_where_it_has_room() {
    let mut b = board(200);
    assert_eq!(open(&b), 1);
    let was = check(&b, &DrcConfig::default()).violations.len();
    let vias = island_vias(&b, &[true, true], &[GND]);
    assert_eq!(vias.len(), 1, "one via joins the island: {vias:?}");
    assert!(vias[0].pos.x > mm(20) && vias[0].pos.y < mm(9));
    b.vias.extend(vias);
    assert_eq!(open(&b), 0);
    assert_eq!(check(&b, &DrcConfig::default()).violations.len(), was);
    assert!(island_vias(&b, &[true, true], &[GND]).is_empty(), "nothing left to join");
}

#[test]
fn no_via_without_room_or_against_a_via_limit() {
    assert!(island_vias(&board(295), &[true, true], &[GND]).is_empty());
    let mut b = board(200);
    b.nets[GND.idx()].constraints.max_vias = Some(4);
    assert!(island_vias(&b, &[true, true], &[GND]).is_empty());
}

#[test]
fn an_island_without_pads_is_left_alone() {
    let mut b = board(200);
    b.pads.iter_mut().take(2).for_each(|p| p.net = NetId::NONE);
    assert!(island_vias(&b, &[true, true], &[GND]).is_empty());
}
