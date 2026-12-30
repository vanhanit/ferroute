// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{IslandRemoval, LayerId, LayerSet, PadConnection, Zone, ZoneFill};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Polygon, Rect};

fn plane(board: &mut Board, net: NetId, layer: u8) {
    let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(395, 195)));
    let layer = LayerId(layer);
    board.zones.push(Zone {
        name: String::new(),
        net,
        layers: LayerSet::EMPTY.with(layer),
        fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
        outline,
        cutouts: Vec::new(),
        clearance: 200_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::default(),
        islands: IslandRemoval::default(),
        yields: false,
        fixed: false,
        thermal_gap: 500_000,
        thermal_bridge_width: 500_000,
    });
}

/// `n` fast nets side by side, `pitch10` tenths of a mm apart, that each change from F.Cu to
/// B.Cu at x = 20 mm, over ground on both inner layers.
fn board(n: i64, pitch10: i64) -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(20), 4);
    let gnd = b.net("GND");
    for i in 0..n {
        let net = b.net(&format!("FAST{i}"));
        let y = 50 + i * pitch10;
        b.track(pt10(50, y), pt10(200, y), 200_000, 0, net, Origin::Routed);
        b.track(pt10(200, y), pt10(350, y), 200_000, 3, net, Origin::Routed);
        b.via(pt10(200, y), 600_000, 300_000, net, Origin::Routed);
    }
    let mut board = b.build();
    for net in board.nets.iter_mut().skip(2) {
        net.constraints.frequency_hz = Some(100_000_000);
    }
    plane(&mut board, gnd, 1);
    plane(&mut board, gnd, 2);
    board
}

fn run(board: &Board) -> Vec<Via> {
    return_vias(board, &vec![true; board.zones.len()], &AuditConfig::default())
}

fn with(board: &Board, vias: Vec<Via>) -> Board {
    let mut after = board.clone();
    after.vias.extend(vias);
    for z in &mut after.zones {
        z.yields = true;
    }
    after
}

fn open_changes(board: &Board) -> usize {
    layer_changes(board, &Planes::of(board), &AuditConfig::default())
        .iter()
        .filter(|c| !c.served)
        .count()
}

#[test]
fn a_layer_change_gets_a_legal_ground_via() {
    let board = board(1, 0);
    assert_eq!(open_changes(&board), 1);
    let vias = run(&board);
    assert_eq!((vias.len(), vias[0].net), (1, NetId(1)));
    let after = with(&board, vias);
    assert_eq!(open_changes(&after), 0);
    let rep = check(&after, &DrcConfig::default());
    assert_eq!(rep.introduced().count(), 0, "{:?}", rep.violations);
}

#[test]
fn neighbours_share_a_via_and_far_ones_do_not() {
    let near = board(3, 12);
    assert_eq!(run(&near).len(), 1);
    assert_eq!(open_changes(&with(&near, run(&near))), 0);
    let far = board(3, 50);
    assert_eq!(run(&far).len(), 3);
}

#[test]
fn nothing_is_added_where_it_cannot_help_or_is_not_allowed() {
    // Already served.
    let mut b = board(1, 0);
    b.vias.extend(run(&b));
    assert!(run(&b).is_empty());
    // The user's own copper is left as it is.
    let mut b = board(1, 0);
    b.vias[0].origin = Origin::Existing;
    assert!(run(&b).is_empty());
    // The other plane belongs to another net.
    let mut b = board(1, 0);
    b.nets.push(ferroute_board::Net::new("+3V3", 0));
    b.zones[1].net = NetId(3);
    assert!(run(&b).is_empty());
    // A via limit on ground.
    let mut b = board(1, 0);
    b.nets[1].constraints.max_vias = Some(4);
    assert!(run(&b).is_empty());
    // No room: a pour of another net on top that is not refilled.
    let mut b = board(1, 0);
    b.nets.push(ferroute_board::Net::new("+3V3", 0));
    plane(&mut b, NetId(3), 0);
    let mut refilled = vec![true; 3];
    assert_eq!(return_vias(&b, &refilled, &AuditConfig::default()).len(), 1);
    refilled[2] = false;
    assert!(return_vias(&b, &refilled, &AuditConfig::default()).is_empty());
}
