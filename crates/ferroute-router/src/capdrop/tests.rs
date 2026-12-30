// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{IslandRemoval, LayerId, LayerSet, PadConnection, Zone, ZoneFill};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Polygon, Rect};

/// A capacitor over ground on In1.Cu whose ground pad's only via is 10 mm away; `walls` are
/// tracks of another net as (x0, y0, x1, y1) in tenths of a mm.
fn board(origin: Origin, walls: &[(i64, i64, i64, i64)]) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (gnd, v33, sig) = (b.net("GND"), b.net("+3V3"), b.net("S"));
    b.smd2("C1", pt10(100, 100), 0.0, v33, gnd);
    b.via(pt10(210, 100), 600_000, 300_000, gnd, origin);
    for &(x0, y0, x1, y1) in walls {
        b.track(pt10(x0, y0), pt10(x1, y1), 200_000, 0, sig, Origin::Existing);
    }
    let mut board = b.build();
    let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(295, 195)));
    let layer = LayerId(1);
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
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
    board
}

fn far(b: &Board) -> usize {
    far_drops(b, &Planes::of(b), &AuditConfig::default()).len()
}

fn run(b: &Board) -> Vec<Drop> {
    capacitor_drops(b, &[true], &AuditConfig::default())
}

#[test]
fn a_far_capacitor_gets_a_legal_via_of_its_own() {
    let ground = board(Origin::Routed, &[]);
    // The same with the pad's sides walled in: only outward is left.
    let walled = board(Origin::Routed, &[(60, 88, 140, 88), (60, 112, 140, 112)]);
    // Straight out is blocked too, but not round the corner.
    let bent = board(Origin::Routed, &[(60, 88, 130, 88), (60, 112, 112, 112), (122, 88, 122, 98)]);
    // A ground track leaves the pad and only it has room.
    let mut tracked =
        board(Origin::Routed, &[(60, 88, 140, 88), (60, 112, 140, 112), (145, 88, 145, 112)]);
    let on = Track {
        start: pt10(108, 100),
        end: pt10(140, 100),
        width: 200_000,
        ..tracked.tracks[0].clone()
    };
    tracked.tracks.push(Track { net: NetId(1), origin: Origin::Routed, ..on });
    assert!(run(&tracked)[0].stub.is_empty());
    for b in [ground, walled, bent, tracked] {
        assert_eq!(far(&b), 1);
        let drops = run(&b);
        assert_eq!(drops.len(), 1);
        let mut after = b;
        after.tracks.extend(drops[0].stub.iter().cloned());
        after.vias.push(drops[0].via.clone());
        assert_eq!(far(&after), 0);
        let rep = check(&after, &DrcConfig::default());
        assert_eq!(rep.introduced().count(), 0, "{:?}", rep.violations);
        assert!(ferroute_drc::quality::acute_angles(&after).is_empty());
    }
}

#[test]
fn nets_of_other_runs_and_pads_without_room_are_left_alone() {
    assert!(run(&board(Origin::Existing, &[])).is_empty(), "the net is the user's own");
    let cage = [(60, 88, 140, 88), (60, 112, 140, 112), (120, 88, 120, 112)];
    assert!(run(&board(Origin::Routed, &cage)).is_empty(), "no room");
}
