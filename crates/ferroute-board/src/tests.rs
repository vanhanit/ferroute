// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_geom::{Angle, Point, Polygon, Rect};

/// Minimal two-pad board used by several unit tests.
pub(crate) fn tiny_board() -> Board {
    let mut b = Board {
        copper_layers: vec![
            CopperLayer { name: "F.Cu".into(), routable: true },
            CopperLayer { name: "B.Cu".into(), routable: true },
        ],
        nets: vec![Net::new(String::new(), 0), Net::new("SIG", 0)],
        outline: Outline {
            outer: Polygon::from_rect(Rect::new(
                Point::new(0, 0),
                Point::new(20_000_000, 10_000_000),
            )),
            holes: vec![],
        },
        ..Board::default()
    };
    let pl = Placement { pos: Point::new(5_000_000, 5_000_000), rot: Angle::ZERO };
    b.footprints.push(Footprint {
        reference: "R1".into(),
        lib_id: "R_0603".into(),
        placement: pl,
        original: pl,
        side: Side::Front,
        locked: false,
        mobility: Mobility::Fixed,
        courtyard_local: Polygon::from_rect(Rect::new(
            Point::new(-1_500_000, -800_000),
            Point::new(1_500_000, 800_000),
        )),
        courtyard_parts: Vec::new(),
        has_courtyard: true,
        courtyard_exact: true,
        pads: vec![PadId(0), PadId(1)],
        jumpers: Vec::new(),
        zone_connect: None,
        thermal_gap: None,
        thermal_bridge_width: None,
    });
    for (i, x) in [-800_000, 800_000].into_iter().enumerate() {
        b.pads.push(Pad {
            footprint: FootprintId(0),
            number: format!("{}", i + 1),
            net: if i == 0 { NetId(1) } else { NetId::NONE },
            pin: None,
            local_pos: Point::new(x, 0),
            local_rot: Angle::ZERO,
            shape: PadShape::RoundRect { w: 800_000, h: 950_000, radius: 200_000 },
            layers: LayerSet::single(LayerId(0)),
            drill: None,
            zone_connect: None,
            thermal_gap: None,
            thermal_bridge_width: None,
            clearance: None,
            rings: crate::Rings::Every,
        });
    }
    b
}

#[test]
fn tiny_board_validates() {
    tiny_board().validate().expect("valid");
}

#[test]
fn pad_hull_follows_rotation() {
    let mut b = tiny_board();
    let before = b.pad_position(PadId(0));
    assert_eq!(before, Point::new(4_200_000, 5_000_000));
    b.footprints[0].placement.rot = Angle::from_degrees(90.0);
    // Local (-0.8, 0) rotated +90° (KiCad) = (0, +0.8) → below the anchor in y-down.
    assert_eq!(b.pad_position(PadId(0)), Point::new(5_000_000, 5_800_000));
    let h = b.pad_hull(PadId(0));
    let bb = h.bbox();
    // Rotated pad: 0.95 wide in x, 0.8 tall in y.
    assert_eq!(bb.width(), 950_000);
    assert_eq!(bb.height(), 800_000);
}

#[test]
fn layer_set_ops() {
    let s = LayerSet::span(LayerId(3), LayerId(1));
    assert_eq!(s.iter().map(|l| l.0).collect::<Vec<_>>(), vec![1, 2, 3]);
    assert!(LayerSet::all(2).contains(LayerId(1)));
    assert!(!LayerSet::all(2).contains(LayerId(2)));
    assert_eq!(LayerSet::all(64).0, u64::MAX);
}

#[test]
fn edit_invariants_reject_locked_moves() {
    let mut b = tiny_board();
    b.footprints[0].mobility = Mobility::Locked;
    let fp = &b.footprints[0];
    let edit = BoardEdit {
        moves: vec![FootprintMove {
            footprint: FootprintId(0),
            from: fp.placement,
            to: Placement { pos: fp.placement.pos + Point::new(1, 0), rot: fp.placement.rot },
        }],
        ..BoardEdit::default()
    };
    assert!(edit.check_invariants(&b).is_err());
    b.footprints[0].mobility = Mobility::Movable { max_displacement: 10, allow_rotation: false };
    assert!(edit.check_invariants(&b).is_ok());
    b.footprints[0].mobility = Mobility::Movable { max_displacement: 0, allow_rotation: false };
    assert!(edit.check_invariants(&b).is_err());
}

#[test]
fn outline_admits_with_edge_clearance() {
    let b = tiny_board();
    let h = ferroute_geom::Hull::disk(Point::new(300_000, 5_000_000), 100_000);
    assert!(b.outline.admits(&h, 200_000));
    assert!(!b.outline.admits(&h, 200_001));
}

#[test]
fn arcs_are_applied_covered_and_measured() {
    let mut b = tiny_board();
    let arc = ArcTrack {
        start: Point::new(6_000_000, 5_000_000),
        mid: Point::new(6_707_107, 5_292_893),
        end: Point::new(7_000_000, 6_000_000),
        width: 250_000,
        layer: LayerId(0),
        net: NetId(1),
        locked: false,
        origin: Origin::Routed,
    };
    let edit = BoardEdit { new_arcs: vec![arc.clone()], ..BoardEdit::default() };
    edit.check_invariants(&b).expect("routed arcs are additive");
    b.apply(&edit);
    assert_eq!(b.arcs, vec![arc.clone()]);
    // Quarter circle of radius 1 mm.
    assert!((arc.length() - 1e6 * std::f64::consts::FRAC_PI_2).abs() < 10.0);
    let hulls = arc.hulls();
    assert!(hulls.len() >= 2);
    for p in [arc.start, arc.mid, arc.end] {
        assert!(hulls.iter().any(|h| h.clearance_violated(&ferroute_geom::Hull::disk(p, 0), 1)));
    }
    let bad = BoardEdit {
        new_arcs: vec![ArcTrack { origin: Origin::Existing, ..arc }],
        ..BoardEdit::default()
    };
    assert!(bad.check_invariants(&b).is_err());
}

/// A QFN-24-like footprint: 6 pins per side at 0.5 mm pitch around a 2.2 mm centre pad.
/// `sides` limits the pin rows to the first `sides` of left, right, top, bottom.
fn qfn(sides: usize) -> (Board, Vec<PadId>) {
    use crate::builder::{BoardBuilder, PadSpec};
    let mut b = BoardBuilder::new(20_000_000, 20_000_000, 2);
    let gnd = b.net("GND");
    let sig = b.net("S");
    let rect = |w, h| PadShape::Rect { w, h };
    let mut pads = vec![PadSpec {
        number: "25".into(),
        local_pos: Point::ORIGIN,
        shape: rect(2_200_000, 2_200_000),
        drill: None,
        net: gnd,
    }];
    for k in 0..6 {
        let t = -1_250_000 + 500_000 * k;
        let rows = [
            (Point::new(-1_900_000, t), rect(800_000, 250_000)),
            (Point::new(1_900_000, t), rect(800_000, 250_000)),
            (Point::new(t, -1_900_000), rect(250_000, 800_000)),
            (Point::new(t, 1_900_000), rect(250_000, 800_000)),
        ];
        for (at, shape) in rows.into_iter().take(sides) {
            let number = (pads.len()).to_string();
            pads.push(PadSpec { number, local_pos: at, shape, drill: None, net: sig });
        }
    }
    b.footprint("U1", Point::new(10_000_000, 10_000_000), 0.0, Side::Front, &pads);
    let board = b.build();
    let ids = board.pad_ids().collect();
    (board, ids)
}

#[test]
fn exposed_pads_are_large_centre_pads_enclosed_by_pin_rows() {
    let (board, ids) = qfn(4);
    assert!(board.is_exposed_pad(ids[0]));
    assert!(ids[1..].iter().all(|&p| !board.is_exposed_pad(p)));
    // Pins on two sides only (DFN-style): the pad can be left along the free axis.
    let (board, ids) = qfn(2);
    assert!(!board.is_exposed_pad(ids[0]));
}

#[test]
fn bga_balls_are_never_exposed_pads() {
    use crate::builder::{BoardBuilder, PadSpec};
    let mut b = BoardBuilder::new(20_000_000, 20_000_000, 2);
    let n = b.net("N");
    let pads: Vec<PadSpec> = (0..9)
        .map(|k| PadSpec {
            number: k.to_string(),
            local_pos: Point::new((k % 3 - 1) * 1_000_000, (k / 3 - 1) * 1_000_000),
            shape: PadShape::Circle { diameter: 500_000 },
            drill: None,
            net: n,
        })
        .collect();
    b.footprint("U1", Point::new(10_000_000, 10_000_000), 0.0, Side::Front, &pads);
    let board = b.build();
    assert!(board.pad_ids().all(|p| !board.is_exposed_pad(p)));
}

#[test]
fn test_pads_are_single_net_pads_named_tp_or_from_a_test_point_library() {
    use crate::builder::{BoardBuilder, PadSpec, mm, pt10};
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let n = b.net("N");
    let tp = |number: &str, net| PadSpec {
        number: number.into(),
        local_pos: Point::ORIGIN,
        shape: PadShape::Circle { diameter: mm(1) },
        drill: None,
        net,
    };
    let a = b.footprint("TP1", pt10(50, 50), 0.0, Side::Back, &[tp("1", n)]);
    let c = b.footprint("X9", pt10(100, 50), 0.0, Side::Front, &[tp("1", n)]);
    let d = b.footprint("FID1", pt10(150, 50), 0.0, Side::Front, &[tp("1", NetId::NONE)]);
    let e = b.footprint("TP2", pt10(200, 50), 0.0, Side::Front, &[tp("1", n), tp("2", n)]);
    let r = b.smd2("R1", pt10(100, 150), 0.0, n, n);
    let mut board = b.build();
    board.footprints[c.idx()].lib_id = "TestPoint:TestPoint_Pad_D1.0mm".into();
    let first = |f: FootprintId| board.footprint(f).pads[0];
    assert!(board.is_test_pad(first(a)), "TP reference");
    assert!(board.is_test_pad(first(c)), "test-point library");
    assert!(!board.is_test_pad(first(d)), "no net (fiducial)");
    assert!(!board.is_test_pad(first(e)), "two pads");
    assert!(!board.is_test_pad(first(r)), "resistor");
}

/// 1.5 mm between the class ISO and all others raises ISO, but its own nets stay close.
#[test]
fn a_rule_between_two_groups_leaves_each_group_its_own_clearance() {
    use crate::custom::{
        CmpOp, Cond, ConstraintKind, CustomRule, Field, Limits, RuleSide, Severity,
    };
    let mut b = crate::builder::BoardBuilder::new(20_000_000, 20_000_000, 2);
    let iso = [b.net("I1"), b.net("I2")];
    let sig = [b.net("S1"), b.net("S2"), b.net("S3")];
    let mut board = b.build();
    let class = NetClass { name: "ISO".into(), clearance: 300_000, ..NetClass::default() };
    board.rules.classes.push(class);
    for n in iso {
        board.nets[n.idx()].class = 1;
    }
    let is = |side| Cond::Cmp { side, field: Field::NetClass, op: CmpOp::Eq, value: "ISO".into() };
    board.rules.custom = vec![CustomRule {
        name: "isolation".into(),
        condition: Cond::And(vec![is(RuleSide::A), Cond::Not(Box::new(is(RuleSide::B)))]),
        layer: None,
        constraints: vec![(
            ConstraintKind::Clearance,
            Limits { min: Some(1_500_000), ..Limits::default() },
        )],
        severity: Severity::Error,
    }];
    let usual = board.rules.classes[0].clearance;
    for _ in 0..2 {
        crate::constraints::resolve(&mut board);
        assert_eq!(board.clearance_between(iso[0], iso[1]), 300_000);
        assert_eq!(board.clearance_between(sig[0], sig[1]), usual);
        assert_eq!(board.clearance_between(sig[0], iso[1]), 1_500_000);
        assert_eq!(board.clearance_between(iso[0], sig[2]), 1_500_000);
    }
}
