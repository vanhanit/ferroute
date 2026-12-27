// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use crate::builder::{BoardBuilder, mm, pt10};
use crate::custom::{CmpOp, Field};

fn at(what: SpatialFn, pattern: &str) -> Cond {
    Cond::Spatial { side: RuleSide::A, what, pattern: pattern.into() }
}

fn not(c: Cond) -> Cond {
    Cond::Not(Box::new(c))
}

fn net_is(v: &str) -> Cond {
    Cond::Cmp { side: RuleSide::A, field: Field::NetName, op: CmpOp::Eq, value: v.into() }
}

/// R1 at (10, 10) mm with nets X and Y, and the area `win` (9..11, 9.8..10.2) mm on F.Cu.
fn board() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (x, y) = (b.net("X"), b.net("Y"));
    b.smd2("R1", pt10(100, 100), 0.0, x, y);
    let mut board = b.build();
    board.areas.push(NamedArea {
        name: "win".into(),
        layers: LayerSet::single(LayerId(0)),
        area: Polygon::from_rect(ferroute_geom::Rect::new(pt10(90, 95), pt10(110, 105))),
    });
    board
}

fn no(items: DisallowItems, condition: Cond) -> DisallowRule {
    DisallowRule { name: "r".into(), condition, layer: None, severity: Severity::Error, items }
}

const VIAS: DisallowItems =
    DisallowItems { tracks: false, vias: true, pads: false, footprints: false };
const TRACKS: DisallowItems =
    DisallowItems { tracks: true, vias: false, pads: false, footprints: false };

fn compiled(rule: DisallowRule) -> (Board, Vec<String>) {
    let mut b = board();
    b.rules.disallow.push(rule);
    let notes = compile_disallow(&mut b);
    (b, notes)
}

fn dot(x: i64, y: i64) -> Hull {
    Hull::disk(pt10(x, y), 100_000)
}

#[test]
fn a_courtyard_bars_vias_on_every_layer_and_pins_its_part() {
    let (b, notes) = compiled(no(VIAS, at(SpatialFn::Courtyard, "R*")));
    assert!(notes.is_empty(), "{notes:?}");
    let (x, all) = (NetId(1), b.all_layers());
    assert!(b.bars_via(x, all, &dot(100, 100)));
    assert!(b.bars_via(x, LayerSet::single(LayerId(1)), &dot(100, 100)));
    assert!(!b.bars_via(x, all, &dot(200, 100)));
    assert!(!b.bars_track(x, LayerId(0), &dot(100, 100)), "only vias are barred");
    assert_eq!(b.anchored_footprints().collect::<Vec<_>>(), [FootprintId(0)]);
}

#[test]
fn touching_a_courtyard_is_enough() {
    let (b, _) = compiled(no(VIAS, at(SpatialFn::Courtyard, "R1")));
    let right = b.footprints[0].courtyard().bbox().unwrap().max.x;
    let touching = Hull::disk(Point::new(right + 100_000, mm(10)), 100_000);
    let clear = Hull::disk(Point::new(right + 100_100, mm(10)), 100_000);
    assert!(b.bars_via(NetId(1), b.all_layers(), &touching));
    assert!(!b.bars_via(NetId(1), b.all_layers(), &clear));
}

#[test]
fn an_exempt_area_opens_its_own_layers_only() {
    let cond =
        Cond::And(vec![at(SpatialFn::Courtyard, "R1"), not(at(SpatialFn::EnclosedByArea, "win"))]);
    let (b, _) = compiled(no(TRACKS, cond));
    assert!(!b.bars_track(NetId(1), LayerId(0), &dot(100, 100)));
    assert!(b.bars_track(NetId(1), LayerId(1), &dot(100, 100)));
    assert!(b.bars_track(NetId(1), LayerId(0), &dot(100, 106)), "leaves the window");
}

#[test]
fn outside_an_area_everything_is_barred_for_the_named_net() {
    let cond = Cond::And(vec![net_is("X"), not(at(SpatialFn::Area, "win"))]);
    let (b, _) = compiled(no(TRACKS, cond));
    assert!(b.bars_track(NetId(1), LayerId(0), &dot(200, 100)));
    assert!(!b.bars_track(NetId(1), LayerId(0), &dot(100, 100)));
    assert!(!b.bars_track(NetId(2), LayerId(0), &dot(200, 100)));
}

#[test]
fn a_term_nobody_can_evaluate_never_bars_the_whole_board() {
    let odd = Cond::Unsupported("A.foo()".into());
    let (b, notes) = compiled(no(VIAS, odd.clone()));
    assert!(b.rule_keepouts.is_empty());
    assert!(notes[0].contains("A.foo()") && notes[0].contains("not enforced"), "{notes:?}");
    let (b, notes) = compiled(no(VIAS, Cond::And(vec![odd, at(SpatialFn::Courtyard, "R1")])));
    assert!(notes.is_empty() && b.bars_via(NetId(1), b.all_layers(), &dot(100, 100)));
}

#[test]
fn conditions_know_where_an_item_is_once_they_see_its_shape() {
    let b = board();
    let me = ItemCtx::new(NetId(1), ItemType::Track).on(LayerId(0));
    let (inside, outside) = (dot(100, 100), dot(200, 100));
    for (what, name) in [(SpatialFn::Courtyard, "R1"), (SpatialFn::Area, "win")] {
        let c = at(what, name);
        assert_eq!(c.eval(&b, &me, None), Tri::Maybe);
        assert_eq!(c.eval(&b, &me.shaped(&inside), None), Tri::True);
        assert_eq!(c.eval(&b, &me.shaped(&outside), None), Tri::False);
    }
    assert_eq!(at(SpatialFn::Courtyard, "U9").eval(&b, &me, None), Tri::False, "no such part");
    let on_back = me.on(LayerId(1)).shaped(&inside);
    assert_eq!(at(SpatialFn::Area, "win").eval(&b, &on_back, None), Tri::False);
}

#[test]
fn nets_a_rule_treats_differently_get_their_own_class() {
    let (mut b, _) =
        compiled(no(VIAS, Cond::And(vec![net_is("Y"), at(SpatialFn::Courtyard, "R1")])));
    assert_eq!(b.nets[1].class, b.nets[2].class);
    crate::constraints::resolve(&mut b);
    assert_ne!(b.nets[1].class, b.nets[2].class);
    let file = |n| b.rules.file_class_of(&b, n).name.clone();
    assert_eq!(file(NetId(1)), file(NetId(2)));
}

#[test]
fn a_wide_clearance_at_one_part_does_not_widen_the_whole_board() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 2);
    let (hv, x, y) = (b.net("HV"), b.net("X"), b.net("Y"));
    b.smd2("T1", pt10(100, 100), 0.0, hv, hv);
    b.smd2("R1", pt10(300, 100), 0.0, x, y);
    let mut b = b.build();
    let class = b.rules.classes[0].clearance;
    b.rules.custom.push(CustomRule {
        name: "hv".into(),
        condition: at(SpatialFn::Courtyard, "T1"),
        layer: None,
        constraints: vec![(
            ConstraintKind::Clearance,
            crate::custom::Limits { min: Some(mm(2)), ..Default::default() },
        )],
        severity: Severity::Error,
    });
    crate::constraints::resolve(&mut b);
    let clearance = |n| b.rules.class_of(&b, n).clearance;
    assert_eq!((clearance(hv), clearance(x), clearance(y)), (mm(2), class, class));
    // X has no business there, so its copper stays out and the rule never meets it.
    assert!(b.bars_track(x, LayerId(1), &dot(100, 100)));
    assert!(!b.bars_track(hv, LayerId(1), &dot(100, 100)));
    // Resolving again changes nothing.
    let (keep, classes) = (b.rule_keepouts.clone(), b.rules.classes.clone());
    crate::constraints::resolve(&mut b);
    assert_eq!((keep, classes), (b.rule_keepouts, b.rules.classes));
}

#[test]
fn only_a_track_that_leads_into_the_place_owes_its_clearance_outside() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 2);
    let hv = b.net("HV");
    b.smd2("T1", pt10(100, 100), 0.0, hv, hv);
    let mut b = b.build();
    b.rules.custom.push(CustomRule {
        name: "hv".into(),
        condition: at(SpatialFn::Courtyard, "T1"),
        layer: None,
        constraints: vec![(
            ConstraintKind::Clearance,
            crate::custom::Limits { min: Some(mm(2)), ..Default::default() },
        )],
        severity: Severity::Error,
    });
    crate::constraints::resolve(&mut b);
    let dues = TrackDues::of(&b, hv);
    let piece = |a, c| dues.along(&Hull::capsule(a, c, 100_000));
    assert_eq!(piece(pt10(300, 100), pt10(301, 100)), mm(2), "runs into T1 further on");
    assert_eq!(piece(pt10(300, 150), pt10(301, 150)), 0, "passes it");
    assert_eq!(piece(pt10(150, 150), pt10(149, 149)), mm(2), "a diagonal into it");
    assert_eq!(piece(pt10(150, 150), pt10(149, 151)), 0);
}

#[test]
fn an_item_known_only_by_its_box_is_outside_when_the_box_is() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 2);
    let n = b.net("N");
    b.smd2("T1", pt10(100, 100), 0.0, n, n);
    let b = b.build();
    let inside = |x| {
        let within = Some(Rect::new(pt10(x, 100), pt10(x + 10, 110)));
        SpatialFn::Courtyard.eval(&b, "T1", &ItemCtx { within, ..ItemCtx::UNKNOWN })
    };
    assert_eq!((inside(300), inside(100)), (Tri::False, Tri::Maybe));
}

/// Measured with KiCad 10's own DRC: 5.000 µm deep is outside, 5.001 µm is inside.
#[test]
fn an_item_is_in_a_courtyard_once_it_is_five_micrometres_deep() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 2);
    let n = b.net("N");
    b.smd2("T1", pt10(100, 100), 0.0, n, n);
    let mut b = b.build();
    for angle in [0.0, 90.0, 45.0] {
        b.footprints[0].placement.rot = ferroute_geom::Angle::from_degrees(angle);
        // The middle of the first side and the way out of the courtyard there.
        let c = Polygon::new(convex_hull(&b.footprints[0].courtyard().pts));
        let (p, q) = (c.pts[0], c.pts[1]);
        let mid = Point::new(i64::midpoint(p.x, q.x), i64::midpoint(p.y, q.y));
        let (x, y) = ((q.y - p.y) as f64, (p.x - q.x) as f64);
        let len = x.hypot(y);
        let deep = |d: f64| {
            let r = 225_000.0 - d;
            let at = Point::new(
                mid.x + (x / len * r).round() as i64,
                mid.y + (y / len * r).round() as i64,
            );
            let via = Hull::disk(at, 225_000);
            SpatialFn::Courtyard.eval(&b, "T1", &ItemCtx { hull: Some(&via), ..ItemCtx::UNKNOWN })
        };
        assert_eq!([deep(-10.0), deep(4_900.0)], [Tri::False; 2], "{angle}°");
        assert_eq!([deep(5_100.0), deep(300_000.0)], [Tri::True; 2], "{angle}°");
    }
}
