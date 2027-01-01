// SPDX-License-Identifier: AGPL-3.0-only
//! A clearance rule between two groups of nets (isolation: 1.5 mm between USB and all else)
//! holds between the groups only: the USB nets keep the usual distance from each other, and
//! so do all others.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm, pt10};
use ferroute_board::custom::{
    CmpOp, Cond, ConstraintKind, CustomRule, Field, Limits, RuleSide, Severity,
};
use ferroute_board::{Board, NetClass, PadShape, Side};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::Point;
use ferroute_router::Core;

const APART: i64 = 1_500_000;

fn in_usb(side: RuleSide) -> Cond {
    Cond::Cmp { side, field: Field::NetClass, op: CmpOp::Eq, value: "USB".into() }
}

/// Four rows of ten pins 0.8 mm apart: the upper two belong to USB, the lower two do not.
fn board() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(24), 2);
    let mut nets = [Vec::new(), Vec::new()];
    for (k, name) in ["USB", "SIG"].iter().enumerate() {
        nets[k] = (0..10).map(|i| b.net(&format!("{name}{i}"))).collect::<Vec<_>>();
    }
    let rows = [("J1", 50, 40, 0), ("U1", 200, 40, 0), ("U2", 50, 160, 1), ("U3", 200, 160, 1)];
    for (name, x, y, group) in rows {
        let pads: Vec<_> = (0..10)
            .map(|i| PadSpec {
                number: format!("{}", i + 1),
                local_pos: Point::new(0, i * 700_000),
                shape: PadShape::Rect { w: 1_200_000, h: 400_000 },
                drill: None,
                net: nets[group][usize::try_from(i).unwrap_or(0)],
            })
            .collect();
        b.footprint(name, pt10(x, y), 0.0, Side::Front, &pads);
    }
    let mut board = b.build();
    board.rules.classes.push(NetClass { name: "USB".into(), ..NetClass::default() });
    for n in &nets[0] {
        board.nets[n.idx()].class = 1;
    }
    board.rules.custom = vec![CustomRule {
        name: "USB isolation".into(),
        condition: Cond::And(vec![in_usb(RuleSide::A), Cond::Not(Box::new(in_usb(RuleSide::B)))]),
        layer: None,
        constraints: vec![(
            ConstraintKind::Clearance,
            Limits { min: Some(APART), ..Limits::default() },
        )],
        severity: Severity::Error,
    }];
    board
}

fn complete(core: Core) {
    let board = board();
    let mut cfg = PipelineConfig::default();
    cfg.router.core = core;
    let r = run(&board, &cfg).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.rule_notes);
}

#[test]
fn nets_of_the_group_keep_the_usual_distance_lattice() {
    complete(Core::Lattice);
}

#[test]
fn nets_of_the_group_keep_the_usual_distance_topo() {
    complete(Core::Topo);
}

#[test]
fn a_rule_whose_nets_stay_open_is_named() {
    let mut board = board();
    ferroute_board::constraints::resolve(&mut board);
    let usb: Vec<_> = board.net_ids().filter(|n| (1..=10).contains(&n.0)).collect();
    let said = ferroute_engine::why::wide_rules(&board, &usb[..6]);
    assert_eq!(said.len(), 1);
    assert!(said[0].contains("\"USB isolation\" (1.5 mm)"), "{said:?}");
    assert!(said[0].contains("6 of the 10 nets"), "{said:?}");
    assert!(ferroute_engine::why::wide_rules(&board, &usb[..2]).is_empty(), "too few");
}

/// A class much wider than the board asks for, whose nets stay open, is named, with the
/// narrower classes that no net belongs to: they often were meant for these nets.
#[test]
fn a_wide_class_whose_nets_stay_open_is_named() {
    let mut board = board();
    board.rules.custom.clear();
    board.rules.min_track_width = 100_000;
    board.rules.classes[0].track_width = 250_000;
    let narrow = ferroute_board::NetClass {
        name: "Signals".to_owned(),
        track_width: 150_000,
        ..board.rules.classes[0].clone()
    };
    board.rules.classes.push(narrow);
    let open: Vec<_> = board.net_ids().filter(|n| (1..=6).contains(&n.0)).collect();
    let said = ferroute_engine::why::wide_classes(&board, &open);
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].contains("\"USB\" (0.25 mm)"), "{said:?}");
    assert!(said[0].contains("6 open nets") && said[0].contains("0.1 mm"), "{said:?}");
    assert!(said[0].contains("\"Signals\" (0.15 mm)"), "{said:?}");
    assert!(ferroute_engine::why::wide_classes(&board, &open[..2]).is_empty(), "too few");
    board.rules.min_track_width = 230_000;
    assert!(ferroute_engine::why::wide_classes(&board, &open).is_empty(), "hardly narrower");
}
