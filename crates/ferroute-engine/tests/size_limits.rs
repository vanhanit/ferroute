// SPDX-License-Identifier: AGPL-3.0-only
//! Net class sizes that the board minimums or a custom rule do not allow. The router used
//! them all the same, and its DRC gate then removed every net with a via, pass after pass.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::custom::{Cond, ConstraintKind, CustomRule, Limits, Severity};
use ferroute_board::{Board, NetId, Origin};
use ferroute_engine::{PipelineConfig, run};

/// Two parts with a wall of copper between them on the front: the connection needs two vias.
fn board() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (n, wall) = (b.net("N"), b.net("WALL"));
    b.smd2("R1", pt10(60, 100), 0.0, n, NetId::NONE);
    b.smd2("R2", pt10(240, 100), 0.0, n, NetId::NONE);
    b.track(pt10(150, 8), pt10(150, 192), 250_000, 0, wall, Origin::Existing);
    b.build()
}

fn via_size(board: &Board) -> i64 {
    let r = run(board, &PipelineConfig::default()).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.rule_notes);
    assert_eq!(r.route.drc_gate_rips, 0);
    assert_eq!(r.edit.new_vias.len(), 2);
    r.edit.new_vias[0].diameter
}

#[test]
fn vias_smaller_than_the_board_minimum_are_raised() {
    let mut board = board();
    board.rules.classes[0].via_diameter = 450_000;
    board.rules.min_via_diameter = 500_000;
    assert_eq!(via_size(&board), 500_000);
}

#[test]
fn vias_get_the_ring_the_board_asks_for() {
    let mut board = board();
    board.rules.classes[0].via_diameter = 500_000;
    board.rules.classes[0].via_drill = 300_000;
    board.rules.min_annular = 150_000;
    assert_eq!(via_size(&board), 600_000);
}

#[test]
fn a_custom_maximum_overrides_the_class_size() {
    let mut board = board();
    board.rules.custom = vec![CustomRule {
        name: "cap".into(),
        condition: Cond::True,
        layer: None,
        constraints: vec![(
            ConstraintKind::ViaDiameter,
            Limits { max: Some(550_000), ..Limits::default() },
        )],
        severity: Severity::Error,
    }];
    assert_eq!(via_size(&board), 550_000);
}
