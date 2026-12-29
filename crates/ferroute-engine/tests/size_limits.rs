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

/// Traces 0.18 mm wide outside and 0.102 mm inside, both exact (impedance): each layer gets
/// its own width, and KiCad's rule for one layer does not decide the width on the others.
#[test]
fn a_rule_for_one_layer_sets_the_width_there() {
    use ferroute_board::custom::LayerFilter;
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (n, wall) = (b.net("N"), b.net("WALL"));
    b.smd2("R1", pt10(60, 100), 0.0, n, NetId::NONE);
    b.smd2("R2", pt10(240, 100), 0.0, n, NetId::NONE);
    for l in [0, 3] {
        b.track(pt10(150, 8), pt10(150, 192), 250_000, l, wall, Origin::Existing);
    }
    let mut board = b.build();
    board.rules.min_track_width = 100_000;
    let exactly = |layer, w| CustomRule {
        name: format!("{w}"),
        condition: Cond::True,
        layer: Some(layer),
        constraints: vec![(
            ConstraintKind::TrackWidth,
            Limits { min: Some(w), max: Some(w), ..Limits::default() },
        )],
        severity: Severity::Error,
    };
    board.rules.custom =
        vec![exactly(LayerFilter::Outer, 180_000), exactly(LayerFilter::Inner, 102_000)];
    for core in [ferroute_router::Core::Lattice, ferroute_router::Core::Topo] {
        let mut cfg = PipelineConfig::default();
        cfg.router.core = core;
        let r = run(&board, &cfg).expect("run");
        assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
        assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.rule_notes);
        assert_eq!(r.route.drc_gate_rips, 0);
        let issues = ferroute_drc::rules::check_constraints(&r.board_after);
        assert!(issues.is_empty(), "{issues:?}");
        assert!(!r.rule_notes.iter().any(|n| n.contains("unmet")), "{:?}", r.rule_notes);
        let inner = |t: &&ferroute_board::Track| (1..3).contains(&t.layer.0);
        let tracks = &r.edit.new_tracks;
        assert!(tracks.iter().any(|t| inner(&t)) && tracks.iter().any(|t| !inner(&t)));
        assert!(tracks.iter().all(|t| t.width == if inner(&t) { 102_000 } else { 180_000 }));
    }
}
