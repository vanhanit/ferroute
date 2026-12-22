// SPDX-License-Identifier: AGPL-3.0-only
//! Fast wires move apart at the end of the pipeline without costing anything else.

use ferroute_drc::electrical::crosstalk::coupled_um;
use ferroute_engine::{PipelineConfig, run, synth};
use ferroute_router::{Core, RouterConfig};

#[test]
fn spreading_lowers_the_coupling_and_costs_nothing() {
    let boards = synth::suite_boards("ci").into_iter();
    let mut board =
        boards.map(|b| (b.name, b.board)).find(|b| b.0 == "ci-s2-small").expect("board").1;
    for n in &mut board.nets {
        n.constraints.frequency_hz = Some(100_000_000);
    }
    let result = |spread: bool| {
        let router = RouterConfig { core: Core::Lattice, ..RouterConfig::default() };
        run(&board, &PipelineConfig { spread, router, ..PipelineConfig::default() }).expect("run")
    };
    let (off, on) = rayon::join(|| result(false), || result(true));
    assert!(coupled_um(&on.board_after) < coupled_um(&off.board_after));
    assert!(on.metrics.drc_clean);
    assert_eq!(on.metrics.connections_missing, off.metrics.connections_missing);
    assert_eq!(on.metrics.vias, off.metrics.vias);
    assert!(on.metrics.wirelength_mm <= off.metrics.wirelength_mm + 0.001);
    let copper = on.edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() / 1e6;
    assert!((on.metrics.wirelength_mm - copper).abs() < 0.001, "the report follows the copper");
    let defects = |b| ferroute_drc::quality::summary(b);
    let (a, b) = (defects(&on.board_after), defects(&off.board_after));
    assert!(a.s_jogs <= b.s_jogs && a.near_pad_bends <= b.near_pad_bends);
    assert!(a.right_angles <= b.right_angles && a.via_jogs <= b.via_jogs && a.slivers <= b.slivers);
    assert!(on.rule_notes.iter().any(|n| n.contains("moved apart")), "{:?}", on.rule_notes);
}
