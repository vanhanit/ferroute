// SPDX-License-Identifier: AGPL-3.0-only
//! `--core topo` never ends worse than `--core lattice` on the same board and seed: the
//! pipeline keeps the topological result only where it is no worse on any count the flip
//! rule checks (`docs/TOPO.md`) and better on one.

use ferroute_engine::{PipelineConfig, PipelineResult, run, synth};
use ferroute_place::{MovePolicy, PlaceConfig};
use ferroute_router::{Core, RouterConfig};

fn counts(r: &PipelineResult) -> [usize; 6] {
    let s = &r.route;
    [s.slivers, s.right_angle_bends, s.via_jogs, s.near_pad_bends, s.s_jogs, s.self_overlaps]
}

/// On `ci-s2-small` in fixed placement the topological pipeline alone ends 5 % longer than
/// the lattice (one via instead of seven).
#[test]
fn topo_pipeline_is_never_worse_than_the_lattice_pipeline() {
    let board = ci_board("ci-s2-small");
    let cfg = |core: Core| PipelineConfig {
        router: RouterConfig { core, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let lat = run(&board, &cfg(Core::Lattice)).expect("lattice");
    let topo = run(&board, &cfg(Core::Topo)).expect("topo");
    assert_no_worse(&topo, &lat);
}

fn ci_board(name: &str) -> ferroute_board::Board {
    synth::suite_boards("ci").into_iter().find(|b| b.name == name).expect("ci board").board
}

fn assert_no_worse(topo: &PipelineResult, lat: &PipelineResult) {
    assert!(topo.metrics.drc_clean);
    let (t, l) = (&topo.metrics, &lat.metrics);
    assert!(t.connections_missing <= l.connections_missing);
    assert!(t.wirelength_mm <= l.wirelength_mm, "{} > {}", t.wirelength_mm, l.wirelength_mm);
    assert!(t.vias <= l.vias, "{} > {}", t.vias, l.vias);
    for (a, b) in counts(topo).iter().zip(counts(lat)) {
        assert!(*a <= b, "{:?} vs {:?}", counts(topo), counts(lat));
    }
}

/// On `ci-s2-small` with nudging (seed 2, as `ferroute bench --seed 2` runs it) the
/// topological pipeline ends 4.5 mm longer than the lattice's with four fewer vias. Its
/// candidate re-routed toward the lattice's counts spends vias it has to spare on a shorter
/// path, ends shorter than the lattice's and no worse on any count, and the guard keeps it.
#[test]
fn a_losing_topological_result_is_steered_toward_the_lattice() {
    let board = ci_board("ci-s2-small");
    let cfg = |core: Core| PipelineConfig {
        seed: 2,
        nudge: Some((MovePolicy::default(), PlaceConfig { seed: 2, ..PlaceConfig::default() })),
        router: RouterConfig { core, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let lat = run(&board, &cfg(Core::Lattice)).expect("lattice");
    let topo = run(&board, &cfg(Core::Topo)).expect("topo");
    assert_no_worse(&topo, &lat);
    assert!(
        topo.metrics.wirelength_mm < lat.metrics.wirelength_mm,
        "{} vs {}",
        topo.metrics.wirelength_mm,
        lat.metrics.wirelength_mm
    );
}
