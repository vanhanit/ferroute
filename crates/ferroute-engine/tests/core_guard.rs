// SPDX-License-Identifier: AGPL-3.0-only
//! `--core topo` never ends worse than `--core lattice` on the same board and seed: the
//! pipeline keeps the topological result only where it is no worse on any count the flip
//! rule checks (`docs/TOPO.md`) and better on one, or (a maintainers' decision) where it
//! trades counts at a lower weighted quality cost with no more open connections.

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

/// Clean, no more open connections or rule issues, and either no worse on any count or at
/// a strictly lower weighted quality cost (a trade).
fn assert_no_worse(topo: &PipelineResult, lat: &PipelineResult) {
    assert!(topo.metrics.drc_clean);
    let (t, l) = (&topo.metrics, &lat.metrics);
    assert!(t.connections_missing <= l.connections_missing);
    assert!(t.constraint_issues <= l.constraint_issues);
    let every = t.wirelength_mm <= l.wirelength_mm
        && t.vias <= l.vias
        && counts(topo).iter().zip(counts(lat)).all(|(a, b)| *a <= b);
    let (tc, lc) = (topo.route.quality_cost_um(), lat.route.quality_cost_um());
    assert!(
        every || tc < lc,
        "{} mm, {} vias, {:?}, cost {tc} vs {} mm, {} vias, {:?}, cost {lc}",
        t.wirelength_mm,
        t.vias,
        counts(topo),
        l.wirelength_mm,
        l.vias,
        counts(lat)
    );
}

/// On `ci-s2-small` with nudging (as `ferroute bench` runs it) the topological pipeline
/// alone loses the guard at seeds 3, 5 and 7. Its candidate re-routed toward the
/// lattice's counts spends vias it has to spare on a shorter path, ends no longer than the
/// lattice's and no worse on any count, and the guard keeps it.
#[test]
fn a_losing_topological_result_is_steered_toward_the_lattice() {
    for seed in [3, 5, 7] {
        let (topo, lat) = nudged_ci_s2_small(seed);
        assert_no_worse(&topo, &lat);
        assert_ne!(topo.edit, lat.edit, "seed {seed}: the guard returned the lattice's copper");
    }
}

/// At seed 4 the topological pipeline's re-routes toward the lattice's counts alone do
/// not win. Re-routed again with the lattice's copper as a donor for the neighbourhoods its
/// re-routes cannot improve, it ends shorter with fewer slivers, near-pad bends, s-jogs
/// and self-overlaps than the lattice's, and the guard keeps it.
#[test]
fn a_losing_topological_result_may_take_the_lattice_s_copper_for_a_neighbourhood() {
    let (topo, lat) = nudged_ci_s2_small(4);
    assert_no_worse(&topo, &lat);
    assert_ne!(topo.edit, lat.edit, "the guard returned the lattice's copper");
}

/// Both pipelines on `ci-s2-small` with nudging at `seed`, as `ferroute bench` runs it:
/// (topological, lattice).
fn nudged_ci_s2_small(seed: u64) -> (PipelineResult, PipelineResult) {
    nudged("ci-s2-small", seed)
}

/// On `ci-s2-medium` with nudging at seed 4 every topological candidate loses, also by
/// weighted cost. Routed on the lattice pipeline's own placement, topo's copper can take
/// part of the lattice's, and the mix wins.
#[test]
fn a_losing_topological_result_may_route_the_lattice_s_placement() {
    let (topo, lat) = nudged("ci-s2-medium", 4);
    assert_no_worse(&topo, &lat);
    assert_ne!(topo.edit, lat.edit, "the guard returned the lattice's copper");
}

/// Both pipelines on the ci board `name` with nudging at `seed`, as `ferroute bench` runs
/// it: (topological, lattice).
fn nudged(name: &str, seed: u64) -> (PipelineResult, PipelineResult) {
    let board = ci_board(name);
    let cfg = |core: Core| PipelineConfig {
        seed,
        nudge: Some((MovePolicy::default(), PlaceConfig { seed, ..PlaceConfig::default() })),
        router: RouterConfig { core, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let lat = run(&board, &cfg(Core::Lattice)).expect("lattice");
    (run(&board, &cfg(Core::Topo)).expect("topo"), lat)
}
