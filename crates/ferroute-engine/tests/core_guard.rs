// SPDX-License-Identifier: AGPL-3.0-only
//! `--core topo` never ends worse than `--core lattice` on the same board and seed: the
//! pipeline keeps the topological result only where it completes more, or completes as
//! much and is no worse on any count an engineer would check.

use ferroute_engine::{PipelineConfig, PipelineResult, run, synth};
use ferroute_router::{Core, RouterConfig};

fn counts(r: &PipelineResult) -> [usize; 6] {
    let s = &r.route;
    [s.slivers, s.right_angle_bends, s.via_jogs, s.near_pad_bends, s.s_jogs, s.self_overlaps]
}

/// On `ci-s2-small` in fixed placement the topological pipeline alone ends 5 % longer than
/// the lattice (one via instead of seven).
#[test]
fn topo_pipeline_is_never_worse_than_the_lattice_pipeline() {
    let board = synth::suite_boards("ci")
        .into_iter()
        .find(|b| b.name == "ci-s2-small")
        .expect("ci-s2-small")
        .board;
    let cfg = |core: Core| PipelineConfig {
        router: RouterConfig { core, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let lat = run(&board, &cfg(Core::Lattice)).expect("lattice");
    let topo = run(&board, &cfg(Core::Topo)).expect("topo");
    assert!(topo.metrics.drc_clean);
    let (t, l) = (&topo.metrics, &lat.metrics);
    assert!(t.connections_missing <= l.connections_missing);
    if t.connections_missing == l.connections_missing {
        assert!(t.wirelength_mm <= l.wirelength_mm, "{} > {}", t.wirelength_mm, l.wirelength_mm);
        assert!(t.vias <= l.vias, "{} > {}", t.vias, l.vias);
        for (a, b) in counts(&topo).iter().zip(counts(&lat)) {
            assert!(*a <= b, "{:?} vs {:?}", counts(&topo), counts(&lat));
        }
    }
}
