// SPDX-License-Identifier: AGPL-3.0-only
//! The engine ranks a nudge candidate by what the window re-routes leave of its open
//! connections, not by the router call alone: the winner gets those re-routes anyway.

use ferroute_engine::{PipelineConfig, run, synth};
use ferroute_place::{MovePolicy, PlaceConfig};
use ferroute_router::topo::TopoConfig;
use ferroute_router::{Core, RouterConfig};

/// On `ci-s2-medium` (seed 1) the topological pipeline's nudged candidates leave one
/// connection open, which a window re-route closes; the un-nudged placement routes
/// completely but about 30 % longer. Ranked before the re-routes, the pipeline ended on the
/// un-nudged placement at 433.8 mm.
#[test]
fn candidates_are_ranked_after_their_window_reroutes() {
    let board = synth::suite_boards("ci")
        .into_iter()
        .find(|b| b.name == "ci-s2-medium")
        .expect("ci-s2-medium")
        .board;
    let cfg = PipelineConfig {
        seed: 1,
        nudge: Some((MovePolicy::default(), PlaceConfig { seed: 1, ..PlaceConfig::default() })),
        router: RouterConfig {
            core: Core::Topo,
            topo: TopoConfig { best_of: false, ..TopoConfig::default() },
            ..RouterConfig::default()
        },
        ..PipelineConfig::default()
    };
    let r = run(&board, &cfg).expect("run");
    assert!(r.metrics.drc_clean);
    assert_eq!(r.metrics.connections_missing, 0);
    assert!(!r.edit.moves.is_empty(), "the nudged placement wins");
    assert!(r.metrics.wirelength_mm < 400.0, "{} mm", r.metrics.wirelength_mm);
}
