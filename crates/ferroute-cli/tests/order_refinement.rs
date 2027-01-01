// SPDX-License-Identifier: AGPL-3.0-only
//! Detour-driven net-order refinement on synthetic boards (fixed placement).

use ferroute_engine::synth::{self, SynthSpec};
use ferroute_router::{RouterConfig, detour, route};

/// On no board do the other orders end worse than the first, and on one at least they end
/// better.
#[test]
fn order_refinement_reduces_detours() {
    let spec = synth::suite("ci").into_iter().find(|s| s.name == "ci-s4-medium").expect("spec");
    let mut better = 0;
    for seed in [3, 5, 7] {
        let board = synth::generate(&SynthSpec { seed, ..spec.clone() });
        let run = |order_rounds: u32| {
            // The order refinement is measured in isolation (no neighbourhood re-route).
            let lns = ferroute_router::lns::LnsConfig { rounds: 0, ..Default::default() };
            let out = route(&board, &RouterConfig { order_rounds, lns, ..RouterConfig::default() })
                .expect("route");
            let mut after = board.clone();
            after.apply(&out.edit);
            let rep = ferroute_drc::check(&after, &ferroute_drc::DrcConfig::default());
            assert_eq!(rep.introduced().count(), 0);
            assert_eq!(out.stats.drc_gate_rips, 0);
            assert!(out.failed.is_empty(), "completion must stay 100 %");
            out
        };
        let (off, on) = (run(0), run(3));
        assert!(on.stats.order_rounds_run > 0);
        let (before, after) = (detour::quality(&board, &off), detour::quality(&board, &on));
        assert!(after <= before, "seed {seed}");
        better += usize::from(after < before);
        assert!(on.stats.detour_excess_mm <= off.stats.detour_excess_mm);
    }
    assert!(better > 0);
}
