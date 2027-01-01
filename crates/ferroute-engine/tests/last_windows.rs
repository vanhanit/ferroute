// SPDX-License-Identifier: AGPL-3.0-only
//! Small boards too get more window stages on the finished board while those close connections.

use ferroute_drc::{DrcConfig, check};
use ferroute_engine::synth::{SynthSpec, generate};
use ferroute_engine::{PipelineConfig, run};

/// A crowded board with wide traces. The detours are for a few open connections only, so a run
/// that left more than that used to end there: 12 stayed open.
#[test]
fn a_crowded_small_board_gets_more_window_stages() {
    let mut board = generate(&SynthSpec {
        name: "crowded".into(),
        width_mm: 18,
        height_mm: 15,
        layers: 2,
        parts: 36,
        headers: 2,
        nets: 32,
        locked_fraction: 0.25,
        spacing_mm: 3,
        power_net: true,
        seed: 703,
        strip_mm: 0,
    });
    for class in &mut board.rules.classes {
        (class.track_width, class.clearance) = (800_000, 500_000);
    }
    let before = check(&board, &DrcConfig::default()).violations.len();
    let r = run(&board, &PipelineConfig::default()).expect("run");
    assert!(r.metrics.connections_missing <= 8, "{} open", r.metrics.connections_missing);
    assert_eq!(r.drc.violations.len(), before, "the parts stand too close, nothing else");
}
