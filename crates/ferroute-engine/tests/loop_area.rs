// SPDX-License-Identifier: AGPL-3.0-only
//! `[[loop]]`: a signal and its return trace run side by side.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm, pt10};
use ferroute_board::netrules::{LoopSpec, RuleSet};
use ferroute_board::{Board, PadShape, Side};
use ferroute_drc::electrical::{AuditConfig, Check, Level, audit, loops::Loops};
use ferroute_engine::{PipelineConfig, PipelineResult, run};
use ferroute_geom::Point;
use ferroute_router::{Core, RouterConfig};

/// `IN` runs along the top, the pads of `RET` are 10 mm below its ends.
fn board(loops: Vec<LoopSpec>) -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(30), 2);
    let (i, r) = (b.net("IN"), b.net("RET"));
    let shape = PadShape::Rect { w: 1_000_000, h: 1_000_000 };
    for (name, x, y, net) in
        [("A1", 50, 80, i), ("A2", 550, 80, i), ("B1", 50, 180, r), ("B2", 550, 180, r)]
    {
        let pad = PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape: shape.clone(),
            drill: None,
            net,
        };
        b.footprint(name, pt10(x, y), 0.0, Side::Front, &[pad]);
    }
    let mut board = b.build();
    let rules = RuleSet { loops, ..RuleSet::default() };
    assert_eq!(rules.apply(&mut board), Ok(Vec::new()));
    board
}

fn rule(b: &str) -> LoopSpec {
    LoopSpec { nets: ["IN".into(), b.into()], weight: None, max_area_mm2: Some(200.0) }
}

fn route(rules: Vec<LoopSpec>, core: Core) -> PipelineResult {
    let cfg = PipelineConfig {
        router: RouterConfig { core, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let res = run(&board(rules), &cfg).expect("run");
    assert_eq!((res.metrics.connections_missing, res.metrics.drc_clean), (0, true));
    res
}

#[test]
fn a_return_trace_follows_its_signal() {
    for core in [Core::Lattice, Core::Topo] {
        // Straight across, 10 mm apart: 500 mm².
        let mut free = route(Vec::new(), core).board_after;
        free.policy.loops = board(vec![rule("RET")]).policy.loops;
        let apart = Loops::of(&free).expect("rule").areas()[0].expect("traces");
        assert!((490.0..510.0).contains(&apart), "{apart}");
        let found = audit(&free, &AuditConfig::default());
        let found: Vec<_> = found.iter().filter(|f| f.check == Check::LoopArea).collect();
        assert_eq!((found.len(), found[0].level), (1, Level::Warning), "{found:?}");

        let near = route(vec![rule("RET")], core).board_after;
        let area = Loops::of(&near).expect("rule").areas()[0].expect("traces");
        assert!(area < 200.0, "{core:?}: {area} mm²: {:?}", near.tracks);
        let found = audit(&near, &AuditConfig::default());
        assert!(found.iter().all(|f| f.check != Check::LoopArea || f.level == Level::Note));
    }
}

#[test]
fn wrong_loop_rules_are_told() {
    let mut b = board(Vec::new());
    let lone = RuleSet { loops: vec![rule("NOPE")], ..RuleSet::default() };
    assert_eq!(lone.apply(&mut b).expect("apply").len(), 1);
    assert!(b.policy.loops.is_empty());
    let zero = LoopSpec { weight: Some(0.0), ..rule("RET") };
    assert!(RuleSet { loops: vec![zero], ..RuleSet::default() }.apply(&mut b).is_err());
}
