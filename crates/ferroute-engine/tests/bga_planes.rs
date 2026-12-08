// SPDX-License-Identifier: AGPL-3.0-only
//! Plane nets of a BGA reach their inner-layer pours through dog-bone vias.

use ferroute_engine::{PipelineConfig, run, synth};
use ferroute_router::{Accel, Core, RouterConfig};

#[test]
fn bga_power_balls_connect_to_their_planes() {
    let board = synth::bga_planes();
    let cfg = PipelineConfig {
        router: RouterConfig { accel: Accel::Cpu, max_iterations: 20, ..RouterConfig::default() },
        lns_rounds: 0,
        refill_zones: true,
        ..PipelineConfig::default()
    };
    let r = run(&board, &cfg).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.drc.connectivity.unconnected);
    for name in ["GND", "VCC"] {
        let net = board.net_by_name(name).expect("net");
        let vias: Vec<_> = r.board_after.vias.iter().filter(|v| v.net == net).collect();
        assert!(!vias.is_empty(), "{name} reaches its plane through a via");
        let zone = board.zones.iter().find(|z| z.net == net).expect("zone");
        let fill = &zone.fills[0].polys[0];
        for v in vias {
            assert!(fill.contains_disk(v.pos, v.diameter / 2), "{name} via inside its pour");
            assert!(r.board_after.via_in_pad(v).is_none(), "no via in a pad");
        }
    }
}

/// Planned escapes that complete the board do not win over a plain pass that completes it
/// more cheaply (fewer vias and defects for the same wire, by the quality cost).
#[test]
fn a_complete_escape_pass_loses_to_a_cheaper_plain_pass() {
    let board = synth::bga_planes();
    let cfg = |escape: bool| PipelineConfig {
        router: RouterConfig {
            core: Core::Topo,
            escape,
            accel: Accel::Cpu,
            max_iterations: 20,
            ..RouterConfig::default()
        },
        lns_rounds: 0,
        refill_zones: true,
        ..PipelineConfig::default()
    };
    let both = run(&board, &cfg(true)).expect("run");
    let plain = run(&board, &cfg(false)).expect("run");
    assert_eq!(both.metrics.connections_missing, 0);
    assert_eq!(plain.metrics.connections_missing, 0);
    let (b, p) = (both.route.quality_cost_um(), plain.route.quality_cost_um());
    assert!(b <= p, "pipeline costs {b} µm, plain pass {p} µm");
}

/// On the ball grid the topological core's own copper wins the core guard: shorter than
/// the lattice's with no more vias or defects. (It lost on two vias and two self-overlaps
/// before: a ball whose sketched break-out was walled in took a via pair instead of
/// another free break-out, and relaxation kept the spoke slots of the first pass.)
#[test]
fn the_topological_core_keeps_its_own_copper_on_the_ball_grid() {
    let board = synth::bga_planes();
    let cfg = |core: Core| PipelineConfig {
        router: RouterConfig { core, ..RouterConfig::default() },
        ..PipelineConfig::default()
    };
    let topo = run(&board, &cfg(Core::Topo)).expect("topo");
    let lat = run(&board, &cfg(Core::Lattice)).expect("lattice");
    assert!(topo.metrics.drc_clean);
    assert_eq!(topo.metrics.connections_missing, 0);
    let (t, l) = (&topo.metrics, &lat.metrics);
    assert!(t.wirelength_mm < l.wirelength_mm, "{} mm vs {} mm", t.wirelength_mm, l.wirelength_mm);
    assert!(t.vias <= l.vias, "{} vias vs {}", t.vias, l.vias);
    assert_eq!(topo.route.self_overlaps, 0);
}
