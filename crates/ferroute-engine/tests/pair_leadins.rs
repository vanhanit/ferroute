// SPDX-License-Identifier: AGPL-3.0-only
//! A pair coupled with lead-ins must not cost another net its connection.

use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::{Board, DiffPair, LayerId, NetId, Origin, PadShape, Side, Track};
use ferroute_engine::{PipelineConfig, run};
use ferroute_geom::Point;
use ferroute_router::{Accel, Core, RouterConfig};

/// Half the height of the one-layer strip and its centre line (nm).
const MID: i64 = 2_250_000;

fn smd(i: usize, y: i64, net: NetId) -> PadSpec {
    PadSpec {
        number: i.to_string(),
        local_pos: Point::new(0, y),
        shape: PadShape::Rect { w: 600_000, h: 600_000 },
        drill: None,
        net,
    }
}

/// A strip with room for three traces: D+ along the top, D- along the bottom and, if
/// `signal`, S between them. GND bars next to the parts keep the pair's fans from closing,
/// so a coupled trunk takes the middle, where S has its only way through.
fn strip(signal: bool) -> Board {
    let mut b = BoardBuilder::new(mm(60), 2 * MID, 1);
    let (p, n, s, gnd) = (b.net("D+"), b.net("D-"), b.net("S"), b.net("GND"));
    let pads = [smd(1, -1_300_000, p), smd(2, 1_300_000, n)];
    b.footprint("U1", Point::new(mm(10), MID), 0.0, Side::Front, &pads);
    b.footprint("U2", Point::new(mm(50), MID), 0.0, Side::Front, &pads);
    if signal {
        b.footprint("T1", Point::new(mm(5), MID), 0.0, Side::Front, &[smd(1, 0, s)]);
        b.footprint("T2", Point::new(mm(55), MID), 0.0, Side::Front, &[smd(1, 0, s)]);
    }
    let mut board = b.build();
    for (x0, x1) in [(mm(11), mm(16)), (mm(44), mm(49))] {
        for y in [MID - 650_000, MID + 650_000] {
            board.tracks.push(Track {
                start: Point::new(x0, y),
                end: Point::new(x1, y),
                width: 200_000,
                layer: LayerId(0),
                net: gnd,
                locked: true,
                origin: Origin::Existing,
            });
        }
    }
    board.diff_pairs.push(DiffPair {
        p,
        n,
        gap: 200_000,
        width: Some(200_000),
        max_uncoupled: None,
        skew_max: None,
        route_uncoupled: false,
        zdiff_mohm: None,
    });
    board
}

fn cfg() -> PipelineConfig {
    PipelineConfig {
        nudge: None,
        router: RouterConfig { accel: Accel::Cpu, core: Core::Topo, ..RouterConfig::default() },
        ..PipelineConfig::default()
    }
}

#[test]
fn a_lone_pair_uses_its_lead_ins() {
    let r = run(&strip(false), &cfg()).expect("run");
    assert_eq!(r.metrics.connections_missing, 0);
    assert!(r.route.pair_details.iter().any(|d| d.report.lead_ins), "{:?}", r.route);
}

#[test]
fn lead_ins_give_way_to_a_net_they_block() {
    let r = run(&strip(true), &cfg()).expect("run");
    assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
    assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.drc.connectivity.unconnected);
}

/// Out of time before the start: no pair search, no second placement or refinement, but
/// still a legal board with what the first ordinary pass routes.
#[test]
fn an_expired_time_limit_skips_the_pair_stage() {
    let mut c = cfg();
    c.router.deadline = ferroute_router::deadline::Deadline::new(|| true);
    let r = run(&strip(false), &c).expect("run");
    assert!(r.timed_out && r.metrics.drc_clean);
    assert!(r.route.pair_details.is_empty(), "{:?}", r.route.pair_details);
    assert!(r.route.uncoupled_pairs.iter().any(|w| w.contains("time limit")), "{:?}", r.route);
    assert_eq!(r.metrics.connections_missing, 0);
}

/// A second routing that would not end before the time is up does not start: what is left is
/// for closing what the first one left open.
#[test]
fn no_repeat_without_lead_ins_where_time_is_short() {
    let mut c = cfg();
    let left = || std::time::Duration::from_micros(100);
    c.router.deadline = ferroute_router::deadline::Deadline::timed(left, std::time::Duration::ZERO);
    let r = run(&strip(true), &c).expect("run");
    assert!(r.metrics.drc_clean);
    assert!(r.route.pair_details.iter().any(|d| d.report.lead_ins), "{:?}", r.route);
}
