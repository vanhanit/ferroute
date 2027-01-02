// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use crate::deadline::Deadline;
use crate::lns::LnsConfig;
use ferroute_board::NetId;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{Mobility, NetClass};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Dir8, Point};
use proptest::prelude::*;

fn exact_cfg() -> RouterConfig {
    RouterConfig { accel: Accel::None, ..RouterConfig::default() }
}

fn assert_clean_and_complete(board: &Board, out: &RouteOutcome, expect_complete: bool) {
    out.edit.check_invariants(board).expect("INV-EDIT-1");
    let mut after = board.clone();
    after.apply(&out.edit);
    let rep = check(&after, &DrcConfig::default());
    let introduced: Vec<_> = rep.introduced().collect();
    assert!(introduced.is_empty(), "introduced violations: {introduced:#?}");
    assert_eq!(out.stats.drc_gate_rips, 0, "DRC gate had to intervene: {:?}", out.stats);
    if expect_complete {
        assert_eq!(
            rep.connectivity.connections_missing, 0,
            "unrouted: {:?} stats {:?}",
            rep.connectivity.unconnected, out.stats
        );
    }
}

#[test]
fn routes_two_resistors() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let a = b.net("A");
    let n = b.net("B");
    b.smd2("R1", pt10(100, 50), 0.0, a, n);
    b.smd2("R2", pt10(200, 150), 90.0, n, a);
    let board = b.build();
    let out = route(&board, &exact_cfg()).expect("route");
    assert_eq!(out.stats.nets_routed, 2, "{:?}", out.stats);
    assert!(out.failed.is_empty());
    assert_clean_and_complete(&board, &out, true);
}

/// One layer: `B` crosses the board from edge to edge, so `A` cannot reach its third pad.
/// The connection in conflict goes, the one between the other two pads stays.
#[test]
fn a_conflict_costs_only_the_connection_in_conflict() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 1);
    let (a, w) = (b.net("A"), b.net("B"));
    for (name, x, y, net) in [
        ("A1", 50, 50, a),
        ("A2", 80, 150, a),
        ("A3", 350, 100, a),
        ("B1", 200, 9, w),
        ("B2", 200, 191, w),
    ] {
        let shape = ferroute_board::PadShape::Rect { w: 1_000_000, h: 1_000_000 };
        let pad = ferroute_board::builder::PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape,
            drill: None,
            net,
        };
        b.footprint(name, pt10(x, y), 0.0, ferroute_board::Side::Front, &[pad]);
    }
    let board = b.build();
    let cfg = RouterConfig {
        order_rounds: 0,
        lns: crate::lns::LnsConfig { rounds: 0, ..Default::default() },
        ..exact_cfg()
    };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(out.edit.new_tracks.iter().filter(|t| t.net == a).count(), 0);
    let out = crate::lns::add_branches(&board, &cfg, out).expect("branches");
    assert_clean_and_complete(&board, &out, false);
    let mut after = board;
    after.apply(&out.edit);
    let open = check(&after, &DrcConfig::default()).connectivity.unconnected;
    assert_eq!(open.iter().map(|u| u.net).collect::<Vec<_>>(), [a], "{:?}", out.stats);
}

/// A square pad of its own footprint for each of `at` (tenths of a millimetre).
fn lone_pads(b: &mut BoardBuilder, net: NetId, at: &[(i64, i64)]) {
    for (k, &(x, y)) in at.iter().enumerate() {
        let pad = ferroute_board::builder::PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape: ferroute_board::PadShape::Rect { w: 1_000_000, h: 1_000_000 },
            drill: None,
            net,
        };
        let name = format!("{}{k}", net.0);
        b.footprint(&name, pt10(x, y), 0.0, ferroute_board::Side::Front, &[pad]);
    }
}

/// A pad that nothing can reach costs its own connection, not those of the whole net: one
/// under a keep-out, or one shut in by a keep-out round it, whichever of the pads it is.
#[test]
fn a_pad_without_a_way_out_leaves_the_rest_of_its_net_routed() {
    let at = [(50, 100), (150, 100), (300, 100)];
    for ((x, y), shut_in) in at.iter().flat_map(|&p| [(p, false), (p, true)]) {
        let mut b = BoardBuilder::new(mm(40), mm(20), 2);
        let a = b.net("A");
        lone_pads(&mut b, a, &at);
        let area =
            |x0, y0, x1, y1| ferroute_geom::Rect::new(pt10(x + x0, y + y0), pt10(x + x1, y + y1));
        if shut_in {
            b.keepout(area(-35, -35, 35, -25), true, true);
            b.keepout(area(-35, 25, 35, 35), true, true);
            b.keepout(area(-35, -35, -25, 35), true, true);
            b.keepout(area(25, -35, 35, 35), true, true);
        } else {
            b.keepout(area(-20, -20, 20, 20), true, true);
        }
        let board = b.build();
        let out = route(&board, &exact_cfg()).expect("route");
        assert_eq!(out.failed, [a], "the net is not complete");
        let mut after = board;
        after.apply(&out.edit);
        let report = check(&after, &DrcConfig::default());
        assert!(report.introduced().next().is_none(), "{:#?}", report.violations);
        let open = report.connectivity.connections_missing;
        assert_eq!(open, 1, "pad at {x}, shut in: {shut_in}");
    }
}

/// Nets of many pads between keep-outs: parts of a net that cannot reach each other are routed
/// one after the other, and nothing illegal comes of it.
#[test]
fn nets_in_parts_are_routed_part_by_part() {
    for seed in 0..40 {
        let mut rng = ferroute_geom::rng::Rng::new(seed);
        let mut at = |n: i64| rng.range_i64(10, n);
        let layers = if at(13) > 11 { 2 } else { 1 };
        let mut b = BoardBuilder::new(mm(30), mm(20), layers);
        let (a, v) = (b.net("A"), b.net("B"));
        let mut free: Vec<(i64, i64)> = Vec::new();
        while free.len() < 18 {
            let p = (at(290), at(190));
            if free.iter().all(|q| (q.0 - p.0).abs().max((q.1 - p.1).abs()) >= 20) {
                free.push(p);
            }
        }
        lone_pads(&mut b, a, &free[..11]);
        lone_pads(&mut b, v, &free[11..]);
        for _ in 0..at(22) {
            let (x, y, long) = (at(260), at(160), at(70));
            let (w, h) = if at(13) > 11 { (long, 2) } else { (2, long) };
            b.keepout(ferroute_geom::Rect::new(pt10(x, y), pt10(x + w, y + h)), true, true);
        }
        let mut board = b.build();
        if at(13) > 11 {
            board.nets[a.idx()].constraints.max_vias = Some(1);
        }
        for swaps in [crate::Swaps::Off, crate::Swaps::Always] {
            let cfg = RouterConfig {
                swaps,
                order_rounds: 0,
                lns: crate::lns::LnsConfig { rounds: 0, ..Default::default() },
                ..exact_cfg()
            };
            let out = route(&board, &cfg).expect("route");
            assert_clean_and_complete(&board, &out, false);
            let out = crate::lns::add_branches(&board, &cfg, out).expect("branches");
            assert_clean_and_complete(&board, &out, false);
        }
    }
}

/// One layer: `B` and `C` cross the board from edge to edge and shut the first pad of `A` off
/// from the other two. It takes two connections to let it through, so they stay, and the
/// other two pads join each other.
#[test]
fn swaps_join_the_pads_of_a_net_whose_first_one_cannot_be_reached() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 1);
    let (a, v, w) = (b.net("A"), b.net("B"), b.net("C"));
    lone_pads(&mut b, a, &[(50, 100), (250, 50), (350, 150)]);
    lone_pads(&mut b, v, &[(120, 9), (120, 191)]);
    lone_pads(&mut b, w, &[(180, 9), (180, 191)]);
    let board = b.build();
    let cfg = RouterConfig {
        swaps: crate::Swaps::Always,
        order_rounds: 0,
        lns: crate::lns::LnsConfig { rounds: 0, ..Default::default() },
        ..exact_cfg()
    };
    let out = route(&board, &cfg).expect("route");
    let mut after = board;
    after.apply(&out.edit);
    let open = check(&after, &DrcConfig::default()).connectivity.unconnected;
    assert_eq!(open.iter().map(|u| u.net).collect::<Vec<_>>(), [a], "{:?}", out.stats);
}

/// A row of pins 2.3 mm apart shuts the board off, and a trace fits only midway between two
/// of them, where the usual lattice has no line: a single branch takes the pins' raster.
#[test]
fn a_branch_that_is_left_over_passes_midway_between_pins() {
    let mut b = BoardBuilder::new(17 * 2_300_000, mm(20), 1);
    let a = b.net("A");
    let need = {
        let r = b.rules_mut();
        r.classes[0].track_width + 2 * r.classes[0].clearance
    };
    let pad = |number: usize, x: i64, size: i64, net| ferroute_board::builder::PadSpec {
        number: number.to_string(),
        local_pos: Point::new(x, 0),
        shape: ferroute_board::PadShape::Rect { w: size, h: 1_000_000 },
        drill: None,
        net,
    };
    let pins: Vec<_> = (0..17)
        .map(|k| {
            let net = b.net(&format!("P{k}"));
            pad(k, k as i64 * 2_300_000, 2_300_000 - need - 20_000, net)
        })
        .collect();
    let row = Point::new(1_270_000, mm(10));
    b.footprint("J1", row, 0.0, ferroute_board::Side::Front, &pins);
    for (name, pin, y) in [("A1", 5, 4), ("A2", 11, 16)] {
        let at = Point::new(row.x + pin * 2_300_000, mm(y));
        b.footprint(name, at, 0.0, ferroute_board::Side::Front, &[pad(1, 0, mm(1), a)]);
    }
    let board = b.build();
    let cfg = RouterConfig {
        nets: Some(vec![a]),
        order_rounds: 0,
        lns: crate::lns::LnsConfig { rounds: 0, ..Default::default() },
        ..RouterConfig::default()
    };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(out.failed, [a]);
    let out = crate::lns::add_branches(&board, &cfg, out).expect("branches");
    assert_eq!(out.failed, [a], "the usual lattice has no way");
    let out = crate::lns::add_branches_on_raster(&board, &cfg, out).expect("branches");
    assert_clean_and_complete(&board, &out, false);
    assert!(out.failed.is_empty());
}

/// A trace of the net passes 10 mm from its open pad, its other pads are 18 mm away: the new
/// trace ends on the old one, square to it, on all sides of the board and for a slanted trace.
#[test]
fn a_new_trace_joins_an_existing_one() {
    for slant in [0, 100] {
        let mut b = BoardBuilder::new(mm(40), mm(30), 2);
        let a = b.net("A");
        let shape = ferroute_board::PadShape::Rect { w: 1_000_000, h: 1_000_000 };
        for (name, x, y) in [("A1", 50, 50), ("A2", 350, 50 + 2 * slant), ("A3", 200, 150 + slant)]
        {
            let pad = ferroute_board::builder::PadSpec {
                number: "1".into(),
                local_pos: Point::new(0, 0),
                shape: shape.clone(),
                drill: None,
                net: a,
            };
            b.footprint(name, pt10(x, y), 0.0, ferroute_board::Side::Front, &[pad]);
        }
        let mut board = b.build();
        // Level, a 45° rise, level.
        let bends =
            [(50, 50), (200 - slant, 50), (200 + slant, 50 + 2 * slant), (350, 50 + 2 * slant)];
        for w in bends.windows(2).filter(|w| w[0] != w[1]) {
            let (from, to) = (pt10(w[0].0, w[0].1), pt10(w[1].0, w[1].1));
            let t = ferroute_board::Track {
                net: a,
                layer: ferroute_board::LayerId(0),
                start: from,
                end: to,
                width: board.rules.classes[0].track_width,
                origin: ferroute_board::Origin::Existing,
                locked: false,
            };
            board.tracks.push(t);
        }
        let out = route(&board, &exact_cfg()).expect("route");
        assert_clean_and_complete(&board, &out, true);
        let nm: f64 = out.edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum();
        assert!(nm < 11e6, "slant {slant}: {:.1} mm: {:?}", nm / 1e6, out.edit.new_tracks);
        let mut after = board.clone();
        after.apply(&out.edit);
        assert_eq!(ferroute_drc::quality::acute_angles(&after).len(), 0);
    }
}

#[test]
fn crossing_nets_use_vias_on_two_layers() {
    // Four parts in a square with nets crossing diagonally: on one layer the two nets
    // would have to cross, so a complete solution needs the second layer.
    let mut b = BoardBuilder::new(mm(24), mm(24), 2);
    let x = b.net("X");
    let y = b.net("Y");
    let g = b.net("G");
    // A fence of GND parts makes the single-layer detour impossible.
    b.smd2("R1", pt10(50, 50), 0.0, x, g);
    b.smd2("R2", pt10(190, 190), 0.0, g, x);
    b.smd2("R3", pt10(190, 50), 0.0, y, g);
    b.smd2("R4", pt10(50, 190), 0.0, g, y);
    let board = b.build();
    let out = route(&board, &exact_cfg()).expect("route");
    assert_clean_and_complete(&board, &out, true);
}

#[test]
fn header_and_fat_power_class() {
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let vcc = b.net("VCC");
    let gnd = b.net("GND");
    let s1 = b.net("S1");
    b.rules_mut().classes.push(NetClass {
        name: "Power".into(),
        clearance: 300_000,
        track_width: 500_000,
        via_diameter: 800_000,
        via_drill: 400_000,
        ..Default::default()
    });
    b.header("J1", pt10(50, 80), 0.0, &[vcc, gnd, s1]);
    b.smd2("C1", pt10(250, 100), 0.0, vcc, gnd);
    b.smd2("R1", pt10(250, 200), 0.0, s1, gnd);
    let mut board = b.build();
    board.nets[vcc.idx()].class = 1;
    board.nets[gnd.idx()].class = 1;
    let out = route(&board, &exact_cfg()).expect("route");
    assert_eq!(out.stats.reservation[1].0, 1, "power class reserves one ring");
    assert_clean_and_complete(&board, &out, true);
}

#[test]
fn deterministic_across_thread_counts_and_accel() {
    let board = random_board(7, 10);
    let run = |threads: usize, accel: Accel| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| {
            route(&board, &RouterConfig { accel, ..RouterConfig::default() }).expect("route")
        })
    };
    let a = run(1, Accel::None);
    let b = run(4, Accel::None);
    let c = run(3, Accel::Cpu);
    assert_eq!(a.edit, b.edit, "thread count changed the result");
    assert_eq!(a.edit, c.edit, "accelerator changed the result");
    assert_clean_and_complete(&board, &a, false);
}

#[test]
fn accel_legality_equals_exact() {
    let board = random_board(3, 12);
    let pitch = default_pitch(&board.rules);
    let plan = Plan::new(&board.rules, pitch);
    let grid = Grid::covering(
        board.outline.bbox().expect("outline"),
        pitch,
        vec![ferroute_board::LayerId(0), ferroute_board::LayerId(1)],
    );
    let obs = Obstacles::from_board(&board);
    let (accel, name) = build_accel(&grid, &obs, &plan, Accel::Cpu);
    assert!(accel.is_some(), "{name}");
    for cp in &plan.classes {
        let exact = legality::compute(&grid, &obs, &cp.geom, None);
        let fast = legality::compute(&grid, &obs, &cp.geom, accel.as_ref());
        assert_eq!(exact, fast);
    }
}

#[test]
fn locked_parts_are_never_moved_by_router() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let a = b.net("A");
    let f = b.smd2("R1", pt10(100, 100), 0.0, a, a);
    b.mobility(f, Mobility::Locked);
    let board = b.build();
    let out = route(&board, &exact_cfg()).expect("route");
    assert!(out.edit.moves.is_empty());
}

/// Random board: `n` two-pin parts on a coarse placement grid with random nets.
fn random_board(seed: u64, n: usize) -> Board {
    let mut s = seed;
    let mut next = |m: u64| {
        s = splitmix64(s);
        s % m
    };
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let nets: Vec<_> = (0..(n / 2).max(2)).map(|i| b.net(&format!("N{i}"))).collect();
    let mut used = std::collections::BTreeSet::new();
    let mut k = 0;
    while k < n {
        let (cx, cy) = (next(7), next(5));
        if !used.insert((cx, cy)) {
            continue;
        }
        let pos = pt10(50 + i64::try_from(cx).unwrap() * 50, 50 + i64::try_from(cy).unwrap() * 50);
        let rot = if next(2) == 0 { 0.0 } else { 90.0 };
        let (na, nb) = (
            nets[usize::try_from(next(nets.len() as u64)).unwrap()],
            nets[usize::try_from(next(nets.len() as u64)).unwrap()],
        );
        b.smd2(&format!("R{k}"), pos, rot, na, nb);
        k += 1;
    }
    b.build()
}

/// [`random_board`] with every third net in a class that keeps `apart` from all others.
fn random_board_apart(seed: u64, n: usize, apart: i64) -> Board {
    use ferroute_board::custom::{
        CmpOp, Cond, ConstraintKind, CustomRule, Field, Limits, RuleSide, Severity,
    };
    let mut board = random_board(seed, n);
    let class = u16::try_from(board.rules.classes.len()).unwrap();
    board.rules.classes.push(NetClass { name: "ISO".into(), ..NetClass::default() });
    for net in board.nets.iter_mut().skip(1).step_by(3) {
        net.class = class;
    }
    let iso = |side| Cond::Cmp { side, field: Field::NetClass, op: CmpOp::Eq, value: "ISO".into() };
    board.rules.custom = vec![CustomRule {
        name: "isolation".into(),
        condition: Cond::And(vec![iso(RuleSide::A), Cond::Not(Box::new(iso(RuleSide::B)))]),
        layer: None,
        constraints: vec![(
            ConstraintKind::Clearance,
            Limits { min: Some(apart), ..Limits::default() },
        )],
        severity: Severity::Error,
    }];
    ferroute_board::constraints::resolve(&mut board);
    board
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: std::env::var("FERROUTE_PROP_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(24),
        ..ProptestConfig::default()
    })]

    /// THE router invariant: whatever the board, routed copper never introduces a DRC
    /// violation, and the DRC gate never has to intervene.
    #[test]
    fn routing_never_introduces_violations(seed in 0u64..1_000_000, n in 2usize..30) {
        let board = random_board(seed, n);
        let out = route(&board, &RouterConfig { accel: Accel::Cpu, max_iterations: 30, ..RouterConfig::default() }).expect("route");
        let mut after = board;
        after.apply(&out.edit);
        let rep = check(&after, &DrcConfig::default());
        let introduced: Vec<_> = rep.introduced().cloned().collect();
        prop_assert!(introduced.is_empty(), "seed {} n {}: {:#?}", seed, n, introduced);
        let traps = ferroute_drc::quality::acute_angles(&after);
        prop_assert!(traps.is_empty(), "seed {} n {}: acid traps {:?}", seed, n, traps);
        prop_assert_eq!(out.stats.drc_gate_rips, 0);
    }

    /// So it does with a rule that keeps two groups of nets farther apart than the nets of one
    /// group, whose rings then count only against the other group.
    #[test]
    fn routing_never_breaks_a_clearance_between_groups(
        seed in 0u64..1_000_000,
        n in 4usize..16,
        apart in 300_000i64..1_500_000,
    ) {
        let board = random_board_apart(seed, n, apart);
        for core in [crate::Core::Lattice, crate::Core::Topo] {
            let cfg = RouterConfig { core, accel: Accel::Cpu, max_iterations: 30, ..RouterConfig::default() };
            let out = route(&board, &cfg).expect("route");
            let mut after = board.clone();
            after.apply(&out.edit);
            let rep = check(&after, &DrcConfig::default());
            let introduced: Vec<_> = rep.introduced().cloned().collect();
            prop_assert!(introduced.is_empty(), "{:?} seed {} n {} apart {}: {:#?}", core, seed, n, apart, introduced);
            prop_assert_eq!(out.stats.drc_gate_rips, 0);
        }
    }

    /// INV-RULE-1: with random via limits (0, 1 or 2) on some nets, no net ever ends up
    /// with more vias than its limit allows.
    #[test]
    fn routing_never_exceeds_via_limits(seed in 0u64..1_000_000, n in 4usize..24) {
        let mut board = random_board(seed, n);
        let mut s = seed ^ 0x5eed;
        for net in board.net_ids().skip(1).collect::<Vec<_>>() {
            s = splitmix64(s);
            if s % 3 != 0 {
                board.nets[net.idx()].constraints.max_vias = Some(u32::try_from(s % 3).unwrap_or(0));
            }
        }
        let out = route(&board, &RouterConfig { accel: Accel::Cpu, max_iterations: 30, ..RouterConfig::default() }).expect("route");
        for net in board.net_ids().skip(1) {
            if let Some(m) = board.nets[net.idx()].constraints.max_vias {
                let have = out.edit.new_vias.iter().filter(|v| v.net == net).count();
                prop_assert!(have <= m as usize, "seed {} n {}: net {:?} has {} vias > {}", seed, n, net, have, m);
            }
        }
        // The topological core alone (no best-of against the lattice) keeps them too.
        let topo = RouterConfig {
            core: crate::Core::Topo,
            topo: crate::topo::TopoConfig { best_of: false, ..crate::topo::TopoConfig::default() },
            accel: Accel::Cpu,
            max_iterations: 30,
            ..RouterConfig::default()
        };
        let out = route(&board, &topo).expect("route topo");
        for net in board.net_ids().skip(1) {
            if let Some(m) = board.nets[net.idx()].constraints.max_vias {
                let have = out.edit.new_vias.iter().filter(|v| v.net == net).count();
                prop_assert!(have <= m as usize, "topo seed {} n {}: net {:?} has {} vias > {}", seed, n, net, have, m);
            }
        }
    }
}

#[test]
#[ignore = "diagnostic"]
fn diag_header() {
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let vcc = b.net("VCC");
    let gnd = b.net("GND");
    let s1 = b.net("S1");
    b.rules_mut().classes.push(NetClass {
        name: "Power".into(),
        clearance: 300_000,
        track_width: 500_000,
        via_diameter: 800_000,
        via_drill: 400_000,
        ..Default::default()
    });
    b.header("J1", pt10(50, 80), 0.0, &[vcc, gnd, s1]);
    b.smd2("C1", pt10(250, 100), 0.0, vcc, gnd);
    b.smd2("R1", pt10(250, 200), 0.0, s1, gnd);
    let mut board = b.build();
    board.nets[vcc.idx()].class = 1;
    board.nets[gnd.idx()].class = 1;
    let out = route(&board, &exact_cfg()).expect("route");
    let pitch = out.stats.pitch;
    for (i, j, l) in &out.stats.negotiation.overused_sites {
        eprintln!(
            "overused ({i},{j},{l}) at ({:.2},{:.2}) mm",
            f64::from(*i) * pitch as f64 / 1e6,
            f64::from(*j) * pitch as f64 / 1e6
        );
    }
    for t in &out.edit.new_tracks {
        eprintln!("{:?} {:?}->{:?} L{}", board.nets[t.net.idx()].name, t.start, t.end, t.layer.0);
    }
}

#[test]
fn tracks_terminate_at_pad_centres_and_stay_octilinear() {
    for seed in 0..16 {
        let board = random_board(seed, 12);
        let out = route(&board, &exact_cfg()).expect("route");
        let centres: Vec<(ferroute_board::NetId, ferroute_geom::Point)> =
            board.pad_ids().map(|p| (board.pad(p).net, board.pad_position(p))).collect();
        let pads_per_net = board.pads_by_net();
        for &(net, c) in &centres {
            if net == ferroute_board::NetId::NONE
                || pads_per_net[net.idx()].len() < 2
                || out.failed.contains(&net)
            {
                continue;
            }
            assert!(
                out.edit.new_tracks.iter().any(|t| t.net == net && (t.start == c || t.end == c)),
                "seed {seed}: no track of net {net:?} ends at pad centre {c:?}"
            );
        }
        // Pads are entered only through a side midpoint along a pad axis (rectangular
        // shapes) or along a 0/45/90-degree line through the centre (circular pads).
        for pid in board.pad_ids() {
            let c = board.pad_position(pid);
            let dirs = access::entry_dirs(&board, pid);
            for t in out.edit.new_tracks.iter().filter(|t| t.start == c || t.end == c) {
                let o = if t.start == c { t.end } else { t.start } - c;
                let d = (o.x.signum(), o.y.signum());
                assert!(
                    dirs.contains(&d) && (o.x == 0 || o.y == 0 || o.x.abs() == o.y.abs()),
                    "seed {seed}: pad {pid:?} entered along {o:?}, allowed {dirs:?}"
                );
            }
        }
        for t in &out.edit.new_tracks {
            // Every segment, including the final approach into a pad, is 0°/45°/90°.
            let d = t.end - t.start;
            let octi = d.x == 0 || d.y == 0 || d.x.abs() == d.y.abs();
            assert!(octi, "seed {seed}: non-octilinear segment {t:?}");
        }
    }
}

/// Directions (unit grid steps) of the routed tracks leaving `p` on each layer.
fn exits_at(out: &RouteOutcome, p: ferroute_geom::Point) -> Vec<(u8, Option<ferroute_geom::Dir8>)> {
    out.edit
        .new_tracks
        .iter()
        .filter_map(|t| {
            let other = if t.start == p {
                t.end
            } else if t.end == p {
                t.start
            } else {
                return None;
            };
            Some((t.layer.0, ferroute_geom::Dir8::from_vector(other - p)))
        })
        .collect()
}

#[test]
fn vias_sit_in_line_with_straight_traces() {
    // Two nets that must cross: the via of the crossing net should not introduce a bend.
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let x = b.net("X");
    let y = b.net("Y");
    b.smd2("R1", pt10(50, 100), 0.0, x, x);
    b.smd2("R2", pt10(250, 100), 0.0, x, x);
    b.smd2("R3", pt10(150, 30), 90.0, y, y);
    b.smd2("R4", pt10(150, 170), 90.0, y, y);
    // Join R1.2 -> R2.1 (X, horizontal) and R3.2 -> R4.1 (Y, vertical): they cross.
    let mut board = b.build();
    board.pads[0].net = NetId::NONE;
    board.pads[3].net = NetId::NONE;
    board.pads[4].net = NetId::NONE;
    board.pads[7].net = NetId::NONE;
    let out = route(&board, &exact_cfg()).expect("route");
    assert_clean_and_complete(&board, &out, true);
    assert!(!out.edit.new_vias.is_empty(), "crossing requires a via");
    for v in &out.edit.new_vias {
        let ex = exits_at(&out, v.pos);
        let straight = ex.iter().any(|&(la, da)| {
            ex.iter().any(|&(lb, db)| {
                la != lb && da.is_some() && db.is_some() && da.map(Dir8::opposite) == db
            })
        });
        assert!(straight, "via at {:?} bends: exits {ex:?}", v.pos);
    }
}

#[test]
fn no_short_kinks_next_to_pads() {
    for seed in 0..12 {
        let board = random_board(seed, 12);
        let out = route(&board, &exact_cfg()).expect("route");
        let centres: Vec<_> = board.pad_ids().map(|p| board.pad_position(p)).collect();
        let pitch = out.stats.pitch;
        for t in &out.edit.new_tracks {
            if centres.contains(&t.start) || centres.contains(&t.end) {
                continue;
            }
            // 90° chamfers (short 45° legs) and the remainders of the legs they shorten
            // are intentionally short.
            #[allow(clippy::cast_precision_loss)]
            let min = pitch as f64 - 1.0;
            let short_diag = |u: &ferroute_board::Track| {
                let d = u.end - u.start;
                d.x.abs() == d.y.abs()
            };
            if out.edit.new_tracks.iter().any(|u| {
                u.net == t.net
                    && u.layer == t.layer
                    && short_diag(u)
                    && [t.start, t.end].iter().any(|&q| q == u.start || q == u.end)
            }) {
                continue;
            }
            assert!(
                t.start.dist(t.end) >= min,
                "seed {seed}: kink segment {t:?} shorter than the pitch {pitch}"
            );
        }
    }
}

#[test]
fn routed_copper_has_no_acid_traps() {
    for seed in 0..16 {
        let board = random_board(seed, 14);
        let out = route(&board, &exact_cfg()).expect("route");
        let mut after = board;
        after.apply(&out.edit);
        let traps = ferroute_drc::quality::acute_angles(&after);
        assert!(traps.is_empty(), "seed {seed}: acid traps {traps:?}");
    }
}

#[test]
#[ignore = "diagnostic"]
fn diag_acid() {
    let board = random_board(
        std::env::var("SEED").ok().and_then(|v| v.parse().ok()).unwrap_or(1),
        std::env::var("N").ok().and_then(|v| v.parse().ok()).unwrap_or(14),
    );
    let out = route(&board, &exact_cfg()).expect("route");
    let mut after = board.clone();
    after.apply(&out.edit);
    for t in ferroute_drc::quality::acute_angles(&after) {
        eprintln!("TRAP {:?}", t.at);
        for tr in after.tracks.iter().filter(|x| x.net == t.net && x.layer == t.layer) {
            let s = ferroute_geom::Segment::new(tr.start, tr.end);
            if ferroute_geom::point_segment_dist(t.at, s) < 1.0 {
                eprintln!("   {:?} -> {:?}", tr.start, tr.end);
            }
        }
        for p in board.pad_ids() {
            if board.pad_position(p).dist(t.at) < 2_000_000.0 && board.pad(p).net == t.net {
                eprintln!("   pad centre {:?}", board.pad_position(p));
            }
        }
    }
}

#[test]
#[ignore = "diagnostic"]
fn diag_kink_stubs() {
    let probe = || {
        ferroute_geom::Point::new(
            std::env::var("PX").ok().and_then(|v| v.parse().ok()).unwrap_or(24_800_000),
            std::env::var("PY").ok().and_then(|v| v.parse().ok()).unwrap_or(5_000_000),
        )
    };
    let board = random_board(0, 12);
    let pitch = default_pitch(&board.rules);
    let plan = Plan::new(&board.rules, pitch);
    let bbox = board.outline.bbox().expect("outline");
    let grid = Grid::covering(
        ferroute_geom::Rect::new(choose_lattice(&board, bbox, Some(pitch)).1, bbox.max),
        pitch,
        vec![ferroute_board::LayerId(0), ferroute_board::LayerId(1)],
    );
    let obs = Obstacles::from_board(&board);
    let leg = legality::compute(&grid, &obs, &plan.classes[0].geom, None);
    for pid in board.pad_ids() {
        let c = board.pad_position(pid);
        if c.dist(probe()) > 1_000_000.0 {
            continue;
        }
        let mut stubs = Vec::new();
        let ts = access::pad_terminals(
            &board,
            &grid,
            &obs,
            &leg,
            &plan.classes[0],
            &plan,
            board.pad(pid).net,
            pid,
            (false, false),
            &mut stubs,
        );
        eprintln!("pad {:?} at {:?} net {:?}: {} terminals", pid, c, board.pad(pid).net, ts.len());
        for s in &stubs {
            eprintln!("   dir {:?} kink {} bend {} path {:?}", s.dir, s.kink, s.bend, s.path);
        }
    }
    let out = route(&board, &exact_cfg()).expect("route");
    for t in out
        .edit
        .new_tracks
        .iter()
        .filter(|t| t.start.dist(probe()) < 1_500_000.0 || t.end.dist(probe()) < 1_500_000.0)
    {
        eprintln!("TRACK net {:?} {:?} -> {:?}", t.net, t.start, t.end);
    }
}

#[test]
fn lattice_aligns_pad_rows_and_columns() {
    // Parts on a 5 mm placement grid: a 0.5 mm lattice puts every pad *row* on a lattice
    // line (straight E/W approaches), the minimum 0.45 mm pitch would not.
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let n: Vec<_> = (0..4).map(|i| b.net(&format!("N{i}"))).collect();
    for k in 0..6i64 {
        b.smd2(
            &format!("R{k}"),
            pt10(50 + k * 50, 50 + (k % 3) * 50),
            0.0,
            n[(k % 4) as usize],
            n[((k + 1) % 4) as usize],
        );
    }
    let board = b.build();
    let (pitch, origin) = choose_lattice(&board, board.outline.bbox().expect("outline"), None);
    assert_eq!(pitch, 500_000);
    for p in board.pad_ids() {
        let c = board.pad_position(p) - origin;
        assert_eq!(c.y.rem_euclid(pitch), 0, "pad {p:?} row off lattice");
    }
    // An explicit pitch is respected.
    assert_eq!(
        choose_lattice(&board, board.outline.bbox().expect("outline"), Some(450_000)).0,
        450_000
    );
}

/// Direction changes at vertices where exactly two same-net tracks of one layer meet.
fn count_bends(tracks: &[ferroute_board::Track]) -> usize {
    use std::collections::BTreeMap;
    let mut at: BTreeMap<(u32, u8, ferroute_geom::Point), Vec<ferroute_geom::Point>> =
        BTreeMap::new();
    for t in tracks.iter().filter(|t| t.start != t.end) {
        at.entry((t.net.0, t.layer.0, t.start)).or_default().push(t.end - t.start);
        at.entry((t.net.0, t.layer.0, t.end)).or_default().push(t.start - t.end);
    }
    at.values()
        .filter(|v| v.len() == 2)
        .filter(|v| (v[0].x.signum(), v[0].y.signum()) != (-v[1].x.signum(), -v[1].y.signum()))
        .count()
}

#[test]
fn straightening_is_safe_idempotent_and_never_adds_bends() {
    for seed in 0..16 {
        let board = random_board(seed, 14);
        let out = route(&board, &exact_cfg()).expect("route");
        assert_clean_and_complete(&board, &out, false);
        let mut after = board.clone();
        after.apply(&out.edit);
        assert!(ferroute_drc::quality::acute_angles(&after).is_empty(), "seed {seed}");
        // A second pass may only improve further, and must stay legal.
        let again = straighten::straighten(&board, &out.edit);
        assert!(
            count_bends(&again.new_tracks) <= count_bends(&out.edit.new_tracks),
            "seed {seed}: second pass added bends"
        );
        let second = RouteOutcome { edit: again, ..out.clone() };
        assert_clean_and_complete(&board, &second, false);
        // Pad ends stay on their entry axes and every segment stays octilinear.
        for pid in board.pad_ids() {
            let c = board.pad_position(pid);
            let dirs = access::entry_dirs(&board, pid);
            for t in out.edit.new_tracks.iter().filter(|t| t.start == c || t.end == c) {
                let o = if t.start == c { t.end } else { t.start } - c;
                assert!(dirs.contains(&(o.x.signum(), o.y.signum())), "seed {seed}: {o:?}");
            }
        }
        assert!(out.edit.new_tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
    }
}

#[test]
fn off_lattice_pads_get_a_single_straight_run() {
    // Pad rows that match no lattice row: the lattice route needs a break-out dog-leg, the
    // straightened one leaves each pad straight and turns at most twice.
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let n = b.net("N");
    b.smd2("R1", ferroute_geom::Point::new(4_200_000, 5_130_000), 180.0, n, NetId::NONE);
    b.smd2("R2", ferroute_geom::Point::new(20_800_000, 7_730_000), 0.0, n, NetId::NONE);
    let board = b.build();
    let out = route(&board, &exact_cfg()).expect("route");
    assert_clean_and_complete(&board, &out, true);
    assert!(
        count_bends(&out.edit.new_tracks) <= 2,
        "{} bends: {:#?}",
        count_bends(&out.edit.new_tracks),
        out.edit.new_tracks
    );
}

// ---- detour-driven net order -------------------------------------------------------

/// Two parallel nets must cross a wall whose near gap fits one trace; the far gap forces
/// a long detour on the loser.
fn corridor_board() -> (Board, NetId, NetId) {
    use ferroute_geom::{Point, Rect};
    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let a = b.net("A");
    let n = b.net("B");
    b.smd2("R1", pt10(40, 100), 90.0, a, n);
    b.smd2("R2", pt10(260, 100), 90.0, a, n);
    let r = |x0: i64, y0: i64, x1: i64, y1: i64| {
        Rect::new(Point::new(x0 * 100_000, y0 * 100_000), Point::new(x1 * 100_000, y1 * 100_000))
    };
    b.keepout(r(145, 60, 155, 96), true, true);
    b.keepout(r(145, 104, 155, 140), true, true);
    (b.build(), a, n)
}

fn excess_of(board: &Board, out: &RouteOutcome, net: NetId) -> f64 {
    detour::net_detours(board, &out.edit)
        .iter()
        .find(|d| d.net == net)
        .map_or(f64::NAN, detour::NetDetour::excess_nm)
}

#[test]
fn first_nets_get_the_direct_corridor() {
    let (board, a, n) = corridor_board();
    let cfg = RouterConfig { order_rounds: 0, ..exact_cfg() };
    let by_default = route_once(&board, &cfg).expect("route");
    let b_first =
        route_once(&board, &RouterConfig { first: vec![n], ..cfg.clone() }).expect("route");
    let a_first = route_once(&board, &RouterConfig { first: vec![a], ..cfg }).expect("route");
    eprintln!(
        "default A {:.2} B {:.2}; B first A {:.2} B {:.2}; A first A {:.2} B {:.2}",
        excess_of(&board, &by_default, a) / 1e6,
        excess_of(&board, &by_default, n) / 1e6,
        excess_of(&board, &b_first, a) / 1e6,
        excess_of(&board, &b_first, n) / 1e6,
        excess_of(&board, &a_first, a) / 1e6,
        excess_of(&board, &a_first, n) / 1e6,
    );
    assert!(b_first.failed.is_empty() && a_first.failed.is_empty());
    assert!(excess_of(&board, &b_first, n) < 1e6, "B first must be direct");
    assert!(excess_of(&board, &b_first, a) > 2e6, "A must detour when B is first");
    assert!(excess_of(&board, &a_first, a) < 1e6, "A first must be direct");
}

#[test]
fn first_is_deterministic_across_thread_counts() {
    let (board, _, n) = corridor_board();
    let cfg = RouterConfig { first: vec![n], ..exact_cfg() };
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| route(&board, &cfg).expect("route"))
    };
    assert_eq!(run(1).edit, run(4).edit);
}

#[test]
fn order_refinement_never_worse() {
    let (board, _, _) = corridor_board();
    let once = route_once(&board, &exact_cfg()).expect("route");
    let full = route(&board, &exact_cfg()).expect("route");
    let (q0, q1) = (detour::quality(&board, &once), detour::quality(&board, &full));
    eprintln!("once {q0:?} full {q1:?} rounds {}", full.stats.order_rounds_run);
    assert!(q1 <= q0);
    assert_clean_and_complete(&board, &full, true);
    let off = route(
        &board,
        &RouterConfig {
            order_rounds: 0,
            lns: lns::LnsConfig { rounds: 0, ..Default::default() },
            ..exact_cfg()
        },
    )
    .expect("route");
    assert_eq!(off.edit, once.edit);
    assert_eq!(off.stats.order_rounds_run, 0);
}

#[test]
fn chamfer_never_adds_bends_and_stats_match_the_oracle() {
    for seed in 0..16 {
        let board = random_board(seed, 14);
        let out = route(&board, &exact_cfg()).expect("route");
        let mut after = board.clone();
        after.apply(&out.edit);
        let (r, n, s) = (
            ferroute_drc::quality::right_angles(&after).len(),
            ferroute_drc::quality::near_pad_bends(&after).len(),
            ferroute_drc::quality::slivers(&after).len(),
        );
        assert_eq!(out.stats.right_angle_bends, r, "seed {seed}");
        assert_eq!(out.stats.near_pad_bends, n, "seed {seed}");
        assert_eq!(out.stats.slivers, s, "seed {seed}");
        assert!(ferroute_drc::quality::acute_angles(&after).is_empty(), "seed {seed}");
        // The pass is idempotent: running it again never changes the result.
        let again = chamfer::chamfer(&board, &out.edit);
        let mut twice = board;
        twice.apply(&again);
        assert!(ferroute_drc::quality::right_angles(&twice).len() <= r, "seed {seed}");
    }
}

// ---- coordinated rip-up & re-route (LNS) -------------------------------------------

fn no_lns() -> RouterConfig {
    RouterConfig { lns: lns::LnsConfig { rounds: 0, ..lns::LnsConfig::default() }, ..exact_cfg() }
}

#[test]
fn lns_repairs_a_badly_ordered_corridor() {
    // B routed first leaves A with a long detour; the order refinement is disabled, so
    // only the coordinated re-route of {A, B} can recover the direct corridor.
    let (board, _, n) = corridor_board();
    let cfg = RouterConfig { order_rounds: 0, first: vec![n], ..no_lns() };
    let start = route_once(&board, &cfg).expect("route");
    let m0 = lns::measure(&board, &start.edit, &start.failed);
    let better =
        lns::improve(&board, &RouterConfig { lns: lns::LnsConfig::default(), ..cfg }, start)
            .expect("lns");
    let m1 = lns::measure(&board, &better.edit, &better.failed);
    eprintln!(
        "before {m0:?}\nafter {m1:?} stats {} / {}",
        better.stats.lns_rounds_run, better.stats.lns_accepted
    );
    assert!(better.stats.lns_rounds_run > 0);
    assert!(m1.improves_on(&m0), "{m0:?} -> {m1:?}");
    assert!(better.stats.lns_accepted >= 1);
    assert_clean_and_complete(&board, &better, true);
}

#[test]
fn small_boards_get_a_larger_lns_budget() {
    let c = lns::LnsConfig::default();
    let big = (c.rounds, c.patience);
    let small = (c.rounds * c.small_factor, c.patience * c.small_factor);
    assert!(small.0 > big.0 && small.1 > big.1);
    assert_eq!(c.budget(1), small);
    assert_eq!(c.budget(c.small_board), small);
    assert_eq!(c.budget(c.small_board + 1), big);
    // Disabled stays disabled.
    assert_eq!(lns::LnsConfig { rounds: 0, ..c }.budget(1).0, 0);
}

#[test]
fn lns_refreshes_the_topology_counts() {
    // The s-jog, self-overlap and self-loop counts describe the returned copper, not the
    // copper LNS started from.
    let (board, _, n) = corridor_board();
    let cfg = RouterConfig { order_rounds: 0, first: vec![n], ..no_lns() };
    let mut start = route_once(&board, &cfg).expect("route");
    start.stats.s_jogs = 999;
    start.stats.self_overlaps = 999;
    start.stats.self_loops = 999;
    let out = lns::improve(&board, &RouterConfig { lns: lns::LnsConfig::default(), ..cfg }, start)
        .expect("lns");
    let mut after = board;
    after.apply(&out.edit);
    let audit = topology::audit(&after);
    assert_eq!(
        (out.stats.s_jogs, out.stats.self_overlaps, out.stats.self_loops),
        (audit.s_jogs, audit.self_overlaps, audit.self_loops)
    );
}

/// The copper of `out`, sorted (independent of the order it was emitted in).
fn sorted_copper(out: &RouteOutcome) -> String {
    let mut items: Vec<String> = out.edit.new_tracks.iter().map(|t| format!("{t:?}")).collect();
    items.extend(out.edit.new_vias.iter().map(|v| format!("{v:?}")));
    items.extend(out.edit.new_arcs.iter().map(|a| format!("{a:?}")));
    items.sort();
    items.join("\n")
}

#[test]
fn a_neighbourhood_takes_a_better_donor_s_copper() {
    // B first leaves A detouring; LNS recovers the corridor. Grafting {A, B} from that
    // result (the donor) onto the B-first routing reaches the donor's figures.
    let (board, a, n) = corridor_board();
    let cfg = RouterConfig { order_rounds: 0, first: vec![n], ..no_lns() };
    let start = route_once(&board, &cfg).expect("route");
    let donor = lns::improve(
        &board,
        &RouterConfig { lns: lns::LnsConfig::default(), ..cfg },
        start.clone(),
    )
    .expect("lns");
    let figures = |o: &RouteOutcome| {
        lns::Figures::of(&board, &o.edit, &lns::measure(&board, &o.edit, &o.failed))
    };
    let (rival, current) = (figures(&donor), figures(&start));
    assert!(rival.closer_to(&rival, &current), "the donor must be better: {rival:?} {current:?}");
    let rule = lns::Accept::Toward { rival, current };
    let (cur_m, cur_gate) = (
        lns::measure(&board, &start.edit, &start.failed),
        lns::gate(&board, &start.edit).expect("clean start"),
    );
    let got = lns::graft(&board, &start, &cur_m, &cur_gate, &[a, n], &donor, rule, false)
        .expect("grafted");
    assert_eq!(sorted_copper(&got.out), sorted_copper(&donor));
    assert!(figures(&got.out).within(&rival));
    assert!(got.out.failed.is_empty());
    assert_clean_and_complete(&board, &got.out, true);
}

#[test]
fn a_graft_that_shorts_another_net_is_refused() {
    // A's direct copper from the A-first routing would run through the corridor B's
    // direct copper takes in the B-first routing. The completion rule asks the oracle gate
    // first, and the gate refuses the short.
    let (board, a, n) = corridor_board();
    let cfg = RouterConfig { order_rounds: 0, ..no_lns() };
    let b_first =
        route_once(&board, &RouterConfig { first: vec![n], ..cfg.clone() }).expect("route");
    let a_first = route_once(&board, &RouterConfig { first: vec![a], ..cfg }).expect("route");
    assert!(excess_of(&board, &a_first, a) < excess_of(&board, &b_first, a));
    let mut mix = b_first.edit.clone();
    mix.new_tracks.retain(|t| t.net != a);
    mix.new_vias.retain(|v| v.net != a);
    mix.new_tracks.extend(a_first.edit.new_tracks.iter().filter(|t| t.net == a).cloned());
    mix.new_vias.extend(a_first.edit.new_vias.iter().filter(|v| v.net == a).cloned());
    assert!(lns::gate(&board, &mix).is_none(), "the mix must short");
    let (cur_m, cur_gate) = (
        lns::measure(&board, &b_first.edit, &b_first.failed),
        lns::gate(&board, &b_first.edit).expect("clean start"),
    );
    let rule = lns::Accept::Completion;
    assert!(lns::graft(&board, &b_first, &cur_m, &cur_gate, &[a], &a_first, rule, false).is_none());
}

#[test]
fn a_graft_widens_to_the_nets_its_copper_collides_with() {
    // As above, A's copper from the A-first routing shorts B's in the B-first routing.
    // Widened by B, the net its copper collides with, the graft takes both nets' copper.
    let (board, a, n) = corridor_board();
    let cfg = RouterConfig { order_rounds: 0, ..no_lns() };
    let b_first =
        route_once(&board, &RouterConfig { first: vec![n], ..cfg.clone() }).expect("route");
    let a_first = route_once(&board, &RouterConfig { first: vec![a], ..cfg }).expect("route");
    let figures = |o: &RouteOutcome| {
        lns::Figures::of(&board, &o.edit, &lns::measure(&board, &o.edit, &o.failed))
    };
    let (rival, current) = (figures(&a_first), figures(&b_first));
    assert!(rival.closer_to(&rival, &current), "A first must be better: {rival:?} {current:?}");
    let rule = lns::Accept::Toward { rival, current };
    let (cur_m, cur_gate) = (
        lns::measure(&board, &b_first.edit, &b_first.failed),
        lns::gate(&board, &b_first.edit).expect("clean start"),
    );
    let graft =
        |closure| lns::graft(&board, &b_first, &cur_m, &cur_gate, &[a], &a_first, rule, closure);
    assert!(graft(false).is_none(), "A alone shorts B");
    let got = graft(true).expect("widened by B");
    assert_eq!(sorted_copper(&got.out), sorted_copper(&a_first));
    assert_clean_and_complete(&board, &got.out, true);
}

#[test]
fn lns_is_never_worse_and_stays_clean() {
    for seed in 0..10 {
        let board = random_board(seed, 16);
        let base = route(&board, &no_lns()).expect("route");
        let m0 = lns::measure(&board, &base.edit, &base.failed);
        let out = lns::improve(&board, &exact_cfg(), base).expect("lns");
        let m1 = lns::measure(&board, &out.edit, &out.failed);
        assert!(m1 == m0 || m1.improves_on(&m0), "seed {seed}: {m0:?} -> {m1:?}");
        assert_clean_and_complete(&board, &out, false);
        let mut after = board;
        after.apply(&out.edit);
        assert!(ferroute_drc::quality::acute_angles(&after).is_empty(), "seed {seed}");
        assert_eq!(out.stats.slivers, m1.slivers);
        assert_eq!(out.stats.vias, out.edit.new_vias.len());
    }
}

#[test]
fn lns_disabled_changes_nothing() {
    let board = random_board(5, 12);
    let base = route(&board, &no_lns()).expect("route");
    let out = lns::improve(&board, &no_lns(), base.clone()).expect("lns");
    assert_eq!(out.edit, base.edit);
    assert_eq!(out.stats.lns_rounds_run, 0);
}

#[test]
fn lns_is_deterministic_across_thread_counts() {
    let board = random_board(11, 16);
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| route(&board, &exact_cfg()).expect("route"))
    };
    let (a, b) = (run(1), run(4));
    assert_eq!(a.edit, b.edit, "thread count changed the LNS result");
    assert_eq!(a.stats.lns_accepted, b.stats.lns_accepted);
}

/// Part R1 pad 1 (net A) is boxed in on F.Cu by a fixed ring of foreign copper, so the
/// only way out is a via in the pad; R2 (net A) sits clear elsewhere.
fn walled_pad_board() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let a = b.net("A");
    let g = b.net("G");
    b.smd2("R1", pt10(100, 100), 0.0, a, NetId(0));
    b.smd2("R2", pt10(200, 100), 0.0, a, NetId(0));
    // Pad 1 of R1 is centred at (9.2, 10) mm.
    let (x0, x1, y0, y1) = (8_300_000, 10_000_000, 9_200_000, 10_800_000);
    let w = 200_000;
    let o = ferroute_board::Origin::Existing;
    b.track(Point::new(x0, y0), Point::new(x1, y0), w, 0, g, o);
    b.track(Point::new(x1, y0), Point::new(x1, y1), w, 0, g, o);
    b.track(Point::new(x1, y1), Point::new(x0, y1), w, 0, g, o);
    b.track(Point::new(x0, y1), Point::new(x0, y0), w, 0, g, o);
    b.build()
}

#[test]
fn via_in_pad_is_off_by_default_and_the_walled_pad_stays_open() {
    let board = walled_pad_board();
    let out = route(&board, &exact_cfg()).expect("route");
    assert_eq!(out.stats.via_in_pad, 0);
    assert_eq!(out.stats.nets_failed, 1, "{:?}", out.stats);
    assert!(out.edit.new_vias.iter().all(|v| board.via_in_pad(v).is_none()));
}

#[test]
fn via_in_pad_escapes_a_walled_pad_when_enabled() {
    let board = walled_pad_board();
    let cfg = RouterConfig { via_in_pad: true, ..exact_cfg() };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(out.stats.nets_failed, 0, "{:?}", out.stats);
    assert_eq!(out.stats.via_in_pad, 1, "{:?}", out.stats);
    assert_clean_and_complete(&board, &out, true);
    let via = out.edit.new_vias.iter().find(|v| board.via_in_pad(v).is_some()).expect("via");
    let pad = board.via_in_pad(via).expect("pad");
    assert_eq!(via.pos, board.pad_position(pad));
    assert!(board.pad_hull(pad).contains_disk(via.pos, via.diameter / 2));
    let again = route(&board, &cfg).expect("route");
    assert_eq!(out.edit, again.edit, "deterministic");
}

/// Like [`walled_pad_board`], but the boxed-in pad is test pad TP1 (net A).
fn walled_test_pad_board() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let a = b.net("A");
    let g = b.net("G");
    let pad = ferroute_board::builder::PadSpec {
        number: "1".into(),
        local_pos: Point::ORIGIN,
        shape: ferroute_board::PadShape::Circle { diameter: mm(1) },
        drill: None,
        net: a,
    };
    b.footprint("TP1", Point::new(9_200_000, mm(10)), 0.0, ferroute_board::Side::Front, &[pad]);
    b.smd2("R2", pt10(200, 100), 0.0, a, NetId(0));
    let (x0, x1, y0, y1) = (8_300_000, 10_100_000, 9_100_000, 10_900_000);
    let w = 200_000;
    let o = ferroute_board::Origin::Existing;
    b.track(Point::new(x0, y0), Point::new(x1, y0), w, 0, g, o);
    b.track(Point::new(x1, y0), Point::new(x1, y1), w, 0, g, o);
    b.track(Point::new(x1, y1), Point::new(x0, y1), w, 0, g, o);
    b.track(Point::new(x0, y1), Point::new(x0, y0), w, 0, g, o);
    b.build()
}

#[test]
fn a_test_pad_takes_a_via_without_the_via_in_pad_option() {
    let board = walled_test_pad_board();
    let out = route(&board, &exact_cfg()).expect("route");
    assert_eq!(out.stats.nets_failed, 0, "{:?}", out.stats);
    assert_eq!(out.stats.via_in_pad, 0, "a test-pad via needs no filling: {:?}", out.stats);
    assert_clean_and_complete(&board, &out, true);
    let via = out.edit.new_vias.iter().find(|v| board.via_in_pad(v).is_some()).expect("via");
    assert!(board.is_test_pad(board.via_in_pad(via).expect("pad")));
    let off = RouterConfig { via_in_test_pads: false, ..exact_cfg() };
    assert_eq!(route(&board, &off).expect("route").stats.nets_failed, 1);
}

#[test]
fn via_in_pad_is_never_used_on_through_hole_pads() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let a = b.net("A");
    b.header("J1", pt10(50, 100), 0.0, &[a, NetId(0)]);
    b.smd2("R2", pt10(200, 100), 0.0, a, NetId(0));
    let board = b.build();
    let out = route(&board, &RouterConfig { via_in_pad: true, ..exact_cfg() }).expect("route");
    assert!(out.edit.new_vias.iter().all(|v| board.via_in_pad(v).is_none()));
    assert_clean_and_complete(&board, &out, true);
}

/// One layer, three long nets from edge to edge and a shorter one across them all, also from
/// edge to edge: only that one has to give way.
#[test]
fn one_net_across_three_gives_way_to_them() {
    let mut b = BoardBuilder::new(mm(14), mm(30), 1);
    for (k, x) in [4, 7, 10].into_iter().enumerate() {
        let n = b.net(&format!("LONG{k}"));
        b.header(&format!("A{k}"), Point::new(mm(x), mm(1)), 0.0, &[n]);
        b.header(&format!("B{k}"), Point::new(mm(x), mm(29)), 0.0, &[n]);
    }
    let across = b.net("ACROSS");
    b.header("C1", Point::new(mm(1), mm(15)), 0.0, &[across]);
    b.header("C2", Point::new(mm(13), mm(15)), 0.0, &[across]);
    let cfg = RouterConfig { fewest_give_way: true, ..no_lns() };
    let out = route_once(&b.build(), &cfg).expect("route");
    assert_eq!(out.stats.negotiation.ripped_for_legality, 1);
    assert_eq!(out.failed, [across]);
}

// ---- swaps (`negotiate::swap`) ------------------------------------------------------

/// One negotiation of a board with one layer for its traces, with and without swaps. No board
/// counts as small.
fn on_one_layer(board: &Board, swaps: Swaps, deadline: Deadline) -> RouteOutcome {
    route_once(board, &one_layer(swaps, deadline)).expect("route")
}

fn one_layer(swaps: Swaps, deadline: Deadline) -> RouterConfig {
    let layers = Some(ferroute_board::LayerSet::single(ferroute_board::LayerId(0)));
    let mut cfg = RouterConfig { swaps, deadline, layers, ..no_lns() };
    cfg.lns.small_board = 0;
    cfg
}

#[test]
fn swaps_close_connections_a_negotiation_leaves_open() {
    let (mut with, mut without) = (0, 0);
    for seed in 1..=6 {
        let board = random_board(seed, 26);
        let run = |swaps| on_one_layer(&board, swaps, Deadline::never());
        let (a, b) = (run(Swaps::Always), run(Swaps::Off));
        assert_clean_and_complete(&board, &a, false);
        assert_eq!(a.stats.drc_gate_rips, 0);
        let (a, b) = (missing(&board, &a.edit), missing(&board, &b.edit));
        with += a;
        without += b;
    }
    assert!(without > 6 && with * 5 <= without * 4, "{with} open with swaps, {without} without");
}

#[test]
fn swaps_do_not_depend_on_the_number_of_threads() {
    let board = random_board(2, 26);
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| on_one_layer(&board, Swaps::Always, Deadline::never()))
    };
    assert_eq!(run(1).edit, run(4).edit);
}

/// Swaps come in where there is a time limit, and only where the whole board is routed.
#[test]
fn swaps_are_for_runs_with_a_time_limit() {
    let board = random_board(2, 26);
    let run = |swaps, deadline| on_one_layer(&board, swaps, deadline).edit;
    let (with, without) =
        (run(Swaps::Always, Deadline::never()), run(Swaps::Off, Deadline::never()));
    assert_ne!(with, without);
    assert_eq!(run(Swaps::Timed, an_hour()), with);
    assert_eq!(run(Swaps::Timed, Deadline::never()), without);
    // A signal to stop is no time limit.
    assert_eq!(run(Swaps::Timed, Deadline::new(|| false)), without);
    let some = |swaps, deadline| {
        let nets = Some((0..board.nets.len()).map(|n| NetId(n as u32)).collect());
        let cfg = RouterConfig { swaps, nets, deadline, ..no_lns() };
        route_once(&board, &cfg).expect("route").edit
    };
    assert_eq!(some(Swaps::Timed, an_hour()), some(Swaps::Off, Deadline::never()));
    let later = [Swaps::Off, Swaps::Timed, Swaps::Always].map(Swaps::later);
    assert_eq!(later, [Swaps::Off, Swaps::Off, Swaps::Always]);
}

/// A time limit with `micros` left, whenever one looks.
fn left(micros: u64) -> Deadline {
    let left = std::time::Duration::from_micros(micros);
    Deadline::timed(move || left, std::time::Duration::ZERO)
}

fn an_hour() -> Deadline {
    left(3_600_000_000)
}

/// A small board has the time to be routed again in other ways and orders, which ends better.
#[test]
fn small_boards_are_swapped_only_in_haste() {
    let board = random_board(2, 26);
    let run = |swaps, deadline| {
        let mut cfg = one_layer(swaps, deadline);
        cfg.lns.small_board = 1000;
        route_once(&board, &cfg).expect("route").edit
    };
    assert_eq!(run(Swaps::Timed, an_hour()), run(Swaps::Off, Deadline::never()));
    assert_eq!(run(Swaps::Timed, left(2)), run(Swaps::Always, Deadline::never()));
}

/// A negotiation that swaps follow leaves them half of the time, also where they always come in.
#[test]
fn a_negotiation_leaves_time_for_swaps() {
    use std::sync::atomic::{AtomicU64, Ordering};
    let board = random_board(2, 26);
    let run = |swaps| {
        // Every look at the clock takes a second.
        let clock = std::sync::Arc::new(AtomicU64::new(0));
        let left = move || {
            let now = clock.fetch_add(1, Ordering::Relaxed);
            std::time::Duration::from_secs(50_u64.saturating_sub(now))
        };
        let out = on_one_layer(&board, swaps, Deadline::timed(left, std::time::Duration::ZERO));
        out.stats.negotiation.swaps
    };
    assert!(run(Swaps::Timed) > 0);
    assert_eq!(run(Swaps::Always), run(Swaps::Timed));
}

/// Swaps get further than routing the whole board again, in other ways or in another order:
/// that is left out after them. What they leave open goes straight to the windows, and
/// neighbourhoods are tidied only once nothing is open.
#[test]
fn what_swaps_leave_open_goes_to_the_windows() {
    let after_swaps = |seed| {
        let board = random_board(seed, 14);
        let mut cfg = RouterConfig { order_rounds: 2, ..one_layer(Swaps::Timed, an_hour()) };
        let once = route_once(&board, &cfg).expect("route");
        assert!(once.stats.negotiation.swaps > 0 && !once.failed.is_empty());
        let out = route(&board, &cfg).expect("route");
        assert_eq!((out.stats.order_rounds_run, &out.edit), (0, &once.edit));
        cfg.lns.rounds = crate::lns::LnsConfig::default().rounds;
        (cfg.lns.window_rounds, cfg.lns.window_sideways) = (2, 0);
        let windows = crate::window::improve_windows(&board, &cfg, once.clone()).expect("windows");
        (windows, crate::lns::improve(&board, &cfg, once).expect("improve"))
    };
    let (windows, out) = after_swaps(5);
    assert!(!windows.failed.is_empty());
    let result = |r: &RouteOutcome| (r.stats.lns_rounds_run, r.edit.clone());
    assert_eq!(result(&out), result(&windows));
    let (windows, out) = after_swaps(3);
    assert!(windows.failed.is_empty() && out.failed.is_empty());
    assert!(out.stats.lns_rounds_run > windows.stats.lns_rounds_run);
}

/// With a time limit a routing that stays incomplete goes back at once where there are no windows
/// to try (between two stages of the engine); on a small board there is time to tidy it.
#[test]
fn an_incomplete_routing_is_not_tidied_against_the_clock() {
    let board = random_board(5, 14);
    let mut cfg = one_layer(Swaps::Off, an_hour());
    let once = route_once(&board, &cfg).expect("route");
    assert!(!once.failed.is_empty());
    cfg.lns = lns::LnsConfig { rounds: 2, window_rounds: 0, ..lns::LnsConfig::default() };
    let mut rounds = |small_board, deadline| {
        cfg.lns.small_board = small_board;
        cfg.deadline = deadline;
        lns::improve(&board, &cfg, once.clone()).expect("improve").stats.lns_rounds_run
    };
    assert_eq!(rounds(0, an_hour()), 0);
    assert!(rounds(0, Deadline::never()) > 0);
    assert!(rounds(100, an_hour()) > 0);
}

/// A clock that goes on by a microsecond at each look: `of` microseconds, and the looks so far.
pub(crate) fn ticking(of: u64) -> (Deadline, std::sync::Arc<std::sync::atomic::AtomicU64>) {
    use std::sync::atomic::Ordering::Relaxed;
    let looks = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
    let l = looks.clone();
    let left = move || std::time::Duration::from_micros(of.saturating_sub(l.fetch_add(1, Relaxed)));
    (Deadline::timed(left, std::time::Duration::ZERO), looks)
}

/// Rounds that would take all the time there is stop at half of it, and swaps get the rest.
#[test]
fn a_negotiation_with_a_time_limit_leaves_time_for_swaps() {
    let board = random_board(2, 26);
    let open = |swaps, deadline| missing(&board, &on_one_layer(&board, swaps, deadline).edit);
    let without = open(Swaps::Off, Deadline::never());
    assert!(open(Swaps::Timed, ticking(60).0) < without, "{without}");
}

/// A critical net across three others, on one layer: it keeps its way, the others give up one
/// connection each, and no swap takes it back.
#[test]
fn swaps_never_give_up_a_critical_net() {
    let mut b = BoardBuilder::new(mm(14), mm(30), 1);
    for (k, x) in [4, 7, 10].into_iter().enumerate() {
        let n = b.net(&format!("LONG{k}"));
        b.header(&format!("A{k}"), Point::new(mm(x), mm(1)), 0.0, &[n]);
        b.header(&format!("B{k}"), Point::new(mm(x), mm(29)), 0.0, &[n]);
    }
    let across = b.net("CLK");
    b.header("C1", Point::new(mm(1), mm(15)), 0.0, &[across]);
    b.header("C2", Point::new(mm(13), mm(15)), 0.0, &[across]);
    let mut board = b.build();
    board.nets[across.idx()].constraints.priority = Some(1);
    let cfg = RouterConfig { swaps: Swaps::Always, ..no_lns() };
    let out = route_once(&board, &cfg).expect("route");
    assert_eq!(out.failed.len(), 3, "{:?}", out.failed);
    assert!(!out.failed.contains(&across));
}

// ---- region-window re-route of open connections -------------------------------------

fn missing(board: &Board, edit: &ferroute_board::BoardEdit) -> usize {
    let mut after = board.clone();
    after.apply(edit);
    check(&after, &DrcConfig::default()).connectivity.connections_missing
}

/// A weak first pass (few negotiation iterations) that leaves connections open.
fn weak_start(seed: u64) -> (Board, RouterConfig, RouteOutcome) {
    let board = random_board(seed, 24);
    let base = RouterConfig { max_iterations: 4, ..no_lns() };
    let start = route(&board, &base).expect("route");
    let cfg = RouterConfig { lns: lns::LnsConfig::default(), ..base };
    (board, cfg, start)
}

#[test]
fn window_reroute_completes_a_connection_only_a_neighbour_rip_up_frees() {
    let (board, cfg, start) = weak_start(28);
    let before = missing(&board, &start.edit);
    assert!(before > 0, "the weak pass must leave connections open");
    let out = window::improve_windows(&board, &cfg, start).expect("windows");
    assert_eq!(missing(&board, &out.edit), 0, "was {before} open");
    assert!(out.failed.is_empty());
    assert!(out.stats.lns_accepted >= 1);
    assert_clean_and_complete(&board, &out, true);
}

/// A wall with one gap, 8 mm away from the open connection and just wide enough for two
/// traces, which another net takes the middle of. No window reaches that trace; it is what a
/// probe of the connection runs into, so it moves aside.
#[test]
fn a_trace_far_away_makes_room_for_the_connection_it_blocks() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 1);
    let (open, other) = (b.net("OPEN"), b.net("OTHER"));
    for (name, x, y, net) in [
        ("A1", 100, 50, open),
        ("A2", 300, 50, open),
        ("B1", 100, 1360, other),
        ("B2", 300, 1360, other),
    ] {
        let y = if y > 1000 { y * 10_000 } else { y * 100_000 };
        let pad = ferroute_board::builder::PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape: ferroute_board::PadShape::Rect { w: 1_000_000, h: 1_000_000 },
            drill: None,
            net,
        };
        let at = Point::new(x * 100_000, y);
        b.footprint(name, at, 0.0, ferroute_board::Side::Front, &[pad]);
    }
    let wall = |y0, y1| Rect::new(Point::new(mm(19), y0), Point::new(mm(21), y1));
    b.keepout(wall(0, mm(13)), true, true).keepout(wall(14_200_000, mm(20)), true, true);
    let board = b.build();
    let only = RouterConfig { nets: Some(vec![other]), ..no_lns() };
    let mut start = route(&board, &only).expect("route");
    assert_eq!(missing(&board, &start.edit), 1);
    start.failed = vec![open];
    // Both when finishing a board and in an ordinary run.
    for window_local in [true, false] {
        let lns = lns::LnsConfig { window_local, ..Default::default() };
        let cfg = RouterConfig { lns, ..no_lns() };
        let out = window::improve_windows(&board, &cfg, start.clone()).expect("windows");
        assert_eq!(missing(&board, &out.edit), 0, "{:?}", out.stats);
        assert_clean_and_complete(&board, &out, true);
    }
}

#[test]
fn window_reroute_never_loses_connections() {
    for seed in 0..6 {
        let (board, cfg, start) = weak_start(seed);
        let before = missing(&board, &start.edit);
        let out = window::improve_windows(&board, &cfg, start).expect("windows");
        assert!(missing(&board, &out.edit) <= before, "seed {seed}");
        assert_clean_and_complete(&board, &out, false);
    }
}

#[test]
fn window_reroute_is_deterministic_across_thread_counts() {
    let (board, cfg, start) = weak_start(28);
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| window::improve_windows(&board, &cfg, start.clone()).expect("windows"))
    };
    let (a, b) = (run(1), run(4));
    assert_eq!(a.edit, b.edit);
    assert_eq!(a.failed, b.failed);
}

/// Windows side by side lose nothing against windows one after another, over all boards, and
/// do not depend on the number of threads.
#[test]
fn windows_side_by_side_close_as_much_as_in_turn() {
    let mut open = [0, 0];
    for seed in 0..6 {
        let (board, cfg, start) = weak_start(seed);
        let run = |window_batch: u32, threads: usize| {
            let lns = lns::LnsConfig { window_local: true, window_batch, ..cfg.lns };
            let cfg = RouterConfig { lns, ..cfg.clone() };
            let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
            pool.install(|| window::improve_windows(&board, &cfg, start.clone()).expect("windows"))
        };
        let (turn, side) = (run(1, 4), run(8, 4));
        if seed < 2 {
            assert_eq!(side.edit, run(8, 1).edit, "seed {seed}");
        }
        assert_clean_and_complete(&board, &side, false);
        assert!(missing(&board, &side.edit) <= missing(&board, &start.edit), "seed {seed}");
        open[0] += missing(&board, &turn.edit);
        open[1] += missing(&board, &side.edit);
    }
    assert!(open[1] <= open[0], "side by side {} open, in turn {}", open[1], open[0]);
}

#[test]
fn window_reroute_is_off_with_zero_rounds() {
    let (board, mut cfg, start) = weak_start(28);
    cfg.lns.window_rounds = 0;
    let out = window::improve_windows(&board, &cfg, start.clone()).expect("windows");
    assert_eq!(out.edit, start.edit);
}

/// INV-RULE-1 backstop: a net whose jobs together (plus its fixed vias) exceed `max_vias`
/// loses its last routes until it fits; nets without a limit are untouched.
#[test]
fn via_limit_backstop_drops_the_last_routes() {
    let mut b = BoardBuilder::new(mm(20), mm(20), 2);
    let (lim, free) = (b.net("LIM"), b.net("FREE"));
    b.via(pt10(20, 20), 600_000, 300_000, lim, ferroute_board::Origin::Existing);
    let mut board = b.build();
    board.nets[lim.idx()].constraints.max_vias = Some(2);
    let via = |net| ferroute_board::Via { net, ..board.vias[0].clone() };
    let mut per_net: Vec<EmittedJob> = vec![
        (lim, Vec::new(), vec![via(lim)], true),
        (free, Vec::new(), vec![via(free), via(free)], true),
        (lim, Vec::new(), vec![via(lim)], true),
    ];
    // 1 fixed + 1 + 1 = 3 > 2: the last LIM job gives way.
    assert_eq!(enforce_via_limits(&board, &mut per_net), vec![lim]);
    assert!(per_net[0].3 && per_net[1].3 && !per_net[2].3);
    assert!(per_net[2].2.is_empty() && per_net[1].2.len() == 2);
    // Within the limit: nothing changes.
    assert!(enforce_via_limits(&board, &mut per_net).is_empty());
}

#[test]
fn high_speed_detours_are_recognised() {
    use crate::negotiate::is_detour;
    let grid = crate::grid::Grid::covering(
        ferroute_geom::Rect::new(Point::new(0, 0), Point::new(mm(30), mm(30))),
        1_000_000,
        vec![ferroute_board::LayerId(0)],
    );
    let line = |pts: &[(u32, u32)]| -> Vec<u32> {
        let mut out = Vec::new();
        for w in pts.windows(2) {
            let ((i0, j0), (i1, j1)) = (w[0], w[1]);
            let n = i0.abs_diff(i1).max(j0.abs_diff(j1));
            for k in 0..=n {
                let f = |a: u32, b: u32| {
                    if b >= a { a + k * (b - a) / n.max(1) } else { a - k * (a - b) / n.max(1) }
                };
                let node = grid.idx(f(i0, i1), f(j0, j1), 0);
                if out.last() != Some(&node) {
                    out.push(node);
                }
            }
        }
        out
    };
    // 10 mm straight: fine. A 1 mm span reached by a 41 mm hairpin: a detour.
    assert!(!is_detour(&grid, &line(&[(0, 0), (10, 0)])));
    assert!(is_detour(&grid, &line(&[(0, 0), (0, 20), (1, 20), (1, 0)])));
    // Twice the span plus 3 mm is still accepted: 4 mm span, 11 mm path.
    assert!(!is_detour(&grid, &line(&[(0, 0), (0, 3), (4, 3), (4, 0), (4, 0)])));
}

#[test]
fn a_refused_candidate_is_skipped_and_an_accepted_one_is_unchanged() {
    let board = random_board(3, 24);
    let cfg = exact_cfg();
    let prep = prepare(&board, &cfg).expect("prepare");
    let plain = route_prepared(&prep, &cfg).expect("route");
    let seen = std::sync::Mutex::new(Vec::new());
    let kept = route_prepared_if(&prep, &cfg, &|_, failed| {
        seen.lock().expect("lock").push(failed.to_vec());
        true
    })
    .expect("route")
    .expect("viable");
    assert_eq!(kept.edit, plain.edit);
    assert_eq!(kept.failed, plain.failed);
    // The test sees the failed nets the outcome reports (the polish never changes them).
    assert_eq!(*seen.lock().expect("lock"), vec![plain.failed]);
    assert!(route_prepared_if(&prep, &cfg, &|_, _| false).expect("route").is_none());
}

/// A QFN-24-like part whose 2.2 mm GND centre pad is boxed in by signal pins, and a GND
/// resistor pad beside it on a 2-layer board.
fn exposed_pad_board() -> Board {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::{PadShape, Side};
    let mut b = BoardBuilder::new(mm(30), mm(30), 2);
    let gnd = b.net("GND");
    let rect = |w, h| PadShape::Rect { w, h };
    let mut pads = vec![PadSpec {
        number: "25".into(),
        local_pos: Point::ORIGIN,
        shape: rect(2_200_000, 2_200_000),
        drill: None,
        net: gnd,
    }];
    for k in 0..6 {
        let t = -1_250_000 + 500_000 * k;
        for (at, shape) in [
            (Point::new(-1_900_000, t), rect(800_000, 250_000)),
            (Point::new(1_900_000, t), rect(800_000, 250_000)),
            (Point::new(t, -1_900_000), rect(250_000, 800_000)),
            (Point::new(t, 1_900_000), rect(250_000, 800_000)),
        ] {
            let net = b.net(&format!("P{}", pads.len()));
            pads.push(PadSpec {
                number: pads.len().to_string(),
                local_pos: at,
                shape,
                drill: None,
                net,
            });
        }
    }
    b.footprint("U1", Point::new(mm(12), mm(15)), 0.0, Side::Front, &pads);
    b.smd2("R1", Point::new(mm(20), mm(15)), 0.0, gnd, NetId::NONE);
    b.build()
}

#[test]
fn an_exposed_pad_gets_a_via_inside_it_by_default_in_both_cores() {
    let board = exposed_pad_board();
    let ep = board.pad_ids().next().unwrap_or(PadId(0));
    assert!(board.is_exposed_pad(ep));
    for core in [Core::Lattice, Core::Topo] {
        let on = RouterConfig { core, accel: Accel::Cpu, ..RouterConfig::default() };
        let off = RouterConfig { via_in_exposed_pads: false, ..on.clone() };
        let out = route(&board, &on).expect("route");
        assert!(out.failed.is_empty(), "{core:?}: {:?}", out.failed);
        let mut after = board.clone();
        after.apply(&out.edit);
        assert_eq!(out.edit.new_vias.iter().filter(|v| after.via_in_pad(v) == Some(ep)).count(), 1);
        let rep = check(&after, &DrcConfig::default());
        assert_eq!(rep.introduced().count(), 0, "{core:?}");
        assert!(!route(&board, &off).expect("route").failed.is_empty(), "{core:?}");
    }
}

/// The only way leads through a gap whose legal centre lines all lie between two rows of the
/// lattice: the windows of that connection use one twice as fine.
#[test]
fn a_gap_between_two_rows_is_passed_on_half_the_pitch() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let (a, wall) = (b.net("A"), b.net("WALL"));
    b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, NetId::NONE, a);
    b.smd2("R2", Point::new(mm(25), mm(10)), 0.0, a, NetId::NONE);
    let mut board = b.build();
    let r = &board.rules.classes[0];
    let (width, clearance) = (r.track_width, r.clearance);
    let gap = mm(10) + (width + clearance) * 11 / 2;
    // From one track's centre line to the other's: 0.05 mm more than the trace needs.
    let half = width + clearance + 25_000;
    for (from, to) in [(-mm(1), gap - half), (gap + half, mm(21))] {
        board.tracks.push(ferroute_board::Track {
            start: Point::new(mm(15), from.max(700_000)),
            end: Point::new(mm(15), to.min(mm(20) - 700_000)),
            width,
            layer: ferroute_board::LayerId(0),
            net: wall,
            locked: true,
            origin: ferroute_board::Origin::Existing,
        });
    }
    let cfg = RouterConfig { pitch: Some(width + clearance), ..RouterConfig::default() };
    let no_windows = lns::LnsConfig { window_rounds: 0, ..cfg.lns };
    let coarse = route(&board, &RouterConfig { lns: no_windows, ..cfg.clone() }).expect("routes");
    assert_eq!(coarse.failed, [a], "the lattice passes the gap by itself");
    let out = route(&board, &cfg).expect("routes");
    assert_eq!(out.failed, []);
    let mut done = board.clone();
    done.apply(&out.edit);
    let rep = ferroute_drc::check(&done, &ferroute_drc::DrcConfig::default());
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    assert!(out.edit.new_tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
}

/// A custom rule lets copper come nearer to one part's pads than the net classes ask for: a
/// trace may use that room, and only beside that part.
#[test]
fn a_rule_that_asks_for_less_beside_a_part_is_used() {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::custom::{Cond, ConstraintKind, CustomRule, Limits, RuleSide, Severity};
    use ferroute_board::{PadShape, Side};
    let board = |allowed: &str| {
        let mut b = BoardBuilder::new(mm(30), mm(20), 1);
        let (a, w1, w2) = (b.net("A"), b.net("W1"), b.net("W2"));
        b.rules_mut().classes[0].clearance = 300_000;
        let width = b.rules_mut().classes[0].track_width;
        b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, NetId::NONE, a);
        b.smd2("R2", Point::new(mm(25), mm(10)), 0.0, a, NetId::NONE);
        // Two pads from edge to edge, with room for the trace and 0.2 mm on each side.
        let h = mm(10) - width / 2 - 200_000;
        let shape = PadShape::Rect { w: mm(1), h };
        let pad = |n: &str, y, net| PadSpec {
            number: n.into(),
            local_pos: Point::new(0, y),
            shape: shape.clone(),
            drill: None,
            net,
        };
        let y = mm(10) - h / 2;
        let pads = [pad("1", -y, w1), pad("2", y, w2)];
        b.footprint("U1", Point::new(mm(15), mm(10)), 0.0, Side::Front, &pads);
        let mut board = b.build();
        board.rules.edge_clearance = 0;
        let nearer = Limits { min: Some(150_000), ..Limits::default() };
        board.rules.custom.push(CustomRule {
            name: "fine pitch".into(),
            condition: Cond::MemberOfFootprint { side: RuleSide::A, pattern: allowed.into() },
            layer: None,
            constraints: vec![(ConstraintKind::Clearance, nearer)],
            severity: Severity::Error,
        });
        (board, a)
    };
    let (narrow, a) = board("U2");
    let out = route(&narrow, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, [a], "the rule is about another part");
    let (open, _) = board("U*");
    let out = route(&open, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, []);
    let mut done = open;
    done.apply(&out.edit);
    let rep = ferroute_drc::check(&done, &ferroute_drc::DrcConfig::default());
    assert!(rep.violations.iter().all(|v| !v.introduced), "{:#?}", rep.violations);
}

/// A pad boxed in by the copper of another net: a trace out of the middle of its east side is
/// too near the end of a wall there, one `room` further up is not.
fn board_with_a_wall_beside_the_middle(wall_end: ferroute_geom::Coord) -> (Board, NetId) {
    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let (a, wall) = (b.net("A"), b.net("WALL"));
    b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, NetId::NONE, a);
    b.smd2("R2", Point::new(mm(25), mm(10)), 0.0, a, NetId::NONE);
    let mut board = b.build();
    let at = Point::new;
    let walls = [
        (at(5_000_000, 9_050_000), at(6_800_000, 9_050_000)),
        (at(6_800_000, 9_050_000), at(6_800_000, wall_end)),
        (at(5_000_000, 10_950_000), at(6_100_000, 10_950_000)),
    ];
    for (start, end) in walls {
        board.tracks.push(ferroute_board::Track {
            start,
            end,
            width: board.rules.classes[0].track_width,
            layer: ferroute_board::LayerId(0),
            net: wall,
            locked: true,
            origin: ferroute_board::Origin::Existing,
        });
    }
    (board, a)
}

/// Whether some new trace crosses the east side of R1's pad off its middle.
fn leaves_beside_the_middle(board: &Board, out: &RouteOutcome) -> bool {
    let pad = board.pad_ids().nth(1).expect("R1 has two pads");
    let (c, east) = (board.pad_position(pad), board.pad_hull(pad).bbox().max.x);
    out.edit.new_tracks.iter().any(|t| {
        let (lo, hi) = (t.start.x.min(t.end.x), t.start.x.max(t.end.x));
        lo <= east && hi > east && (t.start.y != c.y || t.end.y != c.y)
    })
}

#[test]
fn a_pad_that_cannot_be_left_in_the_middle_is_left_beside_it() {
    let (board, _) = board_with_a_wall_beside_the_middle(9_800_000);
    let out = route(&board, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, []);
    assert!(leaves_beside_the_middle(&board, &out), "{:#?}", out.edit.new_tracks);
    let c = board.pad_position(board.pad_ids().nth(1).expect("R1 has two pads"));
    assert!(out.edit.new_tracks.iter().any(|t| t.start == c || t.end == c), "ends at the centre");
    assert!(out.edit.new_tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
    assert_clean_and_complete(&board, &out, false);
}

#[test]
fn a_pad_that_can_be_left_in_the_middle_is() {
    let (board, _) = board_with_a_wall_beside_the_middle(9_300_000);
    let out = route(&board, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, []);
    assert!(!leaves_beside_the_middle(&board, &out), "{:#?}", out.edit.new_tracks);
}

#[test]
fn windows_go_a_long_way_round_big_copper() {
    // The locked wall between the two pads ends 24 mm away from them.
    let mut b = BoardBuilder::new(mm(60), mm(40), 1);
    let (a, wall) = (b.net("A"), b.net("WALL"));
    b.smd2("R1", Point::new(mm(26), mm(10)), 0.0, NetId::NONE, a);
    b.smd2("R2", Point::new(mm(34), mm(10)), 0.0, a, NetId::NONE);
    let mut board = b.build();
    board.tracks.push(ferroute_board::Track {
        start: Point::new(mm(30), 0),
        end: Point::new(mm(30), mm(34)),
        width: board.rules.classes[0].track_width,
        layer: ferroute_board::LayerId(0),
        net: wall,
        locked: true,
        origin: ferroute_board::Origin::Existing,
    });
    let open = RouteOutcome { failed: vec![a], ..RouteOutcome::default() };
    let lns = LnsConfig { window_local: true, ..LnsConfig::default() };
    let cfg = RouterConfig { lns, ..RouterConfig::default() };
    let out = crate::window::improve_windows(&board, &cfg, open).expect("routes");
    assert_eq!(out.failed, []);
    assert_clean_and_complete(&board, &out, false);
}

/// A fine-pitch pad `shift` off which a trace keeps its clearance to the locked trace beside
/// it, with that trace on the other side.
fn board_with_copper_near_the_centre(shift: ferroute_geom::Coord) -> (Board, Point) {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::{PadShape, Side};

    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let (a, wall) = (b.net("A"), b.net("WALL"));
    let class = &b.rules_mut().classes[0];
    let (width, clearance) = (class.track_width, class.clearance);
    let centre = Point::new(mm(5), mm(10));
    let pad = PadSpec {
        number: "1".into(),
        local_pos: Point::ORIGIN,
        shape: PadShape::Rect { w: mm(1), h: width + 2 * shift },
        drill: None,
        net: a,
    };
    b.footprint("U1", centre, 0.0, Side::Front, &[pad]);
    b.smd2("R2", Point::new(mm(25), mm(10)), 0.0, a, NetId::NONE);
    let mut board = b.build();
    // Nearer than the pad's own clearance allows, as in a part's own row of pins.
    let y = centre.y - width - clearance + shift - 10_000;
    board.tracks.push(ferroute_board::Track {
        start: Point::new(0, y),
        end: Point::new(mm(12), y),
        width,
        layer: ferroute_board::LayerId(0),
        net: wall,
        locked: true,
        origin: ferroute_board::Origin::Existing,
    });
    (board, centre)
}

#[test]
fn a_trace_ends_off_the_centre_where_the_centre_is_too_near_other_copper() {
    let (board, centre) = board_with_copper_near_the_centre(100_000);
    let out = route(&board, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, []);
    let pad = board.pad_hull(board.pad_ids().next().expect("a pad"));
    let end = |p: Point| pad.contains_disk(p, 0);
    let ends: Vec<Point> =
        out.edit.new_tracks.iter().flat_map(|t| [t.start, t.end]).filter(|&p| end(p)).collect();
    assert_eq!(ends.len(), 1, "{:#?}", out.edit.new_tracks);
    assert!(ends[0] != centre && (ends[0] - centre).norm2() < 200_000 * 200_000, "{ends:?}");
    assert!(out.edit.new_tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
    let mut done = board;
    done.apply(&out.edit);
    let rep = ferroute_drc::check(&done, &ferroute_drc::DrcConfig::default());
    assert!(rep.violations.iter().all(|v| !v.introduced), "{:#?}", rep.violations);
    assert!(rep.connectivity.unconnected.is_empty());
}

#[test]
fn a_trace_ends_at_the_centre_where_that_is_legal() {
    let (board, centre) = board_with_copper_near_the_centre(0);
    let out = route(&board, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, []);
    assert!(out.edit.new_tracks.iter().any(|t| t.start == centre || t.end == centre));
}

#[test]
fn windows_leave_last_resorts_until_the_others_are_done() {
    // Both connections are open and only one trace fits through the gap in the wall. A comes
    // first in the queue, but its pad cannot be left in the middle; B needs half the pitch only.
    let (bare, _) = board_with_a_wall_beside_the_middle(9_800_000);
    let bbox = bare.outline.bbox().expect("an outline");
    let (pitch, origin) = crate::choose_lattice(&bare, bbox, None);
    let mut b = BoardBuilder::new(mm(30), mm(20), 1);
    let (a, wall) = (b.net("A"), b.net("WALL"));
    b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, NetId::NONE, a);
    b.smd2("R2", Point::new(mm(25), mm(10)), 0.0, a, NetId::NONE);
    // On the same lattice as the pads of A.
    let below = mm(10) + 9 * pitch;
    let other = b.net("B");
    b.smd2("R3", Point::new(mm(5), below), 0.0, NetId::NONE, other);
    b.smd2("R4", Point::new(mm(25), below), 0.0, other, NetId::NONE);
    let mut board = b.build();
    board.tracks.clone_from(&bare.tracks);
    let class = &board.rules.classes[0];
    let (width, clearance) = (class.track_width, class.clearance);
    let row = origin.y + (mm(12) - origin.y) / pitch * pitch + pitch / 2;
    let off = width + clearance + 30_000;
    for (y0, y1) in [(0, row - off), (row + off, mm(20))] {
        board.tracks.push(ferroute_board::Track {
            start: Point::new(mm(17), y0),
            end: Point::new(mm(17), y1),
            width,
            layer: ferroute_board::LayerId(0),
            net: wall,
            locked: true,
            origin: ferroute_board::Origin::Existing,
        });
    }
    let nothing = RouteOutcome { failed: vec![a, other], ..RouteOutcome::default() };
    for window_batch in [1, 8] {
        let lns = LnsConfig { window_local: true, window_batch, ..LnsConfig::default() };
        let cfg = RouterConfig { lns, ..RouterConfig::default() };
        let out = crate::window::improve_windows(&board, &cfg, nothing.clone()).expect("routes");
        assert_eq!(out.failed, [a], "windows of {window_batch}");
    }
}

#[test]
fn a_via_with_a_hair_of_room_is_found() {
    // The only place for a via on the whole board is a strip 60 µm wide, a quarter of a pitch
    // off the lattice; a wall on the front keeps the trace from going without one.
    let parts = || {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (a, wall) = (b.net("A"), b.net("WALL"));
        b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, NetId::NONE, a);
        b.header("J1", Point::new(mm(25), mm(10)), 0.0, &[a]);
        (b, wall)
    };
    let (mut b, wall) = parts();
    let rules = b.rules_mut().clone();
    let class = &rules.classes[0];
    let (via, width) = (class.via_diameter, class.track_width);
    let bare = parts().0.build();
    let (pitch, origin) =
        crate::choose_lattice(&bare, bare.outline.bbox().expect("an outline"), None);
    let strip = origin.x + (mm(9) - origin.x) / pitch * pitch + pitch / 4;
    let (left, right) = (strip - via / 2 - 30_000, strip + via / 2 + 30_000);
    for (x0, x1) in [(0, left), (right, mm(30))] {
        b.keepout(ferroute_geom::Rect::new(Point::new(x0, 0), Point::new(x1, mm(20))), false, true);
    }
    let mut board = b.build();
    board.tracks.push(ferroute_board::Track {
        start: Point::new(mm(15), 0),
        end: Point::new(mm(15), mm(20)),
        width,
        layer: ferroute_board::LayerId(0),
        net: wall,
        locked: true,
        origin: ferroute_board::Origin::Existing,
    });
    let out = route(&board, &RouterConfig::default()).expect("routes");
    assert_eq!(out.failed, []);
    assert_eq!(out.edit.new_vias.len(), 1);
    assert_clean_and_complete(&board, &out, false);
}

/// Two pads on one line of the lattice and a wall between them, open only midway between two
/// lines. A lattice twice as fine has a line there; it starts at the same places and its vias,
/// bends and search windows keep their lengths.
#[test]
fn a_finer_lattice_has_lines_between_the_usual_ones() {
    let mut b = BoardBuilder::new(mm(20), mm(10), 1);
    let (sig, wall) = (b.net("SIG"), b.net("WALL"));
    b.header("J1", pt10(40, 50), 0.0, &[sig]);
    b.header("J2", pt10(160, 50), 0.0, &[sig]);
    let rules = BoardBuilder::new(mm(20), mm(10), 1).build().rules;
    let class = &rules.classes[0];
    let pitch = default_pitch(&rules);
    let room = class.track_width / 2 + class.clearance + 20_000;
    for (side, end) in [(-1, mm(0) + 500_000), (1, mm(10) - 500_000)] {
        let gap = mm(5) + pitch / 2 + side * (room + class.track_width / 2);
        let (from, to) = (Point::new(mm(10), gap), Point::new(mm(10), end));
        b.track(from, to, class.track_width, 0, wall, ferroute_board::Origin::Existing);
    }
    let board = b.build();
    let cfg = |finer| RouterConfig { finer: Some(finer), pitch: Some(pitch), ..no_lns() };
    let run = |finer| route_once(&board, &cfg(finer)).expect("route");
    let (usual, fine) = (run(1), run(2));
    assert_eq!((usual.failed.len(), fine.failed.len()), (1, 0));
    assert_eq!((usual.stats.pitch, fine.stats.pitch), (pitch, pitch));
    assert!(fine.stats.grid.0 >= 2 * usual.stats.grid.0 - 1, "{:?}", fine.stats.grid);
}
