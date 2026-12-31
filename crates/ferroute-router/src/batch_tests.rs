// SPDX-License-Identifier: AGPL-3.0-only
//! Batched sweep search: field equality with Dijkstra, deterministic backtrace, thread-count
//! independence, DRC-clean routing and the default-off guarantee.

use crate::batch::{
    BatchConfig, Graph, INF, NA, backtrace, build, dijkstra_field, quantise, sweep_field,
    sweep_field_pruned,
};
use crate::grid::{Grid, NodeIdx};
use crate::legality::{BLOCKED, ClassLegality, FREE};
use crate::search::{Costs, Ctx, Endpoint, IBox, TargetInfo, ball};
use crate::vspan::ViaModel;
use crate::{Accel, RouterConfig, route};
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{Board, LayerId, NetId};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::rng::Rng;
use ferroute_geom::{Dir8, Point, Rect};
use proptest::prelude::*;
use proptest::test_runner::RngSeed;

/// Random search instance: grid tables plus sources / targets / keep-outs.
struct Instance {
    grid: Grid,
    leg: ClassLegality,
    occ: Vec<u16>,
    nb: Vec<u16>,
    sextra: Vec<u16>,
    via_nb: Vec<u16>,
    via_occ: Vec<u16>,
    hole: Vec<u16>,
    hist: Vec<f32>,
    own_nodes: rustc_hash::FxHashSet<NodeIdx>,
    own_edges: rustc_hash::FxHashSet<(NodeIdx, NodeIdx)>,
    layer_mul: Vec<f32>,
    costs: Costs,
    pres: f32,
    region: IBox,
    sources: Vec<Endpoint>,
    targets: Vec<(NodeIdx, TargetInfo)>,
    no_via: bool,
}

const NET: NetId = NetId(3);

fn heading(r: &mut Rng) -> Option<Dir8> {
    let k = usize::try_from(r.below(10)).unwrap_or(0);
    Dir8::ALL.get(k).copied()
}

#[allow(clippy::cast_possible_truncation)]
fn instance(seed: u64) -> Instance {
    let mut r = Rng::new(seed);
    let nx = 4 + r.below(9) as u32;
    let ny = 4 + r.below(9) as u32;
    let nl = 1 + r.below(3) as u32;
    let grid = Grid::covering(
        Rect::new(Point::new(0, 0), Point::new(i64::from(nx - 1) * 1000, i64::from(ny - 1) * 1000)),
        1_000,
        (0..nl).map(|l| LayerId(u8::try_from(l).unwrap_or(0))).collect(),
    );
    let len = grid.len();
    let state = |r: &mut Rng, p: u64| match r.below(100) {
        x if x < p => BLOCKED,
        x if x < p + 3 => crate::legality::only(NetId(9)),
        x if x < p + 6 => crate::legality::only(NET),
        _ => FREE,
    };
    let leg = ClassLegality {
        node: (0..len).map(|_| state(&mut r, 12)).collect(),
        edge: (0..len * 4).map(|_| state(&mut r, 8)).collect(),
        via: (0..grid.plane()).map(|_| state(&mut r, 20)).collect(),
        via_span: Vec::new(),
    };
    let small = |r: &mut Rng, n: usize| -> Vec<u16> {
        (0..n).map(|_| if r.below(4) == 0 { r.below(3) as u16 } else { 0 }).collect()
    };
    let occ = small(&mut r, len);
    let nb = small(&mut r, len);
    let sextra = small(&mut r, len);
    let via_nb = small(&mut r, len);
    let via_occ = small(&mut r, len);
    let hole = small(&mut r, grid.plane());
    let hist: Vec<f32> = (0..len).map(|_| (r.below(8) as f32) * 0.25).collect();
    let costs = Costs {
        via: 1.0 + r.below(12) as f32,
        bend45: r.below(4) as f32 * 0.15,
        bend90: 0.5 + r.below(4) as f32 * 0.5,
        via_turn: r.below(3) as f32,
        kink: 5.0,
        pad_via: 1.0,
    };
    let node = |r: &mut Rng| {
        grid.idx(
            r.below(u64::from(nx)) as u32,
            r.below(u64::from(ny)) as u32,
            r.below(u64::from(nl)) as u32,
        )
    };
    let sources = (0..1 + r.below(3))
        .map(|_| Endpoint {
            node: node(&mut r),
            heading: heading(&mut r),
            forbid: if r.below(3) == 0 { r.below(256) as u8 } else { 0 },
            cost: r.below(4) as f32 * 0.7,
        })
        .collect();
    let targets = (0..1 + r.below(3))
        .map(|_| (node(&mut r), TargetInfo { heading: heading(&mut r), cost: r.below(3) as f32 }))
        .collect();
    let own_nodes = (0..r.below(3)).map(|_| node(&mut r)).collect();
    let own_edges = (0..r.below(3))
        .filter_map(|_| {
            let a = node(&mut r);
            let b = grid.step(a, Dir8::ALL[r.below(8) as usize])?;
            Some((a.min(b), a.max(b)))
        })
        .collect();
    let layer_mul = (0..nl)
        .map(|_| match r.below(6) {
            0 => f32::INFINITY,
            1 => 1.5,
            _ => 1.0,
        })
        .collect();
    let (i0, j0) = (r.below(2) as u32, r.below(2) as u32);
    let region = (i0, j0, nx - 1 - r.below(2) as u32, ny - 1 - r.below(2) as u32);
    Instance {
        grid,
        leg,
        occ,
        nb,
        sextra,
        via_nb,
        via_occ,
        hole,
        hist,
        own_nodes,
        own_edges,
        layer_mul,
        costs,
        pres: r.below(5) as f32 * 0.6,
        region,
        sources,
        targets,
        no_via: r.below(8) == 0,
    }
}

struct Offsets {
    rings: crate::plan::Rings,
    holes: Vec<(i32, i32)>,
    vm: ViaModel,
}

fn offsets() -> Offsets {
    let rings = crate::plan::Rings {
        track: ball(1),
        track_via: ball(0),
        via_track: ball(1),
        via: ball(1),
        beside_track: 1,
        beside_via: 2,
    };
    Offsets { rings, holes: ball(0), vm: ViaModel::through_only() }
}

fn ctx<'a>(x: &'a Instance, o: &'a Offsets) -> Ctx<'a> {
    Ctx {
        grid: &x.grid,
        leg: &x.leg,
        occ: &x.occ,
        nb: &x.nb,
        sextra: &x.sextra,
        via_nb: &x.via_nb,
        via_occ: &x.via_occ,
        own_nodes: &x.own_nodes,
        own_edges: &x.own_edges,
        hole_nb: &x.hole,
        apart: &[],
        hist: &x.hist,
        pres_fac: x.pres,
        costs: x.costs,
        net: NET,
        region: x.region,
        rings: &o.rings,
        holes: &o.holes,
        vm: &o.vm,
        pour: None,
        near: None,
        lean: &[],
        via_gap: 3,
        layer_mul: &x.layer_mul,
        hist_scale: 1.0,
        no_via: x.no_via,
        free_only: false,
        ahead: None,
    }
}

fn graph(seed: u64) -> (Instance, Graph) {
    let x = instance(seed);
    let o = offsets();
    let g = build(&ctx(&x, &o), &x.sources, &x.targets).expect("through-only graph");
    (x, g)
}

/// Cheapest terminal total of a field (`INF` if none).
fn optimum(g: &Graph, d: &[u64]) -> u64 {
    let mut best = g.zero.map_or(INF, |z| z.0);
    for (s, &v) in d.iter().enumerate() {
        if v != INF
            && let Some(e) = g.terminal_cost(s)
        {
            best = best.min(v + e);
        }
    }
    best
}

/// Checks that `path` is a lattice walk from a source to a target.
fn assert_walk(x: &Instance, path: &[NodeIdx]) {
    assert!(x.sources.iter().any(|s| s.node == path[0]), "starts at a source");
    let end = path[path.len() - 1];
    assert!(x.targets.iter().any(|t| t.0 == end), "ends at a target");
    for w in path.windows(2) {
        let (a, b) = (x.grid.coords(w[0]), x.grid.coords(w[1]));
        let planar = a.2 == b.2 && a.0.abs_diff(b.0) <= 1 && a.1.abs_diff(b.1) <= 1 && a != b;
        let via = a.2 != b.2 && (a.0, a.1) == (b.0, b.1);
        assert!(planar || via, "{a:?} -> {b:?}");
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 512,
        rng_seed: RngSeed::Fixed(0x6761_6d65_7273_7765),
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    /// (a) The GPU-shaped sweep field equals the Dijkstra field (integer costs ⇒ unique
    /// fixed point), and (b) both give the same backtrace.
    #[test]
    fn sweep_field_equals_dijkstra(seed in any::<u64>()) {
        let (x, g) = graph(seed);
        let (sweep, rounds) = sweep_field(&g);
        let dij = dijkstra_field(&g);
        prop_assert!(rounds >= 1);
        prop_assert_eq!(&sweep, &dij);
        let (p1, p2) = (backtrace(&g, &sweep), backtrace(&g, &dij));
        prop_assert_eq!(&p1, &p2);
        // The pruned sweep (what the search runs) keeps every state that can lie on an
        // optimal path exact, so it picks the same terminal and the same backtrace.
        let (pruned, prounds) = sweep_field_pruned(&g);
        prop_assert!(prounds >= 1);
        prop_assert_eq!(backtrace(&g, &pruned), p2);
        let h = g.lower_bounds();
        let cells = (g.w * g.h) as usize;
        let best = optimum(&g, &dij);
        for (s, (&a, &b)) in pruned.iter().zip(&dij).enumerate() {
            prop_assert!(a >= b);
            if b != INF && b.saturating_add(h[(s / NA) % cells]) <= best {
                prop_assert_eq!(a, b, "state {}", s);
            }
        }
        if let Some(p) = p1 {
            assert_walk(&x, &p);
        }
    }
}

/// A goal that a look round it finds boxed in has no way at all, and the look finds most of
/// those that have none.
#[test]
fn a_boxed_in_goal_has_no_way() {
    let o = offsets();
    let (mut found, mut missed) = (0, 0);
    for seed in 0..3000 {
        let mut x = instance(seed);
        // Mostly free, or hardly anything has a way over free nodes.
        let mut r = Rng::new(seed);
        for v in [&mut x.occ, &mut x.via_occ, &mut x.hole] {
            v.iter_mut().for_each(|n| *n *= u16::from(r.below(8) == 0));
        }
        let c = Ctx { free_only: true, ..ctx(&x, &o) };
        let goal = |n: NodeIdx| x.targets.iter().find(|t| t.0 == n).map(|t| t.1);
        let goals = || x.targets.iter().map(|&(n, _)| (n, goal(n).and_then(|t| t.heading)));
        let way = crate::search::astar(&c, &x.sources, &goal, x.region);
        let boxed = crate::search::boxed_in(&c, &x.sources, goals(), 10_000);
        assert!(!boxed || way.is_none(), "seed {seed}: {way:?}");
        assert!(!crate::search::boxed_in(&c, &x.sources, goals(), 0) || boxed);
        found += u32::from(boxed);
        missed += u32::from(!boxed && way.is_none());
    }
    assert!(found > 500 && missed * 2 < found, "{found} found, {missed} missed");
}

#[test]
fn quantise_rounds_half_up_and_saturates() {
    assert_eq!(quantise(0.0), 0);
    assert_eq!(quantise(-1.0), 0);
    assert_eq!(quantise(1.0), 256);
    assert_eq!(quantise(1.0 / 512.0), 1);
    assert_eq!(quantise(1.0 / 1024.0), 0);
    assert_eq!(quantise(std::f32::consts::SQRT_2), 362);
    assert_eq!(quantise(1e30), u32::MAX - 1);
    assert_eq!(quantise(f32::INFINITY), u32::MAX);
    assert_eq!(quantise(f32::NAN), u32::MAX);
}

/// On a free grid the field is the octile metric of the fixed-point costs and the path is
/// a shortest one (no bends needed for a straight run).
#[test]
fn straight_run_on_free_grid() {
    let mut x = instance(7);
    let len = x.grid.len();
    x.leg = ClassLegality {
        node: vec![FREE; len],
        edge: vec![FREE; len * 4],
        via: vec![FREE; x.grid.plane()],
        via_span: Vec::new(),
    };
    for v in [&mut x.occ, &mut x.via_occ, &mut x.via_nb, &mut x.nb, &mut x.sextra] {
        v.iter_mut().for_each(|o| *o = 0);
    }
    x.hist.iter_mut().for_each(|h| *h = 0.0);
    x.own_nodes.clear();
    x.own_edges.clear();
    x.layer_mul.clear();
    x.region = (0, 0, x.grid.nx - 1, x.grid.ny - 1);
    let (a, b) = (x.grid.idx(0, 0, 0), x.grid.idx(3, 0, 0));
    x.sources = vec![Endpoint { node: a, heading: None, forbid: 0, cost: 0.0 }];
    x.targets = vec![(b, TargetInfo { heading: None, cost: 0.0 })];
    let o = offsets();
    let g = build(&ctx(&x, &o), &x.sources, &x.targets).expect("graph");
    let (d, _) = sweep_field(&g);
    let east = Dir8::E.index() * 2;
    let lb = (3 * NA) + east; // node (3, 0, 0) entered heading E
    assert_eq!(d[lb], 3 * 256);
    assert_eq!(backtrace(&g, &d), Some(vec![a, x.grid.idx(1, 0, 0), x.grid.idx(2, 0, 0), b]));
    // Unreachable states stay at INF.
    assert!(d.contains(&INF));
}

/// Random small board (as `tests::random_board`, also with 4 layers).
fn random_board(seed: u64, n: usize, layers: u8) -> Board {
    let mut r = Rng::new(seed);
    let mut b = BoardBuilder::new(mm(40), mm(30), layers);
    let nets: Vec<_> = (0..(n / 2).max(2)).map(|i| b.net(&format!("N{i}"))).collect();
    let mut used = std::collections::BTreeSet::new();
    let mut k = 0;
    while k < n {
        let (cx, cy) = (r.below(7), r.below(5));
        if !used.insert((cx, cy)) {
            continue;
        }
        let pos = pt10(
            50 + i64::try_from(cx).unwrap_or(0) * 50,
            50 + i64::try_from(cy).unwrap_or(0) * 50,
        );
        let rot = if r.below(2) == 0 { 0.0 } else { 90.0 };
        let pick = |r: &mut Rng| nets[usize::try_from(r.below(nets.len() as u64)).unwrap_or(0)];
        let (na, nb) = (pick(&mut r), pick(&mut r));
        b.smd2(&format!("R{k}"), pos, rot, na, nb);
        k += 1;
    }
    b.build()
}

fn batch_cfg(size: u32) -> RouterConfig {
    RouterConfig {
        accel: Accel::Cpu,
        max_iterations: 30,
        batch: Some(BatchConfig { size, margin: 8 }),
        ..RouterConfig::default()
    }
}

/// (c) The batched result does not depend on the rayon thread count.
#[test]
fn batched_routing_is_independent_of_thread_count() {
    for (seed, layers) in [(11u64, 2u8), (12, 4), (13, 2)] {
        let board = random_board(seed, 24, layers);
        let run = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
            pool.install(|| route(&board, &batch_cfg(4)).expect("route"))
        };
        let (a, b) = (run(1), run(4));
        assert_eq!(a.edit, b.edit, "seed {seed}");
        assert_eq!(format!("{:?}", a.stats.negotiation), format!("{:?}", b.stats.negotiation));
        let bs = a.stats.negotiation.batch.expect("batch stats");
        assert!(bs.searches > 0 && bs.rounds_max >= 1 && bs.peak_bytes > 0, "{bs:?}");
    }
}

/// (e) Off by default: no batch statistics (byte identity is checked on the ci suite).
#[test]
fn batch_mode_is_off_by_default() {
    assert_eq!(RouterConfig::default().batch, None);
    let board = random_board(5, 12, 2);
    let out = route(&board, &RouterConfig { accel: Accel::Cpu, ..RouterConfig::default() })
        .expect("route");
    assert!(out.stats.negotiation.batch.is_none());
}

fn prop_cases() -> u32 {
    std::env::var("FERROUTE_PROP_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(200)
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: prop_cases(),
        rng_seed: RngSeed::Fixed(0x6261_7463_6865_6421),
        ..ProptestConfig::default()
    })]

    /// (d) THE router invariant with batched negotiation on: no introduced DRC violation,
    /// no acid trap, no DRC-gate rip.
    #[test]
    fn routing_never_introduces_violations_batched(
        seed in 0u64..1_000_000, n in 2usize..30, four in any::<bool>(), size in 1u32..40
    ) {
        let board = random_board(seed, n, if four { 4 } else { 2 });
        let out = route(&board, &batch_cfg(size)).expect("route");
        let mut after = board;
        after.apply(&out.edit);
        let rep = check(&after, &DrcConfig::default());
        let introduced: Vec<_> = rep.introduced().cloned().collect();
        prop_assert!(introduced.is_empty(), "seed {} n {}: {:#?}", seed, n, introduced);
        let traps = ferroute_drc::quality::acute_angles(&after);
        prop_assert!(traps.is_empty(), "seed {} n {}: acid traps {:?}", seed, n, traps);
        prop_assert_eq!(out.stats.drc_gate_rips, 0);
    }
}
