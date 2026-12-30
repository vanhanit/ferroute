// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use crate::{Accel, RouteOutcome, RouterConfig, splitmix64};
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{LayerId, LayerSet, PadId};
use ferroute_drc::{DrcConfig, check};

fn topo_cfg() -> RouterConfig {
    RouterConfig {
        core: Core::Topo,
        accel: Accel::Cpu,
        max_iterations: 30,
        ..RouterConfig::default()
    }
}

/// Clean (no introduced violation, no acid trap), octilinear, every track end at a pad
/// centre or on other copper of its net.
fn assert_sound(board: &Board, out: &RouteOutcome) -> usize {
    out.edit.check_invariants(board).expect("INV-EDIT-1");
    let mut after = board.clone();
    after.apply(&out.edit);
    let rep = check(&after, &DrcConfig::default());
    let introduced: Vec<_> = rep.introduced().collect();
    assert!(introduced.is_empty(), "introduced violations: {introduced:#?}");
    let traps = ferroute_drc::quality::acute_angles(&after);
    if !traps.is_empty() {
        let at = traps[0].at;
        let near: Vec<_> = out
            .edit
            .new_tracks
            .iter()
            .filter(|t| {
                t.net == traps[0].net
                    && t.layer == traps[0].layer
                    && Hull::capsule(t.start, t.end, 0).clearance_violated(&Hull::disk(at, 0), 2)
            })
            .map(|t| (t.start, t.end, t.layer, t.net))
            .collect();
        let vias: Vec<_> =
            out.edit.new_vias.iter().filter(|v| v.net == traps[0].net).map(|v| v.pos).collect();
        panic!("acid traps {traps:?}\nnet copper {near:?}\nvias {vias:?}\n{:?}", out.stats.topo);
    }
    assert_eq!(out.stats.drc_gate_rips, 0);
    for t in &out.edit.new_tracks {
        assert!((t.end - t.start).is_octilinear(), "non-octilinear {t:?}");
    }
    rep.connectivity.connections_missing
}

/// Random board: `n` two-pin parts on a coarse placement grid with random nets.
pub(crate) fn random_board(seed: u64, n: usize, layers: u8) -> Board {
    let mut s = seed;
    let mut next = |m: u64| {
        s = splitmix64(s);
        s % m
    };
    let mut b = BoardBuilder::new(mm(40), mm(30), layers);
    let nets: Vec<_> = (0..(n / 2).max(2)).map(|i| b.net(&format!("N{i}"))).collect();
    let mut used = std::collections::BTreeSet::new();
    let mut k = 0;
    while k < n {
        let (cx, cy) = (next(7), next(5));
        if !used.insert((cx, cy)) {
            continue;
        }
        let pos = pt10(
            50 + i64::try_from(cx).unwrap_or(0) * 50,
            50 + i64::try_from(cy).unwrap_or(0) * 50,
        );
        let rot = if next(2) == 0 { 0.0 } else { 90.0 };
        let nl = nets.len() as u64;
        let (na, nb) = (
            nets[usize::try_from(next(nl)).unwrap_or(0)],
            nets[usize::try_from(next(nl)).unwrap_or(0)],
        );
        b.smd2(&format!("R{k}"), pos, rot, na, nb);
        k += 1;
    }
    b.build()
}

#[test]
fn two_parts_one_net_route_topologically() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (a, x, y) = (b.net("A"), b.net("X"), b.net("Y"));
    b.smd2("R1", pt10(60, 100), 0.0, x, a);
    b.smd2("R2", pt10(220, 130), 0.0, a, y);
    let board = b.build();
    let out = route(&board, &topo_cfg()).expect("route");
    let missing = assert_sound(&board, &out);
    assert_eq!(missing, 0, "{:?}", out.stats);
    let t = out.stats.topo.as_ref().expect("topo stats");
    assert_eq!(t.realised, 1, "{t:?}");
    assert_eq!(t.fallback_nets, 0, "{t:?}");
    assert!(!t.lattice_kept);
}

#[test]
fn breakout_leaves_the_pad_octagon_on_its_axis() {
    let h = Hull::polygon(
        &[
            Point::new(-450, -475),
            Point::new(450, -475),
            Point::new(450, 475),
            Point::new(-450, 475),
        ],
        0,
    );
    assert_eq!(breakout(&h, Point::ORIGIN, (1, 0)), Point::new(450, 0));
    assert_eq!(breakout(&h, Point::ORIGIN, (0, -1)), Point::new(0, -475));
    let disk = Hull::disk(Point::ORIGIN, 1000);
    let b = breakout(&disk, Point::ORIGIN, (1, 1));
    assert_eq!(b.x, b.y);
    assert!(!Oct::of_hull(&disk, 0).contains_open(b));
}

#[test]
fn random_boards_route_soundly() {
    for seed in 0..6 {
        for layers in [2u8, 4] {
            let board = random_board(seed, 14, layers);
            let out = route(&board, &topo_cfg()).expect("route");
            assert_sound(&board, &out);
        }
    }
}

#[test]
fn topo_is_deterministic_and_independent_of_thread_count() {
    for (seed, layers) in [(21u64, 2u8), (22, 4)] {
        let board = random_board(seed, 16, layers);
        let run = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
            pool.install(|| route(&board, &topo_cfg()).expect("route"))
        };
        let (a, b, c) = (run(1), run(4), run(4));
        assert_eq!(a.edit, b.edit, "seed {seed}: 1 vs 4 threads");
        assert_eq!(b.edit, c.edit, "seed {seed}: repeated run");
        assert_eq!(a.stats.topo, b.stats.topo);
    }
}

#[test]
fn core_defaults_to_lattice() {
    assert_eq!(RouterConfig::default().core, Core::Lattice);
    assert_eq!(Core::parse("TOPO"), Some(Core::Topo));
    assert_eq!(Core::parse("grid"), None);
    let board = random_board(3, 8, 2);
    let out = crate::route(&board, &RouterConfig { accel: Accel::Cpu, ..RouterConfig::default() })
        .expect("route");
    assert!(out.stats.topo.is_none());
}

/// The sketch stays planar (INV-TOPO-2) under random commits and rip-ups, and unused via
/// sites never limit a channel.
#[test]
fn sketch_stays_planar_under_commits_and_rip_ups() {
    for seed in 0..4u64 {
        let board = random_board(seed, 14, 2);
        let space = Space::new(&board);
        let layers = [LayerId(0), LayerId(1)];
        let pads: Vec<PadId> = board.pad_ids().collect();
        // One break-out terminal per pad (its first entry axis), owned by the pad's piece.
        let specs: Vec<TermSpec> = pads
            .iter()
            .map(|&p| {
                let core = space
                    .st
                    .items
                    .iter()
                    .position(|it| it.item == ferroute_drc::ItemRef::Pad(p))
                    .map_or(NONE, |k| u32::try_from(k).unwrap_or(NONE));
                let d = crate::access::entry_dirs(&board, p)[0];
                let at = breakout(&board.pad_hull(p), board.pad_position(p), d);
                TermSpec { at, layers: LayerSet(0b01), core }
            })
            .collect();
        let g = Graph::build(&space, &layers, &specs, 2_000_000, (600_000, 300_000));
        for (z, lg) in g.layers.iter().enumerate() {
            for (e, ed) in lg.edges.iter().enumerate() {
                if ed.v.iter().any(|&v| matches!(lg.verts[v as usize].kind, tri::VKind::Site(_))) {
                    let sk = Sketch::new(&g);
                    assert!(sk.gap_of(&g, z, u32::try_from(e).unwrap_or(0)).is_infinite());
                }
            }
        }
        let vm = crate::vspan::ViaModel::through_only();
        let p = Params {
            unit: 900_000.0,
            via: 3_600_000.0,
            pres: 0.6,
            max_pops: 200_000,
            hard_sites: false,
        };
        let mut sk = Sketch::new(&g);
        let mut routes: Vec<Route> = Vec::new();
        let mut s = seed;
        let mut next = |m: u64| {
            s = splitmix64(s);
            s % m
        };
        for k in 0..30u32 {
            let (a, b) = (
                usize::try_from(next(pads.len() as u64)).unwrap_or(0),
                usize::try_from(next(pads.len() as u64)).unwrap_or(0),
            );
            if a == b {
                continue;
            }
            let net = board.pad(pads[a]).net;
            let v = |t: usize, z: usize| g.layers[z].term_vert[t];
            let req = Request {
                net,
                conn: k,
                room: 450_000.0,
                clearance: 200_000.0,
                via_room: 800_000.0,
                sources: vec![Source { z: 0, v: v(a, 0), heading: None }],
                targets: vec![Target { z: 0, v: v(b, 0), heading: None }],
                attach: Vec::new(),
                plane_sites: Vec::new(),
                layers: vec![true, true],
                window: Rect::new(Point::new(-mm(5), -mm(5)), Point::new(mm(45), mm(35))),
            };
            if let Some((steps, _)) = sk.search(&g, &vm, &req, &p) {
                routes.push(sk.commit(&g, &req, &steps));
            }
            if next(3) == 0 && !routes.is_empty() {
                let r = routes.remove(usize::try_from(next(routes.len() as u64)).unwrap_or(0));
                sk.rip(&r);
            }
            assert_eq!(sk.crossings(&g), 0, "seed {seed} step {k}");
        }
        assert!(!routes.is_empty());
    }
}

#[test]
fn diff_pair_is_coupled_by_the_topological_core() {
    let mut b = BoardBuilder::new(mm(40), mm(20), 2);
    let (p, n) = (b.net("X_P"), b.net("X_N"));
    b.header("J1", Point::new(mm(5), mm(8)), 0.0, &[p, n]);
    b.header("J2", Point::new(mm(30), mm(8)), 0.0, &[p, n]);
    let mut board = b.build();
    ferroute_board::autopair::resolve_auto_pairs(&mut board);
    let out = route(&board, &topo_cfg()).expect("route");
    assert_eq!(out.stats.coupled_pairs, ["X_P/X_N"], "{:?}", out.stats.uncoupled_pairs);
    assert_eq!(assert_sound(&board, &out), 0);
}

#[test]
fn via_kinds_and_via_in_pad_stay_sound() {
    for seed in 0..3u64 {
        let board = random_board(seed, 16, 4);
        for cfg in [
            RouterConfig {
                via_policy: ferroute_board::ViaPolicy {
                    blind: true,
                    micro: true,
                    ..Default::default()
                },
                ..topo_cfg()
            },
            RouterConfig { via_in_pad: true, ..topo_cfg() },
        ] {
            let out = crate::route(&board, &cfg).expect("route");
            assert_sound(&board, &out);
        }
    }
}

/// GND pads on the top layer drop into a bottom-layer GND plane through dog-bone vias.
#[test]
fn plane_pads_drop_into_their_pour() {
    use ferroute_board::{PadConnection, Zone, ZoneFill};
    use ferroute_geom::Polygon;
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (gnd, s1, s2) = (b.net("GND"), b.net("S1"), b.net("S2"));
    b.smd2("R1", pt10(80, 100), 0.0, gnd, s1);
    b.smd2("R2", pt10(220, 100), 0.0, s2, gnd);
    b.smd2("R3", pt10(150, 60), 90.0, s1, s2);
    let mut board = b.build();
    let r = Polygon::new(vec![pt10(10, 10), pt10(290, 10), pt10(290, 190), pt10(10, 190)]);
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::single(LayerId(1)),
        outline: r.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(1), polys: vec![r] }],
        clearance: 300_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: Default::default(),
        yields: false,
        fixed: false,
    });
    let out = route(&board, &topo_cfg()).expect("route");
    assert_sound(&board, &out);
    let gnd_vias = out.edit.new_vias.iter().filter(|v| v.net == gnd).count();
    assert!(gnd_vias >= 2, "each GND pad gets a dog-bone: {:?}", out.stats.topo);
}

fn prop_cases() -> u32 {
    std::env::var("FERROUTE_PROP_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(24)
}

proptest::proptest! {
    #![proptest_config(proptest::prelude::ProptestConfig {
        cases: prop_cases(),
        rng_seed: proptest::test_runner::RngSeed::Fixed(25),
        ..proptest::prelude::ProptestConfig::default()
    })]

    /// The topological core never introduces a DRC violation or an acid trap, keeps every
    /// segment octilinear, is never less complete than the lattice alone and, equally
    /// complete, never costs more by the quality measure.
    #[test]
    fn topo_never_introduces_violations(seed in 0u64..1_000_000, n in 2usize..24, four in proptest::bool::ANY) {
        let board = random_board(seed, n, if four { 4 } else { 2 });
        let out = route(&board, &topo_cfg()).expect("route");
        let missing = assert_sound(&board, &out);
        let lattice = crate::route(&board, &RouterConfig { core: Core::Lattice, ..topo_cfg() }).expect("route");
        let mut after = board;
        after.apply(&lattice.edit);
        let lmiss = check(&after, &DrcConfig::default()).connectivity.connections_missing;
        proptest::prop_assert!(missing <= lmiss, "topo misses {missing}, lattice {lmiss}");
        if missing == lmiss {
            let (own, lat) = (out.stats.quality_cost_um(), lattice.stats.quality_cost_um());
            proptest::prop_assert!(own <= lat, "topo costs {own} µm, lattice {lat} µm");
        }
    }
}

/// A second stub may leave a pad centre that a realised wire of its net already ends at,
/// when the two meet there at 90° or more (adjacent copper, no acid trap); a sharper angle
/// stays illegal.
#[test]
fn stubs_share_their_pad_centre_at_right_angles() {
    let mut b = BoardBuilder::new(mm(20), mm(20), 2);
    let n = b.net("N");
    b.smd2("R1", Point::new(mm(10), mm(10)), 0.0, n, NetId::NONE);
    let board = b.build();
    let pad = board.pad_ids().find(|&p| board.pad(p).net == n).expect("pad");
    let c = board.pad_position(pad);
    let mut space = Space::new(&board);
    let w = 250_000;
    let track = |a: Point, e: Point| Track {
        start: a,
        end: e,
        width: w,
        layer: LayerId(0),
        net: n,
        locked: false,
        origin: Origin::Routed,
    };
    // A realised wire leaves the pad centre to the north.
    space.add_track(&track(c, c + Point::new(0, -mm(3))));
    // Directions away from the resistor's other pad (net NONE, to the east).
    let anchors = [c];
    let west = c + Point::new(-mm(1), 0);
    let south = c + Point::new(0, mm(1));
    let north_west = c + Point::new(-mm(1), -mm(1));
    assert!(space.track_ok(n, LayerId(0), west, c, w, &anchors), "90° at the pad centre");
    assert!(space.track_ok(n, LayerId(0), south, c, w, &anchors), "180° at the pad centre");
    assert!(!space.track_ok(n, LayerId(0), north_west, c, w, &anchors), "45° is an acid trap");
    assert!(!space.track_ok(n, LayerId(0), west, c, w, &[]), "only at an anchor");
}

/// Existing copper of a net is an attach target: a wire joins the free end of a dangling
/// existing track (straight on) instead of running back to the pad it leaves from.
#[test]
fn wires_attach_to_existing_copper() {
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let (a, x, y) = (b.net("A"), b.net("X"), b.net("Y"));
    b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, x, a);
    b.smd2("R2", Point::new(mm(30), mm(20)), 0.0, a, y);
    // R1's A pad (at 5.8, 10) already has a track 15 mm east, ending free at (20.8, 10).
    b.track(
        Point::new(5_800_000, mm(10)),
        Point::new(20_800_000, mm(10)),
        250_000,
        0,
        a,
        Origin::Existing,
    );
    let board = b.build();
    let out = route(&board, &topo_cfg()).expect("route");
    assert_eq!(assert_sound(&board, &out), 0, "{:?}", out.stats);
    let t = out.stats.topo.as_ref().expect("topo stats");
    assert_eq!(t.fallback_nets, 0, "{t:?}");
    // From the track end to R2's A pad (29.2, 20) is about 12.6 mm octile; from R1's pad
    // it is about 27.6 mm.
    let len: f64 = out.edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum();
    assert!(len < 16e6, "new copper {:.2} mm: {:?}", len / 1e6, out.edit.new_tracks);
}

/// Same-net copper either joins where it is meant to or keeps the net's own clearance
/// where it runs alongside: a parallel run closer than that is a sliver
/// (`ferroute_drc::quality::slivers`).
#[test]
fn same_net_copper_keeps_its_clearance_alongside() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let n = b.net("N");
    let w = 250_000;
    b.track(Point::new(mm(5), mm(10)), Point::new(mm(25), mm(10)), w, 0, n, Origin::Existing);
    let board = b.build();
    let cl = board.clearance_between(n, n);
    let space = Space::new(&board);
    // Centre-line offsets: touching-free but closer than the clearance, and exactly clear.
    let close = w + cl / 2;
    let clear = w + cl;
    let run = |dy: i64| (Point::new(mm(8), mm(10) - dy), Point::new(mm(20), mm(10) - dy));
    let (a, e) = run(close);
    assert!(!space.track_ok(n, LayerId(0), a, e, w, &[]), "sliver alongside own copper");
    let (a, e) = run(clear);
    assert!(space.track_ok(n, LayerId(0), a, e, w, &[]), "clear of own copper");
}

/// An anchor on an existing track (a copper-attach terminal) lets only the stub that starts
/// there touch the track: the rest of the wire may not run back over it.
#[test]
fn an_anchor_on_a_track_admits_only_its_stub() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let n = b.net("N");
    let w = 250_000;
    b.track(Point::new(mm(5), mm(10)), Point::new(mm(25), mm(10)), w, 0, n, Origin::Existing);
    let board = b.build();
    let space = Space::new(&board);
    let anchor = Point::new(mm(15), mm(10));
    let at = Point::new(mm(15), mm(10) - w - 1);
    assert!(space.track_ok(n, LayerId(0), anchor, at, w, &[anchor]), "the stub");
    // A diagonal from beside the stub back across the track.
    let (p, q) = (Point::new(mm(14), mm(9)), Point::new(mm(16), mm(11)));
    assert!(!space.track_ok(n, LayerId(0), p, q, w, &[anchor]), "crosses the anchored track");
}

/// A 6 × 6 ball grid (1.0 mm pitch, 0.5 mm balls) in GND and VCC row stripes over a GND
/// plane (In1) and a VCC plane (In2), as in the dense BGA bench. Inner balls only reach
/// the diagonal dog-bone sites, each shared by four balls (two of each net), so balls of
/// one net share a drop via and no via site is sketched for two nets.
#[test]
fn plane_drops_of_a_ball_grid_share_their_dog_bone_vias() {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::{NetClass, PadConnection, PadShape, Side, Zone, ZoneFill};
    use ferroute_geom::Polygon;
    let mut b = BoardBuilder::new(mm(20), mm(20), 4);
    b.rules_mut().classes[0] = NetClass {
        clearance: 100_000,
        track_width: 100_000,
        via_diameter: 450_000,
        via_drill: 200_000,
        ..NetClass::default()
    };
    b.rules_mut().min_track_width = 100_000;
    b.rules_mut().min_via_diameter = 450_000;
    b.rules_mut().min_via_drill = 200_000;
    let (gnd, vcc) = (b.net("GND"), b.net("VCC"));
    let (n, pitch) = (6i64, 1_000_000);
    let mut pads = Vec::new();
    for i in 0..n {
        for j in 0..n {
            pads.push(PadSpec {
                number: format!("{}", i * n + j + 1),
                local_pos: Point::new((2 * i - n + 1) * pitch / 2, (2 * j - n + 1) * pitch / 2),
                shape: PadShape::Circle { diameter: 500_000 },
                drill: None,
                net: if j % 2 == 0 { gnd } else { vcc },
            });
        }
    }
    b.footprint("U1", pt10(100, 100), 0.0, Side::Front, &pads);
    let mut board = b.build();
    let r = Polygon::new(vec![pt10(5, 5), pt10(195, 5), pt10(195, 195), pt10(5, 195)]);
    for (net, layer) in [(gnd, LayerId(1)), (vcc, LayerId(2))] {
        board.zones.push(Zone {
            name: String::new(),
            net,
            layers: LayerSet::single(layer),
            outline: r.clone(),
            cutouts: Vec::new(),
            fills: vec![ZoneFill { layer, polys: vec![r.clone()] }],
            clearance: 100_000,
            min_thickness: 100_000,
            priority: 0,
            pad_connection: PadConnection::ThermalRelief,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: Default::default(),
            yields: true,
            fixed: false,
        });
    }
    // The core's own result (no best-of against the lattice).
    let cfg =
        RouterConfig { topo: TopoConfig { best_of: false, ..TopoConfig::default() }, ..topo_cfg() };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(assert_sound(&board, &out), 0, "{:?}", out.stats.topo);
    let t = out.stats.topo.as_ref().expect("topo stats");
    assert_eq!(t.via_conflicts, 0, "{t:?}");
    // Drops beside their ball and drops sharing a via are realised, not handed on.
    assert!(4 * t.realised >= 3 * t.sketched, "{t:?}");
}

/// Negotiation that keeps its first overflow (a dense ball grid) stops after a few
/// iterations; one that rises first and then falls (a small board) goes on.
#[test]
fn negotiation_without_overflow_progress_stops_early() {
    let stops_at = |seq: &[f64]| {
        (1..=seq.len()).find(|&k| not_converging(seq[0], seq[k - 1], u32::try_from(k).unwrap()))
    };
    let dense = [10_604.9, 11_428.3, 11_264.5, 9_688.1, 10_418.3, 10_237.5, 10_652.6];
    assert_eq!(stops_at(&dense), Some(5));
    let small = [8.09, 10.26, 10.85, 6.80, 2.47, 2.47, 2.47, 2.13];
    assert_eq!(stops_at(&small), None);
    assert_eq!(stops_at(&[17.7, 3.7, 3.3, 0.0]), None);
    assert_eq!(stops_at(&[0.0; 8]), None, "nothing overflows: the stall rule decides");
}

/// Facing pads whose axes are offset by less than a trace width: the unavoidable jog sits
/// clear of both pads (sliding it costs no length), so it is no near-pad bend.
#[test]
fn a_jog_between_offset_facing_pads_stays_clear_of_both_pads() {
    for dy in [300_000, 50_000] {
        jog_clear_of_pads(dy);
    }
}

fn jog_clear_of_pads(dy: Coord) {
    let mut b = BoardBuilder::new(mm(20), mm(20), 2);
    let (a, x, y) = (b.net("A"), b.net("X"), b.net("Y"));
    b.smd2("R1", pt10(60, 100), 0.0, x, a);
    b.smd2("R2", Point::new(9_500_000, 10_000_000 + dy), 0.0, a, y);
    let board = b.build();
    let cfg =
        RouterConfig { topo: TopoConfig { best_of: false, ..TopoConfig::default() }, ..topo_cfg() };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(assert_sound(&board, &out), 0, "{:?}", out.stats);
    let copper: Vec<_> = out.edit.new_tracks.iter().map(|t| (t.start, t.end)).collect();
    let mut after = board;
    after.apply(&out.edit);
    let bends = ferroute_drc::quality::near_pad_bends(&after);
    assert!(bends.is_empty(), "dy {dy}: near-pad bends {bends:?}\ncopper {copper:?}");
}

/// INV-DET-3: no host-libm function takes part in a decision of the topological core
/// (`ferroute_geom::detmath` has IEEE-only replacements).
#[test]
fn topological_core_calls_no_host_libm() {
    let sources = [
        ("mod.rs", include_str!("mod.rs")),
        ("realize.rs", include_str!("realize.rs")),
        ("sketch.rs", include_str!("sketch.rs")),
        ("space.rs", include_str!("space.rs")),
        ("tri.rs", include_str!("tri.rs")),
        ("vis.rs", include_str!("vis.rs")),
    ];
    let libm = [
        "hypot", "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sin_cos", "exp", "exp2",
        "exp_m1", "ln", "ln_1p", "log", "log2", "log10", "powf", "cbrt", "sinh", "cosh", "tanh",
    ];
    for (file, src) in sources {
        for f in libm {
            let call = format!(".{f}(");
            assert!(!src.contains(&call), "{file} calls host-libm `{call}`");
        }
    }
}

/// A wire never leaves a pad toward a facing pad of another net when it cannot run one
/// trace pitch straight out before turning: that break-out forces a turn in the gap
/// between the two pads of a part (and here a wrap around the pad).
#[test]
fn no_break_out_into_the_gap_between_the_pads_of_a_part() {
    let mut b = BoardBuilder::new(mm(50), mm(35), 2);
    let (x, y, gnd) = (b.net("X"), b.net("Y"), b.net("GND"));
    b.smd2("R1", Point::new(mm(31), mm(16)), 0.0, x, gnd);
    b.smd2("R2", Point::new(mm(40), mm(22)), 0.0, y, gnd);
    let board = b.build();
    let cfg =
        RouterConfig { topo: TopoConfig { best_of: false, ..TopoConfig::default() }, ..topo_cfg() };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(assert_sound(&board, &out), 0, "{:?}", out.stats);
    let copper: Vec<_> = out.edit.new_tracks.iter().map(|t| (t.start, t.end)).collect();
    for fp in ["R1", "R2"] {
        let f = board.footprints.iter().position(|f| f.reference == fp).expect("part");
        let pad = board.footprints[f].pads[1];
        let c = board.pad_position(pad);
        for &(s, e) in &copper {
            let other = if s == c {
                e
            } else if e == c {
                s
            } else {
                continue;
            };
            assert!(
                !(other.y == c.y && other.x < c.x),
                "{fp}: the stub leaves {c:?} toward the part's other pad\ncopper {copper:?}"
            );
        }
    }
}

/// A top pad and a bottom pad, the second offset to the side: the wire changes layer once,
/// on a straight run, with no bend at the via (a via jog).
#[test]
fn a_layer_change_sits_on_a_straight_run() {
    for dy in [0, 30, 60, -40, 25] {
        via_without_jog(dy);
    }
}

fn via_without_jog(dy: i64) {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::{PadShape, Side};
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (n, x, y) = (b.net("N"), b.net("X"), b.net("Y"));
    let pad = |num: &str, dx: i64, net: NetId| PadSpec {
        number: num.into(),
        local_pos: Point::new(dx, 0),
        shape: PadShape::RoundRect { w: 900_000, h: 950_000, radius: 225_000 },
        drill: None,
        net,
    };
    b.footprint(
        "R1",
        pt10(80, 60),
        0.0,
        Side::Front,
        &[pad("1", -800_000, x), pad("2", 800_000, n)],
    );
    b.footprint(
        "R2",
        pt10(220, 60 + dy),
        0.0,
        Side::Back,
        &[pad("1", -800_000, n), pad("2", 800_000, y)],
    );
    let board = b.build();
    let cfg =
        RouterConfig { topo: TopoConfig { best_of: false, ..TopoConfig::default() }, ..topo_cfg() };
    let out = route(&board, &cfg).expect("route");
    assert_eq!(assert_sound(&board, &out), 0, "{:?}", out.stats);
    let copper: Vec<_> = out.edit.new_tracks.iter().map(|t| (t.layer.0, t.start, t.end)).collect();
    let vias: Vec<_> = out.edit.new_vias.iter().map(|v| v.pos).collect();
    let mut after = board;
    after.apply(&out.edit);
    let jogs = ferroute_drc::quality::via_jogs(&after);
    assert!(jogs.is_empty(), "dy {dy}: via jogs {jogs:?}\nvias {vias:?}\ncopper {copper:?}");
}

/// A wire leaves its pad along the break-out the sketch gave it and does not wrap around
/// the pad to the far side (boards on which it did before the pad's other axes were walls).
#[test]
fn wires_do_not_wrap_around_their_own_pads() {
    let cfg =
        RouterConfig { topo: TopoConfig { best_of: false, ..TopoConfig::default() }, ..topo_cfg() };
    for (seed, n, layers) in [(0, 14, 2), (15, 14, 2), (21, 8, 2), (29, 8, 4)] {
        let board = random_board(seed, n, layers);
        let out = route(&board, &cfg).expect("route");
        assert_sound(&board, &out);
        let mut after = board;
        after.apply(&out.edit);
        let wraps = ferroute_drc::quality::pad_wraps(&after);
        assert!(wraps.is_empty(), "seed {seed} n {n} layers {layers}: {wraps:?}");
    }
}

/// The window re-routes of open connections (`window::improve_windows`) fall back on the
/// topological core where no lattice order is accepted: its gridless channels close
/// connections the lattice windows leave open.
#[test]
fn topological_windows_close_what_lattice_windows_leave_open() {
    use crate::{lns, window};
    let open = |b: &Board, e: &ferroute_board::BoardEdit| {
        let mut a = b.clone();
        a.apply(e);
        check(&a, &DrcConfig::default()).connectivity.connections_missing
    };
    let board = random_board(31, 14, 2);
    let base = RouterConfig {
        accel: Accel::Cpu,
        max_iterations: 4,
        lns: lns::LnsConfig { rounds: 0, ..lns::LnsConfig::default() },
        ..RouterConfig::default()
    };
    // One negotiation, without the other ways that would close them already.
    let once = RouterConfig { order_rounds: 0, ..base.clone() };
    let start = crate::route(&board, &once).expect("route");
    let mut cfg = RouterConfig { lns: lns::LnsConfig::default(), ..base };
    let lattice = window::improve_windows(&board, &cfg, start.clone()).expect("windows");
    assert!(open(&board, &lattice.edit) > 0, "the lattice windows must leave some open");
    cfg.topo.windows = true;
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| window::improve_windows(&board, &cfg, start.clone()).expect("windows"))
    };
    let (out, again) = (run(1), run(4));
    assert_eq!(open(&board, &out.edit), 0);
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    assert_sound(&board, &out);
    assert_eq!(out.edit, again.edit, "deterministic across thread counts");
}

/// Sideways windows: no single window of this board completes more, but one that leaves
/// another connection open instead opens the way to all of them.
#[test]
fn sideways_windows_complete_what_gaining_windows_alone_cannot() {
    use crate::{lns, window};
    let open = |b: &Board, e: &ferroute_board::BoardEdit| {
        let mut a = b.clone();
        a.apply(e);
        check(&a, &DrcConfig::default()).connectivity.connections_missing
    };
    let board = random_board(10, 14, 1);
    let off = lns::LnsConfig { rounds: 0, window_sideways: 0, ..lns::LnsConfig::default() };
    let base =
        RouterConfig { accel: Accel::Cpu, max_iterations: 8, lns: off, ..RouterConfig::default() };
    // One negotiation, without the other ways that would close them already.
    let once = RouterConfig { order_rounds: 0, ..base.clone() };
    let start = crate::route(&board, &once).expect("route");
    let run = |moves: u32, threads: usize| {
        let lns = lns::LnsConfig { window_sideways: moves, ..off };
        let cfg = RouterConfig { lns, ..base.clone() };
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| window::improve_windows(&board, &cfg, start.clone()).expect("windows"))
    };
    assert_eq!(open(&board, &run(0, 4).edit), 2);
    let (out, again) = (run(8, 1), run(8, 4));
    assert_eq!(open(&board, &out.edit), 0);
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    assert_sound(&board, &out);
    assert_eq!(out.edit, again.edit, "deterministic across thread counts");
}

/// Detours: the windows of this board gain nothing, not even a result with as many
/// connections open. By way of one with two open, all of them are completed.
#[test]
fn detours_complete_what_sideways_windows_cannot() {
    use crate::{lns, window};
    let open = |b: &Board, e: &ferroute_board::BoardEdit| {
        let mut a = b.clone();
        a.apply(e);
        check(&a, &DrcConfig::default()).connectivity.connections_missing
    };
    let board = random_board(28, 12, 1);
    let on = lns::LnsConfig {
        rounds: 0,
        window_local: true,
        window_patience: 40,
        ..lns::LnsConfig::default()
    };
    let with = |lns| RouterConfig {
        accel: Accel::Cpu,
        max_iterations: 8,
        order_rounds: 0,
        lns,
        ..RouterConfig::default()
    };
    let start = crate::route(&board, &with(lns::LnsConfig { window_rounds: 0, ..on }));
    let start = start.expect("route");
    let run = |window_detours: u32, threads: usize| {
        let cfg = with(lns::LnsConfig { window_detours, ..on });
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().expect("pool");
        pool.install(|| window::improve_windows(&board, &cfg, start.clone()).expect("windows"))
    };
    assert_eq!(open(&board, &run(0, 4).edit), 1);
    let (out, again) = (run(30, 1), run(30, 4));
    assert_eq!(open(&board, &out.edit), 0);
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    assert_sound(&board, &out);
    assert_eq!(out.edit, again.edit, "deterministic across thread counts");
}
