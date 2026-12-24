// SPDX-License-Identifier: AGPL-3.0-only
//! Multi-pad pairs: sections between matching pad pairs, stubs, via pairs and skew.
use super::*;
use crate::{Accel, RouterConfig, route};
use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
use ferroute_board::{Keepout, Mobility, PadShape, Side};
use ferroute_geom::Polygon;

const LAYERS: [LayerId; 2] = [LayerId(0), LayerId(1)];

fn smd(i: usize, x: i64, y: i64, net: NetId) -> PadSpec {
    PadSpec {
        number: i.to_string(),
        local_pos: Point::new(x, y),
        shape: PadShape::Rect { w: 600_000, h: 600_000 },
        drill: None,
        net,
    }
}

fn rule(p: NetId, n: NetId) -> DiffPair {
    DiffPair {
        p,
        n,
        gap: 200_000,
        width: Some(250_000),
        max_uncoupled: None,
        skew_max: Some(100_000),
        route_uncoupled: false,
        zdiff_mohm: None,
    }
}

fn cfg() -> RouterConfig {
    RouterConfig { accel: Accel::Cpu, ..RouterConfig::default() }
}

/// Locked header J1 (D+, D-) on the left, a two-pad part R1 (D+, D-) in the middle and a
/// two-pad part U1 on the right: three matching pad pairs, two sections.
fn chain_board() -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(30), 2);
    let (p, n) = (b.net("D+"), b.net("D-"));
    let j1 = b.header("J1", Point::new(mm(5), mm(12)), 0.0, &[p, n]);
    b.mobility(j1, Mobility::Locked);
    let pair = |a, c| [smd(1, 0, -700_000, a), smd(2, 0, 700_000, c)];
    b.footprint("R1", Point::new(mm(28), mm(14)), 0.0, Side::Front, &pair(p, n));
    b.footprint("U1", Point::new(mm(52), mm(18)), 0.0, Side::Front, &pair(p, n));
    let mut board = b.build();
    board.diff_pairs.push(rule(p, n));
    board
}

fn lengths_equal_within(board: &Board, pair: &DiffPair, limit: Coord) -> bool {
    let len = ferroute_drc::rules::net_lengths(board);
    (len[pair.p.idx()] - len[pair.n.idx()]).abs() <= limit
}

#[test]
fn pair_through_a_middle_pad_pair_is_two_coupled_sections() {
    let b = chain_board();
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let r = &stage.coupled[0].report;
    assert_eq!(r.sections, 2);
    assert_eq!((r.vias_p, r.vias_n), (0, 0));
    assert!(r.coupled > mm(30), "{r:?}");
    assert!(r.skew <= r.skew_limit, "{r:?}");
    // The whole route is clean and both nets are connected end to end.
    let out = route(&b, &cfg()).expect("route");
    assert_eq!(out.stats.coupled_pairs, ["D+/D-"], "{:?}", out.stats.uncoupled_pairs);
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    let mut after = b.clone();
    after.apply(&out.edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    assert!(out.stats.pair_reports[0].contains("2 section(s)"), "{:?}", out.stats.pair_reports);
    assert!(lengths_equal_within(&after, &b.diff_pairs[0], b.diff_pairs[0].skew()));
}

/// [`chain_board`] with the middle part's two pads staggered by `stagger` along the route
/// (two hand-placed ESD diodes, say): still a fly-by node.
#[test]
fn pair_flies_by_a_staggered_middle_pad_pair() {
    let mut b = BoardBuilder::new(mm(60), mm(30), 2);
    let (p, n, gnd) = (b.net("D+"), b.net("D-"), b.net("GND"));
    let j1 = b.header("J1", Point::new(mm(5), mm(12)), 0.0, &[p, n]);
    b.mobility(j1, Mobility::Locked);
    let u1 = [smd(1, 0, -700_000, p), smd(2, 0, 700_000, n)];
    b.footprint("U1", Point::new(mm(52), mm(18)), 0.0, Side::Front, &u1);
    // Two diodes, each with its ground pad below, the N one 0.4 mm further east.
    let d1 = [smd(1, 0, 0, p), smd(2, 0, 3_000_000, gnd)];
    let d2 = [smd(1, 0, 0, n), smd(2, 0, 3_000_000, gnd)];
    b.footprint("D1", Point::new(mm(28), mm(13)), 0.0, Side::Front, &d1);
    b.footprint("D2", Point::new(mm(28) + 400_000, mm(13) + 1_400_000), 0.0, Side::Front, &d2);
    let mut board = b.build();
    board.diff_pairs.push(rule(p, n));
    let stage = route_pairs(&board, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let r = &stage.coupled[0].report;
    assert_eq!((r.sections, r.extras), (2, 0), "{r:?}");
    let mut after = board.clone();
    after.apply(&route(&board, &cfg()).expect("route").edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    assert!(lengths_equal_within(&after, &board.diff_pairs[0], board.diff_pairs[0].skew()));
}

#[test]
fn extra_single_pad_is_left_to_the_ordinary_router_as_a_stub() {
    let mut b = BoardBuilder::new(mm(50), mm(30), 2);
    let (p, n, gnd) = (b.net("D+"), b.net("D-"), b.net("GND"));
    let j1 = b.header("J1", Point::new(mm(5), mm(10)), 0.0, &[p, n]);
    b.mobility(j1, Mobility::Locked);
    let u1 = [smd(1, 0, -700_000, p), smd(2, 0, 700_000, n)];
    b.footprint("U1", Point::new(mm(40), mm(12)), 0.0, Side::Front, &u1);
    // An ESD diode: D+ on one pad (the other pad is ground), 8 mm below the pair.
    let esd = [smd(1, 0, 0, p), smd(2, 1_200_000, 0, gnd)];
    b.footprint("D1", Point::new(mm(30), mm(22)), 0.0, Side::Front, &esd);
    let mut board = b.build();
    board.diff_pairs.push(rule(p, n));
    let stage = route_pairs(&board, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let r = &stage.coupled[0].report;
    assert_eq!((r.sections, r.extras), (1, 1), "{r:?}");
    let out = route(&board, &cfg()).expect("route");
    assert_eq!(out.stats.coupled_pairs, ["D+/D-"]);
    let mut after = board.clone();
    after.apply(&out.edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    let islands = crate::pad_islands(&after);
    assert_eq!(islands[p.idx()].len(), 1, "the stub joins the coupled copper: {islands:?}");
}

/// Header (through-hole, both layers) → SMD part behind a wall that blocks `F.Cu` only.
fn via_board() -> Board {
    let mut b = BoardBuilder::new(mm(50), mm(30), 2);
    let (p, n) = (b.net("D+"), b.net("D-"));
    let j1 = b.header("J1", Point::new(mm(5), mm(12)), 0.0, &[p, n]);
    b.mobility(j1, Mobility::Locked);
    let u1 = [smd(1, 0, -700_000, p), smd(2, 0, 700_000, n)];
    b.footprint("U1", Point::new(mm(42), mm(14)), 0.0, Side::Front, &u1);
    let mut board = b.build();
    // Wall on the top layer only, between the two parts.
    board.keepouts.push(Keepout {
        area: Polygon::from_rect(ferroute_geom::Rect::new(
            Point::new(mm(20), 0),
            Point::new(mm(21), mm(30)),
        )),
        layers: LayerSet::single(LayerId(0)),
        no_tracks: true,
        no_vias: false,
        no_pads: false,
        no_footprints: false,
        no_pours: false,
        owner: None,
    });
    board.diff_pairs.push(rule(p, n));
    board
}

#[test]
fn pair_that_must_change_layer_gets_a_symmetric_via_pair() {
    let b = via_board();
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let c = &stage.coupled[0];
    assert_eq!((c.report.vias_p, c.report.vias_n), (1, 1), "{:?}", c.report);
    let (vp, vn) = (
        c.vias.iter().find(|v| v.net == b.diff_pairs[0].p).expect("P via"),
        c.vias.iter().find(|v| v.net == b.diff_pairs[0].n).expect("N via"),
    );
    let d = vn.pos - vp.pos;
    assert!(d.x == 0 || d.y == 0, "vias side by side on an axis: {d:?}");
    assert!(d.dot(d) >= i128::from(vp.diameter + 100_000).pow(2), "vias clear of each other");
    // Same layers used by both halves.
    for net in [b.diff_pairs[0].p, b.diff_pairs[0].n] {
        let layers: Vec<LayerId> =
            c.tracks.iter().filter(|t| t.net == net).map(|t| t.layer).collect();
        assert!(layers.contains(&LayerId(0)) && layers.contains(&LayerId(1)));
    }
    let out = route(&b, &cfg()).expect("route");
    assert_eq!(out.stats.coupled_pairs, ["D+/D-"], "{:?}", out.stats.uncoupled_pairs);
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    let mut after = b.clone();
    after.apply(&out.edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    let vias = |net| after.vias.iter().filter(|v| v.net == net).count();
    assert_eq!(vias(b.diff_pairs[0].p), vias(b.diff_pairs[0].n), "equal via counts");
    assert!(lengths_equal_within(&after, &b.diff_pairs[0], b.diff_pairs[0].skew()));
}

/// Two SMD parts on the top layer with a top-layer wall between them: the pair must dive to
/// the bottom layer and come back (two via pairs, two vias per half).
fn dive_board() -> Board {
    let mut b = BoardBuilder::new(mm(50), mm(30), 2);
    let (p, n) = (b.net("D+"), b.net("D-"));
    let pads = |a, c| [smd(1, 0, -700_000, a), smd(2, 0, 700_000, c)];
    b.footprint("U2", Point::new(mm(6), mm(12)), 0.0, Side::Front, &pads(p, n));
    b.footprint("U1", Point::new(mm(44), mm(14)), 0.0, Side::Front, &pads(p, n));
    let mut board = b.build();
    board.keepouts.push(Keepout {
        area: Polygon::from_rect(ferroute_geom::Rect::new(
            Point::new(mm(24), 0),
            Point::new(mm(25), mm(30)),
        )),
        layers: LayerSet::single(LayerId(0)),
        no_tracks: true,
        no_vias: false,
        no_pads: false,
        no_footprints: false,
        no_pours: false,
        owner: None,
    });
    board.diff_pairs.push(rule(p, n));
    board
}

#[test]
fn smd_to_smd_pair_dives_through_two_symmetric_via_pairs() {
    let b = dive_board();
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let c = &stage.coupled[0];
    assert_eq!((c.report.vias_p, c.report.vias_n), (2, 2), "{:?}", c.report);
    let out = route(&b, &cfg()).expect("route");
    assert_eq!(out.stats.coupled_pairs, ["D+/D-"], "{:?}", out.stats.uncoupled_pairs);
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    let mut after = b;
    after.apply(&out.edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    assert!(out.stats.pair_reports[0].contains("vias 2/2"), "{:?}", out.stats.pair_reports);
}

#[test]
fn no_via_budget_means_no_via_pair() {
    let mut b = via_board();
    for net in [b.diff_pairs[0].p, b.diff_pairs[0].n] {
        b.nets[net.idx()].constraints.max_vias = Some(0);
    }
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert!(stage.coupled.is_empty(), "{stage:?}");
    assert_eq!(stage.uncoupled.len(), 1);
}

/// A pair that turns 90 degrees between two parts: the outer half is longer by construction.
fn corner_board(limit: Coord) -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(40), 2);
    let (p, n) = (b.net("D+"), b.net("D-"));
    let j1 = b.header("J1", Point::new(mm(5), mm(6)), 0.0, &[p, n]);
    b.mobility(j1, Mobility::Locked);
    // Pads side by side along x: the pair must enter from the north.
    let u1 = [smd(1, -700_000, 0, p), smd(2, 700_000, 0, n)];
    b.footprint("U1", Point::new(mm(45), mm(30)), 0.0, Side::Front, &u1);
    let mut board = b.build();
    board.diff_pairs.push(DiffPair { skew_max: Some(limit), ..rule(p, n) });
    board
}

/// A pair over a strict uncoupled-length limit is ripped later: no skew meander is spent on
/// it. A rule that keeps it (`uncoupled = "route"`) still gets its skew fixed.
#[test]
fn skew_meanders_wait_for_the_uncoupled_limit() {
    for keep in [false, true] {
        let mut b = corner_board(100_000);
        b.diff_pairs[0].max_uncoupled = Some(1);
        b.diff_pairs[0].route_uncoupled = keep;
        let stage = route_pairs(&b, &LAYERS, 450_000, None);
        assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
        let r = &stage.coupled[0].report;
        assert!(r.uncoupled > 1, "{r:?}");
        assert_eq!(r.meander, keep, "keep = {keep}: {r:?}");
    }
}

#[test]
fn skew_is_equalised_with_rounded_meanders_on_the_shorter_half() {
    let loose = route_pairs(&corner_board(mm(5)), &LAYERS, 450_000, None);
    let l = &loose.coupled[0];
    assert!(l.arcs.is_empty() && !l.report.meander);
    let raw = l.report.skew;
    assert!(raw > 50_000, "a 90 degree turn skews the halves: {raw}");
    let limit = 20_000;
    let b = corner_board(limit);
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let c = &stage.coupled[0];
    assert!(c.report.meander && !c.arcs.is_empty(), "{:?}", c.report);
    assert!(c.report.skew <= limit, "{:?}", c.report);
    // The meander lives on the shorter half only, away from the partner, and is clean.
    let pair = &b.diff_pairs[0];
    let (lp, ln) = pairskew::lengths(&l.tracks, &l.arcs, pair);
    let short = if lp < ln { pair.p } else { pair.n };
    assert!(c.arcs.iter().all(|a| a.net == short));
    let mut after = b.clone();
    after.tracks.extend(c.tracks.iter().cloned());
    after.arcs.extend(c.arcs.iter().cloned());
    let rep =
        ferroute_drc::check(&after, &DrcConfig { connectivity: false, ..DrcConfig::default() });
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    // Through the full router the same holds and the report line says so.
    let out = route(&b, &cfg()).expect("route");
    assert!(out.stats.pair_reports[0].contains("skew meander"), "{:?}", out.stats.pair_reports);
}

#[test]
fn multi_pad_pairs_are_deterministic() {
    for b in [chain_board(), via_board()] {
        let a = route_pairs(&b, &LAYERS, 450_000, None);
        assert_eq!(a, route_pairs(&b, &LAYERS, 450_000, None));
    }
}

/// J1 and U1 (two SMD pads each, P above N) 47 mm apart on y = 15 mm, plus a series resistor
/// R1 whose one pad (D+) sits `off` above the pair at x = 30 mm. With `wall`, a GND bar
/// between the resistor and the pair blocks every short stub.
fn stub_board(off: Coord, wall: bool) -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(30), 2);
    let (p, n, gnd) = (b.net("D+"), b.net("D-"), b.net("GND"));
    let pads = |a, c| [smd(1, 0, -700_000, a), smd(2, 0, 700_000, c)];
    let j1 = b.footprint("J1", Point::new(mm(5), mm(15)), 0.0, Side::Front, &pads(p, n));
    b.mobility(j1, Mobility::Locked);
    b.footprint("U1", Point::new(mm(52), mm(15)), 0.0, Side::Front, &pads(p, n));
    let r1 = [smd(1, 0, 0, p), smd(2, 0, -1_200_000, gnd)];
    b.footprint("R1", Point::new(mm(30), mm(15) - off), 0.0, Side::Front, &r1);
    if wall {
        let bar = PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape: PadShape::Rect { w: mm(16), h: 600_000 },
            drill: None,
            net: gnd,
        };
        let at = Point::new(mm(30), mm(15) - off / 2);
        let w = b.footprint("W1", at, 0.0, Side::Front, &[bar]);
        b.mobility(w, Mobility::Locked);
    }
    let mut board = b.build();
    board.diff_pairs.push(DiffPair { max_uncoupled: Some(mm(5)), ..rule(p, n) });
    board
}

fn octilinear(t: &Track) -> bool {
    (t.end - t.start).is_octilinear()
}

#[test]
fn staggered_extra_pad_gets_a_short_octilinear_stub_within_the_uncoupled_limit() {
    let b = stub_board(1_500_000, false);
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let cp = &stage.coupled[0];
    let r = &cp.report;
    assert_eq!((r.extras, r.stubs_routed, r.stubs_left), (1, 1, 0), "{r:?}");
    assert!(r.stub_nm > 0 && r.stub_nm <= 2_500_000, "{r:?}");
    assert!(r.uncoupled <= mm(5), "{r:?}");
    assert!(r.skew <= r.skew_limit, "{r:?}");
    let pad = b
        .pad_ids()
        .find(|&id| {
            b.footprint(b.pad(id).footprint).reference == "R1" && b.pad(id).net == b.diff_pairs[0].p
        })
        .expect("R1 pad");
    let c = b.pad_position(pad);
    assert!(cp.tracks.iter().all(octilinear));
    assert!(cp.tracks.iter().any(|t| t.start == c || t.end == c), "stub starts at the pad centre");
    // Routing the whole board is clean and joins the pad to the coupled copper.
    let out = route(&b, &cfg()).expect("route");
    let mut after = b.clone();
    after.apply(&out.edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    assert!(ferroute_drc::quality::acute_angles(&after).is_empty());
    assert_eq!(crate::pad_islands(&after)[b.diff_pairs[0].p.idx()].len(), 1);
}

#[test]
fn pair_stubs_are_deterministic() {
    let b = stub_board(1_500_000, false);
    let a = route_pairs(&b, &LAYERS, 450_000, None);
    let c = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(a, c);
}

#[test]
fn blocked_stub_is_left_to_the_ordinary_router_and_reported() {
    let b = stub_board(3_000_000, true);
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let r = &stage.coupled[0].report;
    assert_eq!((r.stubs_routed, r.stubs_left), (0, r.extras), "{r:?}");
    assert!(r.describe("D+/D-").contains("left to the router"));
    let out = route(&b, &cfg()).expect("route");
    let mut after = b.clone();
    after.apply(&out.edit);
    let rep = ferroute_drc::check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:?}", rep.violations);
    // The pair report describes the finished board: the ordinary router's stub is counted.
    let m = ferroute_drc::pairs::pair_metrics(&after, &b.diff_pairs[0]).expect("metrics");
    assert!(m.uncoupled() > r.uncoupled, "the stub adds uncoupled length: {m:?} vs {r:?}");
    let line = &out.stats.pair_reports[0];
    let want = format!("uncoupled {:.2} mm", m.uncoupled() as f64 / 1e6);
    assert!(line.contains(&want), "{line} lacks {want}");
}

#[test]
fn final_reports_follow_the_finished_board() {
    let b = chain_board();
    let stage = route_pairs(&b, &LAYERS, 450_000, None);
    let details = details(&b, &stage);
    assert_eq!(details.len(), 1);
    // Copper kept: the measured figures of the finished board.
    let after = Copper {
        tracks: stage.coupled[0].tracks.clone(),
        vias: stage.coupled[0].vias.clone(),
        arcs: Vec::new(),
    }
    .added_to(&b);
    let line = &final_reports(&after, &details)[0];
    assert!(line.starts_with("D+/D-: 2 section(s), coupled"), "{line}");
    // Copper ripped later (an uncoupled-length limit, say): reported, never described as routed.
    let line = &final_reports(&b, &details)[0];
    assert!(line.contains("not routed on the final board"), "{line}");
}

/// P and N swap sides between the two parts: the pair leaves U2 away from U1, so the
/// polarity flips, and turns back coupled. The outer half of the U-turn is longer; the
/// skew meander on the inner half (its foot arcs at exactly the pair gap) brings it back.
#[test]
fn mirrored_pair_turns_back_coupled_and_is_deskewed() {
    let mut b = BoardBuilder::new(mm(50), mm(30), 2);
    let (p, n) = (b.net("D+"), b.net("D-"));
    let pads = |a, c| [smd(1, 0, -700_000, a), smd(2, 0, 700_000, c)];
    b.footprint("U2", Point::new(mm(6), mm(12)), 0.0, Side::Front, &pads(p, n));
    b.footprint("U1", Point::new(mm(44), mm(14)), 0.0, Side::Front, &pads(n, p));
    let mut board = b.build();
    board.diff_pairs.push(rule(p, n));
    let stage = route_pairs(&board, &LAYERS, 450_000, None);
    assert_eq!(stage.coupled.len(), 1, "{:?}", stage.uncoupled);
    let r = &stage.coupled[0].report;
    assert_eq!((r.vias_p, r.vias_n), (0, 0), "{r:?}");
    assert!(r.meander && r.skew <= r.skew_limit, "{r:?}");
}
