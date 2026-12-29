// SPDX-License-Identifier: AGPL-3.0-only
//! Layer transitions between opposite-side pads that (nearly) coincide in plan view.
//!
//! Two same-net SMD pads on different copper sides whose centres lie within
//! [`MAX_SEPARATION`] (or one via pitch) are joined the way a professional does it: one
//! through via next to the shared location and two short stubs, each leaving its pad along
//! an entry axis (INV-ROUTE-2) and ending exactly at the via centre. Everything is checked
//! exactly against the fixed obstacles; the cheapest legal arrangement (least copper, then
//! fewest bends, then the lowest direction/step index) wins.

use crate::legality::{ClassGeom, Obstacles, allows};
use ferroute_board::{Board, LayerId, NetId, Origin, PadId, Track, Via, ViaKind};
use ferroute_geom::{Coord, Hull, Point};

/// Plan-view separation up to which two opposite-side pads share a transition.
pub const MAX_SEPARATION: Coord = 500_000;
/// Distance step when sliding the via along a pad axis.
const STEP: Coord = 25_000;
/// Longest stub considered (centre to via centre).
const MAX_STUB: Coord = 1_500_000;

/// The copper of one transition: stubs from each pad to the via, and the via.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Transition {
    /// Stub from pad A's centre to the via (first leg leaves A along `dir_a`).
    pub stub_a: Vec<Track>,
    /// Stub from pad B's centre to the via.
    pub stub_b: Vec<Track>,
    pub via: Via,
    /// Unit direction (sign vector) of the first leg at each pad.
    pub dirs: [(i64, i64); 2],
}

impl Transition {
    /// Total copper length of both stubs in nanometres.
    #[must_use]
    pub fn copper(&self) -> f64 {
        self.stub_a.iter().chain(&self.stub_b).map(|t| t.start.dist(t.end)).sum()
    }
}

fn first_outside(hull: &Hull, c: Point, u: (i64, i64)) -> Coord {
    let bb = hull.bbox();
    let span = bb.width().max(bb.height()) + 1;
    let inside =
        |k: Coord| hull.clearance_violated(&Hull::disk(c + Point::new(k * u.0, k * u.1), 0), 0);
    if !inside(0) {
        return 0;
    }
    let (mut lo, mut hi) = (0, span);
    if inside(hi) {
        return hi + 1;
    }
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        if inside(mid) { lo = mid } else { hi = mid }
    }
    hi
}

/// Polylines from pad centre `c` to `v` leaving along one of `dirs` (straight, or one
/// bend at `c + k·u` past the pad edge `k_edge`), every segment 0°/45°/90°.
fn approaches(
    c: Point,
    v: Point,
    dirs: &[(i64, i64)],
    k_edge: &[Coord],
) -> Vec<((i64, i64), Vec<Point>)> {
    let mut out = Vec::new();
    let (a, b) = (v.x - c.x, v.y - c.y);
    for (di, &(ux, uy)) in dirs.iter().enumerate() {
        let mut ks: Vec<Coord> = Vec::new();
        let mut push = |num: Coord, den: Coord| {
            if den != 0 && num % den == 0 {
                ks.push(num / den);
            }
        };
        push(a, ux);
        push(b, uy);
        push(a - b, ux - uy);
        push(a + b, ux + uy);
        ks.sort_unstable();
        ks.dedup();
        for k in ks {
            if k < k_edge[di] || k <= 0 {
                continue;
            }
            let m = c + Point::new(k * ux, k * uy);
            let w = v - m;
            if !w.is_octilinear() || (m != v && w.x * ux + w.y * uy <= 0) {
                continue;
            }
            out.push(((ux, uy), if m == v { vec![c, v] } else { vec![c, m, v] }));
        }
    }
    out
}

/// `(length, vertices, (entry direction, polyline))` of a stub.
type Approach = (f64, usize, ((i64, i64), Vec<Point>));

fn path_len(p: &[Point]) -> f64 {
    p.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// Plans the transition of `net` between pads `a` (on `la`) and `b` (on `lb`).
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn plan(
    board: &Board,
    obs: &Obstacles,
    cg: &ClassGeom,
    net: NetId,
    (a, la): (PadId, LayerId),
    (b, lb): (PadId, LayerId),
    all: ferroute_board::LayerSet,
) -> Option<Transition> {
    let (ca, cb) = (board.pad_position(a), board.pad_position(b));
    let (ha, hb) = (board.pad_hull(a), board.pad_hull(b));
    let (da, db) = (board.pad_entry_dirs(a), board.pad_entry_dirs(b));
    let kb: Vec<Coord> = db.iter().map(|&u| first_outside(&hb, cb, u)).collect();
    let ka: Vec<Coord> = da.iter().map(|&u| first_outside(&ha, ca, u)).collect();
    let track = |s: Point, e: Point, layer: LayerId| Track {
        start: s,
        end: e,
        width: cg.on(layer).track_width,
        layer,
        net,
        locked: false,
        origin: Origin::Routed,
    };
    let legal_stub = |p: &[Point], layer: LayerId| {
        p.windows(2).all(|w| {
            let cg = cg.on(layer);
            allows(obs.classify_track(&Hull::capsule(w[0], w[1], cg.track_radius), layer, &cg), net)
        })
    };
    // Candidate via centres: along every entry axis of either pad.
    let mut sites: Vec<(usize, Coord, Point)> = Vec::new();
    for (side, (c, dirs, ks)) in [(ca, &da, &ka), (cb, &db, &kb)].into_iter().enumerate() {
        for (di, &u) in dirs.iter().enumerate() {
            let mut k = ks[di].max(1);
            while k <= MAX_STUB {
                sites.push((side * 16 + di, k, c + Point::new(k * u.0, k * u.1)));
                k += STEP;
            }
        }
    }
    // (copper, bends, site index, stub A, stub B, first dirs)
    type Best = (u64, usize, usize, Vec<Point>, Vec<Point>, (i64, i64), (i64, i64));
    let mut best: Option<Best> = None;
    for (si, &(_, _, v)) in sites.iter().enumerate() {
        // The via stays clear of both pads (half the class clearance: it is their own net).
        let disk = Hull::disk(v, cg.via_radius);
        if disk.clearance_violated(&ha, cg.clearance / 2)
            || disk.clearance_violated(&hb, cg.clearance / 2)
            || !allows(obs.classify_via(v, cg), net)
        {
            continue;
        }
        let pick = |c: Point, dirs: &[(i64, i64)], ks: &[Coord], layer: LayerId| {
            let mut bests: Option<Approach> = None;
            for (u, p) in approaches(c, v, dirs, ks) {
                if !legal_stub(&p, layer) {
                    continue;
                }
                let key = (path_len(&p), p.len());
                if bests.as_ref().is_none_or(|x| key < (x.0, x.1)) {
                    bests = Some((key.0, key.1, (u, p)));
                }
            }
            bests
        };
        let (Some((la_len, na, (ua, pa))), Some((lb_len, nb, (ub, pb)))) =
            (pick(ca, &da, &ka, la), pick(cb, &db, &kb, lb))
        else {
            continue;
        };
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let total = (la_len + lb_len).round() as u64;
        let cand: Best = (total, na + nb, si, pa, pb, ua, ub);
        if best.as_ref().is_none_or(|x| (cand.0, cand.1, cand.2) < (x.0, x.1, x.2)) {
            best = Some(cand);
        }
    }
    let (_, _, _, pa, pb, ua, ub) = best?;
    let v = pa[pa.len() - 1];
    let stub = |p: &[Point], layer| -> Vec<Track> {
        p.windows(2).map(|w| track(w[0], w[1], layer)).collect()
    };
    Some(Transition {
        stub_a: stub(&pa, la),
        stub_b: stub(&pb, lb),
        via: Via {
            pos: v,
            diameter: cg.via_diameter,
            drill: cg.via_drill,
            layers: all,
            kind: ViaKind::Through,
            net,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        },
        dirs: [ua, ub],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plan::class_geoms;
    use ferroute_board::PadShape;
    use ferroute_board::Side;
    use ferroute_board::builder::{BoardBuilder, PadSpec, mm};

    fn pad(net: NetId) -> PadSpec {
        PadSpec {
            number: "1".into(),
            local_pos: Point::new(0, 0),
            shape: PadShape::RoundRect { w: 900_000, h: 950_000, radius: 225_000 },
            drill: None,
            net,
        }
    }

    fn opposite_pads(dx: i64) -> (Board, NetId, [PadId; 2]) {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        let f = b.footprint("J1", Point::new(mm(10), mm(10)), 0.0, Side::Front, &[pad(n)]);
        let g = b.footprint("J2", Point::new(mm(10) + dx, mm(10)), 0.0, Side::Back, &[pad(n)]);
        let board = b.build();
        let (pa, pb) = (board.footprint(f).pads[0], board.footprint(g).pads[0]);
        (board, n, [pa, pb])
    }

    fn run(board: &Board, n: NetId, p: [PadId; 2]) -> Option<Transition> {
        let obs = Obstacles::from_board(board);
        let cg = &class_geoms(&board.rules)[0];
        plan(board, &obs, cg, n, (p[0], LayerId(0)), (p[1], LayerId(1)), board.all_layers())
    }

    fn check_clean(board: &Board, t: &Transition) {
        let mut after = board.clone();
        after.tracks.extend(t.stub_a.iter().chain(&t.stub_b).cloned());
        after.vias.push(t.via.clone());
        let rep = ferroute_drc::check(
            &after,
            &ferroute_drc::DrcConfig { courtyards: false, ..Default::default() },
        );
        assert_eq!(rep.introduced().count(), 0, "{:?}", rep.violations);
        assert_eq!(rep.connectivity.connections_missing, 0);
    }

    #[test]
    fn coincident_pads_get_one_via_and_two_short_stubs() {
        let (board, n, p) = opposite_pads(100);
        let t = run(&board, n, p).expect("transition");
        assert!(t.copper() <= 2_000_000.0, "copper {}", t.copper());
        check_clean(&board, &t);
        assert_eq!(t.stub_a[0].start, board.pad_position(p[0]));
        assert_eq!(t.stub_b[0].start, board.pad_position(p[1]));
        for s in t.stub_a.iter().chain(&t.stub_b) {
            assert!((s.end - s.start).is_octilinear());
        }
        assert_eq!(t.stub_a.last().map(|s| s.end), Some(t.via.pos));
        assert_eq!(t.stub_b.last().map(|s| s.end), Some(t.via.pos));
    }

    #[test]
    fn offset_pads_still_connect_with_bounded_copper() {
        let (board, n, p) = opposite_pads(200_000);
        let t = run(&board, n, p).expect("transition");
        assert!(t.copper() <= 2_000_000.0, "copper {}", t.copper());
        check_clean(&board, &t);
    }

    /// End to end: the router connects coincident opposite-side pads with one via and at
    /// most 2 mm of copper, before any lattice routing.
    #[test]
    fn route_uses_one_transition_via_for_coincident_pads() {
        for dx in [100, 10_000, 200_000] {
            let (board, _n, _p) = opposite_pads(dx);
            let out = crate::route(&board, &crate::RouterConfig::default()).expect("route");
            assert_eq!(out.stats.drc_gate_rips, 0);
            assert!(out.failed.is_empty(), "{:?}", out.failed);
            assert_eq!(out.edit.new_vias.len(), 1, "dx {dx}");
            let copper: f64 = out.edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum();
            assert!(copper <= 2_000_000.0, "dx {dx}: copper {copper}");
            let mut after = board;
            after.apply(&out.edit);
            let rep = ferroute_drc::check(&after, &ferroute_drc::DrcConfig::default());
            assert_eq!(rep.introduced().count(), 0, "{:?}", rep.violations);
            assert_eq!(rep.connectivity.connections_missing, 0);
        }
    }

    /// Two pairs of coincident pads, close enough that each would like its via midway between
    /// them (a hair out of line, so no straight track joins them): they share it. Two holes there broke the hole spacing, and the gate then took
    /// the whole net off the board.
    #[test]
    fn neighbouring_pairs_share_the_via_between_them() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (n, other) = (b.net("N"), b.net("M"));
        for (i, (dx, dy)) in [(0, 0), (20_000, 1_270_000)].into_iter().enumerate() {
            for (j, side) in [Side::Front, Side::Back].into_iter().enumerate() {
                let shape = PadShape::RoundRect { w: 640_000, h: 590_000, radius: 147_500 };
                // The other pad of each capacitor is on the far side of the pairs.
                let away = Point::new(0, if i == 0 { -960_000 } else { 960_000 });
                let far = PadSpec { shape: shape.clone(), local_pos: away, ..pad(other) };
                let at = Point::new(mm(10) + dx, mm(10) + dy);
                let near = PadSpec { shape, ..pad(n) };
                b.footprint(&format!("C{i}{j}"), at, 0.0, side, &[near, far]);
            }
        }
        let mut board = b.build();
        let class = &mut board.rules.classes[0];
        (class.clearance, class.track_width) = (100_000, 180_000);
        (class.via_diameter, class.via_drill) = (600_000, 300_000);
        board.rules.hole_to_hole = 250_000;
        let out = crate::route(&board, &crate::RouterConfig::default()).expect("route");
        assert_eq!(out.stats.drc_gate_rips, 0);
        assert!(out.failed.is_empty(), "{:?}", out.failed);
        let vias = out.edit.new_vias.iter().filter(|v| v.net == n).count();
        assert_eq!(vias, 1, "{:?}", out.edit.new_vias);
    }

    /// INV-RULE-1: a net that may not have a via never gets one — neither from a direct
    /// layer transition nor from the lattice router; it is reported failed instead.
    #[test]
    fn a_zero_via_limit_is_never_exceeded() {
        let (mut board, n, _p) = opposite_pads(10_000);
        board.nets[n.idx()].constraints.max_vias = Some(0);
        let out = crate::route(&board, &crate::RouterConfig::default()).expect("route");
        assert!(out.edit.new_vias.iter().all(|v| v.net != n), "{:?}", out.edit.new_vias);
        assert!(out.failed.contains(&n));
        // One via allowed: exactly the one transition via.
        board.nets[n.idx()].constraints.max_vias = Some(1);
        let out = crate::route(&board, &crate::RouterConfig::default()).expect("route");
        assert_eq!(out.edit.new_vias.iter().filter(|v| v.net == n).count(), 1);
        assert!(out.failed.is_empty());
    }

    #[test]
    fn plan_is_deterministic() {
        let (board, n, p) = opposite_pads(10_000);
        assert_eq!(run(&board, n, p), run(&board, n, p));
    }
}
