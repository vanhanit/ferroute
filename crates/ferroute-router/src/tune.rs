// SPDX-License-Identifier: AGPL-3.0-only
//! Length tuning: lengthens routed nets with accordion meanders ([`crate::meander`]) so
//! `length_min` and length-matching (`match_group` + `skew_max`) rules are *met*.
//!
//! Targets ([`match_targets`]): a net below `length_min` is raised to it; within a matching
//! group (explicit, nested or legacy per-net), every net shorter than `longest − skew` is
//! raised to `longest − skew / 2`, iterated so inner pairs and outer buses all hold. No
//! target ever exceeds the net's `length_max`. Only copper ferroute routed in this run is touched,
//! widths never change (INV-RULE-1), and every meander is accepted only if the exact oracle
//! finds no introduced violation, connectivity does not drop (INV-CONN-1), no acid trap
//! appears (INV-ROUTE-3) and the bumps keep the net's clearance to its own other copper. Every
//! meander corner is a true circular arc (`ArcTrack`), never a mitre.
//! Delay groups (`by = "delay"`, [`match_delay_targets`]) are tuned the same way in delay
//! space: the extra delay of a net is converted to length per chosen run with that run's
//! layer and width (`layer_delay_ps_per_mm`), so a net on a slower inner layer needs less
//! copper. Nets in both kinds of groups get the larger of the two needs, re-evaluated over
//! several rounds until both hold.
//! When both halves of a differential pair are short they are lengthened together first
//! ([`crate::pairmeander`]), which keeps the pair coupled; only the rest is tuned per half.
//! Rules still unmet afterwards are reported by `ferroute_drc::rules`.

use crate::deadline::Deadline;
use crate::meander::{MeanderSpec, Piece, Place, pieces_length, run_frame};
use crate::pairmeander::{CoupledLimits, CoupledRun, cover_slack};
use ferroute_board::constraints::{
    MatchGroup, layer_delay_ps_per_mm, match_delay_targets, match_groups, match_targets,
    net_delays_fs,
};
use ferroute_board::{ArcTrack, Board, BoardEdit, DiffPair, NetId, Origin, Track, autopair};
use ferroute_drc::pairs::COUPLING_REACH;
use ferroute_drc::rules::net_lengths;
use ferroute_drc::{CopperItem, DrcConfig, quality};
use ferroute_geom::{Coord, Hull, Point, Rect, units::nm_to_mm};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};

/// Length targets (nm) of nets that must grow, in net order: the board's
/// [`match_targets`] that exceed the current length by more than 1 µm.
#[must_use]
pub fn length_targets(board: &Board) -> BTreeMap<NetId, Coord> {
    let lengths = net_lengths(board);
    match_targets(board, &lengths)
        .into_iter()
        .enumerate()
        .skip(1)
        .filter(|&(i, t)| t > lengths[i] + 1_000)
        .map(|(i, t)| (NetId(u32::try_from(i).unwrap_or(u32::MAX)), t))
        .collect()
}

/// Delay targets (fs) of nets that must grow because of a delay group: the board's
/// [`match_delay_targets`] that exceed the current delay by more than 10 fs.
#[must_use]
pub fn delay_targets(board: &Board) -> BTreeMap<NetId, i64> {
    let delays = net_delays_fs(board);
    match_delay_targets(board, &delays)
        .into_iter()
        .enumerate()
        .skip(1)
        .filter(|&(i, t)| t > delays[i] + 10)
        .map(|(i, t)| (NetId(u32::try_from(i).unwrap_or(u32::MAX)), t))
        .collect()
}

fn after(base: &Board, edit: &BoardEdit) -> Board {
    let mut b = base.clone();
    b.apply(edit);
    b
}

/// What a candidate must not make worse.
struct Gate {
    introduced: usize,
    missing: usize,
    acid: usize,
}

impl Gate {
    fn of(board: &Board) -> Self {
        let drc = ferroute_drc::check(board, &DrcConfig::default());
        Self {
            introduced: drc.introduced().count(),
            missing: drc.connectivity.connections_missing,
            acid: quality::acute_angles(board).len(),
        }
    }

    /// [`Self::admits`] for a meander of `nets` whose bumps lie in `area`. Almost every refusal
    /// is a bump too close to other copper, which needs no check of the whole board.
    fn admits_bumps(&self, board: &Board, nets: &[NetId], area: Rect) -> bool {
        let bump = |it: &CopperItem| nets.contains(&it.net) && area.intersects(it.bbox);
        let clash =
            self.introduced == 0 && ferroute_drc::copper_clash(board, &DrcConfig::default(), bump);
        !clash && self.admits(board)
    }

    fn admits(&self, board: &Board) -> bool {
        let g = Self::of(board);
        g.introduced <= self.introduced && g.missing <= self.missing && g.acid <= self.acid
    }
}

/// `true` if any bump piece comes closer than the net's clearance to the net's *other*
/// copper (pads, vias, tracks and arcs not part of this meander) — no crowding or overlap.
fn crowds_own_copper(
    board: &Board,
    bump_tracks: &[Track],
    bump_arcs: &[ArcTrack],
    meander_tracks: &[Track],
    meander_arcs: &[ArcTrack],
) -> bool {
    let (net, layer) = match (bump_tracks.first(), bump_arcs.first()) {
        (Some(t), _) => (t.net, t.layer),
        (None, Some(a)) => (a.net, a.layer),
        (None, None) => return false,
    };
    let cl = board.rules.class_of(board, net).clearance;
    let mut others: Vec<Hull> = board
        .tracks
        .iter()
        .filter(|t| t.net == net && t.layer == layer && !meander_tracks.contains(t))
        .map(Track::hull)
        .collect();
    others.extend(
        board
            .arcs
            .iter()
            .filter(|t| t.net == net && t.layer == layer && !meander_arcs.contains(t))
            .flat_map(ArcTrack::hulls),
    );
    others.extend(
        board.vias.iter().filter(|v| v.net == net && v.layers.contains(layer)).map(|v| v.hull()),
    );
    others.extend(
        board
            .pad_ids()
            .filter(|&p| board.pad(p).net == net && board.pad(p).layers.contains(layer))
            .map(|p| board.pad_hull(p)),
    );
    let hulls =
        bump_tracks.iter().map(|t| vec![t.hull()]).chain(bump_arcs.iter().map(ArcTrack::hulls));
    hulls.into_iter().flatten().any(|h| others.iter().any(|o| h.clearance_violated(o, cl)))
}

/// Candidate runs of `net` in `edit`: routed, axis-aligned or 45°, longest (real length)
/// first, ties by index.
fn runs(edit: &BoardEdit, net: NetId) -> Vec<usize> {
    let len = |i: usize| {
        let t = &edit.new_tracks[i];
        run_frame(t.start, t.end).map(|(l, unit)| {
            #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
            let real = (l as f64 * unit).round() as Coord;
            real
        })
    };
    let mut v: Vec<(Coord, usize)> = (0..edit.new_tracks.len())
        .filter(|&i| edit.new_tracks[i].net == net && edit.new_tracks[i].origin == Origin::Routed)
        .filter_map(|i| len(i).map(|l| (l, i)))
        .collect();
    v.sort_by_key(|&(l, i)| (std::cmp::Reverse(l), i));
    v.into_iter().map(|(_, i)| i).collect()
}

/// `true` if `t` is not part of a trace in `original`: a leg or top of a meander.
fn on_a_leg(original: &[Track], t: &Track) -> bool {
    let within = |v: Coord, a: Coord, b: Coord| a.min(b) <= v && v <= a.max(b);
    !original.iter().any(|o| {
        let on = |p: Point| {
            (p - o.start).cross(o.end - o.start) == 0
                && within(p.x, o.start.x, o.end.x)
                && within(p.y, o.start.y, o.end.y)
        };
        o.net == t.net && o.layer == t.layer && on(t.start) && on(t.end)
    })
}

/// Runs tried per net and round: meanders create new candidate runs (their own straight
/// legs), so the per-net loop needs an explicit bound besides "each run once".
const MAX_RUN_STEPS: usize = 32;

/// `true` if the bumps overlap copper of a net that is not in `own`: a cheap, certain refusal
/// before the full oracle check of a candidate.
fn shorts(board: &Board, tracks: &[Track], arcs: &[ArcTrack], own: &[NetId]) -> bool {
    let first = tracks.first().map(|t| t.layer).or_else(|| arcs.first().map(|a| a.layer));
    let Some(layer) = first else { return false };
    let bumps: Vec<Hull> =
        tracks.iter().map(Track::hull).chain(arcs.iter().flat_map(ArcTrack::hulls)).collect();
    let Some(area) = bumps.iter().map(Hull::bbox).reduce(Rect::union) else { return false };
    let area = area.inflate(1);
    let hit =
        |h: &Hull| area.intersects(h.bbox()) && bumps.iter().any(|b| b.clearance_violated(h, 1));
    board.tracks.iter().any(|t| !own.contains(&t.net) && t.layer == layer && hit(&t.hull()))
        || board
            .vias
            .iter()
            .any(|v| !own.contains(&v.net) && v.layers.contains(layer) && hit(&v.hull()))
        || board.pad_ids().any(|p| {
            let pad = board.pad(p);
            !own.contains(&pad.net) && pad.layers.contains(layer) && hit(&board.pad_hull(p))
        })
}

/// The tracks and arcs of a meander that replaces `seg`.
fn copper_of(seg: &Track, pieces: &[Piece]) -> (Vec<Track>, Vec<ArcTrack>) {
    let (mut tracks, mut arcs) = (Vec::new(), Vec::new());
    for p in pieces {
        match *p {
            Piece::Line(a, b) => tracks.push(Track { start: a, end: b, ..seg.clone() }),
            Piece::Arc(arc) => arcs.push(ArcTrack {
                start: arc.start,
                mid: arc.mid,
                end: arc.end,
                width: seg.width,
                layer: seg.layer,
                net: seg.net,
                locked: seg.locked,
                origin: seg.origin,
            }),
        }
    }
    (tracks, arcs)
}

/// Bounding box of some copper.
fn area_of(tracks: &[Track], arcs: &[ArcTrack]) -> Rect {
    let hulls = tracks.iter().map(Track::hull).chain(arcs.iter().flat_map(ArcTrack::hulls));
    hulls.map(|h| h.bbox()).reduce(Rect::union).unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN))
}

/// The tracks of a meander that do not lie on the run `seg` it replaces.
fn off_run(seg: &Track, meander: &[Track]) -> Vec<Track> {
    let d = seg.end - seg.start;
    let on = |p: Point| (p - seg.start).cross(d) == 0;
    meander.iter().filter(|t| !(on(t.start) && on(t.end))).cloned().collect()
}

/// Bump heights tried, in leg spacings: low ones first when the whole need must be met.
fn amplitudes(spacing: Coord) -> [Coord; 7] {
    [spacing, spacing * 3 / 2, 2 * spacing, 3 * spacing, 4 * spacing, 6 * spacing, 8 * spacing]
}

/// Coupled runs of `pair` in `edit`: indices of a P and an N run, routed, on one layer, of one
/// width and side by side as the DRC measures coupling ([`COUPLING_REACH`]): a run at the pin
/// pitch counts too, its meander keeps that pitch. Longest overlap first, ties by index.
fn coupled_runs(edit: &BoardEdit, pair: &DiffPair) -> Vec<(usize, usize)> {
    let (ps, ns) = (runs(edit, pair.p), runs(edit, pair.n));
    let mut v: Vec<(Coord, usize, usize)> = Vec::new();
    for &i in &ps {
        for &j in &ns {
            let (p, n) = (&edit.new_tracks[i], &edit.new_tracks[j]);
            if p.layer != n.layer || p.width != n.width {
                continue;
            }
            let run = coupled_run(p, n);
            let overlap = run.overlap();
            let d = p.end - p.start;
            #[allow(clippy::cast_precision_loss)]
            let pitch = d.cross(n.start - p.start).unsigned_abs() as f64 / p.start.dist(p.end);
            #[allow(clippy::cast_precision_loss)]
            let coupled = pitch - p.width as f64 <= (COUPLING_REACH * pair.gap) as f64;
            if overlap > 0.0 && coupled {
                #[allow(clippy::cast_possible_truncation)]
                v.push((overlap.round() as Coord, i, j));
            }
        }
    }
    v.sort_by_key(|&(l, i, j)| (std::cmp::Reverse(l), i, j));
    v.into_iter().map(|(_, i, j)| (i, j)).collect()
}

/// `p` (upper) and `n` (lower), `n` turned to run the way `p` does.
fn coupled_run(p: &Track, n: &Track) -> CoupledRun {
    let same = (p.end - p.start).dot(n.end - n.start) > 0;
    CoupledRun {
        upper: (p.start, p.end),
        lower: if same { (n.start, n.end) } else { (n.end, n.start) },
    }
}

/// Tries to replace the coupled runs `i` (P) and `j` (N) by one coupled meander gaining up to
/// `need` on each half; returns the gain per half.
fn tune_coupled(
    base: &Board,
    edit: &mut BoardEdit,
    (i, j): (usize, usize),
    need: f64,
    gate: &Gate,
) -> f64 {
    let (p, n) = (edit.new_tracks[i].clone(), edit.new_tracks[j].clone());
    let current = after(base, edit);
    let cl = [p.net, n.net]
        .map(|net| current.rules.class_of(&current, net).clearance)
        .into_iter()
        .fold(0, Coord::max);
    let spacing = p.width + cl.max(2 * p.width);
    let along = coupled_run(&p, &n);
    let corner_slack = cover_slack(spacing / 2 + p.width + cl);
    let flipped = CoupledRun { upper: along.lower, lower: along.upper };
    // The bump height is measured from each half's own line; the corners need the pitch on top.
    let amps = amplitudes(spacing).map(|a| a + p.width + cl);
    let full = amps.iter().map(|&a| (a, true));
    let partial = amps.iter().rev().map(|&a| (a, false));
    for (amplitude, must_be_full) in full.chain(partial) {
        let lim = CoupledLimits {
            spacing,
            amplitude,
            margin: spacing,
            min_radius: p.width / 2 + 1,
            corner_slack,
        };
        for (run, p_is_upper) in [(along, true), (flipped, false)] {
            for place in Place::ALL {
                let Some((upper, lower)) = run.meander(need, &lim, place) else { continue };
                let gain = pieces_length(&upper) - run.upper.0.dist(run.upper.1);
                if must_be_full && gain < need - 1_000.0 {
                    continue;
                }
                let (pp, np) = if p_is_upper { (upper, lower) } else { (lower, upper) };
                let halves = [(i, &p, copper_of(&p, &pp)), (j, &n, copper_of(&n, &np))];
                if halves.iter().any(|(_, seg, (t, arcs))| {
                    shorts(&current, &off_run(seg, t), arcs, &[p.net, n.net])
                }) {
                    continue;
                }
                let mut cand = edit.clone();
                cand.new_tracks = Vec::with_capacity(edit.new_tracks.len() + 32);
                for (k, t) in edit.new_tracks.iter().enumerate() {
                    match halves.iter().find(|h| h.0 == k) {
                        Some((_, _, (tracks, _))) => cand.new_tracks.extend_from_slice(tracks),
                        None => cand.new_tracks.push(t.clone()),
                    }
                }
                for (_, _, (_, arcs)) in &halves {
                    cand.new_arcs.extend_from_slice(arcs);
                }
                let board = after(base, &cand);
                let crowded = halves.iter().any(|(_, seg, (tracks, arcs))| {
                    crowds_own_copper(&board, &off_run(seg, tracks), arcs, tracks, arcs)
                });
                let area = halves
                    .iter()
                    .map(|(_, _, (tracks, arcs))| area_of(tracks, arcs))
                    .reduce(Rect::union)
                    .unwrap_or(p.hull().bbox());
                if crowded || !gate.admits_bumps(&board, &[p.net, n.net], area) {
                    continue;
                }
                *edit = cand;
                return gain;
            }
        }
    }
    0.0
}

/// How far each net falls short of its length and delay targets, in length.
struct Shortfall {
    lengths: BTreeMap<NetId, Coord>,
    delays: BTreeMap<NetId, i64>,
}

impl Shortfall {
    fn of(board: &Board) -> Self {
        Self { lengths: length_targets(board), delays: delay_targets(board) }
    }

    fn nets(&self) -> BTreeSet<NetId> {
        self.lengths.keys().chain(self.delays.keys()).copied().collect()
    }

    /// Number of short nets and their total shortfall (nm plus fs) on `board`.
    fn size(&self, board: &Board) -> (usize, i64) {
        let (lengths, delays) = (net_lengths(board), net_delays_fs(board));
        let l: Coord = self.lengths.iter().map(|(n, &t)| t - lengths[n.idx()]).sum();
        let d: i64 = self.delays.iter().map(|(n, &t)| t - delays[n.idx()]).sum();
        (self.nets().len(), l + d)
    }

    /// Extra length (nm) `net` needs on a run like `t`, at length `have` and delay `have_d`.
    fn need(&self, base: &Board, net: NetId, t: &Track, (have, have_d): (Coord, i64)) -> f64 {
        // fs ÷ (ps/mm × 1e-3 fs/nm) = nm of extra length on this run's layer.
        let rate = layer_delay_ps_per_mm(base, t.layer, t.width);
        #[allow(clippy::cast_precision_loss)]
        let (l, d) = (
            self.lengths.get(&net).map_or(0.0, |&l| (l - have) as f64),
            self.delays.get(&net).map_or(0.0, |&d| (d - have_d) as f64 * 1000.0 / rate),
        );
        l.max(d)
    }
}

/// Length and delay of `net`.
fn measure(board: &Board, net: NetId) -> (Coord, i64) {
    (net_lengths(board)[net.idx()], net_delays_fs(board)[net.idx()])
}

/// The nets of `edit` on `base` still too short for their length rules, and by how much in
/// total (nm plus fs).
#[must_use]
pub fn shortfall(base: &Board, edit: &BoardEdit) -> (usize, i64) {
    let board = after(base, edit);
    Shortfall::of(&board).size(&board)
}

/// Lengthens pairs whose halves are *both* short with coupled meanders, by what the less short
/// half needs.
fn tune_pairs(base: &Board, edit: &mut BoardEdit, gained: &mut BTreeMap<NetId, (f64, u32)>) {
    let current = after(base, edit);
    let short = Shortfall::of(&current);
    let nets = short.nets();
    let pairs: Vec<DiffPair> = autopair::all_pairs(base)
        .filter(|d| nets.contains(&d.p) && nets.contains(&d.n))
        .cloned()
        .collect();
    if pairs.is_empty() {
        return;
    }
    let gate = Gate::of(&current);
    for pair in pairs {
        let mut have = [pair.p, pair.n].map(|net| measure(&current, net));
        let mut tried: Vec<[Point; 4]> = Vec::new();
        let key = |edit: &BoardEdit, (i, j): (usize, usize)| {
            let (p, n) = (&edit.new_tracks[i], &edit.new_tracks[j]);
            [p.start, p.end, n.start, n.end]
        };
        while tried.len() < MAX_RUN_STEPS
            && let Some((i, j)) =
                coupled_runs(edit, &pair).into_iter().find(|&r| !tried.contains(&key(edit, r)))
        {
            let need = short.need(base, pair.p, &edit.new_tracks[i], have[0]).min(short.need(
                base,
                pair.n,
                &edit.new_tracks[j],
                have[1],
            ));
            if need < 1_000.0 {
                break;
            }
            tried.push(key(edit, (i, j)));
            let gain = tune_coupled(base, edit, (i, j), need, &gate);
            if gain > 0.0 {
                let board = after(base, edit);
                have = [pair.p, pair.n].map(|net| measure(&board, net));
                for net in [pair.p, pair.n] {
                    let e = gained.entry(net).or_insert((0.0, 0));
                    e.0 += gain;
                    e.1 += 1;
                }
            }
        }
    }
}

/// Tries to replace run `i` by a meander gaining up to `need`; returns the gain.
fn tune_run(
    base: &Board,
    edit: &mut BoardEdit,
    i: usize,
    need: f64,
    gate: &Gate,
    policy: Policy,
) -> f64 {
    let seg = edit.new_tracks[i].clone();
    let current = after(base, edit);
    let cl = current.rules.class_of(&current, seg.net).clearance;
    let spacing = seg.width + cl.max(2 * seg.width);
    // Lowest amplitude that meets the whole need on this run first (a long, low accordion
    // looks hand-made); only then taller bumps for a partial gain on a short run.
    // Taller bumps (up to 8 spacings) only when lower ones cannot carry the need; the gate
    // still verifies every candidate against all copper.
    let amps = policy.order(amplitudes(spacing));
    let full = amps.iter().map(|&a| (a, true));
    let tallest_first = amplitudes(spacing);
    let partial = tallest_first.iter().rev().map(|&a| (a, false));
    // Fillets keep the copper's inner edge at a positive radius.
    let min_radius = seg.width / 2 + 1;
    let sides = if policy.flip_side { [-1i8, 1] } else { [1, -1] };
    let places = Place::ALL;
    for (amp, must_be_full) in full.chain(partial) {
        for (place, side) in places.iter().flat_map(|&p| sides.map(|s| (p, s))) {
            let Some(spec) = MeanderSpec::plan_run(
                seg.start, seg.end, need, spacing, amp, spacing, min_radius, side,
            ) else {
                continue;
            };
            let Some(pieces) = spec.pieces_at(seg.start, seg.end, place) else { continue };
            let gain = pieces_length(&pieces) - seg.start.dist(seg.end);
            if must_be_full && gain < need - 1_000.0 {
                continue;
            }
            let (meander, meander_arcs) = copper_of(&seg, &pieces);
            let bumps = off_run(&seg, &meander);
            if shorts(&current, &bumps, &meander_arcs, &[seg.net]) {
                continue;
            }
            let mut cand = edit.clone();
            cand.new_tracks.splice(i..=i, meander.iter().cloned());
            cand.new_arcs.extend(meander_arcs.iter().cloned());
            let board = after(base, &cand);
            let area = area_of(&meander, &meander_arcs);
            if crowds_own_copper(&board, &bumps, &meander_arcs, &meander, &meander_arcs)
                || !gate.admits_bumps(&board, &[seg.net], area)
            {
                continue;
            }
            *edit = cand;
            return gain;
        }
    }
    0.0
}

/// Order in which one tuning pass tries things. Nets are tuned one after another, so the first
/// one's meander can take the only room of the next: the passes differ in who goes first and
/// where its bumps go.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Policy {
    reverse_nets: bool,
    /// Right side of a run first.
    flip_side: bool,
    /// A few tall bumps instead of a long low accordion.
    tall_first: bool,
}

impl Policy {
    /// The default pass first.
    fn all() -> impl Iterator<Item = Self> {
        (0..8u8).map(|k| Self {
            reverse_nets: k & 1 != 0,
            flip_side: k & 2 != 0,
            tall_first: k & 4 != 0,
        })
    }

    fn order(self, mut amps: [Coord; 7]) -> [Coord; 7] {
        if self.tall_first {
            amps.reverse();
        }
        amps
    }
}

/// Lengthens nets in `edit` (relative to `base`) towards their length targets. Returns one
/// note per tuned net. Where the default pass leaves a routed net short, passes with other
/// orders ([`Policy`]) are tried and the one with the fewest short nets, then the least
/// total shortfall, is kept (the earliest on ties).
pub fn tune_lengths(base: &Board, edit: &mut BoardEdit) -> Vec<String> {
    tune_lengths_until(base, edit, &Deadline::never())
}

/// [`tune_lengths`] that lengthens no further run once `deadline` has expired.
pub fn tune_lengths_until(base: &Board, edit: &mut BoardEdit, deadline: &Deadline) -> Vec<String> {
    let run = |policy: Policy| {
        let mut e = edit.clone();
        let notes = tune_pass(base, &mut e, policy, deadline);
        (e, notes)
    };
    let left = |e: &BoardEdit| Shortfall::of(&after(base, e));
    let mut best = run(Policy::default());
    let short = left(&best.0);
    if !deadline.expired() && short.nets().into_iter().any(|net| !runs(edit, net).is_empty()) {
        let others: Vec<_> = Policy::all()
            .skip(1)
            .collect::<Vec<_>>()
            .into_par_iter()
            .map(|p| {
                let r = run(p);
                (left(&r.0).size(&after(base, &r.0)), r)
            })
            .collect();
        let mut least = short.size(&after(base, &best.0));
        for (size, r) in others {
            if size < least {
                (least, best) = (size, r);
            }
        }
    }
    *edit = best.0;
    best.1
}

/// One tuning pass of [`tune_lengths`].
fn tune_pass(
    base: &Board,
    edit: &mut BoardEdit,
    policy: Policy,
    deadline: &Deadline,
) -> Vec<String> {
    let mut notes = Vec::new();
    let mut gained: BTreeMap<NetId, (f64, u32)> = BTreeMap::new();
    let start = net_lengths(&after(base, edit));
    let original = edit.clone();
    // Several rounds: lengthening a net can raise the longest member of an enclosing group
    // (or, via the other unit, of a group it shares with a differently-measured one).
    for _ in 0..8 {
        if deadline.expired() {
            break;
        }
        let before = edit.clone();
        tune_pairs(base, edit, &mut gained);
        let current = after(base, edit);
        let short = Shortfall::of(&current);
        let nets = short.nets();
        if nets.is_empty() {
            break;
        }
        let gate = Gate::of(&current);
        let ordered: Vec<NetId> = if policy.reverse_nets {
            nets.into_iter().rev().collect()
        } else {
            nets.into_iter().collect()
        };
        for net in ordered {
            let mut have = measure(&current, net);
            let mut tried: Vec<(Point, Point)> = Vec::new();
            // Every meander creates new straight legs that are candidate runs again, so
            // `tried` alone does not bound the loop; each step also clones the board.
            while tried.len() < MAX_RUN_STEPS
                && !deadline.expired()
                && let Some(i) = runs(edit, net)
                    .into_iter()
                    .filter(|&i| {
                        let t = &edit.new_tracks[i];
                        !tried.contains(&(t.start, t.end))
                    })
                    // A bump on a leg of a meander looks improvised: plain runs go first.
                    .min_by_key(|&i| on_a_leg(original.new_tracks.as_slice(), &edit.new_tracks[i]))
            {
                let t = &edit.new_tracks[i];
                let need = short.need(base, net, t, have);
                if need < 1_000.0 {
                    break;
                }
                tried.push((t.start, t.end));
                let g = tune_run(base, edit, i, need, &gate, policy);
                if g > 0.0 {
                    let e = gained.entry(net).or_insert((0.0, 0));
                    e.0 += g;
                    e.1 += 1;
                    have = measure(&after(base, edit), net);
                }
            }
        }
        if *edit == before {
            break;
        }
    }
    notes.extend(revert_futile(base, edit, &original, &mut gained));
    let done = after(base, edit);
    let end = net_lengths(&done);
    for (net, target) in length_targets(&done) {
        // Copper that was on the board before is never changed (INV-EDIT-1).
        if base.tracks.iter().any(|t| t.net == net) && runs(edit, net).is_empty() {
            let name = &base.nets[net.idx()].name;
            notes.push(format!(
                "net {name}: {:.2} mm too short for its length rules, but its traces are existing \
                 copper, which is not tuned; --ripup-nets '{name}' lets the router redo them",
                nm_to_mm(target - end[net.idx()]),
            ));
        }
    }
    for (net, (_, meanders)) in gained {
        notes.push(format!(
            "net {}: length tuned {:.2} mm → {:.2} mm ({meanders} meander run(s))",
            base.nets[net.idx()].name,
            nm_to_mm(start[net.idx()]),
            nm_to_mm(end[net.idx()])
        ));
    }
    notes
}

/// Removes the meanders of every tuned net that met no rule by them: a match group of it is
/// still unmet, the met ones were met without the meanders, and no `length_min` holds now.
/// A revert that would break a met group is refused; each one is still gated.
fn revert_futile(
    base: &Board,
    edit: &mut BoardEdit,
    original: &BoardEdit,
    gained: &mut BTreeMap<NetId, (f64, u32)>,
) -> Vec<String> {
    let met = |board: &Board| -> Vec<bool> {
        let (lengths, delays) = (net_lengths(board), net_delays_fs(board));
        match_groups(board).iter().map(|g| g.spread(&lengths, &delays) <= g.skew_max).collect()
    };
    let board = after(base, edit);
    let lengths = net_lengths(&board);
    let groups = match_groups(&board);
    let mut met_now = met(&board);
    let met_before = met(&after(base, original));
    let gate = Gate::of(&board);
    let mut notes = Vec::new();
    let groups_of = |net: NetId| -> Vec<(usize, &MatchGroup)> {
        groups.iter().enumerate().filter(|(_, g)| g.nets.contains(&net)).collect()
    };
    let futile = |net: NetId| {
        let min_met =
            base.nets[net.idx()].constraints.length_min.is_some_and(|m| lengths[net.idx()] >= m);
        let mine = groups_of(net);
        mine.iter().any(|&(i, _)| !met_now[i])
            && !min_met
            && mine.iter().all(|&(i, _)| !met_now[i] || met_before[i])
    };
    // Halves with coupled meanders interlock, so a pair goes back as one.
    let mut units: Vec<Vec<NetId>> = Vec::new();
    for net in gained.keys().copied().filter(|&n| futile(n)) {
        if units.iter().any(|u| u.contains(&net)) {
            continue;
        }
        let other = autopair::all_pairs(base)
            .find(|d| d.contains(net))
            .map(|d| if d.p == net { d.n } else { d.p })
            .filter(|&o| gained.contains_key(&o) && futile(o));
        units.push(std::iter::once(net).chain(other).collect());
    }
    for unit in units {
        let mut cand = edit.clone();
        cand.new_tracks.retain(|t| !unit.contains(&t.net));
        cand.new_tracks
            .extend(original.new_tracks.iter().filter(|t| unit.contains(&t.net)).cloned());
        cand.new_arcs.retain(|a| !unit.contains(&a.net));
        cand.new_arcs.extend(original.new_arcs.iter().filter(|a| unit.contains(&a.net)).cloned());
        let back = after(base, &cand);
        let met_back = met(&back);
        let breaks = met_now.iter().zip(&met_back).any(|(now, back)| *now && !back);
        if breaks || !gate.admits(&back) {
            continue;
        }
        met_now = met_back;
        *edit = cand;
        for net in unit {
            gained.remove(&net);
            let names: Vec<&str> = groups_of(net)
                .into_iter()
                .filter(|&(i, _)| !met_now[i])
                .map(|(_, g)| g.name.as_str())
                .collect();
            notes.push(format!(
                "net {}: meanders removed — match group(s) {} cannot be met",
                base.nets[net.idx()].name,
                names.join(", ")
            ));
        }
    }
    notes
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::constraints::MatchBy;
    use ferroute_board::{LayerId, Track};
    use ferroute_drc::rules::{IssueKind, check_constraints};
    use ferroute_geom::Rect;

    /// Two nets routed as straight F.Cu runs between facing inner pads:
    /// P 28.4 mm long (y = 5 mm), N 18.4 mm (y = 12 mm).
    fn pair(skew: Coord) -> (Board, BoardEdit, NetId, NetId) {
        let mut b = BoardBuilder::new(mm(40), mm(20), 2);
        let p = b.net("D_P");
        let n = b.net("D_N");
        b.smd2("R1", pt10(50, 50), 0.0, NetId::NONE, p);
        b.smd2("R2", pt10(350, 50), 0.0, p, NetId::NONE);
        b.smd2("R3", pt10(50, 120), 0.0, NetId::NONE, n);
        b.smd2("R4", pt10(250, 120), 0.0, n, NetId::NONE);
        let mut board = b.build();
        for id in [p, n] {
            let c = &mut board.nets[id.idx()].constraints;
            c.match_group = Some("pair".into());
            c.skew_max = Some(skew);
        }
        let track = |a: Point, z: Point, net| Track {
            start: a,
            end: z,
            width: 250_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let edit = BoardEdit {
            new_tracks: vec![
                track(pt10(58, 50), pt10(342, 50), p),
                track(pt10(58, 120), pt10(242, 120), n),
            ],
            ..BoardEdit::default()
        };
        (board, edit, p, n)
    }

    /// Every corner of the net's copper is rounded: no two tracks meet at a shared endpoint
    /// unless they are collinear, and the net's arcs and tracks all have the given width.
    fn assert_rounded_corners(out: &Board, net: NetId, width: Coord) {
        let ts: Vec<&Track> = out.tracks.iter().filter(|t| t.net == net).collect();
        for (i, a) in ts.iter().enumerate() {
            for b in &ts[i + 1..] {
                for (p, q) in
                    [(a.start, b.start), (a.start, b.end), (a.end, b.start), (a.end, b.end)]
                {
                    if p != q {
                        continue;
                    }
                    let (u, v) = (a.end - a.start, b.end - b.start);
                    let cross =
                        i128::from(u.x) * i128::from(v.y) - i128::from(u.y) * i128::from(v.x);
                    assert_eq!(cross, 0, "mitred corner at {p:?}");
                }
            }
        }
        assert!(ts.iter().all(|t| t.width == width));
        assert!(out.arcs.iter().filter(|a| a.net == net).all(|a| a.width == width));
    }

    #[test]
    fn targets_follow_group_skew_min_and_max() {
        let (board, edit, p, n) = pair(mm(1));
        let after = after(&board, &edit);
        let t = length_targets(&after);
        assert_eq!(t.keys().copied().collect::<Vec<_>>(), vec![n]);
        assert_eq!(t[&n], mm(284) / 10 - mm(1) / 2, "longest − skew/2");
        let mut capped = after.clone();
        capped.nets[n.idx()].constraints.length_max = Some(mm(25));
        assert_eq!(length_targets(&capped)[&n], mm(25), "never beyond length_max");
        let mut min = after;
        min.nets[p.idx()].constraints.length_min = Some(mm(40));
        assert_eq!(length_targets(&min)[&p], mm(40) + 2_000);
    }

    #[test]
    fn meanders_match_a_pair_within_skew_and_stay_clean() {
        let (board, mut edit, p, n) = pair(mm(1) / 2);
        let before = net_lengths(&after(&board, &edit));
        let notes = tune_lengths(&board, &mut edit);
        assert_eq!(notes.len(), 1, "{notes:?}");
        let out = after(&board, &edit);
        let l = net_lengths(&out);
        assert_eq!(l[p.idx()], before[p.idx()], "the longest net is untouched");
        assert!(l[p.idx()] - l[n.idx()] <= mm(1) / 2, "spread {}", l[p.idx()] - l[n.idx()]);
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
        let drc = ferroute_drc::check(&out, &DrcConfig::default());
        assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
        assert_eq!(drc.connectivity.connections_missing, 0);
        assert!(quality::acute_angles(&out).is_empty());
        assert!(out.tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
        assert!(out.tracks.iter().all(|t| t.width == 250_000), "never narrowed");
        assert!(out.arcs.iter().all(|t| t.width == 250_000), "arcs never narrowed");
        assert!(!edit.new_arcs.is_empty(), "meander corners are true arcs");
        assert!(edit.new_arcs.iter().all(|a| a.net == n && a.origin == Origin::Routed));
        assert_rounded_corners(&out, n, 250_000);
        // A long run gets a low accordion, not tall fingers: bumps stay within 1.5 spacings
        // (1.125 mm) of N's original line at y = 12 mm.
        let dev =
            out.tracks.iter().filter(|t| t.net == n).flat_map(|t| [t.start.y, t.end.y]).chain(
                out.arcs.iter().filter(|a| a.net == n).flat_map(|a| [a.start.y, a.mid.y, a.end.y]),
            );
        assert!(dev.map(|y| (y - mm(12)).abs()).max() <= Some(1_125_000));
    }

    #[test]
    fn diagonal_runs_get_diagonal_meanders() {
        let (mut board, mut edit, _, n) = pair(mm(1) / 2);
        // N becomes one 45° run R3.2 (5.8, 12) → (11.8, 18) with a 12 mm minimum length.
        for net in &mut board.nets {
            net.constraints = ferroute_board::constraints::NetConstraints::default();
        }
        board.nets[n.idx()].constraints.length_min = Some(mm(12));
        let n_track = &mut edit.new_tracks[1];
        n_track.end = n_track.start + Point::new(mm(6), mm(6));
        let end = n_track.end;
        board.footprints[3].placement.pos = end + Point::new(800_000, 0);
        board.footprints[3].original = board.footprints[3].placement;
        let notes = tune_lengths(&board, &mut edit);
        assert_eq!(notes.len(), 1, "{notes:?}");
        let out = after(&board, &edit);
        assert!(net_lengths(&out)[n.idx()] >= mm(12));
        let drc = ferroute_drc::check(&out, &DrcConfig::default());
        assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
        assert_eq!(drc.connectivity.connections_missing, 0);
        assert!(quality::acute_angles(&out).is_empty());
        let n_tracks: Vec<_> = out.tracks.iter().filter(|t| t.net == n).collect();
        assert!(n_tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
        assert!(out.arcs.iter().filter(|a| a.net == n).count() > 5, "meandered with arcs");
        assert!(!edit.new_arcs.is_empty());
        assert_rounded_corners(&out, n, 250_000);
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
    }

    #[test]
    fn blocked_runs_are_left_alone_and_the_rule_stays_reported() {
        let (mut board, mut edit, _, n) = pair(mm(1) / 2);
        // Keep-outs hugging both sides of N's run: no room for any bump.
        for (y0, y1) in [(mm(10), 11_700_000), (12_300_000, mm(14))] {
            board.keepouts.push(ferroute_board::Keepout {
                area: ferroute_geom::Polygon::from_rect(Rect::new(
                    Point::new(mm(6), y0),
                    Point::new(mm(24), y1),
                )),
                layers: board.all_layers(),
                no_tracks: true,
                no_vias: true,
                no_pads: false,
                no_footprints: false,
                no_pours: false,
                owner: None,
            });
        }
        let original = edit.clone();
        assert!(tune_lengths(&board, &mut edit).is_empty());
        assert_eq!(edit, original);
        let issues = check_constraints(&after(&board, &edit));
        assert!(issues.iter().any(|i| matches!(i.kind, IssueKind::Skew { .. })), "{issues:?}");
        let _ = n;
    }

    #[test]
    fn meanders_that_cannot_meet_any_group_are_removed() {
        let (mut board, mut edit, _, n) = pair(mm(1) / 2);
        // N may grow only to 20 mm, far short of P's 28.4 mm: the pair can never match.
        board.nets[n.idx()].constraints.length_max = Some(mm(20));
        let original = edit.clone();
        let notes = tune_lengths(&board, &mut edit);
        assert_eq!(edit, original, "no pointless copper: {notes:?}");
        assert!(notes.iter().any(|n| n.contains("meanders removed")), "{notes:?}");
        let issues = check_constraints(&after(&board, &edit));
        assert!(issues.iter().any(|i| matches!(i.kind, IssueKind::Skew { .. })), "still reported");
    }

    #[test]
    fn two_pairs_inside_a_bus_are_all_matched() {
        let mut b = BoardBuilder::new(mm(40), mm(44), 2);
        let ids: Vec<NetId> = ["A_P", "A_N", "B_P", "B_N"].iter().map(|n| b.net(n)).collect();
        // (net, y mm, right pad x mm): routed run from 5.8 mm to right − 0.8 mm.
        let lines = [(ids[0], 5, 35), (ids[1], 12, 25), (ids[2], 25, 31), (ids[3], 32, 27)];
        for (k, &(net, y, x)) in lines.iter().enumerate() {
            b.smd2(&format!("L{k}"), pt10(50, y * 10), 0.0, NetId::NONE, net);
            b.smd2(&format!("R{k}"), pt10(x * 10, y * 10), 0.0, net, NetId::NONE);
        }
        let mut board = b.build();
        let g = |name: &str, skew, nets: &[NetId]| MatchGroup {
            name: name.into(),
            skew_max: skew,
            by: MatchBy::Length,
            nets: nets.to_vec(),
        };
        board.match_groups = vec![
            g("a", mm(1) / 2, &ids[..2]),
            g("b", mm(1) / 2, &ids[2..]),
            g("bus", mm(3) / 2, &ids),
        ];
        let track = |&(net, y, x): &(NetId, i64, i64)| Track {
            start: pt10(58, y * 10),
            end: pt10(x * 10 - 8, y * 10),
            width: 250_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let mut edit =
            BoardEdit { new_tracks: lines.iter().map(track).collect(), ..BoardEdit::default() };
        let notes = tune_lengths(&board, &mut edit);
        assert!(!notes.is_empty());
        let out = after(&board, &edit);
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
        let l = net_lengths(&out);
        for grp in &board.match_groups {
            let v: Vec<Coord> = grp.nets.iter().map(|n| l[n.idx()]).collect();
            assert!(v.iter().max().unwrap() - v.iter().min().unwrap() <= grp.skew_max);
        }
        let drc = ferroute_drc::check(&out, &DrcConfig::default());
        assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
        assert_eq!(drc.connectivity.connections_missing, 0);
        assert!(quality::acute_angles(&out).is_empty());
        assert!(!edit.new_arcs.is_empty(), "meander corners are true arcs");
        for &(net, ..) in &lines {
            assert_rounded_corners(&out, net, 250_000);
        }
    }
    /// Pair A 30 mm long, pair B two coupled 24 mm halves 0.45 mm apart (gap 0.2 mm); all four
    /// nets in one group with 0.5 mm skew.
    fn long_and_short_pair() -> (Board, BoardEdit, [NetId; 4]) {
        let mut b = BoardBuilder::new(mm(44), mm(30), 2);
        let ids = ["A_P", "A_N", "B_P", "B_N"].map(|n| b.net(n));
        let mut board = b.build();
        board.diff_pairs = [(ids[0], ids[1]), (ids[2], ids[3])]
            .map(|(p, n)| DiffPair {
                p,
                n,
                gap: 200_000,
                width: None,
                max_uncoupled: None,
                skew_max: Some(100_000),
                route_uncoupled: false,
                zdiff_mohm: None,
            })
            .to_vec();
        board.match_groups = vec![group("eth", MatchBy::Length, mm(1) / 2, &ids)];
        let line = |net, y: Coord, x1: Coord| Track {
            start: Point::new(mm(5), y),
            end: Point::new(x1, y),
            width: 250_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let new_tracks = vec![
            line(ids[0], mm(5), mm(35)),
            line(ids[1], mm(5) + 450_000, mm(35)),
            line(ids[2], mm(18), mm(29)),
            line(ids[3], mm(18) + 450_000, mm(29)),
        ];
        (board, BoardEdit { new_tracks, ..BoardEdit::default() }, ids)
    }

    #[test]
    fn a_short_pair_is_lengthened_as_one_coupled_unit() {
        let (board, mut edit, ids) = long_and_short_pair();
        let notes = tune_lengths(&board, &mut edit);
        assert_eq!(notes.len(), 2, "both halves of B: {notes:?}");
        let out = after(&board, &edit);
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
        let l = net_lengths(&out);
        assert!((l[ids[2].idx()] - l[ids[3].idx()]).abs() < 1_000, "equal halves: {l:?}");
        let m = ferroute_drc::pairs::pair_metrics(&out, &board.diff_pairs[1]).expect("routed");
        assert!(m.min_gap >= Some(200_000) && m.max_gap <= Some(200_002), "gap kept: {m:?}");
        assert!(m.uncoupled() < 400_000, "coupled but for the corner slack: {m:?}");
        let drc = ferroute_drc::check(&out, &DrcConfig::default());
        assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
        assert!(quality::acute_angles(&out).is_empty());
        for net in [ids[2], ids[3]] {
            assert_rounded_corners(&out, net, 250_000);
        }
    }

    /// A keep-out for tracks.
    fn wall(board: &mut Board, (x0, y0): (Coord, Coord), (x1, y1): (Coord, Coord)) {
        board.keepouts.push(ferroute_board::Keepout {
            area: ferroute_geom::Polygon::from_rect(Rect::new(
                Point::new(x0, y0),
                Point::new(x1, y1),
            )),
            layers: board.all_layers(),
            no_tracks: true,
            no_vias: true,
            no_pads: false,
            no_footprints: false,
            no_pours: false,
            owner: None,
        });
    }

    #[test]
    fn bumps_move_to_the_free_end_of_a_run() {
        let (mut board, mut edit, _, n) = pair(mm(1) / 2);
        // N (5.8 → 24.2 mm at y = 12) is walled in but for its last 7 mm.
        wall(&mut board, (mm(6), mm(8)), (mm(17), 11_700_000));
        wall(&mut board, (mm(6), 12_300_000), (mm(17), mm(16)));
        tune_lengths(&board, &mut edit);
        let out = after(&board, &edit);
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
        assert!(edit.new_arcs.iter().all(|a| a.net == n && a.start.x > mm(17)));
    }

    #[test]
    fn a_net_that_takes_the_others_room_is_tuned_differently() {
        // A sets the length. B (first in order) and C face each other over a 3 mm strip and
        // are walled in outside; B also has room on its other side, C has not. Both need
        // 5 mm: B's bumps must go outward to leave the strip to C.
        let mut b = BoardBuilder::new(mm(40), mm(30), 2);
        let ids = ["A", "B", "C"].map(|n| b.net(n));
        let mut board = b.build();
        board.match_groups = vec![group("bus", MatchBy::Length, mm(1) / 2, &ids)];
        let line = |net, y, x1| Track {
            start: Point::new(mm(5), y),
            end: Point::new(x1, y),
            width: 250_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let mut worst = Vec::new();
        for flip in [1, -1] {
            let at = |dy: Coord| mm(16) + flip * dy;
            let new_tracks = vec![
                line(ids[0], mm(2), mm(16)),
                line(ids[1], at(0), mm(11)),
                line(ids[2], at(mm(2)), mm(11)),
            ];
            let mut b2 = board.clone();
            let (y0, y1) = (at(2_300_000), at(mm(8)));
            wall(&mut b2, (mm(4), y0.min(y1)), (mm(13), y0.max(y1)));
            let mut edit = BoardEdit { new_tracks, ..BoardEdit::default() };
            tune_lengths(&b2, &mut edit);
            let out = after(&b2, &edit);
            worst.extend(check_constraints(&out));
            let drc = ferroute_drc::check(&out, &DrcConfig::default());
            assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
        }
        assert!(worst.is_empty(), "{worst:?}");
    }

    #[test]
    fn legs_of_a_meander_are_told_from_plain_runs() {
        let (_, edit, p, _) = pair(mm(1));
        let on = |a, b| {
            on_a_leg(&edit.new_tracks, &Track { start: a, end: b, ..edit.new_tracks[0].clone() })
        };
        assert!(!on(pt10(100, 50), pt10(200, 50)), "rest of the run");
        assert!(on(pt10(100, 50), pt10(100, 60)), "a leg");
        assert!(on(pt10(100, 60), pt10(200, 60)), "a top");
        assert_eq!(edit.new_tracks[0].net, p);
    }

    #[test]
    fn a_pair_at_its_pin_pitch_is_meandered_at_that_pitch() {
        let (board, mut edit, ids) = long_and_short_pair();
        // Pair B runs 0.7 mm apart (gap 0.45 mm), as between fine-pitch pins.
        for t in edit.new_tracks.iter_mut().filter(|t| t.net == ids[3]) {
            t.start.y += 250_000;
            t.end.y += 250_000;
        }
        tune_lengths(&board, &mut edit);
        let out = after(&board, &edit);
        let l = net_lengths(&out);
        assert!((l[ids[0].idx()] - l[ids[2].idx()]).abs() <= mm(1) / 2);
        let m = ferroute_drc::pairs::pair_metrics(&out, &board.diff_pairs[1]).expect("routed");
        assert_eq!((m.min_gap, m.max_gap), (Some(450_000), Some(450_000)));
        assert!(m.uncoupled() < 400_000, "{m:?}");
    }

    #[test]
    fn futile_coupled_meanders_are_removed_from_both_halves() {
        let (mut board, mut edit, ids) = long_and_short_pair();
        for net in [ids[2], ids[3]] {
            board.nets[net.idx()].constraints.length_max = Some(mm(27));
        }
        let original = edit.clone();
        let notes = tune_lengths(&board, &mut edit);
        assert!(notes.iter().any(|n| n.contains("meanders removed")), "{notes:?}");
        assert_eq!(edit.new_arcs, original.new_arcs);
        assert_eq!(net_lengths(&after(&board, &edit)), net_lengths(&after(&board, &original)));
    }

    #[test]
    fn existing_copper_that_is_too_short_is_named_not_tuned() {
        let (mut board, mut edit, ids) = long_and_short_pair();
        let (new, old): (Vec<Track>, Vec<Track>) =
            edit.new_tracks.drain(..).partition(|t| t.net == ids[0] || t.net == ids[1]);
        board.tracks = old.into_iter().map(|t| Track { origin: Origin::Existing, ..t }).collect();
        edit.new_tracks = new;
        let before = edit.clone();
        let notes = tune_lengths(&board, &mut edit);
        assert_eq!(edit, before);
        assert_eq!(notes.len(), 2, "{notes:?}");
        assert!(
            notes[0].contains("--ripup-nets 'B_P'") && notes[0].contains("5.75 mm"),
            "{notes:?}"
        );
    }

    /// 4-layer board, two nets of equal physical length (20 mm): P is all on F.Cu, N runs
    /// 10 mm on In1.Cu between two through vias (slower stripline + 2 barrels).
    fn inner_layer_pair() -> (Board, BoardEdit, NetId, NetId) {
        let (board, edit, [p, n, _]) = inner_layer_nets(false);
        (board, edit, p, n)
    }

    /// [`inner_layer_pair`] plus (if `with_q`) CLK, a 10 mm F.Cu-only run at y = 20 mm.
    fn inner_layer_nets(with_q: bool) -> (Board, BoardEdit, [NetId; 3]) {
        let mut b = BoardBuilder::new(mm(40), mm(30), 4);
        let p = b.net("D_P");
        let n = b.net("D_N");
        let q = if with_q { b.net("CLK") } else { NetId::NONE };
        if with_q {
            b.smd2("R5", pt10(50, 200), 0.0, NetId::NONE, q);
            b.smd2("R6", pt10(166, 200), 0.0, q, NetId::NONE);
        }
        b.smd2("R1", pt10(50, 50), 0.0, NetId::NONE, p);
        b.smd2("R2", pt10(266, 50), 0.0, p, NetId::NONE);
        b.smd2("R3", pt10(50, 120), 0.0, NetId::NONE, n);
        b.smd2("R4", pt10(266, 120), 0.0, n, NetId::NONE);
        let board = b.build();
        let track = |a: Point, z: Point, layer: u8, net| Track {
            start: a,
            end: z,
            width: 250_000,
            layer: LayerId(layer),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let via = |at: Point| ferroute_board::Via {
            pos: at,
            diameter: 600_000,
            drill: 300_000,
            kind: ferroute_board::ViaKind::Through,
            layers: board.all_layers(),
            net: n,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        };
        let mut edit = BoardEdit {
            new_tracks: vec![
                track(pt10(58, 50), pt10(258, 50), 0, p),
                track(pt10(58, 120), pt10(108, 120), 0, n),
                track(pt10(108, 120), pt10(208, 120), 1, n),
                track(pt10(208, 120), pt10(258, 120), 0, n),
            ],
            new_vias: vec![via(pt10(108, 120)), via(pt10(208, 120))],
            ..BoardEdit::default()
        };
        if with_q {
            edit.new_tracks.push(track(pt10(58, 200), pt10(158, 200), 0, q));
        }
        (board, edit, [p, n, q])
    }

    fn group(name: &str, by: MatchBy, skew_max: Coord, nets: &[NetId]) -> MatchGroup {
        MatchGroup { name: name.into(), skew_max, by, nets: nets.to_vec() }
    }

    fn delay_spread(b: &Board, p: NetId, n: NetId) -> i64 {
        let d = net_delays_fs(b);
        (d[p.idx()] - d[n.idx()]).abs()
    }

    #[test]
    fn equal_length_nets_differ_in_delay_and_delay_tuning_fixes_it() {
        let (mut board, mut edit, p, n) = inner_layer_pair();
        let start = after(&board, &edit);
        let l = net_lengths(&start);
        assert_eq!(l[p.idx()], l[n.idx()], "equal physical length");
        let skew_fs = 4_000; // 4 ps
        board.match_groups = vec![group("lenmatch", MatchBy::Length, mm(1) / 10, &[p, n])];
        assert!(check_constraints(&start).is_empty(), "length group met");
        board.match_groups = vec![group("delay", MatchBy::Delay, skew_fs, &[p, n])];
        let before = delay_spread(&after(&board, &edit), p, n);
        assert!(before > 25_000, "inner layer + vias add ≈ 30 ps: {before}");
        assert!(length_targets(&after(&board, &edit)).is_empty(), "length tuning sees nothing");
        assert_eq!(
            delay_targets(&after(&board, &edit)).keys().copied().collect::<Vec<_>>(),
            vec![p]
        );
        let notes = tune_lengths(&board, &mut edit);
        assert_eq!(notes.len(), 1, "{notes:?}");
        let out = after(&board, &edit);
        assert!(delay_spread(&out, p, n) <= skew_fs, "spread {}", delay_spread(&out, p, n));
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
        let drc = ferroute_drc::check(&out, &DrcConfig::default());
        assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
        assert!(quality::acute_angles(&out).is_empty());
        assert!(edit.new_arcs.iter().all(|a| a.net == p && a.layer == LayerId(0)));
        assert!(!edit.new_arcs.is_empty(), "rounded meander arcs");
        assert!(out.tracks.iter().chain(&edit.new_tracks).all(|t| t.width == 250_000));
        assert_rounded_corners(&out, p, 250_000);
    }

    #[test]
    fn nets_in_a_length_and_a_delay_group_satisfy_both() {
        let (mut board, mut edit, [p, n, q]) = inner_layer_nets(true);
        // CLK (10 mm, outer only) is 10 mm short and ≈ 70 ps too fast; the length group
        // raises it by length, the delay group by delay (P and CLK to N's ≈ 147 ps, i.e.
        // ≈ 6 mm longer than N), and each round changes what the other group sees.
        board.match_groups = vec![
            group("len", MatchBy::Length, mm(8), &[p, n, q]),
            group("delay", MatchBy::Delay, 4_000, &[p, n, q]),
        ];
        let notes = tune_lengths(&board, &mut edit);
        assert!(!notes.is_empty(), "{notes:?}");
        let out = after(&board, &edit);
        let l = net_lengths(&out);
        let ls = [l[p.idx()], l[n.idx()], l[q.idx()]];
        assert!(ls.iter().max().unwrap() - ls.iter().min().unwrap() <= mm(8), "{ls:?}");
        let d = net_delays_fs(&out);
        let ds = [d[p.idx()], d[n.idx()], d[q.idx()]];
        assert!(ds.iter().max().unwrap() - ds.iter().min().unwrap() <= 4_000, "{ds:?}");
        assert!(check_constraints(&out).is_empty(), "{:?}", check_constraints(&out));
        let drc = ferroute_drc::check(&out, &DrcConfig::default());
        assert_eq!(drc.introduced().count(), 0, "{:?}", drc.violations);
    }
}
