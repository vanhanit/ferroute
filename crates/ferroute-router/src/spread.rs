// SPDX-License-Identifier: AGPL-3.0-only
//! Wire spreading: fast traces that run side by side move apart where there is room.
//!
//! A segment between two bends slides sideways while its ends run along the lines of its
//! neighbours, so a slide adds no bend and no via and keeps the order of the wires. A slide
//! never makes a trace longer, nor shorter where a length rule or match group holds it. Each
//! is exactly legal and taken only if the wire's coupling
//! ([`ferroute_drc::electrical::crosstalk`]) falls. Sweeps over all wires go on until none
//! moves: a packed bundle opens from its outside in.

use crate::straighten::{Chain, Dynamic, Statics, moved_board, quality_with_overlaps, rebuild};
use ferroute_board::constraints::match_groups;
use ferroute_board::{Board, BoardEdit, Track};
use ferroute_drc::electrical::crosstalk::Coupling;
use ferroute_geom::{Coord, Point};

/// Sideways slides tried, largest first (nm).
const SLIDES: [Coord; 6] = [800_000, 400_000, 200_000, 100_000, 50_000, 25_000];
/// Sweeps over all wires at most.
const SWEEPS: usize = 32;
/// A slide pays if it takes at least this much off the coupled length (nm)…
const MIN_GAIN: f64 = 20_000.0;
/// …and at least this share of the segment's coupling.
const MIN_SHARE: f64 = 0.02;
/// Length a slide may change through rounding (nm).
const SAME_LENGTH: f64 = 100.0;

/// `edit` with its fast wires spread (see the module docs). `base` is the board before it.
#[must_use]
pub fn spread(base: &Board, edit: &BoardEdit) -> BoardEdit {
    let moved = moved_board(base, edit);
    let board = moved.as_ref();
    let Some(coupling) = Coupling::of(board) else { return edit.clone() };
    let st = Statics::new(board, edit);
    let mut dynamic = Dynamic::of(&edit.new_tracks);
    let mut chains = st.chains(&edit.new_tracks);
    // The halves of a pair keep their gap.
    chains.retain(|c| c.pts.len() > 3 && coupling.is_fast(c.net) && !coupling.is_paired(c.net));
    let fixed: Vec<&Track> = board.tracks.iter().filter(|t| coupling.is_fast(t.net)).collect();
    let mut matched: Vec<bool> =
        board.nets.iter().map(|n| n.constraints.length_min.is_some()).collect();
    for n in match_groups(board).iter().flat_map(|g| &g.nets) {
        matched[n.idx()] = true;
    }
    let pass = Pass { st: &st, coupling: &coupling, fixed: &fixed, matched };
    for _ in 0..SWEEPS {
        let mut any = false;
        for ch in &mut chains {
            for i in 1..ch.pts.len() - 2 {
                any |= pass.slide(&mut dynamic, ch, i);
            }
        }
        if !any {
            break;
        }
    }
    if !chains.iter().any(|c| c.changed) {
        return edit.clone();
    }
    let out = rebuild(edit, &chains);
    let (before, after) = (quality_with_overlaps(base, edit), quality_with_overlaps(base, &out));
    if after.worse_than(&before) {
        tracing::warn!(?before, ?after, "spreading made the result worse; keeping the input");
        return edit.clone();
    }
    out
}

struct Pass<'a> {
    st: &'a Statics<'a>,
    coupling: &'a Coupling<'a>,
    /// Fast tracks already on the board.
    fixed: &'a [&'a Track],
    /// Nets whose length has to stay as it is.
    matched: Vec<bool>,
}

impl Pass<'_> {
    /// Coupling (nm) of the polyline `pts` as copper of `ch`.
    fn coupled(&self, dynamic: &Dynamic, ch: &Chain, pts: &[Point]) -> f64 {
        let reach = self.coupling.reach(ch.layer);
        let mut sum = 0.0;
        for w in pts.windows(2) {
            let a = Track { start: w[0], end: w[1], ..ch.template.clone() };
            for t in self.fixed {
                sum += self.coupling.between(&a, t);
            }
            for id in dynamic.near(w[0], w[1], reach) {
                let s = &dynamic.segs[id as usize];
                if s.net != ch.net && s.layer == ch.layer {
                    let b = Track { start: s.a, end: s.b, net: s.net, ..a.clone() };
                    sum += self.coupling.between(&a, &b);
                }
            }
        }
        sum
    }

    /// Slides segment `i` of `ch` to the place with the least coupling, if one pays.
    fn slide(&self, dynamic: &mut Dynamic, ch: &mut Chain, i: usize) -> bool {
        let old = &ch.pts[i - 1..=i + 2];
        let now = self.coupled(dynamic, ch, old);
        if now < MIN_GAIN {
            return false;
        }
        let room = self.st.defects(dynamic, ch, i - 1, i + 2, old);
        // Below this a step between two opposite turns counts as an s-jog
        // ([`crate::topology::audit`] and `ferroute_drc::quality`, by class and by trace).
        let base = self.st.base;
        let rule = base.rules.class_of(base, ch.net);
        let width = rule.track_width.max(ch.template.width);
        let short = 2 * (width + rule.clearance.max(base.clearance_between(ch.net, ch.net)));
        let around = |mid: &[Point]| [&ch.pts[..i - 1], mid, &ch.pts[i + 3..]].concat();
        let jogs = steps(&around(old), short);
        // Copper that goes on past the chain's end (the board's own) can make a step of the
        // last leg, too.
        let n = ch.pts.len() - 1;
        let open = |k: usize| {
            let p = ch.pts[k];
            self.st.end_pad(ch, p).is_none() && self.st.via_diameter(ch, p).is_none()
        };
        let (open_start, open_end) = (i == 1 && open(0), i + 2 == n && open(n));
        #[allow(clippy::cast_precision_loss)]
        let shrinks =
            |c: &[Point], k: usize| c[k].dist(c[k + 1]) < old[k].dist(old[k + 1]).min(short as f64);
        let mut best: Option<(f64, Vec<Point>)> = None;
        for by in SLIDES.into_iter().flat_map(|s| [s, -s]) {
            let Some(cand) = slid(old, by, 2 * ch.template.width) else { continue };
            let longer = length(&cand) - length(old);
            if (open_start && shrinks(&cand, 0)) || (open_end && shrinks(&cand, 2)) {
                continue;
            }
            if longer > SAME_LENGTH || (self.matched[ch.net.idx()] && longer < -SAME_LENGTH) {
                continue;
            }
            let c = self.coupled(dynamic, ch, &cand);
            if now - c < MIN_GAIN.max(MIN_SHARE * now)
                || best.as_ref().is_some_and(|b| c >= b.0)
                || steps(&around(&cand), short) > jogs
                || self.st.exposes(ch, old, &cand)
                || !self.st.admissible(dynamic, ch, i - 1, i + 2, &cand)
                || self.st.defects(dynamic, ch, i - 1, i + 2, &cand) != room
            {
                continue;
            }
            best = Some((c, cand));
        }
        let Some((_, cand)) = best else { return false };
        ch.splice(dynamic, i - 1, i + 2, cand);
        true
    }
}

/// The four vertices `p` with the middle segment slid sideways by `by`, its ends on the lines
/// of the outer segments. `None` if that would shorten one of the three segments to less than
/// `min_leg` (one already shorter may only grow).
fn slid(p: &[Point], by: Coord, min_leg: Coord) -> Option<Vec<Point>> {
    let unit = |a: Point, b: Point| Point::new((b.x - a.x).signum(), (b.y - a.y).signum());
    let (u, d, v) = (unit(p[0], p[1]), unit(p[1], p[2]), unit(p[2], p[3]));
    // Steps along each outer line for the same sideways way: 1 or 2 units of cross product.
    let (cu, cv) = (Coord::try_from(d.cross(u)).ok()?, Coord::try_from(d.cross(v)).ok()?);
    if cu == 0 || cv == 0 {
        return None;
    }
    let (ku, kv) = (by * 2 / cu, by * 2 / cv);
    let a = Point::new(p[1].x + u.x * ku, p[1].y + u.y * ku);
    let b = Point::new(p[2].x + v.x * kv, p[2].y + v.y * kv);
    if unit(p[0], a) != u || unit(a, b) != d || unit(b, p[3]) != v {
        return None;
    }
    #[allow(clippy::cast_precision_loss)]
    let long = |q: Point, r: Point, was: f64| q.dist(r) >= was.min(min_leg as f64);
    let out = vec![p[0], a, b, p[3]];
    let kept = out.windows(2).zip(p.windows(2)).all(|(n, o)| long(n[0], n[1], o[0].dist(o[1])));
    kept.then_some(out)
}

/// Straight runs of `pts` shorter than `short` between two opposite turns.
fn steps(pts: &[Point], short: Coord) -> usize {
    let turn = |a: Point, b: Point, c: Point| (b - a).cross(c - b).signum();
    let mut runs: Vec<Point> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let [.., a, b] = runs[..]
            && turn(a, b, p) == 0
        {
            runs.pop();
        }
        runs.push(p);
    }
    #[allow(clippy::cast_precision_loss)]
    let is_short = |w: &[Point]| w[1].dist(w[2]) < short as f64;
    runs.windows(4)
        .filter(|w| is_short(w) && turn(w[0], w[1], w[2]) * turn(w[1], w[2], w[3]) < 0)
        .count()
}

fn length(pts: &[Point]) -> f64 {
    pts.windows(2).map(|w| w[0].dist(w[1])).sum()
}

#[cfg(test)]
mod tests;
