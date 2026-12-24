// SPDX-License-Identifier: AGPL-3.0-only
//! Intra-pair skew compensation. The outer trace of a coupled bend is longer than the inner
//! one; the shorter half gets a small accordion meander (true arcs, [`crate::meander`]) on a
//! straight run close to where the mismatch originates, bumping *away* from its partner so
//! the coupling of the rest of the pair is untouched. This module only builds the variants;
//! the pair router verifies each one with the exact oracle.

use crate::meander::{MeanderSpec, Piece};
use ferroute_board::pairs::DiffPair;
use ferroute_board::{ArcTrack, Track};
use ferroute_geom::{Coord, Point};

/// Copper lengths `(P, N)` of a pair's tracks and arcs (nm).
#[must_use]
pub fn lengths(tracks: &[Track], arcs: &[ArcTrack], pair: &DiffPair) -> (f64, f64) {
    let sum = |net| {
        tracks.iter().filter(|t| t.net == net).map(|t| t.start.dist(t.end)).sum::<f64>()
            + arcs.iter().filter(|a| a.net == net).map(ArcTrack::length).sum::<f64>()
    };
    (sum(pair.p), sum(pair.n))
}

/// Midpoint of a track.
fn mid_of(t: &Track) -> Point {
    Point::new((t.start.x + t.end.x) / 2, (t.start.y + t.end.y) / 2)
}

/// Most variants returned.
const MAX_VARIANTS: usize = 4;

/// Vertices where the trace of `tracks` (all one net) turns.
fn bends(tracks: &[&Track]) -> Vec<Point> {
    let mut out = Vec::new();
    for (i, a) in tracks.iter().enumerate() {
        for b in &tracks[i + 1..] {
            let (da, db) = (a.end - a.start, b.end - b.start);
            for (pa, pb, ua, ub) in [
                (a.end, b.start, da, db),
                (a.start, b.end, da, db),
                (a.end, b.end, da, db),
                (a.start, b.start, da, db),
            ] {
                if pa == pb && ua.cross(ub) != 0 {
                    out.push(pa);
                }
            }
        }
    }
    out
}

/// Variants of the pair copper in which the shorter half gains the length difference as one
/// meander on a straight run, nearest-to-the-mismatch run first. Each variant is the full
/// replacement `(tracks, arcs)` of the input. `w` is the trace width, `clearance` the pair's
/// clearance. Empty when the pair is balanced or no run can host a meander.
#[must_use]
pub fn variants(
    tracks: &[Track],
    arcs: &[ArcTrack],
    pair: &DiffPair,
    w: Coord,
    clearance: Coord,
) -> Vec<(Vec<Track>, Vec<ArcTrack>)> {
    let (lp, ln) = lengths(tracks, arcs, pair);
    let need = (lp - ln).abs();
    if need < 1_000.0 {
        return Vec::new();
    }
    let (short, long) = if lp < ln { (pair.p, pair.n) } else { (pair.n, pair.p) };
    let long_tracks: Vec<&Track> = tracks.iter().filter(|t| t.net == long).collect();
    let marks = bends(&long_tracks);
    let spacing = {
        let s = w + 2 * clearance;
        s + s % 2
    };
    // Runs of the short trace, nearest to a bend of the long one first (longest on ties).
    let mut runs: Vec<(f64, Coord, usize)> = Vec::new();
    for (i, t) in tracks.iter().enumerate().filter(|(_, t)| t.net == short) {
        let mid = mid_of(t);
        let near = marks.iter().map(|&m| mid.dist(m)).fold(f64::INFINITY, f64::min);
        #[allow(clippy::cast_possible_truncation)]
        let len = t.start.dist(t.end) as Coord;
        runs.push((if near.is_finite() { near } else { 0.0 }, -len, i));
    }
    runs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let partner: Vec<&Track> = tracks.iter().filter(|t| t.net == long).collect();
    let mut out = Vec::new();
    for (_, _, i) in runs {
        let t = &tracks[i];
        let mid = mid_of(t);
        // Bump away from the partner: the side whose normal points away from its nearest copper.
        let toward = partner
            .iter()
            .map(|p| mid_of(p))
            .min_by(|a, b| {
                a.dist(mid).partial_cmp(&b.dist(mid)).unwrap_or(std::cmp::Ordering::Equal)
            })
            .unwrap_or(mid)
            - mid;
        let u = Point::new((t.end.x - t.start.x).signum(), (t.end.y - t.start.y).signum());
        let n = Point::new(u.y, -u.x);
        let side: i8 = if n.dot(toward) > 0 { -1 } else { 1 };
        let Some(spec) = MeanderSpec::plan_run(
            t.start,
            t.end,
            need,
            spacing,
            4 * spacing,
            w + clearance,
            w,
            side,
        ) else {
            continue;
        };
        let Some(pieces) = spec.pieces(t.start, t.end) else { continue };
        let mut new_tracks = tracks.to_vec();
        let mut new_arcs = arcs.to_vec();
        let replacement: Vec<Track> = pieces
            .iter()
            .filter_map(|p| match *p {
                Piece::Line(a, b) => Some(Track { start: a, end: b, ..t.clone() }),
                Piece::Arc(_) => None,
            })
            .collect();
        new_tracks.splice(i..=i, replacement);
        new_arcs.extend(pieces.iter().filter_map(|p| match *p {
            Piece::Arc(a) => Some(ArcTrack {
                start: a.start,
                mid: a.mid,
                end: a.end,
                width: t.width,
                layer: t.layer,
                net: t.net,
                locked: t.locked,
                origin: t.origin,
            }),
            Piece::Line(..) => None,
        }));
        out.push((new_tracks, new_arcs));
        if out.len() >= MAX_VARIANTS {
            break;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::mm;
    use ferroute_board::{LayerId, NetId, Origin};

    fn tr(a: (i64, i64), b: (i64, i64), net: u32) -> Track {
        Track {
            start: Point::new(a.0, a.1),
            end: Point::new(b.0, b.1),
            width: 100_000,
            layer: LayerId(0),
            net: NetId(net),
            locked: false,
            origin: Origin::Routed,
        }
    }

    fn pair() -> DiffPair {
        DiffPair {
            p: NetId(1),
            n: NetId(2),
            gap: 200_000,
            width: None,
            max_uncoupled: None,
            skew_max: Some(50_000),
            route_uncoupled: false,
            zdiff_mohm: None,
        }
    }

    #[test]
    fn balanced_pairs_need_nothing() {
        let t = [tr((0, 0), (mm(20), 0), 1), tr((0, 300_000), (mm(20), 300_000), 2)];
        assert!(variants(&t, &[], &pair(), 100_000, 200_000).is_empty());
    }

    #[test]
    fn the_short_half_gets_a_rounded_meander_away_from_its_partner() {
        // N is 0.4 mm longer (a dog-leg); P (short) runs 20 mm, N runs below it.
        let t = [
            tr((0, 0), (mm(20), 0), 1),
            tr((0, 300_000), (mm(10), 300_000), 2),
            tr((mm(10), 300_000), (mm(10) + 200_000, 500_000), 2),
            tr((mm(10) + 200_000, 500_000), (mm(10) + 500_000, 500_000), 2),
            tr((mm(10) + 500_000, 500_000), (mm(20) + 900_000, 500_000), 2),
        ];
        let (lp, ln) = lengths(&t, &[], &pair());
        assert!(ln > lp);
        let v = variants(&t, &[], &pair(), 100_000, 200_000);
        assert!(!v.is_empty());
        let (tracks, arcs) = &v[0];
        assert!(!arcs.is_empty(), "rounded corners are true arcs");
        assert!(arcs.iter().all(|a| a.net == NetId(1)));
        // N sits at larger y, so P's bumps rise to negative y (away from N).
        assert!(tracks.iter().chain(&[]).filter(|t| t.net == NetId(1)).all(|t| t.start.y <= 0));
        let (lp2, ln2) = lengths(tracks, arcs, &pair());
        assert!((lp2 - ln2).abs() < 0.02 * (ln - lp), "{lp2} vs {ln2}");
    }
}
