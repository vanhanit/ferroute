// SPDX-License-Identifier: AGPL-3.0-only
//! Crosstalk between fast traces side by side on one layer. First-order estimate (Johnson &
//! Graham, *High-Speed Digital Design*): two traces `s` apart, centre to centre, at height
//! `h` over their reference plane couple by at most `K = 1 / (1 + (s/h)²)` of the aggressor's
//! swing; a coupled stretch shorter than half the edge's length on the board couples in
//! proportion to its length: `K · 2·L / (v · t_rise)`, `v ≈ 150 mm/ns`.

use super::planes::Planes;
use super::{AuditConfig, Check, Finding, Level, fast, layer_name, mm, name};
use ferroute_board::{Board, LayerId, NetId, Track, autopair};
use ferroute_geom::{Coord, Point};
use std::collections::BTreeMap;

/// Signal speed on FR-4 (nm per ns).
const SPEED: f64 = 150e6;
/// Traces farther apart than this many heights couple by < 3 %.
const REACH: f64 = 6.0;

struct Coupled {
    /// Σ K · length (nm).
    sum: f64,
    peak: f64,
    length: f64,
    /// Longest side-by-side stretch, for the place that is reported.
    longest: f64,
    at: Point,
    layer: LayerId,
}

/// Length two parallel tracks run side by side and their centre distance.
fn side_by_side(a: &Track, b: &Track) -> Option<(f64, f64)> {
    let (d, e) = (a.end - a.start, b.end - b.start);
    let len = a.start.dist(a.end);
    if d.cross(e) != 0 || len == 0.0 || e.norm2() == 0 {
        return None;
    }
    #[allow(clippy::cast_precision_loss)]
    let (off, p0, p1) = (
        d.cross(b.start - a.start).unsigned_abs() as f64 / len,
        d.dot(b.start - a.start) as f64 / len,
        d.dot(b.end - a.start) as f64 / len,
    );
    let overlap = p0.max(p1).min(len) - p0.min(p1).max(0.0);
    (overlap > 0.0).then_some((overlap, off))
}

/// Estimates the noise every fast net picks up from every other one.
#[must_use]
pub fn check(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let levels: Vec<Option<Level>> = (0..board.nets.len())
        .map(|i| fast(board, NetId(u32::try_from(i).unwrap_or(u32::MAX))))
        .collect();
    let heights: Vec<f64> = (0..board.layer_count())
        .map(|l| {
            let h = planes.references(LayerId(l)).first().map(|r| r.1);
            #[allow(clippy::cast_precision_loss)]
            let h = h.unwrap_or(board.stackup.board_thickness) as f64;
            h
        })
        .collect();
    let mut tracks: Vec<(ferroute_geom::Rect, &Track)> = board
        .tracks
        .iter()
        .filter(|t| levels.get(t.net.idx()).is_some_and(Option::is_some))
        .map(|t| (ferroute_geom::Segment { a: t.start, b: t.end }.bbox(), t))
        .collect();
    tracks.sort_by_key(|(r, t)| (r.min.x, r.min.y, t.net, t.layer, t.start.x, t.start.y));
    let partners =
        |a: NetId, b: NetId| autopair::all_pairs(board).any(|p| p.contains(a) && p.contains(b));
    let mut found: BTreeMap<(NetId, NetId), Coupled> = BTreeMap::new();
    for (i, (ra, a)) in tracks.iter().enumerate() {
        let h = heights[usize::from(a.layer.0)].max(1.0);
        #[allow(clippy::cast_possible_truncation)]
        let reach = (REACH * h) as Coord;
        for (rb, b) in tracks[i + 1..].iter().take_while(|(r, _)| r.min.x <= ra.max.x + reach) {
            if a.net == b.net
                || a.layer != b.layer
                || rb.min.y > ra.max.y + reach
                || rb.max.y < ra.min.y - reach
            {
                continue;
            }
            let Some((length, s)) = side_by_side(a, b).filter(|x| x.1 <= REACH * h) else {
                continue;
            };
            let k = 1.0 / (1.0 + (s / h).powi(2));
            let c = found.entry((a.net.min(b.net), a.net.max(b.net))).or_insert(Coupled {
                sum: 0.0,
                peak: 0.0,
                length: 0.0,
                longest: 0.0,
                at: a.start,
                layer: a.layer,
            });
            c.sum += k * length;
            c.length += length;
            c.peak = c.peak.max(k);
            if length > c.longest {
                c.longest = length;
                c.at = Point::new((a.start.x + a.end.x) / 2, (a.start.y + a.end.y) / 2);
                c.layer = a.layer;
            }
        }
    }
    // One entry per pair of nets, for its faster (stronger) aggressor.
    let rise = |n: NetId| {
        board.nets[n.idx()].constraints.frequency_hz.filter(|&f| f > 0).map_or(
            cfg.rise_time_ns,
            |f| {
                #[allow(clippy::cast_precision_loss)]
                let period_ns = 1e9 / f as f64;
                period_ns / 10.0
            },
        )
    };
    let mut out = Vec::new();
    for ((a, b), c) in found {
        if partners(a, b) {
            continue;
        }
        let (aggressor, victim) = if rise(b) < rise(a) { (b, a) } else { (a, b) };
        let noise = (c.sum * 2.0 / (SPEED * rise(aggressor))).min(c.peak);
        if noise < cfg.crosstalk_note {
            continue;
        }
        let known = [a, b].iter().all(|n| levels[n.idx()] == Some(Level::Warning));
        let level =
            if known && noise >= cfg.crosstalk_warning { Level::Warning } else { Level::Note };
        out.push(Finding {
            level,
            check: Check::Crosstalk,
            net: victim,
            at: c.at,
            layer: Some(c.layer),
            value: noise * 100.0,
            limit: cfg.crosstalk_note * 100.0,
            message: format!(
                "nets {} and {} run side by side for {:.1} mm on {}: about {:.0} % coupled noise",
                name(board, victim),
                name(board, aggressor),
                mm(c.length),
                layer_name(board, c.layer),
                noise * 100.0
            ),
        });
    }
    out
}
