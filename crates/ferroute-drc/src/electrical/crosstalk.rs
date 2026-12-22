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

/// How strongly the board's fast nets couple: the measure behind [`check`], for passes that
/// move copper.
pub struct Coupling<'a> {
    board: &'a Board,
    levels: Vec<Option<Level>>,
    /// Height of each layer over its reference plane (nm).
    heights: Vec<f64>,
    /// The other half of a net's pair.
    partner: Vec<Option<NetId>>,
}

impl std::fmt::Debug for Coupling<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Coupling").field("heights", &self.heights).finish_non_exhaustive()
    }
}

impl<'a> Coupling<'a> {
    /// `None` where fewer than two nets are fast.
    #[must_use]
    pub fn of(board: &'a Board) -> Option<Self> {
        let c = Self::new(board, &Planes::of(board));
        (c.levels.iter().flatten().count() > 1).then_some(c)
    }

    fn new(board: &'a Board, planes: &Planes<'_>) -> Self {
        let nets = 0..u32::try_from(board.nets.len()).unwrap_or(u32::MAX);
        let mut partner = vec![None; board.nets.len()];
        for p in autopair::all_pairs(board) {
            partner[p.p.idx()] = Some(p.n);
            partner[p.n.idx()] = Some(p.p);
        }
        let heights = (0..board.layer_count()).map(|l| {
            let h = planes.references(LayerId(l)).first().map(|r| r.1);
            #[allow(clippy::cast_precision_loss)]
            let h = h.unwrap_or(board.stackup.board_thickness) as f64;
            h.max(1.0)
        });
        Self {
            levels: nets.map(|n| fast(board, NetId(n))).collect(),
            heights: heights.collect(),
            partner,
            board,
        }
    }

    /// Is `net` fast?
    #[must_use]
    pub fn is_fast(&self, net: NetId) -> bool {
        self.levels.get(net.idx()).is_some_and(Option::is_some)
    }

    /// Is `net` half of a differential pair?
    #[must_use]
    pub fn is_paired(&self, net: NetId) -> bool {
        self.partner.get(net.idx()).is_some_and(Option::is_some)
    }

    /// Centre distance (nm) beyond which traces on `layer` do not count as coupled.
    #[must_use]
    #[allow(clippy::cast_possible_truncation)]
    pub fn reach(&self, layer: LayerId) -> Coord {
        (REACH * self.heights[usize::from(layer.0)]) as Coord
    }

    /// Length `a` and `b` run side by side and the share `K` they couple by; `None` if they
    /// do not couple or their nets do not count (slow, the same, two halves of a pair).
    fn stretch(&self, a: &Track, b: &Track) -> Option<(f64, f64)> {
        if a.net == b.net
            || a.layer != b.layer
            || !self.is_fast(a.net)
            || !self.is_fast(b.net)
            || self.partner[a.net.idx()] == Some(b.net)
        {
            return None;
        }
        let h = self.heights[usize::from(a.layer.0)];
        let (length, s) = side_by_side(a, b).filter(|x| x.1 <= REACH * h)?;
        Some((length, 1.0 / (1.0 + (s / h).powi(2))))
    }

    /// Coupled length `K · L` (nm) of two tracks.
    #[must_use]
    pub fn between(&self, a: &Track, b: &Track) -> f64 {
        self.stretch(a, b).map_or(0.0, |(l, k)| l * k)
    }

    /// Every two tracks that couple, with their length side by side and `K`.
    fn each(&self, mut f: impl FnMut(&Track, &Track, f64, f64)) {
        let mut tracks: Vec<(ferroute_geom::Rect, &Track)> = self
            .board
            .tracks
            .iter()
            .filter(|t| self.is_fast(t.net))
            .map(|t| (ferroute_geom::Segment { a: t.start, b: t.end }.bbox(), t))
            .collect();
        tracks.sort_by_key(|(r, t)| (r.min.x, r.min.y, t.net, t.layer, t.start.x, t.start.y));
        for (i, (ra, a)) in tracks.iter().enumerate() {
            let reach = self.reach(a.layer);
            let near = tracks[i + 1..].iter().take_while(|(r, _)| r.min.x <= ra.max.x + reach);
            for (rb, b) in near {
                if rb.min.y > ra.max.y + reach || rb.max.y < ra.min.y - reach {
                    continue;
                }
                if let Some((length, k)) = self.stretch(a, b) {
                    f(a, b, length, k);
                }
            }
        }
    }
}

/// Coupled length `Σ K · L` (µm) between the fast nets of `board`.
#[must_use]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub fn coupled_um(board: &Board) -> u64 {
    let mut sum = 0.0;
    if let Some(c) = Coupling::of(board) {
        c.each(|_, _, length, k| sum += length * k);
    }
    (sum / 1e3).round() as u64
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
    let coupling = Coupling::new(board, planes);
    let levels = &coupling.levels;
    let mut found: BTreeMap<(NetId, NetId), Coupled> = BTreeMap::new();
    coupling.each(|a, b, length, k| {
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
    });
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
