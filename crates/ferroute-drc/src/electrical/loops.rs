// SPDX-License-Identifier: AGPL-3.0-only
//! Loop area of signals with a named return trace (`[[loop]]`): a sensor line and its
//! return, a shunt's Kelvin pair. Magnetic fields induce a voltage proportional to the area
//! between the two traces, whatever layers they run on, so the area is the distance from
//! one trace to the other, summed along the trace.

use super::{AuditConfig, Check, Finding, Level, mm, name};
use ferroute_board::{Board, BoardEdit, NetId, policy::LoopRule};
use ferroute_geom::Point;

/// Sampling step along a trace (nm).
const STEP: f64 = 250_000.0;
/// The loop price is in µm of trace at the weight of `RouteStats::quality_cost_um`'s
/// return-path term, which is this many times a trace's.
const RETURN_WEIGHT: f64 = 4.0;

/// The traces of the nets in a `[[loop]]` rule.
#[derive(Debug)]
pub struct Loops<'a> {
    rules: &'a [LoopRule],
    traces: Vec<(NetId, Vec<(Point, Point)>)>,
}

impl<'a> Loops<'a> {
    /// `None` without `[[loop]]` rules.
    #[must_use]
    pub fn of(board: &'a Board) -> Option<Self> {
        Self::with(board, &BoardEdit::default())
    }

    /// [`Loops::of`] `board` with the new traces of `edit`.
    #[must_use]
    pub fn with(board: &'a Board, edit: &BoardEdit) -> Option<Self> {
        let rules = board.policy.loops.as_slice();
        if rules.is_empty() {
            return None;
        }
        let mut nets: Vec<NetId> = rules.iter().flat_map(|r| [r.a, r.b]).collect();
        nets.sort_unstable();
        nets.dedup();
        let traces = nets.into_iter().map(|n| (n, trace(board, edit, n))).collect();
        Some(Self { rules, traces })
    }

    fn trace(&self, net: NetId) -> &[(Point, Point)] {
        self.traces.iter().find(|t| t.0 == net).map_or(&[], |t| &t.1)
    }

    /// Weighted price (nm of trace) of `segs`, copper of `net`, for running apart from its
    /// partner: what a search pays per step.
    #[must_use]
    pub fn price(&self, net: NetId, segs: &[(Point, Point)]) -> f64 {
        self.rules
            .iter()
            .filter_map(|r| r.partner(net).map(|p| (p, r)))
            .map(|(p, r)| area(segs, self.trace(p)) * 1e6 * r.weight())
            .sum()
    }

    /// Area (mm²) between the traces of each rule; `None` while one of them has none.
    #[must_use]
    pub fn areas(&self) -> Vec<Option<f64>> {
        let of = |r: &LoopRule| {
            let (a, b) = (self.trace(r.a), self.trace(r.b));
            // Seen from both sides: a trace much shorter than the other hides the rest.
            (!a.is_empty() && !b.is_empty()).then(|| area(a, b).max(area(b, a)))
        };
        self.rules.iter().map(of).collect()
    }
}

fn trace(board: &Board, edit: &BoardEdit, net: NetId) -> Vec<(Point, Point)> {
    let mut v: Vec<(Point, Point)> = board
        .tracks
        .iter()
        .chain(&edit.new_tracks)
        .filter(|t| t.net == net)
        .map(|t| (t.start, t.end))
        .collect();
    for a in board.arcs.iter().chain(&edit.new_arcs).filter(|a| a.net == net) {
        v.extend(a.geom().flatten(10_000.0).0.windows(2).map(|w| (w[0], w[1])));
    }
    v
}

/// Distance (nm) from `(x, y)` to the segment `s`.
#[allow(clippy::cast_precision_loss)]
fn distance((x, y): (f64, f64), s: (Point, Point)) -> f64 {
    let (ax, ay) = (s.0.x as f64, s.0.y as f64);
    let (dx, dy) = (s.1.x as f64 - ax, s.1.y as f64 - ay);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { ((x - ax) * dx + (y - ay) * dy) / len2 } else { 0.0 };
    let t = t.clamp(0.0, 1.0);
    let (ex, ey) = (x - ax - t * dx, y - ay - t * dy);
    (ex * ex + ey * ey).sqrt()
}

/// Area (mm²) swept from `from` to the nearest point of `to`; 0 if either is empty.
#[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn area(from: &[(Point, Point)], to: &[(Point, Point)]) -> f64 {
    if to.is_empty() {
        return 0.0;
    }
    let mut sum = 0.0;
    for &(a, b) in from {
        let len = a.dist(b);
        let n = (len / STEP).ceil().max(1.0);
        for k in 0..n as u32 {
            let t = (f64::from(k) + 0.5) / n;
            let at = (a.x as f64 + t * (b.x - a.x) as f64, a.y as f64 + t * (b.y - a.y) as f64);
            let d = to.iter().map(|&s| distance(at, s)).fold(f64::INFINITY, f64::min);
            sum += d * (len / n);
        }
    }
    sum / 1e12
}

/// Price (µm) of all loops of `board`, for [`super::return_path_um`].
#[must_use]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub fn loop_um(board: &Board) -> u64 {
    let Some(l) = Loops::of(board) else { return 0 };
    let priced = l.rules.iter().zip(l.areas()).map(|(r, a)| a.unwrap_or(0.0) * r.weight());
    (priced.sum::<f64>() * 1e3 / RETURN_WEIGHT).round() as u64
}

/// Reports the area of every loop: a warning over the rule's limit, else a note.
#[must_use]
pub fn check(board: &Board, _cfg: &AuditConfig) -> Vec<Finding> {
    let Some(l) = Loops::of(board) else { return Vec::new() };
    let mut out = Vec::new();
    for (r, area) in l.rules.iter().zip(l.areas()) {
        let Some(area) = area else { continue };
        let limit = r.max_area_um2.map(|a| a as f64 / 1e6);
        let over = limit.is_some_and(|m| area > m);
        let (mut far, mut at) = (0.0, l.trace(r.b)[0].0);
        for p in l.trace(r.b).iter().flat_map(|s| [s.0, s.1]) {
            let q = (p.x as f64, p.y as f64);
            let d = l.trace(r.a).iter().map(|&s| distance(q, s)).fold(f64::INFINITY, f64::min);
            if d > far {
                (far, at) = (d, p);
            }
        }
        let allowed = limit.map_or(String::new(), |m| format!(", {m:.1} mm² allowed"));
        out.push(Finding {
            level: if over { Level::Warning } else { Level::Note },
            check: Check::LoopArea,
            net: r.b,
            at,
            layer: None,
            value: area,
            limit: limit.unwrap_or(0.0),
            message: format!(
                "nets {} and {} enclose about {area:.1} mm²{allowed}; they are at most {:.1} mm apart",
                name(board, r.a),
                name(board, r.b),
                mm(far)
            ),
        });
    }
    out
}
