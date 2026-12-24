// SPDX-License-Identifier: AGPL-3.0-only
//! Impedance of the routed pairs, and of nets with an impedance rule, from their real width,
//! gap and copper thickness and the distance to the planes next to them (field solver,
//! [`ferroute_board::electrical::field`]).
//!
//! The target of a pair is its `zdiff_ohm` rule, else what its name stands for: 90 Ω for USB,
//! 100 Ω for Ethernet, HDMI and LVDS. Pairs with neither are not judged. Solder mask is not
//! modelled; it lowers the impedance of an outer pair by a few per cent more.

use super::planes::Planes;
use super::{AuditConfig, Check, Finding, Level, has_token, layer_name, mm, name};
use crate::pairs::{COUPLING_REACH, beside};
use ferroute_board::electrical::field;
use ferroute_board::{Board, DiffPair, LayerId, NetId, Track, autopair};
use ferroute_geom::{Coord, Point};
use std::collections::BTreeMap;

/// Coupled copper shorter than this per layer is not judged (nm).
const MIN_LENGTH: f64 = 2_000_000.0;

/// Target (Ω) of `pair` and how binding it is.
fn target(board: &Board, pair: &DiffPair) -> Option<(f64, Level)> {
    if let Some(z) = pair.zdiff_mohm {
        return Some((f64::from(z) / 1000.0, Level::Warning));
    }
    let up = name(board, pair.p).to_ascii_uppercase();
    let bare = up.rsplit('/').next().unwrap_or(&up);
    if up.contains("USB") || ["D+", "DP"].contains(&bare) {
        Some((90.0, Level::Note))
    } else if has_token(&up, &["ETH", "MDI", "HDMI", "LVDS"]) {
        Some((100.0, Level::Note))
    } else {
        None
    }
}

/// One coupled cross-section: width and gap (nm).
type Shape = (Coord, Coord);

/// Coupled length of every cross-section of `pair` on `layer`, and the middle of its longest
/// run.
fn shapes(board: &Board, pair: &DiffPair, layer: LayerId) -> (BTreeMap<Shape, f64>, Point) {
    let of = |n| board.tracks.iter().filter(move |t: &&Track| t.net == n && t.layer == layer);
    let reach = pair.gap.saturating_mul(COUPLING_REACH);
    let mut out = BTreeMap::new();
    let mut longest = (0.0, Point::ORIGIN);
    for (p, n) in of(pair.p).flat_map(|p| of(pair.n).map(move |n| (p, n))) {
        let Some(b) = beside(p, n, reach) else { continue };
        let length = (b.to - b.from) * p.start.dist(p.end);
        #[allow(clippy::cast_possible_truncation)]
        let gap = b.gap.round() as Coord;
        *out.entry((Coord::midpoint(p.width, n.width), gap)).or_insert(0.0) += length;
        if length > longest.0 {
            longest = (length, middle(p));
        }
    }
    (out, longest.1)
}

/// Where a trace on `layer` lies between the planes next to it.
struct Place {
    /// Distance to the plane above and below (nm); at least one is there.
    above: Option<Coord>,
    below: Option<Coord>,
    thickness: Coord,
    er: f64,
}

impl Place {
    /// `None` without a plane next to `layer`.
    fn of(board: &Board, planes: &Planes<'_>, layer: LayerId) -> Option<Self> {
        let refs = planes.references(layer);
        let (s, n) = (&board.stackup, board.layer_count());
        let above = refs.iter().find(|r| r.0 < layer).map(|r| r.1);
        let below = refs.iter().find(|r| r.0 > layer).map(|r| r.1);
        above.or(below)?;
        let thickness = *s.copper_thickness.get(usize::from(layer.0))?;
        let er = s.stripline_b_er(layer, n).map_or_else(|| s.outer_h_er(layer, n).1, |v| v.1);
        Some(Self { above, below, thickness, er })
    }

    /// Impedance (Ω) of a trace of width `w`; differential with a partner at gap `s`.
    fn impedance(&self, w: Coord, s: Option<Coord>) -> Option<f64> {
        let (t, er) = (self.thickness, self.er);
        match (self.above, self.below, s) {
            (Some(a), Some(b), Some(s)) => {
                field::coupled_stripline(w, s, b, a + b + t, t, er).map(|(_, odd)| 2.0 * odd)
            }
            (Some(a), Some(b), None) => field::stripline(w, b, a + b + t, t, er),
            (Some(h), None, Some(s)) | (None, Some(h), Some(s)) => {
                field::microstrip_zdiff(w, s, h, t, er)
            }
            (Some(h), None, None) | (None, Some(h), None) => {
                field::microstrip(w, h, t, er).map(|(z, _)| z)
            }
            (None, None, _) => None,
        }
    }
}

/// Single traces of nets with an impedance rule.
fn singles(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let mut out = Vec::new();
    for (i, net) in board.nets.iter().enumerate() {
        let Some(want) = net.constraints.impedance_mohm.map(|z| f64::from(z) / 1000.0) else {
            continue;
        };
        let id = NetId(u32::try_from(i).unwrap_or(u32::MAX));
        for layer in (0..board.layer_count()).map(LayerId) {
            let mut widths: BTreeMap<Coord, f64> = BTreeMap::new();
            let mut longest = (0.0, Point::ORIGIN);
            for t in board.tracks.iter().filter(|t| t.net == id && t.layer == layer) {
                let length = t.start.dist(t.end);
                *widths.entry(t.width).or_insert(0.0) += length;
                if length > longest.0 {
                    longest = (length, middle(t));
                }
            }
            if widths.values().sum::<f64>() < MIN_LENGTH {
                continue;
            }
            let Some((&w, _)) = widths.iter().max_by(|a, b| a.1.total_cmp(b.1)) else { continue };
            let Some(z) = Place::of(board, planes, layer).and_then(|p| p.impedance(w, None)) else {
                continue;
            };
            if (z / want - 1.0).abs() <= cfg.impedance {
                continue;
            }
            #[allow(clippy::cast_precision_loss)]
            let width = mm(w as f64);
            out.push(Finding {
                level: Level::Warning,
                check: Check::Impedance,
                net: id,
                at: longest.1,
                layer: Some(layer),
                value: z,
                limit: want,
                message: format!(
                    "net {}: about {z:.0} Ω on {} ({width:.3} mm trace); its rule asks for \
                     {want:.0} Ω",
                    name(board, id),
                    layer_name(board, layer),
                ),
            });
        }
    }
    out
}

fn middle(t: &Track) -> Point {
    Point::new(Coord::midpoint(t.start.x, t.end.x), Coord::midpoint(t.start.y, t.end.y))
}

pub fn check(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let mut out = singles(board, planes, cfg);
    for pair in autopair::all_pairs(board) {
        let Some((want, level)) = target(board, pair) else { continue };
        for layer in (0..board.layer_count()).map(LayerId) {
            let (shapes, at) = shapes(board, pair, layer);
            let length: f64 = shapes.values().sum();
            if length < MIN_LENGTH {
                continue;
            }
            // The cross-section most of the pair has; its bends and lead-ins differ briefly.
            let Some((&shape, _)) = shapes.iter().max_by(|a, b| a.1.total_cmp(b.1)) else {
                continue;
            };
            let place = Place::of(board, planes, layer);
            let Some(z) = place.and_then(|p| p.impedance(shape.0, Some(shape.1))) else {
                continue;
            };
            let off = (z / want - 1.0).abs();
            if off <= cfg.impedance {
                continue;
            }
            #[allow(clippy::cast_precision_loss)]
            let (w, s) = (mm(shape.0 as f64), mm(shape.1 as f64));
            let source = if level == Level::Warning { "its rule asks for" } else { "usual are" };
            out.push(Finding {
                level,
                check: Check::Impedance,
                net: pair.p,
                at,
                layer: Some(layer),
                value: z,
                limit: want,
                message: format!(
                    "pair {}: about {z:.0} Ω differential on {} ({w:.3} mm traces, {s:.3} mm \
                     gap); {source} {want:.0} Ω",
                    pair.name(board),
                    layer_name(board, layer),
                ),
            });
        }
    }
    out
}
