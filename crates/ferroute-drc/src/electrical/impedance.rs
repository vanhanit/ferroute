// SPDX-License-Identifier: AGPL-3.0-only
//! Differential impedance of the routed pairs, from their real width, gap and copper
//! thickness and the distance to the nearest plane (field solver,
//! [`ferroute_board::electrical::field`]).
//!
//! The target is the pair's `zdiff_ohm` rule, else what its name stands for: 90 Ω for USB,
//! 100 Ω for Ethernet, HDMI and LVDS. Pairs with neither are not judged. Solder mask is not
//! modelled; it lowers the impedance of an outer pair by a few per cent more.

use super::planes::Planes;
use super::{AuditConfig, Check, Finding, Level, has_token, layer_name, mm, name};
use crate::pairs::{COUPLING_REACH, beside};
use ferroute_board::electrical::field;
use ferroute_board::{Board, DiffPair, LayerId, Track, autopair};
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
            longest = (
                length,
                Point::new(
                    Coord::midpoint(p.start.x, p.end.x),
                    Coord::midpoint(p.start.y, p.end.y),
                ),
            );
        }
    }
    (out, longest.1)
}

/// Differential impedance of a pair of cross-section `(w, s)` on `layer`; `None` without a
/// plane next to it.
fn zdiff(board: &Board, planes: &Planes<'_>, layer: LayerId, (w, s): Shape) -> Option<f64> {
    let refs = planes.references(layer);
    let t = *board.stackup.copper_thickness.get(usize::from(layer.0))?;
    let er = board.stackup.outer_h_er(layer, board.layer_count()).1;
    let above = refs.iter().find(|r| r.0 < layer).map(|r| r.1);
    let below = refs.iter().find(|r| r.0 > layer).map(|r| r.1);
    match (above, below) {
        (Some(a), Some(b)) => {
            field::coupled_stripline(w, s, b, a + b + t, t, er).map(|(_, odd)| 2.0 * odd)
        }
        (Some(h), None) | (None, Some(h)) => field::microstrip_zdiff(w, s, h, t, er),
        (None, None) => None,
    }
}

pub fn check(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let mut out = Vec::new();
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
            let Some(z) = zdiff(board, planes, layer, shape) else { continue };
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
