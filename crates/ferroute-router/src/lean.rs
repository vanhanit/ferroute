// SPDX-License-Identifier: AGPL-3.0-only
//! Other ways to negotiate a board whose first routing leaves connections open.
//!
//! * **Leaning layers.** Without a preferred direction, long tracks of both directions end
//!   up on the same layer and wall it off. Under a [`Lean`] every other signal layer favours
//!   horizontal tracks and the rest vertical ones, as on hand-routed two-layer boards: steps
//!   across the favoured direction cost twice as much, diagonal ones half as much again.
//! * **The pin raster.** On boards full of parts with equally spaced pins, a track passes
//!   between two pins only on the line midway between them. [`raster_pitch`] is the lattice
//!   pitch nearest to the usual one that has such lines.
//!
//! The attempts run side by side and the one that leaves the fewest connections open wins
//! ([`rank`]); a first routing with nothing open is never questioned.

use ferroute_board::Board;
use ferroute_geom::Coord;
use serde::{Deserialize, Serialize};

/// Which way the first signal layer leans; the following ones alternate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Lean {
    Horizontal,
    Vertical,
}

/// Step price across the favoured direction, and at 45° to it.
const ACROSS: f32 = 2.0;
const DIAGONAL: f32 = 1.5;

/// Step price per direction ([`ferroute_geom::Dir8::index`]) of one layer.
pub type DirCosts = [f32; 8];

/// Direction prices of every lattice layer; `plane[l]` tells which of them are planes, which
/// take no part in the alternation.
#[must_use]
pub fn dir_costs(lean: Lean, plane: &[bool]) -> Vec<DirCosts> {
    let mut horizontal = lean == Lean::Horizontal;
    plane
        .iter()
        .map(|&p| {
            if p {
                return [1.0; 8];
            }
            let h = horizontal;
            horizontal = !horizontal;
            std::array::from_fn(|d| match d % 4 {
                0 if h => 1.0,
                2 if !h => 1.0,
                0 | 2 => ACROSS,
                _ => DIAGONAL,
            })
        })
        .collect()
}

/// Fewest equal pin gaps that count as a raster.
const MIN_GAPS: usize = 16;

/// The lattice pitch near `pitch` with a line midway between the pins of the board's most
/// common pin raster, unless `pitch` itself has them.
#[must_use]
pub fn raster_pitch(board: &Board, pitch: Coord) -> Option<Coord> {
    let mut gaps: std::collections::BTreeMap<Coord, usize> = std::collections::BTreeMap::new();
    let mut parts: std::collections::BTreeMap<_, Vec<ferroute_geom::Point>> =
        std::collections::BTreeMap::new();
    for id in board.pad_ids().filter(|&id| !board.pad(id).layers.is_empty()) {
        parts.entry(board.pad(id).footprint).or_default().push(board.pad_position(id));
    }
    for pads in parts.values_mut() {
        for swap in [false, true] {
            let key = |p: &ferroute_geom::Point| if swap { (p.x, p.y) } else { (p.y, p.x) };
            pads.sort_unstable_by_key(key);
            for w in pads.windows(2) {
                let (a, b) = (key(&w[0]), key(&w[1]));
                if a.0 == b.0 && b.1 > a.1 {
                    *gaps.entry(b.1 - a.1).or_insert(0) += 1;
                }
            }
        }
    }
    let (&gap, &n) = gaps.iter().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))?;
    if n < MIN_GAPS || gap % (2 * pitch) == 0 {
        return None;
    }
    let near = |p: &Coord| p * 5 >= pitch * 4 && p * 20 <= pitch * 23;
    let halves = (1..=gap / pitch + 1).map(|k| 2 * k).filter(|k| gap % k == 0).map(|k| gap / k);
    halves.filter(near).min_by_key(|p| ((p - pitch).abs(), *p))
}

/// `(open connections, wire + 4 mm per via in µm)` of a result; the smaller one wins.
#[must_use]
pub fn rank(board: &Board, out: &crate::RouteOutcome) -> (usize, u64) {
    let mut done = board.clone();
    done.apply(&out.edit);
    let open = ferroute_drc::connectivity::analyse(&done, &ferroute_drc::copper_items(&done));
    let q = crate::detour::quality(board, out);
    (open.connections_missing, q.wire_um + 4000 * q.vias as u64)
}
