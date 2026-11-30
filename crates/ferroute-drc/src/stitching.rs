// SPDX-License-Identifier: AGPL-3.0-only
//! Warnings for pour nets whose routed result has fewer stitching vias near a footprint than
//! the current needs (`ferroute_board::stitch::pour_via_requirements`). Never a violation:
//! the board is legal, but a high-current pour connection may be under-built.

use ferroute_board::{Board, stitch};
use ferroute_geom::{Coord, Rect};

/// Search radius around the footprint's pads of the net for counting stitching vias.
const NEAR: Coord = 3_000_000;

/// One warning per requirement that `board` (after routing) does not meet.
#[must_use]
pub fn pour_via_warnings(board: &Board) -> Vec<String> {
    let mut out = Vec::new();
    for req in stitch::pour_via_requirements(board) {
        let pts: Vec<_> = req.pads.iter().map(|&p| board.pad_position(p)).collect();
        let Some(area) = Rect::from_points(&pts).map(|r| r.inflate(NEAR)) else { continue };
        let have = board.vias.iter().filter(|v| v.net == req.net && area.contains(v.pos)).count();
        if have < req.required as usize {
            out.push(format!(
                "pour net {}: {} has {have} stitching via(s), {} needed for {:.2} A ({})",
                board.nets[req.net.idx()].name,
                board.footprints[req.footprint.idx()].reference,
                req.required,
                req.current_a,
                req.assumptions
            ));
        }
    }
    out
}
