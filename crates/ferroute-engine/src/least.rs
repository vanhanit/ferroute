// SPDX-License-Identifier: AGPL-3.0-only
//! Nets that go below the sizes of their classes ([`crate::PipelineConfig::board_minimums`]):
//! routed at the least sizes the board allows, each piece then gets back what has room.

use crate::PipelineResult;
use ferroute_board::constraints::{Sizes, is_beside_pad};
use ferroute_board::{Board, BoardEdit, NetId, PadId, Track, Via, ViaKind};
use ferroute_drc::{DrcConfig, ItemRef, check};
use ferroute_geom::units::format_mm;
use ferroute_geom::{Coord, Point};
use std::collections::{BTreeMap, BTreeSet};

/// Class sizes of the nets that may go below them.
pub(super) type FullSizes = BTreeMap<NetId, Sizes>;

/// Length of the pieces of a trace that get a width of their own (nm).
const PIECE: Coord = 1_000_000;

/// Gives the new traces and vias of the nets in `full` the sizes of their classes wherever
/// there is room, traces piece by piece: all of them at first, and what is then in breach of a
/// rule goes back.
pub(super) fn widen(board: &Board, edit: &mut BoardEdit, full: &FullSizes) {
    let size = |net: NetId| full.get(&net).copied().unwrap_or([0; 3]);
    let (tracks, vias) = (board.tracks.len(), board.vias.len());
    // The pieces of every trace, and what is as narrow or as small as before.
    let mut pieces: Vec<(usize, Track)> = Vec::new();
    for (k, t) in edit.new_tracks.iter().enumerate() {
        let n = if t.width < size(t.net)[0] { span(t) / PIECE } else { 0 }.max(1);
        let d = t.end - t.start;
        let at = |i| if i == n { t.end } else { t.start + Point::new(d.x / n * i, d.y / n * i) };
        pieces.extend((0..n).map(|i| (k, Track { start: at(i), end: at(i + 1), ..t.clone() })));
    }
    let small = edit.new_vias.clone();
    let mut wide: BTreeSet<usize> =
        (0..pieces.len()).filter(|&i| pieces[i].1.width < size(pieces[i].1.net)[0]).collect();
    let through = |v: &Via| v.kind == ViaKind::Through && v.diameter < size(v.net)[1];
    let mut large: BTreeSet<usize> = (0..small.len()).filter(|&i| through(&small[i])).collect();
    let cfg = DrcConfig { connectivity: false, courtyards: false, ..DrcConfig::default() };
    let with = |wide: &BTreeSet<usize>, large: &BTreeSet<usize>| {
        let width = |i: usize, t: &Track| if wide.contains(&i) { size(t.net)[0] } else { t.width };
        let new_tracks: Vec<Track> = (pieces.iter().enumerate())
            .map(|(i, (_, t))| Track { width: width(i, t), ..t.clone() })
            .collect();
        let mut new_vias = small.clone();
        for &i in large {
            [_, new_vias[i].diameter, new_vias[i].drill] = size(small[i].net);
        }
        BoardEdit { new_tracks, new_vias, zone_fills: Vec::new(), ..edit.clone() }
    };
    while !(wide.is_empty() && large.is_empty()) {
        let mut on = board.clone();
        on.apply(&with(&wide, &large));
        let before = (wide.len(), large.len());
        for v in check(&on, &cfg).violations {
            for item in std::iter::once(v.a).chain(v.b) {
                match item {
                    ItemRef::Track(i) => wide.remove(&(i as usize).wrapping_sub(tracks)),
                    ItemRef::Via(i) => large.remove(&(i as usize).wrapping_sub(vias)),
                    _ => false,
                };
            }
        }
        if (wide.len(), large.len()) == before {
            break;
        }
    }
    if wide.is_empty() && large.is_empty() {
        return;
    }
    // Pieces of one trace that ended at the same width are one again.
    let done = with(&wide, &large);
    let mut merged: Vec<(usize, Track)> = Vec::new();
    for ((k, _), t) in pieces.iter().zip(done.new_tracks) {
        match merged.last_mut() {
            Some((l, last)) if l == k && last.width == t.width => last.end = t.end,
            _ => merged.push((*k, t)),
        }
    }
    edit.new_tracks = merged.into_iter().map(|(_, t)| t).collect();
    edit.new_vias = done.new_vias;
}

fn span(t: &Track) -> Coord {
    let d = t.end - t.start;
    d.x.abs().max(d.y.abs())
}

/// Notes what the run made smaller than the classes ask for.
pub(super) fn name_them(res: &mut PipelineResult) {
    let Some(full) = res.staged.as_ref().map(|s| s.full_sizes.clone()) else { return };
    let (b, mut of) = (&res.board_after, Vec::new());
    for (net, [width, diameter, drill]) in full {
        // A narrow start beside a pad is allowed anyway.
        let neck = |t: &Track| {
            let pads = (0..).map(PadId).take(b.pads.len()).filter(|&p| b.pad(p).net == net);
            2 * t.width >= width && pads.into_iter().any(|p| is_beside_pad(b, p, t.start, t.end))
        };
        let thin: Vec<&Track> = res
            .edit
            .new_tracks
            .iter()
            .filter(|t| t.net == net && t.width < width && !neck(t))
            .collect();
        let mut what = Vec::new();
        if let Some(least) = thin.iter().map(|t| t.width).min() {
            let mm = thin.iter().map(|t| t.start.dist(t.end)).sum::<f64>() / 1e6;
            let (least, width) = (format_mm(least), format_mm(width));
            what.push(format!("{mm:.1} mm at {least} mm instead of {width}"));
        }
        let small = |v: &&Via| v.net == net && v.diameter < diameter && v.kind == ViaKind::Through;
        let vias: Vec<&Via> = res.edit.new_vias.iter().filter(small).collect();
        if let Some(v) = vias.first() {
            let [d, h, d0, h0] = [v.diameter, v.drill, diameter, drill].map(format_mm);
            what.push(format!("{} via(s) of {d}/{h} mm instead of {d0}/{h0}", vias.len()));
        }
        if !what.is_empty() {
            of.push(format!("{} ({})", b.nets[net.idx()].name, what.join(", ")));
        }
    }
    if !of.is_empty() {
        let nets = of.join(", ");
        res.rule_notes.push(format!("below the sizes of their classes, as allowed: {nets}"));
    }
}
