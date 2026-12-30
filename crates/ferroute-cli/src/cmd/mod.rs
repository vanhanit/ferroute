// SPDX-License-Identifier: AGPL-3.0-only
//! Subcommand implementations.

pub mod bench;
pub mod check;
pub mod drc;
pub mod dsn;
pub mod ipc;
pub mod render;
pub mod route;

use anyhow::{Context, Result};
use ferroute_board::{Board, Origin};
use ferroute_drc::{DrcReport, ItemRef, dfm::DfmIssue};
use ferroute_kicad::{KicadBoard, KicadError, read_board_file, read_board_file_for_check};
use ferroute_render::{Marker, RenderOptions};
use std::io::Write;
use std::path::Path;
use std::process::ExitCode;

/// Loads a board file (and its sibling `.kicad_pro`), printing reader warnings.
pub fn load(path: &Path) -> Result<KicadBoard> {
    warned(path, read_board_file(path))
}

/// [`load`] for a verdict: rules that are only partly understood are left out.
pub fn load_for_check(path: &Path) -> Result<KicadBoard> {
    warned(path, read_board_file_for_check(path))
}

fn warned(path: &Path, read: Result<KicadBoard, KicadError>) -> Result<KicadBoard> {
    let kb = read.with_context(|| format!("reading {}", path.display()))?;
    for w in counted(&kb.warnings) {
        tracing::warn!("{}: {w}", path.display());
    }
    for w in &kb.rules_warnings {
        eprintln!("rules warning: {w}");
    }
    Ok(kb)
}

/// Each message once, in the order of first appearance, with how often it came.
fn counted(messages: &[String]) -> Vec<String> {
    let mut seen: Vec<(&str, usize)> = Vec::new();
    for m in messages {
        match seen.iter_mut().find(|(s, _)| s == m) {
            Some((_, n)) => *n += 1,
            None => seen.push((m, 1)),
        }
    }
    let line =
        |(m, n): (&str, usize)| if n == 1 { m.to_owned() } else { format!("{m} ({n} times)") };
    seen.into_iter().map(line).collect()
}

/// Writes `text` to stdout (the CLI's only stdout channel).
pub fn out(text: &str) {
    let mut o = std::io::stdout().lock();
    let _ = writeln!(o, "{text}");
}

/// Human-readable label of a DRC item.
#[must_use]
pub fn item_label(board: &Board, it: ItemRef) -> String {
    match it {
        ItemRef::Pad(p) => {
            let pad = board.pad(p);
            format!("{}.{}", board.footprint(pad.footprint).reference, pad.number)
        }
        ItemRef::Track(t) => format!("track#{t}"),
        ItemRef::Arc(a) => format!("arc#{a}"),
        ItemRef::Via(v) => format!("via#{v}"),
        ItemRef::Footprint(f) => board.footprint(f).reference.clone(),
        ItemRef::Keepout(k) => {
            let of_rule = (k as usize).checked_sub(board.keepouts.len());
            match of_rule.and_then(|i| board.rule_keepouts.get(i)) {
                Some(r) => format!("rule '{}'", r.rule),
                None => format!("keepout#{k}"),
            }
        }
        ItemRef::Zone(z) => format!("zone#{z}"),
        ItemRef::BoardEdge => "board-edge".into(),
    }
}

/// Equal DFM issues listed one by one before they share a line.
const DFM_LISTED: usize = 3;

/// One line per DFM issue, or per kind of issue where many are equal (a via size below the
/// fab's usual ring gives one per via; the JSON report has them all).
pub fn dfm_lines(issues: &[DfmIssue], board: &Board) -> Vec<String> {
    let mut groups: Vec<(String, Vec<&DfmIssue>)> = Vec::new();
    for i in issues {
        let what = i.what();
        match groups.iter_mut().find(|g| g.0 == what) {
            Some(g) => g.1.push(i),
            None => groups.push((what, vec![i])),
        }
    }
    let line = |i: &DfmIssue| i.describe(&item_label(board, i.item));
    groups
        .iter()
        .flat_map(|(what, same)| {
            if same.len() <= DFM_LISTED {
                return same.iter().map(|i| line(i)).collect();
            }
            vec![format!("{} × {what}, first: {}", same.len(), item_label(board, same[0].item))]
        })
        .collect()
}

/// Render options with DRC markers and ratsnest from a report.
#[must_use]
pub fn render_opts(board: &Board, drc: &DrcReport, title: String) -> RenderOptions {
    RenderOptions {
        markers: drc
            .violations
            .iter()
            .map(|v| Marker {
                at: v.at,
                label: format!(
                    "{:?}: {} ↔ {}",
                    v.kind,
                    item_label(board, v.a),
                    v.b.map_or_else(String::new, |b| item_label(board, b))
                ),
            })
            .collect(),
        ratsnest: drc.connectivity.unconnected.iter().map(|u| (u.a, u.b)).collect(),
        moves: board
            .footprints
            .iter()
            .filter(|f| f.placement != f.original)
            .map(|f| (f.original.pos, f.placement.pos))
            .collect(),
        title: Some(title),
        highlight_routed: true,
        ..RenderOptions::default()
    }
}

/// `ferroute info`.
pub fn info() -> Result<ExitCode> {
    out(&format!(
        "ferroute {} (AGPL-3.0-only; commercial licences: COMMERCIAL.md)",
        env!("CARGO_PKG_VERSION")
    ));
    out(&format!("cpu threads: {}", rayon::current_num_threads()));
    #[cfg(feature = "gpu")]
    out(&format!(
        "gpu feature: enabled; adapter: {}",
        ferroute_gpu::adapter_info().unwrap_or_else(|| "none found".into())
    ));
    #[cfg(not(feature = "gpu"))]
    out("gpu feature: disabled at build time (rebuild with --features gpu)");
    match ferroute_gpu::select_backend(ferroute_gpu::BackendPreference::Auto) {
        Ok(b) => out(&format!("accelerator (auto): {}", b.name())),
        Err(e) => out(&format!("accelerator (auto): unavailable: {e}")),
    }
    Ok(ExitCode::SUCCESS)
}

/// Copper that reaches no pad of its net ([`ferroute_drc::connectivity::loose_copper`]), if
/// there is any: KiCad counts it among its unconnected items.
#[must_use]
pub fn loose_line(board: &ferroute_board::Board) -> Option<String> {
    let loose = ferroute_drc::connectivity::loose_copper(board);
    let place = |l: &ferroute_drc::connectivity::Loose| {
        format!(
            "{} at ({:.2}, {:.2}) mm",
            board.nets[l.net.idx()].name,
            ferroute_geom::units::nm_to_mm(l.at.x),
            ferroute_geom::units::nm_to_mm(l.at.y)
        )
    };
    let mut places: Vec<String> = loose.iter().take(8).map(place).collect();
    if loose.len() > places.len() {
        places.push(format!("{} more", loose.len() - places.len()));
    }
    (!loose.is_empty()).then(|| {
        format!(
            "{} track(s) or via(s) reach no pad of their net, KiCad counts them as unconnected too: {}",
            loose.len(),
            places.join("; ")
        )
    })
}

/// One-line rendering of the routing-quality counts (`ferroute_drc::quality::summary`).
#[must_use]
pub fn quality_line(q: &ferroute_drc::quality::QualitySummary) -> String {
    format!(
        "quality: acute {} right {} sliver {} near-pad-bend {} pad-wrap {} via-jog {} self-loop {} self-overlap {} s-jog {} excess-turn {} detour {}/{} (mild/severe) pad-hook {} loose-end {}",
        q.acute_angles,
        q.right_angles,
        q.slivers,
        q.near_pad_bends,
        q.pad_wraps,
        q.via_jogs,
        q.self_loops,
        q.self_overlaps,
        q.s_jogs,
        q.excess_turning,
        q.detour_mild,
        q.detour_severe,
        q.pad_hooks,
        q.loose_ends
    )
}

/// Places of a kind that the console names; the JSON report lists every one.
const PLACES_SHOWN: usize = 3;

/// One line per kind of routing defect: where the first ones are.
#[must_use]
pub fn place_lines(board: &Board, places: &[ferroute_drc::quality::Place]) -> Vec<String> {
    places
        .chunk_by(|a, b| a.kind == b.kind)
        .map(|of| {
            let at = |p: &ferroute_drc::quality::Place| {
                let layer = p.layer.and_then(|l| board.copper_layers.get(usize::from(l.0)));
                let layer = layer.map_or_else(String::new, |l| format!(" on {}", l.name));
                let mm = ferroute_geom::units::nm_to_mm;
                let net = &board.nets[p.net.idx()].name;
                format!("{net}{layer} at ({:.3}, {:.3}) mm", mm(p.at.x), mm(p.at.y))
            };
            let first: Vec<String> = of.iter().take(PLACES_SHOWN).map(at).collect();
            let more = match of.len().saturating_sub(PLACES_SHOWN) {
                0 => String::new(),
                n => format!("; and {n} more (--json lists them all)"),
            };
            let kind = serde_json::to_value(of[0].kind).unwrap_or_default();
            format!("  {}: {}{more}", kind.as_str().unwrap_or_default(), first.join("; "))
        })
        .collect()
}

/// Where copper of this run ends in nothing, and how much of what was there before does.
pub fn loose_end_lines(board: &Board) -> Vec<String> {
    use ferroute_drc::{ItemRef, quality};
    let routed = |i: ItemRef| match i {
        ItemRef::Track(k) => board.tracks[k as usize].origin == Origin::Routed,
        ItemRef::Arc(k) => board.arcs[k as usize].origin == Origin::Routed,
        ItemRef::Via(k) => board.vias[k as usize].origin == Origin::Routed,
        _ => false,
    };
    let ends = quality::loose_ends(board).into_iter();
    let (own, given): (Vec<_>, Vec<_>) =
        ends.filter(|e| e.kind != quality::LooseKind::InPour).partition(|e| routed(e.item));
    let place = |e: quality::LooseEnd| {
        let layer = (e.kind != quality::LooseKind::Via).then_some(e.layer);
        quality::Place { kind: quality::Defect::LooseEnd, net: e.net, layer, at: e.at }
    };
    let mut lines = place_lines(board, &own.into_iter().map(place).collect::<Vec<_>>());
    if !given.is_empty() {
        let n = given.len();
        lines.push(format!("  loose-end: {n} at tracks and vias that were on the board before"));
    }
    lines
}

/// The places for a JSON report, with names and millimetres.
#[must_use]
pub fn places_json(board: &Board, places: &[ferroute_drc::quality::Place]) -> serde_json::Value {
    let mm = ferroute_geom::units::nm_to_mm;
    let one = |p: &ferroute_drc::quality::Place| {
        let layer = p.layer.and_then(|l| board.copper_layers.get(usize::from(l.0)));
        serde_json::json!({
            "kind": p.kind, "net": board.nets[p.net.idx()].name, "layer": layer.map(|l| &l.name),
            "x_mm": mm(p.at.x), "y_mm": mm(p.at.y),
        })
    };
    places.iter().map(one).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_drc::dfm::DfmKind;

    #[test]
    fn a_repeated_warning_is_printed_once_with_its_count() {
        let m = ["b", "a", "b", "b"].map(String::from);
        assert_eq!(counted(&m), ["b (3 times)", "a"]);
    }

    #[test]
    fn many_equal_dfm_issues_share_a_line() {
        let ring = |via, actual| DfmIssue {
            kind: DfmKind::AnnularRing { actual, required: 130_000 },
            item: ItemRef::Via(via),
            at: ferroute_geom::Point::new(1_000_000, 2_000_000),
        };
        let mut issues: Vec<_> = (0..500).map(|v| ring(v, 100_000)).collect();
        issues.push(ring(500, 120_000));
        let board = Board::default();
        assert_eq!(
            dfm_lines(&issues, &board),
            [
                "500 × annular ring 0.1 mm < required 0.13 mm, first: via#0",
                "via#500 at (1, 2) mm: annular ring 0.12 mm < required 0.13 mm",
            ]
        );
    }
}
