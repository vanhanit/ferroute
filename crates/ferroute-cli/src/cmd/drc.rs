// SPDX-License-Identifier: AGPL-3.0-only
//! `ferroute drc`.

use super::{item_label, load, out};
use anyhow::Result;
use ferroute_drc::{DrcConfig, check, summary};
use std::path::PathBuf;
use std::process::ExitCode;

#[derive(clap::Args, Debug)]
pub struct DrcArgs {
    /// Board to check (.kicad_pcb).
    pub board: PathBuf,
    /// Write the full report as JSON.
    #[arg(long)]
    pub json: Option<PathBuf>,
    /// Exit with status 1 on any violation.
    #[arg(long)]
    pub fail_on_violation: bool,
    /// Also exit with status 1 when connections are unrouted.
    #[arg(long)]
    pub fail_on_unconnected: bool,
    /// Include pad-to-pad clearance inside a footprint (library geometry).
    #[arg(long)]
    pub intra_footprint: bool,
}

/// Executes `ferroute drc`.
pub fn run(a: &DrcArgs) -> Result<ExitCode> {
    let kb = load(&a.board)?;
    let rep = check(
        &kb.board,
        &DrcConfig { skip_intra_footprint_pads: !a.intra_footprint, ..DrcConfig::default() },
    );
    let mut kinds: Vec<_> = summary(&rep).into_iter().collect();
    kinds.sort();
    out(&format!(
        "{}: {} violation(s){}, {} unrouted connection(s), completion {:.1}%",
        a.board.display(),
        rep.errors().count(),
        match rep.warnings().count() {
            0 => String::new(),
            w => format!(" + {w} warning(s)"),
        },
        rep.connectivity.connections_missing,
        rep.connectivity.completion() * 100.0
    ));
    for (k, n) in kinds {
        out(&format!("  {k:?}: {n}"));
    }
    if let Some(line) = super::loose_line(&kb.board) {
        out(&line);
    }
    let places = ferroute_drc::quality::places(&kb.board);
    let quality = ferroute_drc::quality::QualitySummary::of(&places);
    out(&super::quality_line(&quality));
    super::place_lines(&kb.board, &places).iter().for_each(|l| out(l));
    for v in rep.violations.iter().take(50) {
        let measured = if v.kind == ferroute_drc::ViolationKind::StarvedThermal {
            format!("{:.0} thermal spoke(s), {} needed", v.actual, v.required)
        } else {
            let required = ferroute_geom::units::nm_to_mm(v.required);
            format!("{:.4} mm < {required:.4} mm", v.actual / 1e6)
        };
        out(&format!(
            "  - {}{:?} {} ↔ {} at ({:.3}, {:.3}) mm: {measured}",
            if v.severity == ferroute_drc::Severity::Warning { "warning: " } else { "" },
            v.kind,
            item_label(&kb.board, v.a),
            v.b.map_or_else(String::new, |b| item_label(&kb.board, b)),
            ferroute_geom::units::nm_to_mm(v.at.x),
            ferroute_geom::units::nm_to_mm(v.at.y),
        ));
    }
    let dfm_cfg = ferroute_drc::dfm::DfmConfig::of(&kb.board);
    let dfm = ferroute_drc::dfm::check(&kb.board, &dfm_cfg);
    let balance = ferroute_drc::dfm::copper_balance(&kb.board, &dfm_cfg);
    let notes = dfm.len() + balance.notes.len();
    if notes > 0 {
        out(&format!("{notes} DFM note(s) (not violations):"));
    }
    for line in super::dfm_lines(&dfm, &kb.board) {
        out(&format!("  - dfm: {line}"));
    }
    for n in &balance.notes {
        out(&format!("  - dfm: {}", n.describe(&kb.board)));
    }
    if let Some(p) = &a.json {
        let mut v = serde_json::to_value(&rep)?;
        if let Some(o) = v.as_object_mut() {
            o.insert("quality".into(), serde_json::to_value(quality)?);
            o.insert("quality_places".into(), super::places_json(&kb.board, &places));
            o.insert("dfm".into(), serde_json::to_value(&dfm)?);
            o.insert("copper_balance".into(), serde_json::to_value(&balance)?);
        }
        std::fs::write(p, serde_json::to_string_pretty(&v)?)?;
    }
    let fail = (a.fail_on_violation && !rep.is_clean())
        || (a.fail_on_unconnected && rep.connectivity.connections_missing > 0);
    Ok(if fail { ExitCode::from(1) } else { ExitCode::SUCCESS })
}
