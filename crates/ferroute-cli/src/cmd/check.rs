// SPDX-License-Identifier: AGPL-3.0-only
//! `ferroute check`: judges a board without routing it, whoever routed it: DRC, the
//! electrical rules of its nets, and electrical best practice.

use super::route::parse_rules;
use super::{item_label, load_for_check, out, quality_line, render_opts};
use anyhow::{Context, Result};
use ferroute_board::{Board, autopair, constraints, policy};
use ferroute_drc::electrical::{AuditConfig, Level, audit};
use ferroute_drc::{
    DrcConfig, ItemRef, Severity, Violation, ViolationKind, check, dfm, quality, rules, stitching,
};
use ferroute_geom::{Point, units::nm_to_mm};
use ferroute_render::Marker;
use serde::Serialize;
use std::path::PathBuf;
use std::process::ExitCode;

/// Shortfalls up to this (nm) are rounding, not design: `KiCad` tolerates the same 0.5 µm.
const ROUNDING: f64 = 500.0;
/// Lines printed per group; the JSON report has them all.
const SHOWN: usize = 50;

#[derive(clap::Args, Debug)]
pub struct CheckArgs {
    /// Board to check (.kicad_pcb). It is only read.
    pub board: PathBuf,
    /// Per-net electrical rules (TOML), as for `ferroute route`.
    #[arg(long)]
    pub rules: Option<PathBuf>,
    /// Write every finding as JSON.
    #[arg(long)]
    pub json: Option<PathBuf>,
    /// Write an SVG of the board with the errors and warnings marked.
    #[arg(long)]
    pub svg: Option<PathBuf>,
    /// Exit with status 1 on findings of this group or a worse one.
    #[arg(long, value_enum, default_value_t = FailOn::Never)]
    pub fail_on: FailOn,
}

/// Findings that make `ferroute check` fail.
#[derive(clap::ValueEnum, Copy, Clone, Debug, PartialEq, Eq)]
pub enum FailOn {
    Never,
    Error,
    Warning,
}

/// Group of a finding.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
enum Group {
    /// Breaks a rule of the board or of a net.
    Error,
    /// Breaks no rule, but likely a real problem.
    Warning,
    /// Worth a look.
    Note,
}

#[derive(Serialize)]
struct Entry {
    group: Group,
    check: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    at_mm: Option<[f64; 2]>,
    message: String,
    #[serde(skip)]
    at: Option<Point>,
}

impl Entry {
    fn new(group: Group, check: &str, at: Option<Point>, message: String) -> Self {
        let at_mm = at.map(|p| [nm_to_mm(p.x), nm_to_mm(p.y)]);
        Self { group, check: check.to_owned(), at_mm, message, at }
    }
}

/// Executes `ferroute check`.
pub fn run(a: &CheckArgs) -> Result<ExitCode> {
    let read = load_for_check(&a.board)?;
    let (mut board, unclear) = (read.board, read.unclear_rules);
    if let Some(path) = &a.rules {
        let text =
            std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        let parsed = parse_rules(&text).with_context(|| format!("in {}", path.display()))?;
        for w in parsed.apply(&mut board)? {
            out(&format!("rules warning: {w}"));
        }
    }
    // The same rule resolution as before routing.
    let mut rule_notes = autopair::resolve_auto_pairs(&mut board);
    rule_notes.extend(constraints::resolve(&mut board));
    rule_notes.extend(policy::rule_notes(&board));

    let drc = check(&board, &DrcConfig::default());
    let entries = findings(&board, &drc);
    let count = |g: Group| entries.iter().filter(|e| e.group == g).count();
    let (errors, warnings, notes) =
        (count(Group::Error), count(Group::Warning), count(Group::Note));
    out(&format!(
        "{}: {errors} error(s), {warnings} warning(s), {notes} note(s), completion {:.1}%",
        a.board.display(),
        drc.connectivity.completion() * 100.0
    ));
    for (g, title) in [
        (Group::Error, "errors (a rule is broken)"),
        (Group::Warning, "warnings (likely a problem)"),
        (Group::Note, "notes (worth a look)"),
    ] {
        print_group(&entries, g, title);
    }
    for r in &unclear {
        out(&format!("not checked: custom rule '{r}' (its condition is only partly understood)"));
    }
    let places = quality::places(&board);
    let q = quality::QualitySummary::of(&places);
    out(&quality_line(&q));
    super::place_lines(&board, &places).iter().for_each(|l| out(l));

    if let Some(p) = &a.json {
        let v = serde_json::json!({
            "errors": errors, "warnings": warnings, "notes": notes,
            "completion": drc.connectivity.completion(),
            "unrouted": drc.connectivity.connections_missing,
            "findings": entries, "rule_notes": rule_notes, "rules_not_checked": unclear, "quality": q,
            "quality_places": super::places_json(&board, &places),
        });
        std::fs::write(p, serde_json::to_string_pretty(&v)?)
            .with_context(|| format!("writing {}", p.display()))?;
    }
    if let Some(p) = &a.svg {
        let mut opts = render_opts(&board, &drc, a.board.display().to_string());
        opts.markers = entries
            .iter()
            .filter(|e| e.group < Group::Note)
            .filter_map(|e| Some(Marker { at: e.at?, label: e.message.clone() }))
            .collect();
        ferroute_render::write_svg(p, &board, &opts)?;
    }
    let fail = match a.fail_on {
        FailOn::Never => false,
        FailOn::Error => errors > 0,
        FailOn::Warning => errors + warnings > 0,
    };
    Ok(if fail { ExitCode::from(1) } else { ExitCode::SUCCESS })
}

fn print_group(entries: &[Entry], group: Group, title: &str) {
    let of: Vec<&Entry> = entries.iter().filter(|e| e.group == group).collect();
    if of.is_empty() {
        return;
    }
    out(&format!("{title}:"));
    for e in of.iter().take(SHOWN) {
        let at = e.at_mm.map_or_else(String::new, |[x, y]| format!(" at ({x:.3}, {y:.3}) mm"));
        out(&format!("  - [{}] {}{at}", e.check, e.message));
    }
    if of.len() > SHOWN {
        out(&format!("  … and {} more (--json lists them all)", of.len() - SHOWN));
    }
}

fn is_rounding(v: &Violation) -> bool {
    #[allow(clippy::cast_precision_loss)]
    let short = v.required as f64 - v.actual;
    v.kind == ViolationKind::Clearance && short <= ROUNDING
}

/// An item with its net, so that it can be found in the editor.
fn described(board: &Board, item: ItemRef) -> String {
    let (what, net) = match item {
        ItemRef::Track(i) => ("track", board.tracks[i as usize].net),
        ItemRef::Arc(i) => ("arc", board.arcs[i as usize].net),
        ItemRef::Via(i) => ("via", board.vias[i as usize].net),
        ItemRef::Zone(i) => ("pour", board.zones[i as usize].net),
        _ => return item_label(board, item),
    };
    match board.nets.get(net.idx()).map(|n| n.name.as_str()) {
        Some(n) if !n.is_empty() => format!("{what} of {n}"),
        _ => format!("{what} without a net"),
    }
}

/// Every finding, worst group first.
fn findings(board: &Board, drc: &ferroute_drc::DrcReport) -> Vec<Entry> {
    let mut v: Vec<Entry> = Vec::new();
    let (rounding, broken): (Vec<&Violation>, Vec<&Violation>) =
        drc.violations.iter().partition(|x| is_rounding(x));
    for x in &broken {
        let group = if x.severity == Severity::Warning { Group::Warning } else { Group::Error };
        let b = x.b.map_or_else(String::new, |b| format!(" and {}", described(board, b)));
        let measured = if x.kind == ViolationKind::StarvedThermal {
            format!(": {:.0} thermal spoke(s) reach the pour, {} needed", x.actual, x.required)
        } else if x.required > 0 {
            format!(": {:.4} mm, {:.4} mm needed", x.actual / 1e6, nm_to_mm(x.required))
        } else {
            String::new()
        };
        v.push(Entry::new(
            group,
            "drc",
            Some(x.at),
            format!("{:?}: {}{b}{measured}", x.kind, described(board, x.a)),
        ));
    }
    if !rounding.is_empty() {
        v.push(Entry::new(
            Group::Note,
            "drc",
            Some(rounding[0].at),
            format!("{} gap(s) miss their clearance by rounding only (< 0.5 µm)", rounding.len()),
        ));
    }
    let pour = |i: Option<ItemRef>| matches!(i, Some(ItemRef::Zone(_)));
    if broken.iter().any(|x| x.kind == ViolationKind::Short && (pour(Some(x.a)) || pour(x.b))) {
        v.push(Entry::new(
            Group::Note,
            "drc",
            None,
            "copper lies inside a pour of another net: the stored fill may be out of date; \
             refill the zones in KiCad (B), save and check again"
                .to_owned(),
        ));
    }
    for i in rules::check_constraints(board) {
        // A drifting pair gap shifts the impedance, but no clearance or length limit.
        let drift = matches!(i.kind, rules::IssueKind::PairGap { .. });
        let group = if drift { Group::Warning } else { Group::Error };
        v.push(Entry::new(group, "net-rule", None, i.describe(board)));
    }
    if drc.connectivity.connections_missing > 0 {
        v.push(Entry::new(
            Group::Warning,
            "unrouted",
            None,
            format!("{} connection(s) are not routed", drc.connectivity.connections_missing),
        ));
    }
    if let Some(line) = super::loose_line(board) {
        v.push(Entry::new(Group::Warning, "unrouted", None, line));
    }
    for w in stitching::pour_via_warnings(board) {
        v.push(Entry::new(Group::Warning, "stitching", None, w));
    }
    for f in audit(board, &AuditConfig::default()) {
        let group = if f.level == Level::Warning { Group::Warning } else { Group::Note };
        v.push(Entry::new(group, f.check.label(), Some(f.at), f.message));
    }
    let cfg = dfm::DfmConfig::of(board);
    for i in dfm::check(board, &cfg) {
        v.push(Entry::new(Group::Note, "dfm", None, i.describe(&item_label(board, i.item))));
    }
    for n in &dfm::copper_balance(board, &cfg).notes {
        v.push(Entry::new(Group::Note, "dfm", None, n.describe(board)));
    }
    v.sort_by_key(|e| e.group);
    v
}
