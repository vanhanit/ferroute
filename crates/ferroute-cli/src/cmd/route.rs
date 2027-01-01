// SPDX-License-Identifier: AGPL-3.0-only
//! `ferroute route`.

use super::{load, out, render_opts};
use crate::length::parse_length;
use anyhow::{Context, Result, bail};
use ferroute_board::netrules::RuleSet;
use ferroute_board::{LayerSet, PourNetPolicy, RipupScope, ViaKind, ViaPolicy, ripup_with};
use ferroute_engine::portfolio::best_of;
use ferroute_engine::{PipelineConfig, RunDeadline, run as run_pipeline};
use ferroute_geom::Coord;
use ferroute_kicad::Removal;
use ferroute_place::{MovePolicy, PlaceConfig};
use ferroute_router::deadline::Deadline;
use ferroute_router::{Accel, Core, RouterConfig};
use serde_json::json;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// `--fill` modes.
#[derive(clap::ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum FillArg {
    Refill,
    Generate,
}

#[derive(clap::ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccelArg {
    Auto,
    Cpu,
    Gpu,
    None,
}

impl From<AccelArg> for Accel {
    fn from(a: AccelArg) -> Self {
        match a {
            AccelArg::Auto => Self::Auto,
            AccelArg::Cpu => Self::Cpu,
            AccelArg::Gpu => Self::Gpu,
            AccelArg::None => Self::None,
        }
    }
}

#[derive(clap::Args, Debug, Clone)]
pub struct RouteArgs {
    /// Input board (.kicad_pcb). A sibling .kicad_pro supplies net classes / rules.
    pub input: PathBuf,
    /// Output board path (may equal the input for in-place routing).
    #[arg(short, long)]
    pub output: PathBuf,
    /// Seed for every stochastic decision (replays are bit-identical).
    #[arg(long, default_value_t = 1)]
    pub seed: u64,
    /// Allow nudging unlocked footprints that match --movable.
    #[arg(long)]
    pub allow_move: bool,
    /// Reference globs of movable footprints (default: R*,C*,L*,FB*). `*`, `?`; a leading
    /// `!` excludes, e.g. `--movable '!U*'` = everything but U*; `\!` is a literal `!`.
    ///
    /// A name matches iff it matches at least one positive pattern (none given = `*`) and no
    /// `!` pattern.
    #[arg(long, value_delimiter = ',')]
    pub movable: Vec<String>,
    /// Reference globs that must never move (same syntax as --movable, `!` allowed).
    #[arg(long, value_delimiter = ',')]
    pub exclude: Vec<String>,
    /// Maximum displacement of a movable footprint.
    #[arg(long, default_value = "2mm", value_parser = parse_length)]
    pub max_move: Coord,
    /// Placement grid for nudged footprints: each moved anchor coordinate lands on a
    /// multiple of this step (an unmoved coordinate keeps its value).
    #[arg(long, default_value = "0.1mm", value_parser = parse_length)]
    pub move_grid: Coord,
    /// Forbid 90° rotations of movable footprints.
    #[arg(long)]
    pub no_rotate: bool,
    /// Routing lattice pitch (default: default-class track width + clearance).
    #[arg(long, value_parser = parse_length)]
    pub pitch: Option<Coord>,
    /// Route on a lattice this many times finer than the pitch, 1 to 4: slower, but traces find
    /// room between its usual lines. (Default: 2 with --time-limit on a board of more than 200
    /// connections that is not too big for it, else 1.)
    #[arg(long, value_name = "N", value_parser = clap::value_parser!(u32).range(1..=4))]
    pub finer: Option<u32>,
    /// Restrict signal routing to these copper layers (e.g. F.Cu,B.Cu); a net with a pour
    /// on another layer may still drop vias into it.
    #[arg(long, value_delimiter = ',')]
    pub layers: Vec<String>,
    /// Clearance-field accelerator.
    #[arg(long, value_enum, default_value_t = AccelArg::Auto)]
    pub accel: AccelArg,
    /// PathFinder negotiation iterations.
    #[arg(long, default_value_t = 50)]
    pub iterations: u32,
    /// Nudge → re-route rounds for nets that failed.
    #[arg(long, default_value_t = 2)]
    pub lns_rounds: u32,
    /// Region-window rip-up & re-route attempts for open connections (0 = off).
    #[arg(long, default_value_t = ferroute_router::lns::LnsConfig::default().window_rounds)]
    pub window_rounds: u32,
    /// Stop the window stage after this many connections in a row without a gain.
    #[arg(long, default_value_t = ferroute_router::lns::LnsConfig::default().window_patience)]
    pub window_patience: u32,
    /// Write a JSON report.
    #[arg(long)]
    pub report: Option<PathBuf>,
    /// Write an SVG rendering of the result.
    #[arg(long)]
    pub svg: Option<PathBuf>,
    /// Deprecated no-op: an incomplete result already exits with status 3 (see
    /// `--allow-incomplete`).
    #[arg(long, hide = true)]
    pub fail_on_incomplete: bool,
    /// Exit 0 even when connections remain unrouted (default: exit status 3 and an
    /// `INCOMPLETE` summary). The output file is written either way.
    #[arg(long)]
    pub allow_incomplete: bool,
    /// Seed portfolio: a count N (seeds SEED..SEED+N-1) or a list `1,2,7`; the best result
    /// wins (complete, fewer failed connections, fewer DRC issues, lower wire+via cost,
    /// lowest seed). `1` = a single run with --seed. `--threads` is the total budget.
    #[arg(long, default_value = "1", value_parser = parse_seeds_spec)]
    pub seeds: SeedsSpec,
    /// Finish a routed board: work only on the connections still open. Each is routed round
    /// the copper on the board; where there is no way, the few nets beside it are routed
    /// again (never locked copper, pairs or length-ruled nets). Everything else stays as it
    /// is, and the board only changes if more connections are complete in the end.
    #[arg(long, conflicts_with_all = ["allow_move", "ripup_all", "ripup_nets"])]
    pub finish: bool,
    /// Wall-time budget of the whole run (`90s`, `15m`, `2h`; a bare number is seconds).
    /// When it runs out, every seed finishes its current step and the best result found so
    /// far is written (`timed_out` in the report). Off by default.
    #[arg(long, value_name = "DURATION", value_parser = parse_duration)]
    pub time_limit: Option<std::time::Duration>,
    /// Wall-time budget of each seed (same format), counted from the seed's start. A seed
    /// that runs out returns its best result so far and still competes in the portfolio.
    #[arg(long, value_name = "DURATION", value_parser = parse_duration)]
    pub seed_timeout: Option<std::time::Duration>,
    /// Per-net electrical rules (TOML): current, frequency, impedance, length, skew, vias.
    #[arg(long)]
    pub rules: Option<PathBuf>,
    /// Exit with status 2 if any per-net electrical rule is not met.
    #[arg(long)]
    pub strict_rules: bool,
    /// Allow vias inside SMD pads (also `[routing] via_in_pad = true` in --rules). Such vias
    /// must be filled and capped (IPC-4761 type VII): an extra fabrication cost.
    #[arg(long)]
    pub allow_via_in_pad: bool,
    /// Never place a via inside an exposed pad (a QFN's centre pad, whose axes run into the
    /// pin rows). By default such a pad gets one as its only break-out (also
    /// `[routing] via_in_exposed_pads = false` in --rules).
    #[arg(long)]
    pub no_via_in_exposed_pads: bool,
    /// Never place a via inside a test pad (a single-pad TP footprint). By default a test
    /// pad may take one: it is only probed or hand-soldered, so the via stays unfilled and
    /// costs nothing extra (also `[routing] via_in_test_pads = false` in --rules).
    #[arg(long)]
    pub no_via_in_test_pads: bool,
    /// Traces keep their width right up to the pad. By default a trace that is too wide to pass
    /// between the neighbours of a fine-pitch pin starts narrower there, for 2 mm at most and
    /// never below the board's minimum (also `[routing] neck_down = false` in --rules).
    #[arg(long)]
    pub no_neck_down: bool,
    /// Via kinds the router may create, comma separated: through, blind, buried, micro
    /// (default through; also `[routing] via_types` in --rules). Blind, buried and micro
    /// vias need HDI fabrication: an extra cost.
    #[arg(long, value_delimiter = ',')]
    pub via_types: Vec<String>,
    /// Routing core: topo (topological rubber-band routing; never ends at a higher weighted
    /// quality cost than the lattice, which it also runs) or lattice (negotiated congestion
    /// on the octilinear lattice alone, faster); default topo (also `[routing] core` in
    /// --rules).
    #[arg(long, value_parser = ["lattice", "topo"])]
    pub core: Option<String>,
    /// Allow micro vias inside same-net SMD pads (also `[routing] micro_in_pad = true`).
    #[arg(long)]
    pub micro_in_pad: bool,
    /// Enable KiCad's native teardrops on every pad and via that gets new copper (also
    /// `[routing] teardrops = true` in --rules). Only the teardrop property of those pads and
    /// vias is written; KiCad creates the copper when zones are refilled.
    #[arg(long)]
    pub teardrops: bool,
    /// Keep copper pours as obstacles and never refill them (default: other-net pours yield
    /// to routed copper and their stored fill is recomputed around it).
    #[arg(long)]
    pub no_refill_zones: bool,
    /// Do not add ground vias beside the layer changes of fast nets (default: one is added
    /// where the return current has no way between two planes within 2 mm).
    #[arg(long)]
    pub no_return_vias: bool,
    /// Do not give decoupling capacitors a via to their plane (default: one is added where
    /// the next one is more than 1.5 mm from the pad).
    #[arg(long)]
    pub no_capacitor_vias: bool,
    /// Lay copper areas along the unlocked traces of supply nets (named like +5V, VCC, VDD), where
    /// there is room on the finished board.
    #[arg(long)]
    pub supply_areas: bool,
    /// Where nets stay open at the sizes of their classes, let their traces and vias go down to
    /// the smallest the board and its custom rules allow, but never below what their current or
    /// impedance asks for. What has room keeps its size, and the report names the rest (also
    /// `[routing] board_minimums = true` in --rules).
    #[arg(long)]
    pub board_minimums: bool,
    /// Do not move fast traces that run side by side apart (default: they spread into free
    /// room at the same length and via count, for less crosstalk).
    #[arg(long)]
    pub no_spread: bool,
    /// Do not shorten nets at the end of a run (default: on boards with more than 200
    /// connections, nets that went round others get shorter ways and fewer vias).
    #[arg(long)]
    pub no_shorten: bool,
    /// With --finish: also shorten nets, which moves traces that were on the board before.
    #[arg(long, requires = "finish")]
    pub shorten: bool,
    /// Curve the bends of new traces in place of 45° turns, with radii up to `MAX_MM`. Each
    /// curve is as wide as there is room for; where there is none the bend stays (also
    /// `[routing] curves_mm` in --rules).
    #[arg(long, value_name = "MAX_MM", num_args = 0..=1, default_missing_value = "5")]
    pub curves: Option<f64>,
    /// How pours are recomputed: `generate` (default) builds the fill from the board alone
    /// so removed copper heals; `refill` cuts the stored fill around new copper.
    #[arg(long, value_enum, default_value = "generate")]
    pub fill: FillArg,
    /// Delete every unlocked existing track, arc and via before routing, then route the
    /// board from scratch. Locked copper, pours, pads and no-net copper are kept. The
    /// deleted copper is gone from the output file (also `[routing] ripup = "all"`).
    /// Connectivity/completion is reported against the ripped board.
    #[arg(long, conflicts_with = "ripup_nets")]
    pub ripup_all: bool,
    /// Delete unlocked existing copper of the nets matching these globs (`*`, `?`,
    /// case-sensitive) before routing; repeatable and/or comma separated, e.g.
    /// `--ripup-nets 'USB_*' --ripup-nets GND` (also `[routing] ripup = ["USB_*"]`).
    /// A leading `!` negates: `--ripup-nets '!USB_*'` rips every net except USB_*;
    /// `SPI_*,!SPI_CS*` rips SPI nets but not chip selects (`\!` = literal `!`).
    #[arg(long, value_delimiter = ',', value_name = "PATTERN", conflicts_with = "ripup_all")]
    pub ripup_nets: Vec<String>,
    /// With `--ripup-all` / `--ripup-nets`: keep the traces and vias of nets that own a
    /// copper pour (GND, supplies). By default they are ripped like any other selected net;
    /// the pours always stay (also `[routing] ripup_pour_nets = false`).
    #[arg(long)]
    pub keep_pour_net_copper: bool,
    /// Accepted for compatibility: ripping pour-net copper is now the default.
    #[arg(long, hide = true)]
    pub ripup_pour_nets: bool,
    /// Batched negotiation (experimental, GPU-shaped): search this many nets at a time
    /// against a frozen congestion snapshot with the integer sweep search. Off by default.
    #[arg(long, value_name = "SIZE", value_parser = clap::value_parser!(u32).range(1..))]
    pub batch: Option<u32>,
}

/// `--seeds` value: how many seeds from `--seed` upward, or an explicit list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SeedsSpec {
    Count(u32),
    List(Vec<u64>),
}

impl SeedsSpec {
    /// The seeds to run (deduplicated, order kept); `base` is `--seed`.
    #[must_use]
    pub fn resolve(&self, base: u64) -> Vec<u64> {
        let mut v: Vec<u64> = match self {
            Self::Count(n) => (0..u64::from(*n)).map(|i| base.wrapping_add(i)).collect(),
            Self::List(l) => l.clone(),
        };
        let mut seen = std::collections::BTreeSet::new();
        v.retain(|s| seen.insert(*s));
        v
    }
}

/// `90`, `90s`, `15m`, `2h` → a duration (a bare number is seconds; must be positive).
fn parse_duration(s: &str) -> Result<std::time::Duration, String> {
    let t = s.trim();
    let (num, unit) = match t.char_indices().find(|(_, c)| !(c.is_ascii_digit() || *c == '.')) {
        Some((i, _)) => (&t[..i], t[i..].trim()),
        None => (t, "s"),
    };
    let v: f64 = num.parse().map_err(|_| format!("invalid duration {s:?} (e.g. 90s, 15m, 2h)"))?;
    let secs = match unit {
        "s" => v,
        "m" | "min" => v * 60.0,
        "h" => v * 3600.0,
        _ => return Err(format!("invalid duration unit in {s:?} (use s, m or h)")),
    };
    if !(secs.is_finite() && secs > 0.0) {
        return Err(format!("duration {s:?} must be positive"));
    }
    Ok(std::time::Duration::from_secs_f64(secs))
}

/// Expires after `limit`, or as soon as `stop` is set.
fn stop_when(limit: Option<Duration>, stop: Arc<AtomicBool>) -> Deadline {
    let stopped = Deadline::new(move || stop.load(Ordering::Relaxed));
    limit.map_or_else(|| stopped.clone(), |d| stopped.clone().or(time_from_now(d)))
}

/// Finishing gets the last tenth of a time limit, but no more than this.
const MAX_FINISHING: Duration = Duration::from_secs(120);

/// Expires `limit` from now.
fn time_from_now(limit: Duration) -> Deadline {
    let start = Instant::now();
    Deadline::timed(move || limit.saturating_sub(start.elapsed()), (limit / 10).min(MAX_FINISHING))
}

fn parse_seeds_spec(s: &str) -> Result<SeedsSpec, String> {
    if s.contains(',') {
        let list: Result<Vec<u64>, _> = s.split(',').map(|t| t.trim().parse::<u64>()).collect();
        return list.map(SeedsSpec::List).map_err(|e| format!("invalid seed list {s:?}: {e}"));
    }
    match s.trim().parse::<u32>() {
        Ok(0) => Err("--seeds must be at least 1".into()),
        Ok(n) => Ok(SeedsSpec::Count(n)),
        Err(e) => Err(format!("invalid --seeds {s:?}: {e}")),
    }
}

/// Open connections grouped per net: `NET (n)`, sorted by name.
fn open_nets_summary(board: &ferroute_board::Board, open: &[ferroute_board::NetId]) -> Vec<String> {
    let mut v: Vec<String> = open.iter().map(|n| board.nets[n.idx()].name.clone()).collect();
    v.sort();
    v
}

/// The rip-up scope: command-line flags win over the rules file.
fn resolve_ripup<S: AsRef<str>>(
    all: bool,
    nets: &[S],
    from_rules: &RipupScope,
) -> Result<RipupScope, ferroute_board::text::PatternError> {
    Ok(match RipupScope::from_patterns(all, nets)? {
        RipupScope::None => from_rules.clone(),
        cli => cli,
    })
}

/// The pour-net policy: the flag or the rules file switches to [`PourNetPolicy::Rip`].
fn resolve_pour_policy(keep: bool, from_rules: Option<bool>) -> PourNetPolicy {
    if keep || from_rules == Some(false) { PourNetPolicy::Keep } else { PourNetPolicy::Rip }
}

/// Number of new vias per [`ViaKind`] (in `ViaKind::ALL` order).
/// New vias in pads: `(filled & capped via-in-pad, in test pads)`.
fn via_in_pad_counts(
    board: &ferroute_board::Board,
    vias: &[ferroute_board::Via],
) -> (usize, usize) {
    vias.iter()
        .filter_map(|v| board.via_in_pad(v))
        .fold((0, 0), |(n, t), p| if board.is_test_pad(p) { (n, t + 1) } else { (n + 1, t) })
}

fn via_kind_counts(vias: &[ferroute_board::Via]) -> [usize; 4] {
    let mut c = [0usize; 4];
    for v in vias {
        c[ViaKind::ALL.iter().position(|&k| k == v.kind).unwrap_or(0)] += 1;
    }
    c
}

fn via_kinds_json(c: &[usize; 4]) -> serde_json::Value {
    let mut m = serde_json::Map::new();
    for (k, n) in ViaKind::ALL.iter().zip(c) {
        m.insert(k.name().to_owned(), serde_json::json!(n));
    }
    serde_json::Value::Object(m)
}

/// Board sidecars KiCad resolves by the board's file stem: net classes / rules
/// (`.kicad_pro`) and custom DRC rules (`.kicad_dru`).
const SIDECAR_EXTENSIONS: [&str; 2] = ["kicad_pro", "kicad_dru"];

/// Copies the input's sidecars next to the output, renamed to the output's stem (byte for
/// byte, always overwriting the target). Nothing is copied when the output sits on the
/// input's own stem (in-place routing), so the input's files are never touched.
///
/// # Errors
/// Fails when a sidecar cannot be copied.
pub(crate) fn copy_sidecars(input: &Path, output: &Path) -> Result<()> {
    for ext in SIDECAR_EXTENSIONS {
        let (from, to) = (input.with_extension(ext), output.with_extension(ext));
        if !from.is_file() || is_same_file(&from, &to) {
            continue;
        }
        std::fs::copy(&from, &to)
            .with_context(|| format!("copying {} to {}", from.display(), to.display()))?;
        out(&format!("wrote sidecar {} (from {})", to.display(), from.display()));
    }
    Ok(())
}

fn is_same_file(a: &Path, b: &Path) -> bool {
    match (std::fs::canonicalize(a), std::fs::canonicalize(b)) {
        (Ok(x), Ok(y)) => x == y,
        _ => a == b,
    }
}

/// Parses a rules file (`[stackup]` + `[[net]]` tables).
///
/// # Errors
/// TOML syntax, unknown keys or invalid values.
pub fn parse_rules(text: &str) -> Result<RuleSet> {
    let rs: RuleSet = toml::from_str(text).context("parsing rules")?;
    rs.validate()?;
    Ok(rs)
}

/// CLI `--core` wins over `[routing] core`; default [`Core::Topo`] (the library's
/// [`Core::default`] stays the lattice the topological core builds on).
fn resolve_core(cli: Option<&str>, rules: Option<&str>) -> Result<Core> {
    match cli.or(rules) {
        None => Ok(Core::Topo),
        Some(s) => Core::parse(s)
            .ok_or_else(|| anyhow::anyhow!("--core: expected lattice or topo, got {s:?}")),
    }
}

/// Exit status of `route` when connections remain unrouted (and `--allow-incomplete` is off).
pub const EXIT_INCOMPLETE: u8 = 3;
/// Exit status when a critical net (tier 0/1: pairs, clocks, high-speed, via-limited) is
/// left open — even with `--allow-incomplete`, which only tolerates lower tiers.
pub const EXIT_CRITICAL_OPEN: u8 = 4;

/// Open connections per criticality tier (`policy::criticality`): `(tier, connections
/// missing, nets)` for every tier that has any.
fn open_by_tier(
    board: &ferroute_board::Board,
    drc: &ferroute_drc::DrcReport,
) -> Vec<(u8, usize, Vec<String>)> {
    let mut by: std::collections::BTreeMap<u8, (usize, std::collections::BTreeSet<String>)> =
        std::collections::BTreeMap::new();
    for u in &drc.connectivity.unconnected {
        let tier = ferroute_board::policy::criticality(board, u.net).tier;
        let e = by.entry(tier).or_default();
        e.0 += 1;
        e.1.insert(board.nets[u.net.idx()].name.clone());
    }
    by.into_iter().map(|(t, (n, nets))| (t, n, nets.into_iter().collect())).collect()
}

/// Executes `ferroute route`. Exit status: 0 success, 2 unmet rules with `--strict-rules`
/// (or an error), [`EXIT_INCOMPLETE`] (3) when connections remain unrouted,
/// [`EXIT_CRITICAL_OPEN`] (4) when a critical net is open (even with
/// `--allow-incomplete`).
pub fn run(a: &RouteArgs) -> Result<ExitCode> {
    let kb = load(&a.input)?;
    let mut doc = kb.doc;
    let mut board = kb.board;
    let mut via_in_pad = a.allow_via_in_pad;
    let mut via_in_pad_budget: Option<u32> = None;
    let mut via_in_pad_cost = None;
    let mut via_in_exposed_pads = !a.no_via_in_exposed_pads;
    let mut via_in_test_pads = !a.no_via_in_test_pads;
    let mut neck_down = !a.no_neck_down;
    let mut board_minimums = a.board_minimums;
    let mut curves = a.curves;
    let mut teardrops = a.teardrops;
    let mut rules_ripup = RipupScope::None;
    let mut rules_pour_nets: Option<bool> = None;
    let mut via_policy = ViaPolicy::default();
    let mut rules_core: Option<String> = None;
    if !a.via_types.is_empty() {
        via_policy = ViaPolicy::from_names(a.via_types.iter().map(String::as_str))
            .map_err(|n| anyhow::anyhow!("--via-types: unknown via kind {n:?}"))?;
    }
    via_policy.micro_in_pad |= a.micro_in_pad;
    if let Some(path) = &a.rules {
        let text =
            std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        let rules = parse_rules(&text).with_context(|| format!("in {}", path.display()))?;
        via_in_pad |= rules.via_in_pad();
        via_in_pad_budget = rules.via_in_pad_budget();
        via_in_pad_cost = rules.via_in_pad_cost();
        via_in_exposed_pads &= rules.via_in_exposed_pads();
        via_in_test_pads &= rules.via_in_test_pads();
        neck_down &= rules.neck_down();
        board_minimums |= rules.board_minimums();
        curves = curves.or(rules.curves_mm());
        if a.via_types.is_empty()
            && let Some(p) = rules.via_policy()
        {
            via_policy = ViaPolicy { micro_in_pad: via_policy.micro_in_pad || p.micro_in_pad, ..p };
        }
        rules_core = rules.core().map(str::to_owned);
        teardrops |= rules.teardrops();
        rules_ripup = rules.ripup_scope();
        rules_pour_nets = rules.ripup_pour_nets();
        for w in rules.apply(&mut board)? {
            out(&format!("rules warning: {w}"));
        }
    }
    if a.ripup_pour_nets && !a.ripup_all && a.ripup_nets.is_empty() {
        anyhow::bail!("--ripup-pour-nets requires --ripup-all or --ripup-nets");
    }
    // `--layers` restricts signals; nets keep the layers of their own pours (plane drops).
    // Set before the rip-up: its copy of the board is the one that gets routed.
    board.policy.signal_layers = if a.layers.is_empty() {
        None
    } else {
        let mut s = LayerSet::EMPTY;
        for name in &a.layers {
            let Some(i) = board.copper_layers.iter().position(|l| &l.name == name) else {
                bail!("unknown copper layer {name:?}");
            };
            s = s.with(ferroute_board::LayerId(u8::try_from(i)?));
        }
        Some(s)
    };
    let policy = resolve_pour_policy(a.keep_pour_net_copper, rules_pour_nets);
    let scope = if a.finish {
        RipupScope::None // the rules file's rip-up is for full runs
    } else {
        resolve_ripup(a.ripup_all, &a.ripup_nets, &rules_ripup).context("--ripup-nets")?
    };
    let rip = ripup_with(&board, &scope, policy);
    if !rip.scope.is_none() {
        out(&format!(
            "rip-up: removed {} track segment(s), {} arc(s), {} via(s) on {} net(s){}; kept {} pour net(s){}",
            rip.report.tracks,
            rip.report.arcs,
            rip.report.vias,
            rip.report.nets.len(),
            if rip.report.nets.is_empty() {
                String::new()
            } else {
                format!(" ({})", rip.report.nets.join(", "))
            },
            rip.report.kept_pour_nets.len(),
            if rip.report.kept_pour_nets.is_empty() {
                String::new()
            } else {
                format!(" ({})", rip.report.kept_pour_nets.join(", "))
            }
        ));
        if policy == PourNetPolicy::Rip {
            out(
                "rip-up warning: pour nets are ripped too; pour connectivity may now depend on the router's plane fan-out",
            );
        }
        for w in rip.report.warnings() {
            out(&format!("rip-up warning: {w}"));
        }
        out(
            "warning: ripped copper is deleted from the output file; completion is reported against the ripped board",
        );
    }
    let policy = MovePolicy {
        include: if a.movable.is_empty() {
            MovePolicy::default().include
        } else {
            a.movable.clone()
        },
        exclude: a.exclude.clone(),
        max_displacement: a.max_move,
        allow_rotation: !a.no_rotate,
    };
    policy.pattern_sets().context("--movable / --exclude")?;
    if a.allow_move {
        for w in policy.warnings(&board) {
            out(&format!("warning: {w}"));
        }
    }
    let core = resolve_core(a.core.as_deref(), rules_core.as_deref())?;
    let cfg = PipelineConfig {
        seed: a.seed,
        router: RouterConfig {
            pitch: a.pitch,
            finer: a.finer,
            layers: None,
            max_iterations: a.iterations,
            lns: ferroute_router::lns::LnsConfig {
                window_rounds: a.window_rounds,
                window_patience: a.window_patience,
                ..ferroute_router::lns::LnsConfig::default()
            },
            accel: a.accel.into(),
            via_in_pad,
            via_in_pad_budget,
            via_in_pad_cost: via_in_pad_cost
                .map_or(RouterConfig::default().via_in_pad_cost, |x| x as f32),
            via_in_exposed_pads,
            via_in_test_pads,
            neck_down,
            via_policy,
            core,
            batch: a.batch.map(|size| ferroute_router::batch::BatchConfig {
                size,
                ..ferroute_router::batch::BatchConfig::default()
            }),
            deadline: stop_when(a.time_limit, crate::stop::requested()),
            ..RouterConfig::default()
        },
        nudge: a.allow_move.then(|| {
            (
                policy,
                PlaceConfig { seed: a.seed, grid: a.move_grid.max(1), ..PlaceConfig::default() },
            )
        }),
        lns_rounds: a.lns_rounds,
        refill_zones: !a.no_refill_zones,
        return_vias: !a.no_return_vias,
        capacitor_vias: !a.no_capacitor_vias,
        supply_areas: a.supply_areas,
        board_minimums,
        spread: !a.no_spread,
        shorten: !a.no_shorten,
        shorten_old: a.shorten,
        curves: curves.map(ferroute_geom::units::mm_to_nm),
        only_open: a.finish,
        fill: match a.fill {
            FillArg::Refill => ferroute_engine::FillMode::Refill,
            FillArg::Generate => ferroute_engine::FillMode::Generate,
        },
        run_deadline: a
            .seed_timeout
            .map_or_else(RunDeadline::default, |d| RunDeadline::new(move || time_from_now(d))),
        ..PipelineConfig::default()
    };
    let seeds = a.seeds.resolve(a.seed);
    let (res, seed_table) = if seeds.len() > 1 {
        let (r, t) = best_of(&rip.board, &cfg, &seeds).context("routing")?;
        (r, t)
    } else {
        (run_pipeline(&rip.board, &cfg).context("routing")?, Vec::new())
    };
    crate::stop::tell_now();
    let used_seed = seed_table.iter().min_by_key(|s| s.rank_key()).map_or(a.seed, |s| s.seed);
    if !res.metrics.drc_clean {
        bail!(
            "internal error: DRC gate reported {} introduced violations; refusing to write output",
            res.metrics.introduced_violations
        );
    }
    // With --finish the run itself chose the copper that gave way.
    let (removed, scope) =
        if a.finish { (&res.removed, &RipupScope::All) } else { (&rip.removed, &rip.scope) };
    doc.apply_edit_removing(
        &res.policy_board,
        &res.edit,
        &Removal { original: &board, removed, scope },
        used_seed,
    )
    .context("applying edit to the KiCad document")?;
    let teardrop_nodes =
        if teardrops { doc.enable_teardrops(&res.policy_board, &res.edit) } else { 0 };
    if a.output == a.input {
        let bak = a.input.with_extension("kicad_pcb.ferroute-bak");
        std::fs::copy(&a.input, &bak)
            .with_context(|| format!("backing up to {}", bak.display()))?;
    }
    if let Some(dir) = a.output.parent()
        && !dir.as_os_str().is_empty()
    {
        std::fs::create_dir_all(dir)?;
    }
    std::fs::write(&a.output, doc.to_kicad_string())
        .with_context(|| format!("writing {}", a.output.display()))?;
    copy_sidecars(&a.input, &a.output)?;
    let m = &res.metrics;
    // Open nets as the final connectivity check sees them (pour nets and re-stitch
    // failures included), not only the router's main-pass failures.
    let mut open: Vec<ferroute_board::NetId> =
        res.drc.connectivity.unconnected.iter().map(|u| u.net).collect();
    open.sort_unstable();
    open.dedup();
    let failed = open_nets_summary(&res.board_after, &open);
    let tiers = open_by_tier(&res.board_after, &res.drc);
    let complete = m.connections_missing == 0;
    let routed = m.connections_total - m.connections_missing;
    let head = format!(
        "{}: completion {:.1}% ({routed}/{} connections), {} tracks, {} vias, wirelength {:.1} mm, {} part(s) moved ({:.2} mm), {:.0} ms [{}]",
        a.output.display(),
        m.completion * 100.0,
        m.connections_total,
        res.edit.new_tracks.len(),
        m.vias,
        m.wirelength_mm,
        m.moved_footprints,
        m.displacement_mm,
        m.runtime_ms,
        res.route.accel_backend
    );
    out(&head);
    let unmet = res.constraint_issues.len();
    if complete && unmet > 0 {
        out(&format!(
            "COMPLETE: all connections routed, DRC clean, but {unmet} net rule(s) not met (below)"
        ));
    } else if complete {
        out("COMPLETE: all connections routed, DRC clean");
    } else {
        out(&format!(
            "INCOMPLETE: {routed}/{} connections ({} open: {}); routed copper DRC clean",
            m.connections_total,
            m.connections_missing,
            failed.join(", ")
        ));
    }
    if res.timed_out {
        out(
            "TIMED OUT: stopped early (time limit or interrupt); this is the best result found by then",
        );
    }
    for (t, n, nets) in &tiers {
        let what = if *t <= 1 { "CRITICAL OPEN" } else { "open" };
        out(&format!("{what}: tier {t}: {n} connection(s) on {}", nets.join(", ")));
    }
    for o in &res.open {
        out(&format!("open: {}", o.describe(&res.board_after)));
    }
    if let Some(line) = super::loose_line(&res.board_after) {
        out(&line);
    }
    if !a.finish && ferroute_engine::why::old_copper_blocks(&res.open, &res.board_after) {
        out("hint: traces that were on the board before are in the way; --finish may move them");
    }
    if !seed_table.is_empty() {
        out(&format!("seed portfolio ({} seeds), best seed {used_seed}:", seed_table.len()));
        out("  seed  complete  completion  missing  drc  cost_mm");
        for t in &seed_table {
            let line = format!(
                "  {:>4}  {:>8}  {:>9.1}%  {:>7}  {:>3}  {:>7.1}{}",
                t.seed,
                if t.complete { "yes" } else { "no" },
                t.completion_pct(),
                if t.ok { t.connections_missing.to_string() } else { "-".into() },
                if t.ok { t.violations.to_string() } else { "-".into() },
                t.cost_um as f64 / 1e3,
                t.error.as_deref().map_or(String::new(), |e| format!("  error: {e}")),
            );
            out(&if t.seed == used_seed { format!("{line}  <- best") } else { line });
        }
    }
    let (via_in_pad_count, test_pad_vias) = via_in_pad_counts(&res.board_after, &res.edit.new_vias);
    if via_in_pad_count > 0 {
        out(&format!(
            "via-in-pad: {via_in_pad_count} via(s) — require filled & capped vias (extra fabrication cost)"
        ));
    }
    if test_pad_vias > 0 {
        out(&format!("test pads: {test_pad_vias} via(s) in test pads (left open, not capped)"));
    }
    let kinds = via_kind_counts(&res.edit.new_vias);
    let hdi: usize = kinds[1..].iter().sum();
    if hdi > 0 {
        out(&format!(
            "blind/buried/micro vias: {hdi} ({} blind, {} buried, {} micro) — require HDI fabrication (extra cost)",
            kinds[1], kinds[2], kinds[3]
        ));
    }
    if teardrops {
        out(&format!(
            "teardrops: enabled on {teardrop_nodes} pad(s)/via(s); KiCad creates the copper on refill"
        ));
    }
    for n in &res.rule_notes {
        out(&format!("rules: {n}"));
    }
    let places = ferroute_drc::quality::places(&res.board_after);
    let quality = ferroute_drc::quality::QualitySummary::of(&places);
    out(&super::quality_line(&quality));
    super::loose_end_lines(&res.board_after).iter().for_each(|l| out(l));
    let issues: Vec<String> =
        res.constraint_issues.iter().map(|i| i.describe(&res.board_after)).collect();
    for i in &issues {
        out(&format!("rule not met: {i}"));
    }
    let dfm = ferroute_drc::dfm::check(
        &res.board_after,
        &ferroute_drc::dfm::DfmConfig::of(&res.board_after),
    );
    for line in super::dfm_lines(&dfm, &res.board_after) {
        out(&format!("dfm: {line}"));
    }
    if let Some(p) = &a.report {
        let report = json!({
            "ferroute_version": env!("CARGO_PKG_VERSION"),
            "input": a.input, "output": a.output, "seed": a.seed,
            "metrics": m, "route": res.route, "place": res.place, "failed_nets": failed,
            "complete": complete, "open_connections": m.connections_missing,
            "open_nets": failed, "seeds": seed_table, "best_seed": used_seed,
            "timed_out": res.timed_out,
            "loose_copper": ferroute_drc::connectivity::loose_copper(&res.board_after),
            "open_reasons": res.open.iter().map(|o| json!({"why": o, "text": o.describe(&res.board_after)})).collect::<Vec<_>>(),
            "open_by_tier": tiers.iter().map(|(t, n, nets)| json!({"tier": t, "connections_missing": n, "nets": nets})).collect::<Vec<_>>(),
            "lns_rounds_run": res.rounds, "via_in_pad": via_in_pad_count, "test_pad_vias": test_pad_vias,
            "via_kinds": via_kinds_json(&kinds),
            "rule_notes": res.rule_notes, "rule_issues": issues, "quality": quality,
            "quality_places": super::places_json(&res.board_after, &places),
            "teardrops": teardrops.then_some(teardrop_nodes), "dfm_issues": dfm,
            "ripup": (!rip.scope.is_none()).then_some(&rip.report),
            "drc": { "violations": res.drc.violations.len(), "connectivity": res.drc.connectivity },
        });
        std::fs::write(p, serde_json::to_string_pretty(&report)?)?;
    }
    if let Some(p) = &a.svg {
        let title = format!(
            "ferroute {} — {} (seed {})",
            env!("CARGO_PKG_VERSION"),
            a.input.display(),
            used_seed
        );
        ferroute_render::write_svg(
            p,
            &res.board_after,
            &render_opts(&res.board_after, &res.drc, title),
        )?;
    }
    let critical_open = tiers.iter().any(|(t, _, _)| *t <= 1);
    Ok(if critical_open {
        ExitCode::from(EXIT_CRITICAL_OPEN)
    } else if !complete && !a.allow_incomplete {
        ExitCode::from(EXIT_INCOMPLETE)
    } else if a.strict_rules && !issues.is_empty() {
        ExitCode::from(2)
    } else {
        ExitCode::SUCCESS
    })
}

#[cfg(test)]
mod tests {

    use super::{parse_rules, resolve_core, stop_when};
    use ferroute_router::Core;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::time::Duration;

    #[test]
    fn routing_table_selects_core() {
        let rs = parse_rules("[routing]\ncore = \"Topo\"").expect("rules");
        assert_eq!(rs.core(), Some("topo"));
        assert_eq!(parse_rules("").expect("empty").core(), None);
        assert_eq!(resolve_core(None, rs.core()).expect("core"), Core::Topo);
        assert_eq!(resolve_core(Some("lattice"), rs.core()).expect("cli wins"), Core::Lattice);
        assert_eq!(resolve_core(None, None).expect("default"), Core::Topo);
        assert!(resolve_core(Some("bogus"), None).is_err());
        let err = parse_rules("[routing]\ncore = \"fast\"").expect_err("bad core");
        assert!(format!("{err:#}").contains("fast"), "{err:#}");
    }

    #[test]
    fn durations_parse_with_units() {
        use super::parse_duration;
        use std::time::Duration;
        assert_eq!(parse_duration("90"), Ok(Duration::from_secs(90)));
        assert_eq!(parse_duration("90s"), Ok(Duration::from_secs(90)));
        assert_eq!(parse_duration("15m"), Ok(Duration::from_secs(900)));
        assert_eq!(parse_duration("1.5h"), Ok(Duration::from_secs(5400)));
        assert!(parse_duration("0").is_err());
        assert!(parse_duration("10d").is_err());
        assert!(parse_duration("m").is_err());
    }

    #[test]
    fn routing_table_selects_via_kinds() {
        let rs =
            parse_rules("[routing]\nvia_types = [\"through\", \"micro\"]\nmicro_in_pad = true\n")
                .expect("rules");
        let p = rs.via_policy().expect("policy");
        assert!(p.through && p.micro && !p.blind && !p.buried && p.micro_in_pad);
        assert_eq!(parse_rules("[routing]\nvia_in_pad = true").expect("rules").via_policy(), None);
        let err = parse_rules("[routing]\nvia_types = [\"stacked\"]").expect_err("unknown kind");
        assert!(format!("{err:#}").contains("stacked"), "{err:#}");
        assert!(parse_rules("[routing]\nvia_types = []").is_err(), "empty list rejected");
    }

    #[test]
    fn routing_table_selects_ripup() {
        use ferroute_board::RipupScope;
        assert_eq!(parse_rules("").expect("empty").ripup_scope(), RipupScope::None);
        let all = parse_rules("[routing]\nripup = \"all\"").expect("all");
        assert_eq!(all.ripup_scope(), RipupScope::All);
        let nets = parse_rules("[routing]\nripup = [\"USB_*\", \"GND\"]").expect("nets");
        assert_eq!(nets.ripup_scope(), RipupScope::Nets(vec!["USB_*".into(), "GND".into()]));
        assert_eq!(
            parse_rules("[routing]\nripup = \"none\"").expect("none").ripup_scope(),
            RipupScope::None
        );
        assert!(parse_rules("[routing]\nripup = \"everything\"").is_err());
    }

    #[test]
    fn pour_policy_from_flag_or_rules() {
        use ferroute_board::PourNetPolicy::{Keep, Rip};
        // Pour-net copper is ripped by default; the flag or the rules file keep it.
        assert_eq!(super::resolve_pour_policy(false, None), Rip);
        assert_eq!(super::resolve_pour_policy(true, None), Keep);
        assert_eq!(super::resolve_pour_policy(false, Some(false)), Keep);
        assert_eq!(super::resolve_pour_policy(false, Some(true)), Rip);
        assert_eq!(super::resolve_pour_policy(true, Some(true)), Keep);
        let rs = parse_rules("[routing]\nripup_pour_nets = false").expect("rules");
        assert_eq!(rs.ripup_pour_nets(), Some(false));
        assert_eq!(parse_rules("").expect("empty").ripup_pour_nets(), None);
    }

    #[test]
    fn cli_ripup_wins_over_the_rules_file() {
        use ferroute_board::RipupScope;
        let rules = RipupScope::Nets(vec!["A".into()]);
        let pick = |all, nets: &[&str]| super::resolve_ripup(all, nets, &rules).expect("valid");
        assert_eq!(pick(false, &[]), rules, "rules file applies without flags");
        assert_eq!(pick(true, &[]), RipupScope::All);
        assert_eq!(pick(false, &["B, C"]), RipupScope::Nets(vec!["B".into(), "C".into()]));
    }

    #[test]
    fn vias_in_test_pads_are_counted_apart() {
        use ferroute_board::builder::{BoardBuilder, PadSpec, mm};
        use ferroute_board::{LayerSet, Origin, PadShape, Side, Via, ViaKind};
        use ferroute_geom::Point;
        let mut b = BoardBuilder::new(mm(20), mm(20), 2);
        let n = b.net("N");
        let pad = |number: &str| PadSpec {
            number: number.into(),
            local_pos: Point::ORIGIN,
            shape: PadShape::Circle { diameter: mm(1) },
            drill: None,
            net: n,
        };
        b.footprint("TP1", Point::new(mm(5), mm(5)), 0.0, Side::Front, &[pad("1")]);
        b.footprint("U1", Point::new(mm(12), mm(5)), 0.0, Side::Front, &[pad("1")]);
        let board = b.build();
        let via = |x| Via {
            pos: Point::new(mm(x), mm(5)),
            diameter: 600_000,
            drill: 300_000,
            layers: LayerSet::all(2),
            kind: ViaKind::Through,
            net: n,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        };
        assert_eq!(super::via_in_pad_counts(&board, &[via(5), via(12), via(17)]), (1, 1));
    }

    #[test]
    fn via_kind_counts_follow_the_kind_order() {
        use ferroute_board::{LayerSet, NetId, Origin, Via, ViaKind};
        let via = |kind| Via {
            pos: ferroute_geom::Point::ORIGIN,
            diameter: 1,
            drill: 1,
            layers: LayerSet::EMPTY,
            kind,
            net: NetId(1),
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        };
        let vias = [ViaKind::Micro, ViaKind::Through, ViaKind::Micro, ViaKind::Buried].map(via);
        assert_eq!(super::via_kind_counts(&vias), [1, 0, 1, 2]);
        let json = super::via_kinds_json(&[1, 0, 1, 2]);
        assert_eq!(json["micro"], 2);
        assert_eq!(json["blind"], 0);
    }

    #[test]
    fn rules_file_round_trip() {
        let rs = parse_rules(
            r#"
            [stackup]
            copper_um = 35
            outer_dielectric_mm = 0.2

            [[net]]
            nets = ["VBUS", "+5V"]
            max_current_a = 2.0

            [[net]]
            nets = ["USB_D?"]
            impedance_ohm = 45
            match_group = "usb"
            skew_max_mm = 0.15

            [[match]]
            name = "pair0"
            nets = ["D0_P", "D0_N"]
            skew_mm = 0.1

            [[match]]
            name = "bus"
            groups = ["pair*"]
            nets = ["CLK"]
            skew_mm = 0.5
            "#,
        )
        .expect("valid");
        assert_eq!(rs.rules.len(), 2);
        assert_eq!(rs.rules[1].impedance_ohm, Some(45.0));
        assert_eq!(rs.matches.len(), 2);
        assert_eq!(rs.matches[1].groups, vec!["pair*".to_owned()]);
        assert_eq!(rs.matches[1].skew_mm, Some(0.5));
        assert!(parse_rules("[[match]]\nname=\"x\"\nskew_mm=0.1\nbogus=1").is_err());
        assert_eq!(rs.stackup.and_then(|s| s.outer_dielectric_mm), Some(0.2));
    }

    #[test]
    fn routing_table_switches_via_in_pad_and_defaults_off() {
        assert!(!parse_rules("").expect("empty").via_in_pad());
        assert!(!parse_rules("[routing]").expect("empty table").via_in_pad());
        assert!(parse_rules("[routing]\nvia_in_pad = true").expect("on").via_in_pad());
        assert!(!parse_rules("[routing]\nvia_in_pad = false").expect("off").via_in_pad());
        assert!(parse_rules("[routing]\nvia_in_pads = true").is_err(), "typo rejected");
        assert!(!parse_rules("[routing]").expect("empty table").teardrops());
        assert!(parse_rules("[routing]\nteardrops = true").expect("on").teardrops());
    }

    #[test]
    fn a_run_stops_at_its_limit_or_when_told_to() {
        let flag = || Arc::new(AtomicBool::new(false));
        assert!(!stop_when(None, flag()).expired());
        assert!(!stop_when(Some(Duration::from_secs(3600)), flag()).expired());
        assert!(stop_when(Some(Duration::ZERO), flag()).expired());
        let stop = flag();
        let run = stop_when(None, stop.clone());
        stop.store(true, Ordering::Relaxed);
        assert!(run.expired());
    }

    #[test]
    fn delay_match_rules_parse() {
        let rs = parse_rules(
            "[stackup]\nboard_thickness_mm = 1.2\n[[match]]\nname = \"d\"\nnets = [\"A\", \"B\"]\nby = \"delay\"\nskew_ps = 2.5",
        )
        .expect("valid");
        assert_eq!(rs.matches[0].by, ferroute_board::constraints::MatchBy::Delay);
        assert_eq!(rs.matches[0].skew_ps, Some(2.5));
        assert_eq!(rs.stackup.and_then(|s| s.board_thickness_mm), Some(1.2));
        assert!(parse_rules("[[match]]\nname=\"x\"\nby=\"time\"\nskew_ps=1").is_err());
        let both = "[[match]]\nname=\"x\"\nby=\"delay\"\nskew_ps=1\nskew_mm=1";
        assert!(parse_rules(both).is_err(), "both skew keys");
    }

    #[test]
    fn rules_file_rejects_typos_and_bad_values() {
        assert!(parse_rules("[[net]]\nnets=[\"A\"]\nmax_curent_a = 1").is_err());
        assert!(parse_rules("[[net]]\nnets=[\"A\"]\nmax_current_a = -1").is_err());
    }
}
