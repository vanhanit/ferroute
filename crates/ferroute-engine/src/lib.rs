// SPDX-License-Identifier: AGPL-3.0-only
//! # ferroute-engine
//!
//! Transport-agnostic orchestration of a full ferroute run:
//!
//! 1. apply the movability policy (locked parts are untouchable),
//! 2. placement-aware nudging of movable parts (seeded multi-start annealing),
//! 3. PathFinder routing,
//! 4. large-neighbourhood rounds: re-nudge with failed nets up-weighted and re-route,
//!    keeping the best candidate,
//! 5. length tuning (meanders) for `length_min` / length-matching rules,
//! 6. copper-pour refill: stored zone fills are recomputed around the new copper
//!    ([`ferroute_drc::refill`]); until then other-net fills yield to the router,
//! 7. the deterministic DRC oracle as the final acceptance gate.
//!
//! Also hosts the synthetic board generator ([`synth`]) and benchmark scoring
//! ([`score`]) used by the CI regression gate.

pub mod portfolio;
pub mod score;
pub mod synth;

use ferroute_board::{Board, BoardEdit, FootprintMove, NetId};
use ferroute_drc::rules::ConstraintIssue;
use ferroute_drc::{DrcConfig, DrcReport};
use ferroute_place::{MovePolicy, PlaceConfig, PlaceResult};
use ferroute_router::deadline::Deadline;
use ferroute_router::{RouteError, RouteOutcome, RouteStats, RouterConfig};
use serde::{Deserialize, Serialize};
use std::time::Instant;

/// Pipeline configuration.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PipelineConfig {
    pub seed: u64,
    pub router: RouterConfig,
    /// `Some` enables placement co-optimisation.
    pub nudge: Option<(MovePolicy, PlaceConfig)>,
    /// Extra nudge → re-route rounds when nets remain unrouted.
    pub lns_rounds: u32,
    /// HPWL weight multiplier for nets that failed in the previous round.
    pub failed_net_weight: f64,
    /// Refill copper pours after routing: other-net fills then yield to routed copper
    /// instead of being obstacles (`--no-refill-zones` keeps them as obstacles).
    #[serde(default = "default_true")]
    pub refill_zones: bool,
    /// How pours are recomputed when `refill_zones` is on.
    #[serde(default)]
    pub fill: FillMode,
    /// Builds a deadline when a [`run`] starts (e.g. "15 minutes from now" for one seed of
    /// a portfolio); it is combined with `router.deadline`. The clock lives with the
    /// caller. Never by default.
    #[serde(skip)]
    pub run_deadline: RunDeadline,
}

/// Factory of a per-run [`Deadline`] (see [`PipelineConfig::run_deadline`]).
#[derive(Clone, Default)]
pub struct RunDeadline(Option<std::sync::Arc<dyn Fn() -> Deadline + Send + Sync>>);

impl RunDeadline {
    /// Calls `f` at the start of every run.
    #[must_use]
    pub fn new(f: impl Fn() -> Deadline + Send + Sync + 'static) -> Self {
        Self(Some(std::sync::Arc::new(f)))
    }

    fn start(&self) -> Deadline {
        self.0.as_ref().map_or_else(Deadline::never, |f| f())
    }
}

impl std::fmt::Debug for RunDeadline {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_some() { "RunDeadline(set)" } else { "RunDeadline(never)" })
    }
}

/// How copper pours are recomputed after routing.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum FillMode {
    /// Cut the stored fill around new copper (`ferroute_drc::refill`).
    Refill,
    /// Generate the fill from the board alone (`ferroute_drc::fill`): removed copper heals.
    /// Matches KiCad's own filler to within a fraction of a percent on the fixtures.
    #[default]
    Generate,
}

const fn default_true() -> bool {
    true
}

impl Default for PipelineConfig {
    fn default() -> Self {
        Self {
            seed: 1,
            router: RouterConfig::default(),
            nudge: None,
            lns_rounds: 2,
            failed_net_weight: 6.0,
            refill_zones: true,
            fill: FillMode::Refill,
            run_deadline: RunDeadline::default(),
        }
    }
}

/// Quality metrics of a run (all deterministic except `runtime_ms`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Metrics {
    /// No DRC violation introduced by ferroute (the hard gate).
    pub drc_clean: bool,
    pub introduced_violations: usize,
    /// All violations on the output board, including pre-existing ones.
    pub total_violations: usize,
    pub completion: f64,
    pub connections_total: usize,
    pub connections_missing: usize,
    pub wirelength_mm: f64,
    pub vias: usize,
    pub moved_footprints: usize,
    pub displacement_mm: f64,
    /// Per-net electrical rules the result does not meet (reported, never hidden).
    #[serde(default)]
    pub constraint_issues: usize,
    pub runtime_ms: f64,
}

/// Full pipeline result.
#[derive(Clone, Debug)]
pub struct PipelineResult {
    /// Internal: the refill split a pour net (the pipeline then re-runs without refill).
    pub refill_disconnects: bool,
    /// Diagnosis of the pours the refill split (empty when none).
    pub pour_splits: Vec<ferroute_drc::refill::PourSplit>,
    /// Internal: pour nets that still have more unconnected pads after the refill (and
    /// re-stitching) than before it, sorted.
    pub disconnected_nets: Vec<NetId>,
    /// The input board with the movability policy applied (edit invariants are checked
    /// against this board).
    pub policy_board: Board,
    /// Footprint moves + new copper relative to `policy_board`.
    pub edit: BoardEdit,
    pub board_after: Board,
    pub route: RouteStats,
    pub place: Option<PlaceResult>,
    pub drc: DrcReport,
    pub metrics: Metrics,
    pub failed_nets: Vec<NetId>,
    pub rounds: u32,
    /// How per-net rules changed derived widths before routing.
    pub rule_notes: Vec<String>,
    /// Per-net electrical constraints the routed board does not meet.
    pub constraint_issues: Vec<ConstraintIssue>,
    /// A deadline ([`PipelineConfig::run_deadline`], `router.deadline`) expired during the
    /// run: the result is the best state reached by then (still DRC-gated).
    pub timed_out: bool,
}

struct Candidate {
    placed: Board,
    moves: Vec<FootprintMove>,
    out: RouteOutcome,
    place: Option<PlaceResult>,
}

/// Weight of one via in the candidate cost, as equivalent trace length (µm).
const VIA_COST_UM: u64 = 4_000;
/// Weight of one routing-quality defect (sliver, right angle, via jog, pad-edge bend).
const DEFECT_COST_UM: u64 = 2_000;

fn quality(c: &Candidate) -> (usize, u64) {
    // Fewer failed nets first; then one weighted cost an expert would use: wire length plus
    // a few millimetres per via and per quality defect (vias and defects are not worth any
    // amount of extra wire).
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let wl = (c.out.stats.wirelength_nm / 1e3) as u64;
    let st = &c.out.stats;
    let defects = (st.slivers + st.right_angle_bends + st.via_jogs + st.near_pad_bends) as u64;
    let cost = wl + st.vias as u64 * VIA_COST_UM + defects * DEFECT_COST_UM;
    (c.out.failed.len(), cost)
}

fn moves_between(policy_board: &Board, placed: &Board) -> Vec<FootprintMove> {
    policy_board
        .footprints
        .iter()
        .zip(&placed.footprints)
        .enumerate()
        .filter(|(_, (a, b))| a.placement != b.placement)
        .map(|(i, (a, b))| FootprintMove {
            footprint: ferroute_board::FootprintId(u32::try_from(i).unwrap_or(u32::MAX)),
            from: a.placement,
            to: b.placement,
        })
        .collect()
}

/// Runs the pipeline.
///
/// On boards with an area array the planned escapes ([`ferroute_router::escape`]) are a
/// heuristic that usually raises completion but can also steer the negotiation into a
/// worse local optimum (or a via pattern that splits a pour). The pass therefore runs with
/// them first and, unless that pass is complete, once more without them; the better
/// result wins (ties go to the plain pass). Boards without an area array run once.
///
/// # Errors
/// Router errors (invalid board, impossible lattice).
pub fn run(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    // Wall time of the whole pipeline (escape, plain and pour-repair passes), not only of the
    // winning pass.
    let t0 = Instant::now();
    let _span = tracing::info_span!("seed", seed = cfg.seed).entered();
    let deadline = cfg.router.deadline.clone().or(cfg.run_deadline.start());
    let cfg = PipelineConfig {
        router: RouterConfig { deadline: deadline.clone(), ..cfg.router.clone() },
        ..cfg.clone()
    };
    let mut res = run_passes(board, &cfg)?;
    res.timed_out = deadline.expired();
    if res.timed_out {
        tracing::warn!("deadline reached: returning the best result so far");
        res.rule_notes.push(
            "time limit reached: this is the best result found before the deadline".to_owned(),
        );
    }
    res.metrics.runtime_ms = t0.elapsed().as_secs_f64() * 1e3;
    tracing::info!(
        completion = res.metrics.completion,
        missing = res.metrics.connections_missing,
        vias = res.metrics.vias,
        runtime_ms = res.metrics.runtime_ms,
        "pipeline done"
    );
    Ok(res)
}

/// Selection key of a finished pass, smaller is better: open connections of critical
/// (tier 0/1) nets, all open connections, introduced violations, a pour the refill split,
/// then wire length plus via weight. Every choice between passes uses it, so the emitted
/// result is never worse than an intermediate one by this order.
fn pass_key(r: &PipelineResult) -> (usize, usize, usize, bool, u64) {
    let critical = r
        .drc
        .connectivity
        .unconnected
        .iter()
        .filter(|u| ferroute_board::policy::criticality(&r.policy_board, u.net).tier <= 1)
        .count();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let wl = (r.metrics.wirelength_mm.max(0.0) * 1e3) as u64;
    (
        critical,
        r.metrics.connections_missing,
        r.metrics.introduced_violations,
        r.refill_disconnects,
        wl + r.metrics.vias as u64 * VIA_COST_UM,
    )
}

fn run_passes(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    if cfg.router.escape {
        let with = run_repaired(board, cfg)?;
        let no_array = with.route.escape_balls == 0;
        // Compared as it would be emitted: after the pour fallbacks.
        let with = finish_refill(board, cfg, with)?;
        if no_array {
            // No array (or nothing planned): this pass is the plain pass.
            return Ok(with);
        }
        if !with.refill_disconnects && with.metrics.connections_missing == 0 {
            return Ok(with);
        }
        if cfg.router.deadline.expired() {
            return Ok(with);
        }
        let plain_cfg = PipelineConfig {
            router: ferroute_router::RouterConfig { escape: false, ..cfg.router.clone() },
            ..cfg.clone()
        };
        let plain = run_plain(board, &plain_cfg)?;
        // Ties go to the plain pass.
        return Ok(if pass_key(&with) < pass_key(&plain) { with } else { plain });
    }
    run_plain(board, cfg)
}

fn run_plain(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    let first = run_repaired(board, cfg)?;
    finish_refill(board, cfg, first)
}

/// Extra cost factor for foreign copper on a pour layer in repair attempts (the router's
/// `pour_track_cost`): large values starve the plane layers of routes, small ones barely
/// steer; measured on the dense suite.
const POUR_TRACK_COST: f32 = 0.1;
/// Cost factor of the first avoid regions; doubled for the next attempt.
const POUR_AVOID_COST: f32 = 4.0;
/// Extra cost factor for copper of other nets in a thermal relief's spoke corridor.
const SPOKE_CORRIDOR_COST: f32 = 2.0;
/// Extra passes tried when a refill would split a pour.
const POUR_REPAIR_ATTEMPTS: u32 = 3;

/// Avoid regions for the router from diagnosed pour splits: per split and pour layer, the
/// nets whose movable copper walls the pour stay off that layer's pour area (soft cost).
fn avoid_regions(
    board: &Board,
    splits: &[ferroute_drc::refill::PourSplit],
    cost: f32,
) -> Vec<ferroute_router::pour::PourAvoid> {
    let mut out: Vec<ferroute_router::pour::PourAvoid> = Vec::new();
    for s in splits {
        let mut layers: Vec<ferroute_board::LayerId> = s.movable().map(|c| c.layer).collect();
        layers.sort_unstable();
        layers.dedup();
        for layer in layers {
            let area = board
                .zones
                .iter()
                .filter(|z| z.net == s.net)
                .flat_map(|z| z.fills.iter().filter(|f| f.layer == layer))
                .flat_map(|f| f.polys.iter().filter_map(|p| p.bbox()))
                .reduce(|a, b| a.union(b));
            let Some(area) = area else { continue };
            let mut nets: Vec<NetId> =
                s.movable().filter(|c| c.layer == layer).map(|c| c.net).collect();
            nets.sort_unstable();
            nets.dedup();
            out.push(ferroute_router::pour::PourAvoid { layer, area, cost, nets });
        }
    }
    out
}

/// [`run_once`] plus bounded repair of pour splits (INV-CONN-1 without giving up the
/// refill). The first pass is the plain pass, so boards without a split are untouched. When
/// the refill would split a pour, up to three more passes steer the router away from the
/// split, and the best one wins (no split first, then completion):
///
/// 1. every net pays a little for copper on pour layers (`pour_track_cost`);
/// 2. the nets whose copper walls the pour ([`ferroute_drc::refill::pour_splits`]) are
///    kept off that pour layer by an expensive avoid region;
/// 3. both, with doubled avoid cost and the cutters of every attempt so far.
///
/// An attempt that keeps the pours intact and is about as complete as the split pass
/// (within one percent) ends the search early.
fn run_repaired(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    let mut best = run_once(board, cfg)?;
    tracing::info!(
        disconnects = best.refill_disconnects,
        completion = best.metrics.completion,
        "pour pass 0"
    );
    if !best.refill_disconnects {
        return Ok(best);
    }
    let target = best.metrics.completion - 0.01;
    let mut splits = best.pour_splits.clone();
    let mut avoid: Vec<ferroute_router::pour::PourAvoid> = Vec::new();
    for attempt in 0..POUR_REPAIR_ATTEMPTS {
        if cfg.router.deadline.expired() {
            break;
        }
        let mut c = cfg.clone();
        match attempt {
            0 => c.router.pour_track_cost = POUR_TRACK_COST,
            1 => avoid.extend(avoid_regions(board, &splits, POUR_AVOID_COST)),
            _ => {
                c.router.pour_track_cost = POUR_TRACK_COST;
                avoid.extend(avoid_regions(board, &splits, 2.0 * POUR_AVOID_COST));
            }
        }
        if attempt > 0 {
            if avoid.is_empty() {
                break;
            }
            c.router.pour_avoid.clone_from(&avoid);
        }
        let next = run_once(board, &c)?;
        tracing::info!(
            attempt,
            disconnects = next.refill_disconnects,
            completion = next.metrics.completion,
            "pour repair"
        );
        splits.extend(next.pour_splits.iter().cloned());
        let (next_disconnects, next_completion) =
            (next.refill_disconnects, next.metrics.completion);
        if pass_key(&next) < pass_key(&best) {
            best = next;
        }
        if !best.refill_disconnects && best.metrics.completion >= target {
            break;
        }
        // An attempt that still splits a pour and is clearly less complete than the best
        // pass shows the avoid regions are costing more than they gain: stop early (each
        // pass costs minutes on dense boards).
        if next_disconnects && next_completion + 0.005 < best.metrics.completion {
            tracing::info!(attempt, "pour repair stopped early");
            break;
        }
    }
    Ok(best)
}

/// INV-CONN-1: when refilling around the new copper would split a pour and disconnect
/// pads of its net (even after re-stitching, see `restitch`), keep that pour intact
/// (obstacle mode) instead, and say so. Only the pours that still disconnect lose the
/// refill; when that is not enough (or covers every pour), all pours are kept.
fn finish_refill(
    board: &Board,
    cfg: &PipelineConfig,
    first: PipelineResult,
) -> Result<PipelineResult, RouteError> {
    if !first.refill_disconnects {
        return Ok(first);
    }
    if cfg.router.deadline.expired() {
        return Ok(with_open_pours_note(board, first, None));
    }
    let mut poured: Vec<NetId> =
        board.zones.iter().filter(|z| !z.is_unfilled()).map(|z| z.net).collect();
    poured.sort_unstable();
    poured.dedup();
    let nets = first.disconnected_nets.clone();
    let best = first;
    if !nets.is_empty() && nets.len() < poured.len() {
        let mut res = run_once_with(board, cfg, &nets)?;
        if !res.refill_disconnects {
            let names: Vec<&str> = nets.iter().map(|n| board.nets[n.idx()].name.as_str()).collect();
            res.rule_notes.push(format!(
                "copper pours of {} kept as obstacles: refill would disconnect them (INV-CONN-1)",
                names.join(", ")
            ));
            if pass_key(&res) <= pass_key(&best) {
                return Ok(res);
            }
        }
    }
    if cfg.router.deadline.expired() {
        return Ok(with_open_pours_note(board, best, None));
    }
    let mut res = run_once(board, &PipelineConfig { refill_zones: false, ..cfg.clone() })?;
    // Obstacle mode is a guard, never a loss: when the stored pours block the board (they
    // are stale after a rip-up of pour-net copper) and it completes less than the refilled
    // result, that result stands and its split-off pads are reported as open connections.
    if pass_key(&res) > pass_key(&best) {
        let obstacle = res.metrics.completion;
        return Ok(with_open_pours_note(board, best, Some(obstacle)));
    }
    res.rule_notes.push(
        "copper pours kept as obstacles: refill would disconnect a pour net (INV-CONN-1)"
            .to_owned(),
    );
    Ok(res)
}

/// The refilled result `r` stands although its pours leave pads unconnected: says so.
fn with_open_pours_note(
    board: &Board,
    mut r: PipelineResult,
    obstacle_completion: Option<f64>,
) -> PipelineResult {
    let names: Vec<&str> =
        r.disconnected_nets.iter().map(|n| board.nets[n.idx()].name.as_str()).collect();
    let why = obstacle_completion.map_or_else(
        || "no time left to try them as obstacles".to_owned(),
        |c| {
            format!(
                "keeping the pours as obstacles would complete less ({:.1} % vs {:.1} %)",
                c * 100.0,
                r.metrics.completion * 100.0
            )
        },
    );
    r.rule_notes.push(format!(
        "refilled pours of {} leave pads unconnected (reported as open); {why}",
        names.join(", ")
    ));
    r
}

/// Starved reliefs the run is answerable for: introduced ones, and any on a pour this
/// run regenerated (a ripped track that was a manual spoke starves a relief without new
/// copper nearby). `(zone, layer, pad)` in violation order.
fn starved_reliefs(
    drc: &DrcReport,
    edit: &BoardEdit,
) -> Vec<(u32, ferroute_board::LayerId, ferroute_board::PadId)> {
    let ours = |z: u32| edit.zone_fills.iter().any(|(zi, _)| *zi == z);
    drc.violations
        .iter()
        .filter(|v| v.kind == ferroute_drc::ViolationKind::StarvedThermal)
        .filter(|v| v.introduced || matches!(v.b, Some(ferroute_drc::ItemRef::Zone(z)) if ours(z)))
        .filter_map(|v| match (v.a, v.b, v.layer) {
            (ferroute_drc::ItemRef::Pad(p), Some(ferroute_drc::ItemRef::Zone(z)), Some(l)) => {
                Some((z, l, p))
            }
            _ => None,
        })
        .collect()
}

/// The first manual spoke for the starved relief of `pad` that the oracle accepts: the
/// relief is no longer starved and nothing else gets worse. Returns the track and the new
/// report.
fn manual_spoke(
    board: &Board,
    drc: &DrcReport,
    zi: u32,
    layer: ferroute_board::LayerId,
    pad: ferroute_board::PadId,
) -> Option<(ferroute_board::Track, DrcReport)> {
    let net = board.pad(pad).net;
    let width = board.rules.class_of(board, net).track_width;
    let before = drc.introduced().count();
    let starved_here = |r: &DrcReport| {
        r.violations.iter().any(|v| {
            v.kind == ferroute_drc::ViolationKind::StarvedThermal
                && v.a == ferroute_drc::ItemRef::Pad(pad)
                && v.layer == Some(layer)
        })
    };
    ferroute_drc::thermal::manual_spoke_tracks(board, zi as usize, layer, pad, width)
        .into_iter()
        .find_map(|t| {
            let mut trial = board.clone();
            trial.tracks.push(t.clone());
            let rep = ferroute_drc::check(&trial, &DrcConfig::default());
            (!starved_here(&rep) && rep.introduced().count() < before).then_some((t, rep))
        })
}

/// Rips the routed copper of every pair over its `max_uncoupled` limit whose rule does not
/// keep it (`route_uncoupled`); its nets join `failed`. Returns the vias and track length
/// (nm) removed.
fn drop_uncoupled_pairs(
    board: &Board,
    edit: &mut BoardEdit,
    failed: &mut Vec<NetId>,
    notes: &mut Vec<String>,
) -> (usize, f64) {
    let mut after = board.clone();
    after.apply(edit);
    let mut nets: Vec<NetId> = Vec::new();
    for pair in ferroute_board::autopair::all_pairs(board) {
        let Some(max) = pair.max_uncoupled.filter(|_| !pair.route_uncoupled) else { continue };
        let Some(m) = ferroute_drc::pairs::pair_metrics(&after, pair) else { continue };
        let uncoupled = m.uncoupled();
        if uncoupled <= max {
            continue;
        }
        notes.push(format!(
            "pair {}: {:.2} mm uncoupled > {:.2} mm allowed; left unrouted (`uncoupled = \"route\"` in its [[pair]] rule keeps it)",
            pair.name(board),
            ferroute_geom::units::nm_to_mm(uncoupled),
            ferroute_geom::units::nm_to_mm(max)
        ));
        nets.extend([pair.p, pair.n]);
    }
    if nets.is_empty() {
        return (0, 0.0);
    }
    let vias = edit.new_vias.iter().filter(|v| nets.contains(&v.net)).count();
    let nm: f64 =
        edit.new_tracks.iter().filter(|t| nets.contains(&t.net)).map(|t| t.start.dist(t.end)).sum();
    edit.new_tracks.retain(|t| !nets.contains(&t.net));
    edit.new_arcs.retain(|t| !nets.contains(&t.net));
    edit.new_vias.retain(|v| !nets.contains(&v.net));
    failed.extend(nets);
    failed.sort_unstable();
    failed.dedup();
    (vias, nm)
}

/// `true` while `pad`'s relief on `layer` is reported starved.
fn relief_starved(
    drc: &DrcReport,
    pad: ferroute_board::PadId,
    layer: ferroute_board::LayerId,
) -> bool {
    drc.violations.iter().any(|v| {
        v.kind == ferroute_drc::ViolationKind::StarvedThermal
            && v.a == ferroute_drc::ItemRef::Pad(pad)
            && v.layer == Some(layer)
    })
}

/// A starved relief: zone, layer, pad.
#[derive(Clone, Copy)]
struct Relief {
    zi: u32,
    layer: ferroute_board::LayerId,
    pad: ferroute_board::PadId,
}

/// An accepted re-route around a relief.
struct Rerouted {
    board: Board,
    edit: BoardEdit,
    drc: DrcReport,
    via_delta: i64,
    wl_delta_nm: f64,
}

/// Rips the routed copper of `nets` and routes them again with the relief's spoke corridors
/// as temporary keep-outs (the pours yield as in the main pass), then refills. Kept only
/// when the relief is no longer starved, fewer violations remain and no connection is lost.
#[allow(clippy::too_many_arguments)]
fn reroute_around_relief(
    board_after: &Board,
    edit: &BoardEdit,
    router: &RouterConfig,
    obstacle_nets: &[NetId],
    at: Relief,
    nets: &[NetId],
    refill_of: &dyn Fn(&Board) -> ferroute_drc::refill::Refill,
    before: &DrcReport,
) -> Result<Option<Rerouted>, RouteError> {
    let (mut b, mut e) = (board_after.clone(), edit.clone());
    let gone = |n: NetId, o: ferroute_board::Origin| {
        o == ferroute_board::Origin::Routed && nets.contains(&n)
    };
    let mut via_delta =
        -i64::try_from(b.vias.iter().filter(|v| gone(v.net, v.origin)).count()).unwrap_or(0);
    let mut wl_delta_nm = -b
        .tracks
        .iter()
        .filter(|t| gone(t.net, t.origin))
        .map(|t| t.start.dist(t.end))
        .sum::<f64>();
    b.tracks.retain(|t| !gone(t.net, t.origin));
    b.arcs.retain(|t| !gone(t.net, t.origin));
    b.vias.retain(|v| !gone(v.net, v.origin));
    e.new_tracks.retain(|t| !nets.contains(&t.net));
    e.new_arcs.retain(|t| !nets.contains(&t.net));
    e.new_vias.retain(|v| !nets.contains(&v.net));
    let mut w = b.clone();
    w.tracks.iter_mut().for_each(|t| t.origin = ferroute_board::Origin::Existing);
    w.arcs.iter_mut().for_each(|t| t.origin = ferroute_board::Origin::Existing);
    w.vias.iter_mut().for_each(|v| v.origin = ferroute_board::Origin::Existing);
    for z in &mut w.zones {
        z.yields = !z.is_unfilled() && !obstacle_nets.contains(&z.net);
    }
    for area in ferroute_drc::thermal::spoke_corridors(&b, at.zi as usize, at.pad) {
        w.keepouts.push(ferroute_board::Keepout {
            area,
            layers: ferroute_board::LayerSet::single(at.layer),
            no_tracks: true,
            no_vias: true,
            no_pads: false,
            no_footprints: false,
            no_pours: false,
            owner: None,
        });
    }
    let rc = RouterConfig {
        seed: router.seed.wrapping_add(0x7e1f),
        nets: Some(nets.to_vec()),
        first: nets.to_vec(),
        ..router.clone()
    };
    let out = ferroute_router::route(&w, &rc)?;
    via_delta += i64::try_from(out.edit.new_vias.len()).unwrap_or(0);
    wl_delta_nm += out.edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>();
    e.new_tracks.extend(out.edit.new_tracks.iter().cloned());
    e.new_arcs.extend(out.edit.new_arcs.iter().cloned());
    e.new_vias.extend(out.edit.new_vias.iter().cloned());
    b.apply(&BoardEdit {
        new_tracks: out.edit.new_tracks,
        new_arcs: out.edit.new_arcs,
        new_vias: out.edit.new_vias,
        ..BoardEdit::default()
    });
    let again = refill_of(&b);
    merge_fills(&mut e.zone_fills, &again.fills);
    b.apply(&BoardEdit { zone_fills: again.fills, ..BoardEdit::default() });
    let rep = ferroute_drc::check(&b, &DrcConfig::default());
    let ok = !relief_starved(&rep, at.pad, at.layer)
        && rep.introduced().count() < before.introduced().count()
        && rep.connectivity.connections_missing <= before.connectivity.connections_missing;
    Ok(ok.then_some(Rerouted { board: b, edit: e, drc: rep, via_delta, wl_delta_nm }))
}

fn missing_per_net(c: &ferroute_drc::Connectivity) -> std::collections::BTreeMap<NetId, usize> {
    let mut m = std::collections::BTreeMap::new();
    for u in &c.unconnected {
        *m.entry(u.net).or_insert(0) += 1;
    }
    m
}

/// Re-stitch rounds after a refill that disconnects pour pads.
const RESTITCH_ROUNDS: u32 = 2;

/// Nets whose unconnected-pad count grew from `before` to `after`, sorted.
fn grown_nets(
    before: &std::collections::BTreeMap<NetId, usize>,
    after: &std::collections::BTreeMap<NetId, usize>,
) -> Vec<NetId> {
    after
        .iter()
        .filter(|&(n, &c)| c > before.get(n).copied().unwrap_or(0))
        .map(|(&n, _)| n)
        .collect()
}

/// Merges `new` fills into `into`, a later fill of the same zone replacing the earlier one.
fn merge_fills(
    into: &mut Vec<(u32, Vec<ferroute_board::ZoneFill>)>,
    new: &[(u32, Vec<ferroute_board::ZoneFill>)],
) {
    for (zi, f) in new {
        match into.iter_mut().find(|(i, _)| i == zi) {
            Some(e) => e.1.clone_from(f),
            None => into.push((*zi, f.clone())),
        }
    }
}

fn run_once(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    run_once_with(board, cfg, &[])
}

/// One full pass. Pours of `obstacle_nets` are never refilled (kept as obstacles).
fn run_once_with(
    board: &Board,
    cfg: &PipelineConfig,
    obstacle_nets: &[NetId],
) -> Result<PipelineResult, RouteError> {
    let t0 = Instant::now();
    let mut policy_board = board.clone();
    if let Some((policy, _)) = &cfg.nudge {
        ferroute_place::apply_policy(&mut policy_board, policy);
    } else {
        for fp in &mut policy_board.footprints {
            fp.mobility = if fp.locked {
                ferroute_board::Mobility::Locked
            } else {
                ferroute_board::Mobility::Fixed
            };
        }
    }
    for z in &mut policy_board.zones {
        z.yields =
            cfg.refill_zones && !z.is_unfilled() && !z.fixed && !obstacle_nets.contains(&z.net);
    }
    // Per-net electrical rules → derived widths, before anything routes (INV-RULE-1).
    // Auto-discovered diff pairs (respects `[routing] auto_pairs`; idempotent when a rules
    // file already resolved them).
    ferroute_board::autopair::resolve_auto_pairs(&mut policy_board);
    let mut rule_notes = ferroute_board::constraints::resolve(&mut policy_board);
    rule_notes.extend(ferroute_board::policy::rule_notes(&policy_board));
    let mut router = RouterConfig { seed: cfg.seed, ..cfg.router.clone() };
    // Keep the spokes of thermal reliefs free (soft): copper of other nets in a spoke
    // corridor starves the relief once the pour is refilled (KiCad `starved_thermal`).
    router.pour_avoid.extend(
        ferroute_drc::thermal::relief_corridors(&policy_board).into_iter().filter_map(
            |(layer, c)| {
                Some(ferroute_router::pour::PourAvoid {
                    layer,
                    area: c.bbox()?,
                    cost: SPOKE_CORRIDOR_COST,
                    nets: Vec::new(),
                })
            },
        ),
    );
    // Window re-routes of open connections run once, on the winning candidate, instead of
    // inside every nudge round and competitor pass (they are the costliest LNS stage).
    let windows = router.lns.rounds > 0 && router.lns.window_rounds > 0;
    let router_full = router.clone();
    let router = if windows {
        RouterConfig {
            lns: ferroute_router::lns::LnsConfig { window_rounds: 0, ..router.lns },
            ..router
        }
    } else {
        router
    };
    let nudge =
        |from: &Board, weights: Vec<(NetId, f64)>, round: u32| -> (Board, Option<PlaceResult>) {
            let Some((_, pcfg)) = &cfg.nudge else { return (from.clone(), None) };
            let pc = PlaceConfig {
                seed: ferroute_geom::rng::splitmix64(cfg.seed ^ u64::from(round)),
                net_weights: weights,
                ..pcfg.clone()
            };
            let r = ferroute_place::optimize(from, &pc);
            let mut placed = from.clone();
            for m in &r.moves {
                placed.footprints[m.footprint.idx()].placement = m.to;
            }
            (placed, Some(r))
        };
    let (placed, place) = nudge(&policy_board, Vec::new(), 0);
    let out = ferroute_router::route(&placed, &router)?;
    let mut best = Candidate { moves: moves_between(&policy_board, &placed), placed, out, place };
    let mut rounds = 1;
    if cfg.nudge.is_some() {
        for round in 1..=cfg.lns_rounds {
            if best.out.failed.is_empty() {
                break;
            }
            rounds += 1;
            let weights = best.out.failed.iter().map(|&n| (n, cfg.failed_net_weight)).collect();
            let (placed, place) = nudge(&best.placed, weights, round);
            let out = ferroute_router::route(
                &placed,
                &RouterConfig { seed: cfg.seed.wrapping_add(u64::from(round)), ..router.clone() },
            )?;
            let cand =
                Candidate { moves: moves_between(&policy_board, &placed), placed, out, place };
            if quality(&cand) < quality(&best) {
                best = cand;
            }
        }
    }
    if cfg.nudge.is_some() && !best.moves.is_empty() {
        // Nudging may only help: after the LNS rounds, the un-nudged placement competes too.
        let out = ferroute_router::route(&policy_board, &router)?;
        let fixed = Candidate { moves: Vec::new(), placed: policy_board.clone(), out, place: None };
        if quality(&fixed) < quality(&best) {
            best = fixed;
        }
    }
    if windows && !best.out.failed.is_empty() {
        best.out = ferroute_router::window::improve_windows(&best.placed, &router_full, best.out)?;
    }
    let mut edit = BoardEdit {
        // The router's arcs (pair skew meander corners) are part of its copper.
        new_arcs: best.out.edit.new_arcs.clone(),
        moves: best.moves.clone(),
        new_tracks: best.out.edit.new_tracks.clone(),
        new_vias: best.out.edit.new_vias.clone(),
        zone_fills: Vec::new(),
    };
    // Length rules (length_min, match groups): meanders, each verified by the oracle.
    rule_notes.extend(ferroute_router::tune::tune_lengths(&policy_board, &mut edit));
    for w in &best.out.stats.uncoupled_pairs {
        rule_notes.push(format!("pair {w} — routed as two independent nets"));
    }
    if best.out.stats.via_in_pad_tried > 0 {
        let s = &best.out.stats;
        rule_notes.push(if s.via_in_pad_gain > 0 {
            format!(
                "via-in-pad (last resort): {} via(s) on {} candidate net(s) completed {} more net(s)",
                s.via_in_pad, s.via_in_pad_tried, s.via_in_pad_gain
            )
        } else {
            format!(
                "via-in-pad tried on {} failing net(s): no completion gain, dropped",
                s.via_in_pad_tried
            )
        });
    }
    // A pair that cannot meet its uncoupled-length limit is left unrouted and reported
    // failed, unless its rule keeps it (`[[pair]] uncoupled = "route"`): two independent
    // traces are not a differential pair.
    let mut failed_nets = best.out.failed.clone();
    let (pair_vias, pair_nm) =
        drop_uncoupled_pairs(&policy_board, &mut edit, &mut failed_nets, &mut rule_notes);
    let mut board_after = policy_board.clone();
    board_after.apply(&edit);
    let mut refill_disconnects = false;
    let mut pour_splits: Vec<ferroute_drc::refill::PourSplit> = Vec::new();
    let mut disconnected_nets: Vec<NetId> = Vec::new();
    let (mut via_delta, mut wl_delta_nm) = (-i64::try_from(pair_vias).unwrap_or(0), -pair_nm);
    let refill_of = |b: &Board| {
        let mut r = match cfg.fill {
            FillMode::Refill => ferroute_drc::refill::refill_zones(b),
            FillMode::Generate => ferroute_drc::fill::fill_zones(b),
        };
        r.fills.retain(|(zi, _)| !obstacle_nets.contains(&b.zones[*zi as usize].net));
        r
    };
    if cfg.refill_zones {
        let only_conn = DrcConfig {
            copper: false,
            edge: false,
            holes: false,
            keepouts: false,
            courtyards: false,
            sizes: false,
            ..DrcConfig::default()
        };
        let before = missing_per_net(&ferroute_drc::check(&board_after, &only_conn).connectivity);
        let refill = refill_of(&board_after);
        rule_notes.extend(refill.notes.iter().cloned());
        let unfilled = board_after.clone();
        edit.zone_fills.clone_from(&refill.fills);
        board_after
            .apply(&BoardEdit { zone_fills: edit.zone_fills.clone(), ..BoardEdit::default() });
        for z in &mut board_after.zones {
            z.yields = false;
        }
        let mut after =
            missing_per_net(&ferroute_drc::check(&board_after, &only_conn).connectivity);
        disconnected_nets = grown_nets(&before, &after);
        let first_splits = if disconnected_nets.is_empty() {
            Vec::new()
        } else {
            ferroute_drc::refill::pour_splits(&unfilled, &refill)
                .into_iter()
                .filter(|s| disconnected_nets.contains(&s.net))
                .collect()
        };
        // Re-stitch: pads the refill cut off from their pour get a short link and via into
        // the net's main fill. Introduced copper that walls a pour (the diagnosed cutters)
        // is ripped up and re-routed together with the stitch jobs, which go first; the pours
        // are then refilled around the new copper. A round is kept only when the board has
        // no more unconnected pads than before it.
        let pair_nets: Vec<NetId> =
            ferroute_board::autopair::all_pairs(&policy_board).flat_map(|p| [p.p, p.n]).collect();
        // Critical (tier 0/1) nets are never ripped for a stitch, and a round may not cost
        // them a connection.
        let critical = |n: NetId| ferroute_board::policy::criticality(&policy_board, n).tier <= 1;
        let critical_missing = |m: &std::collections::BTreeMap<NetId, usize>| -> usize {
            m.iter().filter(|(n, _)| critical(**n)).map(|(_, c)| c).sum()
        };
        for round in 0..RESTITCH_ROUNDS {
            if disconnected_nets.is_empty() || router.deadline.expired() {
                break;
            }
            let splits: Vec<_> = if round == 0 {
                first_splits.clone()
            } else {
                // Cutters of the current state, diagnosed against the original fills.
                let mut d = board_after.clone();
                for (z, o) in d.zones.iter_mut().zip(&policy_board.zones) {
                    z.fills.clone_from(&o.fills);
                }
                let r = refill_of(&d);
                ferroute_drc::refill::pour_splits(&d, &r)
                    .into_iter()
                    .filter(|s| disconnected_nets.contains(&s.net))
                    .collect()
            };
            let mut rip: Vec<NetId> = splits
                .iter()
                .flat_map(ferroute_drc::refill::PourSplit::movable)
                .map(|c| c.net)
                .filter(|n| {
                    *n != NetId::NONE
                        && !disconnected_nets.contains(n)
                        && !pair_nets.contains(n)
                        && !critical(*n)
                })
                .collect();
            rip.sort_unstable();
            rip.dedup();
            let base_missing: usize = after.values().sum();
            let snapshot = (board_after.clone(), edit.clone());
            let (mut ripped_vias, mut ripped_nm) = (0usize, 0.0f64);
            if !rip.is_empty() {
                let gone = |n: NetId, o: ferroute_board::Origin| {
                    o == ferroute_board::Origin::Routed && rip.contains(&n)
                };
                ripped_vias = board_after.vias.iter().filter(|v| gone(v.net, v.origin)).count();
                ripped_nm = board_after
                    .tracks
                    .iter()
                    .filter(|t| gone(t.net, t.origin))
                    .map(|t| t.start.dist(t.end))
                    .sum();
                board_after.tracks.retain(|t| !gone(t.net, t.origin));
                board_after.arcs.retain(|t| !gone(t.net, t.origin));
                board_after.vias.retain(|v| !gone(v.net, v.origin));
                edit.new_tracks.retain(|t| !rip.contains(&t.net));
                edit.new_arcs.retain(|t| !rip.contains(&t.net));
                edit.new_vias.retain(|v| !rip.contains(&v.net));
            }
            // The copper of this run is obstacle copper for the stitch pass (the router only
            // treats `Existing` copper as fixed).
            let mut b = board_after.clone();
            b.tracks.iter_mut().for_each(|t| t.origin = ferroute_board::Origin::Existing);
            b.arcs.iter_mut().for_each(|t| t.origin = ferroute_board::Origin::Existing);
            b.vias.iter_mut().for_each(|v| v.origin = ferroute_board::Origin::Existing);
            for z in &mut b.zones {
                z.yields = !z.is_unfilled() && !obstacle_nets.contains(&z.net);
            }
            let mut nets = disconnected_nets.clone();
            nets.extend(rip.iter().copied());
            let rc = RouterConfig {
                seed: cfg.seed.wrapping_add(0x5717 + u64::from(round)),
                nets: Some(nets),
                first: disconnected_nets.clone(),
                stitch_nets: disconnected_nets.clone(),
                ..router.clone()
            };
            let t_stitch = Instant::now();
            let out = ferroute_router::route(&b, &rc)?;
            let route_ms = t_stitch.elapsed().as_secs_f64() * 1e3;
            edit.new_tracks.extend(out.edit.new_tracks.iter().cloned());
            edit.new_arcs.extend(out.edit.new_arcs.iter().cloned());
            edit.new_vias.extend(out.edit.new_vias.iter().cloned());
            board_after.apply(&BoardEdit {
                new_tracks: out.edit.new_tracks.clone(),
                new_arcs: out.edit.new_arcs.clone(),
                new_vias: out.edit.new_vias.clone(),
                ..BoardEdit::default()
            });
            let again = refill_of(&board_after);
            merge_fills(&mut edit.zone_fills, &again.fills);
            board_after.apply(&BoardEdit { zone_fills: again.fills, ..BoardEdit::default() });
            let next = missing_per_net(&ferroute_drc::check(&board_after, &only_conn).connectivity);
            let missing: usize = next.values().sum();
            tracing::info!(
                round,
                ripped_nets = rip.len(),
                tracks = out.edit.new_tracks.len(),
                vias = out.edit.new_vias.len(),
                failed = out.failed.len(),
                attempted = out.stats.nets_attempted,
                gate_rips = out.stats.drc_gate_rips,
                missing_before = base_missing,
                missing_after = missing,
                route_ms,
                legality_ms = out.timings.legality_ms,
                negotiation_ms = out.timings.negotiation_ms,
                gate_ms = out.timings.gate_ms,
                refill_ms = t_stitch.elapsed().as_secs_f64() * 1e3 - route_ms,
                "pour re-stitch"
            );
            // A round that connects nothing more only adds churn: undo it and stop (the next
            // round would start from the same state).
            if missing >= base_missing || critical_missing(&next) > critical_missing(&after) {
                (board_after, edit) = snapshot;
                break;
            }
            via_delta += i64::try_from(out.stats.vias).unwrap_or(0)
                - i64::try_from(ripped_vias).unwrap_or(0);
            wl_delta_nm += out.stats.wirelength_nm - ripped_nm;
            after = next;
            disconnected_nets = grown_nets(&before, &after);
        }
        refill_disconnects = !disconnected_nets.is_empty();
        if refill_disconnects {
            pour_splits =
                first_splits.into_iter().filter(|s| disconnected_nets.contains(&s.net)).collect();
            for s in &pour_splits {
                tracing::info!(
                    net = s.net.0,
                    groups = s.groups,
                    cutters = s.cutters.len(),
                    movable = s.movable().count(),
                    "pour split"
                );
                for c in &s.cutters {
                    tracing::debug!(?c, "pour cutter");
                }
            }
        }
    }
    // Dead-end copper (partial routes of failed connections, hairpins of a failed pair)
    // connects nothing and is never emitted (INV-ROUTE-3).
    let (trimmed, cut_nm, cut_vias) =
        ferroute_router::topology::trim_dangling(&policy_board, &edit);
    if cut_nm > 0.0 || cut_vias > 0 {
        edit = trimmed;
        wl_delta_nm -= cut_nm;
        via_delta -= i64::try_from(cut_vias).unwrap_or(0);
        let refilled = cfg.refill_zones;
        board_after = policy_board.clone();
        board_after.apply(&edit);
        if refilled {
            for z in &mut board_after.zones {
                z.yields = false;
            }
        }
        rule_notes.push(format!(
            "{:.1} mm of dead-end copper and {cut_vias} via(s) removed (they connected nothing)",
            cut_nm / 1e6
        ));
    }
    debug_assert!(edit.check_invariants(&policy_board).is_ok());
    let mut drc = ferroute_drc::check(&board_after, &DrcConfig::default());
    // Starved thermal reliefs (INV-DRC-2). KiCad refills the pours itself, so a relief is
    // repaired in copper rather than by cutting the fill: (1) a manual spoke (a track from
    // the pad centre along a relief axis into the fill, which KiCad counts); (2) the routed
    // copper of ordinary nets that walls the relief is re-routed with the spoke corridors
    // kept clear; (3) last resort, the pad is isolated from the fill and the note says that
    // KiCad's refill will still report it.
    let pour_nets: Vec<NetId> = policy_board.zones.iter().map(|z| z.net).collect();
    for _ in 0..3 {
        let starved = starved_reliefs(&drc, &edit);
        if starved.is_empty() {
            break;
        }
        let mut changed = false;
        for (zi, layer, pad) in starved {
            if !relief_starved(&drc, pad, layer) {
                continue; // fixed by an earlier repair of this round
            }
            let label = {
                let p = board_after.pad(pad);
                format!("{}.{}", board_after.footprints[p.footprint.idx()].reference, p.number)
            };
            changed = true;
            if let Some((t, rep)) = manual_spoke(&board_after, &drc, zi, layer, pad) {
                board_after.tracks.push(t.clone());
                wl_delta_nm += t.start.dist(t.end);
                edit.new_tracks.push(t);
                drc = rep;
                rule_notes.push(format!(
                    "pad {label}: manual spoke added on layer {} (its thermal relief was starved)",
                    layer.0
                ));
                continue;
            }
            let blockers =
                ferroute_drc::thermal::relief_blockers(&board_after, zi as usize, layer, pad);
            let movable: Vec<NetId> = blockers
                .iter()
                .copied()
                .filter(|n| {
                    !pour_nets.contains(n)
                        && ferroute_board::policy::criticality(&policy_board, *n).tier > 1
                })
                .collect();
            if !movable.is_empty() && !router.deadline.expired() {
                let ctx = Relief { zi, layer, pad };
                if let Some(r) = reroute_around_relief(
                    &board_after,
                    &edit,
                    &router,
                    obstacle_nets,
                    ctx,
                    &movable,
                    &refill_of,
                    &drc,
                )? {
                    board_after = r.board;
                    edit = r.edit;
                    drc = r.drc;
                    via_delta += r.via_delta;
                    wl_delta_nm += r.wl_delta_nm;
                    let names: Vec<&str> =
                        movable.iter().map(|n| board_after.nets[n.idx()].name.as_str()).collect();
                    rule_notes.push(format!(
                        "pad {label}: {} re-routed clear of its thermal relief on layer {}",
                        names.join(", "),
                        layer.0
                    ));
                    continue;
                }
            }
            let polys = ferroute_drc::refill::isolate_pad(&board_after, zi as usize, layer, pad);
            let mut fills = board_after.zones[zi as usize].fills.clone();
            for f in fills.iter_mut().filter(|f| f.layer == layer) {
                f.polys.clone_from(&polys);
            }
            merge_fills(&mut edit.zone_fills, &[(zi, fills.clone())]);
            board_after.apply(&BoardEdit { zone_fills: vec![(zi, fills)], ..BoardEdit::default() });
            drc = ferroute_drc::check(&board_after, &DrcConfig::default());
            let names: Vec<&str> =
                blockers.iter().map(|n| board_after.nets[n.idx()].name.as_str()).collect();
            rule_notes.push(format!(
                "pad {label}: thermal relief on layer {} starved by {}; no spoke fits, so the pad is isolated from the written fill. KiCad's refill regenerates the relief and its DRC will report it starved: add a spoke by hand or move that copper",
                layer.0,
                if names.is_empty() { "fixed copper".to_owned() } else { names.join(", ") }
            ));
        }
        if !changed {
            break;
        }
    }
    let introduced = drc.introduced().count();
    for v in drc.introduced() {
        tracing::error!(?v.kind, ?v.a, ?v.b, ?v.layer, ?v.at, v.actual, v.required, "introduced violation");
    }
    let constraint_issues = ferroute_drc::rules::check_constraints(&board_after);
    rule_notes.extend(ferroute_drc::stitching::pour_via_warnings(&board_after));
    let metrics = Metrics {
        drc_clean: introduced == 0,
        introduced_violations: introduced,
        total_violations: drc.violations.len(),
        completion: drc.connectivity.completion(),
        connections_total: drc.connectivity.connections_total,
        connections_missing: drc.connectivity.connections_missing,
        wirelength_mm: (best.out.stats.wirelength_nm + wl_delta_nm).max(0.0) / 1e6,
        vias: usize::try_from(i64::try_from(best.out.stats.vias).unwrap_or(0) + via_delta)
            .unwrap_or(0),
        moved_footprints: edit.moves.len(),
        displacement_mm: edit
            .moves
            .iter()
            .map(|m| m.to.pos.dist(policy_board.footprints[m.footprint.idx()].original.pos))
            .sum::<f64>()
            / 1e6
            + 0.0, // normalise -0.0 (empty f64 sums are -0.0)
        constraint_issues: constraint_issues.len(),
        runtime_ms: t0.elapsed().as_secs_f64() * 1e3,
    };
    Ok(PipelineResult {
        refill_disconnects,
        pour_splits,
        disconnected_nets,
        policy_board,
        edit,
        board_after,
        route: best.out.stats.clone(),
        place: best.place,
        drc,
        metrics,
        failed_nets,
        rounds,
        rule_notes,
        constraint_issues,
        timed_out: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn synthetic_suite_is_clean_and_deterministic() {
        for spec in synth::suite("ci").into_iter().take(2) {
            let board = synth::generate(&spec);
            board.validate().expect("valid synthetic board");
            let cfg = PipelineConfig {
                router: RouterConfig {
                    accel: ferroute_router::Accel::Cpu,
                    ..RouterConfig::default()
                },
                nudge: Some((
                    MovePolicy::default(),
                    PlaceConfig { moves_per_fp: 100, ..PlaceConfig::default() },
                )),
                ..PipelineConfig::default()
            };
            let a = run(&board, &cfg).expect("run");
            assert!(
                a.metrics.drc_clean,
                "{}: {:#?}",
                spec.name,
                a.drc.introduced().collect::<Vec<_>>()
            );
            a.edit.check_invariants(&a.policy_board).expect("INV-EDIT-1");
            let b = run(&board, &cfg).expect("run");
            assert_eq!(a.edit, b.edit, "non-deterministic pipeline on {}", spec.name);
        }
    }

    #[test]
    fn deadlines_cut_short_without_breaking_the_gate() {
        let spec = synth::suite("ci").into_iter().nth(1).expect("spec");
        let board = synth::generate(&spec);
        let cfg = PipelineConfig {
            router: RouterConfig { accel: ferroute_router::Accel::Cpu, ..RouterConfig::default() },
            ..PipelineConfig::default()
        };
        let plain = run(&board, &cfg).expect("run");
        assert!(!plain.timed_out);
        // A deadline that never fires changes nothing (INV-DET-1).
        let never = PipelineConfig {
            run_deadline: RunDeadline::new(|| Deadline::new(|| false)),
            ..cfg.clone()
        };
        let same = run(&board, &never).expect("run");
        assert_eq!(same.edit, plain.edit);
        assert!(!same.timed_out);
        // An already expired one stops every optional stage: the result is still gated
        // (DRC clean, valid edit) and says it was cut short.
        let expired =
            PipelineConfig { run_deadline: RunDeadline::new(|| Deadline::new(|| true)), ..cfg };
        let cut = run(&board, &expired).expect("run");
        assert!(cut.timed_out);
        assert!(cut.metrics.drc_clean, "{:#?}", cut.drc.introduced().collect::<Vec<_>>());
        cut.edit.check_invariants(&cut.policy_board).expect("INV-EDIT-1");
        assert!(cut.route.negotiation.iterations <= 1, "{}", cut.route.negotiation.iterations);
        assert!(cut.rule_notes.iter().any(|n| n.contains("time limit")));
    }
}

#[cfg(test)]
mod rule_tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::constraints::{required_width, width_for_current};
    use ferroute_drc::rules::IssueKind;

    fn two_parts() -> (Board, NetId) {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let p = b.net("VBUS");
        let g = b.net("GND");
        b.smd2("R1", pt10(80, 100), 0.0, p, g);
        b.smd2("R2", pt10(220, 100), 0.0, p, g);
        (b.build(), p)
    }

    fn cfg() -> PipelineConfig {
        PipelineConfig {
            router: RouterConfig { accel: ferroute_router::Accel::Cpu, ..RouterConfig::default() },
            ..PipelineConfig::default()
        }
    }

    #[test]
    fn current_rules_widen_routed_traces_never_narrow() {
        let (mut board, p) = two_parts();
        board.nets[p.idx()].constraints.max_current_ma = Some(2000);
        let r = run(&board, &cfg()).expect("run");
        assert!(r.metrics.drc_clean);
        assert_eq!(r.metrics.completion, 1.0);
        let need = width_for_current(2000, 35_000, true, 10.0);
        assert_eq!(required_width(&r.board_after, p), need);
        let vbus: Vec<_> = r.edit.new_tracks.iter().filter(|t| t.net == p).collect();
        assert!(!vbus.is_empty());
        assert!(vbus.iter().all(|t| t.width >= need), "INV-RULE-1");
        assert_eq!(r.rule_notes.len(), 1, "{:?}", r.rule_notes);
        assert!(r.constraint_issues.is_empty(), "{:?}", r.constraint_issues);
    }

    #[test]
    fn unmet_rules_are_reported_not_silently_violated() {
        let (mut board, p) = two_parts();
        board.nets[p.idx()].constraints.length_max = Some(mm(1));
        let r = run(&board, &cfg()).expect("run");
        assert_eq!(r.metrics.constraint_issues, 1);
        assert!(matches!(
            r.constraint_issues[0].kind,
            IssueKind::Length { max: Some(m), .. } if m == mm(1)
        ));
    }
}

#[cfg(test)]
mod nudge_tests {
    use super::*;
    use ferroute_board::Mobility;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_geom::{Point, Rect};

    /// R1's net-A pad sits inside a no-track keep-out: unroutable where it is, routable
    /// once the unlocked passive is nudged (≤ 2 mm) out of it. J1 is locked.
    fn must_move_board() -> Board {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let a = b.net("A");
        let j1 = b.header("J1", pt10(50, 100), 0.0, &[a]);
        b.mobility(j1, Mobility::Locked);
        b.smd2("R1", pt10(200, 100), 0.0, a, NetId::NONE);
        b.keepout(
            Rect::new(Point::new(mm(18) + 500_000, 0), Point::new(mm(30), mm(20))),
            true,
            true,
        );
        b.build()
    }

    fn cfg(nudge: bool) -> PipelineConfig {
        PipelineConfig {
            router: RouterConfig { accel: ferroute_router::Accel::Cpu, ..RouterConfig::default() },
            nudge: nudge.then(|| (MovePolicy::default(), PlaceConfig::default())),
            ..PipelineConfig::default()
        }
    }

    #[test]
    fn connection_routes_only_after_nudging_an_unlocked_passive() {
        let board = must_move_board();
        board.validate().expect("valid");
        let fixed = run(&board, &cfg(false)).expect("run");
        assert!(fixed.metrics.drc_clean);
        assert_eq!(fixed.metrics.connections_missing, 1, "blocked without moving");
        let moved = run(&board, &cfg(true)).expect("run");
        assert!(moved.metrics.drc_clean, "{:?}", moved.drc.introduced().collect::<Vec<_>>());
        assert_eq!(moved.metrics.connections_missing, 0, "routes once R1 moves");
        moved.edit.check_invariants(&moved.policy_board).expect("INV-EDIT-1");
        assert!(moved.edit.moves.iter().all(|m| m.footprint.idx() == 1), "J1 locked");
        assert!(!moved.edit.moves.is_empty());
        let grid = PlaceConfig::default().grid;
        for m in &moved.edit.moves {
            assert_eq!(m.to.pos.x % grid, 0, "INV-PLACE-3");
            assert_eq!(m.to.pos.y % grid, 0, "INV-PLACE-3");
        }
    }
}

#[cfg(test)]
mod tune_tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_drc::rules::net_lengths;

    /// Two signals from a locked connector to two resistors at different distances,
    /// matched within 0.5 mm: the pipeline must meander the shorter one.
    #[test]
    fn pipeline_meets_length_matching_with_meanders() {
        let mut b = BoardBuilder::new(mm(45), mm(25), 2);
        let p = b.net("D_P");
        let n = b.net("D_N");
        let j = b.header("J1", pt10(40, 80), 0.0, &[p, n]);
        b.mobility(j, ferroute_board::Mobility::Locked);
        b.smd2("R1", pt10(400, 80), 0.0, p, NetId::NONE);
        b.smd2("R2", pt10(250, 105), 0.0, n, NetId::NONE);
        let mut board = b.build();
        for id in [p, n] {
            let c = &mut board.nets[id.idx()].constraints;
            c.match_group = Some("pair".into());
            c.skew_max = Some(mm(1) / 2);
        }
        let cfg = PipelineConfig {
            router: RouterConfig { accel: ferroute_router::Accel::Cpu, ..RouterConfig::default() },
            ..PipelineConfig::default()
        };
        let r = run(&board, &cfg).expect("run");
        assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
        assert_eq!(r.metrics.connections_missing, 0);
        assert!(r.constraint_issues.is_empty(), "{:?}", r.constraint_issues);
        assert!(r.rule_notes.iter().any(|n| n.contains("length tuned")), "{:?}", r.rule_notes);
        assert!(!r.edit.new_arcs.is_empty(), "meander corners are arcs");
        assert!(ferroute_drc::quality::acute_angles(&r.board_after).is_empty());
        let l = net_lengths(&r.board_after);
        assert!((l[p.idx()] - l[n.idx()]).abs() <= mm(1) / 2);
        r.edit.check_invariants(&r.policy_board).expect("INV-EDIT-1");
        let again = run(&board, &cfg).expect("run");
        assert_eq!(r.edit, again.edit, "deterministic");
    }
}

#[cfg(test)]
mod bus_match_tests {
    use super::*;
    use ferroute_board::constraints::MatchGroup;
    use ferroute_drc::rules::net_lengths;

    /// Nested groups (two pairs within 0.1 mm, CLK + both pairs within 0.5 mm) on the
    /// `bus_match` fixture, with the groups set programmatically.
    #[test]
    fn nested_bus_matching_is_met_in_fixed_and_nudging_mode() {
        let mut board = synth::bus_match();
        let id = |n: &str| board.net_by_name(n).expect("net");
        let (d0p, d0n, d1p, d1n, clk) = (id("D0_P"), id("D0_N"), id("D1_P"), id("D1_N"), id("CLK"));
        let mm = ferroute_board::builder::mm;
        let g = |name: &str, skew, nets: &[NetId]| MatchGroup {
            name: name.into(),
            skew_max: skew,
            by: ferroute_board::constraints::MatchBy::Length,
            nets: nets.to_vec(),
        };
        // The pairs are matched as plain length groups here, not coupled.
        board.policy.auto_pairs = false;
        board.match_groups = vec![
            g("pair0", mm(1) / 10, &[d0p, d0n]),
            g("pair1", mm(1) / 10, &[d1p, d1n]),
            g("bus", mm(1) / 2, &[d0p, d0n, d1p, d1n, clk]),
        ];
        for nudge in [false, true] {
            let cfg = PipelineConfig {
                router: RouterConfig {
                    accel: ferroute_router::Accel::Cpu,
                    ..RouterConfig::default()
                },
                nudge: nudge.then(|| (MovePolicy::default(), PlaceConfig::default())),
                ..PipelineConfig::default()
            };
            let r = run(&board, &cfg).expect("run");
            let tag = format!("nudge={nudge}");
            assert!(r.metrics.drc_clean, "{tag}: {:?}", r.drc.introduced().collect::<Vec<_>>());
            assert!((r.metrics.completion - 1.0).abs() < 1e-9, "{tag}");
            assert!(r.constraint_issues.is_empty(), "{tag}: {:?}", r.constraint_issues);
            assert!(!r.edit.new_arcs.is_empty(), "{tag}: meander corners are arcs");
            let l = net_lengths(&r.board_after);
            let spread = |n: &[NetId]| {
                let v: Vec<_> = n.iter().map(|x| l[x.idx()]).collect();
                v.iter().max().unwrap() - v.iter().min().unwrap()
            };
            assert!(spread(&[d0p, d0n]) <= mm(1) / 10, "{tag}");
            assert!(spread(&[d1p, d1n]) <= mm(1) / 10, "{tag}");
            assert!(spread(&[d0p, d0n, d1p, d1n, clk]) <= mm(1) / 2, "{tag}");
        }
    }
}

#[cfg(test)]
mod refill_tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{IslandRemoval, LayerId, LayerSet, PadConnection, Zone, ZoneFill};
    use ferroute_geom::Polygon;

    fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        Polygon::new(vec![pt10(x0, y0), pt10(x1, y0), pt10(x1, y1), pt10(x0, y1)])
    }

    /// `S` joins R1 (x 5 mm) to R2 (x 25 mm) on F.Cu only, but a GND pour fills the whole
    /// board height between x 11 and 19 mm: the only corridor.
    fn blocked_board() -> Board {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (s, q, q2, gnd) = (b.net("S"), b.net("Q"), b.net("Q2"), b.net("GND"));
        b.smd2("R1", pt10(50, 100), 0.0, q, s);
        b.smd2("R2", pt10(250, 100), 0.0, s, q2);
        b.smd2("G1", pt10(150, 30), 0.0, gnd, NetId::NONE);
        let mut board = b.build();
        let poly = rect(110, 5, 190, 195);
        board.zones.push(Zone {
            net: gnd,
            layers: LayerSet::single(LayerId(0)),
            outline: poly.clone(),
            cutouts: Vec::new(),
            fills: vec![ZoneFill { layer: LayerId(0), polys: vec![poly] }],
            clearance: 300_000,
            min_thickness: 250_000,
            priority: 0,
            pad_connection: PadConnection::Solid,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::Always,
            yields: false,
            fixed: false,
        });
        board
    }

    fn cfg(refill: bool) -> PipelineConfig {
        PipelineConfig {
            refill_zones: refill,
            router: RouterConfig {
                accel: ferroute_router::Accel::Cpu,
                layers: Some(LayerSet::single(LayerId(0))),
                ..RouterConfig::default()
            },
            ..PipelineConfig::default()
        }
    }

    #[test]
    fn refill_never_disconnects_a_pour_net() {
        // A second GND pad at the bottom: the pour is what joins the two GND pads, so a
        // signal cut across it would split GND (INV-CONN-1). The engine must keep GND
        // connected (pour as obstacle) and report the fallback.
        let mut board = blocked_board();
        let gnd = board.net_by_name("GND").expect("gnd");
        let fp = {
            let mut bb = BoardBuilder::new(mm(30), mm(20), 2);
            for n in ["S", "Q", "Q2", "GND"] {
                bb.net(n);
            }
            bb.smd2("G2", pt10(150, 170), 0.0, NetId(4), NetId::NONE);
            bb.build()
        };
        let mut pad = fp.pads[0].clone();
        pad.footprint =
            ferroute_board::FootprintId(u32::try_from(board.footprints.len()).expect("fp"));
        pad.net = gnd;
        let mut foot = fp.footprints[0].clone();
        foot.pads = vec![ferroute_board::PadId(u32::try_from(board.pads.len()).expect("pad"))];
        board.pads.push(pad);
        board.footprints.push(foot);
        let missing = |r: &PipelineResult| {
            r.drc.connectivity.unconnected.iter().filter(|u| u.net == gnd).count()
        };
        let input = ferroute_drc::check(&board, &DrcConfig::default());
        assert_eq!(input.connectivity.unconnected.iter().filter(|u| u.net == gnd).count(), 0);
        let r = run(&board, &cfg(true)).expect("run");
        assert_eq!(missing(&r), 0, "GND stays joined through its pour");
        assert!(r.metrics.drc_clean);
        assert!(
            r.rule_notes.iter().any(|n| n.contains("refill would disconnect")),
            "{:?}",
            r.rule_notes
        );
    }

    #[test]
    fn a_pour_over_the_only_corridor_yields_when_refill_is_enabled() {
        let board = blocked_board();
        let keep = run(&board, &cfg(false)).expect("run");
        assert!(keep.metrics.drc_clean);
        assert!(keep.metrics.connections_missing > 0, "pour blocks the corridor");
        assert!(keep.edit.zone_fills.is_empty());
        let r = run(&board, &cfg(true)).expect("run");
        assert!(r.metrics.drc_clean, "{:?}", r.drc.introduced().collect::<Vec<_>>());
        assert_eq!(r.metrics.connections_missing, 0, "routes through the pour");
        assert!(r.metrics.completion > keep.metrics.completion);
        assert_eq!(r.edit.zone_fills.len(), 1);
        assert!(r.board_after.zones.iter().all(|z| !z.yields));
        r.edit.check_invariants(&r.policy_board).expect("INV-EDIT-1");
        // The pour was cut in two; the half without the GND pad is gone.
        let regions = ferroute_geom::boolean::regions_of(&r.board_after.zones[0].fills[0].polys);
        assert_eq!(regions.len(), 1, "{regions:?}");
        assert!(r.drc.is_clean(), "{:#?}", r.drc.violations);
        let again = run(&board, &cfg(true)).expect("run");
        assert_eq!(r.edit, again.edit, "deterministic");
    }

    #[test]
    fn avoid_regions_keep_the_wall_nets_off_the_pour_layer() {
        use ferroute_drc::refill::{Cutter, PourSplit};
        use ferroute_drc::{ItemRef, ItemRef::Track};
        let board = blocked_board();
        let gnd = board.net_by_name("GND").expect("gnd");
        let s = board.net_by_name("S").expect("s");
        let q = board.net_by_name("Q").expect("q");
        let cut = |item: ItemRef, net: NetId, introduced: bool| Cutter {
            item,
            net,
            layer: LayerId(0),
            bbox: ferroute_geom::Rect::new(
                ferroute_geom::Point::new(0, 0),
                ferroute_geom::Point::new(1, 1),
            ),
            introduced,
        };
        let split = PourSplit {
            net: gnd,
            groups: 2,
            cutters: vec![cut(Track(0), s, true), cut(Track(1), s, true), cut(Track(2), q, false)],
        };
        let a = avoid_regions(&board, &[split], 4.0);
        assert_eq!(a.len(), 1, "one pour layer");
        assert_eq!(a[0].layer, LayerId(0));
        assert_eq!(a[0].nets, vec![s], "only movable cutters pay, once");
        assert!((a[0].cost - 4.0).abs() < 1e-6);
        let fill = board.zones[0].fills[0].polys[0].bbox().expect("bbox");
        assert_eq!(a[0].area, fill, "the whole pour layer");
        assert!(avoid_regions(&board, &[], 4.0).is_empty());
    }

    #[test]
    fn the_pour_repair_path_is_deterministic_across_thread_counts() {
        // The split case runs the plain pass, the repair attempts and the obstacle fallback.
        let mut board = blocked_board();
        let gnd = board.net_by_name("GND").expect("gnd");
        let mut bb = BoardBuilder::new(mm(30), mm(20), 2);
        for n in ["S", "Q", "Q2", "GND"] {
            bb.net(n);
        }
        bb.smd2("G2", pt10(150, 170), 0.0, NetId(4), NetId::NONE);
        let extra = bb.build();
        let mut pad = extra.pads[0].clone();
        pad.footprint =
            ferroute_board::FootprintId(u32::try_from(board.footprints.len()).expect("fp"));
        pad.net = gnd;
        let mut foot = extra.footprints[0].clone();
        foot.pads = vec![ferroute_board::PadId(u32::try_from(board.pads.len()).expect("pad"))];
        board.pads.push(pad);
        board.footprints.push(foot);
        let runs: Vec<_> = [1usize, 4]
            .iter()
            .map(|&n| {
                let pool = rayon::ThreadPoolBuilder::new().num_threads(n).build().expect("pool");
                pool.install(|| run(&board, &cfg(true)).expect("run").edit)
            })
            .collect();
        assert_eq!(runs[0], runs[1]);
    }
}
