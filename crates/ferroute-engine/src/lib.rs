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

mod ends;
mod least;
mod open;
pub mod portfolio;
mod rounds;
pub mod score;
pub mod synth;
pub mod why;

use ferroute_board::ripup::RemovedItems;
use ferroute_board::{Board, BoardEdit, FootprintMove, LayerId, LayerSet, NetId, Origin, ZoneFill};
use ferroute_drc::rules::ConstraintIssue;
use ferroute_drc::{DrcConfig, DrcReport, ItemRef};
use ferroute_geom::Coord;
use ferroute_place::{MovePolicy, PlaceConfig, PlaceResult};
use ferroute_router::deadline::Deadline;
use ferroute_router::progress;
use ferroute_router::{RouteError, RouteOutcome, RouteStats, RouterConfig};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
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
    /// Adds a via of the plane net beside each new layer change of a fast net whose return
    /// current would otherwise have no short way between the planes
    /// (`ferroute_router::returnvia`).
    #[serde(default = "default_true")]
    pub return_vias: bool,
    /// Gives each decoupling capacitor above a plane but far from the next via into it a via
    /// of its own (`ferroute_router::capdrop`).
    #[serde(default = "default_true")]
    pub capacitor_vias: bool,
    /// Lay copper areas along the unlocked traces of supply nets ([`ferroute_router::supply`]).
    pub supply_areas: bool,
    /// Where nets stay open at the sizes of their classes, let their traces and vias go down to
    /// the least that the board and its custom rules allow. What has room keeps its size.
    pub board_minimums: bool,
    /// Move fast traces that run side by side apart where there is room, at the same length
    /// and via count (`ferroute_router::spread`).
    #[serde(default = "default_true")]
    pub spread: bool,
    /// Give the nets of large boards shorter trees at the end, moving what is in their way
    /// ([`ferroute_router::shorten`]). Small boards have the neighbourhood search for that.
    pub shorten: bool,
    /// The same with [`Self::only_open`], where it moves copper that was on the board before.
    pub shorten_old: bool,
    /// Curves in place of the bends of new traces, with radii up to this (nm); `None` keeps
    /// 45° bends (`ferroute_router::curves`).
    #[serde(default)]
    pub curves: Option<Coord>,
    /// Only finish a routed board: open connections are routed round its copper, and where
    /// there is no way, unlocked copper beside them is routed again. All other copper stays,
    /// parts stay, and [`PipelineResult::removed`] lists what was taken off.
    #[serde(default)]
    pub only_open: bool,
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
            return_vias: true,
            capacitor_vias: true,
            supply_areas: false,
            board_minimums: false,
            spread: true,
            shorten: true,
            shorten_old: false,
            curves: None,
            only_open: false,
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
    /// Copper of the input board that the edit replaces (only with
    /// [`PipelineConfig::only_open`]); `policy_board` is without it.
    pub removed: RemovedItems,
    pub board_after: Board,
    pub route: RouteStats,
    pub place: Option<PlaceResult>,
    pub drc: DrcReport,
    pub metrics: Metrics,
    pub failed_nets: Vec<NetId>,
    /// Every open connection and why it is open ([`why`]).
    pub open: Vec<why::Open>,
    pub rounds: u32,
    /// How per-net rules changed derived widths before routing.
    pub rule_notes: Vec<String>,
    /// Per-net electrical constraints the routed board does not meet.
    pub constraint_issues: Vec<ConstraintIssue>,
    /// A deadline ([`PipelineConfig::run_deadline`], `router.deadline`) expired during the
    /// run: the result is the best state reached by then (still DRC-gated).
    pub timed_out: bool,
    /// The pass's routed candidate before its finishing stage, for the core guard's
    /// refinement ([`refine_toward`]).
    staged: Option<Box<Staged>>,
}

#[derive(Clone, Debug)]
struct Candidate {
    placed: Board,
    moves: Vec<FootprintMove>,
    out: RouteOutcome,
    place: Option<PlaceResult>,
    /// The window re-routes of its open connections have run on `out`.
    windowed: bool,
}

/// Most open nets a candidate may have and still get the window re-routes before it is
/// ranked against a rival with fewer (candidates on dense boards differ by tens of nets
/// and are ranked as the router left them; the winner gets the re-routes anyway).
const WINDOW_RANK_MAX: usize = 3;

/// Gives `c` its window re-routes before it is ranked against `rival`, when it would lose
/// only on open nets: it has more than `rival` (at most [`WINDOW_RANK_MAX`]) at a lower cost.
/// The winner of a ranking gets the same re-routes afterwards, so a candidate is ranked by
/// what they leave of its open connections (not by the router call alone).
fn window_first(
    c: &mut Candidate,
    rival: &Candidate,
    windows: Option<&RouterConfig>,
) -> Result<(), RouteError> {
    let Some(rc) = windows else { return Ok(()) };
    let ((f, cost), (rf, rcost)) = (quality(c), quality(rival));
    if c.windowed || f <= rf || f > WINDOW_RANK_MAX || cost >= rcost {
        return Ok(());
    }
    c.out = ferroute_router::window::improve_windows(&c.placed, rc, c.out.clone())?;
    c.windowed = true;
    Ok(())
}

/// Is `cand` better than `best`, each ranked after the window re-routes it would need to
/// win ([`window_first`])?
fn ranks_better(
    best: &mut Candidate,
    cand: &mut Candidate,
    windows: Option<&RouterConfig>,
) -> Result<bool, RouteError> {
    window_first(cand, best, windows)?;
    window_first(best, cand, windows)?;
    Ok(quality(cand) < quality(best))
}

fn quality(c: &Candidate) -> (usize, u64) {
    // Fewer failed nets first; then the router's weighted quality cost.
    (c.out.failed.len(), c.out.stats.quality_cost_um())
}

fn log_candidate(what: &str, c: &Candidate, kept: bool) {
    let (failed, cost_um) = quality(c);
    tracing::debug!(
        moves = c.moves.len(),
        failed,
        cost_um,
        vias = c.out.stats.vias,
        kept,
        "{what}"
    );
    progress::step(|| match failed {
        0 => format!("{what}: every net routed"),
        n => format!("{what}: {n} net(s) not complete yet"),
    });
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
/// worse local optimum, a costlier via pattern or one that splits a pour. The pass
/// therefore runs with them and once more without them; the better result wins by
/// missing connections, then the quality cost (ties go to the plain pass). Boards without
/// an area array run once.
///
/// # Errors
/// Router errors (invalid board, impossible lattice).
pub fn run(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    // Wall time of the whole pipeline (escape, plain and pour-repair passes), not only of the
    // winning pass.
    let t0 = Instant::now();
    let _span = tracing::info_span!("seed", seed = cfg.seed).entered();
    let deadline = cfg.router.deadline.clone().or(cfg.run_deadline.start());
    let mut cfg = PipelineConfig {
        router: RouterConfig { deadline: deadline.clone(), ..cfg.router.clone() },
        ..cfg.clone()
    };
    cfg.router.fewest_give_way |= connections(board) > BIG_BOARD_CONNECTIONS;
    if connections(board) > LARGE_BOARD_CONNECTIONS {
        cfg.router.lns.window_batch = cfg.router.lns.window_batch.max(LARGE_BOARD_WINDOWS);
    }
    cfg.router.finer = Some(finer(board, &cfg)?);
    let cfg = &cfg;
    progress::step(|| {
        let c = ferroute_drc::connectivity::analyse(board, &ferroute_drc::copper_items(board));
        format!(
            "routing: {} of {} connections open, {} threads, seed {}",
            c.connections_missing,
            c.connections_total,
            rayon::current_num_threads(),
            cfg.seed
        )
    });
    let mut res = if cfg.only_open {
        open::finish_open(board, cfg)?
    } else if guards(cfg, board) {
        // The nudge rounds, window re-routes and pour repairs downstream start from
        // different results with each core and can end worse, so the comparison is between
        // whole pipelines (both pure functions of their inputs), run side by side.
        let (own, lattice) = guard_pipelines(cfg);
        let (topo, lat) = rayon::join(|| run_passes(board, &own), || run_passes(board, &lattice));
        let (mut topo, lat) = (topo?, lat?);
        let mut keep = topo_wins(&topo, &lat);
        // Candidates that lose under the strict rule but may still win by weighted cost
        // ([`cost_wins`]), the last resort once every refinement has lost.
        let mut cheapest = None;
        if !keep {
            keep_cheaper(&mut cheapest, &topo, &lat);
        }
        let (mut refined, mut reseeded) = (false, false);
        // Each of the following is optional: none starts once the time is up.
        let on = || !deadline.expired();
        if !keep
            && on()
            && let Some(r) = refine(cfg, &topo, &lat, &mut cheapest)?
        {
            (topo, keep, refined) = (r, true, true);
        }
        // Where that loses on a small board, a second topological pipeline from another
        // seed (another nudged placement, net order and LNS stream) gets the same chance:
        // the topological result swings with the seed. Where that loses too, a third from
        // the same seed with cheaper vias: it trades vias for length the other way.
        let mut repriced = false;
        if !keep && small_board(cfg, &lat) {
            for (k, alt_cfg) in [reseed(&own), reprice(&own)].iter().enumerate() {
                if !on() {
                    break;
                }
                let alt = run_passes(board, alt_cfg)?;
                let won = if topo_wins(&alt, &lat) {
                    Some(alt)
                } else {
                    keep_cheaper(&mut cheapest, &alt, &lat);
                    refine(cfg, &alt, &lat, &mut cheapest)?
                };
                if let Some(r) = won {
                    (topo, keep, reseeded, repriced) = (r, true, true, k == 1);
                    break;
                }
            }
        }
        // Last, the first candidate takes the lattice's copper wherever that wins, each
        // graft widened by the nets it collides with: often a tie with the lattice that
        // the strict rule then improves.
        let mut closed = false;
        if !keep
            && on()
            && small_board(cfg, &lat)
            && let Some(r) = refine_toward(&topo, &lat, Refinement::Closure)?
        {
            if topo_wins(&r, &lat) {
                (topo, keep, closed) = (r, true, true);
            } else {
                keep_cheaper(&mut cheapest, &r, &lat);
            }
        }
        // Then the best mix of the two candidates' independent parts (partition crossover).
        let mut crossed = false;
        if !keep
            && on()
            && small_board(cfg, &lat)
            && let Some(r) = refine_toward(&topo, &lat, Refinement::Cross)?
        {
            if topo_wins(&r, &lat) {
                (topo, keep, crossed) = (r, true, true);
            } else {
                keep_cheaper(&mut cheapest, &r, &lat);
            }
        }
        // The weighted candidate, if any, is the topological result reported and returned.
        let mut placed_on_lattice = false;
        if !keep
            && on()
            && small_board(cfg, &lat)
            && cfg.nudge.is_some()
            && let Some(t) = on_lattice_placement(&own, &lat)?
        {
            // A strict win this late competes with the weighted candidates: the cheaper
            // stays (the strict win on a tie).
            let mut won = None;
            if topo_wins(&t, &lat) {
                won = Some(t);
            } else {
                keep_cheaper(&mut cheapest, &t, &lat);
                for how in [Refinement::Graft, Refinement::Cross] {
                    if let Some(r) = refine_toward(&t, &lat, how)? {
                        if topo_wins(&r, &lat) {
                            won = Some(r);
                            break;
                        }
                        keep_cheaper(&mut cheapest, &r, &lat);
                    }
                }
            }
            if let Some(w) = won.filter(|w| {
                cheapest
                    .as_ref()
                    .is_none_or(|c| w.route.quality_cost_um() <= c.route.quality_cost_um())
            }) {
                (topo, keep, placed_on_lattice) = (w, true, true);
            }
        }
        let weighted = !keep && cheapest.is_some();
        if let Some(c) = cheapest.filter(|_| weighted) {
            topo = c;
        }
        tracing::debug!(
            topo_missing = topo.metrics.connections_missing,
            topo_cost = topo.route.quality_cost_um(),
            lattice_missing = lat.metrics.connections_missing,
            lattice_cost = lat.route.quality_cost_um(),
            topo_mm = topo.metrics.wirelength_mm,
            lattice_mm = lat.metrics.wirelength_mm,
            topo_vias = topo.metrics.vias,
            lattice_vias = lat.metrics.vias,
            topo_defects = ?defect_counts(&topo),
            lattice_defects = ?defect_counts(&lat),
            refined,
            reseeded,
            repriced,
            closed,
            crossed,
            placed_on_lattice,
            weighted,
            keep,
            "core guard"
        );
        if keep || weighted { topo } else { lat }
    } else {
        let topo = cfg.router.core == ferroute_router::Core::Topo && cfg.router.topo.best_of;
        let own = if topo { &guard_pipelines(cfg).1 } else { cfg };
        let res = if pours_close_connections(cfg, board) {
            open::pours_first(board, own)?
        } else {
            let res = run_passes(board, own)?;
            let large = || connections(board) > LARGE_BOARD_CONNECTIONS;
            let open = cfg.router.lns.window_rounds > 0 && res.metrics.connections_missing > 0;
            if res.windows_wait() || (open && large()) {
                open::windows_after(board, own, res)?
            } else {
                res
            }
        };
        if cfg.shorten && connections(board) > LARGE_BOARD_CONNECTIONS {
            open::shorter(board, own, res)?
        } else {
            res
        }
    };
    if !cfg.only_open && cfg.router.lns.window_rounds > 0 {
        let topo = cfg.router.core == ferroute_router::Core::Topo && cfg.router.topo.best_of;
        let own = if topo { &guard_pipelines(cfg).1 } else { cfg };
        res = open::last_windows(board, own, open::OldCopper::Stays, res)?;
        res = open::with_least_sizes(board, own, open::OldCopper::Stays, res)?;
    }
    least::name_them(&mut res);
    ends::settle_ends(&mut res, &deadline);
    if cfg.return_vias && !cfg.only_open && !deadline.expired() {
        add_return_vias(&mut res, &deadline);
    }
    if cfg.capacitor_vias && !cfg.only_open && !deadline.expired() {
        add_capacitor_vias(&mut res, &deadline);
    }
    if cfg.supply_areas && !deadline.expired() {
        add_supply_areas(&mut res, &deadline);
    }
    if let Some(radius) = cfg.curves.filter(|&r| r > 0 && !deadline.expired()) {
        curve_bends(&mut res, radius, &deadline);
    }
    res.timed_out = deadline.expired();
    if res.timed_out {
        tracing::warn!("deadline reached: returning the best result so far");
        res.rule_notes.push(
            "stopped early (time limit or interrupt): this is the best result found by then"
                .to_owned(),
        );
    }
    let mut open: Vec<NetId> = res.drc.connectivity.unconnected.iter().map(|u| u.net).collect();
    open.dedup();
    res.rule_notes.extend(why::wide_rules(&res.board_after, &open));
    if !cfg.board_minimums {
        res.rule_notes.extend(why::wide_classes(&res.board_after, &open));
    }
    res.open = why::explain(
        &res.board_after,
        &res.drc.connectivity.unconnected,
        &cfg.router,
        res.timed_out,
    );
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

/// Gives the finished board's fast layer changes a return via each
/// ([`ferroute_router::returnvia`]): all of them, or else those that the oracle accepts. A via is kept only if the board has no new violation and no more open
/// connections with its pours cut back around it.
fn add_return_vias(res: &mut PipelineResult, deadline: &Deadline) {
    let refilled = refilled_zones(res);
    let audit = ferroute_drc::electrical::AuditConfig::default();
    let vias = ferroute_router::returnvia::return_vias(&res.board_after, &refilled, &audit);
    let copper: Vec<BoardEdit> =
        vias.into_iter().map(|v| BoardEdit { new_vias: vec![v], ..BoardEdit::default() }).collect();
    let kept = add_copper(res, &refilled, &copper, deadline);
    if kept > 0 {
        res.rule_notes.push(format!(
            "{kept} via(s) added beside layer changes of fast nets for the return current"
        ));
    }
}

/// Gives decoupling capacitors far from their plane a via each
/// ([`ferroute_router::capdrop`]), inside the same gate as [`add_return_vias`].
fn add_capacitor_vias(res: &mut PipelineResult, deadline: &Deadline) {
    let refilled = refilled_zones(res);
    let audit = ferroute_drc::electrical::AuditConfig::default();
    let drops = ferroute_router::capdrop::capacitor_drops(&res.board_after, &refilled, &audit);
    let copper: Vec<BoardEdit> = drops
        .into_iter()
        .map(|d| BoardEdit { new_tracks: d.stub, new_vias: vec![d.via], ..BoardEdit::default() })
        .collect();
    let kept = add_copper(res, &refilled, &copper, deadline);
    if kept > 0 {
        res.rule_notes
            .push(format!("{kept} via(s) added beside capacitors far from the way to their plane"));
    }
}

/// Lays copper areas along the unlocked supply traces ([`ferroute_router::supply`]): all of them,
/// or else those the oracle accepts with the pours below cut again.
fn add_supply_areas(res: &mut PipelineResult, deadline: &Deadline) {
    let areas = ferroute_router::supply::areas(&res.board_after, &refilled_zones(res));
    let first = res.board_after.zones.len();
    lay_areas(res, &areas, deadline);
    let laid = &res.board_after.zones[first..];
    if laid.is_empty() {
        return;
    }
    let worth = |z| ferroute_router::supply::worth(&res.board_after, z);
    #[allow(clippy::cast_precision_loss)]
    let mm2 = laid.iter().filter_map(worth).sum::<i128>() as f64 / 1e12;
    let note = format!("{} copper area(s) along supply traces, {mm2:.0} mm²", laid.len());
    res.rule_notes.push(note);
}

/// Adds the areas the finished board accepts: all but those a violation names, or else by
/// halves.
fn lay_areas(res: &mut PipelineResult, areas: &[ferroute_board::Zone], deadline: &Deadline) {
    if areas.is_empty() || deadline.expired() {
        return;
    }
    let Err(bad) = try_areas(res, areas) else { return };
    tracing::debug!(areas = areas.len(), bad = bad.len(), "copper areas refused");
    if !bad.is_empty() {
        let rest: Vec<_> = areas.iter().filter(|a| !bad.contains(a)).cloned().collect();
        return lay_areas(res, &rest, deadline);
    }
    if areas.len() == 1 {
        return;
    }
    let (a, b) = areas.split_at(areas.len() / 2);
    lay_areas(res, a, deadline);
    lay_areas(res, b, deadline);
}

/// Adds those of `areas` that hold enough copper, if the board stays as legal and as
/// connected as it is. Pours of lower priority are cut again on the layers they share.
///
/// # Errors
/// The areas that new violations name (none if only connections were lost).
fn try_areas(
    res: &mut PipelineResult,
    areas: &[ferroute_board::Zone],
) -> Result<(), Vec<ferroute_board::Zone>> {
    let refilled = refilled_zones(res);
    let first = refilled.len();
    let filled = |areas: &[ferroute_board::Zone]| {
        let mut b = res.board_after.clone();
        b.zones.extend_from_slice(areas);
        let mut fills = ferroute_drc::fill::fill_zones(&b).fills;
        fills.retain(|(zi, _)| refilled.get(*zi as usize).copied().unwrap_or(true));
        for (zi, zone) in &mut fills {
            let old = &b.zones[*zi as usize];
            for f in zone.iter_mut().filter(|_| (*zi as usize) < first) {
                let below = areas.iter().any(|a| {
                    a.layers.contains(f.layer)
                        && (a.outline.bbox().zip(old.outline.bbox()))
                            .is_some_and(|(a, o)| a.intersects(o))
                });
                if let Some(was) = old.fills.iter().find(|o| o.layer == f.layer && !below) {
                    f.polys.clone_from(&was.polys);
                }
            }
        }
        b.apply(&BoardEdit { zone_fills: fills.clone(), ..BoardEdit::default() });
        (b, fills)
    };
    let (mut b, mut fills) = filled(areas);
    let good: Vec<ferroute_board::Zone> = (areas.iter().zip(&b.zones[first..]))
        .filter(|(_, z)| ferroute_router::supply::worth(&b, z).is_some())
        .map(|(a, _)| a.clone())
        .collect();
    if good.is_empty() {
        return Ok(());
    }
    if good.len() < areas.len() {
        (b, fills) = filled(&good);
    }
    let drc = ferroute_drc::check(&b, &DrcConfig::default());
    let issues = ferroute_drc::rules::check_constraints(&b);
    if drc.introduced().count() > res.metrics.introduced_violations
        || drc.violations.len() > res.metrics.total_violations
        || drc.connectivity.connections_missing > res.metrics.connections_missing
        || issues.len() > res.constraint_issues.len()
    {
        let named: BTreeSet<usize> = (drc.violations.iter())
            .flat_map(|v| [Some(v.a), v.b])
            .filter_map(|i| match i {
                Some(ItemRef::Zone(z)) => (z as usize).checked_sub(first),
                _ => None,
            })
            .collect();
        return Err(good
            .into_iter()
            .enumerate()
            .filter(|(i, _)| named.contains(i))
            .map(|(_, z)| z)
            .collect());
    }
    res.edit.new_zones.extend_from_slice(&good);
    merge_fills(&mut res.edit.zone_fills, &fills);
    (res.board_after, res.drc, res.constraint_issues) = (b, drc, issues);
    Ok(())
}

/// Rounds of tighter curves before those still in the way are given up.
const CURVE_ROUNDS: usize = 8;

/// Curves the bends of the new traces ([`ferroute_router::curves`]) as wide as the oracle
/// allows, with the pours cut back round them. Nothing changes if that costs a connection.
fn curve_bends(res: &mut PipelineResult, max_radius: Coord, deadline: &Deadline) {
    use ferroute_router::curves::{Bend, bends, curved};
    let refilled = refilled_zones(res);
    let mut found = bends(&res.board_after, max_radius);
    // Curves shorten a trace a little: where a length rule needs every bit, bends stay.
    let mut matched = vec![false; res.board_after.nets.len()];
    for n in
        ferroute_board::constraints::match_groups(&res.board_after).iter().flat_map(|g| &g.nets)
    {
        matched[n.idx()] = true;
    }
    for round in 0..=CURVE_ROUNDS {
        if deadline.expired() {
            break;
        }
        let first = res.board_after.arcs.len();
        let (mut b, of) = curved(&res.board_after, &found);
        if of.is_empty() {
            return;
        }
        let arcs = BoardEdit { new_arcs: b.arcs[first..].to_vec(), ..BoardEdit::default() };
        let fills = cut_fills(&mut b, &refilled, &arcs);
        let drc = ferroute_drc::check(&b, &DrcConfig::default());
        let issues = ferroute_drc::rules::check_constraints(&b);
        let curve = |r: &ItemRef| match r {
            ItemRef::Arc(i) => of.get((*i as usize).checked_sub(first)?).copied(),
            _ => None,
        };
        let bad: BTreeSet<usize> = (drc.introduced())
            .flat_map(|v| [Some(v.a), v.b].into_iter().flatten().filter_map(|r| curve(&r)))
            .collect();
        if !bad.is_empty() {
            for k in bad {
                if round + 1 < CURVE_ROUNDS {
                    Bend::shrink(&mut found, k);
                } else {
                    Bend::keep(&mut found, k);
                }
            }
            continue;
        }
        if issues.len() > res.constraint_issues.len() {
            let net = |b: &Bend| res.board_after.tracks[b.tracks[0]].net;
            let long: Vec<usize> = (0..found.len())
                .filter(|&k| found[k].radius > 0.0 && matched[net(&found[k]).idx()])
                .collect();
            if long.is_empty() {
                break;
            }
            for k in long {
                Bend::keep(&mut found, k);
            }
            continue;
        }
        if drc.introduced().count() > res.metrics.introduced_violations
            || drc.violations.len() > res.metrics.total_violations
            || drc.connectivity.connections_missing > res.metrics.connections_missing
        {
            break;
        }
        let ours = |o: Origin| o == Origin::Routed;
        res.edit.new_tracks = b.tracks.iter().filter(|t| ours(t.origin)).cloned().collect();
        res.edit.new_arcs = b.arcs.iter().filter(|t| ours(t.origin)).cloned().collect();
        merge_fills(&mut res.edit.zone_fills, &fills);
        let length = |b: &Board| -> f64 {
            b.tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>()
                + b.arcs.iter().map(|a| a.geom().length()).sum::<f64>()
        };
        let nm = length(&b) - length(&res.board_after);
        res.metrics.wirelength_mm += nm / 1e6;
        res.route.wirelength_nm += nm;
        res.rule_notes.push(format!(
            "{} of {} bends are curves (radius up to {:.2} mm)",
            of.len(),
            found.len(),
            of.iter().map(|&k| found[k].radius).fold(0.0, f64::max) / 1e6
        ));
        (res.board_after, res.drc, res.constraint_issues) = (b, drc, issues);
        return;
    }
    res.rule_notes.push("bends stay at 45°: curves would cost a connection or a rule".to_owned());
}

/// Which zones of the finished board this run has refilled.
fn refilled_zones(res: &PipelineResult) -> Vec<bool> {
    let mut refilled = vec![false; res.board_after.zones.len()];
    for (zi, _) in &res.edit.zone_fills {
        refilled[*zi as usize] = true;
    }
    refilled
}

/// Adds the pieces of `copper` that the finished board accepts ([`try_copper`]), all at once
/// or by halves, and returns how many. Stops once `deadline` has expired.
fn add_copper(
    res: &mut PipelineResult,
    refilled: &[bool],
    copper: &[BoardEdit],
    deadline: &Deadline,
) -> usize {
    if copper.is_empty() || deadline.expired() {
        return 0;
    }
    let all = BoardEdit {
        new_tracks: copper.iter().flat_map(|c| c.new_tracks.iter().cloned()).collect(),
        new_vias: copper.iter().flat_map(|c| c.new_vias.iter().cloned()).collect(),
        ..BoardEdit::default()
    };
    if try_copper(res, refilled, &all) {
        let nm: f64 = all.new_tracks.iter().map(|t| t.start.dist(t.end)).sum();
        res.metrics.wirelength_mm += nm / 1e6;
        res.route.wirelength_nm += nm;
        res.metrics.vias += all.new_vias.len();
        res.route.vias += all.new_vias.len();
        return copper.len();
    }
    if copper.len() == 1 {
        return 0;
    }
    let (a, b) = copper.split_at(copper.len() / 2);
    add_copper(res, refilled, a, deadline) + add_copper(res, refilled, b, deadline)
}

/// Spreads the edit's fast wires ([`ferroute_router::spread`]) and says what it gained
/// and by how much (nm) the copper changed.
fn spread_fast_wires(board: &Board, edit: &mut BoardEdit) -> Option<(String, f64)> {
    let out = ferroute_router::spread::spread(board, edit);
    if out.new_tracks == edit.new_tracks {
        return None;
    }
    let coupled = |e: &BoardEdit| {
        let mut b = board.clone();
        b.apply(e);
        #[allow(clippy::cast_precision_loss)]
        let mm = ferroute_drc::electrical::crosstalk::coupled_um(&b) as f64 / 1e3;
        mm
    };
    let (was, now) = (coupled(edit), coupled(&out));
    let copper = |e: &BoardEdit| e.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>();
    let nm = copper(&out) - copper(edit);
    *edit = out;
    Some((format!("fast traces moved apart: coupled length {was:.1} → {now:.1} mm"), nm))
}

/// The `(zone, layer)` fills of `board` that the tracks and vias of `add` come too close to.
fn cut_by(board: &Board, add: &BoardEdit) -> BTreeSet<(u32, LayerId)> {
    let tracks = add.new_tracks.iter().map(|t| (t.hull(), LayerSet::single(t.layer), t.net));
    let vias = add.new_vias.iter().map(|v| (v.hull(), v.layers, v.net));
    let arcs = add.new_arcs.iter().flat_map(|a| {
        let on = LayerSet::single(a.layer);
        a.hulls().into_iter().map(move |h| (h, on, a.net))
    });
    let copper: Vec<_> = tracks.chain(vias).chain(arcs).collect();
    ferroute_drc::zones::fill_polys(board)
        .chunks(1)
        .filter(|f| {
            copper.iter().any(|(h, on, n)| ferroute_drc::zones::conflicts(board, f, h, *on, *n, 0))
        })
        .map(|f| (f[0].zone, f[0].layer))
        .collect()
}

/// Adds the tracks and vias of `add` to the result if its board stays as legal and as
/// connected as it is.
fn try_copper(res: &mut PipelineResult, refilled: &[bool], add: &BoardEdit) -> bool {
    let mut b = res.board_after.clone();
    b.tracks.extend_from_slice(&add.new_tracks);
    b.vias.extend_from_slice(&add.new_vias);
    let fills = cut_fills(&mut b, refilled, add);
    let drc = ferroute_drc::check(&b, &DrcConfig::default());
    let issues = ferroute_drc::rules::check_constraints(&b);
    if drc.introduced().count() > res.metrics.introduced_violations
        || drc.violations.len() > res.metrics.total_violations
        || drc.connectivity.connections_missing > res.metrics.connections_missing
        || issues.len() > res.constraint_issues.len()
    {
        return false;
    }
    res.edit.new_tracks.extend_from_slice(&add.new_tracks);
    res.edit.new_vias.extend_from_slice(&add.new_vias);
    merge_fills(&mut res.edit.zone_fills, &fills);
    (res.board_after, res.drc, res.constraint_issues) = (b, drc, issues);
    true
}

/// Cuts the finished fills of `b` back round its new copper `add`, and only where that needs
/// room: recutting a whole pour may cost a connection that has nothing to do with it.
fn cut_fills(b: &mut Board, refilled: &[bool], add: &BoardEdit) -> Vec<(u32, Vec<ZoneFill>)> {
    for (z, &r) in b.zones.iter_mut().zip(refilled) {
        z.yields = r;
    }
    let cut = cut_by(b, add);
    let mut fills = ferroute_drc::refill::refill_zones(b).fills;
    fills.retain(|(zi, _)| refilled[*zi as usize] && cut.iter().any(|c| c.0 == *zi));
    for (zi, zone) in &mut fills {
        for f in zone.iter_mut().filter(|f| !cut.contains(&(*zi, f.layer))) {
            let old = b.zones[*zi as usize].fills.iter().find(|o| o.layer == f.layer);
            f.polys = old.map_or_else(Vec::new, |o| o.polys.clone());
        }
    }
    b.apply(&BoardEdit { zone_fills: fills.clone(), ..BoardEdit::default() });
    for z in &mut b.zones {
        z.yields = false;
    }
    fills
}

/// Selection key of a finished pass, smaller is better: open connections of critical
/// (tier 0/1) nets, all open connections, introduced violations, a pour the refill split,
/// per-net rules not met (lengths, vias), then the quality cost ([`RouteStats::quality_cost_um`]: wire length, via and defect
/// weights). Every choice between passes uses it, so the emitted
/// result is never worse than an intermediate one by this order.
fn pass_key(r: &PipelineResult) -> (usize, usize, usize, bool, usize, u64) {
    let critical = r
        .drc
        .connectivity
        .unconnected
        .iter()
        .filter(|u| ferroute_board::policy::criticality(&r.policy_board, u.net).tier <= 1)
        .count();
    (
        critical,
        r.metrics.connections_missing,
        r.metrics.introduced_violations,
        r.refill_disconnects,
        r.metrics.constraint_issues,
        r.route.quality_cost_um(),
    )
}

/// The two pipelines the core guard compares: the topological core with its own copper in
/// every router call, and the lattice alone. The per-call best-of
/// ([`ferroute_router::topo::TopoConfig::best_of`]) is off in the first: kept lattice copper
/// would steer the topological pipeline down the lattice's own trajectory (on `mixed_8l`
/// it then ended identical to the lattice), and the guard already keeps the lattice result
/// wherever topo's is not better. In both, the window re-routes of open connections may
/// fall back on the topological core ([`ferroute_router::topo::TopoConfig::windows`]):
/// gridless channels close connections no lattice row reaches, so each window call gets
/// [`TOPO_WINDOW_BUDGET`] times the lattice's window budget.
fn guard_pipelines(cfg: &PipelineConfig) -> (PipelineConfig, PipelineConfig) {
    let mut own = cfg.clone();
    own.router.topo.best_of = false;
    let mut lattice = cfg.clone();
    lattice.router.core = ferroute_router::Core::Lattice;
    for c in [&mut own, &mut lattice] {
        c.router.topo.windows = true;
        c.router.lns.window_rounds = c.router.lns.window_rounds.saturating_mul(TOPO_WINDOW_BUDGET);
    }
    (own, lattice)
}

/// Window re-routes with the topological fallback succeed where lattice windows stall, so
/// the lattice's cap of windows per call (`LnsConfig::window_rounds`) cuts them short:
/// `bga_256_4l`'s lattice pipeline leaves 10 connections open at the cap of 40, 1 at 80,
/// and the same 1 at 160 (the calls then end by patience); 16 with lattice windows alone.
const TOPO_WINDOW_BUDGET: u32 = 2;

/// Quality counts an engineer checks by eye: slivers, right angles, via jogs, near-pad
/// bends, s-jogs and self-overlaps.
fn defect_counts(r: &PipelineResult) -> [usize; 6] {
    let s = &r.route;
    [s.slivers, s.right_angle_bends, s.via_jogs, s.near_pad_bends, s.s_jogs, s.self_overlaps]
}

/// How much more copper (percent of the lattice's wirelength) a more complete topological
/// result may use and still win the core guard ([`topo_wins`]): completion comes before
/// length, within reason (a maintainers' decision; `bga_256_4l`'s 1.1 % more completion
/// for 23.9 % more copper stays out).
const COMPLETION_COPPER_PCT: u32 = 10;

/// Does the topological pipeline's result beat the lattice pipeline's? Only if it is clean
/// and either
/// - completes more connections with no more per-net rule issues and at most
///   [`COMPLETION_COPPER_PCT`] more copper (vias and defects may grow), or
/// - is no worse on any count the flip rule checks (`docs/TOPO.md`: open connections,
///   per-net rule issues, wirelength, vias, plane gaps of fast nets and every defect count) and strictly better on
///   at least one.
///
/// Where no candidate wins this way after every refinement, the trade-off with the lowest
/// weighted cost still goes to topo ([`cost_wins`]); anything else keeps the lattice result.
fn topo_wins(topo: &PipelineResult, lat: &PipelineResult) -> bool {
    let (t, l) = (&topo.metrics, &lat.metrics);
    let cap = 1.0 + f64::from(COMPLETION_COPPER_PCT) / 100.0;
    let more_complete = t.connections_missing < l.connections_missing
        && t.constraint_issues <= l.constraint_issues
        && t.wirelength_mm <= l.wirelength_mm * cap;
    let (td, ld) = (defect_counts(topo), defect_counts(lat));
    let no_worse = t.connections_missing <= l.connections_missing
        && t.constraint_issues <= l.constraint_issues
        && t.wirelength_mm <= l.wirelength_mm
        && t.vias <= l.vias
        && topo.route.plane_gap_um <= lat.route.plane_gap_um
        && td.iter().zip(&ld).all(|(a, b)| a <= b);
    let better = t.connections_missing < l.connections_missing
        || t.constraint_issues < l.constraint_issues
        || t.wirelength_mm < l.wirelength_mm
        || t.vias < l.vias
        || topo.route.plane_gap_um < lat.route.plane_gap_um
        || td.iter().zip(&ld).any(|(a, b)| a < b);
    t.drc_clean && (more_complete || (no_worse && better))
}

/// The core guard's last resort (a maintainers' decision): where no topological candidate
/// wins under [`topo_wins`], a trade-off still goes to topo if it is clean, has no more open
/// connections and no more per-net rule issues, and its weighted quality cost
/// ([`ferroute_router::RouteStats::quality_cost_um`]: length + 4 mm per via + 2 mm per
/// sliver, right angle, via jog and near-pad bend) is strictly lower than the lattice's.
/// Such a result may be worse on a single count (one via more for several mm less copper).
fn cost_wins(topo: &PipelineResult, lat: &PipelineResult) -> bool {
    let (t, l) = (&topo.metrics, &lat.metrics);
    t.drc_clean
        && t.connections_missing <= l.connections_missing
        && t.constraint_issues <= l.constraint_issues
        && topo.route.quality_cost_um() < lat.route.quality_cost_um()
}

/// Keeps in `best` the cheapest candidate that wins by [`cost_wins`] (the earlier on a tie).
fn keep_cheaper(best: &mut Option<PipelineResult>, c: &PipelineResult, lat: &PipelineResult) {
    let cheaper =
        best.as_ref().is_none_or(|b| c.route.quality_cost_um() < b.route.quality_cost_um());
    if cheaper && cost_wins(c, lat) {
        *best = Some(c.clone());
    }
}

/// Whether the core guard's costlier steps run: the second refinement (with the
/// lattice's copper as a graft donor) and the second topological pipeline. Only on boards
/// the LNS counts as small ([`LnsConfig::small_board`] connections): the graft repeats the
/// refinement's rounds, and on a larger board each neighbourhood's whole-board legality
/// build and oracle check make it costly for little gain (on `qfn_dense_2l`, 138
/// connections, it cost half the record's runtime again and won nothing); a second
/// pipeline on a dense board costs minutes.
///
/// [`LnsConfig::small_board`]: ferroute_router::lns::LnsConfig::small_board
fn small_board(cfg: &PipelineConfig, lat: &PipelineResult) -> bool {
    lat.metrics.connections_total <= cfg.router.lns.small_board
}

/// Via price of the third topological pipeline, relative to the pipeline's own
/// ([`reprice`]). Over ci seeds 1–9 at half the price it wins 7 records neither other
/// pipeline wins.
const REPRICE_VIAS: f32 = 0.5;

/// [`reseed`] with vias at [`REPRICE_VIAS`] times the price: the third topological
/// pipeline of the core guard.
fn reprice(own: &PipelineConfig) -> PipelineConfig {
    let mut c = reseed(own);
    c.router.via_cost *= REPRICE_VIAS;
    c
}

/// Salt of the second topological pipeline's seed ([`reseed`]).
const RESEED_SALT: u64 = 0xD1CE;

/// `own` with another seed, derived from its own: the second topological pipeline of the
/// core guard.
fn reseed(own: &PipelineConfig) -> PipelineConfig {
    PipelineConfig { seed: ferroute_geom::rng::splitmix64(own.seed ^ RESEED_SALT), ..own.clone() }
}

/// A clean topological result that loses is steered toward the lattice's counts before the
/// guard gives up on it: re-routed alone, then (on the same placement of a small board)
/// again from the same candidate with the lattice's copper as a graft donor. Returns the
/// first refinement that wins; one that loses is offered to `cheapest` ([`keep_cheaper`]).
fn refine(
    cfg: &PipelineConfig,
    topo: &PipelineResult,
    lat: &PipelineResult,
    cheapest: &mut Option<PipelineResult>,
) -> Result<Option<PipelineResult>, RouteError> {
    if !topo.metrics.drc_clean {
        return Ok(None);
    }
    let stages: &[Refinement] = if small_board(cfg, lat) {
        &[Refinement::Reroute, Refinement::Graft]
    } else {
        &[Refinement::Reroute]
    };
    for &how in stages {
        if topo.staged.as_ref().is_some_and(|s| s.cfg.router.deadline.expired()) {
            break;
        }
        if let Some(r) = refine_toward(topo, lat, how)? {
            if topo_wins(&r, lat) {
                return Ok(Some(r));
            }
            keep_cheaper(cheapest, &r, lat);
        }
    }
    Ok(None)
}

/// LNS rounds and patience of the core guard's refinement, in multiples of the pipeline's
/// own: the refinement starts where the pipeline's own LNS stopped and runs once per call.
/// Over ci seeds 1–9 twice the budget wins 5 more records than once, and three or five
/// times win no more.
const REFINE_BUDGET: u32 = 2;

/// How [`refine_toward`] steers a topological candidate toward the lattice's counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Refinement {
    /// LNS re-routes ([`ferroute_router::lns::improve_toward`]).
    Reroute,
    /// Re-routes, and the lattice candidate's copper for a neighbourhood whose re-routes
    /// are all refused.
    Graft,
    /// Only the lattice candidate's copper, each graft widened by the nets it collides
    /// with ([`ferroute_router::lns::graft_toward`]).
    Closure,
    /// The best mix of independent parts of both candidates
    /// ([`ferroute_router::lns::cross_toward`]).
    Cross,
}

/// Steers the topological pipeline's candidate toward the lattice pipeline's counts (see
/// [`Refinement`]) and finishes it again the way its pass did (same pours kept as
/// obstacles). The grafting refinements need both candidates on the same placement (`None`
/// otherwise). `None` when nothing was accepted or the refill would now split a pour. Its
/// counts go through the guard like any result.
fn refine_toward(
    topo: &PipelineResult,
    lat: &PipelineResult,
    how: Refinement,
) -> Result<Option<PipelineResult>, RouteError> {
    let Some(staged) = &topo.staged else { return Ok(None) };
    let donor = match &lat.staged {
        _ if how == Refinement::Reroute => None,
        Some(l) if l.best.moves == staged.best.moves => Some(&l.best.out),
        _ => return Ok(None),
    };
    let mut s = (**staged).clone();
    let mut router = PassRouters::of(&s.cfg, &s.policy_board).full;
    router.lns.rounds = router.lns.rounds.saturating_mul(REFINE_BUDGET);
    router.lns.patience = router.lns.patience.saturating_mul(REFINE_BUDGET);
    let accepted = s.best.out.stats.lns_accepted;
    let rival = ferroute_router::lns::Figures::of_stats(&lat.route);
    let (placed, out) = (&s.best.placed, s.best.out);
    s.best.out = match (how, donor) {
        (Refinement::Closure, Some(d)) => {
            ferroute_router::lns::graft_toward(placed, &router, out, &rival, d)?
        }
        (Refinement::Cross, Some(d)) => ferroute_router::lns::cross_toward(placed, out, &rival, d),
        _ => ferroute_router::lns::improve_toward(placed, &router, out, &rival, donor)?,
    };
    if s.best.out.stats.lns_accepted == accepted {
        return Ok(None);
    }
    let r = finish(s)?;
    tracing::debug!(
        ?how,
        missing = r.metrics.connections_missing,
        mm = r.metrics.wirelength_mm,
        vias = r.route.vias,
        refill_disconnects = r.refill_disconnects,
        "core guard refinement"
    );
    Ok((!r.refill_disconnects).then_some(r))
}

/// The topological core routes the lattice pipeline's chosen placement (with `own`'s
/// router): a candidate on the lattice's placement, so the graft and crossover refinements
/// can mix the two routings where topo's own placement differs.
fn on_lattice_placement(
    own: &PipelineConfig,
    lat: &PipelineResult,
) -> Result<Option<PipelineResult>, RouteError> {
    let Some(staged) = &lat.staged else { return Ok(None) };
    let mut s = (**staged).clone();
    s.cfg = own.clone();
    let full = PassRouters::of(&s.cfg, &s.policy_board).full;
    s.best.out = ferroute_router::route(&s.best.placed, &full)?;
    if !s.best.out.failed.is_empty() {
        s.best.out = ferroute_router::window::improve_windows(&s.best.placed, &full, s.best.out)?;
    }
    s.best.windowed = true;
    let r = finish(s)?;
    Ok((!r.refill_disconnects && r.metrics.drc_clean).then_some(r))
}

fn run_passes(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    passes(board, cfg, run_plain)
}

/// The passes of a run whose window re-routes come last: a pour that copper cuts apart is
/// left to them. They close its connections one by one, where a repair pass routes the whole
/// board again.
fn run_unrepaired(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    passes(board, cfg, |board, cfg| {
        let res = run_once(board, cfg)?;
        progress::step(|| result_line(&res));
        Ok(res)
    })
}

/// The escape and the plain pass of `run`, whichever is better.
fn passes(
    board: &Board,
    cfg: &PipelineConfig,
    run: impl Fn(&Board, &PipelineConfig) -> Result<PipelineResult, RouteError> + Sync,
) -> Result<PipelineResult, RouteError> {
    if cfg.router.escape {
        let plain_cfg = PipelineConfig {
            router: ferroute_router::RouterConfig { escape: false, ..cfg.router.clone() },
            ..cfg.clone()
        };
        // Compared as they would be emitted: after the pour fallbacks. Neither pass needs
        // the other, so on a board with an array they run side by side.
        let has_array = !ferroute_router::escape::detect_arrays(board).is_empty();
        let (with, plain) =
            rayon::join(|| run(board, cfg), || has_array.then(|| run(board, &plain_cfg)));
        let with = with?;
        // Without a planned escape this pass is the plain pass. A complete escape pass
        // still competes: the plain pass may complete the board more cheaply (fewer vias
        // and defects, by the quality cost). Ties go to the plain pass.
        return match plain {
            Some(plain) if with.route.escape_balls > 0 => {
                let plain = plain?;
                Ok(if pass_key(&with) < pass_key(&plain) { with } else { plain })
            }
            _ => Ok(with),
        };
    }
    run(board, cfg)
}

fn result_line(r: &PipelineResult) -> String {
    let (m, split) = (&r.metrics, r.refill_disconnects);
    let pours = if split { ", but copper cuts a pour apart" } else { "" };
    format!("result: {} of {} connections open{pours}", m.connections_missing, m.connections_total)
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
///
/// Pairs are routed first and no cost moves them, so where the split pass coupled pairs with
/// lead-ins, a pass without lead-ins comes before these, and they build on it.
fn run_repaired(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    let mut best = run_once(board, cfg)?;
    tracing::info!(
        disconnects = best.refill_disconnects,
        completion = best.metrics.completion,
        "pour pass 0"
    );
    let result = |r: &PipelineResult| {
        let again = if r.refill_disconnects && !r.windows_wait() { ": trying again" } else { "" };
        result_line(r) + again
    };
    progress::step(|| result(&best));
    if !best.refill_disconnects || best.windows_wait() {
        return Ok(best);
    }
    // A pass that cannot end in time would only take it from closing what is open.
    let one_pass = best.pass_time();
    let no_time = || cfg.router.deadline.short_of(one_pass);
    let mut base = later_pass(cfg);
    if let Some(plain) = without_lead_ins(&base, &best.route).filter(|_| !no_time()) {
        let next = run_once(board, &plain)?;
        tracing::info!(
            disconnects = next.refill_disconnects,
            completion = next.metrics.completion,
            "pour repair without pair lead-ins"
        );
        if pass_key(&next) < pass_key(&best) {
            best = next;
        }
        if !best.refill_disconnects {
            return Ok(best);
        }
        base = plain;
    }
    let cfg = &base;
    let target = best.metrics.completion - 0.01;
    let mut splits = best.pour_splits.clone();
    let mut avoid: Vec<ferroute_router::pour::PourAvoid> = Vec::new();
    for attempt in 0..POUR_REPAIR_ATTEMPTS {
        if no_time() {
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
        progress::step(|| result(&next));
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

/// `cfg` for a pass that routes the board again ([`ferroute_router::Swaps::later`]).
fn later_pass(cfg: &PipelineConfig) -> PipelineConfig {
    let swaps = cfg.router.swaps.later();
    PipelineConfig { router: RouterConfig { swaps, ..cfg.router.clone() }, ..cfg.clone() }
}

/// `cfg` without pair lead-ins, if a pair of `route` was coupled with them.
fn without_lead_ins(cfg: &PipelineConfig, route: &RouteStats) -> Option<PipelineConfig> {
    route.pair_details.iter().any(|d| d.report.lead_ins).then(|| PipelineConfig {
        router: RouterConfig { pair_lead_ins: false, ..cfg.router.clone() },
        ..cfg.clone()
    })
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
    if !first.refill_disconnects || first.windows_wait() {
        return Ok(first);
    }
    let one_pass = first.pass_time();
    if cfg.router.deadline.short_of(one_pass) {
        return Ok(with_open_pours_note(board, first, None));
    }
    let mut poured: Vec<NetId> =
        board.zones.iter().filter(|z| z.is_refillable()).map(|z| z.net).collect();
    poured.sort_unstable();
    poured.dedup();
    let nets = first.disconnected_nets.clone();
    let cfg = &later_pass(cfg);
    // Lead-ins are not worth a pour: the passes below go without them.
    let plain = without_lead_ins(cfg, &first.route);
    let cfg = plain.as_ref().unwrap_or(cfg);
    let best = first;
    if !nets.is_empty() && nets.len() < poured.len() {
        let mut res = run_once_with(board, cfg, &nets)?;
        if !res.refill_disconnects {
            let names: Vec<&str> = nets.iter().map(|n| board.nets[n.idx()].name.as_str()).collect();
            res.note_last(format!(
                "copper pours of {} kept as obstacles: refill would disconnect them (INV-CONN-1)",
                names.join(", ")
            ));
            if pass_key(&res) <= pass_key(&best) {
                return Ok(res);
            }
        }
    }
    if cfg.router.deadline.short_of(one_pass) {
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
    res.note_last(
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
    let this = |v: &ferroute_drc::Violation| {
        v.kind == ferroute_drc::ViolationKind::StarvedThermal
            && v.a == ferroute_drc::ItemRef::Pad(pad)
            && v.layer == Some(layer)
    };
    // The relief itself need not be an introduced violation: copper of an earlier run may
    // have starved it.
    let others = |r: &DrcReport| r.introduced().filter(|v| !this(v)).count();
    let before = others(drc);
    ferroute_drc::thermal::manual_spoke_tracks(board, zi as usize, layer, pad, width)
        .into_iter()
        .find_map(|t| {
            let mut trial = board.clone();
            trial.tracks.push(t.clone());
            let rep = ferroute_drc::check(&trial, &DrcConfig::default());
            (!rep.violations.iter().any(this) && others(&rep) <= before).then_some((t, rep))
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
        z.yields = z.is_refillable() && !obstacle_nets.contains(&z.net);
    }
    for area in ferroute_drc::thermal::spoke_corridors(&b, at.zi as usize, at.layer, at.pad) {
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

/// Cuts `at.pad` free from the written fill of its zone (its relief is starved).
fn isolate(board: &mut Board, edit: &mut BoardEdit, at: Relief) {
    let polys = ferroute_drc::refill::isolate_pad(board, at.zi as usize, at.layer, at.pad);
    let mut fills = board.zones[at.zi as usize].fills.clone();
    for f in fills.iter_mut().filter(|f| f.layer == at.layer) {
        f.polys.clone_from(&polys);
    }
    merge_fills(&mut edit.zone_fills, &[(at.zi, fills.clone())]);
    board.apply(&BoardEdit { zone_fills: vec![(at.zi, fills)], ..BoardEdit::default() });
}

/// Routes the open pads of an isolated pad's net to its pour (a via to another layer, or
/// fill beside the pad), refills, and isolates the pads of `isolated` again where their
/// reliefs are still starved. Kept only if more connections complete and no violation is new.
fn drop_to_pour(
    board: &Board,
    edit: &BoardEdit,
    router: &RouterConfig,
    obstacle_nets: &[NetId],
    isolated: &[Relief],
    refill_of: &dyn Fn(&Board) -> ferroute_drc::refill::Refill,
    before: &DrcReport,
) -> Result<Option<Rerouted>, RouteError> {
    let Some(net) = isolated.last().map(|r| board.zones[r.zi as usize].net) else {
        return Ok(None);
    };
    let mut w = board.clone();
    w.tracks.iter_mut().for_each(|t| t.origin = ferroute_board::Origin::Existing);
    w.arcs.iter_mut().for_each(|t| t.origin = ferroute_board::Origin::Existing);
    w.vias.iter_mut().for_each(|v| v.origin = ferroute_board::Origin::Existing);
    for z in &mut w.zones {
        z.yields = z.is_refillable() && !obstacle_nets.contains(&z.net);
    }
    let rc = RouterConfig {
        seed: router.seed.wrapping_add(0xd209),
        nets: Some(vec![net]),
        first: vec![net],
        stitch_nets: vec![net],
        ..router.clone()
    };
    let out = ferroute_router::route(&w, &rc)?;
    let copper = BoardEdit {
        new_tracks: out.edit.new_tracks,
        new_arcs: out.edit.new_arcs,
        new_vias: out.edit.new_vias,
        ..BoardEdit::default()
    };
    if copper.new_tracks.is_empty() && copper.new_vias.is_empty() {
        return Ok(None);
    }
    let (mut b, mut e) = (board.clone(), edit.clone());
    b.apply(&copper);
    let via_delta = i64::try_from(copper.new_vias.len()).unwrap_or(0);
    let wl_delta_nm = copper.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>();
    e.new_tracks.extend(copper.new_tracks);
    e.new_arcs.extend(copper.new_arcs);
    e.new_vias.extend(copper.new_vias);
    let again = refill_of(&b);
    merge_fills(&mut e.zone_fills, &again.fills);
    b.apply(&BoardEdit { zone_fills: again.fills, ..BoardEdit::default() });
    let mut rep = ferroute_drc::check(&b, &DrcConfig::default());
    for &at in isolated {
        if relief_starved(&rep, at.pad, at.layer) {
            isolate(&mut b, &mut e, at);
            rep = ferroute_drc::check(&b, &DrcConfig::default());
        }
    }
    let ok = rep.connectivity.connections_missing < before.connectivity.connections_missing
        && rep.introduced().count() <= before.introduced().count();
    Ok(ok.then_some(Rerouted { board: b, edit: e, drc: rep, via_delta, wl_delta_nm }))
}

/// What [`drop_illegal`] took out.
#[derive(Debug, Default)]
struct Removed {
    nets: Vec<NetId>,
    vias: usize,
    length_nm: f64,
}

/// The last gate: nets whose new copper breaks a rule lose what this run added for them. That
/// is a bug in the pass that added it, but the rest of the board is still worth writing.
fn drop_illegal(board: &mut Board, edit: &mut BoardEdit, drc: &mut DrcReport) -> Removed {
    use ferroute_board::Origin::Routed;
    use ferroute_drc::ItemRef;
    let mut out = Removed::default();
    loop {
        let routed = |item: ItemRef| {
            let (net, origin) = match item {
                ItemRef::Track(t) => {
                    (board.tracks[t as usize].net, board.tracks[t as usize].origin)
                }
                ItemRef::Arc(t) => (board.arcs[t as usize].net, board.arcs[t as usize].origin),
                ItemRef::Via(v) => (board.vias[v as usize].net, board.vias[v as usize].origin),
                _ => return None,
            };
            (origin == Routed).then_some(net)
        };
        let bad: BTreeSet<NetId> =
            drc.introduced().filter_map(|v| routed(v.a).or_else(|| v.b.and_then(routed))).collect();
        if bad.is_empty() {
            return out;
        }
        let has = |n: NetId| bad.contains(&n);
        out.vias += edit.new_vias.iter().filter(|v| has(v.net)).count();
        out.length_nm += edit
            .new_tracks
            .iter()
            .filter(|t| has(t.net))
            .map(|t| t.start.dist(t.end))
            .chain(
                edit.new_arcs.iter().filter(|a| has(a.net)).map(ferroute_board::ArcTrack::length),
            )
            .sum::<f64>();
        edit.new_tracks.retain(|t| !has(t.net));
        edit.new_arcs.retain(|t| !has(t.net));
        edit.new_vias.retain(|v| !has(v.net));
        board.tracks.retain(|t| t.origin != Routed || !has(t.net));
        board.arcs.retain(|t| t.origin != Routed || !has(t.net));
        board.vias.retain(|v| v.origin != Routed || !has(v.net));
        out.nets.extend(bad);
        *drc = ferroute_drc::check(board, &DrcConfig::default());
    }
}

fn missing_per_net(c: &ferroute_drc::Connectivity) -> std::collections::BTreeMap<NetId, usize> {
    let mut m = std::collections::BTreeMap::new();
    for u in &c.unconnected {
        *m.entry(u.net).or_insert(0) += 1;
    }
    m
}

/// Re-stitch rounds after a refill that disconnects pour pads. Only a cap: the rounds end
/// once they gain nothing ([`rounds`]).
const RESTITCH_ROUNDS: u32 = 8;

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

/// Of `grown`, the nets whose pour the refill can have split. A net without a pour also
/// loses pads when a re-stitch rips it and finds no way back; it is reported as open like
/// any other failed net, and steering copper off the pours cannot help it.
fn split_pours(mut grown: Vec<NetId>, poured: &std::collections::BTreeSet<NetId>) -> Vec<NetId> {
    grown.retain(|n| poured.contains(n));
    grown
}

/// A new track, arc or via of an edit, by its index there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Piece {
    Track(usize),
    Arc(usize),
    Via(usize),
}

impl Piece {
    /// The new copper of `edit` that is missing from `trimmed`, which holds the rest of it in
    /// the same order.
    fn removed(edit: &BoardEdit, trimmed: &BoardEdit) -> Vec<Self> {
        fn gone<T: PartialEq>(all: &[T], left: &[T]) -> Vec<usize> {
            let mut left = left.iter().peekable();
            (0..all.len()).filter(|&k| left.next_if(|&l| *l == all[k]).is_none()).collect()
        }
        let tracks = gone(&edit.new_tracks, &trimmed.new_tracks).into_iter().map(Self::Track);
        let arcs = gone(&edit.new_arcs, &trimmed.new_arcs).into_iter().map(Self::Arc);
        let vias = gone(&edit.new_vias, &trimmed.new_vias).into_iter().map(Self::Via);
        tracks.chain(arcs).chain(vias).collect()
    }

    fn net(self, edit: &BoardEdit) -> NetId {
        match self {
            Self::Track(k) => edit.new_tracks[k].net,
            Self::Arc(k) => edit.new_arcs[k].net,
            Self::Via(k) => edit.new_vias[k].net,
        }
    }

    /// `gone` and those of `suspects` that can go too, by `fine`, which judges everything
    /// that would be gone. All of them together are known not to be, so halves are tried,
    /// down to single pieces, with at most [`MAX_TRIM_CHECKS`] calls.
    fn harmless(
        mut gone: Vec<Self>,
        suspects: &[Self],
        fine: &mut dyn FnMut(&[Self]) -> bool,
    ) -> Vec<Self> {
        let halves = |g: &[Self]| {
            let (l, r) = g.split_at(g.len() / 2);
            [r.to_vec(), l.to_vec()]
        };
        let mut groups = halves(suspects).to_vec();
        let mut checks = 0;
        while let Some(group) = groups.pop() {
            if group.is_empty() || checks == MAX_TRIM_CHECKS {
                continue;
            }
            checks += 1;
            let cand: Vec<Self> = gone.iter().chain(&group).copied().collect();
            if fine(&cand) {
                gone = cand;
            } else if group.len() > 1 {
                groups.extend(halves(&group));
            }
        }
        gone
    }

    /// `edit` without `pieces`.
    fn without(edit: &BoardEdit, pieces: &[Self]) -> BoardEdit {
        fn rest<T: Clone>(all: &[T], piece: fn(usize) -> Piece, pieces: &[Piece]) -> Vec<T> {
            let kept = all.iter().enumerate().filter(|(k, _)| !pieces.contains(&piece(*k)));
            kept.map(|(_, x)| x.clone()).collect()
        }
        BoardEdit {
            new_tracks: rest(&edit.new_tracks, Self::Track, pieces),
            new_arcs: rest(&edit.new_arcs, Self::Arc, pieces),
            new_vias: rest(&edit.new_vias, Self::Via, pieces),
            ..edit.clone()
        }
    }
}

/// Boards checked at most to find which dead ends of a net a fresh fill needs.
const MAX_TRIM_CHECKS: usize = 16;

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

impl PipelineResult {
    /// The window re-routes of its open connections are still to come ([`windows_wait`]).
    fn windows_wait(&self) -> bool {
        self.staged.as_ref().is_some_and(|s| s.windows_wait)
    }

    /// How long the pass that made this result took.
    fn pass_time(&self) -> std::time::Duration {
        std::time::Duration::from_secs_f64(self.metrics.runtime_ms.max(0.0) / 1e3)
    }

    /// Appends a note that stays the last one when the result is finished again.
    fn note_last(&mut self, note: String) {
        if let Some(s) = &mut self.staged {
            s.trailing_notes.push(note.clone());
        }
        self.rule_notes.push(note);
    }
}

/// A pass's chosen candidate before its finishing stage (length tuning, refill and
/// re-stitch, oracle and metrics), with everything that stage needs.
#[derive(Clone, Debug)]
struct Staged {
    t0: Instant,
    cfg: PipelineConfig,
    obstacle_nets: Vec<NetId>,
    policy_board: Board,
    rule_notes: Vec<String>,
    best: Candidate,
    rounds: u32,
    /// The window re-routes of `best` wait until the pours are cut ([`windows_wait`]).
    windows_wait: bool,
    /// Notes the caller added after finishing (kept last when finished again).
    trailing_notes: Vec<String>,
    /// Class sizes of the nets that may go below them ([`PipelineConfig::board_minimums`]).
    full_sizes: least::FullSizes,
}

/// Connections above which a board is large: the core guard runs only the lattice pipeline
/// ([`guards`]) and a topological pipeline ranks nudged placements by lattice routes
/// ([`stage`]). Every ci record and `qfn_dense_2l` (138) stay below, the dense BGA and
/// mixed boards (371–588) above.
const LARGE_BOARD_CONNECTIONS: usize = 200;

/// Above this many pad-to-pad connections the fewest nets give way
/// ([`RouterConfig::fewest_give_way`]) and window stages are short at first ([`open`]). On
/// hand-routed demo boards that ends with fewer open connections at 391, 534 and 1458
/// connections, about as many at 492 and 636, and more at 226 and 294.
const BIG_BOARD_CONNECTIONS: usize = 300;

/// Open connections of a large board whose windows are searched side by side.
const LARGE_BOARD_WINDOWS: u32 = 8;

/// Does `run` compare a topological pipeline with the lattice's? Only for the topological
/// core with its best-of, on a board of at most [`LARGE_BOARD_CONNECTIONS`]. On the larger
/// dense boards topo's own pipeline never won the guard (the maintainers' decision): they
/// run the lattice pipeline alone, with its topological windows.
fn guards(cfg: &PipelineConfig, board: &Board) -> bool {
    cfg.router.core == ferroute_router::Core::Topo
        && cfg.router.topo.best_of
        && ferroute_router::one_width_each(board)
        && connections(board) <= LARGE_BOARD_CONNECTIONS
}

/// Do the window re-routes wait until the pours are cut and stitched? On a large, partly
/// routed board with pours: most of what is open before that is ground and power walled in by
/// copper that may not move. The stitching closes it, and every window there is minutes for
/// nothing. From scratch the windows leave tidier copper than the stitching (`bga_484_6l`).
fn pours_close_connections(cfg: &PipelineConfig, board: &Board) -> bool {
    let routed = || {
        let c = ferroute_drc::connectivity::analyse(board, &ferroute_drc::copper_items(board));
        (c.connections_total - c.connections_missing) * PARTLY_ROUTED >= c.connections_total
    };
    cfg.refill_zones
        && connections(board) > LARGE_BOARD_CONNECTIONS
        && !board.tracks.is_empty()
        && has_refillable_pour(board)
        && routed()
}

/// The same question for a large board from scratch, once it is routed: where much is still
/// open, the windows would spend the time on it before the cut pours open more. Few open
/// connections get their windows first, which leaves tidier copper, unless the time is limited:
/// it could be over before the pours are cut.
fn windows_wait(cfg: &PipelineConfig, best: &Candidate) -> bool {
    let board = &best.placed;
    let large = || connections(board) > LARGE_BOARD_CONNECTIONS;
    let share = if cfg.router.deadline.is_timed() { usize::MAX } else { MUCH_OPEN };
    let much_open = || more_open_than(share, best);
    cfg.refill_zones && !cfg.only_open && has_refillable_pour(board) && large() && much_open()
}

/// More than one in `share` connections of `best` is open.
fn more_open_than(share: usize, best: &Candidate) -> bool {
    let mut b = best.placed.clone();
    b.apply(&best.out.edit);
    let c = ferroute_drc::connectivity::analyse(&b, &ferroute_drc::copper_items(&b));
    c.connections_missing.saturating_mul(share) > c.connections_total
}

/// While connections are open, length tuning gets one in this many parts of the time left.
const TUNING_SHARE: u32 = 16;

/// Too much of a large board is open to spend minutes on anything else: more than one in ten
/// connections, or with a time limit a single one.
fn far_from_done(deadline: &Deadline, best: &Candidate) -> bool {
    let share = if deadline.is_timed() { usize::MAX } else { 10 };
    connections(&best.placed) > LARGE_BOARD_CONNECTIONS && more_open_than(share, best)
}

/// Much of a board is open when more than one in this many connections is.
const MUCH_OPEN: usize = 40;

fn has_refillable_pour(board: &Board) -> bool {
    board.zones.iter().any(|z| z.is_refillable() && z.net != NetId::NONE)
}

/// Will the routing of `board` cut its pours to pieces? Most of its connections are still to be
/// routed, not counting on the pours that traces run through. On a board that is nearly done
/// those pours are what they look like, and the pads they join need no vias.
fn will_cut_pours(board: &Board) -> bool {
    board.zones.iter().any(|z| z.yields && z.net != NetId::NONE && !z.fills.is_empty()) && {
        let b = ferroute_router::uncut::firm(board);
        let c = ferroute_drc::connectivity::analyse(&b, &ferroute_drc::copper_items(&b));
        c.connections_missing * 2 > c.connections_total
    }
}

/// A board is partly routed once one in this many connections is complete.
const PARTLY_ROUTED: usize = 5;

/// On a large board the topological core ranks the nudged placements by lattice routes (an
/// order of magnitude cheaper there) and routes only the winner topologically.
fn ranks_by_lattice(cfg: &PipelineConfig, board: &Board) -> bool {
    cfg.router.core == ferroute_router::Core::Topo && connections(board) > LARGE_BOARD_CONNECTIONS
}

/// Connections a board needs: one fewer than the pads of each net.
fn connections(board: &Board) -> usize {
    board.pads_by_net().iter().skip(NetId::NONE.idx() + 1).map(|p| p.len().saturating_sub(1)).sum()
}

/// Most nodes of a lattice twice as fine as usual: with more, its tables take too much of the
/// time.
const FINE_NODES: usize = 1 << 20;

/// How many times finer than usual the lattice is ([`RouterConfig::finer`]). With a time limit
/// a large board is routed once and then only mended, so that one routing should find the
/// gaps between the lines of the usual lattice.
fn finer(board: &Board, cfg: &PipelineConfig) -> Result<u32, RouteError> {
    let router = &cfg.router;
    let asked = router.finer.is_some() || router.pitch.is_some() || cfg.only_open;
    if asked || !router.deadline.is_timed() || connections(board) <= LARGE_BOARD_CONNECTIONS {
        return Ok(router.finer());
    }
    let nodes = ferroute_router::lattice_nodes(board, router)?;
    Ok(if nodes * 4 <= FINE_NODES { 2 } else { 1 })
}

/// `router` for a re-stitch. Other ways to route what a round leaves open can take all the time
/// there is; on any but a small board swaps close more in less of it, and the windows that
/// follow get the other half.
fn stitch_router(router: &RouterConfig, board: &Board) -> RouterConfig {
    if !router.deadline.is_timed() || connections(board) <= router.lns.small_board {
        return router.clone();
    }
    RouterConfig {
        order_rounds: 0,
        swaps: ferroute_router::Swaps::Always,
        deadline: router.deadline.half(),
        ..router.clone()
    }
}

/// The router configurations of a pass.
struct PassRouters {
    /// With the pass's seed.
    full: RouterConfig,
    /// Window re-routes of open connections run once, on the winning candidate, instead of
    /// inside every nudge round and competitor pass (they are the costliest LNS stage).
    windows: bool,
    /// `full` without the window re-routes when `windows` (nudge rounds, re-stitch).
    router: RouterConfig,
}

impl PassRouters {
    /// The routers of a pass of `cfg` on `policy_board` (its movability policy and rules
    /// applied).
    fn of(cfg: &PipelineConfig, policy_board: &Board) -> Self {
        let mut full = RouterConfig { seed: cfg.seed, ..cfg.router.clone() };
        // Keep the spokes of thermal reliefs free (soft): copper of other nets in a spoke
        // corridor starves the relief once the pour is refilled (KiCad `starved_thermal`).
        full.pour_avoid.extend(
            ferroute_drc::thermal::relief_corridors(policy_board).into_iter().filter_map(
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
        let windows = full.lns.rounds > 0 && full.lns.window_rounds > 0;
        let router = if windows {
            RouterConfig {
                lns: ferroute_router::lns::LnsConfig { window_rounds: 0, ..full.lns },
                ..full.clone()
            }
        } else {
            full.clone()
        };
        Self { full, windows, router }
    }
}

/// One full pass. Pours of `obstacle_nets` are never refilled (kept as obstacles).
fn run_once_with(
    board: &Board,
    cfg: &PipelineConfig,
    obstacle_nets: &[NetId],
) -> Result<PipelineResult, RouteError> {
    finish(stage(board, cfg, obstacle_nets)?)
}

/// The routing stage of a pass: movability policy, rules, nudge rounds, the un-nudged
/// competitor and the window re-routes of the winner.
fn stage(
    board: &Board,
    cfg: &PipelineConfig,
    obstacle_nets: &[NetId],
) -> Result<Staged, RouteError> {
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
        z.yields = cfg.refill_zones && z.is_refillable() && !obstacle_nets.contains(&z.net);
    }
    // Per-net electrical rules → derived widths, before anything routes (INV-RULE-1).
    // Auto-discovered diff pairs (respects `[routing] auto_pairs`; idempotent when a rules
    // file already resolved them).
    ferroute_board::autopair::resolve_auto_pairs(&mut policy_board);
    let mut rule_notes = ferroute_board::constraints::resolve(&mut policy_board);
    rule_notes.extend(ferroute_board::policy::rule_notes(&policy_board));
    let mut cfg = cfg.clone();
    let PassRouters { full: mut router_full, windows, mut router } =
        PassRouters::of(&cfg, &policy_board);
    let uncut = will_cut_pours(&policy_board);
    (router_full.uncut_pours, router.uncut_pours) = (uncut, uncut);
    let proxy = ranks_by_lattice(&cfg, &policy_board);
    let lattice_of = |r: &RouterConfig| {
        if proxy {
            RouterConfig { core: ferroute_router::Core::Lattice, ..r.clone() }
        } else {
            r.clone()
        }
    };
    let mut rank_router = lattice_of(&router);
    let (nudge_cfg, seed) = (cfg.nudge.clone(), cfg.seed);
    let nudge_with = |from: &Board,
                      weights: Vec<(NetId, f64)>,
                      round: u32,
                      keep_lines: bool|
     -> (Board, Option<PlaceResult>) {
        let Some((_, pcfg)) = &nudge_cfg else { return (from.clone(), None) };
        let pc = PlaceConfig {
            seed: ferroute_geom::rng::splitmix64(seed ^ u64::from(round)),
            net_weights: weights,
            keep_lines: keep_lines || pcfg.keep_lines,
            ..pcfg.clone()
        };
        let r = ferroute_place::optimize(from, &pc);
        let mut placed = from.clone();
        for m in &r.moves {
            placed.footprints[m.footprint.idx()].placement = m.to;
        }
        (placed, Some(r))
    };
    let nudge = |from: &Board, weights, round| nudge_with(from, weights, round, false);
    let (placed, place) = nudge(&policy_board, Vec::new(), 0);
    let routing = Instant::now();
    let mut out = ferroute_router::route(&placed, &rank_router)?;
    // A coupled pair is fixed copper: where it blocks other nets, the pass goes on without
    // lead-ins (a window re-route per blocked net costs far more than this one call), if
    // there is time for as much again.
    if !out.failed.is_empty()
        && !router.deadline.short_of(routing.elapsed())
        && let Some(plain) = without_lead_ins(&cfg, &out.stats)
    {
        let without = RouterConfig { pair_lead_ins: false, ..rank_router.clone() };
        let alt = ferroute_router::route(&placed, &without)?;
        let kept = alt.failed.len() >= out.failed.len();
        tracing::debug!(with = out.failed.len(), without = alt.failed.len(), kept, "lead-ins");
        if !kept {
            (out, rank_router, cfg) = (alt, without, plain);
            router.pair_lead_ins = false;
            router_full.pair_lead_ins = false;
        }
    }
    let cfg = &cfg;
    let rank_full = lattice_of(&router_full);
    let ranked = windows.then_some(&rank_full);
    let mut best = Candidate {
        moves: moves_between(&policy_board, &placed),
        placed,
        out,
        place,
        windowed: false,
    };
    log_candidate("nudge round 0", &best, true);
    for rule in why::wide_rules(&best.placed, &best.out.failed) {
        progress::step(|| rule);
    }
    let mut rounds = 1;
    if cfg.nudge.is_some() {
        for round in 1..=cfg.lns_rounds {
            if best.out.failed.is_empty() || cfg.router.deadline.expired() {
                break;
            }
            rounds += 1;
            let weights = best.out.failed.iter().map(|&n| (n, cfg.failed_net_weight)).collect();
            let (placed, place) = nudge(&best.placed, weights, round);
            let out = ferroute_router::route(
                &placed,
                &RouterConfig {
                    seed: cfg.seed.wrapping_add(u64::from(round)),
                    ..rank_router.clone()
                },
            )?;
            let mut cand = Candidate {
                moves: moves_between(&policy_board, &placed),
                placed,
                out,
                place,
                windowed: false,
            };
            let better = ranks_better(&mut best, &mut cand, ranked)?;
            log_candidate("nudge round", &cand, better);
            if better {
                best = cand;
            }
        }
    }
    // A grid move that leaves a pad just off the line of the pad it links to costs the
    // router a step or a dog-leg (`qfn_dense_2l`): a placement nudged with those lines
    // kept competes too.
    let on = || !cfg.router.deadline.expired();
    if cfg.nudge.is_some() && on() && ferroute_place::broken_lines(&best.placed) > 0 {
        let (placed, place) = nudge_with(&policy_board, Vec::new(), 0, true);
        let out = ferroute_router::route(&placed, &rank_router)?;
        let mut lined = Candidate {
            moves: moves_between(&policy_board, &placed),
            placed,
            out,
            place,
            windowed: false,
        };
        let better = ranks_better(&mut best, &mut lined, ranked)?;
        log_candidate("lines kept", &lined, better);
        if better {
            best = lined;
        }
    }
    if cfg.nudge.is_some() && on() && !best.moves.is_empty() {
        // Nudging may only help: after the LNS rounds, the un-nudged placement competes too.
        let out = ferroute_router::route(&policy_board, &rank_router)?;
        let mut fixed = Candidate {
            moves: Vec::new(),
            placed: policy_board.clone(),
            out,
            place: None,
            windowed: false,
        };
        let better = ranks_better(&mut best, &mut fixed, ranked)?;
        log_candidate("un-nudged", &fixed, better);
        if better {
            best = fixed;
        }
    }
    if proxy {
        best.out = ferroute_router::route(&best.placed, &router)?;
        best.windowed = false;
    }
    // On the lattice the result was routed on, which may be the pin raster.
    if router_full.pitch.is_none() && best.out.stats.pitch > 0 {
        router_full.pitch = Some(best.out.stats.pitch);
    }
    let wait = windows
        && obstacle_nets.is_empty()
        && !best.out.failed.is_empty()
        && windows_wait(cfg, &best);
    if windows && !wait && !best.windowed && !best.out.failed.is_empty() {
        best.out = ferroute_router::window::improve_windows(&best.placed, &router_full, best.out)?;
    }
    if !best.out.failed.is_empty() {
        best.out = ferroute_router::lns::add_branches(&best.placed, &router_full, best.out)?;
    }
    Ok(Staged {
        t0,
        cfg: cfg.clone(),
        obstacle_nets: obstacle_nets.to_vec(),
        policy_board,
        rule_notes,
        best,
        rounds,
        windows_wait: wait,
        trailing_notes: Vec::new(),
        full_sizes: least::FullSizes::new(),
    })
}

/// The finishing stage of a pass: length tuning, refill and re-stitch, the oracle and the
/// metrics.
fn finish(staged: Staged) -> Result<PipelineResult, RouteError> {
    progress::step(|| "finishing: length tuning, pours, full check".to_owned());
    let kept = staged.clone();
    let Staged {
        t0,
        cfg,
        obstacle_nets,
        policy_board,
        mut rule_notes,
        mut best,
        rounds,
        trailing_notes,
        full_sizes,
        ..
    } = staged;
    let (cfg, obstacle_nets) = (&cfg, obstacle_nets.as_slice());
    // The re-stitch passes route with the window re-routes off, like the nudge rounds.
    let router = PassRouters::of(cfg, &policy_board).router;
    // Length rules (length_min, match groups): meanders, each verified by the oracle. The longest
    // traces of a group with no room for them are routed shorter. Both can take minutes on a
    // large board, so little or none of that while much of it is open: its copper changes again.
    let open = far_from_done(&router.deadline, &best);
    let tuning = if open { router.deadline.share(TUNING_SHARE) } else { router.deadline.clone() };
    let tuned = |out: &RouteOutcome| {
        let mut edit = BoardEdit {
            // The router's arcs (pair skew meander corners) are part of its copper.
            new_arcs: out.edit.new_arcs.clone(),
            moves: best.moves.clone(),
            new_tracks: out.edit.new_tracks.clone(),
            new_vias: out.edit.new_vias.clone(),
            zone_fills: Vec::new(),
            new_zones: Vec::new(),
        };
        let notes = ferroute_router::tune::tune_lengths_until(&policy_board, &mut edit, &tuning);
        let short = ferroute_router::tune::shortfall(&policy_board, &edit);
        (edit, notes, short)
    };
    let (mut edit, mut notes, short) = tuned(&best.out);
    if short.0 > 0 && !router.deadline.expired() && !open {
        let pitch = router.pitch.or(Some(best.out.stats.pitch).filter(|&p| p > 0));
        let again = RouterConfig { pitch, ..router.clone() };
        if let Some(out) = ferroute_router::matched::shorten(&best.placed, &again, &best.out)? {
            let second = tuned(&out);
            if second.2 < short {
                (edit, notes, best.out) = (second.0, second.1, out);
            }
        }
    }
    rule_notes.extend(notes);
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
    let mut spread_nm = 0.0;
    if cfg.spread
        && !router.deadline.expired()
        && let Some((note, nm)) = spread_fast_wires(&policy_board, &mut edit)
    {
        rule_notes.push(note);
        spread_nm = nm;
    }
    least::widen(&policy_board, &mut edit, &full_sizes);
    let mut board_after = policy_board.clone();
    board_after.apply(&edit);
    let mut refill_disconnects = false;
    let mut pour_splits: Vec<ferroute_drc::refill::PourSplit> = Vec::new();
    let mut disconnected_nets: Vec<NetId> = Vec::new();
    let (mut via_delta, mut wl_delta_nm) =
        (-i64::try_from(pair_vias).unwrap_or(0), spread_nm - pair_nm);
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
        // are then refilled around the new copper. The state with the fewest unconnected pads
        // is kept.
        let pair_nets: Vec<NetId> =
            ferroute_board::autopair::all_pairs(&policy_board).flat_map(|p| [p.p, p.n]).collect();
        // Critical (tier 0/1) nets are never ripped for a stitch, and a round may not cost
        // them a connection.
        let critical = |n: NetId| ferroute_board::policy::criticality(&policy_board, n).tier <= 1;
        let critical_missing = |m: &std::collections::BTreeMap<NetId, usize>| -> usize {
            m.iter().filter(|(n, _)| critical(**n)).map(|(_, c)| c).sum()
        };
        // Pour nets with open pads go to the stitch jobs too (an island of an outer pour cut
        // off from the start gets a via into the net's plane), but only the nets the refill
        // disconnected may rip other copper or decide the obstacle-mode fallback.
        let poured: std::collections::BTreeSet<NetId> =
            policy_board.zones.iter().filter(|z| z.is_refillable()).map(|z| z.net).collect();
        let mut course = rounds::Rounds::default();
        // The state before a round that gained nothing but was gone on from.
        let mut best = None;
        for round in 0..RESTITCH_ROUNDS {
            let mut stitch: Vec<NetId> = after
                .iter()
                .filter(|&(n, &c)| c > 0 && poured.contains(n) && !critical(*n))
                .map(|(&n, _)| n)
                .chain(disconnected_nets.iter().copied())
                .collect();
            stitch.sort_unstable();
            stitch.dedup();
            if stitch.is_empty() || router.deadline.expired() {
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
            if course.gentle {
                rip.clear();
            }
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
                z.yields = z.is_refillable() && !obstacle_nets.contains(&z.net);
            }
            let mut nets = stitch.clone();
            nets.extend(rip.iter().copied());
            let rc = RouterConfig {
                seed: cfg.seed.wrapping_add(0x5717 + u64::from(round)),
                nets: Some(nets),
                first: stitch.clone(),
                stitch_nets: stitch.clone(),
                ..stitch_router(&router, &policy_board)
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
            let refused = critical_missing(&next) > critical_missing(&after);
            let verdict = course.judge(base_missing, missing, rip.len(), refused);
            if matches!(verdict, rounds::Verdict::Undo | rounds::Verdict::Stop) {
                (board_after, edit) = snapshot;
                if verdict == rounds::Verdict::Stop {
                    break;
                }
                continue;
            }
            if verdict == rounds::Verdict::GoOn {
                best = Some((snapshot, after.clone(), via_delta, wl_delta_nm));
            }
            via_delta += i64::try_from(out.stats.vias).unwrap_or(0)
                - i64::try_from(ripped_vias).unwrap_or(0);
            wl_delta_nm += out.stats.wirelength_nm - ripped_nm;
            after = next;
            disconnected_nets = grown_nets(&before, &after);
        }
        if let Some((state, open, vias, wirelength)) = best
            && open.values().sum::<usize>() <= after.values().sum()
        {
            ((board_after, edit), after) = (state, open);
            (via_delta, wl_delta_nm) = (vias, wirelength);
            disconnected_nets = grown_nets(&before, &after);
        }
        // Islands with no room for a via near their pads may have some elsewhere.
        let open: Vec<NetId> = after
            .iter()
            .filter(|&(n, &c)| c > 0 && poured.contains(n) && !obstacle_nets.contains(n))
            .map(|(&n, _)| n)
            .collect();
        let refilled: Vec<bool> = board_after
            .zones
            .iter()
            .map(|z| z.is_refillable() && !obstacle_nets.contains(&z.net))
            .collect();
        let vias = if router.deadline.expired() {
            Vec::new()
        } else {
            ferroute_router::islandvia::island_vias(&board_after, &refilled, &open)
        };
        let singles = if vias.len() > 1 { vias.chunks(1) } else { [].chunks(1) };
        for add in std::iter::once(&vias[..]).filter(|v| !v.is_empty()).chain(singles) {
            if router.deadline.expired() {
                break;
            }
            let mut b = board_after.clone();
            b.vias.extend_from_slice(add);
            let again = refill_of(&b);
            b.apply(&BoardEdit { zone_fills: again.fills.clone(), ..BoardEdit::default() });
            let next = missing_per_net(&ferroute_drc::check(&b, &only_conn).connectivity);
            let (was, now): (usize, usize) = (after.values().sum(), next.values().sum());
            tracing::info!(vias = add.len(), was, now, "vias for pour islands");
            if now >= was || critical_missing(&next) > critical_missing(&after) {
                continue;
            }
            board_after = b;
            edit.new_vias.extend_from_slice(add);
            merge_fills(&mut edit.zone_fills, &again.fills);
            via_delta += i64::try_from(add.len()).unwrap_or(0);
            after = next;
            disconnected_nets = grown_nets(&before, &after);
            if add.len() == vias.len() {
                break;
            }
        }
        disconnected_nets = split_pours(disconnected_nets, &poured);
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
    let (trimmed, cut_nm, cut_vias) = {
        use ferroute_router::topology::{trim_dangling, trim_pour_ends};
        let (once, nm, vias) = trim_dangling(&policy_board, &edit);
        let (twice, more_nm, more_vias) = trim_pour_ends(&policy_board, &once);
        (twice, nm + more_nm, vias + more_vias)
    };
    let with_fills = |mut edit: BoardEdit| {
        let mut b = policy_board.clone();
        b.apply(&edit);
        if cfg.refill_zones {
            b.zones.iter_mut().for_each(|z| z.yields = false);
            let again = refill_of(&b);
            merge_fills(&mut edit.zone_fills, &again.fills);
            b.apply(&BoardEdit { zone_fills: again.fills, ..BoardEdit::default() });
        }
        (b, edit)
    };
    let missing =
        |b: &Board| missing_per_net(&ferroute_drc::check(b, &DrcConfig::default()).connectivity);
    if cut_nm > 0.0 || cut_vias > 0 {
        let was = missing(&board_after);
        let (mut b, mut e) = with_fills(trimmed.clone());
        // Copper that ends in its own fill may be what keeps another pour out of there: of the
        // nets a fresh fill then cuts, only the ends that turn out harmless go, found by
        // halving.
        let lost = grown_nets(&was, &missing(&b));
        if !lost.is_empty() {
            let (suspects, gone): (Vec<Piece>, Vec<Piece>) = Piece::removed(&edit, &trimmed)
                .into_iter()
                .partition(|p| lost.contains(&p.net(&edit)));
            (b, e) = with_fills(Piece::without(&edit, &gone));
            let gone = Piece::harmless(gone, &suspects, &mut |cand| {
                if router.deadline.expired() {
                    return false;
                }
                let next = with_fills(Piece::without(&edit, cand));
                let fine = grown_nets(&was, &missing(&next.0)).is_empty();
                if fine {
                    (b, e) = next;
                }
                fine
            });
            tracing::debug!(removed = gone.len(), of = suspects.len(), "dead ends");
        }
        let length = |e: &BoardEdit| e.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>();
        let (cut_nm, cut_vias) =
            (length(&edit) - length(&e), edit.new_vias.len() - e.new_vias.len());
        (board_after, edit) = (b, e);
        wl_delta_nm -= cut_nm;
        via_delta -= i64::try_from(cut_vias).unwrap_or(0);
        if cut_nm > 0.0 || cut_vias > 0 {
            rule_notes.push(format!(
                "{:.1} mm of dead-end copper and {cut_vias} via(s) removed (they connected nothing)",
                cut_nm / 1e6
            ));
        }
    }
    // What runs on past the last junction of a track joins nothing either.
    let (tailless, tails_nm) = ferroute_router::topology::cut_tails(&policy_board, &edit);
    if tails_nm > 0.0 {
        let next = with_fills(tailless);
        if grown_nets(&missing(&board_after), &missing(&next.0)).is_empty() {
            (board_after, edit) = next;
            wl_delta_nm -= tails_nm;
        }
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
    let mut isolated: Vec<Relief> = Vec::new();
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
            let connected = drc.connectivity.connections_missing;
            isolated.push(Relief { zi, layer, pad });
            isolate(&mut board_after, &mut edit, Relief { zi, layer, pad });
            drc = ferroute_drc::check(&board_after, &DrcConfig::default());
            // The pad may have hung on that fill alone: it drops to the rest of its pour.
            let lost = drc.connectivity.connections_missing > connected;
            let mut dropped = "";
            if lost && !router.deadline.expired() {
                let drop = drop_to_pour(
                    &board_after,
                    &edit,
                    &router,
                    obstacle_nets,
                    &isolated,
                    &refill_of,
                    &drc,
                )?;
                if let Some(r) = drop {
                    (board_after, edit, drc) = (r.board, r.edit, r.drc);
                    via_delta += r.via_delta;
                    wl_delta_nm += r.wl_delta_nm;
                    dropped = " and joins its pour by routed copper instead";
                }
            }
            let names: Vec<&str> =
                blockers.iter().map(|n| board_after.nets[n.idx()].name.as_str()).collect();
            rule_notes.push(format!(
                "pad {label}: thermal relief on layer {} starved by {}; no spoke fits, so the pad is isolated from the written fill{dropped}. KiCad's refill regenerates the relief and its DRC will report it starved: add a spoke by hand or move that copper",
                layer.0,
                if names.is_empty() { "fixed copper".to_owned() } else { names.join(", ") }
            ));
        }
        if !changed {
            break;
        }
    }
    for v in drc.introduced() {
        tracing::error!(?v.kind, ?v.a, ?v.b, ?v.layer, ?v.at, v.actual, v.required, "introduced violation");
    }
    let removed = drop_illegal(&mut board_after, &mut edit, &mut drc);
    if !removed.nets.is_empty() {
        via_delta -= i64::try_from(removed.vias).unwrap_or(0);
        wl_delta_nm -= removed.length_nm;
        let names: Vec<&str> =
            removed.nets.iter().map(|n| board_after.nets[n.idx()].name.as_str()).collect();
        rule_notes.push(format!(
            "{}: new copper taken out again, the final check found it illegal (please report this)",
            names.join(", ")
        ));
        failed_nets.extend(removed.nets);
        failed_nets.sort_unstable();
        failed_nets.dedup();
    }
    let introduced = drc.introduced().count();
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
    // Pair reports describe the finished board (length meanders, ripped pairs, re-stitches).
    let mut route = best.out.stats.clone();
    route.pair_reports =
        ferroute_router::diffpair::final_reports(&board_after, &route.pair_details);
    Ok(PipelineResult {
        refill_disconnects,
        pour_splits,
        disconnected_nets,
        policy_board,
        edit,
        removed: RemovedItems::default(),
        board_after,
        route,
        place: best.place,
        drc,
        metrics,
        failed_nets,
        open: Vec::new(),
        rounds,
        rule_notes: rule_notes.into_iter().chain(trailing_notes).collect(),
        constraint_issues,
        timed_out: false,
        staged: Some(Box::new(kept)),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Swaps under a time limit are for the first routing of the board.
    #[test]
    fn only_the_first_pass_may_swap() {
        let cfg = PipelineConfig::default();
        assert_eq!(cfg.router.swaps, ferroute_router::Swaps::Timed);
        assert_eq!(later_pass(&cfg).router.swaps, ferroute_router::Swaps::Off);
    }

    /// Under a time limit the re-stitches of a board are swapped instead of routed in other
    /// ways, unless the board is quick enough for those.
    #[test]
    fn a_timed_stitch_of_a_large_board_is_one_routing() {
        use ferroute_router::Swaps;
        let second = std::time::Duration::from_secs(1);
        let timed = Deadline::timed(move || 60 * second, second);
        let how = |name: &str, deadline: Deadline| {
            let specs = ["ci", "full"].into_iter().flat_map(synth::suite);
            let board = synth::generate(&specs.into_iter().find(|s| s.name == name).expect("spec"));
            let router = RouterConfig { deadline, order_rounds: 2, ..RouterConfig::default() };
            let r = stitch_router(&router, &board);
            (r.order_rounds, r.swaps, r.deadline.short_of(40 * second))
        };
        assert_eq!(how("s4-large", timed.clone()), (0, Swaps::Always, true));
        assert_eq!(how("s4-large", Deadline::never()), (2, Swaps::Timed, false));
        assert_eq!(how("ci-s2-small", timed), (2, Swaps::Timed, false));
    }

    /// A lattice twice as fine is for large boards under a time limit, if its tables are small
    /// enough and no pitch is asked for.
    #[test]
    fn large_boards_with_a_time_limit_get_a_finer_lattice() {
        let second = std::time::Duration::from_secs(1);
        let timed = Deadline::timed(move || 60 * second, second);
        let boards = synth::suite_boards("dense");
        let how = |name: &str, deadline: &Deadline, pitch: Option<i64>| {
            let board = &boards.iter().find(|b| b.name == name).expect("board").board;
            let router = RouterConfig { deadline: deadline.clone(), pitch, ..Default::default() };
            finer(board, &PipelineConfig { router, ..PipelineConfig::default() }).expect("board")
        };
        assert_eq!(how("bga_256_4l", &timed, None), 2);
        assert_eq!(how("bga_256_4l", &Deadline::never(), None), 1);
        assert_eq!(how("bga_256_4l", &timed, Some(200_000)), 1);
        assert_eq!(how("qfn_dense_2l", &timed, None), 1, "a small board");
        assert_eq!(how("mixed_8l", &timed, None), 1, "too many nodes");
    }

    /// Planned escapes that complete the board compete with the plain pass on their price, and
    /// the plain pass wins a tie.
    #[test]
    fn a_complete_escape_pass_loses_to_a_cheaper_plain_pass() {
        let small = &synth::generate(&synth::suite("ci")[0]);
        let router = ferroute_router::RouterConfig { escape: true, ..Default::default() };
        let cfg = PipelineConfig { router, nudge: None, ..PipelineConfig::default() };
        let done = run_plain(small, &cfg).expect("routes");
        let winner = |vias: usize| {
            let pass = |_: &Board, cfg: &PipelineConfig| {
                let mut r = done.clone();
                if cfg.router.escape {
                    r.route.escape_balls = 8;
                    r.route.vias = r.route.vias + vias - 1;
                }
                Ok(r)
            };
            passes(&synth::bga_planes(), &cfg, pass).expect("passes").route.escape_balls
        };
        assert_eq!([0, 1, 2].map(winner), [8, 0, 0]);
    }

    /// New copper cuts only the pours of other nets it runs into: here a ground via beside
    /// the edge of the supply pour on In2.Cu, over a ground plane on In1.Cu.
    #[test]
    fn only_nets_with_a_pour_can_be_split_by_the_refill() {
        let (gnd, mdio) = (NetId(1), NetId(2));
        let before = [(gnd, 1)].into();
        let ripped = [(gnd, 1), (mdio, 1)].into();
        assert_eq!(split_pours(grown_nets(&before, &ripped), &[gnd].into()), []);
        let split = [(gnd, 2), (mdio, 1)].into();
        assert_eq!(split_pours(grown_nets(&before, &split), &[gnd].into()), [gnd]);
    }

    #[test]
    fn illegal_copper_costs_its_net_and_not_the_result() {
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        let mut b = BoardBuilder::new(mm(20), mm(20), 2);
        let (x, y) = (b.net("X"), b.net("Y"));
        b.smd2("R1", pt10(100, 100), 0.0, x, NetId::NONE);
        let mut board = b.build();
        let track = |net, y| ferroute_board::Track {
            start: pt10(40, y),
            end: pt10(160, y),
            width: 200_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: ferroute_board::Origin::Routed,
        };
        let mut edit =
            BoardEdit { new_tracks: vec![track(y, 100), track(x, 40)], ..Default::default() };
        board.apply(&edit);
        let mut drc = ferroute_drc::check(&board, &DrcConfig::default());
        assert!(drc.introduced().count() > 0);
        let removed = drop_illegal(&mut board, &mut edit, &mut drc);
        assert_eq!(removed.nets, vec![y]);
        assert!((removed.length_nm - 12e6).abs() < 1.0);
        assert_eq!(drc.introduced().count(), 0);
        assert_eq!(edit.new_tracks, vec![track(x, 40)]);
        assert_eq!(board.tracks, edit.new_tracks);
    }

    #[test]
    fn new_copper_cuts_only_the_pours_it_touches() {
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        use ferroute_board::{IslandRemoval, Origin, PadConnection, Zone, ZoneFill};
        use ferroute_geom::{Polygon, Rect};
        let mut b = BoardBuilder::new(mm(40), mm(20), 4);
        let (gnd, v33) = (b.net("GND"), b.net("+3V3"));
        b.via(pt10(100, 100), 600_000, 300_000, gnd, Origin::Routed);
        b.via(pt10(300, 100), 600_000, 300_000, gnd, Origin::Routed);
        let mut board = b.build();
        for (net, layer, x1) in [(gnd, 1, 395), (v33, 2, 200), (v33, 3, 50)] {
            let layer = LayerId(layer);
            let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(x1, 195)));
            board.zones.push(Zone {
                name: String::new(),
                net,
                layers: LayerSet::EMPTY.with(layer),
                fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
                outline,
                cutouts: Vec::new(),
                clearance: 200_000,
                min_thickness: 250_000,
                priority: 0,
                pad_connection: PadConnection::default(),
                islands: IslandRemoval::default(),
                yields: true,
                fixed: false,
                thermal_gap: 500_000,
                thermal_bridge_width: 500_000,
            });
        }
        let cut = |k: usize| {
            let via = board.vias[k].clone();
            cut_by(&board, &BoardEdit { new_vias: vec![via], ..BoardEdit::default() })
        };
        assert_eq!(cut(0), BTreeSet::from([(1, LayerId(2))]));
        assert!(cut(1).is_empty(), "beside every supply pour");
    }

    /// 210 two-pad links on one layer over a ground plane, `walled` of them with no way.
    fn large_board(walled: usize) -> Board {
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        use ferroute_board::{IslandRemoval, PadConnection, Zone, ZoneFill};
        use ferroute_geom::{Polygon, Rect};
        let mut b = BoardBuilder::new(mm(100), mm(50), 2);
        for k in 0..210usize {
            let at = |v: usize| i64::try_from(v).expect("small");
            let (x, y) = (30 + 45 * at(k % 21), 30 + 45 * at(k / 21));
            let net = b.net(&format!("N{k}"));
            b.smd2(&format!("R{k}"), pt10(x, y), 0.0, net, net);
            if k < walled {
                b.keepout(Rect::new(pt10(x - 1, y - 12), pt10(x + 1, y + 12)), true, true);
                b.keepout(Rect::new(pt10(x - 15, y + 7), pt10(x + 15, y + 12)), true, true);
                b.keepout(Rect::new(pt10(x - 15, y - 12), pt10(x + 15, y - 7)), true, true);
                b.keepout(Rect::new(pt10(x - 17, y - 12), pt10(x - 14, y + 12)), true, true);
            }
        }
        let gnd = b.net("GND");
        let mut board = b.build();
        let outline = Polygon::from_rect(Rect::new(pt10(5, 5), pt10(995, 495)));
        let layer = LayerId(1);
        board.zones.push(Zone {
            name: String::new(),
            net: gnd,
            layers: LayerSet::EMPTY.with(layer),
            fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
            outline,
            cutouts: Vec::new(),
            clearance: 200_000,
            min_thickness: 250_000,
            priority: 0,
            pad_connection: PadConnection::default(),
            islands: IslandRemoval::default(),
            yields: true,
            fixed: false,
            thermal_gap: 500_000,
            thermal_bridge_width: 500_000,
        });
        board
    }

    #[test]
    fn windows_wait_for_the_pours_where_much_is_open() {
        let cfg = PipelineConfig {
            router: RouterConfig { accel: ferroute_router::Accel::Cpu, ..RouterConfig::default() },
            ..PipelineConfig::default()
        };
        let staged = |walled| stage(&large_board(walled), &cfg, &[]).expect("routes");
        let an_hour =
            Deadline::timed(|| std::time::Duration::from_secs(3600), std::time::Duration::ZERO);
        for (walled, wait) in [(0, false), (3, false), (8, true)] {
            let s = staged(walled);
            assert!(!far_from_done(&Deadline::never(), &s.best), "{walled} open");
            assert_eq!(far_from_done(&an_hour, &s.best), walled > 0);
            assert_eq!((s.best.out.failed.len(), s.windows_wait), (walled, wait));
        }
        // With a time limit a few wait too.
        let mut timed = cfg.clone();
        timed.router.deadline = an_hour;
        for walled in [0, 3] {
            let s = stage(&large_board(walled), &timed, &[]).expect("routes");
            assert_eq!(s.windows_wait, walled > 0);
        }
        assert!(far_from_done(&Deadline::never(), &staged(40).best));
        let r = run(&large_board(8), &cfg).expect("runs");
        assert!(r.metrics.drc_clean);
        assert_eq!(r.metrics.connections_missing, 8);
        // Without a pour there is nothing to wait for.
        let mut bare = large_board(8);
        bare.zones.clear();
        assert!(!stage(&bare, &cfg, &[]).expect("routes").windows_wait);
    }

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
mod trim_tests {
    use super::Piece::{self, Track, Via};
    use ferroute_board::{BoardEdit, LayerId, NetId, Origin};
    use ferroute_geom::Point;

    #[test]
    fn only_the_dead_end_a_fill_needs_is_put_back() {
        let track = |x: i64| ferroute_board::Track {
            start: Point::new(x, 0),
            end: Point::new(x, 1_000_000),
            width: 200_000,
            layer: LayerId(0),
            net: NetId(1),
            locked: false,
            origin: Origin::Routed,
        };
        let edit = BoardEdit {
            new_tracks: (0..9).map(|k| track(k / 2)).collect(),
            ..BoardEdit::default()
        };
        let trimmed = BoardEdit { new_tracks: vec![track(0), track(4)], ..BoardEdit::default() };
        let removed = Piece::removed(&edit, &trimmed);
        assert_eq!(removed, (1..8).map(Track).collect::<Vec<_>>());
        assert_eq!(Piece::without(&edit, &removed), trimmed);

        let mut calls = 0;
        let gone = Piece::harmless(vec![Via(3)], &removed, &mut |g| {
            calls += 1;
            assert!(g.contains(&Via(3)));
            !g.contains(&Track(5))
        });
        assert_eq!(gone.len(), 7);
        assert!(!gone.contains(&Track(5)));
        assert!(calls <= 6, "{calls} checks");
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
            assert!(ferroute_place::lands_on_grid(m.from.pos, m.to.pos, grid), "INV-PLACE-3");
        }
    }
}

#[cfg(test)]
mod line_tests {
    use super::*;
    use ferroute_board::Mobility;
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_geom::Point;

    /// R1 sits in line with R0's pin, both off the 0.1 mm placement grid, between two
    /// locked parts that leave it ±0.06 mm across; R2 is far from R3, so nudging pays.
    /// Every grid move of R1 toward R0 breaks the line by 0.05 mm.
    fn board() -> (Board, NetId) {
        let mut b = BoardBuilder::new(mm(30), mm(24), 2);
        let (x, a, y, n, z) = (b.net("X"), b.net("A"), b.net("Y"), b.net("B"), b.net("Z"));
        let at = |x_um: i64, y_um: i64| Point::new(x_um * 1_000, y_um * 1_000);
        let r0 = b.smd2("R0", at(5_000, 10_250), 0.0, x, a);
        b.mobility(r0, Mobility::Locked);
        b.smd2("R1", at(8_400, 10_250), 0.0, a, y);
        for (name, y_um) in [("B1", 8_740), ("B2", 11_760)] {
            let f = b.smd2(name, at(8_400, y_um), 0.0, NetId::NONE, NetId::NONE);
            b.mobility(f, Mobility::Locked);
        }
        let r3 = b.smd2("R3", at(5_000, 16_000), 0.0, z, n);
        b.mobility(r3, Mobility::Locked);
        b.smd2("R2", at(14_000, 16_000), 0.0, n, NetId::NONE);
        (b.build(), a)
    }

    #[test]
    fn a_placement_that_keeps_pad_lines_competes() {
        let (board, a) = board();
        let cfg = PipelineConfig {
            router: RouterConfig { accel: ferroute_router::Accel::Cpu, ..RouterConfig::default() },
            nudge: Some((MovePolicy::default(), PlaceConfig::default())),
            ..PipelineConfig::default()
        };
        let r = run(&board, &cfg).expect("run");
        assert!(r.metrics.drc_clean);
        assert_eq!(r.metrics.connections_missing, 0);
        assert!(!r.edit.moves.is_empty(), "R2 still moves");
        let after = &r.board_after;
        let pads: Vec<Point> =
            after.pads_by_net()[a.idx()].iter().map(|&p| after.pad_position(p)).collect();
        assert_eq!(pads[0].y, pads[1].y, "R1 stays in line with R0: {pads:?}");
        assert_eq!(ferroute_place::broken_lines(after), 0);
    }
}

#[cfg(test)]
mod proxy_tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_geom::Point;

    /// A chain of `n` resistors: `n + 1` nets, each pad pair one connection.
    fn chain(n: usize) -> Board {
        let mut b = BoardBuilder::new(mm(100), mm(100), 2);
        let nets: Vec<NetId> = (0..=n).map(|i| b.net(&format!("N{i}"))).collect();
        for i in 0..n {
            #[allow(clippy::cast_possible_wrap)]
            let (x, y) =
                ((i % 20) as i64 * 4_000_000 + 5_000_000, (i / 20) as i64 * 3_000_000 + 5_000_000);
            b.smd2(&format!("R{i}"), Point::new(x, y), 0.0, nets[i], nets[i + 1]);
        }
        b.build()
    }

    #[test]
    fn only_the_topological_core_on_a_large_board_ranks_placements_by_lattice_routes() {
        let (small, large) = (chain(LARGE_BOARD_CONNECTIONS), chain(LARGE_BOARD_CONNECTIONS + 1));
        assert_eq!(connections(&small), LARGE_BOARD_CONNECTIONS - 1);
        assert_eq!(connections(&large), LARGE_BOARD_CONNECTIONS);
        let huge = chain(LARGE_BOARD_CONNECTIONS + 2);
        let cfg = |core| PipelineConfig {
            router: RouterConfig { core, ..RouterConfig::default() },
            ..PipelineConfig::default()
        };
        let (topo, lattice) =
            (cfg(ferroute_router::Core::Topo), cfg(ferroute_router::Core::Lattice));
        assert!(!ranks_by_lattice(&topo, &large));
        assert!(ranks_by_lattice(&topo, &huge));
        assert!(!ranks_by_lattice(&lattice, &huge));
    }

    #[test]
    fn only_boards_up_to_the_large_size_run_the_topological_pipeline_in_the_guard() {
        let (large, huge) =
            (chain(LARGE_BOARD_CONNECTIONS + 1), chain(LARGE_BOARD_CONNECTIONS + 2));
        let cfg = |core| PipelineConfig {
            router: RouterConfig { core, ..RouterConfig::default() },
            ..PipelineConfig::default()
        };
        let topo = cfg(ferroute_router::Core::Topo);
        assert!(guards(&topo, &large));
        assert!(!guards(&topo, &huge));
        assert!(!guards(&cfg(ferroute_router::Core::Lattice), &large));
        let mut direct = topo;
        direct.router.topo.best_of = false;
        assert!(!guards(&direct, &large));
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
            name: String::new(),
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
        // signal cut across it would split GND (INV-CONN-1).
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
        // A trace of its own can join GND round the signal.
        let r = run(&board, &cfg(true)).expect("run");
        assert!(r.metrics.drc_clean);
        assert_eq!(r.metrics.connections_missing, 0, "{:?}", r.drc.connectivity.unconnected);
        // With no way round, the engine must keep GND connected (pour as obstacle) and report
        // the fallback.
        for (x0, x1) in [(0, 55), (245, 300)] {
            board.keepouts.push(ferroute_board::Keepout {
                area: rect(x0, 95, x1, 105),
                layers: LayerSet::all(2),
                no_tracks: true,
                no_vias: true,
                no_pads: false,
                no_footprints: false,
                no_pours: false,
                owner: None,
            });
        }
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
    fn a_board_that_is_routed_keeps_its_pours_whole() {
        let mut b = blocked_board();
        assert!(!will_cut_pours(&b), "this pour does not give way");
        b.zones[0].yields = true;
        assert!(will_cut_pours(&b));
        let mut done = run(&b, &cfg(true)).expect("routes").board_after;
        done.zones[0].yields = true;
        assert!(!will_cut_pours(&done));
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
    fn only_a_pass_with_pair_lead_ins_is_repeated_without_them() {
        let cfg = PipelineConfig::default();
        let board = blocked_board();
        let mut r = run_once(&board, &cfg).expect("run");
        assert!(without_lead_ins(&cfg, &r.route).is_none());
        let pair = ferroute_board::DiffPair {
            p: NetId(1),
            n: NetId(2),
            gap: 200_000,
            width: None,
            max_uncoupled: None,
            skew_max: None,
            route_uncoupled: false,
            zdiff_mohm: None,
        };
        let report = ferroute_router::diffpair::PairReport { lead_ins: true, ..Default::default() };
        r.route.pair_details.push(ferroute_router::diffpair::PairDetail {
            name: "S/Q".to_owned(),
            pair,
            report,
        });
        let plain = without_lead_ins(&cfg, &r.route).expect("one more pass");
        assert!(cfg.router.pair_lead_ins && !plain.router.pair_lead_ins);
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

#[cfg(test)]
mod core_guard_tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};

    /// The guard compares whole pipelines: topo's own copper in every call (no per-call
    /// lattice pass, which would steer the topo pipeline down the lattice's trajectory)
    /// against the lattice alone, everything else equal; in both, window re-routes may fall
    /// back on the topological core (off for `--core lattice`, which runs no guard).
    #[test]
    fn the_guard_compares_topo_own_pipeline_with_the_lattice_pipeline() {
        let mut cfg = PipelineConfig::default();
        cfg.router.core = ferroute_router::Core::Topo;
        cfg.router.max_iterations = 17;
        let (own, lat) = guard_pipelines(&cfg);
        assert_eq!(own.router.core, ferroute_router::Core::Topo);
        assert!(!own.router.topo.best_of);
        assert_eq!(lat.router.core, ferroute_router::Core::Lattice);
        assert_eq!((own.router.max_iterations, lat.router.max_iterations), (17, 17));
        assert!(own.router.topo.windows && lat.router.topo.windows);
        assert!(!cfg.router.topo.windows, "off unless the guard runs");
        let budget = cfg.router.lns.window_rounds * TOPO_WINDOW_BUDGET;
        assert_eq!((own.router.lns.window_rounds, lat.router.lns.window_rounds), (budget, budget));
    }

    /// A routed result to vary: two parts joined by one net.
    fn result() -> PipelineResult {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N1");
        let g = b.net("GND");
        b.smd2("R1", pt10(80, 100), 0.0, n, g);
        b.smd2("R2", pt10(220, 100), 0.0, n, g);
        run(&b.build(), &PipelineConfig::default()).expect("run")
    }

    /// Topo is kept only where it is no worse than the lattice on any count the flip rule
    /// checks (`docs/TOPO.md`): completion, wirelength, vias, defects, rule issues.
    #[test]
    fn topo_wins_only_when_no_worse_on_every_count() {
        let lat = result();
        let with = |f: &dyn Fn(&mut PipelineResult)| {
            let mut t = lat.clone();
            f(&mut t);
            t
        };
        assert!(!topo_wins(&lat.clone(), &lat), "a tie keeps the lattice");
        let shorter = with(&|t| t.metrics.wirelength_mm -= 1.0);
        assert!(topo_wins(&shorter, &lat));
        // More complete but far longer: completion does not buy unlimited copper.
        let longer_more_complete = with(&|t| {
            t.metrics.connections_missing = lat.metrics.connections_missing.saturating_sub(1);
            t.metrics.wirelength_mm += 5.0;
        });
        let mut lat_open = lat.clone();
        lat_open.metrics.connections_missing += 1;
        assert!(!topo_wins(&longer_more_complete, &lat_open));
        let more_complete = with(&|_| {});
        assert!(topo_wins(&more_complete, &lat_open), "more complete, no worse elsewhere");
        let more_vias = with(&|t| {
            t.metrics.wirelength_mm -= 1.0;
            t.metrics.vias += 1;
        });
        assert!(!topo_wins(&more_vias, &lat));
        let more_jogs = with(&|t| {
            t.metrics.wirelength_mm -= 1.0;
            t.route.via_jogs += 1;
        });
        assert!(!topo_wins(&more_jogs, &lat));
        let unclean = with(&|t| {
            t.metrics.wirelength_mm -= 1.0;
            t.metrics.drc_clean = false;
        });
        assert!(!topo_wins(&unclean, &lat));
    }

    /// Where the strict rule keeps the lattice, a trade-off goes to the topological
    /// candidate with the lower weighted quality cost (a maintainers' decision): clean, no
    /// more open connections or rule issues. Among several the cheapest wins, the earlier
    /// on a tie.
    #[test]
    fn a_trade_off_goes_to_the_lower_weighted_cost() {
        let lat = result();
        let with = |f: &dyn Fn(&mut PipelineResult)| {
            let mut t = lat.clone();
            f(&mut t);
            t
        };
        // One via more (4 mm) for 5 mm less copper: lower cost, but a count is worse.
        let trade = with(&|t| {
            t.route.vias += 1;
            t.route.wirelength_nm -= 5e6;
            t.metrics.vias += 1;
            t.metrics.wirelength_mm -= 5.0;
        });
        assert!(!topo_wins(&trade, &lat) && cost_wins(&trade, &lat));
        let dearer = with(&|t| {
            t.route.vias += 1;
            t.route.wirelength_nm -= 3e6;
        });
        assert!(!cost_wins(&dearer, &lat), "4 mm via for 3 mm copper");
        assert!(!cost_wins(&lat.clone(), &lat), "a tie keeps the lattice");
        let open = with(&|t| {
            t.route.wirelength_nm -= 5e6;
            t.metrics.connections_missing += 1;
        });
        assert!(!cost_wins(&open, &lat), "an open connection more");
        let issue = with(&|t| {
            t.route.wirelength_nm -= 5e6;
            t.metrics.constraint_issues += 1;
        });
        assert!(!cost_wins(&issue, &lat), "a rule issue more");
        let unclean = with(&|t| {
            t.route.wirelength_nm -= 5e6;
            t.metrics.drc_clean = false;
        });
        assert!(!cost_wins(&unclean, &lat), "unclean");

        let mut best = None;
        keep_cheaper(&mut best, &dearer, &lat);
        assert!(best.is_none(), "only a candidate that wins by cost is kept");
        keep_cheaper(&mut best, &trade, &lat);
        let cheaper = with(&|t| t.route.wirelength_nm -= 6e6);
        let tie = with(&|t| t.route.wirelength_nm -= 6e6);
        keep_cheaper(&mut best, &cheaper, &lat);
        keep_cheaper(&mut best, &trade, &lat);
        let mut tie_marked = tie;
        tie_marked.metrics.moved_footprints += 1;
        keep_cheaper(&mut best, &tie_marked, &lat);
        let kept = best.expect("kept");
        assert_eq!(kept.route.quality_cost_um(), cheaper.route.quality_cost_um());
        assert_eq!(
            kept.metrics.moved_footprints, cheaper.metrics.moved_footprints,
            "earlier on a tie"
        );
    }

    /// More completion wins on its own while the copper stays within
    /// [`COMPLETION_COPPER_PCT`] of the lattice's, even with more vias and defects; past
    /// the cap, with more rule issues or unclean it does not.
    #[test]
    fn more_completion_wins_within_the_copper_cap() {
        let mut lat = result();
        lat.metrics.connections_missing += 1;
        lat.metrics.wirelength_mm = 100.0;
        let with = |f: &dyn Fn(&mut PipelineResult)| {
            let mut t = lat.clone();
            t.metrics.connections_missing -= 1;
            f(&mut t);
            t
        };
        let near = with(&|t| {
            t.metrics.wirelength_mm = 109.9;
            t.metrics.vias += 3;
            t.route.s_jogs += 2;
        });
        assert!(topo_wins(&near, &lat), "more complete, 9.9 % more copper");
        assert!(!topo_wins(&with(&|t| t.metrics.wirelength_mm = 110.1), &lat), "past the cap");
        assert!(
            !topo_wins(&with(&|t| t.metrics.constraint_issues += 1), &lat),
            "a rule issue more"
        );
        assert!(!topo_wins(&with(&|t| t.metrics.drc_clean = false), &lat), "unclean");
    }
}
