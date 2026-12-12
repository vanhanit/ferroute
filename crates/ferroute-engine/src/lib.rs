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
    let mut res = if guards(cfg, board) {
        // The nudge rounds, window re-routes and pour repairs downstream start from
        // different results with each core and can end worse, so the comparison is between
        // whole pipelines (both pure functions of their inputs), run side by side.
        let (own, lattice) = guard_pipelines(cfg);
        let (topo, lat) = rayon::join(|| run_passes(board, &own), || run_passes(board, &lattice));
        let (mut topo, lat) = (topo?, lat?);
        let mut keep = topo_wins(&topo, &lat);
        let (mut refined, mut reseeded) = (false, false);
        if !keep && let Some(r) = refine(cfg, &topo, &lat)? {
            (topo, keep, refined) = (r, true, true);
        }
        // Where that loses on a small board, a second topological pipeline from another
        // seed (another nudged placement, net order and LNS stream) gets the same chance:
        // the topological result swings with the seed. Where that loses too, a third from
        // the same seed with cheaper vias: it trades vias for length the other way.
        let mut repriced = false;
        if !keep && small_board(cfg, &lat) {
            for (k, alt_cfg) in [reseed(&own), reprice(&own)].iter().enumerate() {
                let alt = run_passes(board, alt_cfg)?;
                let won = if topo_wins(&alt, &lat) { Some(alt) } else { refine(cfg, &alt, &lat)? };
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
            && small_board(cfg, &lat)
            && let Some(r) = refine_toward(&topo, &lat, Refinement::Closure)?
            && topo_wins(&r, &lat)
        {
            (topo, keep, closed) = (r, true, true);
        }
        // Then the best mix of the two candidates' independent parts (partition crossover).
        let mut crossed = false;
        if !keep
            && small_board(cfg, &lat)
            && let Some(r) = refine_toward(&topo, &lat, Refinement::Cross)?
            && topo_wins(&r, &lat)
        {
            (topo, keep, crossed) = (r, true, true);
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
            keep,
            "core guard"
        );
        if keep { topo } else { lat }
    } else if cfg.router.core == ferroute_router::Core::Topo && cfg.router.topo.best_of {
        run_passes(board, &guard_pipelines(cfg).1)?
    } else {
        run_passes(board, cfg)?
    };
    res.metrics.runtime_ms = t0.elapsed().as_secs_f64() * 1e3;
    Ok(res)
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
///   per-net rule issues, wirelength, vias and every defect count) and strictly better on
///   at least one.
///
/// Anything else keeps the lattice result, so at equal completion `--core topo` never ends
/// worse than `--core lattice` on any count.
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
        && td.iter().zip(&ld).all(|(a, b)| a <= b);
    let better = t.connections_missing < l.connections_missing
        || t.constraint_issues < l.constraint_issues
        || t.wirelength_mm < l.wirelength_mm
        || t.vias < l.vias
        || td.iter().zip(&ld).any(|(a, b)| a < b);
    t.drc_clean && (more_complete || (no_worse && better))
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
/// first refinement that wins.
fn refine(
    cfg: &PipelineConfig,
    topo: &PipelineResult,
    lat: &PipelineResult,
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
        if let Some(r) = refine_toward(topo, lat, how)?.filter(|r| topo_wins(r, lat)) {
            return Ok(Some(r));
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
    let mut router = PassRouters::of(&s.cfg).full;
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

fn run_passes(board: &Board, cfg: &PipelineConfig) -> Result<PipelineResult, RouteError> {
    if cfg.router.escape {
        let with = run_repaired(board, cfg)?;
        if with.route.escape_balls == 0 {
            // No array (or nothing planned): this pass is the plain pass.
            return finish_refill(board, cfg, with);
        }
        let plain_cfg = PipelineConfig {
            router: ferroute_router::RouterConfig { escape: false, ..cfg.router.clone() },
            ..cfg.clone()
        };
        let plain = run_plain(board, &plain_cfg)?;
        // An escape pass whose refill would split a pour is not usable as it stands.
        let rank = |r: &PipelineResult| (r.metrics.connections_missing, r.route.quality_cost_um());
        let better = !with.refill_disconnects && rank(&with) < rank(&plain);
        return Ok(if better { with } else { plain });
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
        let key = |r: &PipelineResult| (!r.refill_disconnects, r.metrics.completion);
        if key(&next).partial_cmp(&key(&best)) == Some(std::cmp::Ordering::Greater) {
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
    let mut poured: Vec<NetId> =
        board.zones.iter().filter(|z| !z.is_unfilled()).map(|z| z.net).collect();
    poured.sort_unstable();
    poured.dedup();
    let nets = &first.disconnected_nets;
    if !nets.is_empty() && nets.len() < poured.len() {
        let mut res = run_once_with(board, cfg, nets)?;
        if !res.refill_disconnects {
            let names: Vec<&str> = nets.iter().map(|n| board.nets[n.idx()].name.as_str()).collect();
            res.note_last(format!(
                "copper pours of {} kept as obstacles: refill would disconnect them (INV-CONN-1)",
                names.join(", ")
            ));
            return Ok(res);
        }
    }
    let mut res = run_once(board, &PipelineConfig { refill_zones: false, ..cfg.clone() })?;
    res.note_last(
        "copper pours kept as obstacles: refill would disconnect a pour net (INV-CONN-1)"
            .to_owned(),
    );
    Ok(res)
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

impl PipelineResult {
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
    /// Notes the caller added after finishing (kept last when finished again).
    trailing_notes: Vec<String>,
}

/// Connections above which a board is large: the core guard runs only the lattice pipeline
/// ([`guards`]) and a topological pipeline ranks nudged placements by lattice routes
/// ([`stage`]). Every ci record and `qfn_dense_2l` (138) stay below, the dense BGA and
/// mixed boards (371–588) above.
const LARGE_BOARD_CONNECTIONS: usize = 200;

/// Does `run` compare a topological pipeline with the lattice's? Only for the topological
/// core with its best-of, on a board of at most [`LARGE_BOARD_CONNECTIONS`]. On the larger
/// dense boards topo's own pipeline never won the guard (the maintainers' decision): they
/// run the lattice pipeline alone, with its topological windows.
fn guards(cfg: &PipelineConfig, board: &Board) -> bool {
    cfg.router.core == ferroute_router::Core::Topo
        && cfg.router.topo.best_of
        && connections(board) <= LARGE_BOARD_CONNECTIONS
}

/// On a large board the topological core ranks the nudged placements by lattice routes (an
/// order of magnitude cheaper there) and routes only the winner topologically.
fn ranks_by_lattice(cfg: &PipelineConfig, board: &Board) -> bool {
    cfg.router.core == ferroute_router::Core::Topo && connections(board) > LARGE_BOARD_CONNECTIONS
}

/// Connections a board needs: one fewer than the pads of each net.
fn connections(board: &Board) -> usize {
    board.pads_by_net().iter().skip(NetId::NONE.idx() + 1).map(|p| p.len().saturating_sub(1)).sum()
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
    fn of(cfg: &PipelineConfig) -> Self {
        let full = RouterConfig { seed: cfg.seed, ..cfg.router.clone() };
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
        z.yields =
            cfg.refill_zones && !z.is_unfilled() && !z.fixed && !obstacle_nets.contains(&z.net);
    }
    // Per-net electrical rules → derived widths, before anything routes (INV-RULE-1).
    // Auto-discovered diff pairs (respects `[routing] auto_pairs`; idempotent when a rules
    // file already resolved them).
    ferroute_board::autopair::resolve_auto_pairs(&mut policy_board);
    let mut rule_notes = ferroute_board::constraints::resolve(&mut policy_board);
    rule_notes.extend(ferroute_board::policy::rule_notes(&policy_board));
    let PassRouters { full: router_full, windows, router } = PassRouters::of(cfg);
    let proxy = ranks_by_lattice(cfg, &policy_board);
    let lattice_of = |r: &RouterConfig| {
        if proxy {
            RouterConfig { core: ferroute_router::Core::Lattice, ..r.clone() }
        } else {
            r.clone()
        }
    };
    let (rank_router, rank_full) = (lattice_of(&router), lattice_of(&router_full));
    let nudge_with = |from: &Board,
                      weights: Vec<(NetId, f64)>,
                      round: u32,
                      keep_lines: bool|
     -> (Board, Option<PlaceResult>) {
        let Some((_, pcfg)) = &cfg.nudge else { return (from.clone(), None) };
        let pc = PlaceConfig {
            seed: ferroute_geom::rng::splitmix64(cfg.seed ^ u64::from(round)),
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
    let ranked = windows.then_some(&rank_full);
    let (placed, place) = nudge(&policy_board, Vec::new(), 0);
    let out = ferroute_router::route(&placed, &rank_router)?;
    let mut best = Candidate {
        moves: moves_between(&policy_board, &placed),
        placed,
        out,
        place,
        windowed: false,
    };
    log_candidate("nudge round 0", &best, true);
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
    if cfg.nudge.is_some() && ferroute_place::broken_lines(&best.placed) > 0 {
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
    if cfg.nudge.is_some() && !best.moves.is_empty() {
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
    if windows && !best.windowed && !best.out.failed.is_empty() {
        best.out = ferroute_router::window::improve_windows(&best.placed, &router_full, best.out)?;
    }
    Ok(Staged {
        t0,
        cfg: cfg.clone(),
        obstacle_nets: obstacle_nets.to_vec(),
        policy_board,
        rule_notes,
        best,
        rounds,
        trailing_notes: Vec::new(),
    })
}

/// The finishing stage of a pass: length tuning, refill and re-stitch, the oracle and the
/// metrics.
fn finish(staged: Staged) -> Result<PipelineResult, RouteError> {
    let kept = staged.clone();
    let Staged {
        t0,
        cfg,
        obstacle_nets,
        policy_board,
        mut rule_notes,
        best,
        rounds,
        trailing_notes,
    } = staged;
    let (cfg, obstacle_nets) = (&cfg, obstacle_nets.as_slice());
    // The re-stitch passes route with the window re-routes off, like the nudge rounds.
    let router = PassRouters::of(cfg).router;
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
    let mut board_after = policy_board.clone();
    board_after.apply(&edit);
    let mut refill_disconnects = false;
    let mut pour_splits: Vec<ferroute_drc::refill::PourSplit> = Vec::new();
    let mut disconnected_nets: Vec<NetId> = Vec::new();
    let (mut via_delta, mut wl_delta_nm) = (0i64, 0.0f64);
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
        let refill_of = |b: &Board| {
            let mut r = match cfg.fill {
                FillMode::Refill => ferroute_drc::refill::refill_zones(b),
                FillMode::Generate => ferroute_drc::fill::fill_zones(b),
            };
            r.fills.retain(|(zi, _)| !obstacle_nets.contains(&b.zones[*zi as usize].net));
            r
        };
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
        for round in 0..RESTITCH_ROUNDS {
            if disconnected_nets.is_empty() {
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
                    *n != NetId::NONE && !disconnected_nets.contains(n) && !pair_nets.contains(n)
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
            if missing > base_missing {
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
    debug_assert!(edit.check_invariants(&policy_board).is_ok());
    let drc = ferroute_drc::check(&board_after, &DrcConfig::default());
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
        failed_nets: best.out.failed,
        rounds,
        rule_notes: rule_notes.into_iter().chain(trailing_notes).collect(),
        constraint_issues,
        staged: Some(Box::new(kept)),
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
