// SPDX-License-Identifier: AGPL-3.0-only
//! Deterministic seed portfolio: run the pipeline for several seeds and keep the best.
//!
//! Completion varies noticeably with the seed on dense boards; running a few seeds and
//! taking the best result is a cheap way to raise it. Every run is a pure function of
//! (board, config, seed) and the selection key is a total order that ends in the seed, so
//! the winner never depends on thread count or scheduling.

use crate::{PipelineConfig, PipelineResult, run};
use ferroute_board::Board;
use ferroute_router::RouteError;
use rayon::prelude::*;
use serde::Serialize;

/// Weight of one via in the cost key, as equivalent trace length (µm).
const VIA_COST_UM: u64 = 4_000;

/// Outcome of one seed of a portfolio (the deterministic part of its metrics).
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct SeedSummary {
    pub seed: u64,
    /// `false` when the run failed with a router error (`error` says which).
    pub ok: bool,
    pub complete: bool,
    pub connections_total: usize,
    pub connections_missing: usize,
    /// DRC violations on the output board (including pre-existing ones).
    pub violations: usize,
    /// Wirelength plus via weight, in µm (lower is better).
    pub cost_um: u64,
    pub error: Option<String>,
    /// The seed ran out of time and returned its best result so far.
    #[serde(default)]
    pub timed_out: bool,
    /// Open connections of critical nets (tier 0/1).
    #[serde(default)]
    pub critical_missing: usize,
}

impl SeedSummary {
    /// Completion in percent (100 for a board without connections).
    #[must_use]
    pub fn completion_pct(&self) -> f64 {
        if self.connections_total == 0 {
            return 100.0;
        }
        100.0 * (self.connections_total - self.connections_missing) as f64
            / self.connections_total as f64
    }

    /// Selection key, smaller is better: failed runs last, fewer open critical (tier 0/1)
    /// connections, complete first, then fewer missing connections, fewer DRC issues, lower
    /// cost, lowest seed.
    #[must_use]
    pub fn rank_key(&self) -> (bool, usize, bool, usize, usize, u64, u64) {
        (
            !self.ok,
            self.critical_missing,
            !self.complete,
            self.connections_missing,
            self.violations,
            self.cost_um,
            self.seed,
        )
    }

    fn of(seed: u64, r: &PipelineResult) -> Self {
        let m = &r.metrics;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let wl = (m.wirelength_mm.max(0.0) * 1e3) as u64;
        Self {
            seed,
            ok: true,
            complete: m.connections_missing == 0,
            connections_total: m.connections_total,
            connections_missing: m.connections_missing,
            violations: m.total_violations,
            cost_um: wl + m.vias as u64 * VIA_COST_UM,
            error: None,
            timed_out: r.timed_out,
            critical_missing: r
                .drc
                .connectivity
                .unconnected
                .iter()
                .filter(|u| ferroute_board::policy::criticality(&r.policy_board, u.net).tier <= 1)
                .count(),
        }
    }

    fn failed(seed: u64, e: &RouteError) -> Self {
        Self {
            seed,
            ok: false,
            complete: false,
            connections_total: 0,
            connections_missing: usize::MAX,
            violations: usize::MAX,
            cost_um: u64::MAX,
            error: Some(e.to_string()),
            timed_out: false,
            critical_missing: usize::MAX,
        }
    }
}

/// Runs [`run`] once per seed (in parallel over the ambient rayon pool, so `--threads` is
/// the total budget) and returns the best result with one summary per seed in input order.
/// `cfg.seed` and the nudger's seed are replaced by each seed; everything else is `cfg`.
///
/// An empty `seeds` slice runs `cfg` as given.
///
/// # Errors
/// The first router error (by seed order) when every seed fails.
pub fn best_of(
    board: &Board,
    cfg: &PipelineConfig,
    seeds: &[u64],
) -> Result<(PipelineResult, Vec<SeedSummary>), RouteError> {
    let seeds: Vec<u64> = if seeds.is_empty() { vec![cfg.seed] } else { seeds.to_vec() };
    let runs: Vec<(u64, Result<PipelineResult, RouteError>)> = seeds
        .par_iter()
        .map(|&seed| {
            let mut c = cfg.clone();
            c.seed = seed;
            if let Some((_, place)) = &mut c.nudge {
                place.seed = seed;
            }
            (seed, run(board, &c))
        })
        .collect();
    let summaries: Vec<SeedSummary> = runs
        .iter()
        .map(|(s, r)| match r {
            Ok(r) => SeedSummary::of(*s, r),
            Err(e) => SeedSummary::failed(*s, e),
        })
        .collect();
    let best = summaries.iter().enumerate().min_by_key(|(_, s)| s.rank_key()).map_or(0, |(i, _)| i);
    match runs.into_iter().nth(best) {
        Some((_, Ok(r))) => Ok((r, summaries)),
        Some((_, Err(e))) => Err(e),
        None => unreachable!("seeds is never empty"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synth::{generate, suite};

    fn summary(seed: u64, missing: usize, viol: usize, cost: u64) -> SeedSummary {
        SeedSummary {
            seed,
            ok: true,
            complete: missing == 0,
            connections_total: 10,
            connections_missing: missing,
            violations: viol,
            cost_um: cost,
            error: None,
            timed_out: false,
            critical_missing: 0,
        }
    }

    #[test]
    fn rank_key_orders_complete_then_missing_then_drc_then_cost_then_seed() {
        let mut v = [
            summary(1, 2, 0, 10),
            summary(2, 0, 5, 99),
            summary(3, 0, 5, 50),
            summary(4, 0, 1, 999),
            summary(5, 0, 1, 999),
            summary(6, 1, 0, 1),
        ];
        v.sort_by_key(SeedSummary::rank_key);
        let order: Vec<u64> = v.iter().map(|s| s.seed).collect();
        assert_eq!(order, [4, 5, 3, 2, 6, 1]);
        let mut failed = summary(0, 0, 0, 0);
        failed.ok = false;
        assert!(failed.rank_key() > summary(9, 9, 9, 9).rank_key());
    }

    fn board() -> Board {
        generate(&suite("ci").into_iter().next().expect("spec"))
    }

    #[test]
    fn picks_the_best_seed_and_is_thread_count_independent() {
        let b = board();
        let cfg = PipelineConfig::default();
        let seeds = [1_u64, 2, 3];
        let under = |n: usize| {
            rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .expect("pool")
                .install(|| best_of(&b, &cfg, &seeds).expect("run"))
        };
        let (r1, s1) = under(1);
        let (r4, s4) = under(4);
        assert_eq!(s1, s4, "summaries are thread-count independent");
        assert_eq!(r1.edit.new_tracks.len(), r4.edit.new_tracks.len());
        assert_eq!(r1.metrics.connections_missing, r4.metrics.connections_missing);
        let want = s1.iter().min_by_key(|s| s.rank_key()).expect("non-empty");
        let got = SeedSummary::of(want.seed, &r1);
        assert_eq!(&got, want, "the returned result is the best summary's run");
        // Each summary equals a stand-alone run with that seed.
        for s in &s1 {
            let one = run(&b, &PipelineConfig { seed: s.seed, ..cfg.clone() }).expect("run");
            assert_eq!(&SeedSummary::of(s.seed, &one), s);
        }
    }

    #[test]
    fn single_seed_equals_plain_run() {
        let b = board();
        let cfg = PipelineConfig { seed: 7, ..PipelineConfig::default() };
        let (r, s) = best_of(&b, &cfg, &[]).expect("run");
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].seed, 7);
        let plain = run(&b, &cfg).expect("run");
        assert_eq!(r.edit.new_tracks.len(), plain.edit.new_tracks.len());
        assert_eq!(r.metrics.vias, plain.metrics.vias);
    }
}
