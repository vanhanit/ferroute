// SPDX-License-Identifier: AGPL-3.0-only
//! Per-net routing policy derived from `ferroute_board::policy`: which lattice layers a
//! net's tracks may use (and what they cost), how much congestion a critical net pays, and
//! how expensive its vias are.
//!
//! Critical nets (tier 0/1: pairs, clocks, high-speed, via-limited) pay half the present and
//! history congestion, so they claim their corridor first and everything else routes around
//! them; their vias cost three times as much (half of that for a pair, whose other half has to
//! follow every detour). Pour nets (tier 4) pay 20 % more. Every factor
//! is non-negative and independent of the iteration, so PathFinder's present factor and
//! history stay monotone (INV-COST-1).

use crate::grid::Grid;
use crate::search::Costs;
use ferroute_board::{Board, LayerId, NetId};
use ferroute_board::{pairs, policy};

/// Congestion weight of a routing tier.
#[must_use]
pub fn cong_scale(tier: u8) -> f32 {
    match tier {
        0 | 1 => 0.5,
        2 => 0.75,
        3 => 1.0,
        _ => 1.2,
    }
}

/// Planar cost multiplier of `net` on `layer` (infinity = forbidden for tracks). The policy's
/// plane rule applies to **inner** layers only: a pour on an outer layer is refilled around
/// the routes, so signals keep using it (an explicit `layers = [..]` rule stays authoritative).
#[must_use]
pub fn track_layer_factor(board: &Board, net: NetId, layer: LayerId) -> f32 {
    let f = policy::layer_cost_factor(board, net, layer);
    let outer = layer.0 == 0 || usize::from(layer.0) + 1 == board.layer_count().into();
    let explicit = board.policy.signal_layers.is_some()
        || board.nets.get(net.idx()).is_some_and(|n| n.constraints.layers.is_some());
    if f.is_infinite() && outer && !explicit {
        return 1.0;
    }
    f
}

/// `true` when tracks of `net` may use `layer` ([`track_layer_factor`] is finite).
#[must_use]
pub fn track_layer_allowed(board: &Board, net: NetId, layer: LayerId) -> bool {
    track_layer_factor(board, net, layer).is_finite()
}

/// Everything the router needs to know about one net beyond its class rules.
#[derive(Clone, Debug, PartialEq)]
pub struct NetPolicy {
    pub tier: u8,
    /// Per lattice layer; infinity = forbidden for tracks.
    pub layer_mul: Vec<f32>,
    pub cong_scale: f32,
    /// Costs after the criticality adjustment (vias of tier 0/1 nets cost 3x, those of pairs
    /// half of that).
    pub costs: Costs,
}

/// Policy of `net` on `grid`; `costs` are the net's costs from `search::net_costs`.
#[must_use]
pub fn net_policy(board: &Board, grid: &Grid, net: NetId, costs: Costs) -> NetPolicy {
    let tier = policy::criticality(board, net).tier;
    let layer_mul: Vec<f32> =
        grid.layers.iter().map(|&l| track_layer_factor(board, net, l)).collect();
    let mut costs = costs;
    let already = board.nets.get(net.idx()).is_some_and(|n| n.constraints.is_high_speed());
    if tier <= 1 && !already {
        costs.via *= 3.0;
    }
    // What one half of a pair is longer the other has to be made longer as well: length counts
    // twice there, against the same via.
    if pairs::pair_of(board, net).is_some() {
        costs.via /= 2.0;
    }
    // Unrestricted nets keep an empty table (the common fast path).
    let layer_mul = if layer_mul.iter().all(|&m| (m - 1.0).abs() < f32::EPSILON) {
        Vec::new()
    } else {
        layer_mul
    };
    NetPolicy { tier, layer_mul, cong_scale: cong_scale(tier), costs }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn critical_nets_pay_less_congestion_and_more_per_via() {
        assert!(cong_scale(0) < cong_scale(3));
        assert!((cong_scale(1) - 0.5).abs() < f32::EPSILON);
        assert!(cong_scale(4) > cong_scale(3));
        assert!((0..=255u8).all(|t| cong_scale(t) >= 0.0));
    }

    #[test]
    fn length_counts_twice_for_the_halves_of_a_pair() {
        use ferroute_board::builder::{BoardBuilder, mm};
        let mut b = BoardBuilder::new(mm(20), mm(10), 2);
        let (p, n) = (b.net("X1"), b.net("X2"));
        let mut board = b.build();
        let area = board.outline.outer.bbox().unwrap();
        let grid = Grid::covering(area, 500_000, vec![LayerId(0)]);
        let base =
            Costs { via: 12.0, bend45: 1.0, bend90: 2.0, via_turn: 1.0, kink: 1.0, pad_via: 0.0 };
        let mut via = |high_speed: bool, pair: bool| {
            board.nets[p.idx()].constraints.frequency_hz = high_speed.then_some(100_000_000);
            board.auto_pairs.clear();
            if pair {
                board.auto_pairs.push(pairs::DiffPair {
                    p,
                    n,
                    gap: 200_000,
                    width: None,
                    max_uncoupled: None,
                    skew_max: None,
                    route_uncoupled: false,
                    zdiff_mohm: None,
                });
            }
            let costs = crate::search::net_costs(&base, &board.nets[p.idx()].constraints);
            net_policy(&board, &grid, p, costs).costs.via
        };
        for (high_speed, pair, cost) in
            [(false, false, 12.0), (true, false, 36.0), (true, true, 18.0), (false, true, 18.0)]
        {
            assert!((via(high_speed, pair) - cost).abs() < 1e-4, "{high_speed} {pair}");
        }
    }
}
