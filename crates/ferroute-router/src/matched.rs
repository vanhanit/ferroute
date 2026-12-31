// SPDX-License-Identifier: AGPL-3.0-only
//! Match groups that meanders alone cannot even out.
//!
//! The shortest members of a group may have no room for the length they lack. Then the
//! other end has to give: the longest member is routed again, together with a few
//! neighbours that may be in its way, until it is shorter or nothing helps.

use crate::lns::{self, Accept, Accepted};
use crate::{RouteError, RouteOutcome, RouterConfig, default_pitch};
use ferroute_board::constraints::{MatchBy, match_groups};
use ferroute_board::{Board, NetId};
use ferroute_drc::rules::net_lengths;
use ferroute_geom::Coord;

/// Least gain of one re-route (nm).
const STEP: Coord = 500_000;
/// Nets routed again together: alone first, then with ever more neighbours.
const HOODS: [usize; 3] = [1, 4, 8];
/// Re-routes of one group's longest net at most.
const MAX_STEPS: usize = 8;

/// The longest member of length-matched group `group` and its length.
pub(crate) fn longest(board: &Board, group: usize) -> Option<(NetId, Coord)> {
    let lengths = net_lengths(board);
    let groups = match_groups(board);
    let nets = groups.get(group)?.nets.iter();
    nets.map(|&n| (n, lengths[n.idx()])).max_by_key(|&(n, l)| (l, std::cmp::Reverse(n)))
}

/// `out` (a routing of `board`) with shorter longest members in the match groups that spread
/// too far; `None` when no re-route helps. Completes no fewer connections. Groups matched by
/// delay are left alone.
///
/// # Errors
/// [`RouteError`] from the router.
pub fn shorten(
    board: &Board,
    cfg: &RouterConfig,
    out: &RouteOutcome,
) -> Result<Option<RouteOutcome>, RouteError> {
    let Some(gate) = lns::gate(board, &out.edit) else { return Ok(None) };
    let metrics = lns::measure(board, &out.edit, &out.failed);
    let mut cur = Accepted { out: out.clone(), metrics, gate };
    let pitch = if out.stats.pitch > 0 { out.stats.pitch } else { default_pitch(&board.rules) };
    let pads = board.pads_by_net();
    let mut changed = false;
    for (k, group) in match_groups(board).iter().enumerate() {
        if group.by != MatchBy::Length {
            continue;
        }
        for _ in 0..MAX_STEPS {
            let mut after = board.clone();
            after.apply(&cur.out.edit);
            let Some((net, length)) = longest(&after, k) else { break };
            if group.spread(&net_lengths(&after), &[]) <= group.skew_max || cfg.deadline.expired() {
                break;
            }
            // The halves of a coupled pair stay as they are.
            if lns::coupled_free(board, &cur.out, &[net]).is_empty() {
                break;
            }
            let Some(region) = lns::corridor(board, &pads, net, 2 * pitch) else { break };
            let boxes = lns::copper_boxes(&cur.out.edit);
            let mode = Accept::Shorter { group: k, below: length - STEP };
            let mut next = None;
            for size in HOODS {
                let hood = lns::neighbourhood(net, region, lns::centre(region), &boxes, size);
                let mut tries = vec![hood.clone()];
                tries
                    .extend(lns::orders(board, &cur.out, &hood).into_iter().filter(|o| *o != hood));
                next = lns::replan_with(board, cfg, &cur, &hood, &tries, mode, None)?;
                if next.is_some() || hood.len() < size {
                    break;
                }
            }
            let Some(better) = next else { break };
            (cur, changed) = (better, true);
        }
    }
    if !changed {
        return Ok(None);
    }
    lns::refresh_stats(board, &mut cur.out, &cur.metrics);
    Ok(Some(cur.out))
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{LayerId, Origin, Track};

    /// A 30 mm link that takes a 12 mm deep detour, matched with a straight 30 mm one.
    #[test]
    fn the_longest_member_of_a_group_is_routed_shorter() {
        let mut b = BoardBuilder::new(mm(50), mm(30), 2);
        let (p, n) = (b.net("A"), b.net("B"));
        for (y, net, parts) in [(50, p, ["R1", "R2"]), (250, n, ["R3", "R4"])] {
            b.smd2(parts[0], pt10(80, y), 0.0, NetId::NONE, net);
            b.smd2(parts[1], pt10(396, y), 0.0, net, NetId::NONE);
        }
        let mut board = b.build();
        for id in [p, n] {
            let c = &mut board.nets[id.idx()].constraints;
            c.match_group = Some("m".into());
            c.skew_max = Some(mm(2));
        }
        let cfg = RouterConfig { accel: crate::Accel::Cpu, ..RouterConfig::default() };
        let straight = crate::route(&board, &cfg).unwrap();
        assert!(shorten(&board, &cfg, &straight).unwrap().is_none(), "nothing to do");
        let mut long = straight;
        long.edit.new_tracks.retain(|t| t.net != p);
        let (a, z) = (pt10(88, 50), pt10(388, 50));
        let (c, d) = (pt10(88, 170), pt10(388, 170));
        for (start, end) in [(a, c), (c, d), (d, z)] {
            let width = board.rules.class_of(&board, p).track_width;
            let layer = LayerId(0);
            let t =
                Track { start, end, width, layer, net: p, locked: false, origin: Origin::Routed };
            long.edit.new_tracks.push(t);
        }
        let out = shorten(&board, &cfg, &long).unwrap().expect("shorter");
        let mut after = board.clone();
        after.apply(&out.edit);
        let l = net_lengths(&after);
        assert!((l[p.idx()] - l[n.idx()]).abs() <= mm(2), "{l:?}");
        assert!(ferroute_drc::check(&after, &ferroute_drc::DrcConfig::default()).is_clean());
        assert_eq!(crate::tune::shortfall(&board, &out.edit).0, 0);
    }
}
