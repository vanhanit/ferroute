// SPDX-License-Identifier: AGPL-3.0-only
//! The finished board has no trace that ends in nothing ([`ferroute_router::ends`]): the
//! changes that takes, as far as the oracle accepts them.

use super::{PipelineResult, grown_nets, missing_per_net, refilled_zones};
use ferroute_board::{Board, BoardEdit, NetId};
use ferroute_drc::quality::{LooseKind, loose_ends};
use ferroute_drc::{DrcConfig, DrcReport, ItemRef, ViolationKind, check};
use ferroute_router::deadline::Deadline;
use ferroute_router::ends::{Change, settle};
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

/// Boards checked at most to find the changes that can be made.
const MAX_CHECKS: usize = 32;
/// Once the time is up: this many, and more only while they have taken no longer than this.
const LATE_CHECKS: usize = 10;
const LATE: Duration = Duration::from_secs(15);

/// Whether another board may be checked after `checks` of them, which took `spent`.
const fn may_check(checks: usize, spent: Duration, late: bool) -> bool {
    checks < MAX_CHECKS && (!late || checks < LATE_CHECKS || spent.as_nanos() < LATE.as_nanos())
}

/// Settles the loose ends of the run's copper: all of them, or else those that the oracle
/// accepts, without what it blames, or by halves (with fewer tries once `deadline` has expired).
/// KiCad cuts the pours again, so no connection may hang on copper that only today's fills make
/// superfluous.
pub(super) fn settle_ends(res: &mut PipelineResult, deadline: &Deadline) {
    let (b, e) = (&res.board_after, &res.edit);
    let [t0, v0] = [b.tracks.len() - e.new_tracks.len(), b.vias.len() - e.new_vias.len()];
    if b.tracks[t0..] != e.new_tracks || b.vias[v0..] != e.new_vias {
        return;
    }
    let changes = settle(b, t0, v0);
    let found = changes.len();
    let mut gate = Gate { refilled: refilled_zones(res), once_cut: None };
    let mut done: Vec<Change> = Vec::new();
    let mut checks = 0;
    let began = Instant::now();
    for first in by_need(b, changes) {
        let mut open: Vec<Vec<Change>> = vec![first];
        while let Some(group) = open.pop() {
            if group.is_empty() || !may_check(checks, began.elapsed(), deadline.expired()) {
                continue;
            }
            checks += 1;
            let size = group.len();
            let all: Vec<Change> = done.iter().chain(&group).cloned().collect();
            let next = with_changes(res, [t0, v0], &all);
            let drc = check(&next.0, &DrcConfig::default());
            let nets = gate.worse_nets(res, &next.0, &drc);
            if nets.is_empty() && fewer_faults(res, &drc) {
                done = all;
                continue;
            }
            let blamed = blamed(res, &group, &nets, &drc, next.0.tracks.len());
            let of = |bad: bool| -> Vec<Change> {
                let marked = group.iter().zip(&blamed).filter(|&(_, &b)| b == bad);
                marked.map(|(c, _)| c.clone()).filter(|c| !relieves(res, c, &drc)).collect()
            };
            let (bad, good) = (of(true), of(false));
            // What is to blame gets its tries last.
            if bad.is_empty() || good.is_empty() {
                let one = [bad, good].concat();
                if one.len() < size || one.len() > 1 {
                    let (a, b) = one.split_at(if one.len() < size { 0 } else { one.len() / 2 });
                    open.extend([a.to_vec(), b.to_vec()]);
                }
            } else {
                open.insert(0, bad);
                open.push(good);
            }
        }
    }
    tracing::debug!(done = done.len(), of = found, checks, "loose ends");
    if done.is_empty() {
        return;
    }
    let (board, edit) = with_changes(res, [t0, v0], &done);
    let nm = |e: &BoardEdit| e.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>();
    let (more, vias) = (nm(&edit) - nm(&res.edit), res.edit.new_vias.len() - edit.new_vias.len());
    res.route.wirelength_nm = (res.route.wirelength_nm + more).max(0.0);
    res.metrics.wirelength_mm = (res.metrics.wirelength_mm + more / 1e6).max(0.0);
    res.route.vias = res.route.vias.saturating_sub(vias);
    res.metrics.vias = res.metrics.vias.saturating_sub(vias);
    res.drc = check(&board, &DrcConfig::default());
    res.constraint_issues = ferroute_drc::rules::check_constraints(&board);
    res.metrics.total_violations = res.drc.violations.len();
    res.metrics.constraint_issues = res.constraint_issues.len();
    (res.board_after, res.edit) = (board, edit);
}

/// `changes` of nets without a pour, which nothing else hangs on, then those for other ends in
/// the open, which everybody sees, and then those for ends inside a pour.
fn by_need(board: &Board, changes: Vec<Change>) -> [Vec<Change>; 3] {
    let ends = loose_ends(board);
    let bare: Vec<ItemRef> =
        ends.iter().filter(|e| e.kind != LooseKind::InPour).map(|e| e.item).collect();
    let pours: BTreeSet<NetId> = board.zones.iter().map(|z| z.net).collect();
    let mut out = [const { Vec::new() }; 3];
    for c in changes {
        let tracks = c.gone.iter().map(|&k| board.tracks[k].net);
        let mut nets = tracks.chain(c.gone_vias.iter().map(|&k| board.vias[k].net));
        let gone = |i: &ItemRef| match *i {
            ItemRef::Track(k) => c.gone.contains(&(k as usize)),
            ItemRef::Via(k) => c.gone_vias.contains(&(k as usize)),
            _ => false,
        };
        let group = match (nets.any(|n| pours.contains(&n)), bare.iter().any(gone)) {
            (false, _) => 0,
            (true, true) => 1,
            (true, false) => 2,
        };
        out[group].push(c);
    }
    out
}

/// Which of `changes`, the last ones made on a board of `tracks` tracks, `drc` finds at fault: a
/// new trace in breach of a rule, or a net of `worse`.
fn blamed(
    res: &PipelineResult,
    changes: &[Change],
    worse: &BTreeSet<NetId>,
    drc: &DrcReport,
    tracks: usize,
) -> Vec<bool> {
    let mut at = tracks - changes.iter().map(|c| c.new.len()).sum::<usize>();
    let faults: BTreeSet<usize> = (drc.violations.iter())
        .filter(|v| v.introduced)
        .flat_map(|v| std::iter::once(v.a).chain(v.b))
        .filter_map(|i| if let ItemRef::Track(k) = i { Some(k as usize) } else { None })
        .collect();
    let b = &res.board_after;
    let mut out = Vec::with_capacity(changes.len());
    for c in changes {
        let own = at..at + c.new.len();
        at = own.end;
        let nets = c.gone.iter().map(|&k| b.tracks[k].net);
        let mut nets = nets.chain(c.gone_vias.iter().map(|&k| b.vias[k].net));
        out.push(nets.any(|n| worse.contains(&n)) || faults.range(own).next().is_some());
    }
    out
}

/// Whether `change` takes a trace away that is a spoke of a pad which starves without it.
fn relieves(res: &PipelineResult, change: &Change, without: &DrcReport) -> bool {
    let starved = without.violations.iter().filter(|v| v.kind == ViolationKind::StarvedThermal);
    let pads = starved.filter_map(|v| match v.a {
        ItemRef::Pad(p) => Some((res.board_after.pad(p).net, res.board_after.pad_hull(p))),
        _ => None,
    });
    let pads: Vec<_> = pads.collect();
    change.gone.iter().map(|&k| &res.board_after.tracks[k]).any(|t| {
        pads.iter().any(|(net, pad)| *net == t.net && pad.clearance_violated(&t.hull(), 0))
    })
}

/// The result's board and edit with `changes`; the run's tracks and vias start at `first`.
fn with_changes(res: &PipelineResult, first: [usize; 2], changes: &[Change]) -> (Board, BoardEdit) {
    let gone = |of: fn(&Change) -> &[usize], first: usize| -> BTreeSet<usize> {
        changes.iter().flat_map(of).map(|k| k - first).collect()
    };
    let (tracks, vias) = (gone(|c| &c.gone, first[0]), gone(|c| &c.gone_vias, first[1]));
    fn left<T: Clone>(of: &[T], gone: &BTreeSet<usize>) -> Vec<T> {
        of.iter().enumerate().filter(|(k, _)| !gone.contains(k)).map(|(_, x)| x.clone()).collect()
    }
    let mut edit = res.edit.clone();
    edit.new_tracks = left(&edit.new_tracks, &tracks);
    edit.new_tracks.extend(changes.iter().flat_map(|c| c.new.iter().cloned()));
    edit.new_vias = left(&edit.new_vias, &vias);
    let mut board = res.board_after.clone();
    board.tracks.truncate(first[0]);
    board.tracks.extend_from_slice(&edit.new_tracks);
    board.vias.truncate(first[1]);
    board.vias.extend_from_slice(&edit.new_vias);
    (board, edit)
}

struct Gate {
    refilled: Vec<bool>,
    /// Open connections of the result once its pours are cut again.
    once_cut: Option<BTreeMap<NetId, usize>>,
}

/// Whether `drc` finds no more at fault than there was in the result.
fn fewer_faults(res: &PipelineResult, drc: &DrcReport) -> bool {
    drc.introduced().count() <= res.metrics.introduced_violations
        && drc.violations.len() <= res.metrics.total_violations
}

impl Gate {
    /// Nets of `next` that are less connected than in the result, now or with their pours cut
    /// again, or break a rule of theirs that they kept.
    fn worse_nets(
        &mut self,
        res: &PipelineResult,
        next: &Board,
        drc: &DrcReport,
    ) -> BTreeSet<NetId> {
        let [was, now] = [&res.drc, drc].map(|d| missing_per_net(&d.connectivity));
        let mut nets: BTreeSet<NetId> = grown_nets(&was, &now).into_iter().collect();
        let issues = |of: &[ferroute_drc::rules::ConstraintIssue]| {
            let mut n: BTreeMap<NetId, usize> = BTreeMap::new();
            of.iter().for_each(|i| *n.entry(i.net).or_default() += 1);
            n
        };
        let rules = ferroute_drc::rules::check_constraints(next);
        nets.extend(grown_nets(&issues(&res.constraint_issues), &issues(&rules)));
        nets.extend(self.parted_once_cut(res, next));
        nets
    }

    fn parted_once_cut(&mut self, res: &PipelineResult, next: &Board) -> Vec<NetId> {
        if !self.refilled.contains(&true) {
            return Vec::new();
        }
        let open = |b: &Board| {
            let mut b = b.clone();
            for (z, &r) in b.zones.iter_mut().zip(&self.refilled) {
                z.yields = r;
            }
            let zone_fills = ferroute_drc::fill::fill_zones(&b).fills;
            b.apply(&BoardEdit { zone_fills, ..BoardEdit::default() });
            let items = ferroute_drc::copper_items(&b);
            missing_per_net(&ferroute_drc::connectivity::analyse(&b, &items))
        };
        let was = self.once_cut.take().unwrap_or_else(|| open(&res.board_after));
        let nets = grown_nets(&was, &open(next));
        self.once_cut = Some(was);
        nets
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{PipelineConfig, run};
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{
        IslandRemoval, LayerId, LayerSet, Origin, PadConnection, Track, Zone, ZoneFill,
    };
    use ferroute_geom::{Point, Polygon, Rect};

    fn track(net: NetId, from: Point, to: Point) -> Track {
        Track {
            start: from,
            end: to,
            width: 200_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        }
    }

    /// Two nets between two headers, and a ground pour on the back.
    fn routed() -> (PipelineResult, [NetId; 3]) {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let nets = ["GND", "A", "B"].map(|n| b.net(n));
        b.header("J1", pt10(50, 60), 0.0, &nets);
        b.header("J2", pt10(250, 60), 0.0, &nets);
        let mut board = b.build();
        board.zones.push(Zone {
            net: nets[0],
            layers: LayerSet::single(LayerId(1)),
            outline: Polygon::from_rect(Rect::new(pt10(5, 5), pt10(295, 195))),
            name: String::new(),
            cutouts: Vec::new(),
            fills: Vec::new(),
            clearance: 200_000,
            min_thickness: 200_000,
            priority: 0,
            pad_connection: PadConnection::ThermalRelief,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::Always,
            yields: false,
            fixed: false,
        });
        let res = run(&board, &PipelineConfig::default()).expect("routes");
        assert_eq!((res.metrics.connections_missing, loose_ends(&res.board_after)), (0, vec![]));
        (res, nets)
    }

    fn add(res: &mut PipelineResult, tracks: &[Track]) {
        res.board_after.tracks.extend_from_slice(tracks);
        res.edit.new_tracks.extend_from_slice(tracks);
        res.metrics.wirelength_mm += tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() / 1e6;
    }

    /// Once the time is up a big board gets few checks, but a quick one all it needs.
    #[test]
    fn late_checks_go_on_while_they_are_quick() {
        let after = |checks, secs, late| may_check(checks, Duration::from_secs(secs), late);
        assert!(after(31, 600, false) && !after(32, 0, false));
        assert!(after(9, 600, true) && !after(10, 600, true));
        assert!(after(31, 3, true) && !after(32, 3, true));
    }

    /// First stray traces of nets without a pour, whose changes nothing else hangs on, then
    /// others in the open, and then those that end in their pour.
    #[test]
    fn ends_in_the_open_come_first() {
        let (mut res, [gnd, a, _]) = routed();
        let first = [res.board_after.tracks.len(), res.board_after.vias.len()];
        let back = Track { layer: LayerId(1), ..track(gnd, pt10(50, 60), pt10(50, 160)) };
        let stray = [(gnd, 180), (a, 160)].map(|(n, y)| track(n, pt10(80, y), pt10(110, y)));
        add(&mut res, &[&[back], &stray[..]].concat());
        let pour = &mut res.board_after.zones[0];
        pour.fills = vec![ZoneFill { layer: LayerId(1), polys: vec![pour.outline.clone()] }];
        let changes = settle(&res.board_after, first[0], first[1]);
        let gone = by_need(&res.board_after, changes)
            .map(|c| c.iter().flat_map(|c| c.gone.clone()).collect::<Vec<_>>());
        assert_eq!(gone, [2, 1, 0].map(|k| vec![first[0] + k]));
    }

    #[test]
    fn stray_copper_leaves_the_finished_board() {
        let (mut res, [_, a, _]) = routed();
        let (was, before) = (res.board_after.clone(), res.metrics.wirelength_mm);
        let pad =
            was.pads.iter().find(|p| p.net == a).map(|p| p.position(was.footprints[0].placement));
        let (from, to) = (pad.unwrap(), pt10(50, 160));
        add(&mut res, &[track(a, from, to), track(a, to, pt10(80, 160))]);
        assert_eq!(loose_ends(&res.board_after).len(), 1);
        settle_ends(&mut res, &Deadline::default());
        assert_eq!((res.board_after.tracks, res.edit.new_tracks), (was.tracks.clone(), was.tracks));
        assert!((res.metrics.wirelength_mm - before).abs() < 1e-6);
    }
}
