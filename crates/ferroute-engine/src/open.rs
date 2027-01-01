// SPDX-License-Identifier: AGPL-3.0-only
//! Finishing a routed board ([`PipelineConfig::only_open`]).
//!
//! An ordinary run treats the copper on the board as fixed, so on a nearly finished board
//! the last connections stay open: what blocks them may not move. Here the open connections
//! are first routed round everything; then the window re-routes
//! ([`ferroute_router::window`]) start from the board's own unlocked copper as if it had
//! just been routed, and rip and re-route the few nets beside each connection that is left.
//! Only nets whose copper a window changed are taken off the board (INV-EDIT-1: the caller
//! asked for it), and only if more connections are complete in the end.
//!
//! An ordinary run of a large board with pours goes the same way ([`pours_first`]), but only
//! copper of its own moves: many ground and power connections that are open after the
//! routing are closed by the pours and their stitching, and need no window.
//!
//! Fixed as ever: locked copper, parts, differential pairs, nets with length rules, and nets
//! whose copper already breaks a rule (the oracle would blame the run for it).

use super::{
    BIG_BOARD_CONNECTIONS, BoardEdit, LARGE_BOARD_CONNECTIONS, PipelineConfig, PipelineResult,
    RemovedItems, RouteError, RouterConfig, connections, finish, guard_pipelines, pass_key,
    run_passes, run_unrepaired,
};
use ferroute_board::constraints::{match_groups, use_least_sizes};
use ferroute_board::{ArcTrack, Board, NetId, Origin, Track, Via};
use ferroute_drc::{DrcConfig, ItemRef};
use ferroute_router::Core;
use std::collections::BTreeSet;

/// Copper of some nets.
#[derive(Clone, Debug, Default, PartialEq)]
struct Copper {
    tracks: Vec<Track>,
    arcs: Vec<ArcTrack>,
    vias: Vec<Via>,
}

impl Copper {
    fn of_edit(e: &BoardEdit) -> Self {
        Self { tracks: e.new_tracks.clone(), arcs: e.new_arcs.clone(), vias: e.new_vias.clone() }
    }

    /// The items `removed` names on `board`, as copper of this run.
    fn of_removed(board: &Board, removed: &RemovedItems) -> Self {
        let origin = Origin::Routed;
        let tracks =
            removed.tracks.iter().map(|t| Track { origin, ..board.tracks[t.idx()].clone() });
        let arcs =
            removed.arcs.iter().map(|&a| ArcTrack { origin, ..board.arcs[a as usize].clone() });
        let vias = removed.vias.iter().map(|v| Via { origin, ..board.vias[v.idx()].clone() });
        Self { tracks: tracks.collect(), arcs: arcs.collect(), vias: vias.collect() }
    }

    fn extend(&mut self, o: Self) {
        self.tracks.extend(o.tracks);
        self.arcs.extend(o.arcs);
        self.vias.extend(o.vias);
    }

    fn only(&self, net: impl Fn(NetId) -> bool) -> Self {
        Self {
            tracks: self.tracks.iter().filter(|t| net(t.net)).cloned().collect(),
            arcs: self.arcs.iter().filter(|a| net(a.net)).cloned().collect(),
            vias: self.vias.iter().filter(|v| net(v.net)).cloned().collect(),
        }
    }

    fn into_edit(self) -> BoardEdit {
        BoardEdit {
            new_tracks: self.tracks,
            new_arcs: self.arcs,
            new_vias: self.vias,
            ..BoardEdit::default()
        }
    }

    /// Adds it to `board` as copper that was there before: the router steers round that only.
    fn stand_on(&self, board: &mut Board) {
        let origin = Origin::Existing;
        board.tracks.extend(self.tracks.iter().map(|t| Track { origin, ..t.clone() }));
        board.arcs.extend(self.arcs.iter().map(|a| ArcTrack { origin, ..a.clone() }));
        board.vias.extend(self.vias.iter().map(|v| Via { origin, ..v.clone() }));
    }

    fn nets(&self) -> BTreeSet<NetId> {
        let tracks = self.tracks.iter().map(|t| t.net);
        tracks
            .chain(self.arcs.iter().map(|a| a.net))
            .chain(self.vias.iter().map(|v| v.net))
            .collect()
    }
}

/// Nets whose copper no window may touch. Where the board's own copper may move, that
/// includes nets of which some is in breach of a rule: put back, it would count as a new
/// fault. Locked copper never moves, so its faults hold nothing else. A net that only may not
/// be too long can be shortened.
fn fixed_nets(board: &Board, old: OldCopper, work: Work) -> BTreeSet<NetId> {
    let pairs = ferroute_board::autopair::all_pairs(board).flat_map(|p| [p.p, p.n]);
    let groups = match_groups(board).into_iter().flat_map(|g| g.nets);
    let ruled = board.net_ids().filter(|n| {
        let c = &board.nets[n.idx()].constraints;
        c.length_min.is_some() || (c.length_max.is_some() && work != Work::Shorten)
    });
    let mut fixed: BTreeSet<NetId> = pairs.chain(groups).chain(ruled).collect();
    if old == OldCopper::Stays {
        return fixed;
    }
    // As the oracle sees the board as it is.
    let cfg = DrcConfig { courtyards: false, connectivity: false, ..DrcConfig::default() };
    for v in ferroute_drc::check(board, &cfg).violations {
        for item in std::iter::once(v.a).chain(v.b) {
            fixed.extend(match item {
                ItemRef::Track(i) => {
                    board.tracks.get(i as usize).filter(|t| !t.locked).map(|t| t.net)
                }
                ItemRef::Arc(i) => board.arcs.get(i as usize).filter(|t| !t.locked).map(|t| t.net),
                ItemRef::Via(i) => board.vias.get(i as usize).filter(|t| !t.locked).map(|t| t.net),
                _ => None,
            });
        }
    }
    fixed
}

/// Whether the windows may move the copper that was on the board before.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum OldCopper {
    Moves,
    Stays,
}

/// An ordinary run with the window re-routes after the pours, see the module docs.
pub(super) fn pours_first(
    board: &Board,
    cfg: &PipelineConfig,
) -> Result<PipelineResult, RouteError> {
    let res = windows_last(board, cfg, OldCopper::Stays)?;
    windows_again(board, cfg, OldCopper::Stays, res, MAX_WINDOW_STAGES - 1)
}

/// The last stage of an ordinary run of a large board: shorter trees for its nets, and then
/// another try at what is open, since they leave room.
pub(super) fn shorter(
    board: &Board,
    cfg: &PipelineConfig,
    res: PipelineResult,
) -> Result<PipelineResult, RouteError> {
    if cfg.router.deadline.wraps_up() {
        return Ok(res);
    }
    let before = res.route.quality_cost_um();
    let res = rework(board, cfg, OldCopper::Stays, res, Work::Shorten)?;
    if res.route.quality_cost_um() == before {
        return Ok(res);
    }
    windows_again(board, cfg, OldCopper::Stays, res, MAX_WINDOW_STAGES)
}

/// The window stages of an ordinary run whose routing left them for after the pours, or whose
/// pours leave connections open.
pub(super) fn windows_after(
    board: &Board,
    cfg: &PipelineConfig,
    res: PipelineResult,
) -> Result<PipelineResult, RouteError> {
    windows_again(board, cfg, OldCopper::Stays, res, MAX_WINDOW_STAGES)
}

/// Up to `stages` window stages from the finished board `res`.
fn windows_again(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
    mut res: PipelineResult,
    stages: usize,
) -> Result<PipelineResult, RouteError> {
    res = with_least_sizes(board, cfg, old, res)?;
    // Finishing cuts the pours round the new tracks, and that can leave a pad or an island of
    // them open again: the windows go on from the finished board while that closes anything.
    // Short stages first; once one gains nothing, up to `stages` patient ones.
    let mut patience = Patience::first(board);
    let mut patient = 0;
    while patient < stages {
        let open = res.metrics.connections_missing;
        if open == 0 || cfg.router.deadline.wraps_up() {
            break;
        }
        patient += usize::from(patience == Patience::Full);
        res = reroute_open(board, cfg, old, res, patience)?;
        if res.metrics.connections_missing >= open {
            if patience == Patience::Full {
                break;
            }
            patience = Patience::Full;
        }
    }
    Ok(res)
}

/// Window stages of an ordinary run, each with its finishing.
const MAX_WINDOW_STAGES: usize = 4;

/// What the run leaves open in the end: window searches with [`detours`], and on a board
/// without window stages of its own so far, ordinary ones in turn with them, as long as those
/// close something. What one of them cannot close, the other may once the copper has changed.
pub(super) fn last_windows(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
    mut res: PipelineResult,
) -> Result<PipelineResult, RouteError> {
    let mut local = cfg.clone();
    local.router.lns.window_local = true;
    loop {
        res = detours(board, cfg, old, res)?;
        let open = res.metrics.connections_missing;
        if open == 0 || connections(board) > LARGE_BOARD_CONNECTIONS {
            return Ok(res);
        }
        res = windows_again(board, &local, old, res, MAX_WINDOW_STAGES)?;
        if res.metrics.connections_missing >= open {
            return Ok(res);
        }
    }
}

/// The last few connections `res` leaves open, by window searches with detours
/// ([`ferroute_router::lns::LnsConfig::window_detours`]): slow, so only for a few.
fn detours(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
    mut res: PipelineResult,
) -> Result<PipelineResult, RouteError> {
    let mut cfg = cfg.clone();
    cfg.router.lns.window_local = true;
    cfg.router.lns.window_detours = DETOURS;
    for _ in 0..MAX_WINDOW_STAGES {
        let open = res.metrics.connections_missing;
        if open == 0 || open > DETOUR_CONNECTIONS || cfg.router.deadline.wraps_up() {
            break;
        }
        res = reroute_open(board, &cfg, old, res, Patience::Full)?;
        if res.metrics.connections_missing >= open {
            break;
        }
    }
    Ok(res)
}

/// Window searches for what `res` leaves open, with the nets of those connections at the least
/// sizes the board allows ([`PipelineConfig::board_minimums`]).
pub(super) fn with_least_sizes(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
    mut res: PipelineResult,
) -> Result<PipelineResult, RouteError> {
    if !cfg.board_minimums || cfg.router.deadline.wraps_up() {
        return Ok(res);
    }
    let open: BTreeSet<NetId> = res.drc.connectivity.unconnected.iter().map(|u| u.net).collect();
    let Some(staged) = res.staged.as_mut().filter(|_| !open.is_empty()) else { return Ok(res) };
    // Nets that have them already changed nothing, and get no second search.
    let were = use_least_sizes(&mut staged.policy_board, &open);
    if were.is_empty() {
        return Ok(res);
    }
    use_least_sizes(&mut staged.best.placed, &open);
    staged.full_sizes.extend(were);
    let mut cfg = cfg.clone();
    cfg.router.lns.window_local = true;
    let res = reroute_open(board, &cfg, old, res, Patience::Full)?;
    detours(board, &cfg, old, res)
}

/// Moves of a window search with detours without a gain, and the most connections that may
/// be open for it.
const DETOURS: u32 = 30;
const DETOUR_CONNECTIONS: usize = 8;

/// Routes the open connections of `board`, see the module docs.
pub(super) fn finish_open(
    board: &Board,
    cfg: &PipelineConfig,
) -> Result<PipelineResult, RouteError> {
    let mut cfg = if cfg.router.core == Core::Topo { guard_pipelines(cfg).1 } else { cfg.clone() };
    cfg.nudge = None;
    cfg.spread = false;
    cfg.router.lns.window_local = true;
    let res = windows_last(board, &cfg, OldCopper::Moves)?;
    let res = last_windows(board, &cfg, OldCopper::Moves, res)?;
    let res = with_least_sizes(board, &cfg, OldCopper::Moves, res)?;
    if cfg.shorten_old {
        return rework(board, &cfg, OldCopper::Moves, res, Work::Shorten);
    }
    Ok(res)
}

fn windows_last(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
) -> Result<PipelineResult, RouteError> {
    // Round the copper there is; the windows come afterwards, with it.
    let mut first = cfg.clone();
    first.router.lns.window_rounds = 0;
    // A net in conflict keeps the connections that fit: the windows only need the rest.
    first.router.keep_branches = old == OldCopper::Stays;
    let around = match old {
        OldCopper::Moves => run_passes(board, &first)?,
        OldCopper::Stays => run_unrepaired(board, &first)?,
    };
    let patience = match old {
        OldCopper::Moves => Patience::Full,
        OldCopper::Stays => Patience::first(board),
    };
    reroute_open(board, cfg, old, around, patience)
}

/// How long a window stage goes on without a gain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Patience {
    /// Until a quarter of the open connections had their windows in vain: the pours are cut
    /// again soon, which may split them, and the next stage sees that.
    Short,
    /// Until all of them had.
    Full,
}

impl Patience {
    /// Short stages first on big boards.
    fn first(board: &Board) -> Self {
        if connections(board) > BIG_BOARD_CONNECTIONS { Self::Short } else { Self::Full }
    }

    /// Connections in a row that may fail, of `open` ones.
    fn of(self, open: u32) -> u32 {
        match self {
            Self::Short => open.div_ceil(4),
            Self::Full => open,
        }
    }
}

/// What to do with a finished board.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Work {
    /// Close open connections.
    Open(Patience),
    /// Shorten what is there.
    Shorten,
}

/// The windows for what `around` leaves open, and the finishing stage after them.
fn reroute_open(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
    around: PipelineResult,
    patience: Patience,
) -> Result<PipelineResult, RouteError> {
    if around.metrics.connections_missing == 0 {
        return Ok(around);
    }
    rework(board, cfg, old, around, Work::Open(patience))
}

/// `work` on `around`, and the finishing stage after it. Returns `around` unless that is
/// better.
fn rework(
    board: &Board,
    cfg: &PipelineConfig,
    old: OldCopper,
    around: PipelineResult,
    work: Work,
) -> Result<PipelineResult, RouteError> {
    let open: BTreeSet<NetId> = around.drc.connectivity.unconnected.iter().map(|u| u.net).collect();
    let missing = around.metrics.connections_missing;
    let Some(staged) = around.staged.clone() else { return Ok(around) };
    // Which nets a pass routed differs here: their copper is weighed on the finished board.
    let key = |r: &PipelineResult| {
        let (critical, open, new, split, rules, cost) = pass_key(r);
        let whole = || ferroute_router::lns::cost_of(&r.board_after);
        (critical, open, new, split, rules, if work == Work::Shorten { whole() } else { cost })
    };
    let policy = &staged.best.placed;
    let fixed = fixed_nets(policy, old, work);
    let new = Copper::of_edit(&around.edit);
    // Lengths are tuned by now: nets with such rules keep what this run gave them.
    let (loose, held) = match old {
        OldCopper::Moves => {
            (RemovedItems::of_nets(policy, |n| !fixed.contains(&n)), Copper::default())
        }
        OldCopper::Stays => (RemovedItems::default(), new.only(|n| fixed.contains(&n))),
    };
    let mut base = loose.taken_from(policy);
    // The pours as the first pass left them tell which pads they join.
    for (z, now) in base.zones.iter_mut().zip(&around.board_after.zones) {
        z.fills.clone_from(&now.fills);
    }
    held.stand_on(&mut base);
    let mut before = Copper::of_removed(policy, &loose);
    before.extend(match old {
        OldCopper::Moves => new.clone(),
        OldCopper::Stays => new.only(|n| !fixed.contains(&n)),
    });
    let mut out = staged.best.out.clone();
    out.edit = before.clone().into_edit();
    out.failed = open.into_iter().collect();
    // Every open connection gets its windows.
    let n = u32::try_from(missing).unwrap_or(u32::MAX);
    let mut router = RouterConfig { seed: cfg.seed, ..cfg.router.clone() };
    if let Work::Open(patience) = work {
        router.lns.window_patience = router.lns.window_patience.max(patience.of(n));
        router.deadline = router.deadline.half();
    }
    router.lns.window_rounds = router.lns.window_rounds.max(n.saturating_mul(4));
    let out = match work {
        Work::Open(_) => {
            let out = ferroute_router::window::improve_windows(&base, &router, out)?;
            ferroute_router::lns::add_branches_on_raster(&base, &router, out)?
        }
        Work::Shorten => {
            // The statistics are those of the first pass.
            ferroute_router::lns::recount(&base, &mut out);
            ferroute_router::shorten::shorten(&base, &router, out)?
        }
    };
    let after = Copper::of_edit(&out.edit);
    let changed: BTreeSet<NetId> = before
        .nets()
        .union(&after.nets())
        .copied()
        .filter(|&n| before.only(|m| m == n) != after.only(|m| m == n))
        .collect();
    tracing::info!(open = missing, rerouted = changed.len(), "finish: windows done");
    if changed.is_empty() {
        return Ok(around);
    }
    if old == OldCopper::Stays {
        let mut s = (*staged).clone();
        let mut own = after;
        own.extend(held);
        s.best.out = out;
        s.best.out.edit = own.into_edit();
        ferroute_router::lns::recount(&s.best.placed, &mut s.best.out);
        let res = finish(s)?;
        return Ok(if key(&res) < key(&around) { res } else { around });
    }
    // The finishing stage sees the board without the old copper of those nets alone.
    let removed = RemovedItems::of_nets(policy, |n| changed.contains(&n));
    let mut s = (*staged).clone();
    s.policy_board = removed.taken_from(policy);
    s.best.placed = s.policy_board.clone();
    s.best.out = out;
    s.best.out.edit = after.only(|n| changed.contains(&n)).into_edit();
    let kept = new.only(|n| !changed.contains(&n));
    s.best.out.edit.new_tracks.extend(kept.tracks);
    s.best.out.edit.new_arcs.extend(kept.arcs);
    s.best.out.edit.new_vias.extend(kept.vias);
    ferroute_router::lns::recount(&s.policy_board, &mut s.best.out);
    let mut res = finish(s)?;
    if key(&res) >= key(&around) {
        return Ok(around);
    }
    let closed = missing.saturating_sub(res.metrics.connections_missing);
    if closed > 0 {
        let names: Vec<&str> = changed.iter().map(|n| board.nets[n.idx()].name.as_str()).collect();
        res.rule_notes.push(format!(
            "{closed} more connection(s) closed by routing these nets again: {}",
            names.join(", ")
        ));
    }
    keep_unchanged(board, &mut res, removed);
    Ok(res)
}

/// Copper that comes back exactly as it was stays on the board instead: `res` then removes and
/// adds only what differs.
fn keep_unchanged(board: &Board, res: &mut PipelineResult, removed: RemovedItems) {
    fn split<T: Clone, I: Copy>(
        ids: Vec<I>,
        old: impl Fn(I) -> T,
        new: &mut Vec<T>,
        stay: &mut Vec<T>,
        same: impl Fn(&T, &T) -> bool,
    ) -> Vec<I> {
        ids.into_iter()
            .filter(|&i| {
                let o = old(i);
                let Some(k) = new.iter().position(|n| same(n, &o)) else { return true };
                stay.push(new.remove(k));
                false
            })
            .collect()
    }
    let origin = Origin::Routed;
    let (edit, on) = (&mut res.edit, &mut res.policy_board);
    let (mut tracks, mut arcs, mut vias) = (Vec::new(), Vec::new(), Vec::new());
    let track = |i: ferroute_board::TrackId| Track { origin, ..board.tracks[i.idx()].clone() };
    let arc = |i: u32| ArcTrack { origin, ..board.arcs[i as usize].clone() };
    let via = |i: ferroute_board::ViaId| Via { origin, ..board.vias[i.idx()].clone() };
    res.removed = RemovedItems {
        tracks: split(removed.tracks, track, &mut edit.new_tracks, &mut tracks, |a, b| {
            *a == *b || Track { start: a.end, end: a.start, ..a.clone() } == *b
        }),
        arcs: split(removed.arcs, arc, &mut edit.new_arcs, &mut arcs, PartialEq::eq),
        vias: split(removed.vias, via, &mut edit.new_vias, &mut vias, PartialEq::eq),
        teardrops: Vec::new(),
    }
    .with_teardrops(board);
    let origin = Origin::Existing;
    on.tracks.extend(tracks.into_iter().map(|t| Track { origin, ..t }));
    on.arcs.extend(arcs.into_iter().map(|a| ArcTrack { origin, ..a }));
    on.vias.extend(vias.into_iter().map(|v| Via { origin, ..v }));
}

#[cfg(test)]
mod tests {
    use super::{Board, Copper, Origin, Patience, Track};
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_board::{LayerId, NetId};
    use ferroute_geom::Point;

    /// Nets with length rules keep the copper the run gave them. The windows must see it as an
    /// obstacle: they went straight through it, and the gate then threw their routes away.
    #[test]
    fn windows_go_round_the_copper_that_is_held() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 1);
        let (a, held) = (b.net("A"), b.net("HELD"));
        b.smd2("R1", Point::new(mm(5), mm(10)), 0.0, NetId::NONE, a);
        b.smd2("R2", Point::new(mm(25), mm(10)), 0.0, a, NetId::NONE);
        let mut board: Board = b.build();
        let wall = Copper {
            tracks: vec![Track {
                start: Point::new(mm(15), mm(5)),
                end: Point::new(mm(15), mm(15)),
                width: 200_000,
                layer: LayerId(0),
                net: held,
                locked: false,
                origin: Origin::Routed,
            }],
            ..Copper::default()
        };
        wall.stand_on(&mut board);
        let r = ferroute_router::route(&board, &super::RouterConfig::default()).expect("routes");
        assert_eq!((r.stats.drc_gate_rips, r.failed.len()), (0, 0));
        assert!(!r.edit.new_tracks.is_empty());
    }

    #[test]
    fn a_short_stage_gives_up_after_a_quarter_of_the_connections() {
        let of = |open| (Patience::Short.of(open), Patience::Full.of(open));
        assert_eq!([of(40), of(5), of(1)], [(10, 40), (2, 5), (1, 1)]);
    }
}
