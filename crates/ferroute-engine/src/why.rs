// SPDX-License-Identifier: AGPL-3.0-only
//! Why a connection stayed open.
//!
//! Each open connection is routed once more on the finished board without the traces of
//! other nets that may move. If that finds a way, the nets whose traces it runs into are
//! what is in the way; if it finds none, no re-routing of other nets can help.

use ferroute_board::{Board, NetId, Origin, RemovedItems};
use ferroute_drc::{DrcConfig, connectivity::Unconnected};
use ferroute_geom::{Coord, Point};
use ferroute_router::RouterConfig;
use ferroute_router::blockers::{self, Way};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// Open connections explained at most (each takes a routing run).
const MAX: usize = 64;

/// What keeps a connection open.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "reason", content = "nets")]
pub enum Reason {
    /// The time limit ended the run.
    OutOfTime,
    /// The traces of these nets are in the way.
    Blocked(Vec<NetId>),
    /// No way even without the other nets' traces: pads, locked copper, keep-outs, the
    /// board edge or the net's own rules leave no room.
    NoRoom,
    /// There is a way that meets no other trace, but the copper was not kept: it would cut a
    /// pour in two or break a limit of the net.
    Refused,
}

/// An open connection and why it is open.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Open {
    pub net: NetId,
    pub from: Point,
    pub to: Point,
    #[serde(flatten)]
    pub why: Reason,
}

impl Open {
    /// One line for people.
    #[must_use]
    pub fn describe(&self, board: &Board) -> String {
        let name = |n: NetId| board.nets.get(n.idx()).map_or("?", |x| x.name.as_str());
        let why = match &self.why {
            Reason::OutOfTime => "the time limit ended the run".to_owned(),
            Reason::Blocked(nets) => {
                let nets: Vec<&str> = nets.iter().map(|&n| name(n)).collect();
                format!("traces in the way: {}", nets.join(", "))
            }
            Reason::NoRoom => {
                let class = board
                    .rules
                    .classes
                    .get(usize::from(board.nets.get(self.net.idx()).map_or(0, |n| n.class)));
                let rules = class.map_or(String::new(), |c| {
                    format!(" ({} mm wide, {} mm clearance)", mm(c.track_width), mm(c.clearance))
                });
                format!(
                    "no room even without the other nets' traces: pads, locked copper, \
                     keep-outs, the board edge or its own rules{rules}"
                )
            }
            Reason::Refused => {
                "there is room, but the trace would cut a pour in two or break a limit of the net"
                    .to_owned()
            }
        };
        let at = |p: Point| format!("({:.2}, {:.2})", mm(p.x), mm(p.y));
        format!("{} from {} to {} mm: {why}", name(self.net), at(self.from), at(self.to))
    }
}

/// Whether a trace or via that was on the board before the run, and may move, is in the way
/// of one of `open`: finishing the board ([`crate::PipelineConfig::only_open`]) can help.
#[must_use]
pub fn old_copper_blocks(open: &[Open], board: &Board) -> bool {
    let old = |net: NetId, locked: bool, origin: Origin| {
        let blocks = |o: &Open| matches!(&o.why, Reason::Blocked(nets) if nets.contains(&net));
        !locked && origin == Origin::Existing && open.iter().any(blocks)
    };
    board.tracks.iter().any(|t| old(t.net, t.locked, t.origin))
        || board.vias.iter().any(|v| old(v.net, v.locked, v.origin))
}

#[allow(clippy::cast_precision_loss)]
fn mm(v: Coord) -> f64 {
    v as f64 / 1e6
}

/// Explains the open connections of the finished `board`.
#[must_use]
pub fn explain(
    board: &Board,
    open: &[Unconnected],
    router: &RouterConfig,
    timed_out: bool,
) -> Vec<Open> {
    // What the run added is as fixed as the rest for the probes.
    let mut board = board.clone();
    board.tracks.iter_mut().for_each(|t| t.origin = Origin::Existing);
    board.arcs.iter_mut().for_each(|a| a.origin = Origin::Existing);
    board.vias.iter_mut().for_each(|v| v.origin = Origin::Existing);
    let board = &board;
    let one = |u: &Unconnected| {
        let late = || timed_out || router.deadline.expired();
        let why = if late() { Reason::OutOfTime } else { reason(board, u, router) };
        let why = if late() { Reason::OutOfTime } else { why };
        Open { net: u.net, from: u.a, to: u.b, why }
    };
    open.par_iter().take(MAX).map(one).collect()
}

fn reason(board: &Board, u: &Unconnected, router: &RouterConfig) -> Reason {
    let others = RemovedItems::of_nets(board, |n| n != u.net);
    let mut bare = others.taken_from(board);
    // Drawn copper stays where it is; only pours are filled again round the new trace.
    for z in bare.zones.iter_mut().filter(|z| z.net != u.net && z.is_refillable()) {
        z.fills.clear();
    }
    let open = |b: &Board| {
        let c = ferroute_drc::check(b, &DrcConfig { courtyards: false, ..DrcConfig::default() });
        c.connectivity.unconnected.iter().filter(|x| x.net == u.net).count()
    };
    // The lattices a local window tries, one after another.
    let before = open(&bare);
    let way = blockers::Pitch::ALL.iter().find_map(|pitch| {
        let edit = blockers::probe(&bare, u, &pitch.of(router)).ok()?;
        let mut with = bare.clone();
        with.apply(&edit);
        (open(&with) < before).then_some(edit)
    });
    let Some(edit) = way else { return Reason::NoRoom };
    let nets = Way::of(u.net, &edit).nets(
        board,
        others.tracks.iter().map(|t| &board.tracks[t.idx()]),
        others.arcs.iter().map(|&a| &board.arcs[a as usize]),
        others.vias.iter().map(|v| &board.vias[v.idx()]),
    );
    if nets.is_empty() { Reason::Refused } else { Reason::Blocked(nets.into_iter().collect()) }
}
