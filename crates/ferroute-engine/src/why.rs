// SPDX-License-Identifier: AGPL-3.0-only
//! Why a connection stayed open.
//!
//! Each open connection is routed once more on the finished board without the traces of
//! other nets that may move. If that finds a way, the nets whose traces it runs into are
//! what is in the way; if it finds none, no re-routing of other nets can help.

use ferroute_board::{Board, BoardEdit, LayerSet, NetId, Origin, RemovedItems};
use ferroute_drc::{DrcConfig, connectivity::Unconnected};
use ferroute_geom::{Coord, Hull, Point, Rect};
use ferroute_router::lns::LnsConfig;
use ferroute_router::{Core, RouterConfig};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Open connections explained at most (each takes a routing run).
const MAX: usize = 64;
/// Room round the two ends that the probe may use (nm).
const ROOM: Coord = 10_000_000;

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
    for z in bare.zones.iter_mut().filter(|z| z.net != u.net) {
        z.fills.clear();
    }
    let cfg = RouterConfig {
        core: Core::Lattice,
        nets: Some(vec![u.net]),
        area: Some(Rect::new(u.a, u.b).inflate(ROOM)),
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..router.lns },
        batch: None,
        ..router.clone()
    };
    let open = |b: &Board| {
        let c = ferroute_drc::check(b, &DrcConfig { courtyards: false, ..DrcConfig::default() });
        c.connectivity.unconnected.iter().filter(|x| x.net == u.net).count()
    };
    let Ok(out) = ferroute_router::route(&bare, &cfg) else { return Reason::NoRoom };
    let before = open(&bare);
    bare.apply(&out.edit);
    if open(&bare) >= before {
        return Reason::NoRoom;
    }
    let nets = in_the_way(board, &others, &out.edit);
    if nets.is_empty() { Reason::Refused } else { Reason::Blocked(nets) }
}

/// Nets of the copper `others` names on `board` that `edit` comes too close to.
fn in_the_way(board: &Board, others: &RemovedItems, edit: &BoardEdit) -> Vec<NetId> {
    let new: Vec<(Hull, LayerSet, NetId)> = edit
        .new_tracks
        .iter()
        .map(|t| (t.hull(), LayerSet::single(t.layer), t.net))
        .chain(edit.new_vias.iter().map(|v| (v.hull(), v.layers, v.net)))
        .collect();
    let meets = |h: &Hull, layers: LayerSet, net: NetId| {
        new.iter().any(|(n, l, own)| {
            l.intersects(layers) && n.clearance_violated(h, board.clearance_between(*own, net))
        })
    };
    let mut nets = BTreeSet::new();
    for t in others.tracks.iter().map(|t| &board.tracks[t.idx()]) {
        if meets(&t.hull(), LayerSet::single(t.layer), t.net) {
            nets.insert(t.net);
        }
    }
    for a in others.arcs.iter().map(|&a| &board.arcs[a as usize]) {
        if a.hulls().iter().any(|h| meets(h, LayerSet::single(a.layer), a.net)) {
            nets.insert(a.net);
        }
    }
    for v in others.vias.iter().map(|v| &board.vias[v.idx()]) {
        if meets(&v.hull(), v.layers, v.net) {
            nets.insert(v.net);
        }
    }
    nets.into_iter().collect()
}
