// SPDX-License-Identifier: AGPL-3.0-only
//! Why a connection stayed open.
//!
//! Each open connection is routed once more on the finished board without the traces of
//! other nets that may move. If that finds a way, the nets whose traces it runs into are
//! what is in the way; if it finds none, no re-routing of other nets can help.

use ferroute_board::constraints::{least_sizes, neck_width};
use ferroute_board::custom::{ConstraintKind, ItemCtx, Tri};
use ferroute_board::{Board, NetId, Origin, PadId, RemovedItems, Track};
use ferroute_drc::{DrcConfig, ItemRef, ViolationKind, connectivity::Unconnected};
use ferroute_geom::{Coord, Point};
use ferroute_router::RouterConfig;
use ferroute_router::blockers::{self, Way};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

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
    /// The net's trace is too wide for one of the two pads ([`Open::pin`]): it breaks the
    /// clearance to the pads beside it, whatever else moves.
    TooWide,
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
    /// With [`Reason::TooWide`]: the pad with the least room.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pin: Option<TightPin>,
}

/// A pad whose neighbours leave no room for a trace as wide as its net's.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TightPin {
    pub at: Point,
    /// The widest trace that keeps the clearance at the pad's centre (nm; 0: none does).
    pub fits: Coord,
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
            Reason::TooWide => {
                let class = board
                    .nets
                    .get(self.net.idx())
                    .and_then(|n| board.rules.classes.get(usize::from(n.class)));
                let width = class.map_or(0, |c| c.track_width);
                let (at, fits) = self.pin.map_or((self.from, 0), |p| (p.at, p.fits));
                let most = if fits > 0 {
                    format!("at most {} mm fits", mm(fits))
                } else {
                    "no trace fits".to_owned()
                };
                format!(
                    "a {} mm trace is too close to the pads beside the one at ({:.2}, {:.2}): \
                     {most}; allow a narrower class or a smaller clearance for it",
                    mm(width),
                    mm(at.x),
                    mm(at.y)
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

/// Custom clearance rules that ask for at least twice the class clearance, and whose nets are
/// what stays `open`: at least [`FEW`] of them, half of those the rule widens or half of all.
/// `board` has its rules resolved.
#[must_use]
pub fn wide_rules(board: &Board, open: &[NetId]) -> Vec<String> {
    let rules = &board.rules;
    let open: BTreeSet<NetId> = open.iter().copied().collect();
    let mut out = Vec::new();
    for rule in &rules.custom {
        let Some(v) = rule.limits(ConstraintKind::Clearance).and_then(|l| l.min) else { continue };
        let wide = |&n: &NetId| {
            rules.class_of(board, n).clearance >= v
                && 2 * rules.file_class_of(board, n).clearance <= v
                && rule.matches(
                    board,
                    &ItemCtx { net: Some(n), ..ItemCtx::UNKNOWN },
                    Some(&ItemCtx::UNKNOWN),
                ) != Tri::False
        };
        let nets: Vec<NetId> = board.net_ids().filter(|n| *n != NetId::NONE).filter(wide).collect();
        let left = nets.iter().filter(|n| open.contains(n)).count();
        if left >= FEW && (2 * left >= nets.len() || 2 * left >= open.len()) {
            out.push(format!(
                "clearance rule \"{}\" ({} mm) may be what blocks the board: {left} of the {} nets \
                 it widens are not complete ({} nets in all)",
                rule.name,
                mm(v),
                nets.len(),
                open.len()
            ));
        }
    }
    out
}

/// The net classes that may be what keeps `open` from being routed: most of the open nets are
/// theirs, and the board would let those have much narrower tracks. Narrower classes that no
/// net belongs to are named too, since a project may lack the assignments they were made for.
#[must_use]
pub fn wide_classes(board: &Board, open: &[NetId]) -> Vec<String> {
    let rules = &board.rules;
    let open: BTreeSet<NetId> = open.iter().copied().collect();
    let own = |n: NetId| &rules.file_class_of(board, n).name;
    let used: BTreeSet<&String> = board.net_ids().skip(1).map(own).collect();
    let classes =
        || (0u16..).zip(&rules.classes).filter(|(i, _)| !rules.derived_from.contains_key(i));
    let mut out = Vec::new();
    for (_, c) in classes() {
        let least: Vec<Coord> = open
            .iter()
            .filter(|&&n| *own(n) == c.name)
            .filter_map(|&n| Some(least_sizes(board, n)?[0]))
            .filter(|w| 4 * c.track_width >= 5 * w)
            .collect();
        let Some(w) = least.iter().max() else { continue };
        if least.len() < FEW || 2 * least.len() < open.len() {
            continue;
        }
        let idle: Vec<String> = classes()
            .filter(|(_, o)| !used.contains(&o.name) && o.track_width < c.track_width)
            .map(|(_, o)| format!("\"{}\" ({} mm)", o.name, mm(o.track_width)))
            .collect();
        let idle = if idle.is_empty() {
            String::new()
        } else {
            format!("; no net belongs to the narrower {}", idle.join(", "))
        };
        out.push(format!(
            "the tracks of net class \"{}\" ({} mm) may be what blocks the board: {} open nets \
             could have them {} mm wide (--board-minimums){idle}",
            c.name,
            mm(c.track_width),
            least.len(),
            mm(*w),
        ));
    }
    out
}

/// Open nets below which a rule is not worth a word.
const FEW: usize = 3;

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
    let tight = tight_pins(board, open, router.neck_down);
    let one = |u: &Unconnected| {
        let ends = tight.iter().filter(|(n, p)| *n == u.net && (p.at == u.a || p.at == u.b));
        if let Some(&(_, pin)) = ends.min_by_key(|(_, p)| p.fits) {
            let why = Reason::TooWide;
            return Open { net: u.net, from: u.a, to: u.b, why, pin: Some(pin) };
        }
        let late = || timed_out || router.deadline.expired();
        let why = if late() { Reason::OutOfTime } else { reason(board, u, router) };
        let why = if late() { Reason::OutOfTime } else { why };
        Open { net: u.net, from: u.a, to: u.b, why, pin: None }
    };
    open.par_iter().take(MAX).map(one).collect()
}

/// The pads at the ends of `open` where a trace of the net's width (with `neck_down`: the least
/// it may have at a pad) breaks the clearance to
/// another pad on every layer: the oracle judges a dot of that width at each centre, on the
/// board with nothing but its pads.
fn tight_pins(board: &Board, open: &[Unconnected], neck_down: bool) -> Vec<(NetId, TightPin)> {
    let mut bare = board.clone();
    bare.tracks.clear();
    bare.arcs.clear();
    bare.vias.clear();
    bare.zones.clear();
    bare.teardrops.clear();
    // The pad each dot is for.
    let mut pads: Vec<PadId> = Vec::new();
    for id in board.pad_ids() {
        let (net, at) = (board.pad(id).net, board.pad_position(id));
        if !open.iter().any(|u| u.net == net && (u.a == at || u.b == at)) {
            continue;
        }
        let Some(n) = board.nets.get(net.idx()) else { continue };
        let Some(class) = board.rules.classes.get(usize::from(n.class)) else { continue };
        let neck = neck_width(board, net).filter(|_| neck_down);
        let width = neck.unwrap_or(class.track_width);
        for layer in board.pad(id).layers.iter() {
            bare.tracks.push(Track {
                start: at,
                end: at,
                width,
                layer,
                net,
                locked: false,
                origin: Origin::Routed,
            });
            pads.push(id);
        }
    }
    if pads.is_empty() {
        return Vec::new();
    }
    let cfg = DrcConfig { courtyards: false, connectivity: false, ..DrcConfig::default() };
    let mut fits: Vec<Coord> = bare.tracks.iter().map(|t| t.width).collect();
    for v in ferroute_drc::check(&bare, &cfg).violations {
        if !matches!(v.kind, ViolationKind::Clearance | ViolationKind::Short) {
            continue;
        }
        let dot = match (v.a, v.b) {
            (ItemRef::Track(i), Some(ItemRef::Pad(_)))
            | (ItemRef::Pad(_), Some(ItemRef::Track(i))) => i as usize,
            _ => continue,
        };
        // Both sides of the trace give way by the same amount (for the report, in whole µm).
        #[allow(clippy::cast_possible_truncation)]
        let lacks = v.required - v.actual.floor() as Coord;
        let room = (bare.tracks[dot].width - 2 * lacks).max(0) / 1000 * 1000;
        fits[dot] = fits[dot].min(room);
    }
    // The layer with the most room counts.
    let mut out: Vec<(NetId, TightPin)> = Vec::new();
    for (k, &id) in pads.iter().enumerate() {
        if pads[..k].contains(&id) {
            continue;
        }
        let dots = || (k..pads.len()).filter(|&j| pads[j] == id);
        let Some(best) = dots().max_by_key(|&j| fits[j]) else { continue };
        if dots().all(|j| fits[j] < bare.tracks[j].width) {
            out.push((
                board.pad(id).net,
                TightPin { at: board.pad_position(id), fits: fits[best] },
            ));
        }
    }
    out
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
