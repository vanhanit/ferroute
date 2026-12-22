// SPDX-License-Identifier: AGPL-3.0-only
//! Decoupling: a supply pin of an IC draws its fast current from the nearest capacitor
//! between that supply and ground; every millimetre between them adds about 1 nH of loop.

use super::{AuditConfig, Check, Finding, Level, has_token, mm, name};
use ferroute_board::{Board, FootprintId, NetId, PadId, policy};
use std::collections::BTreeMap;

/// A capacitor between a supply net and ground.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Capacitor {
    pub supply: NetId,
    pub ground: NetId,
    pub supply_pad: PadId,
}

/// `true` if the reference is `prefix` followed by digits (`U4`, `IC12`).
fn has_prefix(reference: &str, prefix: &str) -> bool {
    reference.strip_prefix(prefix).is_some_and(|r| r.starts_with(|c: char| c.is_ascii_digit()))
}

/// Two-pad parts named `C<number>` with one pad on a ground net.
#[must_use]
pub fn capacitors(board: &Board) -> Vec<Capacitor> {
    let mut pads: BTreeMap<FootprintId, Vec<PadId>> = BTreeMap::new();
    for p in board.pad_ids() {
        pads.entry(board.pad(p).footprint).or_default().push(p);
    }
    pads.into_iter()
        .filter(|(f, v)| v.len() == 2 && has_prefix(&board.footprints[f.idx()].reference, "C"))
        .filter_map(|(_, v)| {
            let (a, b) = (board.pad(v[0]).net, board.pad(v[1]).net);
            let gnd = |n: NetId| policy::is_ground_name(name(board, n));
            match (gnd(a), gnd(b)) {
                (false, true) if a != NetId::NONE => {
                    Some(Capacitor { supply: a, ground: b, supply_pad: v[0] })
                }
                (true, false) if b != NetId::NONE => {
                    Some(Capacitor { supply: b, ground: a, supply_pad: v[1] })
                }
                _ => None,
            }
        })
        .collect()
}

/// Reports, per IC and supply net, the pin farthest from a capacitor.
#[must_use]
pub fn check(board: &Board, cfg: &AuditConfig) -> Vec<Finding> {
    let caps = capacitors(board);
    #[allow(clippy::cast_precision_loss)]
    let limit = cfg.decoupling as f64;
    let mut worst: BTreeMap<(FootprintId, NetId), (f64, PadId, usize)> = BTreeMap::new();
    for p in board.pad_ids() {
        let pad = board.pad(p);
        let reference = &board.footprints[pad.footprint.idx()].reference;
        let ic = has_prefix(reference, "U") || has_prefix(reference, "IC");
        let net = name(board, pad.net);
        // Switch nodes must not carry a capacitor, and sense lines draw no current.
        let supply = policy::is_supply_name(net)
            && !has_token(net, &["SW", "SENSE", "SNS", "DET", "DETECT", "FB", "MON", "EN", "PG"]);
        if !ic || !supply {
            continue;
        }
        let hull = board.pad_hull(p);
        let d = caps
            .iter()
            .filter(|c| c.supply == pad.net)
            .map(|c| board.pad_hull(c.supply_pad).distance(&hull))
            .fold(f64::INFINITY, f64::min);
        if d <= limit {
            continue;
        }
        let e = worst.entry((pad.footprint, pad.net)).or_insert((d, p, 0));
        e.2 += 1;
        if d > e.0 {
            (e.0, e.1) = (d, p);
        }
    }
    worst
        .into_iter()
        .map(|((f, net), (d, pad, pins))| {
            let part = &board.footprints[f.idx()].reference;
            let pin = &board.pad(pad).number;
            let net_name = name(board, net);
            let message = if d.is_finite() {
                format!(
                    "{part} pin {pin} ({net_name}) is {:.1} mm from its nearest capacitor \
                     ({pins} such pin(s))",
                    mm(d)
                )
            } else {
                format!("{part} pin {pin}: no capacitor between {net_name} and ground on the board")
            };
            Finding {
                level: if d.is_finite() { Level::Note } else { Level::Warning },
                check: Check::Decoupling,
                net,
                at: board.pad_position(pad),
                layer: None,
                value: if d.is_finite() { mm(d) } else { -1.0 },
                limit: mm(limit),
                message,
            }
        })
        .collect()
}
