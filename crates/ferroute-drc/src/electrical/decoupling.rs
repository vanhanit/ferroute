// SPDX-License-Identifier: AGPL-3.0-only
//! Decoupling: a supply pin of an IC draws its fast current from the nearest capacitor
//! between that supply and ground; every millimetre between them adds about 1 nH of loop.
//! So does every millimetre from the capacitor to the vias down to the planes.

use super::planes::Planes;
use super::{AuditConfig, Check, Finding, Level, has_token, mm, name};
use ferroute_board::rails::{PinKind, Rails};
use ferroute_board::{Board, FootprintId, LayerId, LayerSet, NetId, PadId};
use ferroute_geom::Point;
use std::collections::BTreeMap;

/// A capacitor between a supply net and ground.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Capacitor {
    pub supply: NetId,
    pub ground: NetId,
    pub supply_pad: PadId,
    pub ground_pad: PadId,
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
    let rails = Rails::of(board);
    pads.into_iter()
        .filter(|(f, v)| v.len() == 2 && has_prefix(&board.footprints[f.idx()].reference, "C"))
        .filter_map(|(_, v)| {
            let (a, b) = (board.pad(v[0]).net, board.pad(v[1]).net);
            let gnd = |n: NetId| rails.is_ground(n);
            match (gnd(a), gnd(b)) {
                (false, true) if a != NetId::NONE => {
                    Some(Capacitor { supply: a, ground: b, supply_pad: v[0], ground_pad: v[1] })
                }
                (true, false) if b != NetId::NONE => {
                    Some(Capacitor { supply: b, ground: a, supply_pad: v[1], ground_pad: v[0] })
                }
                _ => None,
            }
        })
        .collect()
}

/// A pad of a decoupling capacitor above a plane of its net, far from the next way down.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FarDrop {
    pub pad: PadId,
    /// Layer of the plane under the pad.
    pub plane: LayerId,
    /// Distance (nm, edge to edge) to the nearest via or plated hole into that plane;
    /// infinite if the net has none.
    pub away: f64,
}

/// Capacitor pads farther than `cfg.capacitor_via` from every via of their net that lands in
/// a plane of it, where such a plane lies right below (or above) the pad. The straight
/// distance bounds the copper between them from below.
#[must_use]
pub fn far_drops(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<FarDrop> {
    #[allow(clippy::cast_precision_loss)]
    let limit = cfg.capacitor_via as f64;
    let mut out = Vec::new();
    for p in capacitors(board).iter().flat_map(|c| [c.supply_pad, c.ground_pad]) {
        let pad = board.pad(p);
        let (net, at) = (pad.net, board.pad_position(p));
        let mut others = (0..board.layer_count()).map(LayerId).filter(|&l| !pad.layers.contains(l));
        let Some(plane) = others.find(|&l| planes.net_at(l, at) == Some(net)) else { continue };
        let lands = |on: LayerSet, q: Point| {
            (0..board.layer_count()).map(LayerId).any(|l| {
                !pad.layers.contains(l) && on.contains(l) && planes.net_at(l, q) == Some(net)
            })
        };
        let hull = board.pad_hull(p);
        let vias = board.vias.iter().filter(|v| v.net == net && lands(v.layers, v.pos));
        let holes = board.pad_ids().filter(|&q| {
            let h = board.pad(q);
            h.net == net && h.drill.is_some() && lands(h.layers, board.pad_position(q))
        });
        let away = vias
            .map(|v| v.hull().distance(&hull))
            .chain(holes.map(|q| board.pad_hull(q).distance(&hull)))
            .fold(f64::INFINITY, f64::min);
        if away > limit {
            out.push(FarDrop { pad: p, plane, away });
        }
    }
    out
}

/// One finding per capacitor: its pad farthest from a via into the plane.
fn plane_drops(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let mut worst: BTreeMap<FootprintId, FarDrop> = BTreeMap::new();
    for d in far_drops(board, planes, cfg) {
        let w = worst.entry(board.pad(d.pad).footprint).or_insert(d);
        if d.away > w.away {
            *w = d;
        }
    }
    worst
        .into_iter()
        .map(|(f, d)| {
            let net = board.pad(d.pad).net;
            let place = format!(
                "{} pad {} ({}) is",
                board.footprints[f.idx()].reference,
                board.pad(d.pad).number,
                name(board, net)
            );
            let plane = super::layer_name(board, d.plane);
            Finding {
                level: Level::Note,
                check: Check::Decoupling,
                net,
                at: board.pad_position(d.pad),
                layer: None,
                value: if d.away.is_finite() { mm(d.away) } else { -1.0 },
                limit: f64::from(u32::try_from(cfg.capacitor_via).unwrap_or(u32::MAX)) / 1e6,
                message: if d.away.is_finite() {
                    format!(
                        "{place} {:.1} mm from the nearest via to its plane on {plane}",
                        mm(d.away)
                    )
                } else {
                    format!("{place} above its plane on {plane}, but no via joins them")
                },
            }
        })
        .collect()
}

/// Reports, per IC and supply net, the pin farthest from a capacitor, and capacitors far from
/// the vias to their planes.
#[must_use]
pub fn check(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let caps = capacitors(board);
    #[allow(clippy::cast_precision_loss)]
    let limit = cfg.decoupling as f64;
    let mut worst: BTreeMap<(FootprintId, NetId), (f64, PadId, usize)> = BTreeMap::new();
    let rails = Rails::of(board);
    for p in board.pad_ids() {
        let pad = board.pad(p);
        let reference = &board.footprints[pad.footprint.idx()].reference;
        let ic = has_prefix(reference, "U") || has_prefix(reference, "IC");
        // Switch nodes must not carry a capacitor, and other pins draw no supply current.
        let supply = rails.is_supply(pad.net)
            && pad.pin.is_none_or(|k| k == PinKind::Power)
            && !has_token(name(board, pad.net), &["SW"]);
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
        .chain(plane_drops(board, planes, cfg))
        .collect()
}
