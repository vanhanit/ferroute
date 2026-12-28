// SPDX-License-Identifier: AGPL-3.0-only
//! Vias for the return current: where a fast net changes layer, its return current changes
//! planes, and a via of the plane net beside the signal via gives it a short way. Fewest
//! vias that serve every such layer change (greedy set cover), each exactly legal.

use crate::straighten::{Dynamic, Statics};
use crate::vias::via_legal;
use ferroute_board::{Board, BoardEdit, NetId, Origin, Via, ViaKind};
use ferroute_drc::electrical::{AuditConfig, planes::Planes, reference::layer_changes};
use ferroute_geom::{Coord, Point};
use std::collections::BTreeMap;

/// Step of the grid of candidate places (nm).
const STEP: Coord = 100_000;

/// Vias that give the layer changes of this run's copper (`Origin::Routed`) a return path
/// between two planes of one net. `board` carries its finished fills; `refilled` says of
/// each zone whether its fill is recomputed afterwards (it then makes room for a via).
#[must_use]
pub fn return_vias(board: &Board, refilled: &[bool], cfg: &AuditConfig) -> Vec<Via> {
    let planes = Planes::of(board);
    let open: Vec<_> = layer_changes(board, &planes, cfg)
        .into_iter()
        .filter(|c| !c.served && c.planes.0.1 == c.planes.1.1)
        .filter(|c| board.vias[c.via].origin == Origin::Routed)
        .filter(|c| board.nets[c.planes.0.1.idx()].constraints.max_vias.is_none())
        .collect();
    if open.is_empty() {
        return Vec::new();
    }
    let mut base = board.clone();
    for (z, &r) in base.zones.iter_mut().zip(refilled) {
        z.yields = r;
    }
    let statics = Statics::new(&base, &BoardEdit::default());
    let none = Dynamic::default();
    let via_at = |net: NetId, pos: Point| {
        let class = board.rules.class_of(board, net);
        Via {
            pos,
            diameter: class.via_diameter,
            drill: class.via_drill,
            layers: board.all_layers(),
            kind: ViaKind::Through,
            net,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        }
    };
    // Which open changes (by index) each legal place serves.
    let mut places: BTreeMap<(NetId, Point), Vec<usize>> = BTreeMap::new();
    let n = cfg.return_via / STEP;
    for (i, c) in open.iter().enumerate() {
        let at = board.vias[c.via].pos;
        let ((la, net), (lb, _)) = c.planes;
        for dx in -n..=n {
            for dy in -n..=n {
                let p = Point::new(
                    (at.x.div_euclid(STEP) + dx) * STEP,
                    (at.y.div_euclid(STEP) + dy) * STEP,
                );
                #[allow(clippy::cast_precision_loss)]
                if p.dist(at) > cfg.return_via as f64 {
                    continue;
                }
                let r = board.rules.class_of(board, net).via_diameter / 2;
                let solid = [(0, 0), (r, 0), (-r, 0), (0, r), (0, -r)].iter().all(|&(x, y)| {
                    let q = p + Point::new(x, y);
                    planes.net_at(la, q) == Some(net) && planes.net_at(lb, q) == Some(net)
                });
                if solid {
                    places.entry((net, p)).or_default().push(i);
                }
            }
        }
    }
    places.retain(|&(net, p), _| via_legal(&statics, &none, &via_at(net, p), &[], None));

    let mut out: Vec<Via> = Vec::new();
    let mut served = vec![false; open.len()];
    loop {
        let mut best: Option<(usize, f64, (NetId, Point))> = None;
        for (&(net, p), serves) in &places {
            let new = serves.iter().filter(|&&i| !served[i]);
            let (count, dist) = new.fold((0usize, 0.0f64), |(c, d), &i| {
                (c + 1, d + p.dist(board.vias[open[i].via].pos))
            });
            if count > 0 && best.is_none_or(|b| count > b.0 || (count == b.0 && dist < b.1)) {
                best = Some((count, dist, (net, p)));
            }
        }
        let Some((_, _, (net, p))) = best else { return out };
        for &i in &places[&(net, p)] {
            served[i] = true;
        }
        let via = via_at(net, p);
        let apart = |q: Point, other: &Via| {
            let d = other.diameter.max(via.diameter)
                + board.clearance_between(net, other.net).max(board.rules.effective_hole_to_hole());
            #[allow(clippy::cast_precision_loss)]
            let far = q.dist(other.pos) > d as f64;
            far
        };
        places.retain(|&(_, q), _| apart(q, &via));
        out.push(via);
    }
}

#[cfg(test)]
mod tests;
