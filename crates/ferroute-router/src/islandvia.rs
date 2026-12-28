// SPDX-License-Identifier: AGPL-3.0-only
//! Vias for pour islands: a piece of a pour that holds pads but has lost its way to the rest
//! of its net gets a via into a pour of the net on another layer, wherever the island has
//! room. The router's own plane drops only look near the pads.

use crate::straighten::{Dynamic, Statics};
use crate::vias::via_legal;
use ferroute_board::{Board, BoardEdit, NetId, Origin, Via, ViaKind};
use ferroute_geom::{Coord, Point};
use std::collections::BTreeSet;

/// Step of the grid of candidate places (nm).
const STEP: Coord = 100_000;

/// One via for each island of the pours of `nets` that can be joined to another part of its
/// net that way, small islands first. `board` carries its finished fills; `refilled` says of
/// each zone whether its fill is recomputed afterwards (it then makes room for a via).
#[must_use]
pub fn island_vias(board: &Board, refilled: &[bool], nets: &[NetId]) -> Vec<Via> {
    let detail = crate::island_detail(board, &[]);
    let fills = ferroute_drc::zones::fill_polys(board);
    let mut root = detail.fill_root.clone();
    let mut base = board.clone();
    for (z, &r) in base.zones.iter_mut().zip(refilled) {
        z.yields = r;
    }
    let mut out: Vec<Via> = Vec::new();
    for &net in nets {
        if board.nets[net.idx()].constraints.max_vias.is_some() {
            continue;
        }
        let pads: BTreeSet<u32> = detail.group_root[net.idx()].iter().copied().collect();
        let mut own: Vec<usize> = (0..fills.len()).filter(|&k| fills[k].net == net).collect();
        own.sort_by_key(|&k| (fills[k].bbox.width() + fills[k].bbox.height(), k));
        let class = board.rules.class_of(board, net);
        for &k in &own {
            let far = |root: &[u32], g: usize| {
                root[g] != root[k] && pads.contains(&root[g]) && fills[g].layer != fills[k].layer
            };
            if !pads.contains(&root[k]) || !own.iter().any(|&g| far(&root, g)) {
                continue;
            }
            let statics = Statics::new(&base, &BoardEdit::default());
            let (bb, mid) = (fills[k].bbox, fills[k].bbox.center());
            let mut places: Vec<Point> = (bb.min.x.div_euclid(STEP)..=bb.max.x.div_euclid(STEP))
                .flat_map(|i| {
                    (bb.min.y.div_euclid(STEP)..=bb.max.y.div_euclid(STEP))
                        .map(move |j| Point::new(i * STEP, j * STEP))
                })
                .filter(|&p| fills[k].index.contains(p))
                .collect();
            places.sort_by_key(|&p| ((p - mid).norm2(), p));
            let found = places.into_iter().find_map(|pos| {
                let disk = |g: usize| fills[g].index.contains_disk(pos, class.via_diameter / 2);
                let to = own.iter().copied().find(|&g| far(&root, g) && disk(g))?;
                let via = Via {
                    pos,
                    diameter: class.via_diameter,
                    drill: class.via_drill,
                    layers: board.all_layers(),
                    kind: ViaKind::Through,
                    net,
                    locked: false,
                    origin: Origin::Routed,
                    rings: ferroute_board::Rings::Every,
                };
                via_legal(&statics, &Dynamic::default(), &via, &[], None).then_some((to, via))
            });
            if let Some((to, via)) = found {
                let (from, to) = (root[k], root[to]);
                root.iter_mut().filter(|r| **r == from).for_each(|r| *r = to);
                base.vias.push(via.clone());
                out.push(via);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests;
