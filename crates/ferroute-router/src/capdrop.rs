// SPDX-License-Identifier: AGPL-3.0-only
//! Short ways from decoupling capacitors to their planes: a pad above a plane of its net but
//! far from the next via into it gets a via of its own: on a track that leaves the pad
//! already, or on a short stub along an axis through the pad centre with at most one 45°
//! bend outside the pad. Each stub and via is exactly legal.

use crate::access::octilinear_paths;
use crate::straighten::{Dynamic, Statics, unit};
use crate::vias::via_legal;
use ferroute_board::{Board, BoardEdit, NetId, Origin, Track, Via, ViaKind};
use ferroute_drc::electrical::{AuditConfig, decoupling::far_drops, planes::Planes};
use ferroute_geom::{Coord, Hull, Point};

/// Step of the grid of candidate places around the pad centre (nm).
const STEP: Coord = 50_000;
/// Price of a bend in the stub (nm), that of a defect in the quality cost.
const BEND: f64 = 2_000_000.0;

/// A via into the plane and the stub that joins it to the pad (none on an existing track).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Drop {
    pub stub: Vec<Track>,
    pub via: Via,
}

/// Drops for the capacitor pads of nets this run has routed (`Origin::Routed` copper).
/// `board` carries its finished fills; `refilled` says of each zone whether its fill is
/// recomputed afterwards (it then makes room for the copper).
#[must_use]
pub fn capacitor_drops(board: &Board, refilled: &[bool], cfg: &AuditConfig) -> Vec<Drop> {
    let ours = |n: NetId| {
        board.tracks.iter().any(|t| t.net == n && t.origin == Origin::Routed)
            || board.vias.iter().any(|v| v.net == n && v.origin == Origin::Routed)
    };
    let planes = Planes::of(board);
    let far = far_drops(board, &planes, cfg);
    let mut base = board.clone();
    for (z, &r) in base.zones.iter_mut().zip(refilled) {
        z.yields = r;
    }
    let mut out: Vec<Drop> = Vec::new();
    for d in far {
        let pad = board.pad(d.pad);
        let (net, at, hull) = (pad.net, board.pad_position(d.pad), board.pad_hull(d.pad));
        let limited = board.nets[net.idx()].constraints.max_vias.is_some();
        let Some(layer) = pad.layers.iter().next().filter(|_| !limited && ours(net)) else {
            continue;
        };
        #[allow(clippy::cast_precision_loss)]
        let near = |v: &Via| v.hull().distance(&hull) <= cfg.capacitor_via as f64;
        if out.iter().any(|o| o.via.net == net && near(&o.via)) {
            continue;
        }
        let class = board.rules.class_of(board, net);
        let via_at = |pos: Point| Via {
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
        let track = |start: Point, end: Point| Track {
            start,
            end,
            width: class.width_on(layer),
            layer,
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let r = class.via_diameter / 2;
        let ring = [(0, 0), (r, 0), (-r, 0), (0, r), (0, -r)];
        let fits = |statics: &Statics<'_>, pos: Point| {
            let solid = |&(x, y): &(Coord, Coord)| {
                planes.net_at(d.plane, pos + Point::new(x, y)) == Some(net)
            };
            let via = via_at(pos);
            near(&via)
                && ring.iter().all(solid)
                && via_legal(statics, &Dynamic::default(), &via, &[], None)
        };
        let mut best: Option<(f64, Drop)> = None;
        // On a track that leaves the pad: no new track at all.
        for k in 0..base.tracks.len() {
            let t = &base.tracks[k];
            if t.net != net || t.layer != layer || (t.start != at && t.end != at) {
                continue;
            }
            let v = if t.start == at { t.end - at } else { t.start - at };
            let mut without = base.clone();
            without.tracks.remove(k);
            let statics = Statics::new(&without, &BoardEdit::default());
            let (ux, uy) = unit(v);
            let n = v.x.abs().max(v.y.abs()) / STEP;
            let place = |i: Coord| at + Point::new(ux * i * STEP, uy * i * STEP);
            if v.is_octilinear()
                && let Some(p) = (1..=n).map(place).find(|&p| fits(&statics, p))
                && best.as_ref().is_none_or(|b| at.dist(p) < b.0)
            {
                best = Some((at.dist(p), Drop { stub: Vec::new(), via: via_at(p) }));
            }
        }
        if best.is_none() {
            let statics = Statics::new(&base, &BoardEdit::default());
            let half = hull.bbox().width().max(hull.bbox().height()) / 2;
            let r2 = u128::try_from(i128::from(r) * i128::from(r)).unwrap_or(0);
            let reach = (half + r + cfg.capacitor_via) / STEP;
            let mut paths: Vec<(f64, Vec<Point>)> = (-reach..=reach)
                .flat_map(|i| (-reach..=reach).map(move |j| (i, j)))
                .filter(|&o| o != (0, 0))
                .flat_map(|(i, j)| octilinear_paths(at, at + Point::new(i * STEP, j * STEP)))
                .filter(|path| {
                    let bend = Hull::disk(path[1], class.width_on(layer) / 2);
                    path.len() == 2
                        || (!bend.clearance_violated(&hull, 1) && (path[2] - path[1]).norm2() >= r2)
                })
                .map(|path| {
                    let len: f64 = path.windows(2).map(|s| s[0].dist(s[1])).sum();
                    (if path.len() == 2 { len } else { len + BEND }, path)
                })
                .collect();
            paths.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
            let legal = |path: &[Point]| {
                fits(&statics, path[path.len() - 1])
                    && path.windows(2).all(|s| {
                        statics.stub_legal(net, layer, (s[0], s[1]), class.width_on(layer))
                    })
            };
            best = paths.into_iter().find(|p| legal(&p.1)).map(|(len, path)| {
                let stub = path.windows(2).map(|s| track(s[0], s[1])).collect();
                (len, Drop { stub, via: via_at(path[path.len() - 1]) })
            });
        }
        let Some((_, drop)) = best else { continue };
        base.tracks.extend(drop.stub.iter().cloned());
        base.vias.push(drop.via.clone());
        out.push(drop);
    }
    out
}

#[cfg(test)]
mod tests;
