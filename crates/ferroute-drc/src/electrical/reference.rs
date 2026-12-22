// SPDX-License-Identifier: AGPL-3.0-only
//! Return paths. The return current of a fast trace flows in the plane next to it, right
//! under the trace. Where the plane has a gap, or changes to another net's plane, the current
//! makes a detour: more radiation, more crosstalk and an impedance step. At a layer change it
//! needs a via between the two ground planes, or a capacitor between planes of two nets.

use super::planes::Planes;
use super::{AuditConfig, Check, Finding, Level, fast, layer_name, mm, name};
use ferroute_board::{Board, LayerId, NetId, policy};
use ferroute_geom::{Coord, Point};
use std::collections::{BTreeMap, BTreeSet};

/// Uncovered stretches of one trace that touch each other.
struct Gap {
    length: f64,
    /// Longest stretch of it, for the place that is reported.
    longest: (f64, Point),
    /// Planes at its ends.
    nets: BTreeSet<NetId>,
    /// It lies where the board forbids pours.
    intended: bool,
    ends: Vec<Point>,
}

/// Checks the return path of every fast net.
#[must_use]
pub fn check(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let mut out = Vec::new();
    if planes.is_empty() {
        return out;
    }
    let mut runs: BTreeMap<(NetId, LayerId), Vec<(Point, Point)>> = BTreeMap::new();
    for t in &board.tracks {
        runs.entry((t.net, t.layer)).or_default().push((t.start, t.end));
    }
    for a in &board.arcs {
        let pts = a.geom().flatten(10_000.0).0;
        let v = runs.entry((a.net, a.layer)).or_default();
        v.extend(pts.windows(2).map(|w| (w[0], w[1])));
    }
    for ((net, layer), segs) in runs {
        let Some(level) = fast(board, net) else { continue };
        let refs = planes.references(layer);
        // Total length, places and longest stretch, by whether the gap is intended.
        let mut open: BTreeMap<bool, (f64, usize, (f64, Point))> = BTreeMap::new();
        for g in gaps(board, planes, &refs, &segs) {
            let at = g.longest.1;
            let (net_name, on) = (name(board, net), layer_name(board, layer));
            let nets: Vec<&str> = g.nets.iter().map(|&n| name(board, n)).collect();
            if g.nets.len() > 1 {
                out.push(Finding {
                    level: if g.intended { Level::Note } else { level },
                    check: Check::SplitCrossing,
                    net,
                    at,
                    layer: Some(layer),
                    value: mm(g.length),
                    limit: 0.0,
                    message: format!(
                        "net {net_name} on {on} crosses the split between the planes of {}",
                        nets.join(" and ")
                    ),
                });
            } else if g.length > coord(cfg.max_gap) {
                let w = open.entry(g.intended).or_insert((0.0, 0, g.longest));
                w.0 += g.length;
                w.1 += 1;
                if g.longest.0 > w.2.0 {
                    w.2 = g.longest;
                }
            }
        }
        // One finding per net and layer, at the longest stretch.
        for (intended, (length, places, longest)) in open {
            let why = if intended { " (inside an area that forbids pours)" } else { "" };
            let places = if places > 1 { format!(" in {places} places") } else { String::new() };
            out.push(Finding {
                level: if intended { Level::Note } else { level },
                check: Check::ReferenceGap,
                net,
                at: longest.1,
                layer: Some(layer),
                value: mm(length),
                limit: mm(coord(cfg.max_gap)),
                message: format!(
                    "net {} on {} runs {:.1} mm without a reference plane{places}{why}",
                    name(board, net),
                    layer_name(board, layer),
                    mm(length)
                ),
            });
        }
    }
    out.extend(layer_changes(board, planes, cfg));
    out
}

#[allow(clippy::cast_precision_loss)]
const fn coord(v: Coord) -> f64 {
    v as f64
}

fn along(a: Point, b: Point, t: f64) -> Point {
    #[allow(clippy::cast_possible_truncation)]
    let f = |p: Coord, q: Coord| p + (coord(q - p) * t).round() as Coord;
    Point::new(f(a.x, b.x), f(a.y, b.y))
}

fn gaps(
    board: &Board,
    planes: &Planes<'_>,
    refs: &[(LayerId, Coord)],
    segs: &[(Point, Point)],
) -> Vec<Gap> {
    let forbidden = |p: Point| {
        board.keepouts.iter().any(|k| {
            k.no_pours && refs.iter().all(|r| k.layers.contains(r.0)) && k.area.contains(p)
        })
    };
    let mut out: Vec<Gap> = Vec::new();
    for &(a, b) in segs {
        let len = a.dist(b);
        let s = planes.stretches(refs, a, b);
        for (i, x) in s.iter().enumerate().filter(|(_, x)| x.net.is_none()) {
            let mid = along(a, b, f64::midpoint(x.t0, x.t1));
            let mut g = Gap {
                length: (x.t1 - x.t0) * len,
                longest: ((x.t1 - x.t0) * len, mid),
                nets: [i.checked_sub(1).map(|k| &s[k]), s.get(i + 1)]
                    .into_iter()
                    .flatten()
                    .filter_map(|y| y.net)
                    .collect(),
                intended: forbidden(mid),
                ends: Vec::new(),
            };
            if x.t0 <= 0.0 {
                g.ends.push(a);
            }
            if x.t1 >= 1.0 {
                g.ends.push(b);
            }
            // Join the stretches that go on over a corner.
            let (touching, rest): (Vec<Gap>, Vec<Gap>) =
                out.into_iter().partition(|o| o.ends.iter().any(|e| g.ends.contains(e)));
            out = rest;
            for o in touching {
                g.length += o.length;
                if o.longest.0 > g.longest.0 {
                    g.longest = o.longest;
                }
                g.nets.extend(o.nets);
                g.intended |= o.intended;
                g.ends.extend(o.ends);
            }
            out.push(g);
        }
    }
    out
}

/// The reference plane of `layer` around `p`: a via sits in a hole of the plane, so the plane
/// is looked for on a ring.
fn reference_at(planes: &Planes<'_>, layer: LayerId, p: Point) -> Option<(LayerId, NetId)> {
    const RING: [(Coord, Coord); 8] = [
        (800_000, 0),
        (0, 800_000),
        (-800_000, 0),
        (0, -800_000),
        (600_000, 600_000),
        (-600_000, 600_000),
        (-600_000, -600_000),
        (600_000, -600_000),
    ];
    planes.references(layer).into_iter().find_map(|(l, _)| {
        RING.iter().find_map(|&(x, y)| planes.net_at(l, p + Point::new(x, y))).map(|n| (l, n))
    })
}

fn layer_changes(board: &Board, planes: &Planes<'_>, cfg: &AuditConfig) -> Vec<Finding> {
    let mut out = Vec::new();
    for v in &board.vias {
        let Some(level) = fast(board, v.net) else { continue };
        let mut layers: Vec<LayerId> = board
            .tracks
            .iter()
            .filter(|t| t.net == v.net && (t.start == v.pos || t.end == v.pos))
            .map(|t| t.layer)
            .collect();
        layers.sort_unstable();
        layers.dedup();
        let (Some(&top), Some(&bottom)) = (layers.first(), layers.last()) else { continue };
        if top == bottom {
            continue;
        }
        let (Some((la, na)), Some((lb, nb))) =
            (reference_at(planes, top, v.pos), reference_at(planes, bottom, v.pos))
        else {
            continue; // no plane at all: reported as a reference gap
        };
        if (la, na) == (lb, nb) {
            continue;
        }
        let (check_ok, limit, what) = if na == nb {
            let near = |p: Point| p.dist(v.pos) <= coord(cfg.return_via);
            let joined = board.vias.iter().any(|w| {
                w.net == na && w.layers.contains(la) && w.layers.contains(lb) && near(w.pos)
            }) || board.pad_ids().any(|p| {
                let pad = board.pad(p);
                pad.net == na
                    && pad.layers.contains(la)
                    && pad.layers.contains(lb)
                    && near(board.pad_position(p))
            });
            (joined, cfg.return_via, format!("no {} via", name(board, na)))
        } else {
            let joined = bridging_cap(board, na, nb, v.pos, cfg.return_cap);
            let (a, b) = (name(board, na), name(board, nb));
            (joined, cfg.return_cap, format!("no capacitor between {a} and {b}"))
        };
        if !check_ok {
            out.push(Finding {
                level,
                check: Check::ReturnVia,
                net: v.net,
                at: v.pos,
                layer: None,
                value: 0.0,
                limit: mm(coord(limit)),
                message: format!(
                    "net {} changes from {} to {} with {what} within {:.1} mm for the return \
                     current",
                    name(board, v.net),
                    layer_name(board, top),
                    layer_name(board, bottom),
                    mm(coord(limit))
                ),
            });
        }
    }
    out
}

/// `true` if a two-pad part joins nets `a` and `b` within `reach` of `p`.
fn bridging_cap(board: &Board, a: NetId, b: NetId, p: Point, reach: Coord) -> bool {
    super::decoupling::capacitors(board).iter().any(|c| {
        (c.supply == a && c.ground == b || c.supply == b && c.ground == a)
            && board.pad_position(c.supply_pad).dist(p) <= coord(reach)
    }) && (policy::is_ground_name(name(board, a)) || policy::is_ground_name(name(board, b)))
}
