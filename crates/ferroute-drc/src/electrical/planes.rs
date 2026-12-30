// SPDX-License-Identifier: AGPL-3.0-only
//! The reference planes of a board: poured copper of ground nets, and of supply
//! nets on layers that are mostly plane, and what of it lies next to a trace.

use crate::zones::{FillPoly, fill_polys};
use ferroute_board::rails::Rails;
use ferroute_board::{Board, LayerId, NetId};
use ferroute_geom::{Coord, Point};

/// Shortest interval (nm) kept when a trace is cut at plane edges.
const SHORTEST: f64 = 1_000.0;

/// Poured copper of ground nets, and of supply nets on layers that are mostly plane.
#[derive(Debug)]
pub struct Planes<'a> {
    fills: Vec<FillPoly<'a>>,
    layers: u8,
    /// Dielectric height between neighbouring copper layers `k` and `k + 1` (nm).
    heights: Vec<Coord>,
}

/// A stretch of a trace: from `t0` to `t1` (fractions of its length) over the plane of `net`,
/// or over no plane.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Stretch {
    pub t0: f64,
    pub t1: f64,
    pub net: Option<NetId>,
}

impl<'a> Planes<'a> {
    #[must_use]
    pub fn of(board: &'a Board) -> Self {
        let rails = Rails::of(board);
        let mut fills = fill_polys(board);
        fills.retain(|f| !board.zones[f.zone as usize].fixed && rails.kind(f.net).is_some());
        let layers = board.layer_count();
        // Supply copper is a plane where it shares a layer that is mostly plane; an area for
        // some parts, laid among the traces of a layer, carries no return current.
        let outline = board.outline.outer.area2().abs();
        let covered = |l: u8| -> i128 {
            fills.iter().filter(|f| f.layer.0 == l).map(|f| f.poly.area2().abs()).sum()
        };
        let mostly_plane: Vec<bool> = (0..layers).map(|l| covered(l) * 2 >= outline).collect();
        fills.retain(|f| rails.is_ground(f.net) || mostly_plane[usize::from(f.layer.0)]);
        let s = &board.stackup;
        let fallback = s.board_thickness / Coord::from(layers.max(2) - 1);
        let heights = (0..layers.saturating_sub(1))
            .map(|k| {
                s.dielectrics
                    .iter()
                    .find(|d| d.between == (LayerId(k), LayerId(k + 1)))
                    .map_or(fallback, |d| d.thickness)
            })
            .collect();
        Self { fills, layers, heights }
    }

    /// `true` if the board has no poured ground or supply copper at all.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.fills.is_empty()
    }

    fn has_plane(&self, layer: u8) -> bool {
        self.fills.iter().any(|f| f.layer.0 == layer)
    }

    /// Reference layers of a trace on `layer` with their distance: the first layer with a
    /// plane above and below it, nearest first (the lower layer on ties).
    #[must_use]
    pub fn references(&self, layer: LayerId) -> Vec<(LayerId, Coord)> {
        let gap = |a: u8, b: u8| -> Coord {
            self.heights[usize::from(a.min(b))..usize::from(a.max(b))].iter().sum()
        };
        let above = (0..layer.0).rev().find(|&l| self.has_plane(l));
        let below = (layer.0 + 1..self.layers).find(|&l| self.has_plane(l));
        let mut v: Vec<(LayerId, Coord)> =
            below.into_iter().chain(above).map(|l| (LayerId(l), gap(l, layer.0))).collect();
        v.sort_by_key(|&(_, h)| h);
        v
    }

    /// Net of the plane at `p` on `layer`.
    #[must_use]
    pub fn net_at(&self, layer: LayerId, p: Point) -> Option<NetId> {
        self.fills
            .iter()
            .find(|f| f.layer == layer && f.bbox.contains(p) && f.index.contains(p))
            .map(|f| f.net)
    }

    /// Cuts the straight trace `a → b` at the plane edges of `refs` and names the plane under
    /// each stretch (that of the nearest reference layer which has copper there).
    #[must_use]
    pub fn stretches(&self, refs: &[(LayerId, Coord)], a: Point, b: Point) -> Vec<Stretch> {
        let len = a.dist(b);
        if len < SHORTEST {
            return Vec::new();
        }
        let d = b - a;
        let on = ferroute_geom::Segment { a, b };
        let mut cuts = vec![0.0f64, 1.0];
        for f in self.fills.iter().filter(|f| refs.iter().any(|r| r.0 == f.layer)) {
            let bb = on.bbox();
            if bb.max.x < f.bbox.min.x
                || f.bbox.max.x < bb.min.x
                || bb.max.y < f.bbox.min.y
                || f.bbox.max.y < bb.min.y
            {
                continue;
            }
            for e in f.poly.edges() {
                let ed = e.b - e.a;
                let den = d.cross(ed);
                if den == 0 || !ferroute_geom::segments_intersect(on, e) {
                    continue;
                }
                #[allow(clippy::cast_precision_loss)]
                cuts.push((e.a - a).cross(ed) as f64 / den as f64);
            }
        }
        cuts.sort_by(f64::total_cmp);
        let mut out: Vec<Stretch> = Vec::new();
        let mut t0 = 0.0;
        for &t1 in &cuts[1..] {
            if (t1 - t0) * len < SHORTEST && t1 < 1.0 {
                continue;
            }
            let m = f64::midpoint(t0, t1);
            #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
            let p = Point::new(
                a.x + (d.x as f64 * m).round() as Coord,
                a.y + (d.y as f64 * m).round() as Coord,
            );
            let net = refs.iter().find_map(|r| self.net_at(r.0, p));
            match out.last_mut() {
                Some(last) if last.net == net => last.t1 = t1,
                _ => out.push(Stretch { t0, t1, net }),
            }
            t0 = t1;
        }
        out
    }
}
