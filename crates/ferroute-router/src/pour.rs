// SPDX-License-Identifier: AGPL-3.0-only
//! Pour-continuity costs (INV-CONN-1 upstream of the refill).
//!
//! Copper of other nets on a layer that carries a *yielding* pour (one the pipeline refills
//! around the routed copper) narrows the pour; enough of it (a long track, a wall of vias
//! closer than the pour's neck width) splits it into islands and the refill then
//! disconnects pour pads. Two soft costs steer the search away from that:
//!
//! * a base `track` cost on every node of a pour layer inside the pour's fill, paid by
//!   every net except the pour's own (inner planes are for planes, signals prefer the
//!   outer layers);
//! * `avoid` regions (from a diagnosed split, `ferroute_drc::refill::pour_splits`) that
//!   cost extra for tracks *and* for vias crossing the layer.
//!
//! A third cost keeps the return current of fast nets short: a node with no ground or supply
//! plane beside it ([`bare_nodes`]) costs them `gap` extra, so they go round a gap or split
//! of their reference plane where the way round is short.
//!
//! Costs are multiplicative factors added to `1 + history` in the search; they never make a
//! node illegal, so legality and the exact oracle are unaffected.

use crate::grid::Grid;
use ferroute_board::{Board, LayerId, NetId};
use ferroute_drc::electrical::planes::Planes;
use ferroute_geom::{Coord, Point, Rect};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// Half the width of a hole in a plane that is still no gap (nm).
const HOLE: Coord = 750_000;

/// The bare track a crossing from one net's plane to another's counts for (nm).
const SPLIT: Coord = 1_500_000;

/// How far beside its terminals a fast net looks for a way round a gap (nm).
const WAY_ROUND: Coord = 10_000_000;

/// A region of a pour layer the router should avoid (soft).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PourAvoid {
    pub layer: LayerId,
    pub area: Rect,
    /// Extra cost factor per lattice step (tracks) or per via crossing (vias).
    pub cost: f32,
    /// The nets that pay (empty: every net except the pour's own).
    #[serde(default)]
    pub nets: Vec<NetId>,
}

/// An avoid region of specific nets in lattice indices.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct NetBox {
    pub layer: u32,
    pub i0: u32,
    pub j0: u32,
    pub i1: u32,
    pub j1: u32,
    pub cost: f32,
}

impl NetBox {
    fn covers(&self, l: u32, i: u32, j: u32) -> bool {
        self.layer == l && i >= self.i0 && i <= self.i1 && j >= self.j0 && j <= self.j1
    }
}

/// Per-node pour costs, indexed like the lattice.
#[derive(Clone, Debug, Default)]
pub struct PourCosts {
    /// Extra factor for a track node of a foreign net.
    pub track: Vec<f32>,
    /// Extra factor for a via crossing the node's layer (avoid regions only).
    pub via: Vec<f32>,
    /// Per lattice layer: the net of the pour on it (`NetId::NONE` for none / several).
    pub owner: Vec<NetId>,
    /// Net-specific avoid regions, sorted by net.
    pub by_net: Vec<(NetId, Vec<NetBox>)>,
    /// Extra factor for a track node of a fast net without a plane beside it (empty: none).
    pub bare: Vec<f32>,
    /// The nets that pay it, sorted.
    pub fast: Vec<NetId>,
}

impl PourCosts {
    /// Does `net` pay for a missing plane anywhere in the lattice box `(i0, j0, i1, j1)`?
    #[must_use]
    pub fn has_gap(&self, grid: &Grid, net: NetId, b: (u32, u32, u32, u32)) -> bool {
        PourView::new(self, net).fast
            && (0..grid.layers.len()).filter_map(|l| u32::try_from(l).ok()).any(|l| {
                (b.1..=b.3).any(|j| {
                    let row = grid.idx(b.0, j, l) as usize..=grid.idx(b.2, j, l) as usize;
                    self.bare[row].iter().any(|&c| c > 0.0)
                })
            })
    }
}

/// Search-window margin (lattice steps) that shows a fast net the way round a gap.
#[must_use]
pub fn way_round(grid: &Grid) -> u32 {
    u32::try_from(WAY_ROUND / grid.pitch).unwrap_or(0)
}

/// The costs as seen by one net's searches.
#[derive(Copy, Clone, Debug)]
pub struct PourView<'a> {
    pub costs: &'a PourCosts,
    pub net: NetId,
    pub boxes: &'a [NetBox],
    /// The net pays [`PourCosts::bare`].
    pub fast: bool,
}

impl<'a> PourView<'a> {
    /// View of `costs` for `net`.
    #[must_use]
    pub fn new(costs: &'a PourCosts, net: NetId) -> Self {
        let boxes = costs
            .by_net
            .binary_search_by_key(&net, |e| e.0)
            .map_or(&[][..], |k| costs.by_net[k].1.as_slice());
        let fast = !costs.bare.is_empty() && costs.fast.binary_search(&net).is_ok();
        Self { costs, net, boxes, fast }
    }

    fn boxed(&self, l: u32, i: u32, j: u32) -> f32 {
        self.boxes.iter().filter(|b| b.covers(l, i, j)).map(|b| b.cost).sum()
    }

    /// Penalty for the missing plane beside node `n`.
    #[inline]
    #[must_use]
    pub fn bare_pen(&self, n: u32) -> f32 {
        if self.fast { self.costs.bare[n as usize] } else { 0.0 }
    }

    /// Track-node penalty at node `n` (layer `l`, column `i`, row `j`).
    #[inline]
    #[must_use]
    pub fn track_pen(&self, n: u32, l: u32, i: u32, j: u32) -> f32 {
        let own = self.costs.owner[l as usize] == self.net;
        let base = if own { 0.0 } else { self.costs.track[n as usize] };
        base + self.bare_pen(n) + self.boxed(l, i, j)
    }

    /// Penalty for a via crossing layer `l` at `(i, j)` (node `n`).
    #[inline]
    #[must_use]
    pub fn via_pen(&self, n: u32, l: u32, i: u32, j: u32) -> f32 {
        let own = self.costs.owner[l as usize] == self.net;
        let base = if own { 0.0 } else { self.costs.via[n as usize] };
        base + self.boxed(l, i, j)
    }
}

/// Builds the costs; `None` when there is nothing to price (no yielding pour and no avoid
/// region), which keeps boards without refillable pours bit-identical.
#[must_use]
pub fn build(
    grid: &Grid,
    board: &Board,
    track_cost: f32,
    avoid: &[PourAvoid],
    gap_cost: f32,
) -> Option<PourCosts> {
    let nl = grid.layers.len();
    let mut owner = vec![NetId::NONE; nl];
    let mut seen = vec![false; nl];
    let mut track = vec![0.0f32; grid.len()];
    let mut via = vec![0.0f32; grid.len()];
    let mut any = false;
    for z in board.zones.iter().filter(|z| z.yields && !z.is_unfilled()) {
        for f in &z.fills {
            let Some(l) = grid.layers.iter().position(|&x| x == f.layer) else { continue };
            let lu = u32::try_from(l).unwrap_or(0);
            owner[l] = if seen[l] && owner[l] != z.net { NetId::NONE } else { z.net };
            seen[l] = true;
            if track_cost <= 0.0 {
                continue;
            }
            for p in &f.polys {
                let Some(bb) = p.bbox() else { continue };
                let Some((i0, j0, i1, j1)) = grid.index_range(bb) else { continue };
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        let pos: Point = grid.pos_ij(i, j);
                        if p.contains(pos) {
                            track[grid.idx(i, j, lu) as usize] = track_cost;
                            any = true;
                        }
                    }
                }
            }
        }
    }
    let mut by_net: Vec<(NetId, Vec<NetBox>)> = Vec::new();
    for a in avoid {
        let Some(l) = grid.layers.iter().position(|&x| x == a.layer) else { continue };
        let lu = u32::try_from(l).unwrap_or(0);
        let Some((i0, j0, i1, j1)) = grid.index_range(a.area) else { continue };
        if !a.nets.is_empty() {
            for &net in &a.nets {
                let b = NetBox { layer: lu, i0, j0, i1, j1, cost: a.cost };
                match by_net.binary_search_by_key(&net, |e| e.0) {
                    Ok(k) => by_net[k].1.push(b),
                    Err(k) => by_net.insert(k, (net, vec![b])),
                }
            }
            any = true;
            continue;
        }
        for j in j0..=j1 {
            for i in i0..=i1 {
                let n = grid.idx(i, j, lu) as usize;
                track[n] += a.cost;
                via[n] += a.cost;
                any = true;
            }
        }
    }
    let (fast, bare) = bare_costs(grid, board, gap_cost);
    any |= !bare.is_empty();
    any.then_some(PourCosts { track, via, owner, by_net, bare, fast })
}

/// The fast nets and what each node costs them for want of a plane beside it; both empty
/// where the board has no such net, no plane or no gap.
fn bare_costs(grid: &Grid, board: &Board, cost: f32) -> (Vec<NetId>, Vec<f32>) {
    let nets = (1..board.nets.len()).filter_map(|i| u32::try_from(i).ok()).map(NetId);
    let fast: Vec<NetId> =
        nets.filter(|&n| ferroute_drc::electrical::fast(board, n).is_some()).collect();
    if cost <= 0.0 || fast.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let bare = bare_nodes(grid, board);
    if bare.iter().all(|&b| b <= 0.0) {
        return (Vec::new(), Vec::new());
    }
    (fast, bare.into_iter().map(|b| b * cost).collect())
}

/// How bare each lattice node is: 1 where the reference layers of its layer have no ground or
/// supply plane, 0 over a plane. Holes narrower than twice [`HOLE`] in every direction (around
/// a via) do not count, nor do places where the board forbids pours on all of those layers:
/// that gap is intended. Between the planes of two nets the nodes add up to [`SPLIT`] of bare
/// track per crossing, however narrow the slit.
fn bare_nodes(grid: &Grid, board: &Board) -> Vec<f32> {
    let planes = Planes::of(board);
    if planes.is_empty() {
        return Vec::new();
    }
    let (ni, nj) = (grid.nx, grid.ny);
    let ring = i64::from(u32::try_from(HOLE / grid.pitch).unwrap_or(1).max(1));
    let diagonal = (ring * 7 + 9) / 10;
    let axes = [(ring, 0), (0, ring), (diagonal, diagonal), (diagonal, -diagonal)];
    // A crossing passes about 2 · ring nodes with the planes of two nets on either side.
    #[allow(clippy::cast_precision_loss)]
    let per_split = (SPLIT as f32 / grid.pitch as f32) / (2 * ring) as f32;
    let mut out = Vec::with_capacity(grid.len());
    for &layer in &grid.layers {
        let refs = planes.references(layer);
        let over: Vec<Option<NetId>> = (0..nj)
            .into_par_iter()
            .flat_map_iter(|j| (0..ni).map(move |i| (i, j)))
            .map(|(i, j)| {
                let p = grid.pos_ij(i, j);
                refs.iter().find_map(|r| planes.net_at(r.0, p))
            })
            .collect();
        let intended: Vec<&ferroute_board::Keepout> = board
            .keepouts
            .iter()
            .filter(|k| k.no_pours && refs.iter().all(|r| k.layers.contains(r.0)))
            .collect();
        // Off the lattice there is no plane either.
        let net_at = |i: i64, j: i64| {
            let (i, j) = (u32::try_from(i).ok()?, u32::try_from(j).ok()?);
            if i < ni && j < nj { over[(j * ni + i) as usize] } else { None }
        };
        out.extend((0..nj).flat_map(|j| (0..ni).map(move |i| (i, j))).map(|(i, j)| {
            let (ci, cj) = (i64::from(i), i64::from(j));
            let sides =
                || axes.iter().map(|&(x, y)| (net_at(ci + x, cj + y), net_at(ci - x, cj - y)));
            let gap = net_at(ci, cj).is_none() && sides().any(|s| s == (None, None));
            let split = sides().any(|(a, b)| a.is_some() && b.is_some() && a != b);
            if !(gap || split) || intended.iter().any(|k| k.area.contains(grid.pos_ij(i, j))) {
                return 0.0;
            }
            f32::from(gap).max(if split { per_split } else { 0.0 })
        }));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::{IslandRemoval, LayerSet, PadConnection, Zone, ZoneFill};
    use ferroute_geom::Polygon;

    fn grid() -> Grid {
        Grid::covering(
            Rect::new(Point::new(0, 0), Point::new(10_000, 10_000)),
            1_000,
            vec![LayerId(0), LayerId(1)],
        )
    }

    fn pour(net: NetId, layer: u8, yields: bool) -> Zone {
        let poly =
            Polygon::from_rect(Rect::new(Point::new(2_000, 2_000), Point::new(8_000, 8_000)));
        Zone {
            name: String::new(),
            net,
            layers: LayerSet::single(LayerId(layer)),
            outline: poly.clone(),
            cutouts: Vec::new(),
            fills: vec![ZoneFill { layer: LayerId(layer), polys: vec![poly] }],
            clearance: 200,
            min_thickness: 200,
            priority: 0,
            pad_connection: PadConnection::ThermalRelief,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::Always,
            yields,
            fixed: false,
        }
    }

    #[test]
    fn nothing_to_price_without_a_yielding_pour() {
        let mut b = Board::default();
        b.zones.push(pour(NetId(1), 1, false));
        assert!(build(&grid(), &b, 0.5, &[], 4.0).is_none());
    }

    #[test]
    fn foreign_nets_pay_on_the_pour_layer_only_inside_the_fill() {
        let g = grid();
        let mut b = Board::default();
        b.zones.push(pour(NetId(1), 1, true));
        let c = build(&g, &b, 0.5, &[], 4.0).unwrap();
        let inside = g.idx(5, 5, 1);
        let outside = g.idx(0, 0, 1);
        assert!((PourView::new(&c, NetId(2)).track_pen(inside, 1, 5, 5) - 0.5).abs() < 1e-6);
        assert_eq!(
            PourView::new(&c, NetId(1)).track_pen(inside, 1, 5, 5),
            0.0,
            "the pour's own net is exempt"
        );
        assert_eq!(PourView::new(&c, NetId(2)).track_pen(outside, 1, 0, 0), 0.0);
        assert_eq!(
            PourView::new(&c, NetId(2)).track_pen(g.idx(5, 5, 0), 0, 5, 5),
            0.0,
            "other layers are free"
        );
        assert_eq!(
            PourView::new(&c, NetId(2)).via_pen(inside, 1, 5, 5),
            0.0,
            "no avoid region: vias are not priced"
        );
    }

    #[test]
    fn avoid_regions_price_tracks_and_vias() {
        let g = grid();
        let mut b = Board::default();
        b.zones.push(pour(NetId(1), 1, true));
        let avoid = PourAvoid {
            layer: LayerId(1),
            area: Rect::new(Point::new(4_000, 4_000), Point::new(6_000, 6_000)),
            cost: 3.0,
            nets: Vec::new(),
        };
        let c = build(&g, &b, 0.5, &[avoid], 4.0).unwrap();
        let n = g.idx(5, 5, 1);
        assert!((PourView::new(&c, NetId(2)).track_pen(n, 1, 5, 5) - 3.5).abs() < 1e-6);
        assert!((PourView::new(&c, NetId(2)).via_pen(n, 1, 5, 5) - 3.0).abs() < 1e-6);
        assert_eq!(PourView::new(&c, NetId(1)).via_pen(n, 1, 5, 5), 0.0);
    }

    #[test]
    fn net_specific_regions_price_only_those_nets() {
        let g = grid();
        let mut b = Board::default();
        b.zones.push(pour(NetId(1), 1, true));
        let avoid = PourAvoid {
            layer: LayerId(1),
            area: Rect::new(Point::new(0, 0), Point::new(10_000, 10_000)),
            cost: 4.0,
            nets: vec![NetId(7)],
        };
        let c = build(&g, &b, 0.0, &[avoid], 4.0).unwrap();
        let n = g.idx(3, 3, 1);
        assert!((PourView::new(&c, NetId(7)).track_pen(n, 1, 3, 3) - 4.0).abs() < 1e-6);
        assert!((PourView::new(&c, NetId(7)).via_pen(n, 1, 3, 3) - 4.0).abs() < 1e-6);
        assert_eq!(PourView::new(&c, NetId(8)).track_pen(n, 1, 3, 3), 0.0);
        assert_eq!(PourView::new(&c, NetId(7)).track_pen(g.idx(3, 3, 0), 0, 3, 3), 0.0);
    }

    /// 10 × 10 mm at 0.25 mm pitch, signals on layer 0 over a ground pour on layer 1.
    fn over_ground(fill: Vec<Polygon>) -> (Grid, Board) {
        let g = Grid::covering(
            Rect::new(Point::new(0, 0), Point::new(10_000_000, 10_000_000)),
            250_000,
            vec![LayerId(0)],
        );
        let mut b = ferroute_board::builder::BoardBuilder::new(10_000_000, 10_000_000, 2);
        let gnd = b.net("GND");
        let mut b = b.build();
        let mut z = pour(gnd, 1, false);
        z.fills[0].polys = fill;
        b.zones.push(z);
        (g, b)
    }

    fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        Polygon::from_rect(Rect::new(
            Point::new(x0 * 100_000, y0 * 100_000),
            Point::new(x1 * 100_000, y1 * 100_000),
        ))
    }

    #[test]
    fn slits_are_gaps_and_via_holes_are_not() {
        // A slit 0.6 mm wide between two halves.
        let (g, b) = over_ground(vec![rect(0, 0, 47, 100), rect(53, 0, 100, 100)]);
        let bare = bare_nodes(&g, &b);
        assert!(bare[g.idx(20, 20, 0) as usize] > 0.0, "in the slit");
        assert!(bare[g.idx(10, 20, 0) as usize] <= 0.0, "over the plane");
        // A square hole 1.2 mm wide around (5, 5) mm: four rectangles around it.
        let (g, b) = over_ground(vec![
            rect(0, 0, 44, 100),
            rect(56, 0, 100, 100),
            rect(44, 0, 56, 44),
            rect(44, 56, 56, 100),
        ]);
        assert!(bare_nodes(&g, &b)[g.idx(20, 20, 0) as usize] <= 0.0, "a via hole");
    }

    #[test]
    fn a_split_between_two_planes_counts_as_bare_track_however_narrow() {
        let (g, mut b) = over_ground(vec![rect(0, 0, 50, 100)]);
        b.nets.push(b.nets[1].clone());
        b.nets[2].name = "+3V3".into();
        let mut z = pour(NetId(2), 1, false);
        z.fills[0].polys = vec![rect(51, 0, 100, 100)];
        b.zones.push(z);
        let bare = bare_nodes(&g, &b);
        let sum: f32 = (0..g.nx).map(|i| bare[g.idx(i, 20, 0) as usize]).sum();
        let mm = sum * 0.25;
        assert!((1.2..=2.0).contains(&mm), "one crossing counts {mm} mm");
    }
}
