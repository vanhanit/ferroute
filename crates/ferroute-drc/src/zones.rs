// SPDX-License-Identifier: AGPL-3.0-only
//! Copper pours: the stored fill polygons of `Board::zones` as copper.
//!
//! Fill polygons are non-convex, so they are tested exactly against item hulls with
//! `Polygon::hull_violates` (no approximation). Only the fill KiCad stored counts;
//! an unfilled zone contributes nothing.

use crate::connectivity::CONTACT_TOLERANCE;
use crate::{BucketGrid, CopperItem, ItemRef, Severity, Violation, ViolationKind};
use ferroute_board::custom::{ItemCtx, ItemType};
use ferroute_board::{Board, LayerId, NetId};
use ferroute_geom::polyindex::PolyIndex;
use ferroute_geom::{Coord, Polygon, Rect};
use rayon::prelude::*;

/// Slack (nm) granted to pre-existing copper against KiCad's polygonised fills.
pub const FILL_TOLERANCE: Coord = 1_000;

/// One stored fill polygon of a zone.
#[derive(Clone, Debug)]
pub struct FillPoly<'a> {
    /// Index into `Board::zones`.
    pub zone: u32,
    pub net: NetId,
    pub layer: LayerId,
    /// The zone's own clearance to other-net copper.
    pub clearance: Coord,
    pub poly: &'a Polygon,
    pub bbox: Rect,
    /// Exact spatial index of `poly` (same answers as the naive `Polygon` methods).
    pub index: PolyIndex<'a>,
}

/// Every stored fill polygon of the board in zone order (deterministic).
#[must_use]
pub fn fill_polys(board: &Board) -> Vec<FillPoly<'_>> {
    let mut out = Vec::new();
    for (zi, z) in board.zones.iter().enumerate() {
        for (layer, poly) in z.fill_polys() {
            let Some(bbox) = poly.bbox() else { continue };
            out.push(FillPoly {
                zone: u32::try_from(zi).unwrap_or(u32::MAX),
                net: z.net,
                layer,
                clearance: z.clearance,
                poly,
                bbox,
                index: PolyIndex::new(poly),
            });
        }
    }
    out
}

/// The fills that are obstacles and are clearance-checked: those of zones that do not
/// yield (a yielding zone is refilled around routed copper, see [`crate::refill`]).
#[must_use]
pub fn obstacle_fills(board: &Board) -> Vec<FillPoly<'_>> {
    let mut f = fill_polys(board);
    f.retain(|p| !board.zones[p.zone as usize].yields);
    f
}

/// Required gap between copper of net `zone_net` poured on `layer` by a zone whose own
/// `(connect_pads (clearance ..))` is `zone_local`, and the item `other` (its kind may be
/// unknown: kind-dependent rules then apply conservatively). As KiCad 10
/// (`DRC_ENGINE::EvalRules`): a custom rule that certainly matches wins outright; otherwise
/// the zone's own clearance is max'ed with the rules engine value (net classes, pad and
/// footprint overrides, rules that may match). `within` is a box the copper does not leave,
/// if known (for rules about places). The DRC and the refill both use this.
#[must_use]
pub fn zone_clearance(
    board: &Board,
    zone_net: NetId,
    zone_local: Coord,
    (layer, within): (LayerId, Option<Rect>),
    other: &ItemCtx<'_>,
) -> Coord {
    let a = ItemCtx { within, ..ItemCtx::new(zone_net, ItemType::Zone) }.on(layer);
    let b = other.on(layer);
    let r = board.rules.clearance_for(board, &a, &b);
    if board.rules.clearance_rule_decides(board, &a, &b) { r } else { r.max(zone_local) }
}

/// The zone's own clearance as it applies to `item`: none for a bare NPTH hole (KiCad
/// tests it with the hole-clearance rule, where local clearances are not max'ed).
#[must_use]
pub fn zone_local_for(board: &Board, zone_local: Coord, item: ItemRef) -> Coord {
    match item {
        ItemRef::Pad(p) if board.pad(p).is_bare_hole() => 0,
        _ => zone_local,
    }
}

/// Required gap between fill `f` and an item of net `other` (see [`zone_clearance`]).
#[must_use]
pub fn required_clearance(board: &Board, f: &FillPoly<'_>, other: &ItemCtx<'_>) -> Coord {
    zone_clearance(board, f.net, f.clearance, (f.layer, Some(f.bbox)), other)
}

/// No pair of items owes more than this, a zone's own clearance aside.
fn largest_clearance(board: &Board) -> Coord {
    let kind = ferroute_board::custom::ConstraintKind::Clearance;
    board.rules.max_clearance().max(board.rules.max_custom_min(kind))
}

/// Fill-vs-copper clearance and short violations (other-net copper only).
#[must_use]
pub fn check_fills(board: &Board, items: &[CopperItem]) -> Vec<Violation> {
    let fills = obstacle_fills(board);
    if fills.is_empty() || items.is_empty() {
        return Vec::new();
    }
    let any = largest_clearance(board);
    let reach = fills.iter().map(|f| f.clearance).max().unwrap_or(0).max(any) + 1;
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);
    fills
        .par_iter()
        .flat_map_iter(|f| {
            let mut out = Vec::new();
            for k in grid.query(f.bbox.inflate(reach), &boxes) {
                let it = &items[k as usize];
                if (it.net == f.net && f.net != NetId::NONE) || !it.layers.contains(f.layer) {
                    continue;
                }
                if it.net != NetId::NONE && board.tied_net(f.zone, f.layer, &it.hull) == it.net {
                    continue;
                }
                // Which clearance the rules ask for only matters for copper near the fill.
                if !f.index.hull_violates(&it.hull, any.max(f.clearance)) {
                    continue;
                }
                let req = zone_clearance(
                    board,
                    f.net,
                    zone_local_for(board, f.clearance, it.item),
                    (f.layer, Some(f.bbox)),
                    &crate::item_ctx(board, it.item, it.net).shaped(&it.hull),
                );
                // KiCad's stored fill is a polygon approximation of the true pour (arc
                // flattening, sub-micron rounding): pre-existing copper gets a small
                // tolerance, anything ferroute adds is held to the exact value.
                let eff = if it.introduced { req } else { (req - FILL_TOLERANCE).max(0) };
                if !f.index.hull_violates(&it.hull, eff) {
                    continue;
                }
                let overlap = f.index.hull_violates(&it.hull, 0);
                out.push(Violation {
                    kind: if overlap { ViolationKind::Short } else { ViolationKind::Clearance },
                    a: it.item,
                    b: Some(ItemRef::Zone(f.zone)),
                    layer: Some(f.layer),
                    at: it.bbox.center(),
                    actual: gap(f.poly, it, overlap),
                    required: req,
                    introduced: it.introduced,
                    severity: Severity::Error,
                });
            }
            out
        })
        .collect()
}

/// Gap in nm between the polygon and the item (reporting only; 0 on overlap).
fn gap(poly: &Polygon, it: &CopperItem, overlap: bool) -> f64 {
    if overlap {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for e in poly.edges() {
        let h = ferroute_geom::Hull::capsule(e.a, e.b, 0);
        best = best.min(it.hull.distance(&h));
    }
    best
}

/// Number of fill polygons (nodes appended after the items in connectivity graphs).
#[must_use]
pub fn fill_count(board: &Board) -> usize {
    board.zones.iter().map(|z| z.fill_polys().count()).sum()
}

/// Pairs `(a, b)` to union for connectivity: fill nodes are numbered
/// `items.len() + k` in [`fill_polys`] order. Links fills to same-net items touching them
/// (pads only when the zone's pad connection allows it) and overlapping same-net fills.
#[must_use]
pub fn fill_links(board: &Board, items: &[CopperItem]) -> Vec<(u32, u32)> {
    let fills = fill_polys(board);
    let base = items.len();
    let node = |k: usize| u32::try_from(base + k).unwrap_or(u32::MAX);
    let mut links = Vec::new();
    if fills.is_empty() {
        return links;
    }
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);
    for (k, f) in fills.iter().enumerate() {
        if f.net == NetId::NONE {
            continue;
        }
        let zone = &board.zones[f.zone as usize];
        for i in grid.query(f.bbox.inflate(CONTACT_TOLERANCE), &boxes) {
            let it = &items[i as usize];
            if it.net != f.net || !it.layers.contains(f.layer) {
                continue;
            }
            if let ItemRef::Pad(p) = it.item
                && !zone.joins_pad(board, p)
            {
                continue;
            }
            if f.index.hull_violates(&it.hull, CONTACT_TOLERANCE) {
                links.push((i, node(k)));
            }
        }
        for (j, g) in fills.iter().enumerate().skip(k + 1) {
            if g.net == f.net
                && g.layer == f.layer
                && f.bbox.intersects(g.bbox)
                && f.index.intersects(&g.index)
            {
                links.push((node(k), node(j)));
            }
        }
    }
    links
}

/// `true` when copper `hull` of `net` on any of `layers` comes closer than the pair
/// clearance to a fill of another net (exact; for the router's optimisation passes).
/// `at_least` is a clearance `hull` owes whatever the rules say about where it is.
#[must_use]
pub fn conflicts(
    board: &Board,
    fills: &[FillPoly<'_>],
    hull: &ferroute_geom::Hull,
    layers: ferroute_board::LayerSet,
    net: NetId,
    at_least: Coord,
) -> bool {
    if fills.is_empty() {
        return false;
    }
    let bb = hull.bbox();
    let any = largest_clearance(board);
    // The item's kind is unknown here: kind-dependent rules apply conservatively.
    let other = ItemCtx { net: Some(net), ..ItemCtx::UNKNOWN }.shaped(hull);
    fills.iter().any(|f| {
        if (f.net == net && net != NetId::NONE) || !layers.contains(f.layer) {
            return false;
        }
        // The rules are asked last: that is slow, and few fills are near.
        let near = |req| f.bbox.inflate(req).intersects(bb) && f.index.hull_violates(hull, req);
        near(any.max(f.clearance).max(at_least))
            && near(required_clearance(board, f, &other).max(at_least))
            && (net == NetId::NONE || board.tied_net(f.zone, f.layer, hull) != net)
    })
}
