// SPDX-License-Identifier: AGPL-3.0-only
//! Generative copper-pour fill: `fill = zone area − negatives`, computed from the board
//! alone (no stored fill is read except to learn which zones/layers exist), so copper that
//! was removed since the stored fill was made heals automatically.
//!
//! Per zone and fill layer (zones in descending `priority`, then index):
//!
//! 1. **Base** = outline − cut-outs, ∩ (board − holes) shrunk by the edge clearance,
//!    − `no_pours` keep-outs.
//! 2. **Same-net pad negatives** by the resolved thermal spec: `Solid` none, `None` pad ⊕
//!    clearance, `ThermalRelief` pad ⊕ gap.
//! 3. **Clearance negatives**: other-net copper (pads, tracks, arcs, vias, fixed copper
//!    graphics) grown by the zone clearance rule, foreign holes ⊕ hole clearance, fresh
//!    fills of higher-priority other-net zones (outlines at equal priority).
//! 4. **Thermal spokes** are added back for thermal pads where a spoke ends in the fill or
//!    meets that of another pad, then the clearance negatives are subtracted again.
//! 5. Min-thickness opening (with the spokes in, since other copper may pare one down), island
//!    policy, vertex thinning and hole bridging reuse the code of [`crate::refill`] (KiCad's DRC
//!    needs the same vertex hygiene).
//!
//! All negatives are conservative supersets (`circumscribed`, mitred `offset`), so the
//! fill is a subset of the legal fill. Pure and deterministic.

use crate::ItemRef;
use crate::refill::{CONVEX_GAP_NM, Ctx, Refill, VERTEX_GAP_NM};
use ferroute_board::custom::{ConstraintKind, ItemCtx, ItemType};
use ferroute_board::{Board, LayerId, NetId, PadConnection, PadShape, ZoneFill};
use ferroute_geom::boolean::{
    Region, SAFETY_NM, bridge, circumscribed, difference, intersection, offset, regions_of,
    simplify, union,
};
use ferroute_geom::{Angle, Coord, Point, Polygon, Rect};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};

/// KiCad draws the relief gap this much wider before it measures its spokes.
const RELIEF_TOLERANCE_NM: Coord = 5_000;

/// Generates the fill of every filled, non-fixed zone of `board` from scratch. The result
/// lists every such zone (changed or not), like [`crate::refill::refill_zones`] does for
/// the zones it changed.
#[must_use]
pub fn fill_zones(board: &Board) -> Refill {
    let mut out = Refill::default();
    let mut order: Vec<usize> = (0..board.zones.len())
        .filter(|&i| !board.zones[i].is_unfilled() && !board.zones[i].fixed)
        .collect();
    if order.is_empty() {
        return out;
    }
    order.sort_by(|&a, &b| board.zones[b].priority.cmp(&board.zones[a].priority).then(a.cmp(&b)));
    let items = crate::zones::pour_obstacles(board);
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
    let grid = crate::BucketGrid::new(&boxes, 2_000_000);
    // A fill depends on those of other zones on its own layer only: the layers run side by side.
    let layers: BTreeSet<LayerId> =
        order.iter().flat_map(|&zi| &board.zones[zi].fills).map(|f| f.layer).collect();
    let layers: Vec<LayerId> = layers.into_iter().collect();
    let filled: Vec<Vec<Filled>> = layers
        .into_par_iter()
        .map(|layer| {
            let mut fresh: BTreeMap<usize, Vec<Region>> = BTreeMap::new();
            let mut done = Vec::new();
            for (rank, &zi) in order.iter().enumerate() {
                let zone = &board.zones[zi];
                let ctx = Ctx { board, zone, items: &items, boxes: &boxes, grid: &grid };
                for (at, _) in zone.fills.iter().enumerate().filter(|(_, f)| f.layer == layer) {
                    let mut notes = Vec::new();
                    let (polys, kept) = layer_fill(&ctx, zi, layer, &fresh, &mut notes);
                    fresh.insert(zi, kept);
                    done.push(Filled { rank, at, fill: ZoneFill { layer, polys }, notes });
                }
            }
            done
        })
        .collect();
    let mut filled: Vec<Filled> = filled.into_iter().flatten().collect();
    filled.sort_by_key(|f| (f.rank, f.at));
    out.fills = order.iter().map(|&zi| (u32::try_from(zi).unwrap_or(u32::MAX), vec![])).collect();
    for f in filled {
        out.fills[f.rank].1.push(f.fill);
        out.notes.extend(f.notes);
    }
    out.fills.sort_by_key(|(zi, _)| *zi);
    out
}

/// Fill `at` of the zone that is filled as number `rank`.
struct Filled {
    rank: usize,
    at: usize,
    fill: ZoneFill,
    notes: Vec<String>,
}

/// `regions − clips − (outer − holes) of each holed region`.
fn subtract(regions: &[Region], clips: &[Polygon], holed: &[Region]) -> Vec<Region> {
    let mut r = difference(regions, clips);
    for h in holed {
        let outer = Polygon::new(h.outer.clone());
        let holes: Vec<Polygon> = h.holes.iter().map(|x| Polygon::new(x.clone())).collect();
        let inside_holes = intersection(&r, &regions_of(&holes));
        r = union(&difference(&r, &[outer]), &inside_holes);
    }
    r
}

/// Collects `regions` as clip polygons (outer rings) and holed regions.
fn add_negatives(regions: Vec<Region>, clips: &mut Vec<Polygon>, holed: &mut Vec<Region>) {
    for r in regions {
        if r.holes.is_empty() {
            clips.push(Polygon::new(r.outer));
        } else {
            holed.push(r);
        }
    }
}

fn bbox_of(regions: &[Region]) -> Option<Rect> {
    regions.iter().filter_map(Region::bbox).reduce(Rect::union)
}

/// One fill layer: polygons (bridged) and the kept regions (for lower-priority zones). `fresh`:
/// those of the zones before it, on the same layer.
fn layer_fill(
    ctx: &Ctx<'_>,
    zi: usize,
    layer: LayerId,
    fresh: &BTreeMap<usize, Vec<Region>>,
    notes: &mut Vec<String>,
) -> (Vec<Polygon>, Vec<Region>) {
    let (b, z) = (ctx.board, ctx.zone);
    let none = (Vec::new(), Vec::new());
    // 1. Base.
    let mut base = difference(&regions_of(std::slice::from_ref(&z.outline)), &z.cutouts);
    if b.outline.outer.pts.len() >= 3 {
        let edge =
            b.rules.edge_clearance.max(b.rules.max_custom_min(ConstraintKind::EdgeClearance));
        let inside = offset(
            &difference(&regions_of(std::slice::from_ref(&b.outline.outer)), &b.outline.holes),
            -(edge + SAFETY_NM),
        );
        base = intersection(&base, &inside);
    }
    let keepouts: Vec<Polygon> = b
        .keepouts
        .iter()
        .filter(|k| k.no_pours && k.layers.contains(layer))
        .map(|k| k.area.clone())
        .collect();
    base = difference(&base, &keepouts);
    let Some(bb) = bbox_of(&base) else { return none };

    // 2./3. Negatives.
    let reach = ctx.reach();
    let same = |net: NetId| net == z.net && z.net != NetId::NONE;
    let mut clr: Vec<Polygon> = Vec::new();
    let mut holed: Vec<Region> = Vec::new();
    let mut relief: Vec<Polygon> = Vec::new();
    let mut thermal_pads: Vec<usize> = Vec::new();
    let mut near: Vec<usize> =
        ctx.grid.query(bb.inflate(reach), ctx.boxes).into_iter().map(|k| k as usize).collect();
    near.sort_unstable();
    near.dedup();
    for k in near {
        let it = &ctx.items[k];
        if !it.layers.contains(layer) {
            continue;
        }
        let ictx = crate::item_ctx(b, it.item, it.net).shaped(&it.hull);
        if same(it.net) {
            let ItemRef::Pad(p) = it.item else { continue };
            let pad = b.pad(p);
            if let Some(h) = pad.hole_hull(b.footprints[pad.footprint.idx()].placement)
                && !pad.drill.is_some_and(|d| d.plated)
            {
                clr.push(circumscribed(&h, b.rules.hole_clearance));
            }
            let spec = z.thermal_for(b, p, layer);
            if spec.connection == PadConnection::Solid {
                continue;
            }
            if spec.connection == PadConnection::ThermalRelief {
                relief.push(circumscribed(&it.hull, spec.gap.max(0)));
                thermal_pads.push(k);
            } else {
                let req = crate::zones::zone_clearance(
                    b,
                    z,
                    crate::zones::zone_local_for(b, z.clearance, it.item),
                    (layer, None),
                    &ictx,
                );
                relief.push(circumscribed(&it.hull, req));
            }
            continue;
        }
        let req = crate::zones::zone_clearance(
            b,
            z,
            crate::zones::zone_local_for(b, z.clearance, it.item),
            (layer, None),
            &ictx,
        );
        clr.push(circumscribed(&it.hull, req));
        let hole = match it.item {
            ItemRef::Pad(p) => {
                let pad = b.pad(p);
                pad.hole_hull(b.footprints[pad.footprint.idx()].placement)
            }
            ItemRef::Via(v) => {
                let via = &b.vias[v as usize];
                Some(ferroute_geom::Hull::disk(via.pos, via.drill / 2))
            }
            _ => None,
        };
        if let Some(h) = hole {
            clr.push(circumscribed(&h, b.rules.hole_clearance.max(req)));
        }
    }
    // Other zones' copper.
    for (oi, o) in b.zones.iter().enumerate() {
        if oi == zi
            || same(o.net)
            || b.ties_net(u32::try_from(oi).unwrap_or(u32::MAX), z.net)
            || !o.layers.contains(layer) && !o.fixed
        {
            continue;
        }
        let req = crate::zones::zone_clearance(
            b,
            z,
            z.clearance,
            (layer, None),
            &ItemCtx::new(o.net, ItemType::Zone).named(&o.name),
        )
        .max(o.clearance);
        let grown = if o.fixed {
            let polys: Vec<Polygon> =
                o.fills.iter().filter(|f| f.layer == layer).flat_map(|f| f.polys.clone()).collect();
            offset(&regions_of(&polys), req)
        } else if o.is_unfilled() || !o.fills.iter().any(|f| f.layer == layer) {
            continue;
        } else if o.priority > z.priority
            && let Some(f) = fresh.get(&oi)
        {
            offset(f, req)
        } else if o.priority >= z.priority {
            offset(&regions_of(std::slice::from_ref(&o.outline)), req)
        } else {
            continue;
        };
        if bbox_of(&grown).is_some_and(|gb| gb.intersects(bb)) {
            add_negatives(grown, &mut clr, &mut holed);
        }
    }

    let mut regions = subtract(&base, &clr, &holed);
    regions = difference(&regions, &relief);
    let uncut = regions;
    let mut regions = ctx.open(uncut.clone());

    // 4. Thermal spokes.
    if !thermal_pads.is_empty() && !uncut.is_empty() {
        let mut spokes: Vec<(Polygon, Point)> = Vec::new();
        for &k in &thermal_pads {
            spokes_of(ctx, layer, k, &mut spokes);
        }
        let in_fill = ctx.opened(&uncut);
        // A spoke stays if it ends in the fill, or if it and the spoke of another pad end in each
        // other.
        let boxes: Vec<Option<Rect>> = spokes.iter().map(|(p, _)| p.bbox()).collect();
        let ends_in = |i: usize, j: usize| {
            boxes[j].is_some_and(|b| b.contains(spokes[i].1)) && spokes[j].0.contains(spokes[i].1)
        };
        let met = |i: usize| (0..spokes.len()).any(|j| j != i && ends_in(i, j) && ends_in(j, i));
        let kept: Vec<bool> =
            spokes.iter().enumerate().map(|(i, s)| in_fill(s.1) || met(i)).collect();
        let polys: Vec<Polygon> =
            spokes.iter().zip(&kept).filter(|&(_, &k)| k).map(|((p, _), _)| p.clone()).collect();
        if !polys.is_empty() {
            let sp = intersection(&regions_of(&polys), &base);
            regions = ctx.cut_necks(subtract(&union(&uncut, &sp), &clr, &holed));
        }
    }

    // 6. Finish. A starved relief stays as KiCad's own filler leaves it (the engine adds
    // a manual spoke); only near-coincident vertices are thinned out.
    regions = simplify(&regions, VERTEX_GAP_NM, CONVEX_GAP_NM, VERTEX_GAP_NM);
    let mut polys = Vec::new();
    let mut kept = Vec::new();
    for r in regions {
        if !ctx.keeps(&r, layer) {
            continue;
        }
        match bridge(&r) {
            Some(p) => {
                polys.push(p);
                kept.push(r);
            }
            None => notes.push(format!(
                "zone fill region dropped on layer {}: no hole bridge found",
                layer.0
            )),
        }
    }
    (polys, kept)
}

/// One thermal spoke axis of a pad: from the pad centre along `dir`, `half_width` either side.
/// The spoke ends at `len`, half the zone's minimum width past the relief gap; copper that
/// keeps clear of the axis up to `clear` leaves room for fill there.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SpokeAxis {
    pub centre: Point,
    pub dir: Angle,
    pub len: Coord,
    pub clear: Coord,
    pub half_width: Coord,
}

impl SpokeAxis {
    /// The point `along` nm from the centre on this axis.
    #[must_use]
    pub fn at(&self, along: Coord) -> Point {
        Point::new(along, 0).rotated(self.dir) + self.centre
    }
}

/// The four spoke axes KiCad's filler uses for thermal pad `pad` of `zone` (pad axes; 45°
/// off them for round pads), or none when the spoke would be thinner than the zone's
/// `min_thickness`. `hull` is the pad's copper hull on the layer.
#[must_use]
pub fn spoke_axes(
    b: &Board,
    (z, layer): (&ferroute_board::Zone, LayerId),
    p: ferroute_board::PadId,
    hull: &ferroute_geom::Hull,
) -> Vec<SpokeAxis> {
    let pad = b.pad(p);
    let fp = b.footprints[pad.footprint.idx()].placement;
    let spec = z.thermal_for(b, p, layer);
    let centre = pad.position(fp);
    let bb = hull.bbox();
    let small = match pad.shape {
        PadShape::Circle { diameter } => diameter,
        PadShape::Rect { w, h } | PadShape::Oval { w, h } | PadShape::RoundRect { w, h, .. } => {
            w.min(h)
        }
        PadShape::Convex { .. } => bb.width().min(bb.height()),
    };
    let w = spec.bridge_width.min(small);
    if w < z.min_thickness || w <= 0 {
        return Vec::new();
    }
    let circular = match pad.shape {
        PadShape::Circle { .. } => true,
        PadShape::Oval { w, h } => w == h,
        _ => false,
    };
    let rot = fp.rot.add(pad.local_rot);
    let first = if circular { 45.0 } else { 0.0 };
    let hw = w / 2;
    (0..4)
        .map(|q| {
            let dir = rot.add(Angle::from_degrees(first + 90.0 * f64::from(q)));
            let u = Point::new(1_000_000, 0).rotated(dir);
            // Extent of the pad copper along the spoke axis (rounded up: never short of the
            // edge).
            let proj = hull
                .pts
                .iter()
                .map(|pt| {
                    i128::from(pt.x - centre.x) * i128::from(u.x)
                        + i128::from(pt.y - centre.y) * i128::from(u.y)
                })
                .max()
                .unwrap_or(0);
            let extent = Coord::try_from((proj + 999_999) / 1_000_000).unwrap_or(0) + hull.radius;
            let gap = extent + spec.gap;
            let len = gap + RELIEF_TOLERANCE_NM + z.min_thickness / 2;
            SpokeAxis { centre, dir, len, clear: gap + hw, half_width: hw }
        })
        .collect()
}

/// Four candidate spokes of thermal pad `k`: `(rectangle, middle of its end)`.
fn spokes_of(ctx: &Ctx<'_>, layer: LayerId, k: usize, out: &mut Vec<(Polygon, Point)>) {
    let it = &ctx.items[k];
    let ItemRef::Pad(p) = it.item else { return };
    for a in spoke_axes(ctx.board, (ctx.zone, layer), p, &it.hull) {
        let (len, hw) = (a.len, a.half_width);
        let local =
            [Point::new(0, -hw), Point::new(len, -hw), Point::new(len, hw), Point::new(0, hw)];
        let poly = Polygon::new(local.iter().map(|&pt| pt.rotated(a.dir) + a.centre).collect());
        out.push((poly, a.at(len)));
    }
}
