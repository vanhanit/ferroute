// SPDX-License-Identifier: AGPL-3.0-only
//! Copper-pour refill: recompute stored zone fills around the copper routing added.
//!
//! For every zone polygon that new (or moved) other-net copper reaches:
//!
//! 1. `new = old − ⋃ circumscribed(item ⊕ max(zone clearance, pair clearance))`. The
//!    obstacle polygons *contain* the true keep-out region
//!    ([`ferroute_geom::boolean::circumscribed`]), so the new fill is a subset of the legal
//!    fill (INV-DRC-1 spirit). Same-net copper is never cut.
//! 2. KiCad-like cleanup: a morphological opening by `min_thickness` drops slivers and
//!    thin necks (the result is intersected with the pre-opening fill, so it only ever
//!    shrinks), then islands connected to no same-net pad/via/track are removed according to
//!    the zone's island mode.
//!
//! 3. Thermal reliefs: a pad whose relief had at least `min_resolved_spokes` spokes before the
//!    cut but would be *starved* (1 spoke, KiCad `starved_thermal`) after it is isolated from
//!    the fill (the fill within [`crate::thermal::CUT_RADIUS`] of the pad is removed) and a
//!    note is recorded. The pad then counts as disconnected from the pour, so INV-CONN-1 is
//!    enforced by the same mechanism as every other refill disconnect
//!    (`refill_disconnects` / [`pour_splits`] and the engine's repair/fallback) instead of a
//!    silent starved relief that KiCad's DRC rejects.
//!
//! Polygons no obstacle touches keep their stored vertices byte for byte, and zones with no
//! change are not reported. The function is pure and deterministic.

use crate::connectivity::CONTACT_TOLERANCE;
use crate::{BucketGrid, CopperItem, ItemRef, copper_items};
use ferroute_board::{Board, IslandRemoval, LayerId, NetId, PadConnection, Zone, ZoneFill};
use ferroute_geom::boolean::{
    ANY_SWEEPS, Region, SAFETY_NM, bridge, circumscribed, difference, intersection, offset,
    offset_bevel, regions_of, simplify, union,
};
use ferroute_geom::{Coord, Polygon, Rect};

/// Smallest distance between consecutive vertices of a refilled polygon: KiCad 10
/// triangulates stored fills for its DRC and misreads near-coincident vertices (a few nm
/// apart) as overlaps. Below this gap a vertex goes whatever its turn.
pub const VERTEX_GAP_NM: Coord = 20;

/// Convex vertices (cutting them only removes copper) closer than this to a neighbour go.
pub const CONVEX_GAP_NM: Coord = 1_000;

/// Extra erosion of a refilled fill: covers the boundary drift of the turn-independent
/// vertex drops (`ANY_SWEEPS * VERTEX_GAP_NM`), sliver holes filled up to an inradius of
/// `VERTEX_GAP_NM` (boolean artefacts KiCad's triangulation mishandles) and vertex rounding.
#[allow(clippy::cast_possible_wrap)]
const THIN_MARGIN_NM: Coord = ANY_SWEEPS as Coord * VERTEX_GAP_NM + VERTEX_GAP_NM + SAFETY_NM + 7;

/// Thin-out / thermal-relief rounds per fill polygon (each isolating round removes copper,
/// so it converges; a pad isolated last is cut by a polygon, not a boolean sliver).
pub(crate) const RELIEF_ROUNDS: usize = 4;

/// Result of [`refill_zones`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Refill {
    /// `(index into Board::zones, every fill of that zone)` for each zone that changed.
    pub fills: Vec<(u32, Vec<ZoneFill>)>,
    /// Human-readable notes (regions dropped because no hole bridge exists, …).
    pub notes: Vec<String>,
}

/// The fill of zone `zi` on `layer` with pad `pad` isolated from it: everything within
/// [`crate::thermal::CUT_RADIUS`] of the pad's copper is cut away (a pad with no spoke is
/// never a starved relief; it shows up as an open connection instead). Used as the last
/// resort when a final result would carry an introduced starved relief.
#[must_use]
pub fn isolate_pad(
    board: &Board,
    zi: usize,
    layer: LayerId,
    pad: ferroute_board::PadId,
) -> Vec<Polygon> {
    let zone = &board.zones[zi];
    let polys: Vec<Polygon> = zone
        .fills
        .iter()
        .filter(|f| f.layer == layer)
        .flat_map(|f| f.polys.iter().cloned())
        .collect();
    let p = board.pad(pad);
    let hull = p.hull(board.footprints[p.footprint.idx()].placement);
    let cut = difference(&regions_of(&polys), &[circumscribed(&hull, crate::thermal::CUT_RADIUS)]);
    simplify(&cut, VERTEX_GAP_NM, CONVEX_GAP_NM, VERTEX_GAP_NM).iter().filter_map(bridge).collect()
}

/// Recomputes the fills of every zone of `board` (the board *after* routing).
#[must_use]
pub fn refill_zones(board: &Board) -> Refill {
    let mut out = Refill::default();
    if board.zones.iter().all(Zone::is_unfilled) {
        return out;
    }
    let items = copper_items(board);
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);
    let lk = crate::thermal::Lookup::new(board, &items);
    for (zi, zone) in board.zones.iter().enumerate() {
        if zone.is_unfilled() || zone.fixed {
            continue;
        }
        let ctx = Ctx { board, zone, items: &items, boxes: &boxes, grid: &grid, lk: &lk };
        let mut changed = false;
        let mut fills = Vec::with_capacity(zone.fills.len());
        for f in &zone.fills {
            let (polys, ch) = ctx.refill_layer(f, &mut out.notes);
            changed |= ch;
            fills.push(ZoneFill { layer: f.layer, polys });
        }
        if changed {
            out.fills.push((u32::try_from(zi).unwrap_or(u32::MAX), fills));
        }
    }
    out
}

pub(crate) struct Ctx<'a> {
    pub(crate) board: &'a Board,
    pub(crate) zone: &'a Zone,
    pub(crate) items: &'a [CopperItem],
    pub(crate) boxes: &'a [Rect],
    pub(crate) grid: &'a BucketGrid,
    pub(crate) lk: &'a crate::thermal::Lookup<'a>,
}

impl Ctx<'_> {
    pub(crate) fn reach(&self) -> Coord {
        self.zone.clearance.max(self.board.rules.max_clearance_for_net(self.board, self.zone.net))
            + 4 * SAFETY_NM
            + 1
    }

    /// Indices of items of other nets on `layer` whose box meets `bb` inflated by the reach.
    pub(crate) fn nearby(&self, bb: Rect, layer: LayerId) -> Vec<usize> {
        let mut v: Vec<usize> = self
            .grid
            .query(bb.inflate(self.reach()), self.boxes)
            .into_iter()
            .map(|k| k as usize)
            .filter(|&k| {
                let it = &self.items[k];
                it.layers.contains(layer)
                    && !(it.net == self.zone.net && self.zone.net != NetId::NONE)
            })
            .collect();
        v.sort_unstable();
        v
    }

    fn obstacles(&self, poly: &Polygon, bb: Rect, layer: LayerId) -> Vec<Polygon> {
        self.nearby(bb, layer)
            .into_iter()
            .filter_map(|k| {
                let it = &self.items[k];
                let req = crate::zones::zone_clearance(
                    self.board,
                    self.zone.net,
                    crate::zones::zone_local_for(self.board, self.zone.clearance, it.item),
                    layer,
                    &crate::item_ctx(self.board, it.item, it.net),
                );
                let c = circumscribed(&it.hull, req);
                (c.bbox()?.intersects(bb) && poly.intersects(&c)).then_some(c)
            })
            .collect()
    }

    /// New polygons of one fill layer and whether anything changed.
    fn refill_layer(&self, fill: &ZoneFill, notes: &mut Vec<String>) -> (Vec<Polygon>, bool) {
        let grow = self.regrow(fill.layer);
        if !grow.is_empty() {
            // Ripped copper left stale cut-outs: the whole layer is recomputed from the old
            // fill plus the regrowable area.
            let old = regions_of(&fill.polys);
            let base = union(&old, &grow);
            let Some(bb) = base.iter().filter_map(Region::bbox).reduce(|a, b| a.union(b)) else {
                return (Vec::new(), !fill.polys.is_empty());
            };
            let obs = self.obstacles_in(bb, fill.layer);
            let mut out = Vec::new();
            self.cut(&old, &base, &obs, fill.layer, notes, &mut out);
            return (out, true);
        }
        let mut out = Vec::with_capacity(fill.polys.len());
        let mut changed = false;
        for poly in &fill.polys {
            let Some(bb) = poly.bbox() else { continue };
            let obs = self.obstacles(poly, bb, fill.layer);
            if obs.is_empty() {
                out.push(poly.clone());
                continue;
            }
            changed = true;
            let old = regions_of(std::slice::from_ref(poly));
            self.cut(&old, &old, &obs, fill.layer, notes, &mut out);
        }
        (out, changed)
    }

    /// `base` minus the obstacles, opened, thinned, relieved, island-filtered and bridged
    /// into `out`. `old` is the fill before (the thermal relief reference).
    fn cut(
        &self,
        old: &[Region],
        base: &[Region],
        obs: &[Polygon],
        layer: LayerId,
        notes: &mut Vec<String>,
        out: &mut Vec<Polygon>,
    ) {
        let mut regions = difference(base, obs);
        regions = self.open(regions);
        // Thin out near-coincident vertices (they break KiCad's fill triangulation, which
        // its DRC collides against; `simplify` only removes copper). The relief check
        // judges the final geometry: an isolating cut adds boolean vertices, so thin out
        // again and re-check until no pad needs isolating.
        for _ in 0..RELIEF_ROUNDS {
            regions = simplify(&regions, VERTEX_GAP_NM, CONVEX_GAP_NM, VERTEX_GAP_NM);
            let isolated = notes.len();
            regions = self.relieve(Some(old), regions, obs, layer, notes);
            if notes.len() == isolated {
                break;
            }
        }
        for r in regions {
            if !self.keeps(&r, layer) {
                continue;
            }
            match bridge(&r) {
                Some(p) => out.push(p),
                None => notes.push(format!(
                    "zone fill region dropped on layer {}: no hole bridge found",
                    layer.0
                )),
            }
        }
    }

    /// Obstacles of other nets on `layer` whose clearance shape meets `bb`.
    fn obstacles_in(&self, bb: Rect, layer: LayerId) -> Vec<Polygon> {
        self.nearby(bb, layer)
            .into_iter()
            .filter_map(|k| {
                let it = &self.items[k];
                let req = crate::zones::zone_clearance(
                    self.board,
                    self.zone.net,
                    crate::zones::zone_local_for(self.board, self.zone.clearance, it.item),
                    layer,
                    &crate::item_ctx(self.board, it.item, it.net),
                );
                let c = circumscribed(&it.hull, req);
                c.bbox()?.intersects(bb).then_some(c)
            })
            .collect()
    }

    /// Area the fill on `layer` may grow back into: where other nets' copper was ripped
    /// up (padded by the zone's reach, which covers every clearance cut-out it left),
    /// inside the zone outline but outside its cut-outs, inside the board edge minus the
    /// edge clearance, and never into no-pour rule areas, other nets' pours, the thermal
    /// relief gaps of the zone's own pads, its unconnected pads or foreign holes.
    fn regrow(&self, layer: LayerId) -> Vec<Region> {
        let (b, z) = (self.board, self.zone);
        let Some(zb) = z.outline.bbox() else { return Vec::new() };
        let reach = self.reach();
        let vacated: Vec<Polygon> = b
            .vacated
            .iter()
            .filter(|v| v.layers.contains(layer) && !(v.net == z.net && z.net != NetId::NONE))
            .map(|v| circumscribed(&v.hull, reach))
            .filter(|p| p.bbox().is_some_and(|pb| pb.intersects(zb)))
            .collect();
        if vacated.is_empty() {
            return Vec::new();
        }
        let zone_area = difference(&regions_of(std::slice::from_ref(&z.outline)), &z.cutouts);
        let edge = b
            .rules
            .edge_clearance
            .max(b.rules.max_custom_min(ferroute_board::custom::ConstraintKind::EdgeClearance));
        let inside = offset(
            &difference(&regions_of(std::slice::from_ref(&b.outline.outer)), &b.outline.holes),
            -(edge + SAFETY_NM),
        );
        let allowed = intersection(&zone_area, &inside);
        let grow = intersection(&regions_of(&vacated), &allowed);
        if grow.is_empty() {
            return grow;
        }
        difference(&grow, &self.no_grow(layer))
    }

    /// Shapes regrowth must stay out of on `layer` (see [`Self::regrow`]).
    fn no_grow(&self, layer: LayerId) -> Vec<Polygon> {
        let (b, z) = (self.board, self.zone);
        let mut out: Vec<Polygon> = b
            .keepouts
            .iter()
            .filter(|k| k.no_pours && k.layers.contains(layer))
            .map(|k| k.area.clone())
            .collect();
        // Other nets' pours on this layer, grown by the largest clearance (mitred: a superset).
        let clr = self.reach();
        for other in b.zones.iter().filter(|o| o.net != z.net || z.net == NetId::NONE) {
            for f in other.fills.iter().filter(|f| f.layer == layer) {
                let grown = offset(&regions_of(&f.polys), clr);
                out.extend(grown.into_iter().map(|r| Polygon::new(r.outer)));
            }
        }
        for it in self.items.iter().filter(|it| it.layers.contains(layer)) {
            let ItemRef::Pad(p) = it.item else { continue };
            let pad = b.pad(p);
            let fp = b.footprints[pad.footprint.idx()].placement;
            if it.net == z.net && z.net != NetId::NONE {
                // The zone's own pads keep their stored relief (or isolation) geometry.
                let spec = z.thermal_for(b, p);
                let keep = match spec.connection {
                    PadConnection::Solid => None,
                    PadConnection::None => Some(z.clearance.max(clr)),
                    PadConnection::ThermalRelief | PadConnection::ThruHoleOnly => {
                        Some(spec.gap.max(z.clearance) + 4 * SAFETY_NM)
                    }
                };
                if let Some(d) = keep {
                    out.push(circumscribed(&it.hull, d));
                }
            }
            if let Some(h) = pad.hole_hull(fp)
                && (!pad.drill.is_some_and(|d| d.plated) || it.net != z.net)
            {
                out.push(circumscribed(&h, b.rules.hole_clearance.max(clr)));
            }
        }
        for v in b.vias.iter().filter(|v| v.layers.contains(layer) && v.net != z.net) {
            out.push(circumscribed(
                &ferroute_geom::Hull::disk(v.pos, v.drill / 2),
                b.rules.hole_clearance.max(clr),
            ));
        }
        out
    }

    /// Isolates pads whose thermal relief the cut would leave starved (see the module doc).
    /// With `old`, only pads that had enough spokes there; without (a fill generated from
    /// scratch has no "before"), every starved pad.
    pub(crate) fn relieve(
        &self,
        old: Option<&[Region]>,
        mut regions: Vec<Region>,
        obs: &[Polygon],
        layer: LayerId,
        notes: &mut Vec<String>,
    ) -> Vec<Region> {
        use crate::thermal::{CUT_RADIUS, is_thermal};
        if self.zone.net == NetId::NONE || obs.is_empty() {
            return regions;
        }
        let Some(bb) =
            old.unwrap_or(&regions).iter().filter_map(Region::bbox).reduce(|a, b| a.union(b))
        else {
            return regions;
        };
        let obs_boxes: Vec<Rect> = obs.iter().filter_map(Polygon::bbox).collect();
        let mut pads: Vec<usize> = self
            .grid
            .query(bb, self.boxes)
            .into_iter()
            .map(|k| k as usize)
            .filter(|&k| {
                let it = &self.items[k];
                matches!(it.item, ItemRef::Pad(_))
                    && it.net == self.zone.net
                    && it.layers.contains(layer)
                    && is_thermal(self.board, self.zone, it)
                    && obs_boxes.iter().any(|o| o.intersects(it.bbox.inflate(CUT_RADIUS * 2)))
            })
            .collect();
        pads.sort_unstable();
        for k in pads {
            let pad = &self.items[k];
            let Some(now) = self.lk.spokes(self.zone, layer, pad, &regions) else { continue };
            if !now.starved() {
                continue;
            }
            if let Some(old) = old {
                let Some(was) = self.lk.spokes(self.zone, layer, pad, old) else { continue };
                if was.effective() < crate::thermal::MIN_RESOLVED_SPOKES {
                    continue;
                }
            }
            regions = difference(&regions, &[circumscribed(&pad.hull, CUT_RADIUS)]);
            if let ItemRef::Pad(p) = pad.item {
                let pd = self.board.pad(p);
                notes.push(format!(
                    "thermal relief of pad {}.{} on layer {} would be starved ({} of {} spokes); pad isolated from the fill",
                    self.board.footprints[pd.footprint.idx()].reference,
                    pd.number,
                    layer.0,
                    now.effective(),
                    crate::thermal::MIN_RESOLVED_SPOKES
                ));
            }
        }
        regions
    }

    /// Morphological opening by the zone's `min_thickness` (never grows the copper).
    pub(crate) fn open(&self, regions: Vec<Region>) -> Vec<Region> {
        let t = self.zone.min_thickness;
        if regions.is_empty() {
            return regions;
        }
        if t <= 10 {
            return offset(&regions, -THIN_MARGIN_NM);
        }
        let r = (t - 10) / 2;
        // Bevelled grow: a mitred one would restore the acute tips of a neck between two
        // round obstacles and leave necks KiCad's own fill removes.
        // The bevelled grow never passes the true (round) opening, and the extra erosion
        // absorbs vertex rounding, so the result lies inside `regions` without a final
        // intersection (which would put vertices nanometres apart along every edge).
        // `THIN_MARGIN_NM` also leaves room for the vertex thinning of `simplify`.
        offset_bevel(&offset(&regions, -(r + THIN_MARGIN_NM)), r)
    }

    /// Island policy: `true` when the region stays.
    pub(crate) fn keeps(&self, r: &Region, layer: LayerId) -> bool {
        match self.zone.islands {
            IslandRemoval::Never => true,
            IslandRemoval::Always => self.connected(r, layer),
            IslandRemoval::BelowArea(a) => r.area2() >= 2 * a || self.connected(r, layer),
        }
    }

    /// `true` when a same-net pad (allowed to join by the zone), track, arc or via on
    /// `layer` touches the region.
    fn connected(&self, r: &Region, layer: LayerId) -> bool {
        if self.zone.net == NetId::NONE {
            return false;
        }
        let Some(bb) = r.bbox() else { return false };
        let outer = Polygon::new(r.outer.clone());
        let holes: Vec<Polygon> = r.holes.iter().map(|h| Polygon::new(h.clone())).collect();
        self.grid.query(bb.inflate(CONTACT_TOLERANCE), self.boxes).into_iter().any(|k| {
            let it = &self.items[k as usize];
            if it.net != self.zone.net || !it.layers.contains(layer) {
                return false;
            }
            if let ItemRef::Pad(p) = it.item
                && !self.zone.joins_pad(self.board, p)
            {
                return false;
            }
            outer.hull_violates(&it.hull, CONTACT_TOLERANCE)
                && !holes
                    .iter()
                    .any(|h| h.contains_hull_with_clearance(&it.hull, CONTACT_TOLERANCE))
        })
    }
}

/// A foreign item that walls a pour: within neck reach of two or more separated parts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cutter {
    pub item: ItemRef,
    pub net: NetId,
    pub layer: LayerId,
    pub bbox: Rect,
    /// `false` for pre-existing copper (it cannot be re-routed).
    pub introduced: bool,
}

/// A pour net whose refill separated pads that the stored fill (plus copper) joined.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PourSplit {
    /// The poured net.
    pub net: NetId,
    /// Number of pad groups the net falls apart into inside the affected old component(s).
    pub groups: usize,
    /// Foreign items within neck reach of two or more groups, in item order.
    pub cutters: Vec<Cutter>,
}

impl PourSplit {
    /// Cutters that routing can move (introduced copper).
    pub fn movable(&self) -> impl Iterator<Item = &Cutter> {
        self.cutters.iter().filter(|c| c.introduced)
    }
}

struct NetCopper<'a> {
    items: &'a [CopperItem],
    ids: Vec<usize>,
    pairs: Vec<(u32, u32)>,
}

/// Union-find over `ids` (positions in `net.ids`) and polygons; returns the root of every
/// `ids` entry and of every polygon.
fn components(
    board: &Board,
    net: &NetCopper<'_>,
    polys: &[(usize, LayerId, &Polygon, Rect)],
) -> (Vec<u32>, Vec<u32>) {
    let n = net.ids.len();
    let mut uf = crate::connectivity::UnionFind::new(n + polys.len());
    for &(a, b) in &net.pairs {
        uf.union(a, b);
    }
    for (pi, &(zi, layer, poly, bb)) in polys.iter().enumerate() {
        let zone = &board.zones[zi];
        let bb = bb.inflate(CONTACT_TOLERANCE);
        let index = ferroute_geom::polyindex::PolyIndex::new(poly);
        for (k, &id) in net.ids.iter().enumerate() {
            let it = &net.items[id];
            if !it.layers.contains(layer) || !it.bbox.intersects(bb) {
                continue;
            }
            if let ItemRef::Pad(p) = it.item
                && !zone.joins_pad(board, p)
            {
                continue;
            }
            if index.hull_violates(&it.hull, CONTACT_TOLERANCE) {
                uf.union(u32::try_from(k).unwrap_or(0), u32::try_from(n + pi).unwrap_or(0));
            }
        }
    }
    let item_roots = (0..n).map(|k| uf.find(u32::try_from(k).unwrap_or(0))).collect();
    let poly_roots = (0..polys.len()).map(|p| uf.find(u32::try_from(n + p).unwrap_or(0))).collect();
    (item_roots, poly_roots)
}

/// Diagnoses the pour splits a refill causes. `board` is the board after routing with its
/// stored (old) fills; `refill` is the result of [`refill_zones`] on it. For every poured net
/// whose pads fall into more groups than before, lists the foreign items that wall the pour
/// (within `clearance + min_thickness` of two or more groups). Deterministic.
#[must_use]
pub fn pour_splits(board: &Board, refill: &Refill) -> Vec<PourSplit> {
    let items = copper_items(board);
    let mut nets: Vec<NetId> =
        refill.fills.iter().map(|(zi, _)| board.zones[*zi as usize].net).collect();
    nets.sort_unstable();
    nets.dedup();
    let mut out = Vec::new();
    for net in nets {
        if net == NetId::NONE {
            continue;
        }
        let ids: Vec<usize> = (0..items.len()).filter(|&k| items[k].net == net).collect();
        let nb: Vec<Rect> = ids.iter().map(|&k| items[k].bbox.inflate(CONTACT_TOLERANCE)).collect();
        let ngrid = BucketGrid::new(&nb, 2_000_000);
        let pairs: Vec<(u32, u32)> = ngrid
            .pairs(&nb)
            .into_iter()
            .filter(|&(a, b)| {
                let (x, y) = (&items[ids[a as usize]], &items[ids[b as usize]]);
                x.layers.intersects(y.layers)
                    && x.hull.clearance_violated(&y.hull, CONTACT_TOLERANCE)
            })
            .collect();
        let nc = NetCopper { items: &items, ids, pairs };
        let mut old: Vec<(usize, LayerId, &Polygon, Rect)> = Vec::new();
        let mut new: Vec<(usize, LayerId, &Polygon, Rect)> = Vec::new();
        for (zi, z) in board.zones.iter().enumerate().filter(|(_, z)| z.net == net) {
            let repl = refill.fills.iter().find(|(i, _)| *i as usize == zi).map(|(_, f)| f);
            for f in &z.fills {
                for p in &f.polys {
                    if let Some(bb) = p.bbox() {
                        old.push((zi, f.layer, p, bb));
                    }
                }
            }
            for f in repl.map_or(&z.fills, |f| f) {
                for p in &f.polys {
                    if let Some(bb) = p.bbox() {
                        new.push((zi, f.layer, p, bb));
                    }
                }
            }
        }
        let (old_roots, _) = components(board, &nc, &old);
        let (new_roots, new_poly_roots) = components(board, &nc, &new);
        // Pads grouped by old component; count distinct new roots among them.
        let pad_ks: Vec<usize> = (0..nc.ids.len())
            .filter(|&k| matches!(items[nc.ids[k]].item, ItemRef::Pad(_)))
            .collect();
        let mut by_old: std::collections::BTreeMap<u32, Vec<u32>> =
            std::collections::BTreeMap::new();
        for &k in &pad_ks {
            by_old.entry(old_roots[k]).or_default().push(new_roots[k]);
        }
        let mut split_roots: Vec<u32> = Vec::new();
        let mut groups = 0usize;
        for roots in by_old.values_mut() {
            roots.sort_unstable();
            roots.dedup();
            if roots.len() > 1 {
                groups += roots.len();
                split_roots.extend(roots.iter().copied());
            }
        }
        if groups == 0 {
            continue;
        }
        split_roots.sort_unstable();
        split_roots.dedup();
        let new_index: Vec<ferroute_geom::polyindex::PolyIndex<'_>> = new
            .iter()
            .map(|&(_, _, poly, _)| ferroute_geom::polyindex::PolyIndex::new(poly))
            .collect();
        let mut cutters: Vec<Cutter> = Vec::new();
        for it in &items {
            if it.net == net {
                continue;
            }
            let mut seen: Vec<(u32, LayerId)> = Vec::new();
            for (pi, &(zi, layer, _, bb)) in new.iter().enumerate() {
                let root = new_poly_roots[pi];
                if !it.layers.contains(layer) || split_roots.binary_search(&root).is_err() {
                    continue;
                }
                let zone = &board.zones[zi];
                let reach = crate::zones::zone_clearance(
                    board,
                    net,
                    crate::zones::zone_local_for(board, zone.clearance, it.item),
                    layer,
                    &crate::item_ctx(board, it.item, it.net),
                ) + zone.min_thickness;
                if !it.bbox.intersects(bb.inflate(reach))
                    || !new_index[pi].hull_violates(&it.hull, reach)
                {
                    continue;
                }
                if !seen.iter().any(|&(r, l)| r == root && l == layer) {
                    seen.push((root, layer));
                }
            }
            for layer in seen.iter().map(|&(_, l)| l).collect::<std::collections::BTreeSet<_>>() {
                let distinct = {
                    let mut r: Vec<u32> =
                        seen.iter().filter(|&&(_, l)| l == layer).map(|&(r, _)| r).collect();
                    r.sort_unstable();
                    r.dedup();
                    r.len()
                };
                if distinct >= 2 && !cutters.iter().any(|c| c.item == it.item && c.layer == layer) {
                    cutters.push(Cutter {
                        item: it.item,
                        net: it.net,
                        layer,
                        bbox: it.bbox,
                        introduced: it.introduced,
                    });
                }
            }
        }
        out.push(PourSplit { net, groups, cutters });
    }
    out
}
