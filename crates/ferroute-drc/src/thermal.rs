// SPDX-License-Identifier: AGPL-3.0-only
//! Starved thermal reliefs (KiCad `starved_thermal`).
//!
//! KiCad 10 (`drc_test_provider_zone_connections.cpp`) checks, per zone layer and per pad of
//! the zone's net that flashes copper on that layer and whose resolved zone connection is
//! *thermal relief*, that at least `min_resolved_spokes` (default 2) spokes reach the fill.
//! A spoke is a pair of crossings between the fill outline and the pad outline grown by
//! half the thermal gap; fill islands that touch nothing but this pad do not count, tracks
//! of the pad's net that leave the pad into the fill count as manual spokes, and a pad with
//! no spoke at all is *not* reported (the connectivity check owns that case).
//!
//! The resolved connection (pad > footprint > zone) selects the pads checked; the crossing
//! test is replaced by an equivalent that needs no gap: the fill is intersected with thin
//! rings around the pad (offsets [`RINGS`]); inside the relief void every spoke contributes
//! exactly one ring component. Rings that lie mostly in copper (gap narrower than the ring)
//! are discarded and the smallest count over the valid rings is used, so a spoke is counted
//! only when it certainly reaches the fill (INV-DRC-1: pad hulls are circumscribed supersets,
//! components must have a minimum area, and the fill region must touch the pad).
//!
//! A spoke only counts when it is attached to the pour *outside the pad*: the fill is
//! cut [`PAD_CORE`] around the pad outline before connectivity is judged, so a fill blob
//! under the pad that joins the stubs of several spokes (a spoke whose outer end meets a
//! keep-out wall is then a sliver attached to nothing but the pad) cannot make
//! them look connected. KiCad's refill drops such spokes; its DRC reports the pad starved.

use crate::connectivity::CONTACT_TOLERANCE;
use crate::{BucketGrid, CopperItem, ItemRef, Severity, Violation, ViolationKind};
use ferroute_board::{Board, LayerId, LayerSet, NetId, Origin, PadConnection, PadId, Track, Zone};
use ferroute_geom::boolean::{Region, circumscribed, difference, intersection, regions_of};
use ferroute_geom::{Coord, Hull, Point, Polygon, Rect};
use rayon::prelude::*;

/// KiCad's default `min_resolved_spokes` constraint (the board's own value is
/// `DesignRules::min_resolved_spokes`).
pub const MIN_RESOLVED_SPOKES: usize = 2;
/// Probe ring offsets from the pad outline (nm).
pub const RINGS: [Coord; 4] = [40_000, 80_000, 120_000, 160_000];
/// Half width of a probe ring (nm).
pub const HALF_BAND: Coord = 12_000;
/// Fill within this distance of a pad outline is ignored when judging whether a spoke is
/// attached to the pour (nm).
pub const PAD_CORE: Coord = 20_000;
/// Neighbourhood of a pad whose fill decides its spoke count (nm).
pub const CUT_RADIUS: Coord = RINGS[3] + HALF_BAND + 3_000;

/// Spokes found at one pad on one layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpokeCount {
    /// Spokes to fill that reaches other same-net copper, plus manual track spokes.
    pub spokes: usize,
    /// Spokes to an island that touches nothing but the pad.
    pub ignored: usize,
    /// Spokes the relief needs (`min_resolved_spokes`).
    pub needed: usize,
}

impl SpokeCount {
    /// KiCad's final count (isolated spokes only count when nothing else connects).
    #[must_use]
    pub const fn effective(self) -> usize {
        if self.spokes == 0 { self.ignored } else { self.spokes }
    }

    /// `true` when KiCad would report the pad as starved.
    #[must_use]
    pub const fn starved(self) -> bool {
        let n = self.effective();
        n >= 1 && n < self.needed
    }
}

/// `true` when the zone connects pad `item` through thermal reliefs.
#[must_use]
pub fn is_thermal(board: &Board, zone: &Zone, item: &CopperItem) -> bool {
    let ItemRef::Pad(p) = item.item else { return false };
    // Resolved like KiCad: pad override, footprint override, zone.
    match zone.thermal_for(board, p).connection {
        PadConnection::ThermalRelief => true,
        PadConnection::ThruHoleOnly => board.pad(p).drill.is_some(),
        PadConnection::Solid | PadConnection::None => false,
    }
}

/// Shared lookup structures over the board's copper items.
pub(crate) struct Lookup<'a> {
    board: &'a Board,
    items: &'a [CopperItem],
    boxes: Vec<Rect>,
    grid: BucketGrid,
}

/// `true` when the region touches `hull` (outer ring, not buried in a hole).
fn touches(r: &Region, hull: &Hull) -> bool {
    Polygon::new(r.outer.clone()).hull_violates(hull, CONTACT_TOLERANCE)
        && !r
            .holes
            .iter()
            .any(|h| Polygon::new(h.clone()).contains_hull_with_clearance(hull, CONTACT_TOLERANCE))
}

impl<'a> Lookup<'a> {
    #[must_use]
    pub(crate) fn new(board: &'a Board, items: &'a [CopperItem]) -> Self {
        let boxes: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
        let grid = BucketGrid::new(&boxes, 2_000_000);
        Self { board, items, boxes, grid }
    }

    fn near(&self, bb: Rect) -> impl Iterator<Item = &CopperItem> + '_ {
        self.grid.query(bb, &self.boxes).into_iter().map(|k| &self.items[k as usize])
    }

    /// `true` when `r` touches same-net copper on `layer` other than `pad`.
    fn touches_other(&self, zone: &Zone, r: &Region, layer: LayerId, pad: &CopperItem) -> bool {
        let Some(bb) = r.bbox() else { return false };
        self.near(bb.inflate(CONTACT_TOLERANCE)).any(|it| {
            it.item != pad.item
                && it.net == zone.net
                && it.layers.contains(layer)
                && match it.item {
                    ItemRef::Pad(p) => zone.joins_pad(self.board, p),
                    _ => true,
                }
                && touches(r, &it.hull)
        })
    }

    /// Manual spokes: same-net tracks on `layers` with one end on the pad and the other inside
    /// the fill.
    fn manual_spokes(&self, pad: &CopperItem, layers: LayerSet, fill: &[Region]) -> usize {
        let core = circumscribed(&pad.hull, 0);
        let in_fill = |p: Point| {
            fill.iter().any(|r| r.bbox().is_some_and(|b| b.contains(p)) && r.contains(p))
        };
        self.near(pad.bbox.inflate(CONTACT_TOLERANCE))
            .filter(|it| it.net == pad.net && it.layers.0 & layers.0 != 0)
            .filter_map(|it| match it.item {
                ItemRef::Track(i) => {
                    let t = &self.board.tracks[i as usize];
                    Some((t.start, t.end))
                }
                ItemRef::Arc(i) => {
                    let a = &self.board.arcs[i as usize];
                    Some((a.start, a.end))
                }
                _ => None,
            })
            .filter(|&(s, e)| {
                (core.contains(s) && !core.contains(e) && in_fill(e))
                    || (core.contains(e) && !core.contains(s) && in_fill(s))
            })
            .count()
    }

    /// Spokes of `pad` on `layer` into `fill` (connected regions of the zone's fill on that
    /// layer, or of the part under test). `None` when KiCad skips the pad: no probe ring
    /// lies in the relief void, or the fill does not touch the pad at all.
    #[must_use]
    pub(crate) fn spokes(
        &self,
        zone: &Zone,
        layer: LayerId,
        pad: &CopperItem,
        fill: &[Region],
    ) -> Option<SpokeCount> {
        let bb = pad.bbox.inflate(CUT_RADIUS + 20_000);
        let near: Vec<Region> =
            fill.iter().filter(|r| r.bbox().is_some_and(|b| b.intersects(bb))).cloned().collect();
        let pad_regions: Vec<bool> = near.iter().map(|r| touches(r, &pad.hull)).collect();
        if !pad_regions.iter().any(|&t| t) {
            return None;
        }
        let min_area2 = 2 * i128::from(HALF_BAND) * i128::from(zone.min_thickness);
        // Connectivity is judged on the fill without its part under/at the pad.
        let outside = difference(&near, &[circumscribed(&pad.hull, PAD_CORE)]);
        let mut best: Option<(usize, usize)> = None;
        for d in RINGS {
            let outer = regions_of(&[circumscribed(&pad.hull, d + HALF_BAND)]);
            let ring = difference(&outer, &[circumscribed(&pad.hull, d - HALF_BAND)]);
            let ring_area: i128 = ring.iter().map(Region::area2).sum();
            let comps = intersection(&near, &ring);
            let filled: i128 = comps.iter().map(Region::area2).sum();
            if ring_area <= 0 || 2 * filled >= ring_area {
                continue; // ring lies in copper: the relief gap is narrower than this ring
            }
            let (mut spokes, mut ignored) = (0usize, 0usize);
            for c in comps.iter().filter(|c| c.area2() >= min_area2) {
                let Some(p) = inner_point(c) else { continue };
                let part_of = |rs: &[Region]| rs.iter().position(|r| r.contains(p));
                let Some(pi) = part_of(&near) else { continue };
                if !pad_regions[pi] {
                    continue;
                }
                let Some(po) = part_of(&outside) else { continue };
                if self.touches_other(zone, &outside[po], layer, pad) {
                    spokes += 1;
                } else {
                    ignored += 1;
                }
            }
            if best.is_none_or(|b| spokes < b.0) {
                best = Some((spokes, ignored));
            }
        }
        let (mut spokes, ignored) = best?;
        if spokes == 0 && ignored == 0 {
            return None;
        }
        let needed = usize::try_from(self.board.rules.min_resolved_spokes).unwrap_or(usize::MAX);
        if spokes < needed {
            // KiCad counts tracks on every layer. That matters where they void the spokes to
            // an island; elsewhere a track on another layer does not relieve this one.
            let layers = if ignored > 0 { pad.layers } else { LayerSet::single(layer) };
            spokes += self.manual_spokes(pad, layers, fill);
        }
        Some(SpokeCount { spokes, ignored, needed })
    }
}

/// How far a manual spoke reaches past the end of the relief's own spoke (nm).
const MANUAL_SPOKE_MARGIN: Coord = 10_000;

/// Manual spoke candidates for a starved relief of `pad` in zone `zi` on `layer`: a track
/// of the zone's net, `width` wide, from the pad centre along one of the relief's spoke
/// axes ([`crate::fill::spoke_axes`]) to a point past the relief gap inside the zone's
/// fill. KiCad's DRC counts such a track as a spoke, and its refill keeps it (unlike a
/// fill cut around the pad, which it simply regenerates). Only octilinear axes whose end
/// lies in the fill, in axis order, the ones that reach deep into it first; the caller
/// verifies each against the oracle.
#[must_use]
pub fn manual_spoke_tracks(
    board: &Board,
    zi: usize,
    layer: LayerId,
    pad: PadId,
    width: Coord,
) -> Vec<Track> {
    let Some(zone) = board.zones.get(zi) else { return Vec::new() };
    let polys: Vec<Polygon> = zone
        .fills
        .iter()
        .filter(|f| f.layer == layer)
        .flat_map(|f| f.polys.iter().cloned())
        .collect();
    let fill = regions_of(&polys);
    let in_fill =
        |p: Point| fill.iter().any(|r| r.bbox().is_some_and(|b| b.contains(p)) && r.contains(p));
    let hull = board.pad_hull(pad);
    let axes = crate::fill::spoke_axes(board, zone, pad, &hull);
    let deep = axes.iter().map(|a| (a, a.clear + (width / 2).max(a.half_width), width));
    // In a thin strip of fill only the end of the relief's own spoke is left. That spoke's
    // copper surrounds the track, which carries nothing and only makes KiCad count it.
    let thin = board.rules.min_track_width.clamp(1, width);
    let short = axes.iter().map(|a| (a, a.len - 2 * MANUAL_SPOKE_MARGIN, thin));
    deep.chain(short)
        .filter_map(|(a, len, width)| {
            let end = a.at(len + MANUAL_SPOKE_MARGIN);
            ((end - a.centre).is_octilinear() && in_fill(end)).then_some(Track {
                start: a.centre,
                end,
                width,
                layer,
                net: zone.net,
                locked: false,
                origin: Origin::Routed,
            })
        })
        .collect()
}

/// The spoke corridors of `pad`'s relief in zone `zi`: each spoke axis widened by the
/// zone's clearance on both sides and at its end, as polygons. Copper of other nets kept
/// out of them cannot starve the relief.
#[must_use]
pub fn spoke_corridors(board: &Board, zi: usize, pad: PadId) -> Vec<Polygon> {
    let Some(zone) = board.zones.get(zi) else { return Vec::new() };
    let hull = board.pad_hull(pad);
    let c = zone.clearance.max(board.rules.max_clearance());
    crate::fill::spoke_axes(board, zone, pad, &hull)
        .into_iter()
        .map(|a| {
            let (len, hw) = (a.clear + c, a.half_width + c);
            let local =
                [Point::new(0, -hw), Point::new(len, -hw), Point::new(len, hw), Point::new(0, hw)];
            Polygon::new(local.iter().map(|&p| p.rotated(a.dir) + a.centre).collect())
        })
        .collect()
}

/// The spoke corridors ([`spoke_corridors`]) of every thermal-relief pad of every refillable
/// pour (`yields`, filled), with their layer: where copper of other nets would starve a
/// relief. The router prices them (soft) so routes keep the spokes free.
#[must_use]
pub fn relief_corridors(board: &Board) -> Vec<(LayerId, Polygon)> {
    let mut out = Vec::new();
    for (zi, zone) in board.zones.iter().enumerate() {
        if !zone.yields || zone.is_unfilled() || zone.net == NetId::NONE {
            continue;
        }
        for pad in board.pad_ids().filter(|&p| board.pad(p).net == zone.net) {
            let thermal = match zone.thermal_for(board, pad).connection {
                PadConnection::ThermalRelief => true,
                PadConnection::ThruHoleOnly => board.pad(pad).drill.is_some(),
                PadConnection::Solid | PadConnection::None => false,
            };
            if !thermal {
                continue;
            }
            let layers = LayerSet(board.pad(pad).layers.0 & zone.layers.0);
            for layer in layers.iter() {
                out.extend(spoke_corridors(board, zi, pad).into_iter().map(|c| (layer, c)));
            }
        }
    }
    out
}

/// Nets whose *routed* copper (ferroute's own, `Origin::Routed`) on `layer` comes within the
/// zone's clearance of one of `pad`'s spoke axes in zone `zi`: the copper that walls the
/// relief. Sorted, without the zone's own net.
#[must_use]
pub fn relief_blockers(board: &Board, zi: usize, layer: LayerId, pad: PadId) -> Vec<NetId> {
    let Some(zone) = board.zones.get(zi) else { return Vec::new() };
    let hull = board.pad_hull(pad);
    let spokes: Vec<Hull> = crate::fill::spoke_axes(board, zone, pad, &hull)
        .into_iter()
        .map(|a| Hull::capsule(a.centre, a.at(a.clear), a.half_width))
        .collect();
    let clr = |net: NetId| zone.clearance.max(board.rules.max_clearance_for_net(board, net));
    let walls = |h: &Hull, net: NetId| spokes.iter().any(|s| s.clearance_violated(h, clr(net)));
    let routed = ferroute_board::Origin::Routed;
    let mut out: Vec<NetId> = board
        .tracks
        .iter()
        .filter(|t| t.origin == routed && t.layer == layer && t.net != zone.net)
        .filter(|t| walls(&t.hull(), t.net))
        .map(|t| t.net)
        .chain(
            board
                .arcs
                .iter()
                .filter(|a| a.origin == routed && a.layer == layer && a.net != zone.net)
                .filter(|a| a.hulls().iter().any(|h| walls(h, a.net)))
                .map(|a| a.net),
        )
        .chain(
            board
                .vias
                .iter()
                .filter(|v| v.origin == routed && v.layers.contains(layer) && v.net != zone.net)
                .filter(|v| walls(&v.hull(), v.net))
                .map(|v| v.net),
        )
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// A point well inside `r`: the middle of the widest piece of a horizontal cut half way up. (The
/// mean of its vertices need not lie inside: a piece of a ring is bent.)
fn inner_point(r: &Region) -> Option<Point> {
    let bb = r.bbox()?;
    let y = bb.center().y;
    let mut xs: Vec<Coord> = Vec::new();
    for ring in std::iter::once(&r.outer).chain(&r.holes) {
        for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            if (a.y > y) != (b.y > y) {
                let run = i128::from(b.x - a.x) * i128::from(y - a.y) / i128::from(b.y - a.y);
                xs.push(a.x + Coord::try_from(run).unwrap_or(0));
            }
        }
    }
    xs.sort_unstable();
    let cut = xs.as_chunks::<2>().0.iter().max_by_key(|c| c[1] - c[0])?;
    Some(Point::new(cut[0].midpoint(cut[1]), y))
}

/// Starved thermal reliefs of every non-yielding zone's stored fill.
///
/// A violation is `introduced` when ferroute-added copper lies within the relief
/// neighbourhood of the pad (zone clearance + 1.5 mm); a starved relief KiCad itself left
/// behind is reported as pre-existing.
#[must_use]
pub fn check_starved_thermals(board: &Board, items: &[CopperItem]) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.zones.iter().all(|z| z.yields || z.is_unfilled()) {
        return out;
    }
    let lk = Lookup::new(board, items);
    for (zi, zone) in board.zones.iter().enumerate() {
        if zone.yields || zone.net == NetId::NONE {
            continue;
        }
        for f in &zone.fills {
            let Some(fb) = f.polys.iter().filter_map(Polygon::bbox).reduce(|a, b| a.union(b))
            else {
                continue;
            };
            let regions = regions_of(&f.polys);
            // Pads are independent: evaluated in parallel, collected in item order.
            let zone_ref = u32::try_from(zi).unwrap_or(u32::MAX);
            let found: Vec<Violation> = items
                .par_iter()
                .filter(|pad| {
                    matches!(pad.item, ItemRef::Pad(_))
                        && pad.net == zone.net
                        && pad.layers.contains(f.layer)
                        && pad.bbox.intersects(fb)
                        && is_thermal(board, zone, pad)
                })
                .filter_map(|pad| {
                    let n = lk.spokes(zone, f.layer, pad, &regions)?;
                    if !n.starved() {
                        return None;
                    }
                    let reach = pad.bbox.inflate(zone.clearance + 1_500_000);
                    let introduced =
                        lk.near(reach).any(|it| it.introduced && it.layers.contains(f.layer));
                    #[allow(clippy::cast_precision_loss)]
                    Some(Violation {
                        kind: ViolationKind::StarvedThermal,
                        a: pad.item,
                        b: Some(ItemRef::Zone(zone_ref)),
                        layer: Some(f.layer),
                        at: pad.bbox.center(),
                        actual: n.effective() as f64,
                        required: Coord::from(board.rules.min_resolved_spokes),
                        introduced,
                        severity: Severity::Error,
                    })
                })
                .collect();
            out.extend(found);
        }
    }
    out
}
