// SPDX-License-Identifier: AGPL-3.0-only
//! Copper areas for supplies: where a supply net runs in tracks, the free room beside them
//! becomes a small pour of the net, as on a hand-routed board. The tracks stay, so nothing
//! depends on the areas; they lower the resistance of the way. A pad joins an area through
//! its track alone: a relief of its own would add little, and could end up starved.

use ferroute_board::{
    Board, IslandRemoval, LayerId, LayerSet, NetId, PadConnection, Zone, ZoneFill,
};
use ferroute_geom::boolean::{Region, circumscribed, offset, regions_of, simplify, union};
use ferroute_geom::{Coord, Polygon};
use std::collections::BTreeSet;

/// How far an area reaches from the tracks it follows (nm).
const REACH: Coord = 1_200_000;
/// Gaps between the parts of an outline up to twice this are closed (nm).
const CLOSE: Coord = 400_000;
/// Outline detail below this is dropped (nm).
const DETAIL: Coord = 50_000;
/// Least clearance to other copper and least width of the areas (nm).
const CLEARANCE: Coord = 150_000;
const MIN_WIDTH: Coord = 200_000;
/// An area is worth having from this many times the copper of the tracks it follows.
const WORTH: i128 = 2;

/// Supplies by name, but not switch nodes: more copper there radiates more.
fn wants_areas(name: &str) -> bool {
    let switch = |t: &str| t.eq_ignore_ascii_case("SW");
    ferroute_board::policy::is_supply_name(name)
        && !ferroute_board::policy::is_ground_name(name)
        && !name.split(|c: char| !c.is_ascii_alphanumeric()).any(switch)
}

/// The outlines of areas along the unlocked supply tracks of `board`, one zone per
/// connected outline, without fills (their single stored polygon is the outline itself).
/// `refilled` says of each zone of `board` whether its fill is recomputed afterwards; no area
/// lies over a pour that is not, nor on a layer where the net has a pour already.
#[must_use]
pub fn areas(board: &Board, refilled: &[bool]) -> Vec<Zone> {
    let ways: BTreeSet<(NetId, LayerId)> = board
        .tracks
        .iter()
        .filter(|t| !t.locked && t.net != NetId::NONE)
        .filter(|t| board.nets.get(t.net.idx()).is_some_and(|n| wants_areas(&n.name)))
        .map(|t| (t.net, t.layer))
        .collect();
    let above = board.zones.iter().map(|z| z.priority).max().map_or(0, |p| p.saturating_add(1));
    let mut nets: Vec<NetId> = ways.iter().map(|w| w.0).collect();
    nets.dedup();
    let mut out = Vec::new();
    for (net, layer) in ways {
        let on = |z: &Zone| z.layers.contains(layer) || z.fills.iter().any(|f| f.layer == layer);
        if board.zones.iter().any(|z| !z.fixed && z.net == net && on(z)) {
            continue;
        }
        let kept: Vec<_> = (board.zones.iter().zip(refilled))
            .filter(|(z, r)| !**r && !z.fixed && on(z))
            .filter_map(|(z, _)| z.outline.bbox())
            .collect();
        let grown: Vec<Polygon> = board
            .tracks
            .iter()
            .filter(|t| t.net == net && t.layer == layer && !t.locked)
            .map(|t| circumscribed(&t.hull(), REACH + CLOSE))
            .collect();
        let shape = offset(&regions_of(&grown), -CLOSE);
        for r in simplify(&shape, DETAIL, DETAIL, DETAIL) {
            let outline = Polygon::new(r.outer);
            let Some(bb) = outline.bbox() else { continue };
            if kept.iter().any(|k| k.intersects(bb)) {
                continue;
            }
            let rank = nets.iter().position(|&n| n == net).unwrap_or(0);
            out.push(Zone {
                name: String::new(),
                net,
                layers: LayerSet::single(layer),
                fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
                outline,
                cutouts: r.holes.into_iter().map(Polygon::new).collect(),
                clearance: CLEARANCE.max(board.rules.class_of(board, net).clearance),
                min_thickness: MIN_WIDTH.max(board.rules.min_track_width),
                priority: above.saturating_add(u32::try_from(rank).unwrap_or(u32::MAX)),
                pad_connection: PadConnection::None,
                islands: IslandRemoval::Always,
                yields: false,
                fixed: false,
                thermal_gap: Zone::DEFAULT_THERMAL_GAP,
                thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            });
        }
    }
    out
}

/// Copper of `zone`'s fill (nm²) where it is worth having: at least twice that of the tracks
/// of its net inside its outline.
#[must_use]
pub fn worth(board: &Board, zone: &Zone) -> Option<i128> {
    let area2 = |r: &[Region]| r.iter().map(Region::area2).sum::<i128>();
    let polys: Vec<Polygon> = zone.fills.iter().flat_map(|f| f.polys.iter().cloned()).collect();
    let tracks: Vec<Polygon> = board
        .tracks
        .iter()
        .filter(|t| t.net == zone.net && zone.layers.contains(t.layer))
        .filter(|t| zone.outline.contains(t.start) && zone.outline.contains(t.end))
        .map(|t| circumscribed(&t.hull(), 0))
        .collect();
    let tracks = regions_of(&tracks);
    let all = area2(&union(&regions_of(&polys), &tracks));
    (all > 0 && all >= WORTH * area2(&tracks)).then_some(all / 2)
}
