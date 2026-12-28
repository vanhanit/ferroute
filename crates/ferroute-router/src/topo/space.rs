// SPDX-License-Identifier: AGPL-3.0-only
//! Exact legality for the topological core.
//!
//! A [`Space`] holds the fixed obstacles of the work board (the static indices of
//! [`crate::straighten::Statics`]: copper items, holes, stored fills) and the copper the
//! core has realised so far (tracks in a [`Dynamic`] index, vias in a small bucket map).
//! [`Space::track_ok`] and [`Space::via_ok`] apply exactly the oracle's rules — net-pair
//! clearance (custom rules included), board edge, keep-outs, foreign fills, hole clearance
//! and hole-to-hole — with the same exact [`Hull`] predicates, so copper accepted here
//! never introduces a violation (INV-TOPO-1).
//!
//! Same-net copper is never allowed to overlap new copper except where it covers one of
//! the caller's *anchor* points (the pad centre a stub starts from, the foot of a
//! T-attach, the via a run starts at): connections join only where they are meant to. An
//! anchor on a track admits only the segment that starts there (the stub), and copper that
//! does not join keeps the net's own clearance where it runs alongside (no slivers,
//! [`ferroute_drc::quality::is_sliver`]).

use crate::straighten::{Dynamic, Seg, Statics, covers};
use ferroute_board::custom::{ItemCtx, ItemType};
use ferroute_board::regions::TrackDues;
use ferroute_board::{Board, BoardEdit, LayerId, LayerSet, NetId, Track, Via};
use ferroute_drc::ItemRef;
use ferroute_drc::item_ctx;
use ferroute_geom::{Coord, Hull, Point, Rect};
use std::collections::BTreeMap;

const VCELL: Coord = 2_000_000;

fn same_net(a: NetId, b: NetId) -> bool {
    a == b && a != NetId::NONE
}

/// Do two same-net segments only meet at a shared end that is an anchor (a pad centre),
/// at 90° or more? Such copper is adjacent (one node, no overlap) and forms no acid trap;
/// two straight segments diverging at ≥ 90° touch nowhere else.
fn meets_square_at_anchor(s: (Point, Point), o: (Point, Point), anchors: &[Point]) -> bool {
    [(s.0, s.1), (s.1, s.0)].into_iter().any(|(p, sf)| {
        anchors.contains(&p)
            && [(o.0, o.1), (o.1, o.0)].into_iter().any(|(q, of)| {
                let (u, v) = (sf - p, of - p);
                q == p
                    && u != Point::ORIGIN
                    && v != Point::ORIGIN
                    && i128::from(u.x) * i128::from(v.x) + i128::from(u.y) * i128::from(v.y) <= 0
            })
    })
}

/// May new copper `(a, b)` overlap the same-net item `hull` because of an anchor? Pads and
/// vias admit any segment near an anchor they cover (the caller limits that to the wire's
/// ends); a track admits only a segment that starts at the anchor on it (the stub).
fn anchored_item(hull: &Hull, is_track: bool, (a, b): (Point, Point), anchors: &[Point]) -> bool {
    anchors.iter().any(|&p| covers(hull, p) && (!is_track || p == a || p == b))
}

/// Fixed obstacles plus the copper realised so far.
pub struct Space<'a> {
    pub(crate) st: Statics<'a>,
    pub(crate) tracks: Dynamic,
    pub(crate) vias: Vec<Via>,
    pub(crate) via_alive: Vec<bool>,
    /// Realised tracks that only reserve room for their net (never touch-checked
    /// against it).
    reservation: Vec<bool>,
    via_cells: BTreeMap<(i64, i64), Vec<u32>>,
    custom: bool,
    /// Per net (empty when no rule is about a place).
    dues: Vec<TrackDues>,
    /// Largest clearance any rule may ask for (query margin).
    reach: Coord,
}

impl std::fmt::Debug for Space<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Space")
            .field("items", &self.st.items.len())
            .field("tracks", &self.tracks.segs.len())
            .field("vias", &self.vias.len())
            .finish_non_exhaustive()
    }
}

impl<'a> Space<'a> {
    /// The fixed obstacles of `board` (its copper, holes, fills, edge and keep-outs).
    #[must_use]
    pub fn new(board: &'a Board) -> Self {
        let st = Statics::new(board, &BoardEdit::default());
        let rules = &board.rules;
        let custom = !rules.custom.is_empty() || board.max_own_clearance() > 0;
        let mut reach = st.reach.max(rules.effective_hole_to_hole());
        if custom {
            use ferroute_board::custom::ConstraintKind as K;
            reach = reach
                .max(rules.max_custom_min(K::Clearance))
                .max(rules.max_custom_min(K::HoleClearance))
                .max(rules.max_custom_min(K::HoleToHole));
        }
        let dues = if rules.clearance_varies_by_place() {
            (0..board.nets.len())
                .map(|i| NetId(u32::try_from(i).unwrap_or(u32::MAX)))
                .map(|n| TrackDues::of(board, n))
                .collect()
        } else {
            Vec::new()
        };
        Self {
            st,
            tracks: Dynamic::default(),
            vias: Vec::new(),
            via_alive: Vec::new(),
            reservation: Vec::new(),
            via_cells: BTreeMap::new(),
            custom,
            dues,
            reach,
        }
    }

    #[must_use]
    pub fn board(&self) -> &'a Board {
        self.st.base
    }

    /// Largest clearance any rule asks for.
    #[must_use]
    pub const fn reach(&self) -> Coord {
        self.reach
    }

    fn clearance(&self, me: &ItemCtx<'_>, other: &ItemCtx<'_>, layers: LayerSet) -> Coord {
        let b = self.board();
        if self.custom {
            let along = |c: &ItemCtx<'_>| match (c.kind, c.net, c.hull) {
                (Some(ItemType::Track), Some(n), Some(h)) => {
                    self.dues.get(n.idx()).map_or(0, |d| d.along(h))
                }
                _ => 0,
            };
            b.rules.clearance_for_layers(b, me, other, layers).max(along(me)).max(along(other))
        } else {
            b.clearance_between(me.net.unwrap_or(NetId::NONE), other.net.unwrap_or(NetId::NONE))
        }
    }

    fn hole_clearance(&self, hole_net: NetId, copper: &ItemCtx<'_>) -> Coord {
        let b = self.board();
        if self.custom {
            b.rules.hole_clearance_for(
                b,
                &ItemCtx { net: Some(hole_net), ..ItemCtx::UNKNOWN },
                copper,
            )
        } else {
            b.rules.hole_clearance
        }
    }

    fn edge_clearance(&self, me: &ItemCtx<'_>, layers: LayerSet) -> Coord {
        let b = self.board();
        if self.custom {
            layers.iter().map(|l| b.rules.edge_clearance_for(b, &me.on(l))).max().unwrap_or(0)
        } else {
            b.rules.edge_clearance
        }
    }

    fn vias_near(&self, r: Rect) -> Vec<u32> {
        let mut out = Vec::new();
        for cy in r.min.y.div_euclid(VCELL)..=r.max.y.div_euclid(VCELL) {
            for cx in r.min.x.div_euclid(VCELL)..=r.max.x.div_euclid(VCELL) {
                for &id in self.via_cells.get(&(cx, cy)).into_iter().flatten() {
                    if self.via_alive[id as usize]
                        && self.vias[id as usize].hull().bbox().intersects(r)
                    {
                        out.push(id);
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Is a track `a`–`b` of `width` on `layer` for `net` exactly legal against
    /// everything here? Same-net pads, vias and fixed copper may touch it only where they
    /// cover an anchor; same-net realised tracks only where they cover `foot` (a T-attach).
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn track_ok(
        &self,
        net: NetId,
        layer: LayerId,
        a: Point,
        b: Point,
        width: Coord,
        anchors: &[Point],
    ) -> bool {
        self.track_ok_at(net, layer, (a, b), width, anchors, None)
    }

    /// [`Space::track_ok`] that may also touch a same-net realised track covering `foot`.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn track_ok_at(
        &self,
        net: NetId,
        layer: LayerId,
        (a, b): (Point, Point),
        width: Coord,
        anchors: &[Point],
        foot: Option<Point>,
    ) -> bool {
        let board = self.board();
        let hull = Hull::capsule(a, b, width / 2);
        let me = ItemCtx::new(net, ItemType::Track).shaped(&hull);
        let one = LayerSet::single(layer);
        if !board.outline.admits(&hull, self.edge_clearance(&me, one)) {
            return false;
        }
        if board
            .keepouts
            .iter()
            .any(|k| k.no_tracks && k.layers.contains(layer) && k.area.hull_violates(&hull, 0))
            || board.bars_track(net, layer, &hull)
        {
            return false;
        }
        let owed = self.dues.get(net.idx()).map_or(0, |d| d.along(&hull));
        if ferroute_drc::zones::conflicts(board, &self.st.fills, &hull, one, net, owed) {
            return false;
        }
        let anchored = |h: &Hull| anchors.iter().any(|&p| covers(h, p));
        let own_cl = board.clearance_between(net, net);
        let sliver = |h: &Hull| ferroute_drc::quality::is_sliver(&hull, h, own_cl);
        let margin = width / 2 + self.reach + 1;
        let window = Rect::new(a, b).inflate(margin);
        for k in self.st.query_holes(window) {
            let h = &self.st.holes[k as usize];
            if !same_net(h.net, net)
                && hull.clearance_violated(&h.hull, self.hole_clearance(h.net, &me.on(layer)))
            {
                return false;
            }
        }
        for k in self.st.static_near(a, b, margin) {
            let it = &self.st.items[k as usize];
            if !it.layers.contains(layer) {
                continue;
            }
            if same_net(it.net, net) {
                let is_track = matches!(it.item, ItemRef::Track(_));
                if (hull.clearance_violated(&it.hull, 0)
                    && !anchored_item(&it.hull, is_track, (a, b), anchors))
                    || sliver(&it.hull)
                {
                    return false;
                }
            } else {
                let other = item_ctx(board, it.item, it.net).shaped(&it.hull);
                if hull.clearance_violated(&it.hull, self.clearance(&me, &other, one)) {
                    return false;
                }
            }
        }
        for id in self.tracks.near(a, b, margin) {
            let s = &self.tracks.segs[id as usize];
            if s.layer != layer {
                continue;
            }
            let sh = s.hull();
            if same_net(s.net, net) {
                if self.reservation.get(id as usize).copied().unwrap_or(false) {
                    continue;
                }
                if (sh.clearance_violated(&hull, 0)
                    && !foot.is_some_and(|f| covers(&sh, f))
                    && !meets_square_at_anchor((a, b), (s.a, s.b), anchors))
                    || sliver(&sh)
                {
                    return false;
                }
            } else {
                let other = ItemCtx::new(s.net, ItemType::Track).shaped(&sh);
                if hull.clearance_violated(&sh, self.clearance(&me, &other, one)) {
                    return false;
                }
            }
        }
        for id in self.vias_near(window) {
            let v = &self.vias[id as usize];
            let vh = v.hull();
            if same_net(v.net, net) {
                if v.layers.contains(layer)
                    && ((vh.clearance_violated(&hull, 0) && !anchored(&vh)) || sliver(&vh))
                {
                    return false;
                }
                continue;
            }
            let other = ItemCtx::new(v.net, ItemType::Via).shaped(&vh);
            if v.layers.contains(layer)
                && hull.clearance_violated(&vh, self.clearance(&me, &other, one))
            {
                return false;
            }
            let hole = Hull::disk(v.pos, v.drill / 2);
            if hull.clearance_violated(&hole, self.hole_clearance(v.net, &me.on(layer))) {
                return false;
            }
        }
        true
    }

    /// Is `via` exactly legal here? Same-net copper may touch it only where it covers an
    /// anchor (and never within the same-net clearance elsewhere, like the oracle's
    /// via relocation rule).
    #[must_use]
    pub fn via_ok(&self, via: &Via, anchors: &[Point]) -> bool {
        let board = self.board();
        let rules = &board.rules;
        let hull = via.hull();
        let hole = Hull::disk(via.pos, via.drill / 2);
        let me = ItemCtx::new(via.net, ItemType::Via).shaped(&hull);
        if !board.outline.admits(&hull, self.edge_clearance(&me, via.layers)) {
            return false;
        }
        if board
            .keepouts
            .iter()
            .any(|k| k.no_vias && k.layers.intersects(via.layers) && k.area.hull_violates(&hull, 0))
            || board.bars_via(via.net, via.layers, &hull)
        {
            return false;
        }
        if ferroute_drc::zones::conflicts(board, &self.st.fills, &hull, via.layers, via.net, 0) {
            return false;
        }
        let anchored = |h: &Hull| anchors.iter().any(|&p| covers(h, p));
        let net = via.net;
        let own_cl = board.clearance_between(net, net);
        let sliver = |h: &Hull| ferroute_drc::quality::is_sliver(&hull, h, own_cl);
        let window = Rect::new(via.pos, via.pos).inflate(via.diameter / 2 + self.reach + 1);
        if board.hole_near_tie(via.layers, &hole).is_some() {
            return false;
        }
        let h2h = |other: NetId| {
            if self.custom {
                rules.hole_to_hole_for(
                    board,
                    &me,
                    &ItemCtx { net: Some(other), ..ItemCtx::UNKNOWN },
                )
            } else {
                rules.hole_to_hole
            }
        };
        for k in self.st.query_holes(window) {
            let h = &self.st.holes[k as usize];
            if hole.clearance_violated(&h.hull, h2h(h.net)) {
                return false;
            }
            if !same_net(h.net, net)
                && hull.clearance_violated(&h.hull, self.hole_clearance(h.net, &me))
            {
                return false;
            }
        }
        for k in self.st.query_items(window) {
            let it = &self.st.items[k as usize];
            let shared = LayerSet(it.layers.0 & via.layers.0);
            if same_net(it.net, net) {
                if !shared.is_empty()
                    && ((hull.clearance_violated(&it.hull, 0) && !anchored(&it.hull))
                        || sliver(&it.hull))
                {
                    return false;
                }
                continue;
            }
            let other = item_ctx(board, it.item, it.net).shaped(&it.hull);
            if !shared.is_empty()
                && hull.clearance_violated(&it.hull, self.clearance(&me, &other, shared))
            {
                return false;
            }
            if hole.clearance_violated(&it.hull, self.hole_clearance(net, &other)) {
                return false;
            }
        }
        let mut segs = Vec::new();
        self.tracks.query(window, &mut segs);
        segs.sort_unstable();
        segs.dedup();
        for id in segs {
            let s = &self.tracks.segs[id as usize];
            let sh = s.hull();
            if same_net(s.net, net) {
                if via.layers.contains(s.layer)
                    && ((hull.clearance_violated(&sh, 0) && !anchored(&sh)) || sliver(&sh))
                {
                    return false;
                }
                continue;
            }
            let other = ItemCtx::new(s.net, ItemType::Track).shaped(&sh);
            if via.layers.contains(s.layer)
                && hull
                    .clearance_violated(&sh, self.clearance(&me, &other, LayerSet::single(s.layer)))
            {
                return false;
            }
            if hole.clearance_violated(&sh, self.hole_clearance(net, &other)) {
                return false;
            }
        }
        for id in self.vias_near(window) {
            let v = &self.vias[id as usize];
            let vh = v.hull();
            let vhole = Hull::disk(v.pos, v.drill / 2);
            if hole.clearance_violated(&vhole, h2h(v.net)) {
                return false;
            }
            let shared = LayerSet(v.layers.0 & via.layers.0);
            if same_net(v.net, net) {
                if !shared.is_empty()
                    && ((hull.clearance_violated(&vh, 0) && !anchored(&vh)) || sliver(&vh))
                {
                    return false;
                }
                continue;
            }
            let other = ItemCtx::new(v.net, ItemType::Via).shaped(&vh);
            if !shared.is_empty()
                && hull.clearance_violated(&vh, self.clearance(&me, &other, shared))
            {
                return false;
            }
            if hull.clearance_violated(&vhole, self.hole_clearance(v.net, &me))
                || vh.clearance_violated(&hole, self.hole_clearance(net, &other))
            {
                return false;
            }
        }
        true
    }

    /// Adds a track that only reserves room for its net; returns its id.
    pub fn reserve_track(&mut self, t: &Track) -> u32 {
        let id = self.add_track(t);
        self.reservation.resize(id as usize + 1, false);
        self.reservation[id as usize] = true;
        id
    }

    /// Adds a realised track; returns its id.
    pub fn add_track(&mut self, t: &Track) -> u32 {
        self.tracks.insert(Seg {
            a: t.start,
            b: t.end,
            width: t.width,
            net: t.net,
            layer: t.layer,
            alive: true,
        })
    }

    pub fn remove_track(&mut self, id: u32) {
        self.tracks.remove(id);
    }

    /// Adds a realised via; returns its id.
    pub fn add_via(&mut self, v: &Via) -> u32 {
        let id = u32::try_from(self.vias.len()).unwrap_or(u32::MAX);
        let r = v.hull().bbox();
        for cy in r.min.y.div_euclid(VCELL)..=r.max.y.div_euclid(VCELL) {
            for cx in r.min.x.div_euclid(VCELL)..=r.max.x.div_euclid(VCELL) {
                self.via_cells.entry((cx, cy)).or_default().push(id);
            }
        }
        self.vias.push(v.clone());
        self.via_alive.push(true);
        id
    }

    pub fn remove_via(&mut self, id: u32) {
        self.via_alive[id as usize] = false;
    }

    /// Realised (alive) tracks near `r` as `(id, segment)`.
    #[must_use]
    pub fn tracks_in(&self, r: Rect) -> Vec<u32> {
        let mut v = Vec::new();
        self.tracks.query(r, &mut v);
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Realised (alive) vias near `r`.
    #[must_use]
    pub fn vias_in(&self, r: Rect) -> Vec<u32> {
        self.vias_near(r)
    }

    /// Static copper items whose box meets `r`.
    #[must_use]
    pub fn items_in(&self, r: Rect) -> Vec<u32> {
        self.st.query_items(r)
    }

    /// Is the static item `k` a pad?
    #[must_use]
    pub fn is_pad(&self, k: u32) -> bool {
        matches!(self.st.items[k as usize].item, ItemRef::Pad(_))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::BoardBuilder;
    use ferroute_board::{Origin, PadId, ViaKind};

    const MM: Coord = 1_000_000;

    #[test]
    fn tracks_keep_clearance_and_join_only_at_anchors() {
        let mut bb = BoardBuilder::new(20 * MM, 20 * MM, 2);
        let (na, nb, nc, nd) = (bb.net("A"), bb.net("B"), bb.net("C"), bb.net("D"));
        bb.smd2("R1", Point::new(5 * MM, 10 * MM), 0.0, na, nb);
        bb.smd2("R2", Point::new(15 * MM, 10 * MM), 0.0, nc, nd);
        let b = bb.build();
        let mut sp = Space::new(&b);
        let ca = b.pad_position(PadId(0));
        let w = b.rules.class_of(&b, na).track_width;
        let c = b.clearance_between(na, nc);
        let l = LayerId(0);
        // Own pad: fine when anchored at its centre, not otherwise.
        assert!(sp.track_ok(na, l, ca, ca + Point::new(0, -3 * MM), w, &[ca]));
        assert!(!sp.track_ok(
            na,
            l,
            ca + Point::new(0, -2 * MM),
            ca + Point::new(0, 2 * MM),
            w,
            &[]
        ));
        // Foreign pad: exactly the clearance.
        let left = b.pad_hull(PadId(2)).bbox().min.x;
        let x = left - c - w / 2;
        assert!(sp.track_ok(na, l, Point::new(x, 2 * MM), Point::new(x, 18 * MM), w, &[]));
        assert!(!sp.track_ok(na, l, Point::new(x + 1, 2 * MM), Point::new(x + 1, 18 * MM), w, &[]));
        // A realised foreign track becomes an obstacle.
        let t = Track {
            start: Point::new(10 * MM, 2 * MM),
            end: Point::new(10 * MM, 18 * MM),
            width: w,
            layer: l,
            net: nb,
            locked: false,
            origin: Origin::Routed,
        };
        let id = sp.add_track(&t);
        let y = Point::new(0, 15 * MM);
        assert!(!sp.track_ok(na, l, Point::new(9 * MM, 0) + y, Point::new(11 * MM, 0) + y, w, &[]));
        sp.remove_track(id);
        assert!(sp.track_ok(na, l, Point::new(9 * MM, 0) + y, Point::new(11 * MM, 0) + y, w, &[]));
        // Vias: hole-to-hole and copper clearance against realised vias.
        let cls = b.rules.class_of(&b, na);
        let v = Via {
            pos: Point::new(10 * MM, 5 * MM),
            diameter: cls.via_diameter,
            drill: cls.via_drill,
            layers: b.all_layers(),
            kind: ViaKind::Through,
            net: na,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        };
        assert!(sp.via_ok(&v, &[]));
        sp.add_via(&v);
        let near = Via { pos: v.pos + Point::new(cls.via_diameter, 0), net: nb, ..v.clone() };
        assert!(!sp.via_ok(&near, &[]));
        let far = Via { pos: v.pos + Point::new(3 * cls.via_diameter, 0), net: nb, ..v };
        assert!(sp.via_ok(&far, &[]));
    }
}
