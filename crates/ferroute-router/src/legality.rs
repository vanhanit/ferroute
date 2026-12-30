// SPDX-License-Identifier: AGPL-3.0-only
//! Exact legality of lattice nodes, edges and via sites with respect to **fixed**
//! obstacles (pads, pre-existing copper, holes, board edge, keep-outs).
//!
//! Each site gets a state: [`BLOCKED`], [`FREE`], or `only(net)` — legal only for the
//! net whose own copper is nearby. States are computed per net class because the track
//! width / clearance differ. Every decision uses the exact integer predicates of
//! `ferroute-geom`; an optional accelerator field (GPU or SIMD/rayon CPU) may only
//! *skip* sites that are provably far from every obstacle (it never decides
//! "blocked"), so results are bit-identical with and without acceleration.

use crate::grid::{FORWARD, Grid, NodeIdx};
use crate::vspan::ViaModel;
use ferroute_board::custom::{ConstraintKind, ItemCtx, ItemType};
use ferroute_board::regions::{RuleKeepout, Spots, TrackDues};
use ferroute_board::{Board, DesignRules, FootprintId, LayerId, LayerSet, NetId, Origin};
use ferroute_drc::BucketGrid;
use ferroute_geom::polyindex::PolyIndex;
use ferroute_geom::{Coord, Hull, Point, Polygon, Rect, point_segment_dist};
use ferroute_gpu::{Capsule, ClearanceBackend, FieldRequest, GridSpec};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use std::collections::BTreeMap;
use std::sync::{OnceLock, RwLock};

/// Site is illegal for every net.
pub const BLOCKED: u32 = 0;
/// Site is legal for every net.
pub const FREE: u32 = 1;

/// State value meaning "legal only for `net`".
#[must_use]
pub const fn only(net: NetId) -> u32 {
    net.0 + 2
}

/// Whether `state` admits copper of `net`.
#[must_use]
pub const fn allows(state: u32, net: NetId) -> bool {
    state == FREE || (net.0 != 0 && state == net.0 + 2)
}

/// Combines a state with a conflict against copper of `net`.
#[must_use]
pub const fn merge(state: u32, net: NetId) -> u32 {
    if net.0 == 0 || state == BLOCKED {
        return BLOCKED;
    }
    if state == FREE || state == net.0 + 2 { net.0 + 2 } else { BLOCKED }
}

/// Kind of fixed obstacle.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ObsKind {
    /// Copper of `net`, whose class is `class`. `own` is what a pad asks for by itself,
    /// whatever the rules say.
    Copper { class: u16, own: Option<Coord>, pad: bool },
    /// A drilled hole (pad drill or via drill). `h2h` is the hole-to-hole distance a via
    /// drill (net unknown, so conservative under custom rules) needs from it.
    Hole { h2h: Coord },
    /// Board outline / cut-out edge segment.
    Edge,
    /// Keep-out area boundary segment.
    KeepoutEdge { no_tracks: bool, no_vias: bool },
}

/// A fixed obstacle.
#[derive(Clone, Debug)]
pub struct Obstacle {
    pub hull: Hull,
    pub layers: LayerSet,
    pub net: NetId,
    pub kind: ObsKind,
    /// The part a pad belongs to.
    pub part: Option<FootprintId>,
}

/// A keep-out area for containment tests.
#[derive(Clone, Debug)]
pub struct KeepArea {
    pub area: PolyIndex<'static>,
    pub layers: LayerSet,
    pub no_tracks: bool,
    pub no_vias: bool,
}

/// Where a `disallow` rule bars tracks or vias.
#[derive(Clone, Debug)]
pub struct RuleArea {
    pub keep: RuleKeepout,
    /// Per net class: whether it holds a barred net (`constraints::resolve` gives nets a
    /// rule treats differently their own class).
    pub classes: Vec<bool>,
    /// Indexes of `keep.area` and `keep.holes`, : every node and step of the
    /// lattice asks.
    area: PolyIndex<'static>,
    holes: Vec<PolyIndex<'static>>,
}

impl RuleArea {
    /// Same as [`RuleKeepout::touches`].
    fn touches(&self, h: &Hull) -> bool {
        self.area.hull_violates(h, 0)
            && !self.holes.iter().any(|o| o.contains_hull_with_clearance(h, 0))
    }

    /// Same as [`RuleKeepout::contains`].
    fn contains(&self, p: Point) -> bool {
        self.area.contains(p) && !self.holes.iter().any(|o| o.contains(p))
    }

    fn bars(&self, cg: &ClassGeom) -> bool {
        self.classes.get(usize::from(cg.class)).copied().unwrap_or(true)
    }

    fn of_board(board: &Board) -> Vec<Self> {
        let bars = |k: &&RuleKeepout| k.items.tracks || k.items.vias;
        let keeps = board.rule_keepouts.iter().filter(bars).filter(|k| k.area.bbox().is_some());
        keeps
            .map(|k| {
                let mut classes = vec![k.nets.is_none(); board.rules.classes.len()];
                for &n in k.nets.iter().flatten().filter(|&&n| n != NetId::NONE) {
                    let c = usize::from(board.nets[n.idx()].class).min(classes.len() - 1);
                    classes[c] = true;
                }
                Self {
                    classes,
                    area: PolyIndex::owned(k.area.clone()),
                    holes: k.holes.iter().cloned().map(PolyIndex::owned).collect(),
                    keep: k.clone(),
                }
            })
            .collect()
    }
}

/// One stored copper-pour fill polygon (non-convex, tested exactly).
#[derive(Clone, Debug)]
pub struct FillObs {
    /// The fill polygon with its exact spatial index (`index.polygon()`).
    pub index: PolyIndex<'static>,
    pub layer: LayerId,
    pub net: NetId,
    /// The zone's own clearance; copper keeps what its class and `class` ask for if larger.
    pub clearance: Coord,
    /// Class of the fill's net.
    pub class: u16,
    /// Pads this copper ties together (a net tie; empty for a pour): net and shape.
    pub tied: Vec<(NetId, Hull)>,
}

impl FillObs {
    /// The net that may have copper `h` here: the fill's, or in a net tie that of the
    /// tied pad `h` lies on (see `Board::tied_net`).
    fn owner(&self, h: &Hull) -> NetId {
        let mut net = self.net;
        for (n, pad) in &self.tied {
            if pad.clearance_violated(h, 0) {
                if net != NetId::NONE && net != *n {
                    return NetId::NONE;
                }
                net = *n;
            }
        }
        net
    }
}

/// What [`Obstacles`] keeps to ask clearance rules about parts and places.
#[derive(Debug)]
struct Places {
    board: Box<Board>,
    /// Largest clearance any custom rule asks for.
    widest: Coord,
    /// Per class: the nets to ask for (one, unless a rule names nets).
    nets: Vec<Vec<(NetId, TrackDues)>>,
    /// Answers so far; `None` where a rule is about places that are not known.
    memo: Option<Memo>,
}

/// What the clearance rules ask for between a class and an obstacle, once asked. Obstacles of
/// one net, part and layer set in the same places get the same answers.
#[derive(Debug)]
struct Memo {
    /// Per obstacle.
    group: Vec<usize>,
    /// Per group, class and layer (one more for vias that meet all of the obstacle's layers).
    needs: Vec<OnceLock<Coord>>,
    /// Those for copper inside some place, by where it is ([`Spots::of`]).
    inside: Vec<RwLock<FxHashMap<(usize, u64), Coord>>>,
    spots: Spots,
    classes: usize,
    slots: usize,
}

/// Parts of [`Memo::inside`], so that threads seldom wait for each other.
const SHARDS: usize = 64;

impl Memo {
    fn of(board: &Board, items: &[Obstacle]) -> Option<Self> {
        let spots = Spots::of_clearances(board)?;
        let mut ids = BTreeMap::new();
        let group = items
            .iter()
            .map(|o| {
                let next = ids.len();
                *ids.entry((o.net, o.part, o.layers.0, spots.of(&o.hull))).or_insert(next)
            })
            .collect();
        let (classes, slots) = (board.rules.classes.len(), usize::from(board.layer_count()) + 1);
        let mut needs = Vec::new();
        needs.resize_with(ids.len() * classes * slots, OnceLock::new);
        let mut inside = Vec::new();
        inside.resize_with(SHARDS, RwLock::default);
        Some(Self { group, needs, inside, spots, classes, slots })
    }

    /// Place of the answer for copper of kind `kind` and class `class` on the layers `on`.
    fn slot(
        &self,
        i: usize,
        o: &Obstacle,
        kind: ItemType,
        class: u16,
        on: LayerSet,
    ) -> Option<usize> {
        let slot = match kind {
            ItemType::Track if on.0.is_power_of_two() => usize::from(on.iter().next()?.0),
            ItemType::Via if on == o.layers => self.slots - 1,
            _ => return None,
        };
        let class = usize::from(class);
        if class >= self.classes || slot >= self.slots {
            return None;
        }
        Some((self.group.get(i)? * self.classes + class) * self.slots + slot)
    }

    /// The answer in `slot` for copper `h`, from `ask` the first time.
    fn get(&self, slot: usize, h: &Hull, ask: impl FnOnce() -> Coord) -> Coord {
        let place = self.spots.of(h);
        if place == 0 {
            return *self.needs[slot].get_or_init(ask);
        }
        let shard = &self.inside[slot % SHARDS];
        let known = |m: &FxHashMap<_, _>| m.get(&(slot, place)).copied();
        if let Some(c) = shard.read().ok().and_then(|m| known(&m)) {
            return c;
        }
        let c = ask();
        if let Ok(mut m) = shard.write() {
            m.insert((slot, place), c);
        }
        c
    }
}

impl Places {
    fn of(board: &Board, items: &[Obstacle]) -> Self {
        let mut nets = vec![Vec::new(); board.rules.classes.len()];
        let every = board.rules.clearance_varies_by_net();
        for (i, n) in board.nets.iter().enumerate().skip(1) {
            let of = &mut nets[usize::from(n.class).min(board.rules.classes.len() - 1)];
            if every || of.is_empty() {
                let net = NetId(u32::try_from(i).unwrap_or(u32::MAX));
                of.push((net, TrackDues::of(board, net)));
            }
        }
        let widest = board.rules.max_custom_min(ConstraintKind::Clearance);
        let memo = Memo::of(board, items);
        Self { board: Box::new(board.clone()), widest, nets, memo }
    }

    /// The nets that stand for class `cg` beside the copper `o`.
    fn nets_beside<'a>(
        &'a self,
        o: &'a Obstacle,
        cg: &ClassGeom,
    ) -> impl Iterator<Item = &'a (NetId, TrackDues)> {
        let nets = self.nets.get(usize::from(cg.class)).map_or(&[][..], Vec::as_slice);
        nets.iter().filter(|(n, _)| *n != o.net)
    }

    /// What a track `h` of class `cg` owes the copper `o` for the places it leads into.
    fn due(&self, h: &Hull, o: &Obstacle, cg: &ClassGeom) -> Coord {
        self.nets_beside(o, cg).map(|(_, dues)| dues.along(h)).max().unwrap_or(0)
    }

    /// The clearance copper `h` of kind `kind` and class `cg` owes the copper `o` on the layers
    /// `on` where it is: the most that any net of the class owes.
    fn need(
        &self,
        h: &Hull,
        kind: ItemType,
        on: LayerSet,
        o: &Obstacle,
        cg: &ClassGeom,
    ) -> Option<Coord> {
        let other = ItemCtx {
            net: Some(o.net),
            kind: o.part.map(|_| ItemType::Pad),
            footprint: o.part,
            ..ItemCtx::UNKNOWN
        }
        .shaped(&o.hull);
        self.nets_beside(o, cg)
            .map(|(n, _)| {
                let me = ItemCtx::new(*n, kind).shaped(h);
                self.board.rules.clearance_for_layers(&self.board, &me, &other, on)
            })
            .max()
    }
}

/// Geometry of a net class as the router uses it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ClassGeom {
    pub track_width: Coord,
    pub track_radius: Coord,
    pub clearance: Coord,
    pub via_diameter: Coord,
    pub via_radius: Coord,
    pub via_drill: Coord,
    /// Microvia size and drill of the class (used for `ViaKind::Micro`).
    pub micro_diameter: Coord,
    pub micro_drill: Coord,
    /// Index into `DesignRules::classes` (which `disallow` rules apply).
    pub class: u16,
    /// The layers this geometry is for.
    pub on: LayerSet,
    /// Layers with a narrower trace ([`ferroute_board::NetClass::narrower`]); unused entries
    /// have no layer.
    pub narrower: [(LayerSet, Coord); 4],
}

impl ClassGeom {
    /// The geometry on `layer`, with the trace width there.
    #[must_use]
    pub fn on(&self, layer: LayerId) -> Self {
        let own = self.narrower.iter().find(|(on, _)| on.contains(layer));
        own.map_or(*self, |&(on, w)| Self { track_width: w, track_radius: w / 2, on, ..*self })
    }

    /// One geometry per trace width, each with its layers.
    pub fn by_width(&self) -> impl Iterator<Item = Self> + use<> {
        let own = self.narrower.into_iter().filter(|n| !n.0.is_empty());
        let rest = own.clone().fold(self.on.0, |on, n| on & !n.0.0);
        let wide = Self { on: LayerSet(rest), ..*self };
        let of = move |(on, w)| Self { track_width: w, track_radius: w / 2, on, ..wide };
        std::iter::once(wide).chain(own.map(of))
    }
}

/// [`DesignRules::closer`] as a table over both classes (`Coord::MAX`: not closer); empty
/// when no classes come closer.
fn closer_table(rules: &DesignRules) -> Vec<Coord> {
    if rules.closer.is_empty() {
        return Vec::new();
    }
    let n = rules.classes.len();
    let mut out = vec![Coord::MAX; n * n];
    for (&a, m) in &rules.closer {
        for (&b, &c) in m {
            out[usize::from(a) * n + usize::from(b)] = c;
            out[usize::from(b) * n + usize::from(a)] = c;
        }
    }
    out
}

/// Copper, edges and fills near a place on one layer ([`Obstacles::beside`]).
struct Beside {
    items: Vec<u32>,
    fills: Vec<u32>,
}

/// Spatially indexed fixed obstacles of a board.
#[derive(Debug)]
pub struct Obstacles {
    pub items: Vec<Obstacle>,
    boxes: Vec<Rect>,
    index: BucketGrid,
    pub keep_areas: Vec<KeepArea>,
    /// `disallow` rules of the `.kicad_dru`.
    pub rule_areas: Vec<RuleArea>,
    rule_boxes: Vec<Rect>,
    rule_index: BucketGrid,
    /// What rules about parts and places need, when a clearance rule is about one.
    places: Option<Places>,
    /// Stored zone fills (copper pours).
    pub fills: Vec<FillObs>,
    fill_boxes: Vec<Rect>,
    fill_index: BucketGrid,
    outline_outer: PolyIndex<'static>,
    outline_holes: Vec<PolyIndex<'static>>,
    pub rules: DesignRules,
    /// [`closer_table`] of `rules`.
    closer: Vec<Coord>,
    /// Largest clearance-type requirement of any obstacle (for query inflation).
    pub reach: Coord,
    /// Largest clearance a pad asks for by itself.
    widest_own: Coord,
}

impl Obstacles {
    /// Collects every fixed obstacle of `board` (pads at their current placement and all
    /// copper whose origin is `Existing`).
    #[must_use]
    pub fn from_board(board: &Board) -> Self {
        let all = board.all_layers();
        let class_of = |net: NetId| board.nets.get(net.idx()).map_or(0, |n| n.class);
        // Hole-to-hole needed between a new via and an existing hole (custom rules apply
        // per pair; the new via's net is not known here, so it is a maybe-match).
        let h2h = |net: NetId, kind: ItemType| {
            if board.rules.custom.is_empty() {
                board.rules.hole_to_hole
            } else {
                board.rules.hole_to_hole_for(
                    board,
                    &ItemCtx::new(net, kind),
                    &ItemCtx { kind: Some(ItemType::Via), ..ItemCtx::UNKNOWN },
                )
            }
        };
        let mut items = Vec::new();
        for id in board.pad_ids() {
            let pad = board.pad(id);
            if !pad.layers.is_empty() {
                items.push(Obstacle {
                    hull: board.pad_hull(id),
                    layers: board.ring_layers(id),
                    net: pad.net,
                    kind: ObsKind::Copper {
                        class: class_of(pad.net),
                        own: board.own_clearance(id),
                        pad: true,
                    },
                    part: Some(pad.footprint),
                });
            }
            if let Some(d) = pad.drill {
                items.push(Obstacle {
                    hull: Hull::disk(board.pad_position(id), d.diameter / 2),
                    layers: all,
                    net: pad.net,
                    kind: ObsKind::Hole { h2h: h2h(pad.net, ItemType::Pad) },
                    part: Some(pad.footprint),
                });
            }
        }
        for t in board.tracks.iter().filter(|t| t.origin == Origin::Existing) {
            items.push(Obstacle {
                hull: t.hull(),
                layers: LayerSet::single(t.layer),
                net: t.net,
                kind: ObsKind::Copper { class: class_of(t.net), own: None, pad: false },
                part: None,
            });
        }
        // Arcs as capsule covers (a convex superset of the arc's copper, INV-DRC-1).
        for a in board.arcs.iter().filter(|a| a.origin == Origin::Existing) {
            for hull in a.hulls() {
                items.push(Obstacle {
                    hull,
                    layers: LayerSet::single(a.layer),
                    net: a.net,
                    kind: ObsKind::Copper { class: class_of(a.net), own: None, pad: false },
                    part: None,
                });
            }
        }
        for v in board.vias.iter().filter(|v| v.origin == Origin::Existing) {
            items.push(Obstacle {
                hull: v.hull(),
                layers: v.layers,
                net: v.net,
                kind: ObsKind::Copper { class: class_of(v.net), own: None, pad: false },
                part: None,
            });
            items.push(Obstacle {
                hull: Hull::disk(v.pos, v.drill / 2),
                layers: v.layers,
                net: v.net,
                kind: ObsKind::Hole { h2h: h2h(v.net, ItemType::Via) },
                part: None,
            });
        }
        let edge_poly = std::iter::once(&board.outline.outer).chain(board.outline.holes.iter());
        for poly in edge_poly {
            for e in poly.edges() {
                items.push(Obstacle {
                    hull: Hull::capsule(e.a, e.b, 0),
                    layers: all,
                    net: NetId::NONE,
                    kind: ObsKind::Edge,
                    part: None,
                });
            }
        }
        let mut keep_areas = Vec::new();
        for k in &board.keepouts {
            if !(k.no_tracks || k.no_vias) {
                continue;
            }
            for e in k.area.edges() {
                items.push(Obstacle {
                    hull: Hull::capsule(e.a, e.b, 0),
                    layers: k.layers,
                    net: NetId::NONE,
                    kind: ObsKind::KeepoutEdge { no_tracks: k.no_tracks, no_vias: k.no_vias },
                    part: None,
                });
            }
            keep_areas.push(KeepArea {
                area: PolyIndex::owned(k.area.clone()),
                layers: k.layers,
                no_tracks: k.no_tracks,
                no_vias: k.no_vias,
            });
        }
        let fills: Vec<FillObs> = ferroute_drc::zones::obstacle_fills(board)
            .iter()
            .map(|f| FillObs {
                index: PolyIndex::owned(f.poly.clone()),
                layer: f.layer,
                net: f.net,
                clearance: f.clearance,
                class: class_of(f.net),
                tied: board
                    .copper_graphic(f.zone)
                    .iter()
                    .flat_map(|t| &t.pads)
                    .filter(|&&p| board.pad(p).layers.contains(f.layer))
                    .map(|&p| (board.pad(p).net, board.pad_hull(p)))
                    .collect(),
            })
            .collect();
        let fill_boxes: Vec<Rect> = fills.iter().filter_map(|f| f.index.polygon().bbox()).collect();
        let fill_index = BucketGrid::new(&fill_boxes, 2_000_000);
        let r = &board.rules;
        let reach = r
            .max_clearance()
            .max(r.hole_clearance)
            .max(r.effective_hole_to_hole())
            .max(r.edge_clearance)
            .max(board.max_own_clearance())
            .max(fills.iter().map(|f| f.clearance).max().unwrap_or(0))
            .max(if r.clearance_varies_by_item() {
                r.max_custom_min(ConstraintKind::Clearance)
            } else {
                0
            })
            + 1;
        let boxes: Vec<Rect> = items.iter().map(|o| o.hull.bbox()).collect();
        let index = BucketGrid::new(&boxes, 2_000_000);
        let places = board.rules.clearance_varies_by_item().then(|| Places::of(board, &items));
        let rule_areas = RuleArea::of_board(board);
        let rule_boxes: Vec<Rect> = rule_areas.iter().filter_map(|a| a.keep.area.bbox()).collect();
        let rule_index = BucketGrid::new(&rule_boxes, 2_000_000);
        Self {
            items,
            boxes,
            index,
            keep_areas,
            rule_areas,
            rule_boxes,
            rule_index,
            places,
            fills,
            fill_boxes,
            fill_index,
            outline_outer: PolyIndex::owned(board.outline.outer.clone()),
            outline_holes: board.outline.holes.iter().cloned().map(PolyIndex::owned).collect(),
            rules: board.rules.clone(),
            closer: closer_table(&board.rules),
            reach,
            widest_own: board.max_own_clearance(),
        }
    }

    /// The clearance copper of class `cg` keeps from copper of class `other`.
    fn between(&self, cg: &ClassGeom, other: u16) -> Coord {
        let (n, o) = (self.rules.classes.len(), usize::from(other));
        match self.closer.get(usize::from(cg.class) * n + o) {
            Some(&c) if c != Coord::MAX => c,
            _ => cg.clearance.max(self.rules.classes[o.min(n - 1)].clearance),
        }
    }

    pub(crate) fn near(&self, q: Rect) -> Vec<u32> {
        if self.items.is_empty() {
            return Vec::new();
        }
        self.index.query(q.inflate(self.reach), &self.boxes)
    }

    /// Indices of fills whose box meets `q` inflated by the reach.
    fn near_fills(&self, q: Rect) -> Vec<u32> {
        if self.fills.is_empty() {
            return Vec::new();
        }
        self.fill_index.query(q.inflate(self.reach), &self.fill_boxes)
    }

    /// The rule areas whose box meets `q`.
    fn near_rules(&self, q: Rect) -> impl Iterator<Item = &RuleArea> {
        let near = if self.rule_areas.is_empty() {
            Vec::new()
        } else {
            self.rule_index.query(q, &self.rule_boxes)
        };
        near.into_iter().map(|i| &self.rule_areas[i as usize])
    }

    /// `true` when `p` lies inside a stored fill on `layer` (any net).
    #[must_use]
    pub fn in_fill(&self, p: Point, layer: LayerId) -> bool {
        self.near_fills(Rect::new(p, p)).into_iter().any(|i| {
            let f = &self.fills[i as usize];
            f.layer == layer && f.index.contains(p)
        })
    }

    /// Is new copper `h` of kind `kind` and class `cg` on `layers` too near the obstacle `i`,
    /// if that is copper? Rules about parts and places are asked for this one.
    fn too_near(
        &self,
        h: &Hull,
        kind: ItemType,
        layers: LayerSet,
        i: usize,
        cg: &ClassGeom,
    ) -> bool {
        let o = &self.items[i];
        let ObsKind::Copper { class, own, .. } = o.kind else { return false };
        if let Some(own) = own {
            return h.clearance_violated(&o.hull, own);
        }
        let class = self.between(cg, class);
        let Some(p) = &self.places else { return h.clearance_violated(&o.hull, class) };
        if !h.clearance_violated(&o.hull, class.max(p.widest)) {
            return false;
        }
        let on = LayerSet(layers.0 & o.layers.0);
        let ask = || p.need(h, kind, on, o, cg).unwrap_or(class);
        let memo = p.memo.as_ref().and_then(|m| Some((m, m.slot(i, o, kind, cg.class, on)?)));
        let need = memo.map_or_else(ask, |(m, slot)| m.get(slot, h, ask));
        h.clearance_violated(&o.hull, need)
            || (kind == ItemType::Track && h.clearance_violated(&o.hull, p.due(h, o, cg)))
    }

    fn inside_board(&self, p: Point) -> bool {
        self.outline_outer.contains(p) && !self.outline_holes.iter().any(|h| h.contains(p))
    }

    /// What may matter to track copper on `layer` anywhere in `q`.
    fn beside(&self, q: Rect, layer: LayerId) -> Beside {
        let mut items = self.near(q);
        items.retain(|&i| {
            let o = &self.items[i as usize];
            matches!(o.kind, ObsKind::Edge) || o.layers.contains(layer)
        });
        let mut fills = self.near_fills(q);
        fills.retain(|&i| self.fills[i as usize].layer == layer);
        Beside { items, fills }
    }

    /// Exact state of track copper `h` (a disk or capsule of track radius) on `layer`.
    #[must_use]
    pub fn classify_track(&self, h: &Hull, layer: LayerId, cg: &ClassGeom) -> u32 {
        self.classify_track_among(h, layer, cg, &self.beside(h.bbox(), layer))
    }

    /// [`Self::classify_track`] with the answer of [`Self::beside`] for a box that holds `h`.
    fn classify_track_among(
        &self,
        h: &Hull,
        layer: LayerId,
        cg: &ClassGeom,
        beside: &Beside,
    ) -> u32 {
        if !h.pts.iter().all(|&p| self.inside_board(p)) {
            return BLOCKED;
        }
        for k in &self.keep_areas {
            if k.no_tracks && k.layers.contains(layer) && h.pts.iter().any(|&p| k.area.contains(p))
            {
                return BLOCKED;
            }
        }
        if self.near_rules(h.bbox()).any(|a| {
            a.keep.items.tracks && a.keep.layers.contains(layer) && a.bars(cg) && a.touches(h)
        }) {
            return BLOCKED;
        }
        let mut state = FREE;
        let q = h.bbox().inflate(self.reach);
        for &i in beside.items.iter().filter(|&&i| self.boxes[i as usize].intersects(q)) {
            let o = &self.items[i as usize];
            match o.kind {
                ObsKind::Edge => {
                    if h.clearance_violated(&o.hull, self.rules.edge_clearance) {
                        return BLOCKED;
                    }
                }
                ObsKind::KeepoutEdge { no_tracks, .. } => {
                    if no_tracks && h.clearance_violated(&o.hull, 0) {
                        return BLOCKED;
                    }
                }
                ObsKind::Copper { .. } => {
                    if self.too_near(h, ItemType::Track, LayerSet::single(layer), i as usize, cg) {
                        state = merge(state, o.net);
                    }
                }
                ObsKind::Hole { .. } => {
                    if h.clearance_violated(&o.hull, self.rules.hole_clearance) {
                        state = merge(state, o.net);
                    }
                }
            }
            if state == BLOCKED {
                return BLOCKED;
            }
        }
        for &i in beside.fills.iter().filter(|&&i| self.fill_boxes[i as usize].intersects(q)) {
            let f = &self.fills[i as usize];
            if f.index.hull_violates(h, self.between(cg, f.class).max(f.clearance)) {
                state = merge(state, f.owner(h));
                if state == BLOCKED {
                    return BLOCKED;
                }
            }
        }
        state
    }

    /// Exact state of a through via of class `cg` centred at `p` (all layers).
    #[must_use]
    pub fn classify_via(&self, p: Point, cg: &ClassGeom) -> u32 {
        self.classify_via_in(p, cg, None, None)
    }

    /// Exact state of a via of `diameter` / `drill` that exists only on the copper layers
    /// `span`: copper, keep-outs and fills on other layers are irrelevant to it, and holes
    /// of other vias matter only where they share a layer (hole-to-hole always applies).
    #[must_use]
    pub fn classify_span_via(
        &self,
        p: Point,
        cg: &ClassGeom,
        diameter: Coord,
        drill: Coord,
        span: LayerSet,
    ) -> u32 {
        let cg =
            ClassGeom { via_diameter: diameter, via_radius: diameter / 2, via_drill: drill, ..*cg };
        self.classify_via_in(p, &cg, None, Some(span))
    }

    /// Like [`Obstacles::classify_via`], but the via may sit inside its own pad: the pad
    /// copper `own` of net `net` is neither a policy block nor a clearance conflict (the
    /// caller guarantees the via copper lies within it). Every other pad stays blocking.
    #[must_use]
    pub fn classify_via_in_pad(&self, p: Point, cg: &ClassGeom, own: &Hull, net: NetId) -> u32 {
        self.classify_via_in(p, cg, Some((own, net)), None)
    }

    fn classify_via_in(
        &self,
        p: Point,
        cg: &ClassGeom,
        own: Option<(&Hull, NetId)>,
        span: Option<LayerSet>,
    ) -> u32 {
        // Does an item on `layers` matter to this via? (`span == None`: all layers.)
        let on_span = |layers: LayerSet| span.is_none_or(|s| layers.intersects(s));
        if !self.inside_board(p) {
            return BLOCKED;
        }
        if self.keep_areas.iter().any(|k| k.no_vias && on_span(k.layers) && k.area.contains(p)) {
            return BLOCKED;
        }
        let copper = Hull::disk(p, cg.via_radius);
        if self.near_rules(copper.bbox()).any(|a| {
            a.keep.items.vias && on_span(a.keep.layers) && a.bars(cg) && a.touches(&copper)
        }) {
            return BLOCKED;
        }
        let drill = Hull::disk(p, cg.via_drill / 2);
        let mut state = FREE;
        for i in self.near(copper.bbox()) {
            let o = &self.items[i as usize];
            match o.kind {
                ObsKind::Edge => {
                    if copper.clearance_violated(&o.hull, self.rules.edge_clearance) {
                        return BLOCKED;
                    }
                }
                ObsKind::KeepoutEdge { no_vias, .. } => {
                    if no_vias && on_span(o.layers) && copper.clearance_violated(&o.hull, 0) {
                        return BLOCKED;
                    }
                }
                ObsKind::Copper { .. } if !on_span(o.layers) => {}
                ObsKind::Copper { pad: true, .. }
                    if own.is_some_and(|(h, n)| o.net == n && &o.hull == h) => {}
                ObsKind::Copper { pad, .. } => {
                    // Policy: no via-in-pad (any net) unless explicitly allowed above.
                    if pad && copper.clearance_violated(&o.hull, 0) {
                        return BLOCKED;
                    }
                    if self.too_near(
                        &copper,
                        ItemType::Via,
                        span.unwrap_or(o.layers),
                        i as usize,
                        cg,
                    ) || drill.clearance_violated(&o.hull, self.rules.hole_clearance)
                    {
                        state = merge(state, o.net);
                    }
                }
                ObsKind::Hole { h2h } => {
                    if drill.clearance_violated(&o.hull, h2h) {
                        return BLOCKED;
                    }
                    if on_span(o.layers)
                        && copper.clearance_violated(&o.hull, self.rules.hole_clearance)
                    {
                        state = merge(state, o.net);
                    }
                }
            }
            if state == BLOCKED {
                return BLOCKED;
            }
        }
        for i in self.near_fills(copper.bbox()) {
            let f = &self.fills[i as usize];
            let on_layer = span.is_none_or(|s| s.contains(f.layer));
            // See `Board::hole_near_tie`.
            let tie = on_layer && !f.tied.is_empty();
            if tie && f.index.hull_violates(&drill, self.rules.hole_clearance) {
                return BLOCKED;
            }
            if on_layer
                && f.index.hull_violates(&copper, self.between(cg, f.class).max(f.clearance))
            {
                state = merge(state, f.owner(&copper));
                if state == BLOCKED {
                    return BLOCKED;
                }
            }
        }
        state
    }

    /// Conservative capsules (supersets) of the obstacles relevant on `layer`.
    #[must_use]
    pub fn capsules_on(&self, layer: LayerId) -> Vec<Capsule> {
        let mut caps: Vec<Capsule> = self
            .items
            .iter()
            .filter(|o| match o.kind {
                ObsKind::Copper { .. } | ObsKind::KeepoutEdge { .. } => o.layers.contains(layer),
                ObsKind::Hole { .. } | ObsKind::Edge => true,
            })
            .map(|o| bounding_capsule(&o.hull))
            .collect();
        // Fill boundaries (the accelerator only skips sites far from all boundaries; sites
        // *inside* a fill are never skipped, see `compute`).
        for f in self.fills.iter().filter(|f| f.layer == layer) {
            for e in f.index.polygon().edges() {
                caps.push(bounding_capsule(&Hull::capsule(e.a, e.b, 0)));
            }
        }
        for k in self.rule_areas.iter().map(|a| &a.keep).filter(|k| k.layers.contains(layer)) {
            for e in std::iter::once(&k.area).chain(&k.holes).flat_map(Polygon::edges) {
                caps.push(bounding_capsule(&Hull::capsule(e.a, e.b, 0)));
            }
        }
        caps
    }
}

/// A capsule containing `h` (superset), used for accelerator fields.
#[must_use]
pub fn bounding_capsule(h: &Hull) -> Capsule {
    let c = |p: Point| [p.x, p.y];
    match h.pts.len() {
        0 => Capsule { a: [0, 0], b: [0, 0], radius: h.radius },
        1 => Capsule { a: c(h.pts[0]), b: c(h.pts[0]), radius: h.radius },
        2 => Capsule { a: c(h.pts[0]), b: c(h.pts[1]), radius: h.radius },
        _ => {
            let bb = Rect::from_points(&h.pts).unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN));
            let cen = bb.center();
            let (a, b) = if bb.width() >= bb.height() {
                let d = (bb.width() - bb.height()) / 2;
                (Point::new(cen.x - d, cen.y), Point::new(cen.x + d, cen.y))
            } else {
                let d = (bb.height() - bb.width()) / 2;
                (Point::new(cen.x, cen.y - d), Point::new(cen.x, cen.y + d))
            };
            let seg = ferroute_geom::Segment::new(a, b);
            let far = h.pts.iter().map(|&p| point_segment_dist(p, seg)).fold(0.0, f64::max);
            #[allow(clippy::cast_possible_truncation)]
            let r = far.ceil() as Coord + 2 + h.radius;
            Capsule { a: c(a), b: c(b), radius: r }
        }
    }
}

/// Per-class legality tables.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClassLegality {
    /// Per node.
    pub node: Vec<u32>,
    /// Per node × 4 forward directions ([`FORWARD`]).
    pub edge: Vec<u32>,
    /// Per planar site `(j * nx + i)`.
    pub via: Vec<u32>,
    /// Blind / buried / micro via states per span, indexed by
    /// [`crate::vspan::ViaModel::span_index`]; empty vectors for spans without a kind.
    pub via_span: Vec<Vec<u32>>,
}

impl ClassLegality {
    /// The table of a class that no net to route has: nothing is legal.
    #[must_use]
    pub fn blocked(grid: &Grid, vm: &ViaModel) -> Self {
        let mut via_span: Vec<Vec<u32>> = Vec::new();
        if vm.spans_enabled() {
            via_span = vec![Vec::new(); (vm.nl * vm.nl) as usize];
            for (lo, hi) in (0..vm.nl).flat_map(|lo| (lo + 1..vm.nl).map(move |hi| (lo, hi))) {
                if vm.span_kind(lo, hi).is_some() {
                    via_span[vm.span_index(lo, hi)] = vec![BLOCKED; grid.plane()];
                }
            }
        }
        Self {
            node: vec![BLOCKED; grid.len()],
            edge: vec![BLOCKED; grid.len() * 4],
            via: vec![BLOCKED; grid.plane()],
            via_span,
        }
    }

    /// State of the edge leaving `n` in forward slot `slot`.
    #[must_use]
    pub fn edge_state(&self, n: NodeIdx, slot: usize) -> u32 {
        self.edge[n as usize * 4 + slot]
    }
}

/// Optional accelerator: per-layer approximate distance field to obstacle supersets.
#[derive(Debug)]
pub struct AccelField {
    pub per_layer: Vec<Vec<f32>>,
    pub bound: f64,
    pub backend: &'static str,
}

impl AccelField {
    /// Computes the field with `backend` for every grid layer.
    ///
    /// # Errors
    /// Propagates backend errors.
    pub fn compute(
        grid: &Grid,
        obs: &Obstacles,
        backend: &dyn ClearanceBackend,
        cutoff: Coord,
    ) -> Result<Self, ferroute_gpu::ComputeError> {
        let spec = GridSpec {
            origin: [grid.origin.x, grid.origin.y],
            pitch: grid.pitch,
            nx: grid.nx,
            ny: grid.ny,
        };
        let mut per_layer = Vec::with_capacity(grid.layers.len());
        let mut bound: f64 = 0.0;
        for &l in &grid.layers {
            let caps = obs.capsules_on(l);
            let f =
                backend.clearance_field(&FieldRequest { grid: spec, obstacles: &caps, cutoff })?;
            bound = bound.max(f.error_bound_nm);
            per_layer.push(f.values);
        }
        Ok(Self { per_layer, bound, backend: backend.name() })
    }

    /// `true` when the node is provably farther than `threshold` from every obstacle.
    fn far(&self, grid: &Grid, n: NodeIdx, threshold: f64) -> bool {
        let (_, _, l) = grid.coords(n);
        let v = f64::from(self.per_layer[l as usize][grid.planar(n) as usize]);
        v > threshold + self.bound + 1.0
    }
}

/// Computes the legality tables of one class.
#[must_use]
pub fn compute(
    grid: &Grid,
    obs: &Obstacles,
    cg: &ClassGeom,
    accel: Option<&AccelField>,
) -> ClassLegality {
    compute_with(grid, obs, cg, accel, &ViaModel::through_only())
}

/// Like [`compute`], plus the per-span via tables of `vm` (blind, buried, micro).
#[must_use]
pub fn compute_with(
    grid: &Grid,
    obs: &Obstacles,
    cg: &ClassGeom,
    accel: Option<&AccelField>,
    vm: &ViaModel,
) -> ClassLegality {
    let reach = {
        let r = &obs.rules;
        r.max_clearance()
            .max(cg.clearance)
            .max(r.hole_clearance)
            .max(r.edge_clearance)
            .max(obs.widest_own)
            .max(obs.places.as_ref().map_or(0, |p| p.widest))
    };
    #[allow(clippy::cast_precision_loss)]
    let node_thr = (cg.track_radius + reach) as f64;
    #[allow(clippy::cast_precision_loss)]
    let edge_thr = node_thr + grid.pitch as f64 * std::f64::consts::FRAC_1_SQRT_2;
    let nx = grid.nx as usize;
    let mut node = vec![BLOCKED; grid.len()];
    node.par_chunks_mut(nx).enumerate().for_each(|(row, out)| {
        let row = u32::try_from(row).unwrap_or(u32::MAX);
        let (j, l) = (row % grid.ny, row / grid.ny);
        let layer = grid.layers[l as usize];
        let cg = &cg.on(layer);
        for (i, s) in out.iter_mut().enumerate() {
            let i = u32::try_from(i).unwrap_or(u32::MAX);
            let p = grid.pos_ij(i, j);
            let n = grid.idx(i, j, l);
            *s = if accel.is_some_and(|a| a.far(grid, n, node_thr)) {
                // Provably far from all obstacle *boundaries*: only containment matters.
                if obs.inside_board(p)
                    && !obs.in_fill(p, layer)
                    && !obs
                        .keep_areas
                        .iter()
                        .any(|k| k.no_tracks && k.layers.contains(layer) && k.area.contains(p))
                    && !obs.near_rules(Rect::new(p, p)).any(|a| {
                        a.keep.items.tracks
                            && a.keep.layers.contains(layer)
                            && a.bars(cg)
                            && a.contains(p)
                    })
                {
                    FREE
                } else {
                    BLOCKED
                }
            } else {
                obs.classify_track(&Hull::disk(p, cg.track_radius), layer, cg)
            };
        }
    });
    let mut edge = vec![BLOCKED; grid.len() * 4];
    edge.par_chunks_mut(nx * 4).enumerate().for_each(|(row, out)| {
        let row = u32::try_from(row).unwrap_or(u32::MAX);
        let (j, l) = (row % grid.ny, row / grid.ny);
        let layer = grid.layers[l as usize];
        let cg = &cg.on(layer);
        for i in 0..grid.nx {
            let a = grid.idx(i, j, l);
            if node[a as usize] == BLOCKED {
                continue;
            }
            // The four segments share their neighbourhood.
            let mut beside = None;
            for (slot, d) in FORWARD.iter().enumerate() {
                let Some(b) = grid.step(a, *d) else { continue };
                let (sa, sb) = (node[a as usize], node[b as usize]);
                if sa == BLOCKED || sb == BLOCKED {
                    continue;
                }
                let st = if sa == FREE
                    && sb == FREE
                    && accel.is_some_and(|f| f.far(grid, a, edge_thr) && f.far(grid, b, edge_thr))
                {
                    FREE
                } else {
                    let p = grid.pos(a);
                    let around = Rect::new(p, p).inflate(grid.pitch + cg.track_radius);
                    let beside = beside.get_or_insert_with(|| obs.beside(around, layer));
                    let h = Hull::capsule(p, grid.pos(b), cg.track_radius);
                    obs.classify_track_among(&h, layer, cg, beside)
                };
                out[i as usize * 4 + slot] = st;
            }
        }
    });
    let via: Vec<u32> = (0..u32::try_from(grid.plane()).unwrap_or(u32::MAX))
        .into_par_iter()
        .map(|pl| {
            let (i, j) = (pl % grid.nx, pl / grid.nx);
            obs.classify_via(grid.pos_ij(i, j), cg)
        })
        .collect();
    let nl = vm.nl;
    let mut via_span: Vec<Vec<u32>> = Vec::new();
    if vm.spans_enabled() {
        via_span = vec![Vec::new(); (nl * nl) as usize];
        for lo in 0..nl {
            for hi in lo + 1..nl {
                let Some(kind) = vm.span_kind(lo, hi) else { continue };
                let (d, dr) = vm.sizes(kind, cg);
                let span = vm.span_layers(grid, lo, hi);
                via_span[vm.span_index(lo, hi)] = (0..u32::try_from(grid.plane())
                    .unwrap_or(u32::MAX))
                    .into_par_iter()
                    .map(|pl| {
                        let (i, j) = (pl % grid.nx, pl / grid.nx);
                        obs.classify_span_via(grid.pos_ij(i, j), cg, d, dr, span)
                    })
                    .collect();
            }
        }
    }
    ClassLegality { node, edge, via, via_span }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Answers remembered per place are those the rules give for every single shape.
    #[test]
    fn remembered_clearances_are_those_of_the_rules() {
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        use ferroute_board::custom::{Cond, CustomRule, Limits, RuleSide, Severity, SpatialFn};
        use ferroute_board::regions::NamedArea;
        let mut b = BoardBuilder::new(mm(20), mm(20), 2);
        let nets: Vec<NetId> = (0..4).map(|k| b.net(&format!("N{k}"))).collect();
        for (k, at) in [pt10(50, 50), pt10(120, 60), pt10(70, 140)].into_iter().enumerate() {
            b.smd2(&format!("U{k}"), at, 45.0 * k as f64, nets[k], nets[k + 1]);
        }
        b.track(pt10(20, 100), pt10(180, 100), 200_000, 0, nets[0], Origin::Existing);
        b.via(pt10(150, 150), 600_000, 300_000, nets[1], Origin::Existing);
        let mut board = b.build();
        for f in &mut board.footprints {
            (f.has_courtyard, f.courtyard_exact) = (true, true);
        }
        let area = Polygon::from_rect(Rect::new(pt10(90, 90), pt10(190, 190)));
        board.areas.push(NamedArea {
            name: "RF".into(),
            area,
            layers: LayerSet::single(LayerId(0)),
        });
        let place =
            |side, what, pattern: &str| Cond::Spatial { side, what, pattern: pattern.into() };
        let (a, b) = (RuleSide::A, RuleSide::B);
        let rules = [
            (place(a, SpatialFn::Courtyard, "U*"), 50_000),
            (place(b, SpatialFn::Courtyard, "U1"), 400_000),
            (
                Cond::And(vec![
                    place(a, SpatialFn::Area, "RF"),
                    Cond::Not(Box::new(place(b, SpatialFn::EnclosedByArea, "RF"))),
                ]),
                900_000,
            ),
        ];
        board.rules.custom = rules
            .map(|(condition, min)| CustomRule {
                name: "r".into(),
                condition,
                layer: None,
                constraints: vec![(
                    ConstraintKind::Clearance,
                    Limits { min: Some(min), ..Limits::default() },
                )],
                severity: Severity::Error,
            })
            .to_vec();
        let obs = Obstacles::from_board(&board);
        let mut plain = Obstacles::from_board(&board);
        plain.places.as_mut().expect("rules about places").memo = None;
        assert!(obs.places.as_ref().is_some_and(|p| p.memo.is_some()));
        let cg = ClassGeom {
            on: ferroute_board::LayerSet(u64::MAX),
            narrower: Default::default(),
            track_width: 200_000,
            track_radius: 100_000,
            clearance: 200_000,
            via_diameter: 600_000,
            via_radius: 300_000,
            via_drill: 300_000,
            micro_diameter: 300_000,
            micro_drill: 100_000,
            class: 0,
        };
        let mut rng = ferroute_geom::rng::Rng::new(3);
        let mut states = [0_u32; 2];
        for _ in 0..20_000 {
            let mut at = || mm(1) + Coord::try_from(rng.next_u64() % 18_000_000).unwrap();
            let p = Point::new(at(), at());
            let q = Point::new(p.x + at() / 8, p.y + at() / 8);
            let h = Hull::capsule(p, q, cg.track_radius);
            for l in [LayerId(0), LayerId(1)] {
                let s = obs.classify_track(&h, l, &cg);
                assert_eq!(s, plain.classify_track(&h, l, &cg), "{h:?}");
                let wide = obs.beside(h.bbox().inflate(mm(2)), l);
                assert_eq!(s, obs.classify_track_among(&h, l, &cg, &wide), "{h:?}");
                states[usize::from(s == FREE)] += 1;
            }
            assert_eq!(obs.classify_via(p, &cg), plain.classify_via(p, &cg), "{p:?}");
        }
        assert!(states.iter().all(|&n| n > 1_000), "{states:?}");
    }

    #[test]
    fn indexed_rule_areas_answer_as_the_rule_does() {
        let ring = |c: Coord, r: Coord| {
            // A notch, so that the area is not convex.
            Polygon::new(
                [(-r, -r), (r, -r), (r, r), (0, r / 3), (-r, r)]
                    .map(|(x, y)| Point::new(c + x, c + y))
                    .to_vec(),
            )
        };
        let mut board = ferroute_board::builder::BoardBuilder::new(10_000, 10_000, 2).build();
        board.rule_keepouts = vec![RuleKeepout {
            rule: "r".into(),
            severity: ferroute_board::custom::Severity::Error,
            area: ring(5_000, 3_000),
            holes: vec![ring(4_000, 1_000)],
            layers: board.all_layers(),
            items: ferroute_board::regions::DisallowItems { tracks: true, ..Default::default() },
            nets: None,
            parts: None,
            owner: None,
            routing_only: false,
        }];
        let (area, rule) = (&RuleArea::of_board(&board)[0], &board.rule_keepouts[0]);
        let mut rng = ferroute_geom::rng::Rng::new(7);
        let mut hits = 0;
        for _ in 0..20_000 {
            let mut at = || Coord::try_from(rng.next_u64() % 10_000).unwrap();
            let (a, b) = (Point::new(at(), at()), Point::new(at(), at()));
            let h = Hull::capsule(a, b, at() / 20);
            assert_eq!(area.touches(&h), rule.touches(&h), "{h:?}");
            assert_eq!(area.contains(a), rule.contains(a), "{a:?}");
            hits += usize::from(rule.contains(a));
        }
        assert!(hits > 1_000);
    }
}
