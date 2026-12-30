// SPDX-License-Identifier: AGPL-3.0-only
//! Places custom rules talk about: courtyards and named areas in conditions
//! (`A.intersectsCourtyard('U1')`, `A.intersectsArea('RF')`), and `disallow` rules, which
//! become keep-outs that may bar only some nets.
//!
//! Semantics from KiCad 10's behaviour (`pcbexpr_functions.cpp`, `drc_engine.cpp`): the
//! courtyards of both sides count for an item on any layer that reaches more than 5 µm into one, an
//! area counts on its own layers only, `inside..` is an old name of `intersects..`.

use crate::custom::{Cond, ItemCtx, ItemType, RuleSide, Severity, SpatialFn, Tri};
use crate::custom::{ConstraintKind, CustomRule, LayerFilter};
use crate::{Board, Footprint, FootprintId, LayerId, LayerSet, NetId, PadId, Side, glob};
use ferroute_geom::{Coord, Hull, Point, Polygon, Rect, convex_hull};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

/// Growth of a courtyard that bars copper: touching it counts already.
const TOUCH_NM: Coord = 10;
/// KiCad counts an item as inside a courtyard only once it reaches further in than this.
pub const COURTYARD_DEPTH_NM: Coord = 5_000;
/// Conjunctions a `disallow` condition may expand to.
const MAX_TERMS: usize = 64;

/// A zone or rule area with a name (`intersectsArea('name')`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct NamedArea {
    pub name: String,
    pub layers: LayerSet,
    pub area: Polygon,
}

/// A copper graphic drawn in a footprint, stored as the fixed zone `zone` of no net. In a
/// net-tie footprint (`net_tie_pad_groups`) it joins pads of different nets on purpose.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PartCopper {
    /// Index into [`Board::zones`].
    pub zone: u32,
    pub footprint: FootprintId,
    /// The tied pads the graphic touches (empty outside net ties).
    pub pads: Vec<PadId>,
}

/// What a `(constraint disallow ..)` forbids.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[allow(clippy::struct_excessive_bools)]
pub struct DisallowItems {
    pub tracks: bool,
    pub vias: bool,
    pub pads: bool,
    pub footprints: bool,
}

/// A `disallow` rule of the `.kicad_dru`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DisallowRule {
    pub name: String,
    pub condition: Cond,
    pub layer: Option<LayerFilter>,
    pub severity: Severity,
    pub items: DisallowItems,
}

/// Where a `disallow` rule bars items: inside `area`, unless the item lies wholly inside
/// one of `holes`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RuleKeepout {
    pub rule: String,
    pub severity: Severity,
    pub area: Polygon,
    pub holes: Vec<Polygon>,
    pub layers: LayerSet,
    pub items: DisallowItems,
    /// The nets barred (sorted); `None` = every net.
    pub nets: Option<Vec<NetId>>,
    /// The footprints barred, themselves or their pads (sorted); `None` = every one.
    #[serde(default)]
    pub parts: Option<Vec<FootprintId>>,
    /// The footprint whose courtyard `area` is. It must keep its place.
    pub owner: Option<FootprintId>,
    /// Only the router keeps out (see [`confine_clearances`]); no rule is broken here.
    #[serde(default)]
    pub routing_only: bool,
}

impl RuleKeepout {
    #[must_use]
    pub fn bars_net(&self, net: NetId) -> bool {
        self.nets.as_ref().is_none_or(|v| v.binary_search(&net).is_ok())
    }

    #[must_use]
    pub fn bars_part(&self, part: FootprintId) -> bool {
        self.parts.as_ref().is_none_or(|v| v.binary_search(&part).is_ok())
    }

    /// `true` when `h` touches the barred region.
    #[must_use]
    pub fn touches(&self, h: &Hull) -> bool {
        self.area.bbox().is_some_and(|b| b.intersects(h.bbox()))
            && self.area.hull_violates(h, 0)
            && !self.holes.iter().any(|o| o.contains_hull_with_clearance(h, 0))
    }

    /// `true` when `p` lies in the barred region.
    #[must_use]
    pub fn contains(&self, p: Point) -> bool {
        self.area.contains(p) && !self.holes.iter().any(|o| o.contains(p))
    }

    /// Whether `fid` (on `side`) may not have its courtyard here.
    #[must_use]
    pub fn bars_footprint(&self, fid: FootprintId, side: Side, layer_count: u8) -> bool {
        let layer = match side {
            Side::Front => LayerId(0),
            Side::Back => LayerId(layer_count.saturating_sub(1)),
        };
        self.items.footprints
            && self.owner != Some(fid)
            && self.bars_part(fid)
            && self.layers.contains(layer)
    }
}

/// A place a condition names, with the layers it counts on.
struct Region<'a> {
    area: Cow<'a, Polygon>,
    layers: LayerSet,
    owner: Option<FootprintId>,
    /// `area` is exactly KiCad's shape, not a superset of it.
    exact: bool,
}

/// `false` when the courtyard of `f` is certainly more than a nanometre from `near`.
fn may_reach(f: &Footprint, near: Rect) -> bool {
    let r = f.courtyard_local.pts.iter().map(|p| p.x.abs() + p.y.abs()).max().unwrap_or(0) + 4;
    Rect::new(f.placement.pos, f.placement.pos).inflate(r).intersects(near)
}

/// Every place `what('pattern')` names on `board` (with `near`, at least those within a
/// nanometre of it); `None` when that is not known.
fn regions<'a>(
    board: &'a Board,
    what: SpatialFn,
    pattern: &str,
    near: Option<Rect>,
) -> Option<Vec<Region<'a>>> {
    if pattern.to_ascii_uppercase().starts_with("${CLASS:") {
        return None;
    }
    let all = board.all_layers();
    // Rules name most parts in full, and that is quicker to rule out than the place.
    let literal = !pattern.contains(['*', '?']);
    let library = pattern.contains(':');
    let named = |f: &Footprint| {
        if literal {
            f.reference == pattern || (library && f.lib_id == pattern)
        } else {
            glob(pattern, &f.reference) || (library && glob(pattern, &f.lib_id))
        }
    };
    Some(match what {
        SpatialFn::Courtyard => board
            .footprints
            .iter()
            .enumerate()
            .filter(|(_, f)| f.has_courtyard && (!literal || named(f)))
            .filter(|(_, f)| near.is_none_or(|r| may_reach(f, r)) && (literal || named(f)))
            .flat_map(|(i, f)| {
                f.courtyards().into_iter().map(move |c| Region {
                    area: Cow::Owned(c),
                    layers: all,
                    owner: Some(FootprintId(u32::try_from(i).unwrap_or(u32::MAX))),
                    exact: f.courtyard_exact,
                })
            })
            .collect(),
        SpatialFn::Area | SpatialFn::EnclosedByArea => board
            .areas
            .iter()
            .filter(|a| glob(pattern, &a.name))
            .map(|a| Region {
                area: Cow::Borrowed(&a.area),
                layers: a.layers,
                owner: None,
                exact: true,
            })
            .collect(),
    })
}

impl SpatialFn {
    /// Evaluates `ctx.what('pattern')`: unknown while the item's shape is not known, and
    /// while it only touches the superset kept of a courtyard that is not convex.
    pub(crate) fn eval(self, board: &Board, pattern: &str, ctx: &ItemCtx<'_>) -> Tri {
        let Some(places) = regions(board, self, pattern, ctx.hull.map(Hull::bbox).or(ctx.within))
        else {
            return Tri::Maybe;
        };
        let mut out = Tri::False;
        for r in places {
            if ctx.layer.is_some_and(|l| !r.layers.contains(l)) {
                continue;
            }
            let hit = if let Some(h) = ctx.hull {
                self.holds(&r.area, r.exact, h, || r.area.inset(COURTYARD_DEPTH_NM).map(Cow::Owned))
            } else {
                let near = |w: Rect| r.area.bbox().is_none_or(|b| b.inflate(1).intersects(w));
                if ctx.within.is_none_or(near) { Tri::Maybe } else { Tri::False }
            };
            let hit = if ctx.layer.is_none() && r.layers != board.all_layers() {
                hit.and(Tri::Maybe)
            } else {
                hit
            };
            out = out.or(hit);
        }
        out
    }

    /// Whether `h` is in the place `area`, whose inset by [`COURTYARD_DEPTH_NM`] is `core`.
    fn holds<'a>(
        self,
        area: &Polygon,
        exact: bool,
        h: &Hull,
        core: impl FnOnce() -> Option<Cow<'a, Polygon>>,
    ) -> Tri {
        match self {
            Self::EnclosedByArea => Tri::from(area.contains_hull_with_clearance(h, 0)),
            _ if !area.hull_violates(h, 1) => Tri::False,
            Self::Courtyard if exact => match core() {
                Some(core) if core.hull_violates(h, 0) => Tri::True,
                // The inset is exact to the nanometre.
                Some(core) if !core.hull_violates(h, 3) => Tri::False,
                _ => Tri::Maybe,
            },
            _ if exact && area.hull_violates(h, 0) => Tri::True,
            _ => Tri::Maybe,
        }
    }
}

/// The places that the conditions of the clearance rules name, ready to be asked often.
#[derive(Clone, Debug)]
pub struct Spots {
    places: Vec<Spot>,
}

#[derive(Clone, Debug)]
struct Spot {
    what: SpatialFn,
    area: Polygon,
    bbox: Rect,
    core: Option<Polygon>,
    exact: bool,
    /// Position of its answer: places of one term on the same layers share it.
    bit: u32,
}

impl Spots {
    /// `None` where the places are not known or there are too many kinds of them.
    #[must_use]
    pub fn of_clearances(board: &Board) -> Option<Self> {
        let mut terms: Vec<(SpatialFn, &str)> = Vec::new();
        let rules = board.rules.custom.iter();
        for r in rules.filter(|r| r.limits(ConstraintKind::Clearance).is_some()) {
            r.condition.each_place(&mut |what, pattern| {
                if !terms.contains(&(what, pattern)) {
                    terms.push((what, pattern));
                }
            });
        }
        let (mut kinds, mut places) = (Vec::new(), Vec::new());
        for (k, (what, pattern)) in terms.into_iter().enumerate() {
            for r in regions(board, what, pattern, None)? {
                let kind = (k, r.layers);
                let bit = kinds.iter().position(|x| *x == kind).unwrap_or(kinds.len());
                if bit == kinds.len() {
                    kinds.push(kind);
                }
                let Some(bbox) = r.area.bbox() else { continue };
                let courtyard = what == SpatialFn::Courtyard && r.exact;
                places.push(Spot {
                    what,
                    bbox: bbox.inflate(4),
                    core: courtyard.then(|| r.area.inset(COURTYARD_DEPTH_NM)).flatten(),
                    exact: r.exact,
                    area: r.area.into_owned(),
                    bit: u32::try_from(bit).ok()?,
                });
            }
        }
        (kinds.len() <= 32).then_some(Self { places })
    }

    /// Where `h` is: 0 outside all places. Items with the same answer are alike to every
    /// place a clearance rule names.
    #[must_use]
    pub fn of(&self, h: &Hull) -> u64 {
        let bb = h.bbox();
        self.places.iter().filter(|s| s.bbox.intersects(bb)).fold(0, |all, s| {
            let held = s.what.holds(&s.area, s.exact, h, || s.core.as_ref().map(Cow::Borrowed));
            let bits = match held {
                Tri::False => 0,
                Tri::Maybe => 1,
                Tri::True => 3,
            };
            all | bits << (2 * s.bit)
        })
    }
}

/// A condition term or its negation.
type Term<'a> = (bool, &'a Cond);

fn any(v: &[Cond], want: bool) -> Option<Vec<Vec<Term<'_>>>> {
    let mut out = Vec::new();
    for c in v {
        out.extend(expand(c, want)?);
    }
    (out.len() <= MAX_TERMS).then_some(out)
}

/// `cond` (negated when `!want`) as an "or" of "and"s; `None` when it grows too large.
fn expand(cond: &Cond, want: bool) -> Option<Vec<Vec<Term<'_>>>> {
    match cond {
        Cond::Not(c) => expand(c, !want),
        Cond::Or(v) if want => any(v, want),
        Cond::And(v) if !want => any(v, want),
        Cond::And(v) | Cond::Or(v) => {
            let mut out = vec![Vec::new()];
            for c in v {
                let next = expand(c, want)?;
                if out.len() * next.len() > MAX_TERMS {
                    return None;
                }
                out = out
                    .iter()
                    .flat_map(|a| next.iter().map(move |b| [a.as_slice(), b].concat()))
                    .collect();
            }
            Some(out)
        }
        _ => Some(vec![vec![(want, cond)]]),
    }
}

/// `p` grown by [`TOUCH_NM`] (convex).
fn grown(p: &Polygon) -> Polygon {
    let pts: Vec<Point> = p
        .pts
        .iter()
        .flat_map(|q| {
            [(1, 1), (1, -1), (-1, 1), (-1, -1)]
                .map(|(x, y)| Point::new(q.x + x * TOUCH_NM, q.y + y * TOUCH_NM))
        })
        .collect();
    Polygon::new(convex_hull(&pts))
}

/// Turns the board's `disallow` rules into [`Board::rule_keepouts`]. A term that cannot be
/// evaluated bars more, never less, as long as the rule names a place; without one it
/// would bar the whole board, so that rule is left out. Returns what the user must know.
pub fn compile_disallow(board: &mut Board) -> Vec<String> {
    let mut notes = Vec::new();
    let mut out: Vec<RuleKeepout> = Vec::new();
    for rule in &board.rules.disallow {
        if rule.severity.is_suppressed() {
            continue;
        }
        let Some(terms) = expand(&rule.condition, true) else {
            notes.push(format!("rule '{}': condition too complex; not enforced", rule.name));
            continue;
        };
        for t in &terms {
            match keepouts_of(board, rule, t) {
                Ok(v) => out.extend(v.into_iter().filter(|k| !out.contains(k)).collect::<Vec<_>>()),
                Err(e) => notes.push(format!("rule '{}': {e}; not enforced", rule.name)),
            }
        }
    }
    board.rule_keepouts = out;
    notes
}

fn keepouts_of(
    board: &Board,
    rule: &DisallowRule,
    terms: &[Term<'_>],
) -> Result<Vec<RuleKeepout>, String> {
    let (mut inside, mut outside, mut plain) = (Vec::new(), Vec::new(), Vec::new());
    for &(want, c) in terms {
        match c {
            // `disallow` looks at one item: there is no B.
            Cond::Spatial { side: RuleSide::B, .. } if want => return Ok(Vec::new()),
            Cond::Spatial { side: RuleSide::B, .. } => {}
            Cond::Spatial { what, pattern, .. } => {
                if let Some(r) = regions(board, *what, pattern, None) {
                    if want { inside.push(r) } else { outside.extend(r) }
                } else if want {
                    return Err(format!("the parts of {pattern} are not known"));
                }
            }
            _ => plain.push((want, c)),
        }
    }
    if inside.is_empty()
        && let Some((_, Cond::Unsupported(u))) =
            plain.iter().find(|(_, c)| matches!(c, Cond::Unsupported(_)))
    {
        return Err(format!("`{u}` cannot be evaluated"));
    }
    let base = if inside.is_empty() {
        let bb = board.outline.outer.bbox().ok_or("the board has no outline")?;
        vec![Region {
            area: Cow::Owned(Polygon::from_rect(bb.inflate(1_000_000))),
            layers: board.all_layers(),
            owner: None,
            exact: true,
        }]
    } else {
        // Every named place must be touched: the first one bars, where the others are near.
        let rest = inside.split_off(1);
        let mut first = inside.remove(0);
        first.retain(|r| {
            rest.iter().all(|o| {
                o.iter().any(|x| match (x.area.bbox(), r.area.bbox()) {
                    (Some(a), Some(b)) => a.intersects(b.inflate(1_000_000)),
                    _ => false,
                })
            })
        });
        first
    };
    let mut out = Vec::new();
    for r in base {
        // Layers with the same exempt places and nets make one keep-out.
        type Key = (Vec<usize>, Vec<Barred>);
        let mut groups: BTreeMap<Key, LayerSet> = BTreeMap::new();
        for l in r.layers.iter() {
            let holes: Vec<usize> =
                (0..outside.len()).filter(|&i| outside[i].layers.contains(l)).collect();
            let nets =
                [ItemType::Track, ItemType::Via, ItemType::Pad, ItemType::Footprint].map(|k| {
                    (
                        barred_nets(board, rule, &plain, k, l),
                        barred_parts(board, rule, &plain, k, l),
                    )
                });
            groups.entry((holes, nets.to_vec())).or_default().0 |= LayerSet::single(l).0;
        }
        let area = if r.owner.is_some() { grown(&r.area) } else { r.area.clone().into_owned() };
        for ((holes, nets), layers) in groups {
            let i = rule.items;
            let kinds = [
                DisallowItems { tracks: i.tracks, ..DisallowItems::default() },
                DisallowItems { vias: i.vias, ..DisallowItems::default() },
                DisallowItems { pads: i.pads, ..DisallowItems::default() },
                DisallowItems { footprints: i.footprints, ..DisallowItems::default() },
            ];
            let mut by_nets: BTreeMap<Barred, DisallowItems> = BTreeMap::new();
            for (k, n) in kinds.into_iter().zip(nets) {
                let some = n.0.as_ref().is_none_or(|v| !v.is_empty())
                    && n.1.as_ref().is_none_or(|v| !v.is_empty());
                if k != DisallowItems::default() && some {
                    let e = by_nets.entry(n).or_default();
                    e.tracks |= k.tracks;
                    e.vias |= k.vias;
                    e.pads |= k.pads;
                    e.footprints |= k.footprints;
                }
            }
            // A hole is only free where the item cannot touch the exempt shape's superset.
            for ((nets, parts), items) in by_nets {
                out.push(RuleKeepout {
                    rule: rule.name.clone(),
                    severity: rule.severity,
                    area: area.clone(),
                    holes: holes
                        .iter()
                        .filter(|&&h| outside[h].exact)
                        .map(|&h| outside[h].area.clone().into_owned())
                        .collect(),
                    layers,
                    items,
                    nets,
                    parts,
                    owner: r.owner,
                    routing_only: false,
                });
            }
        }
    }
    Ok(out)
}

/// The name [`Board::rule_keepouts`] made from solder-mask openings carry.
pub const MASK_OPENING: &str = "solder-mask opening";

/// An opening drawn on a solder-mask layer (a pad's own opening is not one).
#[derive(Clone, Debug)]
pub struct MaskOpening {
    pub polys: Vec<Polygon>,
    /// The outer copper layer it lays bare.
    pub layer: LayerId,
    /// The footprint it is drawn in.
    pub owner: Option<FootprintId>,
}

/// Copper of two nets in one mask opening is a solder bridge (KiCad: `solder_mask_bridge`).
/// An opening therefore bars tracks and vias of every net that has no pad, copper or pour
/// in it yet.
pub fn keep_out_of_openings(board: &mut Board, openings: &[MaskOpening], severity: Severity) {
    if severity.is_suppressed() {
        return;
    }
    let mut out = Vec::new();
    for o in openings {
        let Some(bb) = o.polys.iter().filter_map(Polygon::bbox).reduce(Rect::union) else {
            continue;
        };
        let on = |layers: LayerSet, h: &Hull| {
            layers.contains(o.layer)
                && h.bbox().intersects(bb)
                && o.polys.iter().any(|p| p.hull_violates(h, 0))
        };
        let pads: Vec<(NetId, Hull)> = (0..board.pads.len())
            .map(|i| PadId(u32::try_from(i).unwrap_or(u32::MAX)))
            .map(|id| (board.pad(id), board.pad_hull(id)))
            .filter(|(p, h)| on(p.layers, h))
            .map(|(p, h)| (p.net, h))
            .collect();
        let tracks = board.tracks.iter().filter(|t| on(LayerSet::single(t.layer), &t.hull()));
        let arcs = board
            .arcs
            .iter()
            .filter(|a| a.hulls().iter().any(|h| on(LayerSet::single(a.layer), h)));
        let vias = board.vias.iter().filter(|v| on(v.layers, &v.hull()));
        let pours = board.zones.iter().filter(|z| {
            z.layers.contains(o.layer) && o.polys.iter().any(|p| p.intersects(&z.outline))
        });
        let bare: BTreeSet<NetId> = pads
            .iter()
            .map(|p| p.0)
            .chain(tracks.map(|t| t.net))
            .chain(arcs.map(|a| a.net))
            .chain(vias.map(|v| v.net))
            .chain(pours.map(|z| z.net))
            .collect();
        let nets = (!bare.is_empty()).then(|| {
            let ids = (1..board.nets.len()).map(|i| NetId(u32::try_from(i).unwrap_or(u32::MAX)));
            ids.filter(|n| !bare.contains(n)).collect::<Vec<_>>()
        });
        // The pad's clearance keeps other nets out of an opening that only frames the pad.
        let framed = |p: &Polygon| {
            pads.iter().any(|(net, h)| {
                let c = board.rules.class_of(board, *net).clearance;
                *net != NetId::NONE
                    && p.pts.iter().all(|&q| h.clearance_violated(&Hull::disk(q, 0), c))
            })
        };
        out.extend(o.polys.iter().filter(|p| !framed(p)).map(|p| RuleKeepout {
            rule: MASK_OPENING.into(),
            severity,
            area: p.clone(),
            holes: Vec::new(),
            layers: LayerSet::single(o.layer),
            items: DisallowItems { tracks: true, vias: true, pads: true, footprints: false },
            nets: nets.clone(),
            parts: None,
            owner: o.owner,
            routing_only: false,
        }));
    }
    board.rule_keepouts.extend(out);
}

/// Clearance rules about a place (`A.insideCourtyard('T1')`: 2 mm) that ask for more than
/// twice the net classes' clearance would close the board if every net kept that distance
/// everywhere. Nets without a pad there stay out of the place instead, and only those with
/// one route at the rule's distance. Returns, per custom rule handled this way, the nets
/// that take its distance; adds the keep-outs for the others.
pub(crate) fn confine_clearances(board: &mut Board) -> BTreeMap<usize, Vec<NetId>> {
    board.rule_keepouts.retain(|k| !k.routing_only);
    let (mut raised, mut keep) = (BTreeMap::new(), Vec::new());
    // The project's own classes: those derived here would change a second call's verdict.
    let r = &board.rules;
    let own = r
        .classes
        .iter()
        .enumerate()
        .filter(|(i, _)| !r.derived_from.contains_key(&u16::try_from(*i).unwrap_or(u16::MAX)));
    let widest = own.map(|(_, c)| c.clearance).fold(0, Coord::max);
    for (i, rule) in board.rules.custom.iter().enumerate() {
        let min = rule.limits(ConstraintKind::Clearance).and_then(|l| l.min).unwrap_or(0);
        if min > 2 * widest
            && !rule.severity.is_suppressed()
            && let Some((nets, outside)) = confined(board, rule)
        {
            raised.insert(i, nets);
            keep.extend(outside);
        }
    }
    board.rule_keepouts.extend(keep);
    raised
}

/// What the tracks of one net owe outside a place because they lead into it: KiCad judges a
/// track as a whole, so a long one that enters `T1`'s courtyard keeps that rule's clearance
/// along all of it.
#[derive(Clone, Debug, Default)]
pub struct TrackDues {
    /// Per rule: its clearance and its places (`None`: anywhere).
    dues: Vec<(Coord, Option<Vec<Polygon>>)>,
    /// How far a track may go on: the size of the board.
    reach: Coord,
}

impl TrackDues {
    #[must_use]
    pub fn of(board: &Board, net: NetId) -> Self {
        let r = &board.rules;
        let file = r.file_class_of(board, net).clearance;
        let now = r.class_of(board, net).clearance;
        let me = ItemCtx { net: Some(net), ..ItemCtx::UNKNOWN };
        let mut dues = Vec::new();
        for rule in r.custom.iter().filter(|c| c.condition.names_a_place()) {
            let min = rule.limits(ConstraintKind::Clearance).and_then(|l| l.min).unwrap_or(0);
            // Above its class: the net keeps out of the place instead.
            if (file + 1..=now).contains(&min)
                && rule.condition.eval(board, &me, Some(&ItemCtx::UNKNOWN)) != Tri::False
            {
                dues.push((min, places_of(board, &rule.condition)));
            }
        }
        let size = |r: Rect| (r.max.x - r.min.x).max(r.max.y - r.min.y);
        Self { dues, reach: board.outline.bbox().map_or(0, size) }
    }

    /// The clearance a piece `h` of a track owes wherever it is.
    #[must_use]
    pub fn along(&self, h: &Hull) -> Coord {
        if self.dues.is_empty() {
            return 0;
        }
        let (Some(&a), Some(&b)) = (h.pts.first(), h.pts.last()) else { return 0 };
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let n = dx.abs().max(dy.abs());
        // The end of a piece belongs to the pieces that meet there.
        if n == 0 {
            return 0;
        }
        let k = self.reach / n + 1;
        let line = Hull::capsule(
            Point::new(a.x - k * dx, a.y - k * dy),
            Point::new(b.x + k * dx, b.y + k * dy),
            h.radius,
        );
        let meets = |areas: &Option<Vec<Polygon>>| {
            areas.as_ref().is_none_or(|v| v.iter().any(|p| p.hull_violates(&line, 1)))
        };
        self.dues.iter().filter(|(_, p)| meets(p)).map(|&(c, _)| c).max().unwrap_or(0)
    }
}

/// The places where `cond` can hold; `None` when it may hold away from any.
fn places_of(board: &Board, cond: &Cond) -> Option<Vec<Polygon>> {
    let mut out = Vec::new();
    for terms in expand(cond, true)? {
        out.extend(terms.iter().find_map(|&(want, c)| match c {
            Cond::Spatial { what, pattern, .. } if want => {
                let r = regions(board, *what, pattern, None)?;
                Some(r.into_iter().map(|r| grown(&r.area)).collect::<Vec<_>>())
            }
            _ => None,
        })?);
    }
    Some(out)
}

/// The nets with a pad in a place of `rule`, and the keep-outs of the others; `None` when
/// the rule may also hold away from any place.
fn confined(board: &Board, rule: &CustomRule) -> Option<(Vec<NetId>, Vec<RuleKeepout>)> {
    let (mut inside, mut keep) = (Vec::new(), Vec::new());
    for terms in expand(&rule.condition, true)? {
        let (side, places) = terms.iter().find_map(|&(want, c)| match c {
            Cond::Spatial { side, what, pattern } if want => {
                regions(board, *what, pattern, None).map(|r| (*side, r))
            }
            _ => None,
        })?;
        let probe = with_terms(&terms, None, rule.severity);
        let applies = |n: NetId| {
            let me = ItemCtx { net: Some(n), ..ItemCtx::UNKNOWN };
            let (a, b) = match side {
                RuleSide::A => (me, ItemCtx::UNKNOWN),
                RuleSide::B => (ItemCtx::UNKNOWN, me),
            };
            probe.condition.eval(board, &a, Some(&b)) != Tri::False
        };
        let nets: Vec<NetId> = (1..board.nets.len())
            .map(|i| NetId(u32::try_from(i).unwrap_or(u32::MAX)))
            .filter(|&n| applies(n))
            .collect();
        for r in places {
            let here: BTreeSet<NetId> = board
                .pad_ids()
                .filter(|&p| {
                    board.pad(p).layers.intersects(r.layers)
                        && r.area.hull_violates(&board.pad_hull(p), 1)
                })
                .map(|p| board.pad(p).net)
                .collect();
            let (with, without): (Vec<_>, Vec<_>) = nets.iter().partition(|n| here.contains(n));
            inside.extend(with);
            keep.push(RuleKeepout {
                rule: rule.name.clone(),
                severity: rule.severity,
                area: if r.owner.is_some() { grown(&r.area) } else { r.area.into_owned() },
                holes: Vec::new(),
                layers: r.layers,
                items: DisallowItems { tracks: true, vias: true, ..DisallowItems::default() },
                nets: Some(without),
                parts: None,
                owner: r.owner,
                routing_only: true,
            });
        }
    }
    inside.sort_unstable();
    inside.dedup();
    Some((inside, keep))
}

/// A rule that holds where every one of `terms` does.
fn with_terms(terms: &[Term<'_>], layer: Option<LayerFilter>, severity: Severity) -> CustomRule {
    let conds = terms
        .iter()
        .map(|&(want, c)| if want { c.clone() } else { Cond::Not(Box::new(c.clone())) });
    CustomRule {
        name: String::new(),
        condition: Cond::And(conds.collect()),
        layer,
        constraints: Vec::new(),
        severity,
    }
}

/// The nets whose items of `kind` on `layer` may satisfy every term (`None` = all).
fn barred_nets(
    board: &Board,
    rule: &DisallowRule,
    terms: &[Term<'_>],
    kind: ItemType,
    layer: LayerId,
) -> Option<Vec<NetId>> {
    let probe = with_terms(terms, rule.layer.clone(), rule.severity);
    let nets: Vec<NetId> = (0..board.nets.len())
        .map(|i| NetId(u32::try_from(i).unwrap_or(u32::MAX)))
        .filter(|&n| probe.matches(board, &ItemCtx::new(n, kind).on(layer), None) != Tri::False)
        .collect();
    (nets.len() < board.nets.len()).then_some(nets)
}

/// The nets and the footprints a rule bars; `None` = all.
type Barred = (Option<Vec<NetId>>, Option<Vec<FootprintId>>);

/// The footprints that items of `kind` may belong to where a rule with `terms` bars them.
fn barred_parts(
    board: &Board,
    rule: &DisallowRule,
    terms: &[Term<'_>],
    kind: ItemType,
    layer: LayerId,
) -> Option<Vec<FootprintId>> {
    if !matches!(kind, ItemType::Pad | ItemType::Footprint) {
        return None;
    }
    let probe = with_terms(terms, rule.layer.clone(), rule.severity);
    let ctx = ItemCtx { kind: Some(kind), layer: Some(layer), ..ItemCtx::UNKNOWN };
    let parts: Vec<FootprintId> = (0..board.footprints.len())
        .map(|i| FootprintId(u32::try_from(i).unwrap_or(u32::MAX)))
        .filter(|&f| probe.matches(board, &ctx.in_footprint(f), None) != Tri::False)
        .collect();
    (parts.len() < board.footprints.len()).then_some(parts)
}

impl Board {
    /// `true` when a `disallow` rule bars a track of `net` with copper `h` on `layer`.
    #[must_use]
    pub fn bars_track(&self, net: NetId, layer: LayerId, h: &Hull) -> bool {
        self.rule_keepouts
            .iter()
            .any(|k| k.items.tracks && k.layers.contains(layer) && k.bars_net(net) && k.touches(h))
    }

    /// `true` when a `disallow` rule bars a via of `net` with copper `h` on `layers`.
    #[must_use]
    pub fn bars_via(&self, net: NetId, layers: LayerSet, h: &Hull) -> bool {
        self.rule_keepouts
            .iter()
            .any(|k| k.items.vias && k.layers.intersects(layers) && k.bars_net(net) && k.touches(h))
    }

    /// The footprint graphic whose copper is zone `zone`.
    #[must_use]
    pub fn copper_graphic(&self, zone: u32) -> Option<&PartCopper> {
        self.part_copper.iter().find(|t| t.zone == zone)
    }

    /// The one net whose copper `h` may touch the net-tie copper `zone` on `layer`: that of
    /// the tied pad `h` lies on ([`NetId::NONE`] when it is on none, or on two nets').
    #[must_use]
    pub fn tied_net(&self, zone: u32, layer: LayerId, h: &Hull) -> NetId {
        let mut net = NetId::NONE;
        for &p in self.copper_graphic(zone).map_or(&[][..], |t| &t.pads) {
            let pad = self.pad(p);
            if pad.layers.contains(layer) && self.pad_hull(p).clearance_violated(h, 0) {
                if net != NetId::NONE && net != pad.net {
                    return NetId::NONE;
                }
                net = pad.net;
            }
        }
        net
    }

    /// Whether KiCad lets copper `h` of `net` near the net-tie copper `zone` on `layer`: the
    /// nearest point of that copper lies on the tie's own pad of the net.
    #[must_use]
    pub fn nears_tie_at_pad(&self, zone: u32, layer: LayerId, h: &Hull, net: NetId) -> bool {
        let Some(tie) = self.copper_graphic(zone) else { return false };
        let own = |p: &&PadId| self.pad(**p).net == net && self.pad(**p).layers.contains(layer);
        // Most copper has no pad on the graphic, whose outline may have thousands of edges.
        if !tie.pads.iter().any(|p| own(&p)) {
            return false;
        }
        let mut fills = self.zones[zone as usize].fill_polys().filter(|(l, _)| *l == layer);
        let near = fills.by_ref().filter_map(|(_, p)| p.nearest_to(h));
        let gap = |p: Point| h.distance(&Hull::disk(p, 0));
        let Some(at) = near.min_by(|&a, &b| gap(a).total_cmp(&gap(b))) else { return false };
        let at = Hull::disk(at, TOUCH_NM);
        tie.pads.iter().filter(own).any(|&p| self.pad_hull(p).clearance_violated(&at, 0))
    }

    /// The net-tie copper on `layers` that the drill `hole` comes too near to. A via may
    /// touch the tie from the pad of its net, but its hole keeps the hole clearance from
    /// the tie itself, which is of no net.
    #[must_use]
    pub fn hole_near_tie(&self, layers: LayerSet, hole: &Hull) -> Option<u32> {
        let ties = self.part_copper.iter().filter(|t| !t.pads.is_empty());
        ties.map(|t| t.zone).find(|&z| {
            let mut fills = self.zones[z as usize].fill_polys();
            fills.any(|(l, p)| {
                layers.contains(l) && p.hull_violates(hole, self.rules.hole_clearance)
            })
        })
    }

    /// `true` when `net` has a pad on the net-tie copper `zone`.
    #[must_use]
    pub fn ties_net(&self, zone: u32, net: NetId) -> bool {
        net != NetId::NONE
            && self
                .copper_graphic(zone)
                .is_some_and(|t| t.pads.iter().any(|&p| self.pad(p).net == net))
    }

    /// Footprints that something else on the board is drawn around, so that they must keep
    /// their place: a `disallow` rule's courtyard, or copper graphics, which are only checked where they are.
    pub fn anchored_footprints(&self) -> impl Iterator<Item = FootprintId> + '_ {
        self.rule_keepouts
            .iter()
            .filter_map(|k| k.owner)
            .chain(self.part_copper.iter().map(|t| t.footprint))
    }
}

#[cfg(test)]
mod tests;
