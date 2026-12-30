// SPDX-License-Identifier: AGPL-3.0-only
//! KiCad custom design rules (`<board>.kicad_dru`): data model and exact evaluation.
//!
//! Semantics verified against KiCad 10 (`pcbnew/drc/drc_engine.cpp`,
//! `drc_rule_condition.cpp`): rules are evaluated in file order and the *last* matching
//! rule wins for a constraint type (it overrides the net-class value, it is not merged);
//! conditions are commutative in `A`/`B`; a rule's `(layer ..)` filter must match the layer
//! under test. Conditions we cannot evaluate ([`Cond::Unsupported`]) are *maybe-matching*:
//! they are applied only where that makes a check stricter (never lowers a requirement).

use crate::{Board, FootprintId, LayerId, LayerSet, NetId, glob, glob_any_case};
use ferroute_geom::{Coord, Hull, Rect};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Constraint types we understand.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ConstraintKind {
    Clearance,
    TrackWidth,
    ViaDiameter,
    HoleSize,
    HoleToHole,
    HoleClearance,
    EdgeClearance,
    AnnularWidth,
    DiffPairGap,
    DiffPairUncoupled,
    Length,
    Skew,
}

impl ConstraintKind {
    /// KiCad keyword.
    #[must_use]
    pub const fn keyword(self) -> &'static str {
        match self {
            Self::Clearance => "clearance",
            Self::TrackWidth => "track_width",
            Self::ViaDiameter => "via_diameter",
            Self::HoleSize => "hole_size",
            Self::HoleToHole => "hole_to_hole",
            Self::HoleClearance => "hole_clearance",
            Self::EdgeClearance => "edge_clearance",
            Self::AnnularWidth => "annular_width",
            Self::DiffPairGap => "diff_pair_gap",
            Self::DiffPairUncoupled => "diff_pair_uncoupled",
            Self::Length => "length",
            Self::Skew => "skew",
        }
    }

    /// Parses a KiCad keyword.
    #[must_use]
    pub fn from_keyword(s: &str) -> Option<Self> {
        Some(match s {
            "clearance" => Self::Clearance,
            "track_width" => Self::TrackWidth,
            "via_diameter" => Self::ViaDiameter,
            "hole_size" | "hole" => Self::HoleSize,
            "hole_to_hole" => Self::HoleToHole,
            "hole_clearance" => Self::HoleClearance,
            "edge_clearance" => Self::EdgeClearance,
            "annular_width" => Self::AnnularWidth,
            "diff_pair_gap" => Self::DiffPairGap,
            "diff_pair_uncoupled" => Self::DiffPairUncoupled,
            "length" => Self::Length,
            "skew" => Self::Skew,
            _ => return None,
        })
    }
}

/// `(min ..) (max ..) (opt ..)` of one constraint (nm).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Limits {
    pub min: Option<Coord>,
    pub max: Option<Coord>,
    pub opt: Option<Coord>,
}

/// `(severity ..)` of a rule. Only [`Severity::Error`] is a hard failure (the gate);
/// warnings are reported as non-error violations, `Ignore` / `Exclusion` suppress them.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Severity {
    #[default]
    Error,
    Warning,
    Ignore,
    Exclusion,
}

impl Severity {
    /// Parses a KiCad severity keyword.
    #[must_use]
    pub fn from_keyword(s: &str) -> Option<Self> {
        Some(match s {
            "error" => Self::Error,
            "warning" => Self::Warning,
            "ignore" => Self::Ignore,
            "exclusion" => Self::Exclusion,
            _ => return None,
        })
    }

    /// Strictness order: error > warning > ignore = exclusion.
    const fn rank(self) -> u8 {
        match self {
            Self::Error => 2,
            Self::Warning => 1,
            Self::Ignore | Self::Exclusion => 0,
        }
    }

    /// The stricter of two severities.
    #[must_use]
    pub const fn stricter(self, o: Self) -> Self {
        if o.rank() > self.rank() { o } else { self }
    }

    /// `true` when violations of this severity are suppressed entirely.
    #[must_use]
    pub const fn is_suppressed(self) -> bool {
        self.rank() == 0
    }
}

/// `(layer ..)` filter of a rule.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LayerFilter {
    Outer,
    Inner,
    Named(String),
}

/// Which item of the pair a condition term refers to.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RuleSide {
    A,
    B,
}

/// Item property a condition compares.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Field {
    NetClass,
    NetName,
    Type,
    Layer,
    /// Of the part the item belongs to; KiCad gives other items no such property.
    Reference,
    LibraryLink,
    /// The name of a zone.
    Name,
}

/// Comparison operator.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CmpOp {
    Eq,
    Ne,
}

/// Place an item is compared with.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SpatialFn {
    /// `intersectsCourtyard('REF')` (also `inside..`, `..Front..`, `..Back..`).
    Courtyard,
    /// `intersectsArea('name')` (also `insideArea`, `intersectsKeepout`).
    Area,
    /// `enclosedByArea('name')`.
    EnclosedByArea,
}

/// Condition AST.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Cond {
    /// No condition (always matches).
    True,
    And(Vec<Cond>),
    Or(Vec<Cond>),
    Not(Box<Cond>),
    /// `A.NetClass == 'HV*'`; `value` may contain `*` / `?` wildcards.
    Cmp {
        side: RuleSide,
        field: Field,
        op: CmpOp,
        value: String,
    },
    /// `A.memberOfFootprint('R*')`: the item belongs to a footprint whose reference matches
    /// the KiCad wildcard `pattern` (`*`, `?`, case-sensitive like `wxString::Matches`).
    /// True for pads, footprint graphics and footprint holes; false for tracks, vias and
    /// zones (no parent footprint). Pads / footprint items match by reference when the
    /// evaluator knows their owner (`ItemCtx::footprint`); while it is unknown they
    /// maybe-match, and so do `${CLASS:..}` selectors.
    MemberOfFootprint {
        side: RuleSide,
        pattern: String,
    },
    /// `A.inDiffPair('ETH_?D')`: the item's net is one half of a differential pair (its
    /// complement net exists) whose base name matches the wildcard `pattern` (see
    /// [`dp_base_name`]).
    InDiffPair {
        side: RuleSide,
        pattern: String,
    },
    /// `A.intersectsCourtyard('U1')`, `A.intersectsArea('RF')`, ... (see [`crate::regions`]).
    Spatial {
        side: RuleSide,
        what: SpatialFn,
        pattern: String,
    },
    /// `A.Layer == B.Layer`: never true of a via, which has no single layer (as in KiCad).
    SameLayer,
    /// An expression we cannot evaluate (kept for diagnostics); maybe-matches.
    Unsupported(String),
}

/// One `(rule ..)`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CustomRule {
    pub name: String,
    pub condition: Cond,
    pub layer: Option<LayerFilter>,
    pub constraints: Vec<(ConstraintKind, Limits)>,
    /// `(severity ..)`; defaults to [`Severity::Error`].
    #[serde(default)]
    pub severity: Severity,
}

/// Kind of a board item as seen by conditions (`A.Type`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ItemType {
    Track,
    Via,
    Pad,
    Zone,
    Footprint,
}

impl ItemType {
    const fn name(self) -> &'static str {
        match self {
            Self::Track => "track",
            Self::Via => "via",
            Self::Pad => "pad",
            Self::Zone => "zone",
            Self::Footprint => "footprint",
        }
    }
}

/// One side of an evaluated pair. `None` fields are *unknown* (maybe-matching).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ItemCtx<'a> {
    pub net: Option<NetId>,
    pub kind: Option<ItemType>,
    pub layer: Option<LayerId>,
    /// Owning footprint (pads, footprint graphics and holes); `None` = unknown, which
    /// `memberOfFootprint` treats as a maybe for footprint-borne kinds.
    pub footprint: Option<FootprintId>,
    /// The item's copper (or hole); courtyard and area conditions need it.
    pub hull: Option<&'a Hull>,
    /// Without `hull`: a box the item does not leave.
    pub within: Option<Rect>,
    /// The clearance the item asks for by itself ([`Board::own_clearance`]).
    pub own_clearance: Option<Coord>,
    /// The name of a zone, if known (empty without one).
    pub name: Option<&'a str>,
}

impl<'a> ItemCtx<'a> {
    /// Nothing known about the item.
    pub const UNKNOWN: Self = Self {
        net: None,
        kind: None,
        layer: None,
        footprint: None,
        hull: None,
        within: None,
        own_clearance: None,
        name: None,
    };

    #[must_use]
    pub const fn new(net: NetId, kind: ItemType) -> Self {
        Self { net: Some(net), kind: Some(kind), ..Self::UNKNOWN }
    }

    /// The item belongs to footprint `fp` (`memberOfFootprint` is then decided exactly).
    #[must_use]
    pub const fn in_footprint(self, fp: FootprintId) -> Self {
        Self { footprint: Some(fp), ..self }
    }

    /// The item's shape.
    #[must_use]
    pub const fn shaped(self, hull: &'a Hull) -> Self {
        Self { hull: Some(hull), ..self }
    }

    /// The zone is called `name`.
    #[must_use]
    pub const fn named(self, name: &'a str) -> Self {
        Self { name: Some(name), ..self }
    }

    #[must_use]
    pub const fn on(self, layer: LayerId) -> Self {
        Self { layer: Some(layer), ..self }
    }
}

/// Three-valued truth.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Tri {
    False,
    True,
    Maybe,
}

impl Tri {
    pub(crate) const fn and(self, o: Self) -> Self {
        match (self, o) {
            (Self::False, _) | (_, Self::False) => Self::False,
            (Self::True, Self::True) => Self::True,
            _ => Self::Maybe,
        }
    }
    pub(crate) const fn or(self, o: Self) -> Self {
        match (self, o) {
            (Self::True, _) | (_, Self::True) => Self::True,
            (Self::False, Self::False) => Self::False,
            _ => Self::Maybe,
        }
    }
    const fn not(self) -> Self {
        match self {
            Self::True => Self::False,
            Self::False => Self::True,
            Self::Maybe => Self::Maybe,
        }
    }
    pub(crate) const fn from(b: bool) -> Self {
        if b { Self::True } else { Self::False }
    }
}

/// Class name of `net` as KiCad's `A.NetClass` sees it (derived `<class>/<net>` classes
/// created by ferroute map back to the original class).
fn class_name(board: &Board, net: NetId) -> &str {
    board.rules.file_class_of(board, net).name.as_str()
}

fn layer_is_outer(board: &Board, l: LayerId) -> bool {
    l.0 == 0 || usize::from(l.0) + 1 == board.copper_layers.len()
}

/// KiCad's differential-pair naming: the last character that is not a digit or `_` is the
/// polarity (`+`/`P` or `-`/`N`); the base name is what precedes it. Returns the base
/// name and the complement net's name (`D+_2` → `D`, `D-_2`).
#[must_use]
pub fn dp_base_name(name: &str) -> Option<(String, String)> {
    let cut = name.trim_end_matches(|c: char| c.is_ascii_digit() || c == '_');
    let pol = cut.chars().last()?;
    let other = match pol {
        '+' => '-',
        '-' => '+',
        'P' => 'N',
        'N' => 'P',
        _ => return None,
    };
    let base = &cut[..cut.len() - 1];
    Some((base.to_owned(), format!("{base}{other}{}", &name[cut.len()..])))
}

impl Cond {
    /// Whether a term is not understood, so that the condition may be judged wrongly.
    #[must_use]
    pub fn has_unsupported(&self) -> bool {
        match self {
            Self::Unsupported(_) => true,
            Self::And(v) | Self::Or(v) => v.iter().any(Self::has_unsupported),
            Self::Not(c) => c.has_unsupported(),
            _ => false,
        }
    }

    /// `memberOfFootprint(pattern)` for an item of `kind` whose owning footprint reference
    /// is `owner` (`None` = unknown). KiCad matches with `wxString::Matches` (case-sensitive
    /// `*` / `?`); an empty pattern is an error and evaluates to false.
    #[must_use]
    pub fn member_of_footprint(pattern: &str, kind: Option<ItemType>, owner: Option<&str>) -> Tri {
        if pattern.is_empty() {
            return Tri::False;
        }
        if pattern.get(..8).is_some_and(|p| p.eq_ignore_ascii_case("${CLASS:")) {
            return Tri::Maybe;
        }
        match (owner, kind) {
            (Some(r), _) => Tri::from(glob(pattern, r)),
            (None, Some(ItemType::Track | ItemType::Via | ItemType::Zone)) => Tri::False,
            (None, _) => Tri::Maybe,
        }
    }

    fn cmp(board: &Board, field: Field, op: CmpOp, value: &str, ctx: &ItemCtx<'_>) -> Tri {
        // A property the item does not have equals nothing and differs from nothing.
        let of_part = |text: fn(&crate::Footprint) -> &str| match (ctx.footprint, ctx.kind) {
            (Some(f), _) => {
                Ok(board.footprints.get(f.idx()).map(|f| glob_any_case(value, text(f))))
            }
            (None, Some(ItemType::Track | ItemType::Via | ItemType::Zone)) => Err(Tri::False),
            (None, _) => Ok(None),
        };
        let r = match field {
            Field::Reference | Field::LibraryLink => {
                let text: fn(&crate::Footprint) -> &str =
                    if field == Field::Reference { |f| &f.reference } else { |f| &f.lib_id };
                match of_part(text) {
                    Ok(r) => r,
                    Err(t) => return t,
                }
            }
            Field::Name => match ctx.kind {
                Some(ItemType::Zone) | None => ctx.name.map(|n| glob_any_case(value, n)),
                Some(_) => return Tri::False,
            },
            Field::NetClass => ctx.net.map(|n| {
                let name = class_name(board, n);
                name.split(',').any(|c| glob_any_case(value, c.trim()))
                    || glob_any_case(value, name)
            }),
            Field::NetName => ctx
                .net
                .map(|n| board.nets.get(n.idx()).map_or("", |x| x.name.as_str()))
                .map(|name| glob_any_case(value, name)),
            Field::Type => ctx.kind.map(|k| glob_any_case(value, k.name())),
            Field::Layer => ctx.layer.map(|l| match value {
                "outer" => layer_is_outer(board, l),
                "inner" => !layer_is_outer(board, l),
                v => board.copper_layers.get(usize::from(l.0)).is_some_and(|c| glob(v, &c.name)),
            }),
        };
        match (r, op) {
            (None, _) => Tri::Maybe,
            (Some(b), CmpOp::Eq) => Tri::from(b),
            (Some(b), CmpOp::Ne) => Tri::from(!b),
        }
    }

    /// `true` when the condition compares an item with a courtyard or area.
    #[must_use]
    pub fn names_a_place(&self) -> bool {
        match self {
            Self::And(v) | Self::Or(v) => v.iter().any(Self::names_a_place),
            Self::Not(c) => c.names_a_place(),
            Self::Spatial { .. } => true,
            _ => false,
        }
    }

    /// Calls `f` for every place the condition names.
    pub(crate) fn each_place<'a>(&'a self, f: &mut impl FnMut(SpatialFn, &'a str)) {
        match self {
            Self::And(v) | Self::Or(v) => v.iter().for_each(|c| c.each_place(f)),
            Self::Not(c) => c.each_place(f),
            Self::Spatial { what, pattern, .. } => f(*what, pattern),
            _ => {}
        }
    }

    /// `true` when the condition looks at more than the items' nets and layers: their kind,
    /// their part or their place.
    #[must_use]
    pub fn names_an_item(&self) -> bool {
        match self {
            Self::And(v) | Self::Or(v) => v.iter().any(Self::names_an_item),
            Self::Not(c) => c.names_an_item(),
            Self::Cmp { field, .. } => {
                matches!(field, Field::Type | Field::Reference | Field::LibraryLink | Field::Name)
            }
            Self::MemberOfFootprint { .. } | Self::Spatial { .. } => true,
            _ => false,
        }
    }

    /// `true` when the condition may tell two nets of one class apart.
    fn names_a_net(&self) -> bool {
        match self {
            Self::And(v) | Self::Or(v) => v.iter().any(Self::names_a_net),
            Self::Not(c) => c.names_a_net(),
            Self::Cmp { field, .. } => *field == Field::NetName,
            Self::InDiffPair { .. } => true,
            _ => false,
        }
    }

    /// Evaluates the condition for the ordered pair `(a, b)`; `b = None` is an absent item
    /// (unary constraints), for which every `B.` comparison is false.
    #[must_use]
    pub fn eval(&self, board: &Board, a: &ItemCtx<'_>, b: Option<&ItemCtx<'_>>) -> Tri {
        match self {
            Self::True => Tri::True,
            Self::And(v) => {
                let mut t = Tri::True;
                for c in v {
                    t = t.and(c.eval(board, a, b));
                    if t == Tri::False {
                        break;
                    }
                }
                t
            }
            Self::Or(v) => {
                let mut t = Tri::False;
                for c in v {
                    t = t.or(c.eval(board, a, b));
                    if t == Tri::True {
                        break;
                    }
                }
                t
            }
            Self::Not(c) => c.eval(board, a, b).not(),
            Self::Unsupported(_) => Tri::Maybe,
            Self::SameLayer => b.map_or(Tri::False, |b| {
                if a.kind == Some(ItemType::Via) || b.kind == Some(ItemType::Via) {
                    return Tri::False;
                }
                match (a.kind.zip(b.kind), a.layer.zip(b.layer)) {
                    (Some(_), Some((la, lb))) => Tri::from(la == lb),
                    _ => Tri::Maybe,
                }
            }),
            Self::MemberOfFootprint { side, pattern } => {
                let ctx = match side {
                    RuleSide::A => Some(a),
                    RuleSide::B => b,
                };
                ctx.map_or(Tri::False, |c| {
                    let owner = c
                        .footprint
                        .and_then(|f| board.footprints.get(f.idx()))
                        .map(|f| f.reference.as_str());
                    Self::member_of_footprint(pattern, c.kind, owner)
                })
            }
            Self::Spatial { side, what, pattern } => {
                let ctx = match side {
                    RuleSide::A => Some(a),
                    RuleSide::B => b,
                };
                ctx.map_or(Tri::False, |c| what.eval(board, pattern, c))
            }
            Self::InDiffPair { side, pattern } => {
                let ctx = match side {
                    RuleSide::A => Some(a),
                    RuleSide::B => b,
                };
                ctx.map_or(Tri::False, |c| match c.net {
                    None => Tri::Maybe,
                    Some(n) => Tri::from(
                        board
                            .nets
                            .get(n.idx())
                            .and_then(|net| dp_base_name(&net.name))
                            .is_some_and(|(base, other)| {
                                glob(pattern, &base) && board.nets.iter().any(|x| x.name == other)
                            }),
                    ),
                })
            }
            Self::Cmp { side, field, op, value } => {
                let ctx = match side {
                    RuleSide::A => Some(a),
                    RuleSide::B => b,
                };
                ctx.map_or(Tri::False, |c| Self::cmp(board, *field, *op, value, c))
            }
        }
    }

    /// Commutative evaluation (KiCad tries `(a, b)` and then `(b, a)`).
    #[must_use]
    pub fn eval_commutative(&self, board: &Board, a: &ItemCtx<'_>, b: Option<&ItemCtx<'_>>) -> Tri {
        let t = self.eval(board, a, b);
        match b {
            Some(bb) if t != Tri::True => t.or(self.eval(board, bb, Some(a))),
            _ => t,
        }
    }
}

impl CustomRule {
    fn layer_tri(&self, board: &Board, layer: Option<LayerId>) -> Tri {
        let Some(f) = &self.layer else { return Tri::True };
        let Some(l) = layer else { return Tri::Maybe };
        Tri::from(match f {
            LayerFilter::Outer => layer_is_outer(board, l),
            LayerFilter::Inner => !layer_is_outer(board, l),
            LayerFilter::Named(n) => {
                board.copper_layers.get(usize::from(l.0)).is_some_and(|c| &c.name == n)
            }
        })
    }

    /// Whether the rule applies to the pair on the layer under test.
    #[must_use]
    pub fn matches(&self, board: &Board, a: &ItemCtx<'_>, b: Option<&ItemCtx<'_>>) -> Tri {
        let layer = a.layer.or_else(|| b.and_then(|x| x.layer));
        self.layer_tri(board, layer).and(self.condition.eval_commutative(board, a, b))
    }

    /// The limits for `kind`, when the rule has that constraint.
    #[must_use]
    pub fn limits(&self, kind: ConstraintKind) -> Option<Limits> {
        self.constraints.iter().find(|(k, _)| *k == kind).map(|(_, l)| *l)
    }
}

impl crate::DesignRules {
    /// Whether any custom rule constrains `kind`.
    #[must_use]
    pub fn has_custom(&self, kind: ConstraintKind) -> bool {
        self.custom.iter().any(|r| r.limits(kind).is_some())
    }

    /// Largest `min` of any custom rule of `kind` (0 when none) — sizes query windows.
    #[must_use]
    pub fn max_custom_min(&self, kind: ConstraintKind) -> Coord {
        self.custom.iter().filter_map(|r| r.limits(kind)?.min).max().unwrap_or(0)
    }

    /// Minimum of `kind` for the pair: `base` overridden by the last matching rule
    /// (KiCad winner-takes-all); a maybe-matching rule can only raise the value.
    fn resolve(
        &self,
        board: &Board,
        kind: ConstraintKind,
        a: &ItemCtx<'_>,
        b: Option<&ItemCtx<'_>>,
        base: Coord,
    ) -> Coord {
        let mut cur = base;
        for r in &self.custom {
            let Some(v) = r.limits(kind).and_then(|l| l.min) else { continue };
            match r.matches(board, a, b) {
                Tri::True => cur = v,
                Tri::Maybe => cur = cur.max(v),
                Tri::False => {}
            }
        }
        cur
    }

    /// Smallest `max` of `kind` for the pair: the last definite rule with a `max` sets it
    /// (winner-takes-all), a maybe-matching rule can only lower it. `None` = unbounded.
    #[must_use]
    pub fn max_limit_for(
        &self,
        board: &Board,
        kind: ConstraintKind,
        a: &ItemCtx<'_>,
        b: Option<&ItemCtx<'_>>,
    ) -> Option<Coord> {
        let mut cur: Option<Coord> = None;
        for r in &self.custom {
            let Some(v) = r.limits(kind).and_then(|l| l.max) else { continue };
            match r.matches(board, a, b) {
                Tri::True => cur = Some(v),
                Tri::Maybe => cur = Some(cur.map_or(v, |c| c.min(v))),
                Tri::False => {}
            }
        }
        cur
    }

    /// The `max` of `kind` that holds for `a` whatever else is unknown about it: that of the
    /// last definite rule.
    #[must_use]
    pub fn sure_max(&self, board: &Board, kind: ConstraintKind, a: &ItemCtx<'_>) -> Option<Coord> {
        let rules = self.custom.iter().rev().filter(|r| r.matches(board, a, None) == Tri::True);
        rules.filter_map(|r| r.limits(kind)?.max).next()
    }

    /// Smallest `max` of `kind` over every rule that may apply to an item of `net`
    /// (conservative; pair rules count when `net` can be either side).
    #[must_use]
    pub fn max_limit_for_net(
        &self,
        board: &Board,
        kind: ConstraintKind,
        net: NetId,
        item: Option<ItemType>,
        pair: bool,
    ) -> Option<Coord> {
        let a = ItemCtx { net: Some(net), kind: item, ..ItemCtx::UNKNOWN };
        let other = pair.then_some(ItemCtx::UNKNOWN);
        self.custom
            .iter()
            .filter_map(|r| {
                let v = r.limits(kind)?.max?;
                (r.matches(board, &a, other.as_ref()) != Tri::False).then_some(v)
            })
            .min()
    }

    /// Severity a violation of `kind` between `a` and `b` is reported with: the last
    /// definite rule constraining `kind` decides (default error); a maybe-matching rule can
    /// only make it stricter.
    #[must_use]
    pub fn severity_for(
        &self,
        board: &Board,
        kind: ConstraintKind,
        a: &ItemCtx<'_>,
        b: Option<&ItemCtx<'_>>,
    ) -> Severity {
        let mut cur = Severity::Error;
        for r in &self.custom {
            if r.limits(kind).is_none() {
                continue;
            }
            match r.matches(board, a, b) {
                Tri::True => cur = r.severity,
                Tri::Maybe => cur = cur.stricter(r.severity),
                Tri::False => {}
            }
        }
        cur
    }

    /// Minimum of `kind` demanded by custom rules alone (0 when none applies).
    #[must_use]
    pub fn custom_min_for(
        &self,
        board: &Board,
        kind: ConstraintKind,
        a: &ItemCtx<'_>,
        b: Option<&ItemCtx<'_>>,
    ) -> Coord {
        self.resolve(board, kind, a, b, 0)
    }

    /// Drill-edge to drill-edge distance required between two holes.
    #[must_use]
    pub fn hole_to_hole_for(&self, board: &Board, a: &ItemCtx<'_>, b: &ItemCtx<'_>) -> Coord {
        self.resolve(board, ConstraintKind::HoleToHole, a, Some(b), self.hole_to_hole)
    }

    /// Largest hole-to-hole distance any pair may need (sizes query windows and routing
    /// reach: use this instead of `hole_to_hole` wherever a conservative bound is needed).
    #[must_use]
    pub fn effective_hole_to_hole(&self) -> Coord {
        self.hole_to_hole.max(self.max_custom_min(ConstraintKind::HoleToHole))
    }

    /// Required copper clearance between two items on the layer in their contexts. As in
    /// KiCad, what a pad asks for by itself beats every rule.
    #[must_use]
    pub fn clearance_for(&self, board: &Board, a: &ItemCtx<'_>, b: &ItemCtx<'_>) -> Coord {
        if let Some(own) = a.own_clearance.max(b.own_clearance) {
            return own;
        }
        let base = match (a.net, b.net) {
            // Rules raise the derived classes for every pair of a net; here each pair is
            // asked by itself.
            (Some(x), Some(y)) => {
                let own = |n| self.file_class_of(board, n).clearance;
                self.pair_gap_between(x, y)
                    .unwrap_or_else(|| own(x).max(own(y)).max(self.min_clearance))
            }
            (Some(x), None) | (None, Some(x)) => {
                board.rules.class_of(board, x).clearance.max(self.max_clearance())
            }
            (None, None) => self.max_clearance(),
        };
        self.resolve(board, ConstraintKind::Clearance, a, Some(b), base)
    }

    /// `true` when an explicit custom clearance rule certainly applies to the pair, or a pad
    /// asks for a clearance by itself. KiCad then takes that value outright; otherwise local clearances (a zone's own
    /// clearance) are max'ed with the implicit net-class value.
    #[must_use]
    pub fn clearance_rule_decides(&self, board: &Board, a: &ItemCtx<'_>, b: &ItemCtx<'_>) -> bool {
        let own = a.own_clearance.or(b.own_clearance).is_some();
        own || self.custom.iter().any(|r| {
            r.limits(ConstraintKind::Clearance).and_then(|l| l.min).is_some()
                && r.matches(board, a, Some(b)) == Tri::True
        })
    }

    /// `true` when some clearance rule is about a place.
    #[must_use]
    pub fn clearance_varies_by_place(&self) -> bool {
        self.custom
            .iter()
            .any(|r| r.limits(ConstraintKind::Clearance).is_some() && r.condition.names_a_place())
    }

    /// `true` when some clearance rule is about more than nets and layers, for example about
    /// the pads of one part: then the nets alone do not tell what copper keeps between.
    #[must_use]
    pub fn clearance_varies_by_item(&self) -> bool {
        self.custom
            .iter()
            .any(|r| r.limits(ConstraintKind::Clearance).is_some() && r.condition.names_an_item())
    }

    /// `true` when a clearance rule may treat nets of one class differently.
    #[must_use]
    pub fn clearance_varies_by_net(&self) -> bool {
        self.custom
            .iter()
            .any(|r| r.limits(ConstraintKind::Clearance).is_some() && r.condition.names_a_net())
    }

    /// [`Self::clearance_for`], maximised over `layers` (each layer is tested separately by
    /// KiCad; the geometric distance is layer independent).
    #[must_use]
    pub fn clearance_for_layers(
        &self,
        board: &Board,
        a: &ItemCtx<'_>,
        b: &ItemCtx<'_>,
        layers: LayerSet,
    ) -> Coord {
        let mut it = layers.iter();
        let Some(first) = it.next() else { return self.clearance_for(board, a, b) };
        std::iter::once(first)
            .chain(it)
            .map(|l| self.clearance_for(board, &a.on(l), &b.on(l)))
            .max()
            .unwrap_or(0)
    }

    /// Copper-to-hole clearance for `hole` (owner of the hole) and `copper`.
    #[must_use]
    pub fn hole_clearance_for(
        &self,
        board: &Board,
        hole: &ItemCtx<'_>,
        copper: &ItemCtx<'_>,
    ) -> Coord {
        self.resolve(board, ConstraintKind::HoleClearance, hole, Some(copper), self.hole_clearance)
    }

    /// Copper-to-board-edge clearance of one item.
    #[must_use]
    pub fn edge_clearance_for(&self, board: &Board, a: &ItemCtx<'_>) -> Coord {
        self.resolve(board, ConstraintKind::EdgeClearance, a, None, self.edge_clearance)
    }

    /// Minimum track width of one track.
    #[must_use]
    pub fn min_track_width_for(&self, board: &Board, a: &ItemCtx<'_>) -> Coord {
        self.resolve(board, ConstraintKind::TrackWidth, a, None, self.min_track_width)
    }

    /// Minimum via (copper) diameter of one via.
    #[must_use]
    pub fn min_via_diameter_for(&self, board: &Board, a: &ItemCtx<'_>) -> Coord {
        self.resolve(board, ConstraintKind::ViaDiameter, a, None, self.min_via_diameter)
    }

    /// Minimum hole (drill) size of one via.
    #[must_use]
    pub fn min_hole_size_for(&self, board: &Board, a: &ItemCtx<'_>) -> Coord {
        self.resolve(board, ConstraintKind::HoleSize, a, None, self.min_via_drill)
    }

    /// Minimum annular ring width (0 = unchecked).
    #[must_use]
    pub fn min_annular_for(&self, board: &Board, a: &ItemCtx<'_>) -> Coord {
        self.resolve(board, ConstraintKind::AnnularWidth, a, None, self.min_annular)
    }

    /// Largest `min` of `kind` over every rule that may apply to an item of `net`
    /// (pair rules count when `net` can be either side). `None` when no rule may apply.
    fn bound_for_net(
        &self,
        board: &Board,
        kind: ConstraintKind,
        net: NetId,
        item: Option<ItemType>,
        pair: bool,
    ) -> Option<Coord> {
        let a = ItemCtx { net: Some(net), kind: item, ..ItemCtx::UNKNOWN };
        let other = pair.then_some(ItemCtx::UNKNOWN);
        self.custom
            .iter()
            .filter_map(|r| {
                let v = r.limits(kind)?.min?;
                (r.matches(board, &a, other.as_ref()) != Tri::False).then_some(v)
            })
            .max()
    }

    /// Conservative clearance for `net`: at least the class clearance and every custom
    /// clearance that may apply to any pair involving the net.
    #[must_use]
    pub fn max_clearance_for_net(&self, board: &Board, net: NetId) -> Coord {
        let class = self.class_of(board, net).clearance;
        self.bound_for_net(board, ConstraintKind::Clearance, net, None, true)
            .map_or(class, |v| v.max(class))
    }

    /// Every net with the one that stands for it in the condition of `rule`: the first of its
    /// class, or itself if the condition can tell nets of one class apart.
    fn representatives(&self, board: &Board, rule: &CustomRule) -> Vec<(NetId, NetId)> {
        let all = (0..board.nets.len()).map(|i| NetId(u32::try_from(i).unwrap_or(u32::MAX)));
        if rule.condition.names_a_net() {
            return all.map(|n| (n, n)).collect();
        }
        let mut first: Vec<(*const crate::NetClass, NetId)> = Vec::new();
        all.map(|n| {
            let class = std::ptr::from_ref(self.file_class_of(board, n));
            let known = first.iter().find(|(c, _)| *c == class).map(|(_, f)| *f);
            (
                n,
                known.unwrap_or_else(|| {
                    first.push((class, n));
                    n
                }),
            )
        })
        .collect()
    }

    /// The nets (sorted) that take the clearance `v` of `rule` while routing. The router keeps the
    /// larger of two nets' clearances, so of every two nets the rule may be about, one is
    /// enough: the side with fewer pads (0.3 mm between the high-voltage nets and all logic
    /// raises the high-voltage nets only).
    fn raised_by(&self, board: &Board, rule: &CustomRule, v: Coord) -> Vec<NetId> {
        let of = self.representatives(board, rule);
        let lacks = |n| self.file_class_of(board, n).clearance.max(self.min_clearance) < v;
        let sides: Vec<NetId> =
            of.iter().filter(|(n, f)| n == f && lacks(*n)).map(|(n, _)| *n).collect();
        let mut pads = vec![1_usize; board.nets.len()];
        for p in &board.pads {
            pads[p.net.idx()] += 1;
        }
        let group = |s: NetId| of.iter().filter(move |(_, f)| *f == s).map(|(n, _)| n.idx());
        let single: Vec<bool> = sides.iter().map(|&s| group(s).count() < 2).collect();
        let size: Vec<usize> = sides.iter().map(|&s| group(s).map(|n| pads[n]).sum()).collect();
        let ctx = |n| ItemCtx { net: Some(n), ..ItemCtx::UNKNOWN };
        let meets = |a: usize, b: usize| {
            rule.matches(board, &ctx(sides[a]), Some(&ctx(sides[b]))) != Tri::False
        };
        let all = 0..sides.len();
        let near: Vec<Vec<usize>> = all
            .clone()
            // A side of one net has no two that could meet.
            .map(|a| all.clone().filter(|&b| (a != b || !single[a]) && meets(a, b)).collect())
            .collect();
        // How many pads each side still has to keep away from.
        let mut left: Vec<usize> =
            near.iter().map(|v| v.iter().map(|&b| size[b]).sum::<usize>()).collect();
        let mut raised = vec![false; sides.len()];
        let mut raise = |k: usize, left: &mut Vec<usize>| {
            raised[k] = true;
            left[k] = 0;
            for &b in near[k].iter().filter(|&&b| b != k) {
                left[b] = left[b].saturating_sub(size[k]);
            }
        };
        // A rule about two nets of one side leaves no choice.
        for k in all.clone().filter(|&k| near[k].contains(&k)) {
            raise(k, &mut left);
        }
        while let Some(k) = all
            .clone()
            .filter(|&k| left[k] > 0)
            .max_by(|&a, &b| (left[a] * size[b]).cmp(&(left[b] * size[a])).then(b.cmp(&a)))
        {
            raise(k, &mut left);
        }
        of.iter()
            .filter(|(_, f)| sides.iter().zip(&raised).any(|(s, &r)| r && s == f))
            .map(|(n, _)| *n)
            .collect()
    }

    /// The nets that take the clearance of each custom rule while routing; those in `confined`
    /// (see `regions::confine_clearances`) are known.
    pub(crate) fn raised_clearances(
        &self,
        board: &Board,
        mut confined: BTreeMap<usize, Vec<NetId>>,
    ) -> BTreeMap<usize, Vec<NetId>> {
        for (i, r) in self.custom.iter().enumerate() {
            if let Some(v) = r.limits(ConstraintKind::Clearance).and_then(|l| l.min) {
                confined.entry(i).or_insert_with(|| self.raised_by(board, r, v));
            }
        }
        confined
    }

    /// [`Self::max_clearance_for_net`] while routing, with the nets each rule `raised`
    /// ([`Self::raised_clearances`]).
    pub(crate) fn routing_clearance_for_net(
        &self,
        board: &Board,
        net: NetId,
        raised: &BTreeMap<usize, Vec<NetId>>,
    ) -> Coord {
        let rules = raised.iter().filter(|(_, nets)| nets.binary_search(&net).is_ok());
        rules
            .filter_map(|(&i, _)| self.custom.get(i)?.limits(ConstraintKind::Clearance)?.min)
            .fold(self.class_of(board, net).clearance.max(self.min_clearance), Coord::max)
    }

    /// The pairs of classes that may come closer than the larger of their clearances
    /// ([`Self::closer`]): a clearance rule raised one of them, but none of the rules is about
    /// copper of these two. Asks for all nets where rules tell nets of one class apart.
    pub(crate) fn closer_classes(&self, board: &Board) -> BTreeMap<u16, BTreeMap<u16, Coord>> {
        let rules: Vec<(&CustomRule, Coord)> = self
            .custom
            .iter()
            .filter_map(|r| Some((r, r.limits(ConstraintKind::Clearance)?.min?)))
            .collect();
        let mut out: BTreeMap<u16, BTreeMap<u16, Coord>> = BTreeMap::new();
        if rules.is_empty() {
            return out;
        }
        let mut nets: BTreeMap<u16, Vec<NetId>> = BTreeMap::new();
        for (i, n) in board.nets.iter().enumerate().skip(1) {
            nets.entry(n.class).or_default().push(NetId(u32::try_from(i).unwrap_or(u32::MAX)));
        }
        let by_net = self.clearance_varies_by_net();
        // Two nets stand for a class whose nets the rules treat alike.
        let some = |c: &u16| -> &[NetId] {
            let all = &nets[c][..];
            if by_net { all } else { &all[..all.len().min(2)] }
        };
        let of = |c: u16| self.classes.get(usize::from(c)).unwrap_or(&self.classes[0]).clearance;
        let filed = |c: u16| self.file_class_of(board, nets[&c][0]).clearance;
        let ctx = |n| ItemCtx { net: Some(n), ..ItemCtx::UNKNOWN };
        for (&a, &b) in nets.keys().flat_map(|a| nets.range(a..).map(move |(b, _)| (a, b))) {
            let most = of(a).max(of(b));
            let mut need = self.min_clearance.max(filed(a)).max(filed(b));
            if need >= most {
                continue;
            }
            'nets: for &x in some(&a) {
                for &y in some(&b).iter().filter(|&&y| y != x) {
                    for &(r, v) in &rules {
                        if v > need && r.matches(board, &ctx(x), Some(&ctx(y))) != Tri::False {
                            need = v;
                        }
                    }
                    if need >= most {
                        break 'nets;
                    }
                }
            }
            if need < most {
                out.entry(a).or_default().insert(b, need);
            }
        }
        out
    }

    /// Conservative minimum track width of `net` imposed by custom rules (0 when none).
    #[must_use]
    pub fn min_width_for_net(&self, board: &Board, net: NetId) -> Coord {
        self.bound_for_net(board, ConstraintKind::TrackWidth, net, Some(ItemType::Track), false)
            .unwrap_or(0)
    }

    /// Conservative minimum via copper diameter of `net` (custom `via_diameter` and the
    /// ring needed by `annular_width` over `drill`).
    #[must_use]
    pub fn min_via_diameter_for_net(&self, board: &Board, net: NetId, drill: Coord) -> Coord {
        let via = Some(ItemType::Via);
        let d = self.bound_for_net(board, ConstraintKind::ViaDiameter, net, via, false);
        let ring = self.bound_for_net(board, ConstraintKind::AnnularWidth, net, via, false);
        let own =
            self.min_annular_for(board, &ItemCtx { net: Some(net), kind: via, ..ItemCtx::UNKNOWN });
        d.unwrap_or(0).max(drill + 2 * own.max(ring.unwrap_or(0)))
    }

    /// Conservative minimum drill of `net`'s vias.
    #[must_use]
    pub fn min_hole_for_net(&self, board: &Board, net: NetId) -> Coord {
        self.bound_for_net(board, ConstraintKind::HoleSize, net, Some(ItemType::Via), false)
            .unwrap_or(0)
    }

    /// Conservative `diff_pair_gap` minimum imposed by custom rules on pairs involving
    /// `net` (0 when none).
    #[must_use]
    pub fn diff_pair_gap_for_net(&self, board: &Board, net: NetId) -> Coord {
        self.bound_for_net(board, ConstraintKind::DiffPairGap, net, None, true).unwrap_or(0)
    }

    /// The `diff_pair_uncoupled` maximum of the pair `p`/`n`, with its severity: the last rule
    /// that surely applies, or a stricter one that may (say, on one layer only).
    #[must_use]
    pub fn uncoupled_limit(&self, board: &Board, p: NetId, n: NetId) -> Option<(Coord, Severity)> {
        let ctx = |net| ItemCtx::new(net, ItemType::Track);
        let mut cur: Option<(Coord, Severity)> = None;
        for r in &self.custom {
            let Some(max) = r.limits(ConstraintKind::DiffPairUncoupled).and_then(|l| l.max) else {
                continue;
            };
            let holds = r.matches(board, &ctx(p), Some(&ctx(n)));
            cur = match (holds, cur) {
                (Tri::False, _) => continue,
                (Tri::Maybe, Some((m, s))) => Some((m.min(max), s.stricter(r.severity))),
                _ => Some((max, r.severity)),
            };
        }
        cur.filter(|(_, s)| matches!(s, Severity::Error | Severity::Warning))
    }

    /// Tightest `.kicad_dru` `skew` maximum that may apply to a pair involving `net`.
    #[must_use]
    pub fn diff_pair_skew_for_net(&self, board: &Board, net: NetId) -> Option<Coord> {
        self.max_limit_for_net(board, ConstraintKind::Skew, net, None, true)
    }

    /// `(min, max)` routed-length limits that apply to `net` (definite matches only).
    #[must_use]
    pub fn length_limits_for_net(
        &self,
        board: &Board,
        net: NetId,
    ) -> (Option<Coord>, Option<Coord>) {
        let a = ItemCtx::new(net, ItemType::Track);
        let mut lim = (None::<Coord>, None::<Coord>);
        for r in &self.custom {
            let Some(l) = r.limits(ConstraintKind::Length) else { continue };
            if r.matches(board, &a, None) == Tri::True {
                lim.0 = l.min.map_or(lim.0, |m| Some(lim.0.map_or(m, |c| c.max(m))));
                lim.1 = l.max.map_or(lim.1, |m| Some(lim.1.map_or(m, |c| c.min(m))));
            }
        }
        lim
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NetClass;
    use crate::builder::{BoardBuilder, mm};

    #[test]
    fn member_of_footprint_semantics() {
        let m = Cond::member_of_footprint;
        let pad = Some(ItemType::Pad);
        assert_eq!(m("RJ*", pad, Some("RJ1")), Tri::True);
        assert_eq!(m("USB1", pad, Some("USB1")), Tri::True);
        assert_eq!(m("USB1", pad, Some("USB10")), Tri::False);
        assert_eq!(m("rj*", pad, Some("RJ1")), Tri::False, "case-sensitive like wxString::Matches");
        assert_eq!(m("R?1", pad, Some("RJ1")), Tri::True);
        // Items without a parent footprint never match.
        for k in [ItemType::Track, ItemType::Via, ItemType::Zone] {
            assert_eq!(m("RJ*", Some(k), None), Tri::False);
        }
        // Unknown owner of a pad / footprint item: maybe; empty pattern: false.
        assert_eq!(m("RJ*", pad, None), Tri::Maybe);
        assert_eq!(m("RJ*", None, None), Tri::Maybe);
        assert_eq!(m("${CLASS:foo}", pad, Some("RJ1")), Tri::Maybe);
        assert_eq!(m("", pad, Some("RJ1")), Tri::False);
    }

    #[test]
    fn member_of_footprint_condition_on_tracks_is_false() {
        let board = BoardBuilder::new(mm(10), mm(10), 2).build();
        let c = Cond::MemberOfFootprint { side: RuleSide::A, pattern: "RJ*".into() };
        let track = ItemCtx { kind: Some(ItemType::Track), ..ItemCtx::UNKNOWN };
        assert_eq!(c.eval(&board, &track, None), Tri::False);
        assert_eq!(c.eval(&board, &ItemCtx::UNKNOWN, None), Tri::Maybe);
    }

    #[test]
    fn in_diff_pair_matches_the_base_name_of_complete_pairs() {
        let mut b = BoardBuilder::new(mm(10), mm(10), 2);
        let names = ["ETH_UPLINK_RD+", "ETH_UPLINK_RD-", "ETH_UPLINK_TDP", "ETH_UPLINK_TDN"];
        let ids: Vec<NetId> = names.iter().map(|n| b.net(n)).collect();
        let lone = b.net("LONE+");
        let sig = b.net("SIG");
        let d2 = b.net("D+_2");
        let d2n = b.net("D-_2");
        let board = b.build();
        let c = |p: &str| Cond::InDiffPair { side: RuleSide::A, pattern: p.into() };
        let on = |n: NetId| ItemCtx { net: Some(n), ..ItemCtx::UNKNOWN };
        for &n in &ids {
            assert_eq!(c("ETH_UPLINK_?D").eval(&board, &on(n), None), Tri::True, "{n:?}");
        }
        assert_eq!(c("ETH_UPLINK_R*").eval(&board, &on(ids[2]), None), Tri::False);
        assert_eq!(c("*").eval(&board, &on(lone), None), Tri::False, "no complement");
        assert_eq!(c("*").eval(&board, &on(sig), None), Tri::False);
        assert_eq!(c("D").eval(&board, &on(d2), None), Tri::True);
        assert_eq!(c("D").eval(&board, &on(d2n), None), Tri::True);
        assert_eq!(c("*").eval(&board, &ItemCtx::UNKNOWN, None), Tri::Maybe);
        assert_eq!(c("*").eval(&board, &on(sig), None).not(), Tri::True);
        // The separator stays in the base name, as in KiCad.
        assert_eq!(dp_base_name("X_DP"), Some(("X_D".into(), "X_DN".into())));
        assert_eq!(dp_base_name("CLK"), None);
    }

    fn eq(side: RuleSide, field: Field, v: &str) -> Cond {
        Cond::Cmp { side, field, op: CmpOp::Eq, value: v.into() }
    }

    fn rule(name: &str, c: Cond, kind: ConstraintKind, min: Coord) -> CustomRule {
        CustomRule {
            name: name.into(),
            condition: c,
            layer: None,
            constraints: vec![(kind, Limits { min: Some(min), ..Limits::default() })],
            severity: Severity::Error,
        }
    }

    fn board() -> (Board, NetId, NetId, NetId) {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let hv = b.net("/HV1");
        let lv = b.net("SIG");
        let gnd = b.net("GND");
        (b.build(), hv, lv, gnd)
    }

    #[test]
    fn netname_wildcard_pair_rule_is_commutative() {
        let (mut b, hv, lv, _) = board();
        b.rules.custom.push(rule(
            "hv",
            Cond::And(vec![
                eq(RuleSide::A, Field::NetName, "/HV*"),
                eq(RuleSide::B, Field::NetName, "SIG"),
            ]),
            ConstraintKind::Clearance,
            mm(1),
        ));
        let (a, c) = (ItemCtx::new(hv, ItemType::Track), ItemCtx::new(lv, ItemType::Pad));
        assert_eq!(b.rules.clearance_for(&b, &a, &c), mm(1));
        assert_eq!(b.rules.clearance_for(&b, &c, &a), mm(1));
        assert_eq!(b.rules.clearance_for(&b, &a, &a), 200_000, "same pair of HV nets untouched");
    }

    #[test]
    fn last_matching_rule_wins_even_when_lower() {
        let (mut b, hv, lv, _) = board();
        let any = |v| rule("r", Cond::True, ConstraintKind::Clearance, v);
        b.rules.custom = vec![any(mm(1)), any(100_000)];
        let (a, c) = (ItemCtx::new(hv, ItemType::Track), ItemCtx::new(lv, ItemType::Track));
        assert_eq!(b.rules.clearance_for(&b, &a, &c), 100_000);
    }

    #[test]
    fn netclass_and_layer_outer() {
        let (mut b, hv, lv, _) = board();
        b.rules.classes.push(NetClass {
            name: "HV".into(),
            clearance: 300_000,
            ..NetClass::default()
        });
        b.nets[hv.idx()].class = 1;
        let mut r = rule(
            "r",
            Cond::And(vec![
                eq(RuleSide::A, Field::NetClass, "HV"),
                eq(RuleSide::B, Field::NetClass, "Default"),
            ]),
            ConstraintKind::Clearance,
            mm(2),
        );
        r.layer = Some(LayerFilter::Outer);
        b.rules.custom.push(r);
        let (a, c) = (ItemCtx::new(hv, ItemType::Track), ItemCtx::new(lv, ItemType::Track));
        assert_eq!(b.rules.clearance_for(&b, &a.on(LayerId(0)), &c.on(LayerId(0))), mm(2));
        assert_eq!(b.rules.clearance_for_layers(&b, &a, &c, LayerSet(0b11)), mm(2));
        // Two-layer board: layer 1 is the bottom copper layer, also outer.
        assert_eq!(b.rules.clearance_for(&b, &a.on(LayerId(1)), &c.on(LayerId(1))), mm(2));
    }

    #[test]
    fn a_via_shares_no_layer_with_anything() {
        let b = crate::builder::BoardBuilder::new(mm(10), mm(10), 2).build();
        let on = |kind, l| ItemCtx::new(NetId(1), kind).on(LayerId(l));
        let eval = |a, o| Cond::SameLayer.eval_commutative(&b, &a, Some(&o));
        assert_eq!(eval(on(ItemType::Track, 0), on(ItemType::Zone, 0)), Tri::True);
        assert_eq!(eval(on(ItemType::Track, 0), on(ItemType::Zone, 1)), Tri::False);
        assert_eq!(eval(on(ItemType::Via, 0), on(ItemType::Zone, 0)), Tri::False);
        let unknown = ItemCtx::new(NetId(1), ItemType::Zone);
        assert_eq!(eval(on(ItemType::Track, 0), unknown), Tri::Maybe);
    }

    #[test]
    fn unsupported_condition_only_raises() {
        let (mut b, hv, lv, _) = board();
        let u = |v| {
            rule("u", Cond::Unsupported("A.insideArea('X')".into()), ConstraintKind::Clearance, v)
        };
        let (a, c) = (ItemCtx::new(hv, ItemType::Track), ItemCtx::new(lv, ItemType::Track));
        b.rules.custom = vec![u(mm(1))];
        assert_eq!(b.rules.clearance_for(&b, &a, &c), mm(1), "raises");
        b.rules.custom = vec![u(50_000)];
        assert_eq!(b.rules.clearance_for(&b, &a, &c), 200_000, "never lowers");
    }

    #[test]
    fn per_net_bound_covers_every_pair() {
        let (mut b, hv, lv, gnd) = board();
        b.rules.custom.push(rule(
            "p",
            Cond::And(vec![
                eq(RuleSide::A, Field::NetName, "GND"),
                eq(RuleSide::B, Field::NetName, "SIG"),
            ]),
            ConstraintKind::Clearance,
            mm(1),
        ));
        assert_eq!(b.rules.max_clearance_for_net(&b, gnd), mm(1));
        assert_eq!(b.rules.max_clearance_for_net(&b, lv), mm(1));
        assert_eq!(b.rules.max_clearance_for_net(&b, hv), 200_000, "unrelated net untouched");
    }

    #[test]
    fn a_rule_about_a_net_with_more_clearance_raises_no_other_net() {
        let (mut b, hv, lv, _) = board();
        let mut wide = b.rules.classes[0].clone();
        (wide.name, wide.clearance) = ("HV".into(), 300_000);
        b.rules.classes.push(wide);
        b.nets[hv.idx()].class = u16::try_from(b.rules.classes.len() - 1).unwrap();
        let near_ic = |v| {
            let part = Cond::MemberOfFootprint { side: RuleSide::B, pattern: "U*".into() };
            let c = Cond::And(vec![eq(RuleSide::A, Field::NetClass, "HV"), part]);
            vec![rule("ic", c, ConstraintKind::Clearance, v)]
        };
        let need = |b: &Board, n| {
            let raised = b.rules.raised_clearances(b, BTreeMap::new());
            b.rules.routing_clearance_for_net(b, n, &raised)
        };
        b.rules.custom = near_ic(250_000);
        assert_eq!(need(&b, lv), 200_000, "HV keeps 0.3 mm to it as it is");
        b.rules.custom = near_ic(400_000);
        assert_eq!((need(&b, lv), need(&b, hv)), (200_000, 400_000), "one side is enough");
        let all = Cond::MemberOfFootprint { side: RuleSide::B, pattern: "U*".into() };
        b.rules.custom = vec![rule("all", all, ConstraintKind::Clearance, 400_000)];
        // Of any two nets one is raised: all of the larger class, and HV's only net need not be.
        assert_eq!((need(&b, lv), need(&b, hv)), (400_000, 300_000));
    }

    #[test]
    fn width_and_length_rules() {
        let (mut b, hv, lv, _) = board();
        b.rules.custom = vec![
            rule("w", eq(RuleSide::A, Field::NetName, "SIG"), ConstraintKind::TrackWidth, 300_000),
            CustomRule {
                name: "len".into(),
                condition: eq(RuleSide::A, Field::NetName, "SIG"),
                layer: None,
                constraints: vec![(
                    ConstraintKind::Length,
                    Limits { min: Some(mm(5)), max: Some(mm(40)), opt: None },
                )],
                severity: Severity::Error,
            },
        ];
        assert_eq!(b.rules.min_width_for_net(&b, lv), 300_000);
        assert_eq!(b.rules.min_width_for_net(&b, hv), 0);
        assert_eq!(b.rules.length_limits_for_net(&b, lv), (Some(mm(5)), Some(mm(40))));
        assert_eq!(b.rules.min_track_width_for(&b, &ItemCtx::new(lv, ItemType::Track)), 300_000);
        assert_eq!(b.rules.min_track_width_for(&b, &ItemCtx::new(hv, ItemType::Track)), 0);
    }

    fn limits_rule(c: Cond, kind: ConstraintKind, l: Limits, sev: Severity) -> CustomRule {
        CustomRule {
            name: "l".into(),
            condition: c,
            layer: None,
            constraints: vec![(kind, l)],
            severity: sev,
        }
    }

    #[test]
    fn max_limit_last_definite_wins_maybe_only_lowers() {
        let (mut b, _, lv, _) = board();
        let mx = |v| Limits { max: Some(v), ..Limits::default() };
        let a = ItemCtx::new(lv, ItemType::Track);
        let k = ConstraintKind::TrackWidth;
        assert_eq!(b.rules.max_limit_for(&b, k, &a, None), None);
        b.rules.custom = vec![
            limits_rule(Cond::True, k, mx(mm(1)), Severity::Error),
            limits_rule(Cond::True, k, mx(mm(2)), Severity::Error),
        ];
        assert_eq!(b.rules.max_limit_for(&b, k, &a, None), Some(mm(2)));
        let maybe = |v| limits_rule(Cond::Unsupported("u".into()), k, mx(v), Severity::Error);
        b.rules.custom.push(maybe(mm(1)));
        assert_eq!(b.rules.max_limit_for(&b, k, &a, None), Some(mm(1)), "maybe lowers");
        b.rules.custom[2] = maybe(mm(3));
        assert_eq!(b.rules.max_limit_for(&b, k, &a, None), Some(mm(2)), "maybe never raises");
        let net = b.rules.max_limit_for_net(&b, k, lv, Some(ItemType::Track), false);
        assert_eq!(net, Some(mm(1)), "per-net bound is the smallest of all candidate rules");
    }

    #[test]
    fn severity_last_definite_wins_maybe_is_stricter() {
        let (mut b, hv, lv, _) = board();
        let k = ConstraintKind::Clearance;
        let mn = Limits { min: Some(mm(1)), ..Limits::default() };
        let (a, c) = (ItemCtx::new(hv, ItemType::Track), ItemCtx::new(lv, ItemType::Track));
        assert_eq!(b.rules.severity_for(&b, k, &a, Some(&c)), Severity::Error);
        b.rules.custom = vec![limits_rule(Cond::True, k, mn, Severity::Warning)];
        assert_eq!(b.rules.severity_for(&b, k, &a, Some(&c)), Severity::Warning);
        b.rules.custom.push(limits_rule(Cond::Unsupported("u".into()), k, mn, Severity::Error));
        assert_eq!(b.rules.severity_for(&b, k, &a, Some(&c)), Severity::Error);
        b.rules.custom[1].severity = Severity::Ignore;
        assert_eq!(b.rules.severity_for(&b, k, &a, Some(&c)), Severity::Warning);
        b.rules.custom[1] = limits_rule(Cond::True, k, mn, Severity::Exclusion);
        assert!(b.rules.severity_for(&b, k, &a, Some(&c)).is_suppressed());
        // A rule of another constraint kind does not influence it.
        let w = ConstraintKind::TrackWidth;
        b.rules.custom = vec![limits_rule(Cond::True, w, mn, Severity::Ignore)];
        assert_eq!(b.rules.severity_for(&b, k, &a, Some(&c)), Severity::Error);
    }

    #[test]
    fn hole_to_hole_rule_resolves_and_widens_reach() {
        let (mut b, hv, lv, _) = board();
        let a = ItemCtx::new(hv, ItemType::Via);
        let c = ItemCtx::new(lv, ItemType::Pad);
        assert_eq!(b.rules.hole_to_hole_for(&b, &a, &c), b.rules.hole_to_hole);
        b.rules.custom.push(rule(
            "h",
            eq(RuleSide::A, Field::Type, "via"),
            ConstraintKind::HoleToHole,
            mm(1),
        ));
        assert_eq!(b.rules.hole_to_hole_for(&b, &a, &c), mm(1));
        assert_eq!(b.rules.hole_to_hole_for(&b, &c, &a), mm(1), "commutative");
        assert_eq!(b.rules.effective_hole_to_hole(), mm(1));
        assert_eq!(ConstraintKind::from_keyword("hole_to_hole"), Some(ConstraintKind::HoleToHole));
    }
}
