// SPDX-License-Identifier: AGPL-3.0-only
//! User-facing per-net electrical rules (`--rules FILE`), in engineering units.
//!
//! A [`RuleSet`] is a list of [`NetRule`]s, each selecting nets by name and/or net-class
//! glob. Rules apply in order; a later rule overrides only the fields it sets. Values are
//! converted once, at this edge, into the exact integer units of
//! [`NetConstraints`](crate::constraints::NetConstraints).

use crate::constraints::{MatchBy, MatchGroup, NetConstraints};
use crate::policy::LoopRule;
use crate::text::{PatternError, PatternSet, glob};
use crate::{Board, NetId};
use ferroute_geom::Coord;
use ferroute_geom::units::mm_to_nm;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Stack-up overrides (all optional).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StackupSpec {
    /// Copper thickness of every copper layer (µm).
    pub copper_um: Option<f64>,
    /// Outer-layer dielectric height to the nearest reference plane (mm).
    pub outer_dielectric_mm: Option<f64>,
    /// Relative permittivity.
    pub epsilon_r: Option<f64>,
    /// Plane-to-plane spacing of inner (stripline) layers (mm).
    pub inner_dielectric_mm: Option<f64>,
    /// Overall board thickness (mm); sets via barrel delay.
    pub board_thickness_mm: Option<f64>,
}

/// Router switches from the rules file (`[routing]`; all optional).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoutingSpec {
    /// Allow vias inside SMD pads (needs filled and capped vias: extra fabrication cost).
    pub via_in_pad: Option<bool>,
    /// With `via_in_pad`: most vias inside pads (default unlimited). Via-in-pad is a last
    /// resort used only by nets that fail without it.
    pub via_in_pad_budget: Option<u32>,
    /// With `via_in_pad`: price of a via inside a pad, in ordinary vias (default 3).
    pub via_in_pad_cost: Option<f64>,
    /// Allow a via inside an exposed pad (a QFN's centre pad, see
    /// [`crate::Board::is_exposed_pad`]): its only break-out. Default `true`.
    pub via_in_exposed_pads: Option<bool>,
    /// Allow a via inside a test pad ([`crate::Board::is_test_pad`]): probed or
    /// hand-soldered only, so the via stays unfilled. Default `true`.
    pub via_in_test_pads: Option<bool>,
    /// `false`: traces keep their width up to the pad even where it leaves no room there.
    #[serde(default)]
    pub neck_down: Option<bool>,
    /// Where nets stay open at the sizes of their classes, let them go down to the least the
    /// board allows (default `false`).
    pub board_minimums: Option<bool>,
    /// Curves in place of 45° bends, with radii up to this (mm).
    pub curves_mm: Option<f64>,
    /// Via kinds the router may create: any of `"through"`, `"blind"`, `"buried"`,
    /// `"micro"` (default: `["through"]`). The non-through kinds need HDI fabrication.
    pub via_types: Option<Vec<String>>,
    /// Routing core: `"topo"` (the CLI default) or `"lattice"`.
    pub core: Option<String>,
    /// Allow micro vias inside same-net SMD pads (filled and capped; extra cost).
    pub micro_in_pad: Option<bool>,
    /// Switch on KiCad's native teardrops for every pad and via that gets new copper
    /// (KiCad generates the teardrop copper itself on refill).
    pub teardrops: Option<bool>,
    /// Rip up existing copper before routing: `"all"`, or a list of net globs
    /// (`["USB_*", "GND"]`). The `--ripup-all` / `--ripup-nets` flags override it.
    pub ripup: Option<RipupSpec>,
    /// Rip up copper (traces and vias) of nets that own a copper pour too (default `true`;
    /// the pours themselves always stay). `false` keeps it, as `--keep-pour-net-copper`.
    pub ripup_pour_nets: Option<bool>,
    /// Discover differential pairs by net name (`X+/X-`, `X_P/X_N`, `X_DP/X_DN`, `XP/XN`)
    /// where no `[[pair]]` covers them (default `true`; see [`crate::autopair`]).
    pub auto_pairs: Option<bool>,
    /// Signals on another net's ground plane: `"forbid"` (default), `"cost"` or `"allow"`
    /// (see [`crate::policy`]).
    pub signals_on_gnd_plane: Option<crate::policy::PlanePolicy>,
    /// Signals on another net's power plane: `"forbid"`, `"cost"` (default) or `"allow"`.
    pub signals_on_power_plane: Option<crate::policy::PlanePolicy>,
    /// Treat nets named `*CLK*`, `*MHz*`, `RMII_*`, `ETH_*` or USB `D±` as high-speed
    /// (criticality tier 1; default `false`).
    pub name_hints: Option<bool>,
}

/// `[routing] ripup`: the keyword `"all"` (or `"none"`) or a list of net globs.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum RipupSpec {
    Keyword(String),
    Nets(Vec<String>),
}

/// One rule: selector globs plus the constraints it sets.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NetRule {
    /// Net-name globs (`*`, `?`). Empty with empty `classes` = matches nothing.
    #[serde(default)]
    pub nets: Vec<String>,
    /// Net-class-name globs.
    #[serde(default)]
    pub classes: Vec<String>,
    pub max_current_a: Option<f64>,
    /// Current model for `max_current_a`: `"ipc2221"` (default), `"ipc2152"` or `"max"`.
    pub current_model: Option<crate::electrical::CurrentModel>,
    pub frequency_mhz: Option<f64>,
    pub impedance_ohm: Option<f64>,
    pub length_min_mm: Option<f64>,
    pub length_max_mm: Option<f64>,
    pub match_group: Option<String>,
    pub skew_max_mm: Option<f64>,
    pub max_vias: Option<u32>,
    /// Copper layers the net's tracks may use: globs over layer names
    /// (`["F.Cu", "B.Cu"]`, `["In*.Cu"]`). Authoritative over the plane policy.
    pub layers: Option<Vec<String>>,
    /// Routing priority override, lower routes first (see [`crate::policy::criticality`]).
    pub priority: Option<u8>,
}

/// A length-matching group. Members are the nets/classes it selects plus every member of
/// the groups it references (`groups`: globs over other match names), so groups nest.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MatchRule {
    pub name: String,
    /// Net-name globs.
    #[serde(default)]
    pub nets: Vec<String>,
    /// Net-class-name globs.
    #[serde(default)]
    pub classes: Vec<String>,
    /// Globs over the names of other match rules.
    #[serde(default)]
    pub groups: Vec<String>,
    /// What to equalise: `"length"` (default) or `"delay"` (layer- and via-aware).
    #[serde(default)]
    pub by: MatchBy,
    /// Allowed length spread within a `by = "length"` group (mm).
    #[serde(default)]
    pub skew_mm: Option<f64>,
    /// Allowed propagation-delay spread within a `by = "delay"` group (ps; stored as fs).
    #[serde(default)]
    pub skew_ps: Option<f64>,
}

impl MatchRule {
    /// The allowed spread in the group's unit (nm or fs), or the error for a missing,
    /// non-positive or wrong-unit skew key.
    fn skew(&self, index: usize) -> Result<Coord, RuleError> {
        let ok = |v: f64| v.is_finite() && v > 0.0;
        match (self.by, self.skew_mm, self.skew_ps) {
            (_, Some(_), Some(_)) => Err(RuleError::MatchSkewBoth { index }),
            (MatchBy::Length, Some(mm), None) if ok(mm) => Ok(mm_to_nm(mm)),
            (MatchBy::Delay, None, Some(ps)) if ok(ps) =>
            {
                #[allow(clippy::cast_possible_truncation)]
                Ok((ps * 1000.0).round() as Coord)
            }
            (_, None, None)
            | (MatchBy::Length, Some(_), None)
            | (MatchBy::Delay, None, Some(_)) => Err(RuleError::MatchSkew { index }),
            _ => Err(RuleError::MatchSkewUnit { index }),
        }
    }
}

/// A signal and its return trace (`[[loop]]`), which should enclose little area: an analog
/// input and its ground sense, the two lines of a current shunt.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoopSpec {
    /// The two nets.
    pub nets: [String; 2],
    /// What the second trace pays for running apart from the first: this many times its own
    /// length per mm of distance (default 0.5).
    pub weight: Option<f64>,
    /// `ferroute check` warns about a larger area (mm²).
    pub max_area_mm2: Option<f64>,
}

/// A differential pair (`[[pair]]`): two named nets, or `auto = true` to pair every net
/// ending in `_P`/`_N`, `+`/`-` or `P`/`N` with its same-stem partner (optionally limited
/// to `nets` globs on the positive net).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PairRule {
    /// Exactly two net names/globs (positive, negative) — or, with `auto`, a filter on
    /// the positive net.
    #[serde(default)]
    pub nets: Vec<String>,
    /// Alternative to `nets`: the positive net.
    pub p: Option<String>,
    /// Alternative to `nets`: the negative net.
    pub n: Option<String>,
    #[serde(default)]
    pub auto: bool,
    /// `"differential"` (default) or `"kelvin"`: the sense lines of a shunt or sensor, routed
    /// close to each other and judged by the area between them; only `max_loop_mm2` applies.
    pub kind: Option<PairKind>,
    /// With `kind = "kelvin"`: `ferroute check` warns about a larger area (mm²).
    pub max_loop_mm2: Option<f64>,
    /// Edge-to-edge gap of the coupled sections (mm).
    pub gap_mm: Option<f64>,
    /// Trace width (mm); never below the nets' own rule widths.
    pub width_mm: Option<f64>,
    /// Differential impedance (Ω): solves the width (for a given gap) or the gap (for a
    /// given width) from the stack-up.
    pub zdiff_ohm: Option<f64>,
    /// Model for `zdiff_ohm`: `"field"` (default, 2-D field solver), or the closed formulas
    /// `"kj"` (Kirschning–Jansen) and `"ipc2141a"`.
    pub coupled_model: Option<crate::electrical::CoupledModel>,
    /// Longest uncoupled copper per trace (mm).
    pub max_uncoupled_mm: Option<f64>,
    /// Allowed intra-pair length skew (mm; default 0.1).
    pub skew_mm: Option<f64>,
    /// What to do when the pair cannot meet `max_uncoupled_mm`: `"fail"` (default) leaves
    /// it unrouted and reports it; `"route"` keeps the uncoupled routing and reports it.
    pub uncoupled: Option<UncoupledPolicy>,
}

/// `[[pair]] kind`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PairKind {
    #[default]
    Differential,
    /// Two sense lines ([`LoopRule`]).
    Kelvin,
}

/// `[[pair]] uncoupled`: the fate of a pair over its uncoupled-length limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum UncoupledPolicy {
    /// Leave the pair unrouted (reported failed).
    Fail,
    /// Keep it routed (reported as a rule issue).
    Route,
}

impl PairRule {
    fn validate(&self, index: usize) -> Result<(), RuleError> {
        for (v, field) in [
            (self.gap_mm, "gap_mm"),
            (self.width_mm, "width_mm"),
            (self.zdiff_ohm, "zdiff_ohm"),
            (self.max_uncoupled_mm, "max_uncoupled_mm"),
            (self.skew_mm, "skew_mm"),
            (self.max_loop_mm2, "max_loop_mm2"),
        ] {
            if v.is_some_and(|x| !(x.is_finite() && x > 0.0)) {
                return Err(RuleError::PairValue { index, field });
            }
        }
        let named = match (&self.p, &self.n) {
            (Some(_), Some(_)) => self.nets.is_empty(),
            (None, None) => self.nets.len() == 2,
            _ => false,
        };
        if named || self.auto { Ok(()) } else { Err(RuleError::PairNets { index }) }
    }

    /// The `(positive, negative)` net name patterns of an explicit pair.
    fn names(&self) -> Option<(&str, &str)> {
        match (&self.p, &self.n) {
            (Some(p), Some(n)) => Some((p, n)),
            _ if self.nets.len() == 2 => Some((&self.nets[0], &self.nets[1])),
            _ => None,
        }
    }
}

/// Suffix conventions of positive/negative nets, tried in order.
const PAIR_SUFFIXES: [(&str, &str); 3] = [("_P", "_N"), ("+", "-"), ("P", "N")];

/// Same-stem `(positive, negative)` net pairs of `board`, in net order; `filter` (globs
/// over the positive net's name) limits them when non-empty.
fn auto_pairs(board: &Board, filter: &PatternSet) -> Vec<(NetId, NetId)> {
    let mut out = Vec::new();
    for (i, net) in board.nets.iter().enumerate().skip(1) {
        if !filter.is_empty() && !filter.matches(&net.name) {
            continue;
        }
        for (sp, sn) in PAIR_SUFFIXES {
            let Some(stem) = net.name.strip_suffix(sp).filter(|s| !s.is_empty()) else { continue };
            if let Some(j) = board.net_by_name(&format!("{stem}{sn}")) {
                out.push((NetId(u32::try_from(i).unwrap_or(u32::MAX)), j));
                break;
            }
        }
    }
    out
}

/// A complete rules file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RuleSet {
    #[serde(default)]
    pub stackup: Option<StackupSpec>,
    #[serde(default)]
    pub routing: Option<RoutingSpec>,
    #[serde(default, rename = "net")]
    pub rules: Vec<NetRule>,
    #[serde(default, rename = "match")]
    pub matches: Vec<MatchRule>,
    #[serde(default, rename = "pair")]
    pub pairs: Vec<PairRule>,
    #[serde(default, rename = "loop")]
    pub loops: Vec<LoopSpec>,
}

/// Rejected rule value.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum RuleError {
    #[error("{what}: {source}")]
    Pattern { what: String, source: PatternError },
    #[error("rule {index}: {field} must be a finite positive number")]
    NotPositive { index: usize, field: &'static str },
    #[error("rule {index}: length_min_mm exceeds length_max_mm")]
    LengthRange { index: usize },
    #[error(
        "match rule {index}: skew_mm (by = \"length\") or skew_ps (by = \"delay\") must be a finite positive number"
    )]
    MatchSkew { index: usize },
    #[error("match rule {index}: skew_mm and skew_ps are mutually exclusive")]
    MatchSkewBoth { index: usize },
    #[error("match rule {index}: by = \"length\" takes skew_mm, by = \"delay\" takes skew_ps")]
    MatchSkewUnit { index: usize },
    #[error("[routing] via_in_pad_cost must be a finite positive number")]
    ViaInPadCost,
    #[error("[routing] curves_mm must be greater than 0")]
    Curves,
    #[error("loop rule {index}: {field} must be a finite positive number")]
    LoopValue { index: usize, field: &'static str },
    #[error("pair rule {index}: {field} must be a finite positive number")]
    PairValue { index: usize, field: &'static str },
    #[error(
        "pair rule {index}: name exactly two nets (`nets = [p, n]` or `p`/`n`) or set auto = true"
    )]
    PairNets { index: usize },
    #[error("rule {index}: layers must list at least one layer")]
    LayersEmpty { index: usize },
    #[error("stackup: {field} must be a finite positive number")]
    Stackup { field: &'static str },
    #[error("[routing] via_types: unknown via kind {0:?} (through, blind, buried, micro)")]
    ViaType(String),
    #[error("[routing] via_types must list at least one kind")]
    ViaTypesEmpty,
    #[error("[routing] core: expected \"lattice\" or \"topo\", got {0:?}")]
    Core(String),
    #[error("[routing] ripup: expected \"all\", \"none\" or a list of net globs, got {0:?}")]
    RipupKeyword(String),
}

/// Parses a pattern list of rule `what`, naming the rule in the error.
fn patterns(list: &[String], what: impl FnOnce() -> String) -> Result<PatternSet, RuleError> {
    PatternSet::parse(list).map_err(|source| RuleError::Pattern { what: what(), source })
}

fn positive(v: Option<f64>, index: usize, field: &'static str) -> Result<(), RuleError> {
    match v {
        Some(x) if !(x.is_finite() && x > 0.0) => Err(RuleError::NotPositive { index, field }),
        _ => Ok(()),
    }
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn scaled<T: TryFrom<u64>>(v: f64, scale: f64) -> Option<T> {
    T::try_from((v * scale).round() as u64).ok()
}

impl NetRule {
    fn validate(&self, index: usize) -> Result<(), RuleError> {
        positive(self.max_current_a, index, "max_current_a")?;
        positive(self.frequency_mhz, index, "frequency_mhz")?;
        positive(self.impedance_ohm, index, "impedance_ohm")?;
        positive(self.length_min_mm, index, "length_min_mm")?;
        positive(self.length_max_mm, index, "length_max_mm")?;
        positive(self.skew_max_mm, index, "skew_max_mm")?;
        if self.layers.as_ref().is_some_and(Vec::is_empty) {
            return Err(RuleError::LayersEmpty { index });
        }
        if let (Some(lo), Some(hi)) = (self.length_min_mm, self.length_max_mm)
            && lo > hi
        {
            return Err(RuleError::LengthRange { index });
        }
        Ok(())
    }

    fn matches(&self, net: &str, class: &str) -> bool {
        // Entries were checked by `validate`; an invalid list selects nothing.
        PatternSet::parse(&self.nets).is_ok_and(|s| s.matches(net))
            || PatternSet::parse(&self.classes).is_ok_and(|s| s.matches(class))
    }

    /// Overlays the fields this rule sets onto `c`.
    fn overlay(&self, c: &mut NetConstraints) {
        if let Some(a) = self.max_current_a {
            c.max_current_ma = scaled(a, 1000.0);
        }
        if let Some(m) = self.current_model {
            c.current_model = m;
        }
        if let Some(f) = self.frequency_mhz {
            c.frequency_hz = scaled(f, 1e6);
        }
        if let Some(z) = self.impedance_ohm {
            c.impedance_mohm = scaled(z, 1000.0);
        }
        if let Some(l) = self.length_min_mm {
            c.length_min = Some(mm_to_nm(l));
        }
        if let Some(l) = self.length_max_mm {
            c.length_max = Some(mm_to_nm(l));
        }
        if let Some(g) = &self.match_group {
            c.match_group = Some(g.clone());
        }
        if let Some(s) = self.skew_max_mm {
            c.skew_max = Some(mm_to_nm(s));
        }
        if let Some(v) = self.max_vias {
            c.max_vias = Some(v);
        }
        if let Some(p) = self.priority {
            c.priority = Some(p);
        }
    }
}

impl RuleSet {
    /// `[routing] via_in_pad` (`false` when absent).
    #[must_use]
    pub fn via_in_pad(&self) -> bool {
        self.routing.as_ref().and_then(|r| r.via_in_pad).unwrap_or(false)
    }

    /// `[routing] curves_mm`, if any.
    #[must_use]
    pub fn curves_mm(&self) -> Option<f64> {
        self.routing.as_ref().and_then(|r| r.curves_mm)
    }

    /// `[routing] board_minimums` (`false` when absent).
    #[must_use]
    pub fn board_minimums(&self) -> bool {
        self.routing.as_ref().and_then(|r| r.board_minimums).unwrap_or(false)
    }

    /// `[routing] neck_down` (`true` when absent).
    #[must_use]
    pub fn neck_down(&self) -> bool {
        self.routing.as_ref().and_then(|r| r.neck_down).unwrap_or(true)
    }

    /// `[routing] via_in_test_pads` (`true` when absent).
    #[must_use]
    pub fn via_in_test_pads(&self) -> bool {
        self.routing.as_ref().and_then(|r| r.via_in_test_pads).unwrap_or(true)
    }

    /// `[routing] via_in_exposed_pads` (`true` when absent).
    #[must_use]
    pub fn via_in_exposed_pads(&self) -> bool {
        self.routing.as_ref().and_then(|r| r.via_in_exposed_pads).unwrap_or(true)
    }

    /// `[routing] via_in_pad_cost` (`None` = the router's default).
    #[must_use]
    pub fn via_in_pad_cost(&self) -> Option<f64> {
        self.routing.as_ref().and_then(|r| r.via_in_pad_cost)
    }

    /// `[routing] via_in_pad_budget` (`None` = unlimited).
    #[must_use]
    pub fn via_in_pad_budget(&self) -> Option<u32> {
        self.routing.as_ref().and_then(|r| r.via_in_pad_budget)
    }

    /// `[routing] core` (`"lattice"` or `"topo"`, lowercase); `None` when unset.
    #[must_use]
    pub fn core(&self) -> Option<&str> {
        self.routing.as_ref().and_then(|r| r.core.as_deref()).map(|c| match c {
            c if c.eq_ignore_ascii_case("topo") => "topo",
            _ => "lattice",
        })
    }

    /// `[routing] via_types` / `micro_in_pad` as a [`crate::ViaPolicy`]; `None` when neither
    /// is set (the caller's default applies).
    #[must_use]
    pub fn via_policy(&self) -> Option<crate::ViaPolicy> {
        let r = self.routing.as_ref()?;
        if r.via_types.is_none() && r.micro_in_pad.is_none() {
            return None;
        }
        let mut p = r.via_types.as_ref().map_or_else(crate::ViaPolicy::default, |t| {
            crate::ViaPolicy::from_names(t.iter().map(String::as_str)).unwrap_or_default()
        });
        p.micro_in_pad = r.micro_in_pad.unwrap_or(false);
        Some(p)
    }

    /// `[routing] ripup` as a scope ([`crate::RipupScope::None`] when absent).
    #[must_use]
    pub fn ripup_scope(&self) -> crate::RipupScope {
        match self.routing.as_ref().and_then(|r| r.ripup.as_ref()) {
            Some(RipupSpec::Keyword(k)) if k == "all" => crate::RipupScope::All,
            Some(RipupSpec::Nets(p)) => {
                crate::RipupScope::from_patterns(false, p).unwrap_or_default()
            }
            _ => crate::RipupScope::None,
        }
    }

    /// `[routing] ripup_pour_nets` (`None` when absent: pour-net copper is ripped).
    #[must_use]
    pub fn ripup_pour_nets(&self) -> Option<bool> {
        self.routing.as_ref().and_then(|r| r.ripup_pour_nets)
    }

    /// `[routing] teardrops` (`false` when absent).
    #[must_use]
    pub fn teardrops(&self) -> bool {
        self.routing.as_ref().and_then(|r| r.teardrops).unwrap_or(false)
    }

    /// Checks every value; nothing is applied if any is invalid.
    ///
    /// # Errors
    /// The first invalid value.
    pub fn validate(&self) -> Result<(), RuleError> {
        if let Some(s) = &self.stackup {
            for (v, field) in [
                (s.copper_um, "copper_um"),
                (s.outer_dielectric_mm, "outer_dielectric_mm"),
                (s.epsilon_r, "epsilon_r"),
                (s.inner_dielectric_mm, "inner_dielectric_mm"),
                (s.board_thickness_mm, "board_thickness_mm"),
            ] {
                if v.is_some_and(|x| !(x.is_finite() && x > 0.0)) {
                    return Err(RuleError::Stackup { field });
                }
            }
        }
        if let Some(RipupSpec::Keyword(k)) = self.routing.as_ref().and_then(|r| r.ripup.as_ref())
            && k != "all"
            && k != "none"
        {
            return Err(RuleError::RipupKeyword(k.clone()));
        }
        if let Some(types) = self.routing.as_ref().and_then(|r| r.via_types.as_ref()) {
            if types.is_empty() {
                return Err(RuleError::ViaTypesEmpty);
            }
            crate::ViaPolicy::from_names(types.iter().map(String::as_str))
                .map_err(RuleError::ViaType)?;
        }
        if let Some(c) = self.routing.as_ref().and_then(|r| r.core.as_ref())
            && !c.eq_ignore_ascii_case("lattice")
            && !c.eq_ignore_ascii_case("topo")
        {
            return Err(RuleError::Core(c.clone()));
        }
        for (index, m) in self.matches.iter().enumerate() {
            m.skew(index)?;
        }
        for (i, m) in self.matches.iter().enumerate() {
            for (field, list) in [("nets", &m.nets), ("classes", &m.classes), ("groups", &m.groups)]
            {
                patterns(list, || format!("match rule {i}: {field}"))?;
            }
        }
        for (i, r) in self.rules.iter().enumerate() {
            patterns(&r.nets, || format!("rule {i}: nets"))?;
            patterns(&r.classes, || format!("rule {i}: classes"))?;
        }
        for (i, r) in self.pairs.iter().enumerate() {
            if r.auto {
                patterns(&r.nets, || format!("pair rule {i}: nets"))?;
            }
        }
        if let Some(RipupSpec::Nets(p)) = self.routing.as_ref().and_then(|r| r.ripup.as_ref()) {
            patterns(p, || "[routing] ripup".to_owned())?;
        }
        if self.via_in_pad_cost().is_some_and(|x| !(x.is_finite() && x > 0.0)) {
            return Err(RuleError::ViaInPadCost);
        }
        if self.curves_mm().is_some_and(|x| !(x.is_finite() && x > 0.0)) {
            return Err(RuleError::Curves);
        }
        for (index, l) in self.loops.iter().enumerate() {
            for (v, field) in [(l.weight, "weight"), (l.max_area_mm2, "max_area_mm2")] {
                if v.is_some_and(|x| !(x.is_finite() && x > 0.0)) {
                    return Err(RuleError::LoopValue { index, field });
                }
            }
        }
        self.pairs.iter().enumerate().try_for_each(|(i, r)| r.validate(i))?;
        self.rules.iter().enumerate().try_for_each(|(i, r)| r.validate(i))
    }

    /// Resolves the match rules (direct nets, then group references to a fixpoint) and
    /// appends them to `board.match_groups`; rules ending with < 2 nets are warned about.
    fn apply_matches(&self, board: &mut Board, warnings: &mut Vec<String>) {
        let class_of = |board: &Board, n: usize| {
            board
                .rules
                .classes
                .get(usize::from(board.nets[n].class))
                .map_or_else(|| "Default".to_owned(), |c| c.name.clone())
        };
        let sets = |l: &[String]| PatternSet::parse(l).unwrap_or_default();
        let mut members: Vec<BTreeSet<usize>> = self
            .matches
            .iter()
            .map(|m| {
                let (nets, classes) = (sets(&m.nets), sets(&m.classes));
                (1..board.nets.len())
                    .filter(|&n| {
                        nets.matches(&board.nets[n].name) || classes.matches(&class_of(board, n))
                    })
                    .collect()
            })
            .collect();
        let groups: Vec<PatternSet> = self.matches.iter().map(|m| sets(&m.groups)).collect();
        loop {
            let mut changed = false;
            for i in 0..self.matches.len() {
                for j in 0..self.matches.len() {
                    if i == j || !groups[i].matches(&self.matches[j].name) {
                        continue;
                    }
                    let add: Vec<usize> = members[j].difference(&members[i]).copied().collect();
                    changed |= !add.is_empty();
                    members[i].extend(add);
                }
            }
            if !changed {
                break;
            }
        }
        for (index, (m, nets)) in self.matches.iter().zip(members).enumerate() {
            if nets.len() < 2 {
                warnings.push(format!("match rule {} has fewer than 2 nets", m.name));
                continue;
            }
            board.match_groups.push(MatchGroup {
                name: m.name.clone(),
                skew_max: m.skew(index).unwrap_or(0),
                by: m.by,
                nets: nets
                    .into_iter()
                    .map(|n| NetId(u32::try_from(n).unwrap_or(u32::MAX)))
                    .collect(),
            });
        }
    }

    /// Resolves the `[[loop]]` rules into `board.policy.loops`.
    fn apply_loops(&self, board: &mut Board, warnings: &mut Vec<String>) {
        for (index, l) in self.loops.iter().enumerate() {
            let find = |name: &str| {
                let at = board.nets.iter().skip(1).position(|n| n.name == name)?;
                u32::try_from(at + 1).ok().map(NetId)
            };
            match (find(&l.nets[0]), find(&l.nets[1])) {
                (Some(a), Some(b)) if a != b => board.policy.loops.push(LoopRule {
                    a,
                    b,
                    weight_milli: l.weight.map_or(LoopRule::DEFAULT_WEIGHT_MILLI, |w| {
                        scaled(w, 1e3).unwrap_or(u32::MAX)
                    }),
                    max_area_um2: l.max_area_mm2.and_then(|m| scaled(m, 1e6)),
                }),
                _ => warnings.push(format!("loop rule {index} matched no two distinct nets")),
            }
        }
    }

    /// Resolves the `[[pair]]` rules into `board.diff_pairs` (and one match group per pair
    /// for its intra-pair skew). A net belongs to at most one pair; the first rule wins.
    fn apply_pairs(&self, board: &mut Board, warnings: &mut Vec<String>) {
        use crate::constraints::{LineKind, PairFixed, diff_pair_geometry_with, required_width};
        use crate::pairs::{DEFAULT_PAIR_SKEW, DiffPair};
        for (index, r) in self.pairs.iter().enumerate() {
            let found: Vec<(NetId, NetId)> = if r.auto {
                auto_pairs(board, &PatternSet::parse(&r.nets).unwrap_or_default())
            } else {
                let find = |pat: &str| {
                    (1..board.nets.len())
                        .find(|&n| crate::glob(pat, &board.nets[n].name))
                        .map(|n| NetId(u32::try_from(n).unwrap_or(u32::MAX)))
                };
                match r.names().map(|(p, n)| (find(p), find(n))) {
                    Some((Some(p), Some(n))) if p != n => vec![(p, n)],
                    _ => {
                        warnings.push(format!("pair rule {index} matched no two distinct nets"));
                        continue;
                    }
                }
            };
            if found.is_empty() {
                warnings.push(format!("pair rule {index} matched no net pair"));
            }
            for (p, n) in found {
                if board.diff_pairs.iter().any(|d| d.contains(p) || d.contains(n)) {
                    continue;
                }
                if r.kind == Some(PairKind::Kelvin) {
                    let max_area_um2 = r.max_loop_mm2.and_then(|m| scaled(m, 1e6));
                    board.policy.loops.push(LoopRule { max_area_um2, ..LoopRule::between(p, n) });
                    continue;
                }
                let clearance = board.clearance_between(p, n);
                let base_w = required_width(board, p).max(required_width(board, n));
                let (w, g) = (r.width_mm.map(mm_to_nm), r.gap_mm.map(mm_to_nm));
                let s = &board.stackup;
                let solved = r.zdiff_ohm.and_then(|z| {
                    let fixed = match (g, w) {
                        (Some(g), _) => PairFixed::Gap(g),
                        (None, w) => PairFixed::Width(w.unwrap_or(base_w).max(base_w)),
                    };
                    let (h, er) = s.outer_h_er(crate::LayerId(0), board.layer_count());
                    let t = s.copper_thickness.first().copied().unwrap_or(35_000);
                    let r = diff_pair_geometry_with(
                        r.coupled_model.unwrap_or_default(),
                        z,
                        LineKind::Microstrip,
                        fixed,
                        h,
                        t,
                        er,
                    );
                    if r.is_none() {
                        let why = match fixed {
                            PairFixed::Gap(g) => format!("with the fixed gap {} mm", ferroute_geom::units::format_mm(g)),
                            PairFixed::Width(fw) if w.is_none_or(|w| w < base_w) => format!(
                                "at width {} mm: the nets' own rule width (net class, current or impedance rule) is the floor; narrow the class or set width_mm to that floor or wider",
                                ferroute_geom::units::format_mm(fw)
                            ),
                            PairFixed::Width(fw) => format!("at width_mm {} mm", ferroute_geom::units::format_mm(fw)),
                        };
                        warnings.push(format!(
                            "pair rule {index}: zdiff_ohm {z} unattainable with this stack-up {why}"
                        ));
                    }
                    r
                });
                let (width, gap) = match solved {
                    Some((sw, sg)) => (Some(sw.max(w.unwrap_or(0))), sg),
                    None => (w, g.unwrap_or(clearance)),
                };
                board.diff_pairs.push(DiffPair {
                    p,
                    n,
                    gap: gap.max(clearance),
                    width,
                    max_uncoupled: r.max_uncoupled_mm.map(mm_to_nm),
                    skew_max: Some(r.skew_mm.map_or(DEFAULT_PAIR_SKEW, mm_to_nm)),
                    route_uncoupled: r.uncoupled == Some(UncoupledPolicy::Route),
                    zdiff_mohm: r.zdiff_ohm.and_then(|z| scaled(z, 1000.0)),
                });
                let d = &board.diff_pairs[board.diff_pairs.len() - 1];
                board.match_groups.push(MatchGroup {
                    name: format!("diffpair:{}", d.name(board)),
                    skew_max: d.skew(),
                    by: MatchBy::Length,
                    nets: vec![p.min(n), p.max(n)],
                });
            }
        }
    }

    /// Validates, then applies the stack-up and every rule to `board`. Returns warnings
    /// (e.g. rules that matched no net) — never silently ignored.
    ///
    /// # Errors
    /// See [`RuleSet::validate`].
    pub fn apply(&self, board: &mut Board) -> Result<Vec<String>, RuleError> {
        self.validate()?;
        if let Some(s) = &self.stackup {
            // A rules-file value overrides the file's per-dielectric detail.
            if s.outer_dielectric_mm.is_some()
                || s.inner_dielectric_mm.is_some()
                || s.epsilon_r.is_some()
            {
                board.stackup.dielectrics.clear();
            }
            if let Some(t) = s.copper_um {
                let nm: Coord = mm_to_nm(t / 1000.0);
                board.stackup.copper_thickness = vec![nm; usize::from(board.layer_count().max(1))];
            }
            if let Some(h) = s.outer_dielectric_mm {
                board.stackup.outer_dielectric = mm_to_nm(h);
            }
            if let Some(b) = s.inner_dielectric_mm {
                board.stackup.inner_dielectric = Some(mm_to_nm(b));
            }
            if let Some(b) = s.board_thickness_mm {
                board.stackup.board_thickness = mm_to_nm(b);
            }
            if let Some(e) = s.epsilon_r {
                board.stackup.epsilon_r_milli = scaled(e, 1000.0).unwrap_or(u32::MAX);
            }
        }
        let mut warnings = Vec::new();
        for (i, rule) in self.rules.iter().enumerate() {
            let mut hits = 0usize;
            let layers = rule.layers.as_ref().and_then(|globs| {
                let set = board
                    .copper_layers
                    .iter()
                    .enumerate()
                    .filter(|(_, l)| globs.iter().any(|g| glob(g, &l.name)))
                    .fold(crate::LayerSet::EMPTY, |s, (i, _)| {
                        s.with(crate::LayerId(u8::try_from(i).unwrap_or(63)))
                    });
                if set.is_empty() {
                    warnings.push(format!("rule {i}: layers matched no copper layer (ignored)"));
                    None
                } else {
                    Some(set)
                }
            });
            for n in 1..board.nets.len() {
                let class = board.rules.classes.get(usize::from(board.nets[n].class));
                let class = class.map_or("Default", |c| c.name.as_str()).to_owned();
                if rule.matches(&board.nets[n].name, &class) {
                    rule.overlay(&mut board.nets[n].constraints);
                    if let Some(l) = layers {
                        board.nets[n].constraints.layers = Some(l);
                    }
                    hits += 1;
                }
            }
            if hits == 0 {
                warnings.push(format!("rule {i} matched no net"));
            } else if let Ok(set) = PatternSet::parse(&rule.nets) {
                let names: Vec<&str> = board.nets.iter().skip(1).map(|n| n.name.as_str()).collect();
                for p in set.unmatched(&names) {
                    let verb = if p.starts_with('!') { "excludes" } else { "matches" };
                    warnings.push(format!("rule {i}: pattern {p:?} {verb} no net"));
                }
            }
        }
        self.apply_matches(board, &mut warnings);
        self.apply_pairs(board, &mut warnings);
        self.apply_loops(board, &mut warnings);
        if let Some(r) = &self.routing {
            let p = &mut board.policy;
            p.auto_pairs = r.auto_pairs.unwrap_or(p.auto_pairs);
            p.gnd_plane = r.signals_on_gnd_plane.unwrap_or(p.gnd_plane);
            p.power_plane = r.signals_on_power_plane.unwrap_or(p.power_plane);
            p.name_hints = r.name_hints.unwrap_or(p.name_hints);
        }
        // Notes (auto pairs, hints, policy warnings) come from `policy::rule_notes`, which
        // callers print; they are not warnings of the rule file itself.
        crate::autopair::resolve_auto_pairs(board);
        Ok(warnings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::{BoardBuilder, mm};

    fn board() -> Board {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        for n in ["VBUS", "USB_D+", "USB_D-", "SIG"] {
            b.net(n);
        }
        b.build()
    }

    fn c<'a>(b: &'a Board, n: &str) -> &'a NetConstraints {
        &b.nets[b.net_by_name(n).expect("net").idx()].constraints
    }

    #[test]
    fn via_in_test_pads_defaults_on_and_can_be_turned_off() {
        assert!(RuleSet::default().via_in_test_pads());
        let off = RuleSet {
            routing: Some(RoutingSpec { via_in_test_pads: Some(false), ..RoutingSpec::default() }),
            ..RuleSet::default()
        };
        assert!(!off.via_in_test_pads());
    }

    #[test]
    fn neck_down_defaults_on_and_can_be_turned_off() {
        assert!(RuleSet::default().neck_down());
        let off = RuleSet {
            routing: Some(RoutingSpec { neck_down: Some(false), ..RoutingSpec::default() }),
            ..RuleSet::default()
        };
        assert!(!off.neck_down());
    }

    #[test]
    fn via_in_exposed_pads_defaults_on_and_can_be_turned_off() {
        assert!(RuleSet::default().via_in_exposed_pads());
        let off = RuleSet {
            routing: Some(RoutingSpec {
                via_in_exposed_pads: Some(false),
                ..RoutingSpec::default()
            }),
            ..RuleSet::default()
        };
        assert!(!off.via_in_exposed_pads());
    }

    #[test]
    fn rules_select_by_glob_and_convert_units_exactly() {
        let mut b = board();
        let rs = RuleSet {
            rules: vec![
                NetRule {
                    nets: vec!["VBUS".into()],
                    max_current_a: Some(1.5),
                    ..NetRule::default()
                },
                NetRule {
                    nets: vec!["USB_D?".into()],
                    frequency_mhz: Some(240.0),
                    impedance_ohm: Some(45.0),
                    match_group: Some("usb".into()),
                    skew_max_mm: Some(0.15),
                    length_max_mm: Some(50.0),
                    max_vias: Some(2),
                    ..NetRule::default()
                },
            ],
            ..RuleSet::default()
        };
        assert!(rs.apply(&mut b).expect("valid").is_empty());
        assert_eq!(c(&b, "VBUS").max_current_ma, Some(1500));
        let d = c(&b, "USB_D+");
        assert_eq!(d.frequency_hz, Some(240_000_000));
        assert_eq!(d.impedance_mohm, Some(45_000));
        assert_eq!(d.skew_max, Some(150_000));
        assert_eq!(d.length_max, Some(mm(50)));
        assert_eq!(d.match_group.as_deref(), Some("usb"));
        assert_eq!(c(&b, "USB_D-"), d);
        assert_eq!(c(&b, "SIG"), &NetConstraints::default());
    }

    #[test]
    fn later_rules_override_only_their_fields() {
        let mut b = board();
        let rs = RuleSet {
            rules: vec![
                NetRule {
                    classes: vec!["*".into()],
                    max_vias: Some(4),
                    max_current_a: Some(0.1),
                    ..NetRule::default()
                },
                NetRule { nets: vec!["SIG".into()], max_vias: Some(1), ..NetRule::default() },
            ],
            ..RuleSet::default()
        };
        rs.apply(&mut b).expect("valid");
        assert_eq!(c(&b, "SIG").max_vias, Some(1));
        assert_eq!(c(&b, "SIG").max_current_ma, Some(100));
        assert_eq!(c(&b, "VBUS").max_vias, Some(4));
    }

    #[test]
    fn negated_net_patterns_select_the_complement() {
        let mut b = board();
        let rs = RuleSet {
            rules: vec![NetRule {
                nets: vec!["!VBUS".into(), "!USB_*".into()],
                max_vias: Some(2),
                ..NetRule::default()
            }],
            ..RuleSet::default()
        };
        assert!(rs.apply(&mut b).expect("valid").is_empty());
        assert_eq!(c(&b, "SIG").max_vias, Some(2));
        assert_eq!(c(&b, "VBUS").max_vias, None);
        assert_eq!(c(&b, "USB_D+").max_vias, None);
        let silly = RuleSet {
            rules: vec![NetRule { nets: vec!["*".into(), "!NOPE".into()], ..NetRule::default() }],
            ..RuleSet::default()
        };
        let w = silly.apply(&mut board()).expect("valid");
        assert_eq!(w, vec!["rule 0: pattern \"!NOPE\" excludes no net".to_owned()]);
        let bare = RuleSet {
            rules: vec![NetRule { nets: vec!["!".into()], ..NetRule::default() }],
            ..RuleSet::default()
        };
        assert!(matches!(bare.validate(), Err(RuleError::Pattern { .. })));
    }

    #[test]
    fn unmatched_rules_warn_and_bad_values_reject_without_applying() {
        let mut b = board();
        let rs = RuleSet {
            rules: vec![NetRule { nets: vec!["NOPE*".into()], ..NetRule::default() }],
            ..RuleSet::default()
        };
        assert_eq!(rs.apply(&mut b).expect("valid"), vec!["rule 0 matched no net".to_owned()]);
        let bad = RuleSet {
            rules: vec![
                NetRule { nets: vec!["VBUS".into()], max_vias: Some(1), ..NetRule::default() },
                NetRule { nets: vec!["*".into()], max_current_a: Some(-1.0), ..NetRule::default() },
            ],
            ..RuleSet::default()
        };
        assert_eq!(
            bad.apply(&mut b),
            Err(RuleError::NotPositive { index: 1, field: "max_current_a" })
        );
        assert_eq!(c(&b, "VBUS").max_vias, None, "nothing applied on error");
        let range = RuleSet {
            rules: vec![NetRule {
                length_min_mm: Some(5.0),
                length_max_mm: Some(1.0),
                ..NetRule::default()
            }],
            ..RuleSet::default()
        };
        assert_eq!(range.validate(), Err(RuleError::LengthRange { index: 0 }));
        let nan = RuleSet {
            stackup: Some(StackupSpec { epsilon_r: Some(f64::NAN), ..StackupSpec::default() }),
            rules: vec![],
            ..RuleSet::default()
        };
        assert_eq!(nan.validate(), Err(RuleError::Stackup { field: "epsilon_r" }));
    }

    #[test]
    fn stackup_overrides() {
        let mut b = board();
        let rs = RuleSet {
            stackup: Some(StackupSpec {
                copper_um: Some(70.0),
                outer_dielectric_mm: Some(0.2),
                epsilon_r: Some(3.66),
                inner_dielectric_mm: Some(0.4),
                board_thickness_mm: None,
            }),
            rules: vec![],
            ..RuleSet::default()
        };
        rs.apply(&mut b).expect("valid");
        assert_eq!(b.stackup.copper_thickness, vec![70_000, 70_000]);
        assert_eq!(b.stackup.outer_dielectric, 200_000);
        assert_eq!(b.stackup.inner_dielectric, Some(400_000));
        assert_eq!(b.stackup.epsilon_r_milli, 3660);
    }

    fn mr(name: &str, nets: &[&str], groups: &[&str], skew: f64) -> MatchRule {
        MatchRule {
            name: name.into(),
            nets: nets.iter().map(|s| (*s).into()).collect(),
            groups: groups.iter().map(|s| (*s).into()).collect(),
            skew_mm: Some(skew),
            ..MatchRule::default()
        }
    }

    fn nets_of(b: &Board, g: &str) -> Vec<String> {
        let g = b.match_groups.iter().find(|m| m.name == g).expect("group");
        g.nets.iter().map(|n| b.nets[n.idx()].name.clone()).collect()
    }

    #[test]
    fn match_rules_nest() {
        let rs = RuleSet {
            matches: vec![
                mr("pair0", &["D0_P", "D0_N"], &[], 0.1),
                mr("pair1", &["D1_P", "D1_N"], &[], 0.1),
                mr("bus", &["CLK"], &["pair*"], 0.5),
                mr("top", &[], &["bus"], 1.0),
            ],
            ..RuleSet::default()
        };
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        for n in ["D0_P", "D0_N", "D1_P", "D1_N", "CLK", "X"] {
            b.net(n);
        }
        let mut b = b.build();
        assert!(rs.apply(&mut b).expect("valid").is_empty());
        assert_eq!(b.match_groups.len(), 4);
        assert_eq!(nets_of(&b, "pair0"), ["D0_P", "D0_N"]);
        assert_eq!(nets_of(&b, "bus").len(), 5);
        assert_eq!(nets_of(&b, "top").len(), 5, "group of groups of groups");
        let bus = b.match_groups.iter().find(|m| m.name == "bus").expect("bus");
        assert_eq!(bus.skew_max, 500_000);
    }

    #[test]
    fn match_rules_self_reference_cycles_bad_skew_and_small_groups() {
        let mut b = board();
        let rs = RuleSet {
            matches: vec![
                mr("a", &["USB_D+"], &["a", "b"], 0.1),
                mr("b", &["USB_D-"], &["a"], 0.1),
                mr("lonely", &["SIG"], &[], 0.1),
            ],
            ..RuleSet::default()
        };
        let w = rs.apply(&mut b).expect("valid");
        assert_eq!(w, vec!["match rule lonely has fewer than 2 nets".to_owned()]);
        assert_eq!(nets_of(&b, "a"), nets_of(&b, "b"));
        assert_eq!(nets_of(&b, "a").len(), 2);
        let neg = RuleSet { matches: vec![mr("x", &[], &[], -1.0)], ..RuleSet::default() };
        assert_eq!(neg.validate(), Err(RuleError::MatchSkew { index: 0 }));
    }

    #[test]
    fn delay_rules_parse_convert_and_reject_bad_skew_keys() {
        let rule = |name: &str, by, mm, ps| MatchRule {
            name: name.into(),
            nets: vec!["USB_D+".into(), "USB_D-".into()],
            by,
            skew_mm: mm,
            skew_ps: ps,
            ..MatchRule::default()
        };
        let rs = RuleSet {
            stackup: Some(StackupSpec { board_thickness_mm: Some(1.2), ..StackupSpec::default() }),
            matches: vec![
                rule("d", MatchBy::Delay, None, Some(2.5)),
                rule("l", MatchBy::Length, Some(0.1), None),
            ],
            ..RuleSet::default()
        };
        let mut b = board();
        rs.apply(&mut b).expect("valid");
        assert_eq!(b.stackup.board_thickness, 1_200_000);
        let by = |n: &str| b.match_groups.iter().find(|m| m.name == n).expect("g");
        assert_eq!((by("d").by, by("d").skew_max), (MatchBy::Delay, 2_500), "fs");
        assert_eq!((by("l").by, by("l").skew_max), (MatchBy::Length, 100_000));
        let bad = |by, mm, ps| {
            let m = MatchRule {
                name: "x".into(),
                by,
                skew_mm: mm,
                skew_ps: ps,
                ..MatchRule::default()
            };
            RuleSet { matches: vec![m], ..RuleSet::default() }.validate()
        };
        let (d, l) = (MatchBy::Delay, MatchBy::Length);
        assert_eq!(bad(d, Some(1.0), Some(1.0)), Err(RuleError::MatchSkewBoth { index: 0 }));
        assert_eq!(bad(d, Some(1.0), None), Err(RuleError::MatchSkewUnit { index: 0 }));
        assert_eq!(bad(l, None, Some(1.0)), Err(RuleError::MatchSkewUnit { index: 0 }));
        assert_eq!(bad(d, None, None), Err(RuleError::MatchSkew { index: 0 }));
        assert_eq!(bad(d, None, Some(0.0)), Err(RuleError::MatchSkew { index: 0 }));
        let neg = RuleSet {
            stackup: Some(StackupSpec { board_thickness_mm: Some(-1.0), ..StackupSpec::default() }),
            ..RuleSet::default()
        };
        assert_eq!(neg.validate(), Err(RuleError::Stackup { field: "board_thickness_mm" }));
    }

    fn pair_rule(f: impl FnOnce(&mut PairRule)) -> RuleSet {
        let mut r = PairRule::default();
        f(&mut r);
        RuleSet { pairs: vec![r], ..RuleSet::default() }
    }

    /// The audit's confusing case: 100 Ω was "unattainable" because the net class forced a
    /// 0.2 mm trace over a 0.1 mm prepreg; the warning names that floor now.
    #[test]
    fn unattainable_zdiff_names_the_width_floor() {
        let mut b = board();
        b.stackup.outer_dielectric = 99_400;
        b.rules.classes[0].track_width = 1_000_000;
        let warnings = pair_rule(|r| {
            r.nets = vec!["USB_D+".into(), "USB_D-".into()];
            r.zdiff_ohm = Some(100.0);
        })
        .apply(&mut b)
        .expect("valid");
        let w = warnings.iter().find(|w| w.contains("unattainable")).expect("warned");
        assert!(w.contains("width 1 mm") && w.contains("rule width"), "{w}");
    }

    #[test]
    fn pairs_over_their_uncoupled_limit_fail_unless_kept() {
        let rule = |policy: Option<UncoupledPolicy>| {
            let mut b = board();
            pair_rule(|r| {
                r.nets = vec!["USB_D+".into(), "USB_D-".into()];
                r.max_uncoupled_mm = Some(3.0);
                r.uncoupled = policy;
            })
            .apply(&mut b)
            .expect("valid");
            b.diff_pairs[0].route_uncoupled
        };
        assert!(!rule(None), "strict by default");
        assert!(!rule(Some(UncoupledPolicy::Fail)));
        assert!(rule(Some(UncoupledPolicy::Route)));
        let parsed: RuleSet = toml::from_str(
            "[[pair]]\nnets = [\"A+\", \"A-\"]\nmax_uncoupled_mm = 3\nuncoupled = \"route\"\n",
        )
        .expect("parses");
        assert_eq!(parsed.pairs[0].uncoupled, Some(UncoupledPolicy::Route));
        assert!(
            toml::from_str::<RuleSet>("[[pair]]\nnets = [\"A+\", \"A-\"]\nuncoupled = \"maybe\"\n")
                .is_err()
        );
    }

    #[test]
    fn a_kelvin_pair_is_a_loop_with_a_limit() {
        let mut b = board();
        let rules: RuleSet = toml::from_str(
            "[[pair]]\nnets = [\"USB_D+\", \"USB_D-\"]\nkind = \"kelvin\"\nmax_loop_mm2 = 2.5\n",
        )
        .expect("parses");
        rules.apply(&mut b).expect("valid");
        assert!(b.diff_pairs.is_empty());
        let l = b.policy.loops[0].clone();
        assert_eq!((l.weight_milli, l.max_area_um2), (500, Some(2_500_000)));
        crate::autopair::resolve_auto_pairs(&mut b);
        assert!(b.auto_pairs.iter().all(|p| !p.contains(l.a)), "nor found by its name");
        let bad =
            "[[pair]]\nnets = [\"USB_D+\", \"USB_D-\"]\nkind = \"kelvin\"\nmax_loop_mm2 = 0\n";
        assert!(toml::from_str::<RuleSet>(bad).expect("parses").apply(&mut b).is_err());
    }

    #[test]
    fn explicit_pair_rule_builds_pair_and_skew_group() {
        let mut b = board();
        let rs = pair_rule(|r| {
            r.nets = vec!["USB_D+".into(), "USB_D-".into()];
            r.gap_mm = Some(0.2);
            r.width_mm = Some(0.25);
            r.max_uncoupled_mm = Some(5.0);
        });
        assert!(rs.apply(&mut b).expect("valid").is_empty());
        let d = &b.diff_pairs[0];
        assert_eq!((d.gap, d.width, d.max_uncoupled), (200_000, Some(250_000), Some(5_000_000)));
        assert_eq!(d.skew(), crate::pairs::DEFAULT_PAIR_SKEW);
        assert_eq!(b.match_groups.len(), 1);
        assert_eq!(b.match_groups[0].nets.len(), 2);
        // The gap never drops below the clearance.
        let mut b = board();
        pair_rule(|r| {
            r.p = Some("USB_D+".into());
            r.n = Some("USB_D-".into());
            r.gap_mm = Some(0.01);
        })
        .apply(&mut b)
        .expect("valid");
        assert_eq!(b.diff_pairs[0].gap, b.rules.classes[0].clearance);
    }

    #[test]
    fn auto_pairs_use_suffix_conventions_and_first_rule_wins() {
        let mut bb = BoardBuilder::new(mm(30), mm(20), 2);
        for n in ["A_P", "A_N", "B+", "B-", "CP", "CN", "SIG", "LONE_P", "P", "N"] {
            bb.net(n);
        }
        let mut b = bb.build();
        let rs = pair_rule(|r| r.auto = true);
        rs.apply(&mut b).expect("valid");
        let names: Vec<String> = b.diff_pairs.iter().map(|d| d.name(&b)).collect();
        assert_eq!(names, ["A_P/A_N", "B+/B-", "CP/CN"]);
        // Already-paired nets are not paired again by a later rule.
        let again = RuleSet {
            pairs: vec![PairRule {
                nets: vec!["A_P".into(), "A_N".into()],
                gap_mm: Some(0.5),
                ..PairRule::default()
            }],
            ..RuleSet::default()
        };
        again.apply(&mut b).expect("valid");
        assert_eq!(b.diff_pairs.len(), 3);
    }

    #[test]
    fn zdiff_solves_width_or_gap_and_bad_rules_are_rejected() {
        let mut b = board();
        pair_rule(|r| {
            r.nets = vec!["USB_D+".into(), "USB_D-".into()];
            r.zdiff_ohm = Some(90.0);
            r.gap_mm = Some(0.2);
        })
        .apply(&mut b)
        .expect("valid");
        let w = b.diff_pairs[0].width.expect("solved width");
        assert!(w > 0 && b.diff_pairs[0].gap == 200_000, "{w}");
        let mut b2 = board();
        pair_rule(|r| {
            r.nets = vec!["USB_D+".into(), "USB_D-".into()];
            r.zdiff_ohm = Some(90.0);
            r.width_mm = Some(0.3);
        })
        .apply(&mut b2)
        .expect("valid");
        assert!(b2.diff_pairs[0].gap >= b2.rules.classes[0].clearance);
        assert_eq!(
            pair_rule(|r| r.nets = vec!["only-one".into()]).validate(),
            Err(RuleError::PairNets { index: 0 })
        );
        assert_eq!(
            pair_rule(|r| {
                r.auto = true;
                r.skew_mm = Some(-1.0);
            })
            .validate(),
            Err(RuleError::PairValue { index: 0, field: "skew_mm" })
        );
        let mut b3 = board();
        let w = pair_rule(|r| r.nets = vec!["NOPE".into(), "USB_D+".into()])
            .apply(&mut b3)
            .expect("valid");
        assert_eq!(w.len(), 1);
        assert!(b3.diff_pairs.is_empty());
    }
}
