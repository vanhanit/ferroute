// SPDX-License-Identifier: AGPL-3.0-only
//! Explicit user rip-up: removal of unlocked *existing* tracks, arcs and vias of selected
//! nets before routing (`ferroute route --ripup-all` / `--ripup-nets`).
//!
//! Pure and deterministic: the result depends only on `(board, scope)`. Locked copper,
//! zones/pours, pads, footprints, graphics and no-net copper are never touched.

use crate::text::{PatternError, PatternSet};
use crate::{Board, LayerSet, NetId, Origin, TrackId, Vacated, ViaId};
use serde::{Deserialize, Serialize};

/// Which existing copper to rip up.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RipupScope {
    /// Keep everything (the default; edits stay purely additive).
    #[default]
    None,
    /// Every net with a name.
    All,
    /// Nets selected by these globs (`*`, `?`; case-sensitive; `!PATTERN` excludes, see
    /// [`PatternSet`]).
    Nets(Vec<String>),
}

impl RipupScope {
    /// `true` when no rip-up is requested.
    #[must_use]
    pub fn is_none(&self) -> bool {
        matches!(self, Self::None)
    }

    /// Builds a scope from user patterns (entries may be comma separated; blanks ignored;
    /// `!PATTERN` negates, see [`PatternSet`]). `all` wins over patterns; no patterns and
    /// not `all` is [`RipupScope::None`].
    ///
    /// # Errors
    /// A malformed pattern (a bare `!`).
    pub fn from_patterns<S: AsRef<str>>(all: bool, patterns: &[S]) -> Result<Self, PatternError> {
        if all {
            return Ok(Self::All);
        }
        let set = PatternSet::parse(patterns)?;
        Ok(if set.is_empty() { Self::None } else { Self::Nets(set.entries()) })
    }

    /// The net patterns as a set (`None` unless [`RipupScope::Nets`] with valid entries).
    #[must_use]
    pub fn pattern_set(&self) -> Option<PatternSet> {
        match self {
            Self::Nets(p) => PatternSet::parse(p).ok(),
            _ => None,
        }
    }

    /// Whether copper of `net` is selected. The no-net net is never selected.
    #[must_use]
    pub fn selects(&self, board: &Board, net: NetId) -> bool {
        if net == NetId::NONE {
            return false;
        }
        match self {
            Self::None => false,
            Self::All => true,
            Self::Nets(_) => self.pattern_set().is_some_and(|set| {
                board
                    .nets
                    .get(net.idx())
                    .is_some_and(|n| !n.name.is_empty() && set.matches(&n.name))
            }),
        }
    }
}

/// What to do with nets that own a copper pour (a zone with that net on any layer).
///
/// Their traces and vias are ripped like any other selected net's by default: the pours
/// themselves are never removed and are regenerated around the new copper, and the router
/// re-creates the plane connections (dog-bone vias). `Keep` leaves that copper as it is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum PourNetPolicy {
    /// Never remove copper of a net that owns a pour (`--keep-pour-net-copper`).
    Keep,
    /// Treat pour nets like any other selected net (default; the pours stay).
    #[default]
    Rip,
}

/// Nets (by index) that own a zone on any layer.
#[must_use]
pub fn pour_nets(board: &Board) -> Vec<bool> {
    let mut v = vec![false; board.nets.len()];
    for z in &board.zones {
        if let Some(f) = v.get_mut(z.net.idx())
            && z.net != NetId::NONE
        {
            *f = true;
        }
    }
    v
}

/// Items of the ORIGINAL board that a rip-up removes (indices into its collections).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RemovedItems {
    pub tracks: Vec<TrackId>,
    /// Indices into [`Board::arcs`].
    pub arcs: Vec<u32>,
    pub vias: Vec<ViaId>,
    /// Teardrops left without their trace (indices into [`Board::zones`]).
    #[serde(default)]
    pub teardrops: Vec<u32>,
}

impl RemovedItems {
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.tracks.is_empty() && self.arcs.is_empty() && self.vias.is_empty()
    }

    /// The unlocked existing copper of the nets `selects` accepts (never no-net copper).
    #[must_use]
    pub fn of_nets(board: &Board, selects: impl Fn(NetId) -> bool) -> Self {
        let free = |net: NetId, locked: bool, origin: Origin| {
            net != NetId::NONE && !locked && origin == Origin::Existing && selects(net)
        };
        let ids = |flags: Vec<bool>| (0..flags.len()).filter(move |&i| flags[i]).map(id32);
        let tracks = board.tracks.iter().map(|t| free(t.net, t.locked, t.origin)).collect();
        let arcs = board.arcs.iter().map(|a| free(a.net, a.locked, a.origin)).collect();
        let vias = board.vias.iter().map(|v| free(v.net, v.locked, v.origin)).collect();
        Self {
            tracks: ids(tracks).map(TrackId).collect(),
            arcs: ids(arcs).collect(),
            vias: ids(vias).map(ViaId).collect(),
            teardrops: Vec::new(),
        }
        .with_teardrops(board)
    }

    /// Also takes the teardrops these items leave behind: they touch a removed trace or via
    /// of their net and no trace that stays.
    #[must_use]
    pub fn with_teardrops(mut self, board: &Board) -> Self {
        let gone = |i: usize| self.tracks.contains(&TrackId(id32(i)));
        let left_alone = |z: &crate::Zone| {
            let drop = ferroute_geom::Hull::polygon(&z.outline.pts, 0);
            let on = |net: NetId, layers: LayerSet, hull: &ferroute_geom::Hull| {
                net == z.net && layers.intersects(z.layers) && hull.clearance_violated(&drop, 1)
            };
            let mut touches = [false; 2];
            for (i, t) in board.tracks.iter().enumerate() {
                touches[usize::from(gone(i))] |= on(t.net, LayerSet::single(t.layer), &t.hull());
            }
            for (i, a) in board.arcs.iter().enumerate() {
                touches[usize::from(self.arcs.contains(&id32(i)))] |=
                    a.hulls().iter().any(|h| on(a.net, LayerSet::single(a.layer), h));
            }
            for v in &self.vias {
                let v = &board.vias[v.idx()];
                touches[1] |= on(v.net, v.layers, &v.hull());
            }
            touches == [false, true]
        };
        let zone = |k: &u32| board.zones.get(*k as usize).is_some_and(left_alone);
        self.teardrops = board.teardrops.iter().copied().filter(zone).collect();
        self
    }

    /// `board` without these items.
    #[must_use]
    pub fn taken_from(&self, board: &Board) -> Board {
        let removed = self;
        let mut out = board.clone();
        // Fills keep their clearance cut-outs around the removed copper: record it so a refill
        // can grow back there.
        for t in &removed.tracks {
            let t = &board.tracks[t.idx()];
            out.vacated.push(Vacated {
                hull: t.hull(),
                layers: LayerSet::single(t.layer),
                net: t.net,
            });
        }
        for &a in &removed.arcs {
            let a = &board.arcs[a as usize];
            for hull in a.hulls() {
                out.vacated.push(Vacated { hull, layers: LayerSet::single(a.layer), net: a.net });
            }
        }
        for v in &removed.vias {
            let v = &board.vias[v.idx()];
            out.vacated.push(Vacated { hull: v.hull(), layers: v.layers, net: v.net });
        }
        // Their place in the list stays, so that the other zones keep their indices.
        for &z in &removed.teardrops {
            let z = &mut out.zones[z as usize];
            (z.net, z.layers) = (NetId::NONE, LayerSet::EMPTY);
            z.fills.clear();
        }
        drop_indices(&mut out.tracks, &removed.tracks.iter().map(|t| t.idx()).collect::<Vec<_>>());
        drop_indices(&mut out.arcs, &removed.arcs.iter().map(|&a| a as usize).collect::<Vec<_>>());
        drop_indices(&mut out.vias, &removed.vias.iter().map(|v| v.idx()).collect::<Vec<_>>());
        out
    }

    /// Checks INV-EDIT-1 for removals against `board` (the board *before* the edit):
    /// only with a rip-up scope, only unlocked `Origin::Existing` copper of a selected net.
    ///
    /// # Errors
    /// Description of the first violation.
    pub fn check_invariants(&self, board: &Board, scope: &RipupScope) -> Result<(), String> {
        if self.is_empty() {
            return Ok(());
        }
        if scope.is_none() {
            return Err("removals require an explicit rip-up scope".into());
        }
        let check = |what: &str, i: usize, found: Option<(NetId, bool, Origin)>| {
            let (net, locked, origin) =
                found.ok_or_else(|| format!("removal of unknown {what}"))?;
            if locked {
                return Err(format!("removal of locked {what} #{i}"));
            }
            if origin != Origin::Existing {
                return Err(format!("removal of non-existing {what} #{i}"));
            }
            if !scope.selects(board, net) {
                return Err(format!("removal of {what} #{i} outside the rip-up scope"));
            }
            Ok(())
        };
        for t in &self.tracks {
            let f = board.tracks.get(t.idx()).map(|t| (t.net, t.locked, t.origin));
            check("track", t.idx(), f)?;
        }
        for &a in &self.arcs {
            let f = board.arcs.get(a as usize).map(|t| (t.net, t.locked, t.origin));
            check("arc", a as usize, f)?;
        }
        for v in &self.vias {
            let f = board.vias.get(v.idx()).map(|t| (t.net, t.locked, t.origin));
            check("via", v.idx(), f)?;
        }
        if self.clone().with_teardrops(board).teardrops != self.teardrops {
            return Err("removal of a zone that is no teardrop of the removed copper".into());
        }
        Ok(())
    }
}

/// What a rip-up did (for the user; deterministic order).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RipupReport {
    /// Removed track segments (an input arc is read as several chord segments).
    pub tracks: usize,
    pub arcs: usize,
    pub vias: usize,
    /// Names of nets that lost copper, in net-id order.
    pub nets: Vec<String>,
    /// Selected-net items kept because they are locked.
    pub skipped_locked: usize,
    /// Patterns that matched no net (negations: that excluded no net).
    pub unmatched_patterns: Vec<String>,
    /// Selected nets whose copper was kept because they own a copper pour.
    #[serde(default)]
    pub kept_pour_nets: Vec<String>,
    /// Subset of `kept_pour_nets` that a `--ripup-nets` pattern matched (user asked for them).
    #[serde(default)]
    pub named_pour_nets: Vec<String>,
}

impl RipupReport {
    /// Human-readable warnings (unknown patterns, locked items kept).
    #[must_use]
    pub fn warnings(&self) -> Vec<String> {
        let mut w: Vec<String> = self
            .unmatched_patterns
            .iter()
            .map(|p| {
                if p.starts_with('!') {
                    format!("rip-up pattern {p:?} excludes no net")
                } else {
                    format!("rip-up pattern {p:?} matches no net")
                }
            })
            .collect();
        if self.skipped_locked > 0 {
            w.push(format!("{} locked track/via item(s) kept", self.skipped_locked));
        }
        if !self.kept_pour_nets.is_empty() {
            w.push(format!(
                "kept: owns a copper pour (--keep-pour-net-copper): {}",
                self.kept_pour_nets.join(", ")
            ));
        }
        if !self.named_pour_nets.is_empty() {
            w.push(format!(
                "--ripup-nets names pour net(s) {}: their copper is kept because --keep-pour-net-copper is set",
                self.named_pour_nets.join(", ")
            ));
        }
        w
    }
}

/// The result of [`ripup`].
#[derive(Clone, Debug)]
pub struct Ripup {
    /// The board without the removed copper (route this one).
    pub board: Board,
    /// Removed items, as indices into the ORIGINAL board.
    pub removed: RemovedItems,
    pub scope: RipupScope,
    pub report: RipupReport,
}

fn id32(i: usize) -> u32 {
    u32::try_from(i).unwrap_or(u32::MAX)
}

/// Keeps the elements of `v` whose index is not in the (ascending) list `gone`.
fn drop_indices<T>(v: &mut Vec<T>, gone: &[usize]) {
    let mut i = 0usize;
    v.retain(|_| {
        let keep = gone.binary_search(&i).is_err();
        i += 1;
        keep
    });
}

/// Removes unlocked existing tracks, arcs and vias of the nets selected by `scope`, pour
/// nets included ([`PourNetPolicy::Rip`]); zones are never removed.
#[must_use]
pub fn ripup(board: &Board, scope: &RipupScope) -> Ripup {
    ripup_with(board, scope, PourNetPolicy::Rip)
}

/// [`ripup`] with an explicit [`PourNetPolicy`].
#[must_use]
pub fn ripup_with(board: &Board, scope: &RipupScope, pours: PourNetPolicy) -> Ripup {
    let mut removed = RemovedItems::default();
    let mut skipped = 0usize;
    let mut touched = vec![false; board.nets.len()];
    let set = scope.pattern_set();
    let mut selected: Vec<bool> = match (scope, &set) {
        (RipupScope::Nets(_), Some(set)) => board
            .nets
            .iter()
            .enumerate()
            .map(|(i, n)| i != 0 && !n.name.is_empty() && set.matches(&n.name))
            .collect(),
        (RipupScope::Nets(_), None) => vec![false; board.nets.len()],
        _ => (0..board.nets.len()).map(|i| scope.selects(board, NetId(id32(i)))).collect(),
    };
    let (mut kept_pour_nets, mut named_pour_nets) = (Vec::new(), Vec::new());
    if pours == PourNetPolicy::Keep {
        for (i, is_pour) in pour_nets(board).into_iter().enumerate() {
            if is_pour && selected[i] {
                selected[i] = false;
                kept_pour_nets.push(board.nets[i].name.clone());
                if set.as_ref().is_some_and(|s| s.has_positive() && s.matches(&board.nets[i].name))
                {
                    named_pour_nets.push(board.nets[i].name.clone());
                }
            }
        }
    }
    let mut take = |net: NetId, locked: bool, origin: Origin| -> bool {
        if origin != Origin::Existing || !selected.get(net.idx()).copied().unwrap_or(false) {
            return false;
        }
        if locked {
            skipped += 1;
            return false;
        }
        touched[net.idx()] = true;
        true
    };
    for (i, t) in board.tracks.iter().enumerate() {
        if take(t.net, t.locked, t.origin) {
            removed.tracks.push(TrackId(id32(i)));
        }
    }
    for (i, a) in board.arcs.iter().enumerate() {
        if take(a.net, a.locked, a.origin) {
            removed.arcs.push(id32(i));
        }
    }
    for (i, v) in board.vias.iter().enumerate() {
        if take(v.net, v.locked, v.origin) {
            removed.vias.push(ViaId(id32(i)));
        }
    }
    let removed = removed.with_teardrops(board);
    let unmatched_patterns = set.map_or_else(Vec::new, |set| {
        set.unmatched(
            &board
                .nets
                .iter()
                .filter(|n| !n.name.is_empty())
                .map(|n| n.name.as_str())
                .collect::<Vec<_>>(),
        )
    });
    let report = RipupReport {
        tracks: removed.tracks.len(),
        arcs: removed.arcs.len(),
        vias: removed.vias.len(),
        nets: board
            .nets
            .iter()
            .zip(&touched)
            .filter(|(_, t)| **t)
            .map(|(n, _)| n.name.clone())
            .collect(),
        skipped_locked: skipped,
        unmatched_patterns,
        kept_pour_nets,
        named_pour_nets,
    };
    Ripup { board: removed.taken_from(board), removed, scope: scope.clone(), report }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::{BoardBuilder, mm, pt10};
    use crate::{IslandRemoval, LayerSet, PadConnection, Zone, ZoneFill};
    use ferroute_geom::Polygon;

    /// Nets A, B, USB_P, USB_N with one track + via each, plus a no-net track.
    fn sample() -> Board {
        let mut b = BoardBuilder::new(mm(50), mm(30), 2);
        for (i, name) in ["A", "B", "USB_P", "USB_N"].iter().enumerate() {
            let n = b.net(name);
            let y = i64::try_from(i).unwrap_or(0) * 40 + 20;
            b.track(pt10(10, y), pt10(100, y), 200_000, 0, n, Origin::Existing);
            b.via(pt10(100, y), 600_000, 300_000, n, Origin::Existing);
        }
        b.track(pt10(10, 300), pt10(100, 300), 200_000, 0, NetId::NONE, Origin::Existing);
        b.build()
    }

    fn names(b: &Board) -> Vec<&str> {
        b.tracks.iter().map(|t| b.nets[t.net.idx()].name.as_str()).collect()
    }

    #[test]
    fn all_removes_every_named_net_but_not_no_net_copper() {
        let b = sample();
        let r = ripup(&b, &RipupScope::All);
        assert_eq!((r.report.tracks, r.report.vias), (4, 4));
        assert_eq!(r.board.tracks.len(), 1);
        assert_eq!(r.board.tracks[0].net, NetId::NONE);
        assert!(r.board.vias.is_empty());
        assert_eq!(r.report.nets, ["A", "B", "USB_P", "USB_N"]);
        assert!(r.removed.check_invariants(&b, &r.scope).is_ok());
    }

    #[test]
    fn removed_copper_is_recorded_as_vacated_for_the_refill() {
        let b = sample();
        assert!(b.vacated.is_empty());
        let r = ripup(&b, &RipupScope::Nets(vec!["A".into()]));
        let a = b.tracks[0].net;
        assert_eq!(r.board.vacated.len(), 2, "one track and one via of A");
        assert!(r.board.vacated.iter().all(|v| v.net == a));
        assert_eq!(r.board.vacated[0].hull, b.tracks[0].hull());
        assert_eq!(r.board.vacated[1].layers, b.vias[0].layers);
    }

    #[test]
    fn nets_scope_uses_globs_and_keeps_the_rest() {
        let b = sample();
        let r = ripup(&b, &RipupScope::Nets(vec!["USB_*".into(), "A".into()]));
        assert_eq!(r.report.nets, ["A", "USB_P", "USB_N"]);
        assert_eq!(names(&r.board), ["B", ""]);
        assert_eq!(r.board.vias.len(), 1);
        assert_eq!(r.removed.tracks, [TrackId(0), TrackId(2), TrackId(3)]);
        // Case-sensitive like other net patterns.
        assert!(ripup(&b, &RipupScope::Nets(vec!["a".into()])).removed.is_empty());
    }

    #[test]
    fn locked_and_routed_items_are_kept_and_counted() {
        let mut b = sample();
        b.tracks[0].locked = true;
        b.vias[0].locked = true;
        b.tracks[1].origin = Origin::Routed;
        let r = ripup(&b, &RipupScope::All);
        assert_eq!(r.report.skipped_locked, 2);
        assert_eq!(r.board.tracks.len(), 3, "locked A, routed B and the no-net track stay");
        assert_eq!(r.board.vias.len(), 1);
        assert!(r.report.warnings().iter().any(|w| w.contains("locked")));
        let mut bad = r.removed.clone();
        bad.tracks.push(TrackId(0));
        assert!(bad.check_invariants(&b, &r.scope).unwrap_err().contains("locked"));
    }

    #[test]
    fn zones_pads_footprints_are_untouched() {
        let mut b = sample();
        b.zones.push(Zone {
            name: String::new(),
            net: NetId(1),
            layers: LayerSet::single(crate::LayerId(0)),
            outline: Polygon::default(),
            cutouts: Vec::new(),
            fills: vec![ZoneFill { layer: crate::LayerId(0), polys: vec![] }],
            clearance: 0,
            min_thickness: 0,
            priority: 0,
            pad_connection: PadConnection::Solid,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::default(),
            yields: false,
            fixed: false,
        });
        let r = ripup(&b, &RipupScope::All);
        assert_eq!(r.board.zones, b.zones);
        assert_eq!(r.board.pads, b.pads);
        assert_eq!(r.board.footprints, b.footprints);
    }

    #[test]
    fn unknown_pattern_is_reported_not_an_error() {
        let b = sample();
        let r = ripup(&b, &RipupScope::Nets(vec!["NOPE*".into(), "B".into()]));
        assert_eq!(r.report.unmatched_patterns, ["NOPE*"]);
        assert_eq!(r.report.tracks, 1);
        assert!(r.report.warnings()[0].contains("NOPE*"));
    }

    #[test]
    fn none_scope_changes_nothing_and_is_deterministic() {
        let b = sample();
        let r = ripup(&b, &RipupScope::None);
        assert_eq!(r.board.tracks, b.tracks);
        assert!(r.removed.is_empty());
        let s = RipupScope::Nets(vec!["USB_*".into()]);
        let (x, y) = (ripup(&b, &s), ripup(&b, &s));
        assert_eq!((x.removed, x.report, x.board.tracks), (y.removed, y.report, y.board.tracks));
    }

    #[test]
    fn removals_need_a_scope_that_selects_the_net() {
        let b = sample();
        let removed = RemovedItems { tracks: vec![TrackId(1)], ..RemovedItems::default() };
        assert!(removed.check_invariants(&b, &RipupScope::None).is_err());
        assert!(removed.check_invariants(&b, &RipupScope::Nets(vec!["A".into()])).is_err());
        assert!(removed.check_invariants(&b, &RipupScope::Nets(vec!["B".into()])).is_ok());
        let ghost = RemovedItems { vias: vec![ViaId(99)], ..RemovedItems::default() };
        assert!(ghost.check_invariants(&b, &RipupScope::All).is_err());
    }

    #[test]
    fn scope_from_patterns_splits_commas_and_all_wins() {
        assert_eq!(RipupScope::from_patterns::<&str>(false, &[]), Ok(RipupScope::None));
        assert_eq!(RipupScope::from_patterns(true, &["X"]), Ok(RipupScope::All));
        assert_eq!(
            RipupScope::from_patterns(false, &["USB_*, GND", " ", "A"]),
            Ok(RipupScope::Nets(vec!["USB_*".into(), "GND".into(), "A".into()]))
        );
        assert!(RipupScope::from_patterns(false, &["A", "!"]).is_err());
    }

    #[test]
    fn negated_patterns_rip_everything_else() {
        let b = sample();
        let scope = RipupScope::from_patterns(false, &["!USB_*"]).expect("valid");
        let r = ripup(&b, &scope);
        assert_eq!(r.report.nets, ["A", "B"]);
        assert!(r.report.unmatched_patterns.is_empty());
        let scope = RipupScope::from_patterns(false, &["USB_*", "!USB_N", "!NOPE"]).expect("valid");
        let r = ripup(&b, &scope);
        assert_eq!(r.report.nets, ["USB_P"]);
        assert_eq!(r.report.unmatched_patterns, ["!NOPE"]);
        assert!(r.report.warnings()[0].contains("excludes no net"));
        assert!(r.removed.check_invariants(&b, &r.scope).is_ok());
    }

    /// GND (zone + stitching via + track) and SIG (track).
    fn pour_board() -> Board {
        let mut b = BoardBuilder::new(mm(50), mm(30), 2);
        let (gnd, sig) = (b.net("GND"), b.net("SIG"));
        b.track(pt10(10, 20), pt10(100, 20), 200_000, 0, gnd, Origin::Existing);
        b.via(pt10(100, 20), 600_000, 300_000, gnd, Origin::Existing);
        b.track(pt10(10, 60), pt10(100, 60), 200_000, 0, sig, Origin::Existing);
        let mut b = b.build();
        b.zones.push(Zone {
            name: String::new(),
            net: gnd,
            layers: LayerSet::single(crate::LayerId(1)),
            outline: Polygon::default(),
            cutouts: Vec::new(),
            fills: vec![],
            clearance: 0,
            min_thickness: 0,
            priority: 0,
            pad_connection: PadConnection::Solid,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::default(),
            yields: false,
            fixed: false,
        });
        b
    }

    #[test]
    fn default_ripup_removes_pour_net_copper_but_keeps_the_pours() {
        let b = pour_board();
        let r = ripup(&b, &RipupScope::All);
        assert!(r.board.tracks.is_empty() && r.board.vias.is_empty());
        assert_eq!(r.report.nets, ["GND", "SIG"]);
        assert!(r.report.kept_pour_nets.is_empty());
        assert_eq!(r.board.zones, b.zones, "pours are never ripped");
        assert!(r.removed.check_invariants(&b, &r.scope).is_ok());
    }

    #[test]
    fn keep_policy_spares_pour_nets_on_all() {
        let b = pour_board();
        let r = ripup_with(&b, &RipupScope::All, PourNetPolicy::Keep);
        assert_eq!(names(&r.board), ["GND"]);
        assert_eq!(r.board.vias.len(), 1);
        assert_eq!(r.report.nets, ["SIG"]);
        assert_eq!(r.report.kept_pour_nets, ["GND"]);
        assert!(r.report.named_pour_nets.is_empty());
        assert!(r.report.warnings().iter().any(|w| w.contains("owns a copper pour")));
        assert!(r.removed.check_invariants(&b, &r.scope).is_ok());
    }

    #[test]
    fn rip_policy_removes_pour_nets_too() {
        let b = pour_board();
        let r = ripup_with(&b, &RipupScope::All, PourNetPolicy::Rip);
        assert!(r.board.tracks.is_empty() && r.board.vias.is_empty());
        assert!(r.report.kept_pour_nets.is_empty());
    }

    #[test]
    fn explicit_pour_net_pattern_is_kept_with_a_clear_warning() {
        let b = pour_board();
        let r = ripup_with(&b, &RipupScope::Nets(vec!["GND".into()]), PourNetPolicy::Keep);
        assert!(r.removed.is_empty());
        assert_eq!(r.report.named_pour_nets, ["GND"]);
        assert!(r.report.warnings().iter().any(|w| w.contains("--ripup-nets names pour net")));
    }
}
