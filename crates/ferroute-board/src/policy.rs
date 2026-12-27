// SPDX-License-Identifier: AGPL-3.0-only
//! Rule-level policy the router consumes: plane layers, per-net layer rules, net
//! criticality and "report, never silently violate" policy warnings.
//!
//! Nothing here changes routing by itself; consumers call the functions below.
//!
//! # Layer semantics
//! * A **plane layer** ([`plane_layers`]) is an inner copper layer (or an outer one KiCad
//!   declares `power`) on which the zones of exactly one net cover more than half of the
//!   board outline area (decided with exact integer
//!   areas; the reported coverage is an `f64`). Same-net zones on a layer are summed
//!   (overlaps are not subtracted; coverage is clamped to 1) and the zone *outline* is used,
//!   so antipads and unfilled zones do not matter.
//! * [`allowed_layers`] is the set of layers a net's *tracks* may use. Vias may always pass
//!   through plane layers. An explicit `layers = [..]` rule (globs on layer names, e.g.
//!   `["F.Cu", "In*.Cu"]`) is authoritative. Otherwise the set is every routable layer
//!   minus the planes of *other* nets whose policy is [`PlanePolicy::Forbid`]
//!   (`signals_on_gnd_plane` for ground planes, default `forbid`; `signals_on_power_plane`
//!   for power planes, default `cost`). A plane net may always use its own plane. If the
//!   policy would leave a net with no layer at all, the policy trim is dropped (a net is
//!   never made unroutable silently).
//! * [`layer_cost_factor`] multiplies the per-step cost on a layer: `1.0` normally,
//!   [`GND_PLANE_COST`] / [`POWER_PLANE_COST`] on another net's plane under
//!   [`PlanePolicy::Cost`] (an explicitly listed layer costs `1.0`), and infinity on a
//!   layer that is not allowed.
//!
//! # Criticality
//! [`criticality`] orders nets for routing, lowest tier first: 0 diff pairs (explicit or
//! auto), 1 clocks / high-speed (frequency >= 50 MHz, impedance target, match groups,
//! length / skew rules, `max_vias`, optional name hints), 2 wide current nets, 3 general,
//! 4 pour nets (stitched by plane vias). `priority = n` in a `[[net]]` rule overrides the tier.

use crate::autopair::{all_pairs, pair_candidates};
use crate::constraints::{HIGH_SPEED_HZ, current_width};
use crate::{Board, LayerId, LayerSet, NetId};
use ferroute_geom::Coord;
use serde::{Deserialize, Serialize};

/// Cost factor for tracks on another net's ground plane under [`PlanePolicy::Cost`].
pub const GND_PLANE_COST: f32 = 4.0;
/// Cost factor for tracks on another net's power plane under [`PlanePolicy::Cost`].
pub const POWER_PLANE_COST: f32 = 2.0;

/// What may route on another net's plane.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PlanePolicy {
    /// Tracks never use the plane layer (unless the net lists it in `layers`).
    Forbid,
    /// Allowed at a cost penalty.
    #[default]
    Cost,
    /// Allowed freely.
    Allow,
}

/// Per-class `diff_pair_width` / `diff_pair_gap` / `diff_pair_via_gap` from `.kicad_pro`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClassPairRules {
    /// Net-class name.
    pub class: String,
    pub width: Option<Coord>,
    pub gap: Option<Coord>,
    pub via_gap: Option<Coord>,
}

/// Board-level routing policy (`[routing]` keys of the rules file, plus project-file data).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RoutingPolicy {
    /// Discover `X+/X-`, `X_P/X_N`, `X_DP/X_DN`, `XP/XN` pairs (`auto_pairs`, default on).
    pub auto_pairs: bool,
    /// Signals on another net's ground plane (`signals_on_gnd_plane`, default forbid).
    pub gnd_plane: PlanePolicy,
    /// Signals on another net's power plane (`signals_on_power_plane`, default cost).
    pub power_plane: PlanePolicy,
    /// Treat `*CLK*`, `*MHz*`, `RMII_*`, `ETH_*`, USB `D±` as tier 1 (`name_hints`, default off).
    pub name_hints: bool,
    /// KiCad netclass pair defaults (read from the project file).
    pub class_pairs: Vec<ClassPairRules>,
    /// Layers of nets without their own `layers` rule (`--layers`); each net may still
    /// use every layer that holds one of its own pours, so plane drops stay reachable.
    #[serde(default)]
    pub signal_layers: Option<LayerSet>,
    /// Signals and their return traces (`[[loop]]`).
    #[serde(default)]
    pub loops: Vec<LoopRule>,
}

impl Default for RoutingPolicy {
    fn default() -> Self {
        Self {
            auto_pairs: true,
            gnd_plane: PlanePolicy::Forbid,
            power_plane: PlanePolicy::Cost,
            name_hints: false,
            class_pairs: Vec::new(),
            signal_layers: None,
            loops: Vec::new(),
        }
    }
}

/// Two traces that should enclose little area: a signal and its return (`[[loop]]`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct LoopRule {
    pub a: NetId,
    pub b: NetId,
    /// Price of a trace per mm of distance to the other, in thousandths of its length.
    pub weight_milli: u32,
    /// Largest area allowed (µm²), for the audit.
    pub max_area_um2: Option<u64>,
}

impl LoopRule {
    /// The other net of the loop `net` is in.
    #[must_use]
    pub fn partner(&self, net: NetId) -> Option<NetId> {
        match net {
            n if n == self.a => Some(self.b),
            n if n == self.b => Some(self.a),
            _ => None,
        }
    }

    /// Price of a trace per mm of distance to the other, as a fraction of its length.
    #[must_use]
    pub fn weight(&self) -> f64 {
        f64::from(self.weight_milli) / 1e3
    }
}

/// Ground or power.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum NetKind {
    Ground,
    Power,
}

/// A copper layer dominated by one net's pour.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlaneLayer {
    pub layer: LayerId,
    pub net: NetId,
    pub kind: NetKind,
    /// Fraction of the board outline area covered by the net's zones (reporting only).
    pub coverage: f64,
}

/// Last path component of a hierarchical net name, upper-cased.
fn base_upper(name: &str) -> String {
    name.rsplit('/').next().unwrap_or(name).to_ascii_uppercase()
}

fn tokens(up: &str) -> impl Iterator<Item = &str> {
    up.split(|c: char| !c.is_ascii_alphanumeric()).filter(|t| !t.is_empty())
}

/// Ground-like name: `GND*`, `AGND`/`DGND`/`PGND`/…, `VSS*`.
#[must_use]
pub fn is_ground_name(name: &str) -> bool {
    let up = base_upper(name);
    up.starts_with("GND") || up.starts_with("VSS") || (up.ends_with("GND") && up.len() <= 5)
}

/// Supply-like name: a `VCC*`, `VDD*` or `VBUS*` token, `+…V…`, or an `SW` (switch node) token.
#[must_use]
pub fn is_supply_name(name: &str) -> bool {
    let up = base_upper(name);
    (up.starts_with('+') && up.contains('V'))
        || tokens(&up).any(|t| {
            t.starts_with("VCC") || t.starts_with("VDD") || t.starts_with("VBUS") || t == "SW"
        })
}

/// Ground or power: by name, else the net with the most pads is taken as ground.
#[must_use]
pub fn net_kind(board: &Board, net: NetId) -> NetKind {
    let Some(n) = board.nets.get(net.idx()) else { return NetKind::Power };
    if is_ground_name(&n.name) {
        return NetKind::Ground;
    }
    if is_supply_name(&n.name) {
        return NetKind::Power;
    }
    let counts = pad_counts(board);
    let max = counts.iter().skip(1).copied().max().unwrap_or(0);
    if max > 0 && counts[net.idx()] == max { NetKind::Ground } else { NetKind::Power }
}

pub(crate) fn pad_counts(board: &Board) -> Vec<usize> {
    let mut v = vec![0usize; board.nets.len()];
    for p in &board.pads {
        if let Some(c) = v.get_mut(p.net.idx()) {
            *c += 1;
        }
    }
    v
}

fn board_area2(board: &Board) -> i128 {
    let o = &board.outline;
    o.outer.area2().abs() - o.holes.iter().map(|h| h.area2().abs()).sum::<i128>()
}

/// Copper layers on which the zones of one net cover more than half the board outline:
/// inner layers, and outer layers KiCad declares `power`.
#[must_use]
pub fn plane_layers(board: &Board) -> Vec<PlaneLayer> {
    let total = board_area2(board);
    if total <= 0 {
        return Vec::new();
    }
    let mut out = Vec::new();
    let n = board.layer_count();
    for l in 0..n {
        let layer = LayerId(l);
        // An outer layer carries the parts and their fan-out: its pour is refilled around
        // the routes, not a reference plane, unless KiCad declares it a `power` layer.
        let outer = l == 0 || l + 1 == n;
        if outer && board.copper_layers.get(usize::from(l)).is_none_or(|c| c.routable) {
            continue;
        }
        let mut nets: Vec<NetId> =
            board.zones.iter().filter(|z| z.layers.contains(layer)).map(|z| z.net).collect();
        nets.sort_unstable();
        nets.dedup();
        let mut best: Option<(NetId, i128)> = None;
        for net in nets.into_iter().filter(|n| n.0 != 0) {
            let area: i128 = board
                .zones
                .iter()
                .filter(|z| z.net == net && z.layers.contains(layer))
                .map(|z| z.outline.area2().abs())
                .sum();
            if best.is_none_or(|(_, a)| area > a) {
                best = Some((net, area));
            }
        }
        if let Some((net, area)) = best
            && area.min(total) * 2 > total
        {
            #[allow(clippy::cast_precision_loss)]
            let coverage = (area.min(total) as f64) / (total as f64);
            out.push(PlaneLayer { layer, net, kind: net_kind(board, net), coverage });
        }
    }
    out
}

/// Lets traces onto the outer layers that are declared `power` but carry no plane. KiCad
/// attaches no meaning to the type, and an outer layer holds parts and their fan-out. An
/// inner one stays closed: its pours may be drawn later.
pub fn open_bare_outer_layers(board: &mut Board) {
    let planes = plane_layers(board);
    let last = board.layer_count().saturating_sub(1);
    for l in [0, last] {
        if let Some(c) = board.copper_layers.get_mut(usize::from(l))
            && !planes.iter().any(|p| p.layer == LayerId(l))
        {
            c.routable = true;
        }
    }
}

fn routable_layers(board: &Board) -> LayerSet {
    board
        .copper_layers
        .iter()
        .enumerate()
        .filter(|(_, l)| l.routable)
        .fold(LayerSet::EMPTY, |s, (i, _)| s.with(LayerId(u8::try_from(i).unwrap_or(63))))
}

fn plane_policy(board: &Board, kind: NetKind) -> PlanePolicy {
    match kind {
        NetKind::Ground => board.policy.gnd_plane,
        NetKind::Power => board.policy.power_plane,
    }
}

/// Layers the tracks of `net` may use (see the module docs for the semantics).
#[must_use]
pub fn allowed_layers(board: &Board, net: NetId) -> LayerSet {
    let routable = routable_layers(board);
    if let Some(set) = board.nets.get(net.idx()).and_then(|n| n.constraints.layers) {
        return LayerSet(set.0 & routable.0);
    }
    let mut set = match board.policy.signal_layers {
        Some(sig) => {
            let own = board
                .zones
                .iter()
                .filter(|z| z.net == net)
                .fold(sig, |s, z| LayerSet(s.0 | z.layers.0));
            LayerSet(own.0 & routable.0)
        }
        None => routable,
    };
    for p in plane_layers(board) {
        if p.net != net && plane_policy(board, p.kind) == PlanePolicy::Forbid {
            set = LayerSet(set.0 & !LayerSet::single(p.layer).0);
        }
    }
    if set.is_empty() { routable } else { set }
}

/// Per-step cost multiplier of `net` on `layer`; infinity when the layer is not allowed.
#[must_use]
pub fn layer_cost_factor(board: &Board, net: NetId, layer: LayerId) -> f32 {
    if !allowed_layers(board, net).contains(layer) {
        return f32::INFINITY;
    }
    if board.nets.get(net.idx()).is_some_and(|n| n.constraints.layers.is_some()) {
        return 1.0;
    }
    for p in plane_layers(board) {
        if p.layer == layer && p.net != net && plane_policy(board, p.kind) == PlanePolicy::Cost {
            return match p.kind {
                NetKind::Ground => GND_PLANE_COST,
                NetKind::Power => POWER_PLANE_COST,
            };
        }
    }
    1.0
}

/// Routing tier of a net and why.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Criticality {
    /// 0 = route first … 4 = route last.
    pub tier: u8,
    pub reasons: Vec<String>,
}

/// Name-hint tag (`*CLK*`, `*MHz*`, `RMII_*`, `ETH_*`, `USB D±`) of a likely fast signal.
/// Supply and ground names never match.
#[must_use]
pub fn name_hint(name: &str) -> Option<&'static str> {
    if is_supply_name(name) || is_ground_name(name) {
        return None;
    }
    let up = base_upper(name);
    let dpm = ["D+", "D-", "DP", "DM"].iter().any(|s| up.ends_with(s));
    if up.contains("MHZ") {
        Some("*MHz*")
    } else if up.contains("CLK") {
        Some("*CLK*")
    } else if up.starts_with("RMII") {
        Some("RMII_*")
    } else if up.starts_with("ETH") {
        Some("ETH_*")
    } else if up.contains("USB") && dpm {
        Some("USB D±")
    } else {
        None
    }
}

/// Broad "probably high-speed" name test used for warnings (`ETH*`, `USB*`, `D+`/`D-`,
/// `RMII*`, `*CLK*`, `*MHz*`), excluding supply and ground names.
fn looks_high_speed(name: &str) -> Option<&'static str> {
    if is_supply_name(name) || is_ground_name(name) {
        return None;
    }
    if let Some(h) = name_hint(name) {
        return Some(h);
    }
    let up = base_upper(name);
    if up.starts_with("USB") {
        Some("USB*")
    } else if up.ends_with("D+") || up.ends_with("D-") {
        Some("D+/D-")
    } else {
        None
    }
}

/// Track width of the class the net had before `constraints::resolve` derived a wider one.
fn base_class_width(board: &Board, net: NetId) -> Coord {
    let c = board.rules.class_of(board, net);
    c.name
        .rsplit_once('/')
        .and_then(|(base, _)| board.rules.classes.iter().find(|k| k.name == base))
        .map_or(c.track_width, |k| k.track_width)
}

/// Criticality tier of `net` (see the module docs).
#[must_use]
pub fn criticality(board: &Board, net: NetId) -> Criticality {
    let mut reasons = Vec::new();
    let Some(n) = board.nets.get(net.idx()) else {
        return Criticality { tier: 3, reasons };
    };
    let c = &n.constraints;
    let mut tier = 3u8;
    if let Some(p) = all_pairs(board).find(|p| p.contains(net)) {
        tier = 0;
        reasons.push(format!("differential pair {}", p.name(board)));
    }
    let mut fast = Vec::new();
    if c.frequency_hz.is_some_and(|f| f >= HIGH_SPEED_HZ) {
        fast.push("frequency >= 50 MHz".to_owned());
    }
    if c.impedance_mohm.is_some() {
        fast.push("impedance target".to_owned());
    }
    if c.match_group.is_some()
        || board
            .match_groups
            .iter()
            .any(|g| !g.name.starts_with("diffpair:") && g.nets.contains(&net))
    {
        fast.push("length-match group".to_owned());
    }
    if c.length_min.is_some() || c.length_max.is_some() || c.skew_max.is_some() {
        fast.push("length/skew rule".to_owned());
    }
    if c.max_vias.is_some() {
        fast.push("max_vias".to_owned());
    }
    if board.policy.name_hints
        && let Some(h) = name_hint(&n.name)
    {
        fast.push(format!("name hint {h}"));
    }
    if !fast.is_empty() {
        tier = tier.min(1);
        reasons.extend(fast);
    }
    if c.max_current_ma.is_some() && current_width(board, net) > base_class_width(board, net) {
        tier = tier.min(2);
        reasons.push("current needs more than the class width".to_owned());
    }
    if tier == 3 && board.zones.iter().any(|z| z.net == net) {
        tier = 4;
        reasons.push("pour net (stitched by plane vias)".to_owned());
    }
    if let Some(p) = c.priority {
        reasons.push(format!("rules-file priority {p} (overrides tier {tier})"));
        tier = p;
    }
    if reasons.is_empty() {
        reasons.push("general net".to_owned());
    }
    Criticality { tier, reasons }
}

/// Net ids (excluding net 0) sorted by `(tier, id)`: the routing order of the rules.
#[must_use]
pub fn criticality_order(board: &Board) -> Vec<NetId> {
    let mut v: Vec<(u8, NetId)> =
        board.net_ids().skip(1).map(|n| (criticality(board, n).tier, n)).collect();
    v.sort_unstable();
    v.into_iter().map(|(_, n)| n).collect()
}

/// Notes for every net the name hints promoted (empty unless `name_hints` is on).
#[must_use]
pub fn name_hint_notes(board: &Board) -> Vec<String> {
    if !board.policy.name_hints {
        return Vec::new();
    }
    board
        .net_ids()
        .skip(1)
        .filter_map(|n| {
            let name = &board.nets[n.idx()].name;
            name_hint(name).map(|h| format!("net {name}: name hint {h} applied (tier 1)"))
        })
        .collect()
}

/// Policy warnings: probable-fast nets without `frequency_mhz`, supply nets at class width
/// without `max_current_a`, likely pairs left unpaired, nets with no allowed layer.
#[must_use]
pub fn policy_warnings(board: &Board) -> Vec<String> {
    let mut w = Vec::new();
    let counts = pad_counts(board);
    for net in board.net_ids().skip(1) {
        let n = &board.nets[net.idx()];
        if counts[net.idx()] < 2 {
            continue;
        }
        if n.constraints.frequency_hz.is_none()
            && let Some(h) = looks_high_speed(&n.name)
        {
            w.push(format!(
                "net {}: name matches {h} but no frequency_mhz is set (high-speed policy off)",
                n.name
            ));
        }
        if n.constraints.max_current_ma.is_none() && is_supply_name(&n.name) {
            w.push(format!(
                "net {}: supply-like net without max_current_a is routed at class width",
                n.name
            ));
        }
        if allowed_layers(board, net).is_empty() {
            w.push(format!("net {}: no allowed routing layer (check `layers`)", n.name));
        }
    }
    for c in pair_candidates(board) {
        if all_pairs(board).any(|p| p.contains(c.p) || p.contains(c.n)) {
            continue;
        }
        let name = |id: NetId| board.nets[id.idx()].name.as_str();
        let why = if !board.policy.auto_pairs {
            "auto_pairs is off"
        } else if counts[c.p.idx()] < 2 || counts[c.n.idx()] < 2 {
            "a member has fewer than two pads"
        } else {
            "the halves end on different parts"
        };
        w.push(format!(
            "nets {}/{} look like a differential pair but are not paired ({why})",
            name(c.p),
            name(c.n)
        ));
    }
    w
}

/// Auto-pair notes, name-hint notes and policy warnings, in that order.
#[must_use]
pub fn rule_notes(board: &Board) -> Vec<String> {
    let mut v = crate::autopair::auto_pair_notes(board);
    v.extend(name_hint_notes(board));
    v.extend(policy_warnings(board));
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::{BoardBuilder, mm};
    use crate::netrules::{NetRule, RoutingSpec, RuleSet};
    use crate::{IslandRemoval, PadConnection, Zone};
    use ferroute_geom::{Point, Polygon, Rect};

    fn zone(net: NetId, layer: u8, w: i64, h: i64) -> Zone {
        Zone {
            net,
            layers: LayerSet::single(LayerId(layer)),
            outline: Polygon::from_rect(Rect::new(Point::ORIGIN, Point::new(mm(w), mm(h)))),
            cutouts: Vec::new(),
            fills: vec![],
            clearance: 200_000,
            min_thickness: 200_000,
            priority: 0,
            pad_connection: PadConnection::ThermalRelief,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::Always,
            yields: false,
            fixed: false,
        }
    }

    /// 40x20 4-layer board: In1 = GND plane, In2 = +3V3 plane, F/B signal.
    fn planes() -> (Board, NetId, NetId, NetId) {
        let mut b = BoardBuilder::new(mm(40), mm(20), 4);
        let gnd = b.net("GND");
        let v33 = b.net("+3V3");
        let sig = b.net("SIG");
        b.smd2("R1", Point::new(mm(5), mm(5)), 0.0, sig, gnd);
        b.smd2("R2", Point::new(mm(15), mm(5)), 0.0, sig, v33);
        let mut board = b.build();
        board.zones.push(zone(gnd, 1, 40, 20));
        board.zones.push(zone(v33, 2, 40, 20));
        (board, gnd, v33, sig)
    }

    #[test]
    fn plane_detection_needs_more_than_half_of_one_net() {
        let (mut board, gnd, v33, _) = planes();
        let p = plane_layers(&board);
        assert_eq!(p.len(), 2);
        assert_eq!((p[0].layer, p[0].net, p[0].kind), (LayerId(1), gnd, NetKind::Ground));
        assert_eq!((p[1].layer, p[1].net, p[1].kind), (LayerId(2), v33, NetKind::Power));
        assert!((p[0].coverage - 1.0).abs() < 1e-12);
        // Exactly half is not "more than half"; a second same-net zone tips it over.
        board.zones[1] = zone(v33, 2, 20, 20);
        assert_eq!(plane_layers(&board).len(), 1);
        board.zones.push(zone(v33, 2, 5, 20));
        let p = plane_layers(&board);
        assert_eq!(p.len(), 2);
        assert!((p[1].coverage - 0.625).abs() < 1e-12);
        // Two nets with ~50 % each on one layer: no plane.
        board.zones.retain(|z| !z.layers.contains(LayerId(2)));
        board.zones.push(zone(v33, 2, 20, 20));
        board.zones.push(zone(gnd, 2, 20, 20));
        assert_eq!(plane_layers(&board).len(), 1);
    }

    /// Field audit: the F.Cu/B.Cu GND pours of a 4-layer board covered more than half of
    /// it and counted as GND planes, so `signals_on_gnd_plane = "forbid"` forbade the outer
    /// layers. An outer layer is a plane only when KiCad declares it a `power` layer.
    #[test]
    fn outer_pours_are_not_planes_unless_the_layer_is_power() {
        let (mut board, gnd, _, _) = planes();
        board.zones.push(zone(gnd, 0, 40, 20));
        board.zones.push(zone(gnd, 3, 40, 20));
        let layers: Vec<LayerId> = plane_layers(&board).iter().map(|p| p.layer).collect();
        assert_eq!(layers, vec![LayerId(1), LayerId(2)]);
        board.copper_layers[3].routable = false; // `(31 "B.Cu" power)`
        let layers: Vec<LayerId> = plane_layers(&board).iter().map(|p| p.layer).collect();
        assert_eq!(layers, vec![LayerId(1), LayerId(2), LayerId(3)]);
    }

    /// `complex_hierarchy` of KiCad's demos: `(0 "F.Cu" power)` with traces and no pour.
    #[test]
    fn an_outer_power_layer_without_a_plane_takes_traces() {
        let (mut board, gnd, _, sig) = planes();
        for l in [0, 1, 3] {
            board.copper_layers[l].routable = false;
        }
        board.zones.push(zone(gnd, 3, 40, 20));
        open_bare_outer_layers(&mut board);
        let routable: Vec<bool> = board.copper_layers.iter().map(|c| c.routable).collect();
        assert_eq!(routable, [true, false, true, false]);
        assert!(allowed_layers(&board, sig).contains(LayerId(0)));
    }

    #[test]
    fn net_kind_by_name_then_pad_count() {
        let (board, gnd, v33, sig) = planes();
        assert_eq!(net_kind(&board, gnd), NetKind::Ground);
        assert_eq!(net_kind(&board, v33), NetKind::Power);
        // SIG has the most pads (2 vs 1/1) and no telling name: ground by pad count.
        assert_eq!(net_kind(&board, sig), NetKind::Ground);
        for n in ["GND", "AGND", "DGND", "PGND", "GNDA", "VSS", "VSSA", "/sheet/GND"] {
            assert!(is_ground_name(n), "{n}");
        }
        for n in ["VCC", "SIGNAL", "ANGND_X"] {
            assert!(!is_ground_name(n), "{n}");
        }
    }

    #[test]
    fn default_policy_forbids_gnd_plane_and_costs_power_plane() {
        let (board, gnd, v33, sig) = planes();
        let a = allowed_layers(&board, sig);
        assert!(a.contains(LayerId(0)) && a.contains(LayerId(3)));
        assert!(!a.contains(LayerId(1)), "GND plane forbidden for signals");
        assert!(a.contains(LayerId(2)), "power plane only costs");
        assert_eq!(layer_cost_factor(&board, sig, LayerId(1)), f32::INFINITY);
        assert_eq!(layer_cost_factor(&board, sig, LayerId(2)), POWER_PLANE_COST);
        assert_eq!(layer_cost_factor(&board, sig, LayerId(0)), 1.0);
        // Plane nets own their plane.
        assert!(allowed_layers(&board, gnd).contains(LayerId(1)));
        assert_eq!(layer_cost_factor(&board, gnd, LayerId(1)), 1.0);
        assert_eq!(layer_cost_factor(&board, v33, LayerId(2)), 1.0);
        // The GND net on the power plane pays the power-plane factor.
        assert_eq!(layer_cost_factor(&board, gnd, LayerId(2)), POWER_PLANE_COST);
    }

    #[test]
    fn policy_variants_and_explicit_layers() {
        let (mut board, _, _, sig) = planes();
        board.policy.gnd_plane = PlanePolicy::Cost;
        board.policy.power_plane = PlanePolicy::Forbid;
        assert_eq!(layer_cost_factor(&board, sig, LayerId(1)), GND_PLANE_COST);
        assert!(!allowed_layers(&board, sig).contains(LayerId(2)));
        board.policy.power_plane = PlanePolicy::Allow;
        assert_eq!(layer_cost_factor(&board, sig, LayerId(2)), 1.0);
        // Explicit list is authoritative, including plane layers, and costs 1.
        board.policy.gnd_plane = PlanePolicy::Forbid;
        board.nets[sig.idx()].constraints.layers = Some(LayerSet::single(LayerId(1)));
        assert_eq!(allowed_layers(&board, sig), LayerSet::single(LayerId(1)));
        assert_eq!(layer_cost_factor(&board, sig, LayerId(1)), 1.0);
        assert_eq!(layer_cost_factor(&board, sig, LayerId(0)), f32::INFINITY);
        // Non-routable layers are never allowed.
        board.copper_layers[1].routable = false;
        assert!(allowed_layers(&board, sig).is_empty());
        assert!(policy_warnings(&board).iter().any(|w| w.contains("no allowed routing layer")));
    }

    #[test]
    fn signal_layers_keep_each_net_its_own_pour_layers() {
        let (mut board, gnd, v33, sig) = planes();
        // A small pour of SIG on the power layer: SIG may drop into it.
        board.zones.push(zone(sig, 2, 4, 4));
        let outer = LayerSet::single(LayerId(0)).with(LayerId(3));
        board.policy.signal_layers = Some(outer);
        assert_eq!(allowed_layers(&board, gnd), outer.with(LayerId(1)));
        assert_eq!(allowed_layers(&board, v33), outer.with(LayerId(2)));
        assert_eq!(allowed_layers(&board, sig), outer.with(LayerId(2)));
        assert_eq!(layer_cost_factor(&board, gnd, LayerId(2)), f32::INFINITY);
        // An explicit per-net list still wins.
        board.nets[gnd.idx()].constraints.layers = Some(LayerSet::single(LayerId(0)));
        assert_eq!(allowed_layers(&board, gnd), LayerSet::single(LayerId(0)));
    }

    #[test]
    fn policy_trim_never_leaves_a_net_with_no_layer() {
        let mut b = BoardBuilder::new(mm(10), mm(10), 2);
        let g = b.net("GND");
        let s = b.net("S");
        let mut board = b.build();
        board.zones.push(zone(g, 0, 10, 10));
        board.zones.push(zone(g, 1, 10, 10));
        assert_eq!(allowed_layers(&board, s), LayerSet::all(2));
    }

    #[test]
    fn rules_file_sets_layers_policy_and_priority() {
        let (mut board, _, _, sig) = planes();
        let rs = RuleSet {
            routing: Some(RoutingSpec {
                signals_on_gnd_plane: Some(PlanePolicy::Allow),
                signals_on_power_plane: Some(PlanePolicy::Forbid),
                auto_pairs: Some(false),
                name_hints: Some(true),
                ..RoutingSpec::default()
            }),
            rules: vec![
                NetRule {
                    nets: vec!["SIG".into()],
                    layers: Some(vec!["F.Cu".into(), "B.Cu".into()]),
                    priority: Some(1),
                    ..NetRule::default()
                },
                NetRule {
                    nets: vec!["+3V3".into()],
                    layers: Some(vec!["Nope.Cu".into()]),
                    ..NetRule::default()
                },
            ],
            ..RuleSet::default()
        };
        let w = rs.apply(&mut board).unwrap();
        assert_eq!(w, ["rule 1: layers matched no copper layer (ignored)"]);
        assert_eq!(allowed_layers(&board, sig), LayerSet::single(LayerId(0)).with(LayerId(3)));
        assert_eq!(criticality(&board, sig).tier, 1);
        assert!(!board.policy.auto_pairs && board.policy.name_hints);
        assert_eq!(board.policy.gnd_plane, PlanePolicy::Allow);
        let empty = RuleSet {
            rules: vec![NetRule {
                nets: vec!["*".into()],
                layers: Some(vec![]),
                ..NetRule::default()
            }],
            ..RuleSet::default()
        };
        assert!(empty.apply(&mut board).is_err());
        let toml = "[routing]\nsignals_on_gnd_plane = \"cost\"\nauto_pairs = false\n[[net]]\nnets=[\"A\"]\nlayers=[\"F.Cu\"]\npriority=2\n";
        let parsed: RuleSet = toml::from_str(toml).unwrap();
        assert_eq!(parsed.rules[0].priority, Some(2));
        assert_eq!(parsed.routing.unwrap().signals_on_gnd_plane, Some(PlanePolicy::Cost));
    }

    /// 2-pad nets on a 2-layer board for criticality tests: every net has one pad on
    /// connector JA and one on JB, so same-stem nets run between the same parts.
    fn nets(names: &[&str]) -> Board {
        let mut b = BoardBuilder::new(mm(60), mm(40), 2);
        let ids: Vec<NetId> = names.iter().map(|n| b.net(n)).collect();
        b.header("JA", Point::new(mm(5), mm(5)), 0.0, &ids);
        b.header("JB", Point::new(mm(40), mm(5)), 0.0, &ids);
        b.build()
    }

    #[test]
    fn criticality_tiers() {
        let mut b = nets(&["D+", "D-", "CLKX", "VBAT", "SIG", "GND", "FAST", "LIM"]);
        let id = |b: &Board, n: &str| b.net_by_name(n).unwrap();
        crate::autopair::resolve_auto_pairs(&mut b);
        let (clk, vbat, sig, gnd, fast, lim) = (
            id(&b, "CLKX"),
            id(&b, "VBAT"),
            id(&b, "SIG"),
            id(&b, "GND"),
            id(&b, "FAST"),
            id(&b, "LIM"),
        );
        b.nets[clk.idx()].constraints.frequency_hz = Some(100_000_000);
        b.nets[fast.idx()].constraints.impedance_mohm = Some(50_000);
        b.nets[lim.idx()].constraints.max_vias = Some(2);
        b.nets[vbat.idx()].constraints.max_current_ma = Some(3000);
        b.zones.push(zone(gnd, 1, 60, 40));
        let t = |b: &Board, n| criticality(b, n).tier;
        assert_eq!(t(&b, id(&b, "D+")), 0);
        assert_eq!(t(&b, id(&b, "D-")), 0);
        assert_eq!((t(&b, clk), t(&b, fast), t(&b, lim)), (1, 1, 1));
        assert_eq!(t(&b, vbat), 2);
        assert_eq!(t(&b, sig), 3);
        assert_eq!(t(&b, gnd), 4);
        assert!(criticality(&b, id(&b, "D+")).reasons[0].contains("D+/D-"));
        // Explicit priority overrides.
        b.nets[gnd.idx()].constraints.priority = Some(0);
        assert_eq!(t(&b, gnd), 0);
        assert!(criticality(&b, gnd).reasons.iter().any(|r| r.contains("priority 0")));
        // Order: tier then id.
        let order = criticality_order(&b);
        assert_eq!(order.last(), Some(&sig));
    }

    #[test]
    fn wide_current_tier_survives_derived_classes() {
        let mut b = nets(&["VBAT"]);
        let v = b.net_by_name("VBAT").unwrap();
        b.nets[v.idx()].constraints.max_current_ma = Some(3000);
        assert_eq!(criticality(&b, v).tier, 2);
        crate::constraints::resolve(&mut b);
        assert_eq!(criticality(&b, v).tier, 2, "derived class width must not hide the rule");
        // A current the class width already carries stays general.
        let mut c = nets(&["V2"]);
        let v2 = c.net_by_name("V2").unwrap();
        c.nets[v2.idx()].constraints.max_current_ma = Some(10);
        assert_eq!(criticality(&c, v2).tier, 3);
    }

    #[test]
    fn name_hints_are_opt_in_and_reported() {
        let mut b =
            nets(&["ETH_TXD0", "ETH_VDDA_1.8", "RMII_REF_CLK", "USB_D+", "SIGNAL", "OSC_8MHz"]);
        let eth = b.net_by_name("ETH_TXD0").unwrap();
        assert_eq!(criticality(&b, eth).tier, 3);
        assert!(name_hint_notes(&b).is_empty());
        b.policy.name_hints = true;
        b.policy.auto_pairs = false;
        assert_eq!(criticality(&b, eth).tier, 1);
        assert_eq!(criticality(&b, b.net_by_name("ETH_VDDA_1.8").unwrap()).tier, 3);
        assert_eq!(criticality(&b, b.net_by_name("USB_D+").unwrap()).tier, 1);
        assert_eq!(criticality(&b, b.net_by_name("SIGNAL").unwrap()).tier, 3);
        let notes = name_hint_notes(&b);
        assert_eq!(notes.len(), 4, "{notes:?}");
        assert!(notes.iter().any(|n| n.contains("RMII_REF_CLK") && n.contains("*CLK*")));
        assert!(notes.iter().any(|n| n.contains("OSC_8MHz") && n.contains("*MHz*")));
    }

    #[test]
    fn policy_warnings_cover_speed_supply_and_pairs() {
        let mut b =
            nets(&["ETH_TXD0", "ETH_VDDA_1.8", "VBUS", "+5V", "SW_NODE", "SWDIO", "X+", "X-"]);
        b.policy.auto_pairs = false;
        let w = policy_warnings(&b);
        let has = |s: &str| w.iter().any(|x| x.contains(s));
        assert!(has("net ETH_TXD0: name matches ETH_* but no frequency_mhz"), "{w:?}");
        assert!(!has("net ETH_VDDA_1.8: name matches"), "supply is not high-speed");
        for s in [
            "net VBUS: supply-like",
            "net +5V: supply-like",
            "net SW_NODE: supply-like",
            "net ETH_VDDA_1.8: supply-like",
        ] {
            assert!(has(s), "{s}: {w:?}");
        }
        assert!(!has("net SWDIO: supply"), "SWDIO is a signal");
        assert!(has("X+/X- look like a differential pair but are not paired (auto_pairs is off)"));
        // With a frequency / current rule or a discovered pair the warnings go away.
        let id = |n: &str| b.net_by_name(n).unwrap();
        let (eth, vbus) = (id("ETH_TXD0"), id("VBUS"));
        b.nets[eth.idx()].constraints.frequency_hz = Some(50_000_000);
        b.nets[vbus.idx()].constraints.max_current_ma = Some(500);
        b.policy.auto_pairs = true;
        crate::autopair::resolve_auto_pairs(&mut b);
        let w = policy_warnings(&b);
        assert!(
            !w.iter()
                .any(|x| x.contains("net ETH_TXD0") || x.contains("net VBUS") || x.contains("X+"))
        );
        assert!(rule_notes(&b).iter().any(|n| n.starts_with("auto pair X+/X-")));
    }
}
