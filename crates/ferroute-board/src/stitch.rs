// SPDX-License-Identifier: AGPL-3.0-only
//! Via current capacity and stitching-via requirements for pour (plane) nets.
//!
//! Assumptions (documented in every [`PourViaReq`]):
//! * The via barrel is a hollow copper tube of drill `d` and plating `t`; its conducting
//!   cross-section is the mean-circumference annulus `A = pi (d + t) t`.
//! * That area is fed to the same current-vs-area law as traces: IPC-2221
//!   (`I = k dT^0.44 A^0.725`, internal `k` = 0.024, conservative), IPC-2152 (the fit in
//!   [`crate::electrical::current`], unverified, +-15 %) or the smaller of both for
//!   `Max`. Plating defaults to 25 um and the temperature rise to 10 C. Heat sinking into
//!   the planes is not credited (conservative).
//! * A net's `max_current_a` is split over its pads in proportion to the pad count of
//!   each footprint (net-level rule; per-pad currents are not modelled). A pad needs plane
//!   vias only when it has no copper on any layer of the net's zones (through-hole pads
//!   already reach the plane with their barrel), and at least one via per such pad.

use crate::constraints::DEFAULT_DELTA_T_C;
use crate::electrical::{CurrentModel, current_for_area_2152, current_for_area_2221};
use crate::{Board, FootprintId, LayerSet, NetId, PadId};
use ferroute_geom::Coord;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Default via-barrel plating thickness (25 um, IPC class 2 average).
pub const DEFAULT_VIA_PLATING: Coord = 25_000;

const NM2_PER_MIL2: f64 = 25_400.0 * 25_400.0;

/// Barrel cross-section (mil^2) `pi (d + t) t`.
#[must_use]
pub fn via_barrel_area_mil2(drill: Coord, plating: Coord) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let (d, t) = (drill as f64, plating as f64);
    core::f64::consts::PI * (d + t) * t / NM2_PER_MIL2
}

/// Current (A) one via carries at a `delta_t_c` rise, or `None` for degenerate geometry.
#[must_use]
pub fn via_current_capacity_a(
    drill: Coord,
    plating: Coord,
    delta_t_c: f64,
    model: CurrentModel,
) -> Option<f64> {
    if drill <= 0 || plating <= 0 {
        return None;
    }
    let area = via_barrel_area_mil2(drill, plating);
    let c2221 = current_for_area_2221(area, delta_t_c, false);
    let c2152 = current_for_area_2152(area, delta_t_c);
    match model {
        CurrentModel::Ipc2221 => c2221,
        CurrentModel::Ipc2152 => c2152,
        CurrentModel::Max => c2221.zip(c2152).map(|(a, b)| a.min(b)),
    }
}

/// Number of identical vias (>= 1) needed to carry `current_a`. `0` for a non-positive or
/// non-finite current, `u32::MAX` when the via geometry cannot carry current at all.
#[must_use]
pub fn min_vias_for_current(
    current_a: f64,
    drill: Coord,
    plating: Coord,
    delta_t_c: f64,
    model: CurrentModel,
) -> u32 {
    if !(current_a.is_finite() && current_a > 0.0) {
        return 0;
    }
    let Some(cap) = via_current_capacity_a(drill, plating, delta_t_c, model) else {
        return u32::MAX;
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = (current_a / cap - 1e-9).ceil().max(1.0) as u32;
    n
}

/// Stitching vias a pour net needs at one footprint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PourViaReq {
    pub net: NetId,
    pub footprint: FootprintId,
    /// The footprint's pads of this net that lack copper on the pour layers.
    pub pads: Vec<PadId>,
    /// This footprint's share of the net current (A).
    pub current_a: f64,
    /// Vias required for the whole footprint (>= number of `pads`).
    pub required: u32,
    pub assumptions: String,
}

/// Requirements for every pour net that has `max_current_a`, per footprint, in net then
/// footprint order. Via size is the net class's drill; plating and temperature rise are the
/// defaults.
#[must_use]
pub fn pour_via_requirements(board: &Board) -> Vec<PourViaReq> {
    let by_net = board.pads_by_net();
    let mut out = Vec::new();
    for net in board.net_ids().skip(1) {
        let Some(c) = board.nets.get(net.idx()).map(|n| &n.constraints) else { continue };
        let Some(ma) = c.max_current_ma else { continue };
        let pour = board
            .zones
            .iter()
            .filter(|z| z.net == net)
            .fold(LayerSet::EMPTY, |s, z| LayerSet(s.0 | z.layers.0));
        if pour.is_empty() {
            continue;
        }
        let pads = &by_net[net.idx()];
        if pads.is_empty() {
            continue;
        }
        let drill = board.rules.class_of(board, net).via_drill;
        let total = f64::from(ma) / 1000.0;
        let mut groups: BTreeMap<FootprintId, (usize, Vec<PadId>)> = BTreeMap::new();
        for &id in pads {
            let pad = board.pad(id);
            let g = groups.entry(pad.footprint).or_default();
            g.0 += 1;
            if !pad.layers.intersects(pour) {
                g.1.push(id);
            }
        }
        for (footprint, (n_pads, needs)) in groups {
            if needs.is_empty() {
                continue;
            }
            #[allow(clippy::cast_precision_loss)]
            let current_a = total * n_pads as f64 / pads.len() as f64;
            let by_current = min_vias_for_current(
                current_a,
                drill,
                DEFAULT_VIA_PLATING,
                DEFAULT_DELTA_T_C,
                c.current_model,
            );
            let required = by_current.max(u32::try_from(needs.len()).unwrap_or(u32::MAX));
            out.push(PourViaReq {
                net,
                footprint,
                pads: needs,
                current_a,
                required,
                assumptions: format!(
                    "{drill} nm drill, {DEFAULT_VIA_PLATING} nm plating, dT {DEFAULT_DELTA_T_C} C, \
                     {:?}; net current split by pad count over {} pads; heat sinking not credited",
                    c.current_model,
                    pads.len()
                ),
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Zone;
    use crate::builder::{BoardBuilder, mm};
    use crate::{IslandRemoval, PadConnection};
    use ferroute_geom::{Point, Polygon, Rect};

    #[test]
    fn barrel_area_matches_hand_calculation() {
        // 0.3 mm drill, 25 um plating: pi * 0.325 mm * 0.025 mm = 0.025525 mm^2 = 39.57 mil^2.
        let a = via_barrel_area_mil2(300_000, 25_000);
        assert!((a - 39.57).abs() < 0.05, "{a}");
    }

    #[test]
    fn capacity_models_and_ordering() {
        let c21 = via_current_capacity_a(300_000, 25_000, 10.0, CurrentModel::Ipc2221).unwrap();
        let c52 = via_current_capacity_a(300_000, 25_000, 10.0, CurrentModel::Ipc2152).unwrap();
        let cmx = via_current_capacity_a(300_000, 25_000, 10.0, CurrentModel::Max).unwrap();
        // IPC-2221 internal: 0.024 * 10^0.44 * 39.57^0.725 ~ 0.95 A.
        assert!((c21 - 0.95).abs() < 0.05, "{c21}");
        assert!(c52 > 0.5 && c52 < 3.0, "{c52}");
        assert!((cmx - c21.min(c52)).abs() < 1e-12);
        // Bigger drill or thicker plating carries more.
        assert!(
            via_current_capacity_a(500_000, 25_000, 10.0, CurrentModel::Ipc2221).unwrap() > c21
        );
        assert!(
            via_current_capacity_a(300_000, 35_000, 10.0, CurrentModel::Ipc2221).unwrap() > c21
        );
    }

    #[test]
    fn via_count_rounds_up_and_handles_edges() {
        let cap = via_current_capacity_a(300_000, 25_000, 10.0, CurrentModel::Ipc2221).unwrap();
        let n = |i: f64| min_vias_for_current(i, 300_000, 25_000, 10.0, CurrentModel::Ipc2221);
        assert_eq!(n(0.0), 0);
        assert_eq!(n(f64::NAN), 0);
        assert_eq!(n(cap * 0.1), 1);
        assert_eq!(n(cap), 1);
        assert_eq!(n(cap * 1.01), 2);
        assert_eq!(n(cap * 3.5), 4);
        assert_eq!(min_vias_for_current(1.0, 0, 25_000, 10.0, CurrentModel::Ipc2221), u32::MAX);
    }

    fn pour_board() -> (Board, NetId) {
        let mut b = BoardBuilder::new(mm(40), mm(30), 4);
        let v = b.net("VCC");
        let g = b.net("GND");
        b.smd2("R1", Point::new(mm(10), mm(10)), 0.0, v, g);
        b.smd2("R2", Point::new(mm(20), mm(10)), 0.0, v, g);
        b.header("J1", Point::new(mm(30), mm(5)), 0.0, &[v, g]);
        let mut board = b.build();
        board.zones.push(Zone {
            name: String::new(),
            net: v,
            layers: LayerSet::single(crate::LayerId(1)),
            outline: Polygon::from_rect(Rect::new(Point::ORIGIN, Point::new(mm(40), mm(30)))),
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
        });
        (board, v)
    }

    #[test]
    fn pour_requirements_split_current_per_footprint_and_skip_tht() {
        let (mut board, v) = pour_board();
        assert!(pour_via_requirements(&board).is_empty(), "no current rule, no requirement");
        board.nets[v.idx()].constraints.max_current_ma = Some(6000);
        let reqs = pour_via_requirements(&board);
        // R1 and R2 are SMD (front only) and need vias; J1 is through-hole and does not.
        assert_eq!(reqs.len(), 2);
        assert!(reqs.iter().all(|r| r.net == v && r.pads.len() == 1));
        // 6 A over 3 VCC pads = 2 A per pad footprint -> ceil(2 / 0.95) = 3 vias.
        assert!((reqs[0].current_a - 2.0).abs() < 1e-9);
        assert_eq!(reqs[0].required, 3);
        assert!(reqs[0].assumptions.contains("25000 nm plating"));
        // A tiny current still needs one via per transitioning pad.
        board.nets[v.idx()].constraints.max_current_ma = Some(10);
        assert!(pour_via_requirements(&board).iter().all(|r| r.required == 1));
    }
}
