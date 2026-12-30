// SPDX-License-Identifier: AGPL-3.0-only
//! Custom rules about how pads join pours: `zone_connection`, `min_resolved_spokes`,
//! `thermal_relief_gap` and `thermal_spoke_width`.
//!
//! As in KiCad 10 (`DRC_ENGINE::EvalRules`), the last matching rule wins, a pad's own setting
//! comes before the rules, and the footprint's and the zone's come after them.

use crate::custom::{Cond, CustomRule, ItemCtx, ItemType, LayerFilter, Severity, Tri};
use crate::{Board, LayerId, PadConnection, PadId, ThermalSpec, Zone};
use ferroute_geom::Coord;
use serde::{Deserialize, Serialize};

/// What a rule asks of a pad in a pour.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PourLimits {
    pub connection: Option<PadConnection>,
    /// Least number of spokes.
    pub spokes: Option<u32>,
    pub gap: Option<Coord>,
    pub bridge_width: Option<Coord>,
}

/// One rule of the `.kicad_dru` about pads in pours.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PourRule {
    pub limits: PourLimits,
    /// Its name, condition, layer and severity.
    pub when: CustomRule,
}

impl PourRule {
    #[must_use]
    pub const fn new(
        name: String,
        condition: Cond,
        layer: Option<LayerFilter>,
        severity: Severity,
        limits: PourLimits,
    ) -> Self {
        let when = CustomRule { name, condition, layer, constraints: Vec::new(), severity };
        Self { limits, when }
    }
}

impl Board {
    /// What the last rules that certainly hold for `pad` in `zone` on `layer` ask for. (One
    /// that only may hold decides nothing: neither answer is the safe one.)
    fn pour_limits(&self, zone: &Zone, pad: PadId, layer: LayerId) -> PourLimits {
        let mut out = PourLimits::default();
        if self.rules.pours.is_empty() || zone.fixed {
            return out;
        }
        let p = self.pad(pad);
        let hull = self.pad_hull(pad);
        let a = ItemCtx::new(p.net, ItemType::Pad).in_footprint(p.footprint).shaped(&hull);
        let a = a.on(layer);
        let b = ItemCtx { within: zone.outline.bbox(), ..ItemCtx::new(zone.net, ItemType::Zone) };
        let b = b.named(&zone.name).on(layer);
        for r in &self.rules.pours {
            if r.when.matches(self, &a, Some(&b)) == Tri::True {
                let l = r.limits;
                out.connection = l.connection.or(out.connection);
                out.gap = l.gap.or(out.gap);
                out.bridge_width = l.bridge_width.or(out.bridge_width);
                if l.spokes.is_some() {
                    out.spokes = l.spokes.filter(|_| !r.when.severity.is_suppressed()).or(Some(0));
                }
            }
        }
        out
    }

    /// Spokes that `pad`'s relief in `zone` on `layer` needs; 0 where nothing checks it.
    #[must_use]
    pub fn min_spokes(&self, zone: &Zone, pad: PadId, layer: LayerId) -> u32 {
        self.pour_limits(zone, pad, layer).spokes.unwrap_or(self.rules.min_resolved_spokes)
    }
}

impl Zone {
    /// Connection, gap and spoke width of `pad` in this zone on `layer`: the pad's own, then
    /// those of the rules, the footprint and the zone. Drawn copper (`fixed`) heeds none.
    #[must_use]
    pub fn thermal_for(&self, board: &Board, pad: PadId, layer: LayerId) -> ThermalSpec {
        let p = board.pad(pad);
        let fp = &board.footprints[p.footprint.idx()];
        let rule = board.pour_limits(self, pad, layer);
        ThermalSpec {
            connection: p
                .zone_connect
                .or(rule.connection)
                .or(fp.zone_connect)
                .filter(|_| !self.fixed)
                .unwrap_or(self.pad_connection)
                .for_pad(p.drill.is_some()),
            gap: p.thermal_gap.or(rule.gap).or(fp.thermal_gap).unwrap_or(self.thermal_gap),
            bridge_width: p
                .thermal_bridge_width
                .or(rule.bridge_width)
                .or(fp.thermal_bridge_width)
                .unwrap_or(self.thermal_bridge_width),
        }
    }

    /// `true` when `pad` (of the zone's net) joins this zone's fill on `layer`.
    #[must_use]
    pub fn joins_pad(&self, board: &Board, pad: PadId, layer: LayerId) -> bool {
        self.thermal_for(board, pad, layer).connection != PadConnection::None
    }
}
