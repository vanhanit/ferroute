// SPDX-License-Identifier: AGPL-3.0-only
//! Which nets are ground and which are supplies: by the pin types the schematic gave the
//! pads where the board file has them, else by name.

use crate::policy::NetKind;
use crate::{Board, NetId};
use serde::{Deserialize, Serialize};

/// What a pad's pin does (KiCad `pintype`); passive pins say nothing.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PinKind {
    Ground,
    /// Supply input or output.
    Power,
    /// Input, output or both.
    Signal,
}

impl PinKind {
    /// From KiCad's `(pintype ..)` and `(pinfunction ..)`.
    #[must_use]
    pub fn of(pin_type: &str, function: &str) -> Option<Self> {
        // `power_in+no_connect` carries a second word.
        match pin_type.split('+').next().unwrap_or("") {
            "power_in" | "power_out" if is_ground_name(function) => Some(Self::Ground),
            "power_in" | "power_out" => Some(Self::Power),
            "input" | "output" | "bidirectional" | "tri_state" | "open_collector"
            | "open_emitter" => Some(Self::Signal),
            _ => None,
        }
    }
}

/// Last path component of a hierarchical net name, upper-cased.
pub(crate) fn base_upper(name: &str) -> String {
    name.rsplit('/').next().unwrap_or(name).to_ascii_uppercase()
}

fn tokens(up: &str) -> impl Iterator<Item = &str> {
    up.split(|c: char| !c.is_ascii_alphanumeric()).filter(|t| !t.is_empty())
}

/// Words that make a net named after a supply or ground a signal about it.
const SIGNAL_WORDS: [&str; 41] = [
    "SCLK", "SCK", "CLK", "DOUT", "DIN", "MISO", "MOSI", "SDO", "SDI", "SDA", "SCL", "CS", "CSN",
    "NCS", "SENSE", "SNS", "DET", "DETECT", "EN", "PG", "PGOOD", "GOOD", "OK", "FB", "MON", "DIV",
    "ADC", "FLT", "FAULT", "INT", "ALERT", "SEL", "OV", "UV", "OVP", "UVP", "OVLO", "UVLO", "DIS",
    "CTRL", "VALID",
];

fn is_signal_about_it(up: &str) -> bool {
    tokens(up).any(|t| SIGNAL_WORDS.contains(&t))
}

/// Ground-like name: `GND*`, `AGND`/`DGND`/`PGND`/…, `VSS*`, also with a suffix (`PGND_BR`).
#[must_use]
pub fn is_ground_name(name: &str) -> bool {
    let up = base_upper(name);
    let first = tokens(&up).next().unwrap_or("").trim_end_matches(|c: char| c.is_ascii_digit());
    up.starts_with("GND")
        || up.starts_with("VSS")
        || (up.ends_with("GND") && up.len() <= 5)
        || (first.ends_with("GND") && first.len() <= 4 && !is_signal_about_it(&up))
}

/// Supply-like name: a `VCC*`, `VDD*` or `VBUS*` token, `+…V…`, or an `SW` (switch node)
/// token, but not a signal about a supply (`VBUS_SCLK`, `VDD_EN`).
#[must_use]
pub fn is_supply_name(name: &str) -> bool {
    let up = base_upper(name);
    let supply = (up.starts_with('+') && up.contains('V'))
        || tokens(&up).any(|t| {
            t.starts_with("VCC") || t.starts_with("VDD") || t.starts_with("VBUS") || t == "SW"
        });
    supply && !is_signal_about_it(&up)
}

/// The ground and supply nets of a board.
#[derive(Clone, Debug)]
pub struct Rails(Vec<Option<NetKind>>);

impl Rails {
    #[must_use]
    pub fn of(board: &Board) -> Self {
        let mut pins = vec![[false; 3]; board.nets.len()];
        for p in &board.pads {
            if let (Some(k), Some(of)) = (p.pin, pins.get_mut(p.net.idx())) {
                of[k as usize] = true;
            }
        }
        let kind = |(net, &[ground, power, signal]): (&crate::Net, &[bool; 3])| {
            if ground || is_ground_name(&net.name) {
                Some(NetKind::Ground)
            } else if power || (!signal && is_supply_name(&net.name)) {
                Some(NetKind::Power)
            } else {
                None
            }
        };
        let mut all: Vec<_> = board.nets.iter().zip(&pins).map(kind).collect();
        if let Some(none) = all.first_mut() {
            *none = None;
        }
        Self(all)
    }

    #[must_use]
    pub fn kind(&self, net: NetId) -> Option<NetKind> {
        self.0.get(net.idx()).copied().flatten()
    }

    #[must_use]
    pub fn is_ground(&self, net: NetId) -> bool {
        self.kind(net) == Some(NetKind::Ground)
    }

    #[must_use]
    pub fn is_supply(&self, net: NetId) -> bool {
        self.kind(net) == Some(NetKind::Power)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::{BoardBuilder, PadSpec, mm};
    use crate::{PadShape, Side};
    use ferroute_geom::Point;

    #[test]
    fn a_signal_named_after_a_supply_is_none() {
        for n in ["VBUS", "/power/VBUS_IN", "+5V_DRV", "+3V3", "VCCIO01", "VDD_1V8_CARD"] {
            assert!(is_supply_name(n), "{n}");
        }
        for n in ["/VBUS_SCLK", "/VBUS_CS_N", "VBUS_SENSE", "+5V_EN", "VDD_PG", "SDA"] {
            assert!(!is_supply_name(n), "{n}");
        }
        for n in ["PGND_BR", "/phase_B/AGND_K", "PGND1_X", "GND_1"] {
            assert!(is_ground_name(n), "{n}");
        }
        for n in ["AGND_SENSE", "ANGND_X", "LEGND_K"] {
            assert!(!is_ground_name(n), "{n}");
        }
    }

    #[test]
    fn pin_types_come_before_names() {
        assert_eq!(PinKind::of("power_in", "VSS_2"), Some(PinKind::Ground));
        assert_eq!(PinKind::of("power_in+no_connect", "VM"), Some(PinKind::Power));
        assert_eq!(PinKind::of("passive", "1"), None);
        let mut b = BoardBuilder::new(mm(10), mm(10), 2);
        let nets = ["MOTOR", "VBUS_X", "STAR", "VCC", "OTHER"].map(|n| b.net(n));
        let pads: Vec<PadSpec> = nets
            .iter()
            .zip(1..)
            .map(|(&net, i)| PadSpec {
                number: i.to_string(),
                local_pos: Point::new(mm(i), 0),
                shape: PadShape::Circle { diameter: 500_000 },
                drill: None,
                net,
            })
            .collect();
        b.footprint("U1", Point::new(mm(2), mm(5)), 0.0, Side::Front, &pads);
        let mut board = b.build();
        let pins = [Some(PinKind::Power), Some(PinKind::Signal), Some(PinKind::Ground), None, None];
        for (p, k) in board.pads.iter_mut().zip(pins) {
            p.pin = k;
        }
        let r = Rails::of(&board);
        let (power, ground) = (Some(NetKind::Power), Some(NetKind::Ground));
        assert_eq!(nets.map(|n| r.kind(n)), [power, None, ground, power, None]);
        assert!(r.kind(NetId::NONE).is_none());
    }
}
