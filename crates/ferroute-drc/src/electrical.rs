// SPDX-License-Identifier: AGPL-3.0-only
//! Electrical best-practice audit of a routed board, whoever routed it: things an expert
//! looks at that no clearance rule covers. Report only; a finding is never a DRC violation.
//!
//! * [`reference`]: fast traces over gaps and splits of their reference plane, and layer
//!   changes without a way for the return current;
//! * [`crosstalk`]: fast traces that run side by side for long;
//! * [`impedance`]: pairs and nets far from the impedance they need;
//! * [`decoupling`]: supply pins of ICs far from a decoupling capacitor, and capacitors far
//!   from the vias to their planes;
//! * [`loops`]: the area between a signal and its return trace.
//!
//! The estimates are first-order rules of thumb with their formula in each module, meant to
//! rank and locate problems; only the impedance comes from a field solver.

pub mod crosstalk;
pub mod decoupling;
pub mod impedance;
pub mod loops;
pub mod planes;
pub mod reference;

use ferroute_board::{Board, LayerId, NetId, autopair, policy};
use ferroute_geom::{Coord, Point};
use serde::{Deserialize, Serialize};

/// How sure and how serious a finding is.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Level {
    /// Likely a real problem on a net known to be fast (rules, pair) or a missing part.
    Warning,
    /// Worth a look: a net is only fast by its name, or the layout looks intended.
    Note,
}

/// What was found.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Check {
    /// A fast trace has no reference plane under it for a stretch.
    ReferenceGap,
    /// A fast trace crosses from the plane of one net to that of another.
    SplitCrossing,
    /// A layer change without a ground via (or capacitor) for the return current.
    ReturnVia,
    /// Coupled noise from a parallel trace.
    Crosstalk,
    /// A pair or net far from its target impedance.
    Impedance,
    /// A supply pin without a capacitor close by.
    Decoupling,
    /// Area between a signal and its return trace (`[[loop]]`).
    LoopArea,
}

impl Check {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::ReferenceGap => "reference-gap",
            Self::SplitCrossing => "split-crossing",
            Self::ReturnVia => "return-via",
            Self::Crosstalk => "crosstalk",
            Self::Impedance => "impedance",
            Self::Decoupling => "decoupling",
            Self::LoopArea => "loop-area",
        }
    }
}

/// One finding of the audit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Finding {
    pub level: Level,
    pub check: Check,
    pub net: NetId,
    pub at: Point,
    pub layer: Option<LayerId>,
    /// Measured value and the limit it exceeds, in the unit the message names.
    pub value: f64,
    pub limit: f64,
    pub message: String,
}

/// Limits of the audit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AuditConfig {
    /// Longest stretch of a fast trace without a reference plane (nm); the hole around a
    /// single via is shorter.
    pub max_gap: Coord,
    /// Farthest ground via from a layer change of a fast net (nm).
    pub return_via: Coord,
    /// Farthest capacitor that bridges two reference planes at a layer change (nm).
    pub return_cap: Coord,
    /// Coupled noise (fraction of the aggressor's swing) from which a note / warning is given.
    pub crosstalk_note: f64,
    pub crosstalk_warning: f64,
    /// Rise time (ns) of a fast net without a known frequency.
    pub rise_time_ns: f64,
    /// Allowed deviation of a pair or net from its target impedance (fraction).
    pub impedance: f64,
    /// Farthest decoupling capacitor from a supply pin (nm), pad edge to pad edge.
    pub decoupling: Coord,
    /// Farthest via to the plane from a pad of a decoupling capacitor (nm), edge to edge.
    pub capacitor_via: Coord,
}

impl Default for AuditConfig {
    fn default() -> Self {
        Self {
            max_gap: 1_500_000,
            return_via: 2_000_000,
            return_cap: 5_000_000,
            crosstalk_note: 0.05,
            crosstalk_warning: 0.10,
            rise_time_ns: 1.0,
            impedance: 0.10,
            decoupling: 3_000_000,
            capacitor_via: 1_500_000,
        }
    }
}

/// Whether `net` carries fast edges, and how sure that is: [`Level::Warning`] when a rule or
/// a differential pair says so, [`Level::Note`] when only its name does.
#[must_use]
pub fn fast(board: &Board, net: NetId) -> Option<Level> {
    let n = board.nets.get(net.idx())?;
    if net == NetId::NONE {
        return None;
    }
    let known = n.constraints.is_high_speed()
        || autopair::all_pairs(board).any(|p| p.contains(net))
        || board.match_groups.iter().any(|g| g.nets.contains(&net))
        || n.constraints.match_group.is_some();
    if known {
        return Some(Level::Warning);
    }
    // Status and strap pins share the prefix of a fast interface but do not switch fast.
    const SLOW: [&str; 14] = [
        "LED", "RST", "RSTN", "NRST", "RESET", "INT", "INTN", "INTRN", "EN", "MDIO", "MDC",
        "SWCLK", "SWDIO", "TCK",
    ];
    let slow = has_token(&n.name, &SLOW);
    (!slow && policy::name_hint(&n.name).is_some()).then_some(Level::Note)
}

/// `true` if a part of `name` between separators is one of `tokens` (upper case).
fn has_token(name: &str, tokens: &[&str]) -> bool {
    let up = name.to_ascii_uppercase();
    up.split(|c: char| !c.is_ascii_alphanumeric()).any(|t| tokens.contains(&t))
}

/// What the return paths of a routed board cost (µm): fast nets' traces without a reference
/// plane ([`reference::plane_gap_um`]) and the loops of `[[loop]]` rules ([`loops::loop_um`]).
#[must_use]
pub fn return_path_um(board: &Board) -> u64 {
    reference::plane_gap_um(board) + loops::loop_um(board)
}

/// Runs every check; findings are ordered by level, check, net and place.
#[must_use]
pub fn audit(board: &Board, cfg: &AuditConfig) -> Vec<Finding> {
    let planes = planes::Planes::of(board);
    let mut out = reference::check(board, &planes, cfg);
    out.extend(crosstalk::check(board, &planes, cfg));
    out.extend(impedance::check(board, &planes, cfg));
    out.extend(decoupling::check(board, &planes, cfg));
    out.extend(loops::check(board, cfg));
    out.sort_by_key(|f| (f.level, f.check, f.net, f.at.x, f.at.y));
    out
}

fn name(board: &Board, net: NetId) -> &str {
    board.nets.get(net.idx()).map_or("?", |n| n.name.as_str())
}

fn layer_name(board: &Board, layer: LayerId) -> &str {
    board.copper_layers.get(usize::from(layer.0)).map_or("?", |l| l.name.as_str())
}

#[allow(clippy::cast_precision_loss)]
fn mm(v: f64) -> f64 {
    v / 1e6
}

#[cfg(test)]
mod tests;
