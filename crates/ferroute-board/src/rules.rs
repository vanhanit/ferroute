// SPDX-License-Identifier: AGPL-3.0-only
//! Design rules (net classes + board-level constraints), mirroring the subset of KiCad's
//! board setup / net-class settings that routing and DRC depend on.

use crate::{Board, LayerId, LayerSet, NetId};
use ferroute_geom::Coord;
use serde::{Deserialize, Serialize};

/// Net-class rules (KiCad: Board Setup → Net Classes).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct NetClass {
    pub name: String,
    pub clearance: Coord,
    pub track_width: Coord,
    pub via_diameter: Coord,
    pub via_drill: Coord,
    /// Microvia size (KiCad: net class `microvia_diameter`, default 0.3 mm).
    #[serde(default = "default_microvia_diameter")]
    pub microvia_diameter: Coord,
    /// Microvia drill (KiCad: net class `microvia_drill`, default 0.1 mm).
    #[serde(default = "default_microvia_drill")]
    pub microvia_drill: Coord,
    /// Layers on which traces have another width than `track_width`, which is the widest of
    /// all (KiCad custom rules for a layer; [`crate::constraints::resolve`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub narrower: Vec<(LayerSet, Coord)>,
}

impl NetClass {
    /// Width of a trace on `layer`.
    #[must_use]
    pub fn width_on(&self, layer: LayerId) -> Coord {
        let own = self.narrower.iter().find(|(on, _)| on.contains(layer));
        own.map_or(self.track_width, |&(_, w)| w)
    }
}

/// KiCad 10 net-class default microvia diameter (`DEFAULT_UVIA_DIAMETER`, 0.3 mm).
pub const DEFAULT_MICROVIA_DIAMETER: Coord = 300_000;
/// KiCad 10 net-class default microvia drill (`DEFAULT_UVIA_DRILL`, 0.1 mm).
pub const DEFAULT_MICROVIA_DRILL: Coord = 100_000;

const fn default_min_microvia_diameter() -> Coord {
    200_000
}

const fn default_min_microvia_drill() -> Coord {
    100_000
}

const fn default_microvia_diameter() -> Coord {
    DEFAULT_MICROVIA_DIAMETER
}

const fn default_microvia_drill() -> Coord {
    DEFAULT_MICROVIA_DRILL
}

impl Default for NetClass {
    /// KiCad's default net class values.
    fn default() -> Self {
        Self {
            name: "Default".into(),
            clearance: 200_000,
            track_width: 250_000,
            via_diameter: 600_000,
            via_drill: 300_000,
            microvia_diameter: DEFAULT_MICROVIA_DIAMETER,
            microvia_drill: DEFAULT_MICROVIA_DRILL,
            narrower: Vec::new(),
        }
    }
}

/// Board-level constraints.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignRules {
    /// `classes[0]` is the default class.
    pub classes: Vec<NetClass>,
    /// Copper to board-edge clearance.
    pub edge_clearance: Coord,
    /// Minimum drill-to-drill (hole-to-hole) spacing.
    pub hole_to_hole: Coord,
    /// Minimum copper-to-hole clearance for holes of other nets.
    pub hole_clearance: Coord,
    /// Least clearance where no custom rule asks for another (KiCad `min_clearance`).
    #[serde(default)]
    pub min_clearance: Coord,
    /// By net: the other half of its differential pair and the least gap between the two,
    /// where that is less than the class clearance
    /// ([`crate::autopair::admit_narrow_pair_gaps`]). Empty when no pair has one.
    #[serde(default)]
    pub pair_gaps: Vec<Option<(NetId, Coord)>>,
    pub min_track_width: Coord,
    pub min_via_diameter: Coord,
    pub min_via_drill: Coord,
    /// Least ring of copper round the hole of a via or plated pad (KiCad
    /// `min_via_annular_width`); 0 where the board says nothing.
    #[serde(default)]
    pub min_annular: Coord,
    /// Minimum microvia diameter (KiCad `min_microvia_diameter`, default 0.2 mm).
    #[serde(default = "default_min_microvia_diameter")]
    pub min_microvia_diameter: Coord,
    /// Minimum microvia drill (KiCad `min_microvia_drill`, default 0.1 mm).
    #[serde(default = "default_min_microvia_drill")]
    pub min_microvia_drill: Coord,
    /// KiCad custom rules (`.kicad_dru`), in file order (later rules win).
    #[serde(default)]
    pub custom: Vec<crate::custom::CustomRule>,
    /// `disallow` rules ([`crate::regions::compile_disallow`] applies them).
    #[serde(default)]
    pub disallow: Vec<crate::regions::DisallowRule>,
    /// Rules about how pads join pours.
    #[serde(default)]
    pub pours: Vec<crate::pourrules::PourRule>,
    /// Classes made by [`crate::constraints::resolve`] → the class each came from.
    #[serde(default)]
    pub derived_from: std::collections::BTreeMap<u16, u16>,
    /// What two classes keep between them where that is less than the larger of their two
    /// clearances (`[a][b]` with `a <= b`): a rule between two groups of nets raised one of
    /// them, but says nothing about these two. Set by [`crate::constraints::resolve`].
    #[serde(default)]
    pub closer: std::collections::BTreeMap<u16, std::collections::BTreeMap<u16, Coord>>,
    /// Spokes a thermal relief needs (KiCad `min_resolved_spokes`, default 2).
    #[serde(default = "default_min_resolved_spokes")]
    pub min_resolved_spokes: u32,
    /// The height of a via counts as length in length and skew rules (KiCad
    /// `use_height_for_length_calcs`, on by default there).
    #[serde(default)]
    pub length_counts_vias: bool,
}

const fn default_min_resolved_spokes() -> u32 {
    2
}

impl Default for DesignRules {
    /// KiCad 10 board-setup defaults.
    fn default() -> Self {
        Self {
            classes: vec![NetClass::default()],
            edge_clearance: 500_000,
            hole_to_hole: 250_000,
            hole_clearance: 250_000,
            min_clearance: 0,
            pair_gaps: Vec::new(),
            min_track_width: 0,
            min_via_diameter: 500_000,
            min_via_drill: 300_000,
            min_annular: 0,
            min_microvia_diameter: default_min_microvia_diameter(),
            min_microvia_drill: default_min_microvia_drill(),
            custom: Vec::new(),
            disallow: Vec::new(),
            pours: Vec::new(),
            derived_from: std::collections::BTreeMap::new(),
            closer: std::collections::BTreeMap::new(),
            min_resolved_spokes: default_min_resolved_spokes(),
            length_counts_vias: false,
        }
    }
}

impl DesignRules {
    /// Net class of `net` (falls back to the default class for out-of-range indices).
    #[must_use]
    pub fn class_of<'a>(&'a self, board: &Board, net: NetId) -> &'a NetClass {
        let idx = board.nets.get(net.idx()).map_or(0, |n| usize::from(n.class));
        self.classes.get(idx).unwrap_or(&self.classes[0])
    }

    /// The clearance between copper of nets of the classes `a` and `b`: the larger of the two,
    /// unless they may come [closer](Self::closer).
    #[must_use]
    pub fn class_clearance(&self, a: u16, b: u16) -> Coord {
        let of = |c: u16| self.classes.get(usize::from(c)).unwrap_or(&self.classes[0]).clearance;
        self.closer
            .get(&a.min(b))
            .and_then(|m| m.get(&a.max(b)).copied())
            .unwrap_or_else(|| of(a).max(of(b)))
    }

    /// The class `net` has in the project file (see [`Self::derived_from`]).
    #[must_use]
    pub fn file_class_of<'a>(&'a self, board: &Board, net: NetId) -> &'a NetClass {
        let mut idx = board.nets.get(net.idx()).map_or(0, |n| n.class);
        while let Some(&from) = self.derived_from.get(&idx).filter(|&&from| from < idx) {
            idx = from;
        }
        let idx = usize::from(idx);
        self.classes.get(idx).unwrap_or(&self.classes[0])
    }

    /// The gap at least needed between `a` and `b` as halves of one differential pair, if
    /// their class allows them closer together than its clearance.
    #[must_use]
    pub fn pair_gap_between(&self, a: NetId, b: NetId) -> Option<Coord> {
        let (other, gap) = (*self.pair_gaps.get(a.idx())?)?;
        (other == b).then_some(gap.max(self.min_clearance))
    }

    /// Adds `class`, made from class `from` for the needs of some nets; returns its index.
    pub fn derive_class(&mut self, class: NetClass, from: u16) -> u16 {
        self.classes.push(class);
        let idx = u16::try_from(self.classes.len() - 1).unwrap_or(u16::MAX);
        self.derived_from.insert(idx, from);
        idx
    }

    /// Largest clearance over all classes, at least the board's minimum.
    #[must_use]
    pub fn max_clearance(&self) -> Coord {
        self.classes.iter().map(|c| c.clearance).max().unwrap_or(0).max(self.min_clearance)
    }

    /// Largest track width over all classes.
    #[must_use]
    pub fn max_track_width(&self) -> Coord {
        self.classes.iter().map(|c| c.track_width).max().unwrap_or(0)
    }

    /// Largest via diameter over all classes.
    #[must_use]
    pub fn max_via_diameter(&self) -> Coord {
        self.classes.iter().map(|c| c.via_diameter).max().unwrap_or(0)
    }
}
