// SPDX-License-Identifier: AGPL-3.0-only
//! Occupancy planning: how many lattice rings each kind of routed copper must reserve
//! so that **disjoint reservations imply DRC-clean geometry**.
//!
//! ## Theorem (lattice separation)
//! Every routed element `e` (a track node, the two *side nodes* of a diagonal step, a via
//! site on every layer) has a *base* node and reserves the *ring* = Chebyshev ball of
//! radius `ρ(e)` (lattice steps) around it. Rule: **no base node of one net may lie in a
//! ring of another net.** Then for elements `e`, `f` of different nets, every point of
//! `e`'s copper centre-line lies at Euclidean distance `≥ (max(ρ(e), ρ(f)) + 1) · pitch`
//! from every point of `f`'s centre-line.
//!
//! *Proof sketch.* The rule gives Chebyshev distance `≥ max(ρ(e), ρ(f)) + 1` between
//! base nodes of different nets. Centre-lines of lattice copper are unions of lattice
//! nodes, unit orthogonal segments and unit diagonals; each piece lies in a closed unit
//! cell (possibly degenerate) whose corners are all base nodes of its net (diagonals
//! include their side nodes in the base set). For two such cells the minimum Chebyshev
//! distance between their points equals the minimum Chebyshev distance between their
//! corners, and Euclidean distance dominates Chebyshev distance. ∎
//!
//! So it suffices to choose ρ such that `(max(ρ(e), ρ(f)) + 1)·pitch ≥ D(e,f)` for the
//! required centre distance `D` of every element-kind pair; [`Plan::new`] computes the
//! smallest such integers. Vias additionally use a net-independent *hole channel* so that
//! hole-to-hole spacing also holds between vias of the same net.
//!
//! The rule may be relaxed for two groups of nets that keep farther from each other than from
//! their own kind ([`Apart`]): their larger rings only have to be free of the other group's
//! base nodes, and the theorem holds for each pair of nets with the rings that count for it.

use crate::legality::ClassGeom;
use ferroute_board::{DesignRules, LayerSet};
use ferroute_geom::Coord;

/// Reservation radii of one net class.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ClassPlan {
    pub geom: ClassGeom,
    /// Track reservation radius (lattice steps).
    pub k: u32,
    /// Via copper reservation radius (lattice steps, all layers).
    pub rv: u32,
}

/// Two groups of classes that keep farther from each other than from their own kind
/// (isolation: 1.5 mm between USB and all else). The rings for that distance count only
/// against bases of the other side, so neither group spreads out by itself.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Apart {
    /// Per class: its side (0 or 1), if it is on one.
    pub side: Vec<Option<u8>>,
    /// Per class: ring radius of tracks and of vias against the other side (0: the usual
    /// rings do).
    pub k: Vec<u32>,
    pub rv: Vec<u32>,
}

impl Apart {
    /// Whether the classes `a` and `b` are on different sides.
    #[must_use]
    pub fn parts(&self, a: usize, b: usize) -> bool {
        matches!((self.side[a], self.side[b]), (Some(x), Some(y)) if x != y)
    }
}

/// Most groups kept apart by rings of their own; the others take the larger clearance.
const MAX_APART: usize = 4;

/// Reservation plan for all classes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Plan {
    pub pitch: Coord,
    pub classes: Vec<ClassPlan>,
    /// Groups that keep apart ([`Apart`]).
    pub apart: Vec<Apart>,
    /// Clearance between any two classes (row by row).
    between: Vec<Coord>,
    /// Hole-channel radius (lattice steps, planar), shared by all vias of all nets.
    pub rh: u32,
}

/// Geometry of every class of `rules`.
#[must_use]
pub fn class_geoms(rules: &DesignRules) -> Vec<ClassGeom> {
    rules
        .classes
        .iter()
        .zip(0..)
        .map(|(c, class)| ClassGeom {
            track_width: c.track_width,
            track_radius: c.track_width / 2,
            clearance: c.clearance,
            via_diameter: c.via_diameter,
            via_radius: c.via_diameter / 2,
            via_drill: c.via_drill,
            micro_diameter: c.microvia_diameter,
            micro_drill: c.microvia_drill,
            class,
            on: LayerSet(u64::MAX),
            narrower: std::array::from_fn(|k| c.narrower.get(k).copied().unwrap_or_default()),
        })
        .collect()
}

fn steps_needed(dist: Coord, pitch: Coord) -> u32 {
    // smallest s with s * pitch >= dist
    u32::try_from(((dist + pitch - 1) / pitch).max(0)).unwrap_or(u32::MAX)
}

/// The groups of classes that keep at least half a pitch more from each other than one side
/// needs otherwise. `between` is the clearance of each two of the `n` classes.
fn groups_apart(n: usize, between: &[Coord], pitch: Coord) -> Vec<Apart> {
    let c = |a: usize, b: usize| between[a * n + b];
    let near: Vec<Coord> = (0..n).map(|a| (0..n).map(|b| c(a, b)).min().unwrap_or(0)).collect();
    let mut far: Vec<Vec<usize>> = (0..n)
        .map(|a| {
            let more = |&b: &usize| b != a && c(a, b) - near[a].min(near[b]) >= pitch / 2;
            (0..n).filter(more).collect()
        })
        .collect();
    let mut out = Vec::new();
    while out.len() < MAX_APART {
        let Some(a) = (0..n).max_by_key(|&a| (far[a].len(), std::cmp::Reverse(a))) else { break };
        if far[a].is_empty() {
            break;
        }
        let others = far[a].clone();
        let group: Vec<usize> = (0..n).filter(|&x| far[x] == others).collect();
        let mut side = vec![None; n];
        group.iter().for_each(|&x| side[x] = Some(0));
        others.iter().for_each(|&x| side[x] = Some(1));
        for &x in &group {
            far[x].clear();
        }
        for &x in &others {
            far[x].retain(|y| !group.contains(y));
        }
        out.push(Apart { side, k: vec![0; n], rv: vec![0; n] });
    }
    out
}

impl Plan {
    /// Smallest reservation radii satisfying every pairwise separation requirement.
    #[must_use]
    pub fn new(rules: &DesignRules, pitch: Coord) -> Self {
        Self::with_micro(rules, pitch, false, true)
    }

    /// The clearance between copper of the classes `a` and `b`.
    #[must_use]
    pub fn clearance(&self, a: usize, b: usize) -> Coord {
        self.between[a * self.classes.len() + b]
    }

    /// Whether rings of their own keep the classes `a` and `b` apart.
    #[must_use]
    pub fn apart(&self, a: usize, b: usize) -> bool {
        self.apart.iter().any(|g| g.parts(a, b))
    }

    /// Like [`Plan::new`]; with `micro` the via reservations also cover the microvia size
    /// of every class (microvias are placed under the same rings, so the larger of the two
    /// sizes must be separated). Without `apart` every class takes the largest clearance it
    /// needs towards any other.
    #[must_use]
    pub fn with_micro(rules: &DesignRules, pitch: Coord, micro: bool, apart: bool) -> Self {
        let geoms = class_geoms(rules);
        let reach: Vec<ClassGeom> = geoms
            .iter()
            .map(|g| {
                if micro {
                    let d = g.via_diameter.max(g.micro_diameter);
                    ClassGeom {
                        via_diameter: d,
                        via_radius: d / 2,
                        via_drill: g.via_drill.max(g.micro_drill),
                        ..*g
                    }
                } else {
                    *g
                }
            })
            .collect();
        let n = geoms.len();
        let mut k = vec![0u32; n];
        let mut rv = vec![0u32; n];
        let between: Vec<Coord> = geoms
            .iter()
            .flat_map(|a| geoms.iter().map(|b| rules.class_clearance(a.class, b.class)))
            .collect();
        let clear =
            |a: &ClassGeom, b: &ClassGeom| between[usize::from(a.class) * n + usize::from(b.class)];
        let mut groups = if apart { groups_apart(n, &between, pitch) } else { Vec::new() };
        let parted = |a: usize, b: usize| groups.iter().any(|g| g.parts(a, b));
        let d_tt = |a: &ClassGeom, b: &ClassGeom| a.track_radius + b.track_radius + clear(a, b);
        let d_vt = |v: &ClassGeom, t: &ClassGeom| {
            (v.via_radius + t.track_radius + clear(v, t))
                .max(v.via_drill / 2 + t.track_radius + rules.hole_clearance)
        };
        let d_vv = |a: &ClassGeom, b: &ClassGeom| {
            (a.via_radius + b.via_radius + clear(a, b))
                .max(a.via_drill / 2 + b.via_radius + rules.hole_clearance)
                .max(a.via_radius + b.via_drill / 2 + rules.hole_clearance)
        };
        // Requirement (max(ρa, ρb) + 1)·p ≥ D: satisfy each pair by growing the fatter
        // element to `need − 1` when neither side already reaches it.
        loop {
            let mut changed = false;
            for a in 0..n {
                for b in (a..n).filter(|&b| !parted(a, b)) {
                    let need = steps_needed(d_tt(&geoms[a], &geoms[b]), pitch).saturating_sub(1);
                    if k[a].max(k[b]) < need {
                        let fa = geoms[a].track_radius + geoms[a].clearance;
                        let fb = geoms[b].track_radius + geoms[b].clearance;
                        if fa >= fb {
                            k[a] = need;
                        } else {
                            k[b] = need;
                        }
                        changed = true;
                    }
                }
            }
            for a in 0..n {
                for b in (0..n).filter(|&b| !parted(a, b)) {
                    let need = steps_needed(d_vt(&reach[a], &geoms[b]), pitch).saturating_sub(1);
                    if rv[a].max(k[b]) < need {
                        rv[a] = need;
                        changed = true;
                    }
                    let need = steps_needed(d_vv(&reach[a], &reach[b]), pitch).saturating_sub(1);
                    if rv[a].max(rv[b]) < need {
                        if reach[a].via_radius >= reach[b].via_radius {
                            rv[a] = need;
                        } else {
                            rv[b] = need;
                        }
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        let steps = |d: Coord| steps_needed(d, pitch).saturating_sub(1);
        for g in &mut groups {
            let of = |s: u8| (0..n).filter(|&c| g.side[c] == Some(s)).collect::<Vec<_>>();
            let (group, others) = (of(0), of(1));
            let pairs = || group.iter().flat_map(|&a| others.iter().map(move |&b| (a, b)));
            // Tracks of the group first, then whatever vias need beyond that.
            for (a, b) in pairs() {
                let need = steps(d_tt(&geoms[a], &geoms[b]));
                if k[a].max(k[b]) < need {
                    g.k[a] = g.k[a].max(need);
                }
            }
            for (a, b) in pairs() {
                let need = steps(d_vt(&reach[a], &geoms[b]));
                if rv[a].max(k[b]) < need {
                    g.rv[a] = g.rv[a].max(need);
                }
                let need = steps(d_vt(&reach[b], &geoms[a]));
                if rv[b].max(k[a]).max(g.k[a]) < need {
                    g.rv[b] = g.rv[b].max(need);
                }
            }
            for (a, b) in pairs() {
                let need = steps(d_vv(&reach[a], &reach[b]));
                if rv[a].max(rv[b]).max(g.rv[a]).max(g.rv[b]) < need {
                    g.rv[a] = need;
                }
            }
        }
        let max_drill = reach.iter().map(|g| g.via_drill).max().unwrap_or(0);
        let need_h = steps_needed(max_drill + rules.effective_hole_to_hole(), pitch);
        let rh = need_h.saturating_sub(1).div_ceil(2);
        let classes = geoms
            .into_iter()
            .zip(k.iter().zip(rv.iter()))
            .map(|(geom, (&k, &rv))| ClassPlan { geom, k, rv })
            .collect();
        Self { pitch, classes, apart: groups, between, rh }
    }

    /// Largest reservation radius of any element (lattice steps).
    #[must_use]
    pub fn max_radius(&self) -> u32 {
        let own = self.classes.iter().map(|c| c.k.max(c.rv));
        let apart = self.apart.iter().flat_map(|g| g.k.iter().chain(&g.rv).copied());
        own.chain(apart).max().unwrap_or(0).max(self.rh)
    }
}

/// Default lattice pitch: default-class track width + clearance (the tightest pitch at
/// which adjacent default-class tracks need no extra reservation).
#[must_use]
pub fn default_pitch(rules: &DesignRules) -> Coord {
    let c = &rules.classes[0];
    (c.track_width / 2 * 2 + c.clearance).max(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::NetClass;

    #[test]
    fn kicad_defaults_give_minimal_reservations() {
        let rules = DesignRules::default();
        let p = default_pitch(&rules);
        assert_eq!(p, 450_000);
        let plan = Plan::new(&rules, p);
        assert_eq!(plan.classes[0].k, 0);
        assert_eq!(plan.classes[0].rv, 1); // 2·0.45 = 0.9 ≥ 0.3 + 0.125 + 0.2
        assert_eq!(plan.rh, 1); // 3·0.45 ≥ 0.3 + 0.25
    }

    #[test]
    fn an_isolated_group_spreads_only_from_the_others() {
        let mut rules = DesignRules::default();
        rules.classes.push(NetClass { clearance: 1_500_000, ..Default::default() });
        rules.closer.entry(1).or_default().insert(1, 200_000);
        let pitch = default_pitch(&rules);
        let plan = Plan::new(&rules, pitch);
        let usual = Plan::new(&DesignRules::default(), pitch).classes[0];
        for c in &plan.classes {
            assert_eq!((c.k, c.rv), (usual.k, usual.rv));
        }
        let [g] = &plan.apart[..] else { panic!("{:?}", plan.apart) };
        assert!(g.parts(0, 1) && !g.parts(0, 0) && !g.parts(1, 1));
        let c = &plan.classes[0].geom;
        let far = |a: u32, b: u32| i64::from(a.max(b) + 1) * pitch;
        assert!(far(g.k[0], g.k[1]) >= 2 * c.track_radius + 1_500_000);
        assert!(far(g.rv[0], g.k[1]) >= c.via_radius + c.track_radius + 1_500_000);
        assert!(far(g.k[0], g.rv[1]) >= c.via_radius + c.track_radius + 1_500_000);
        assert!(far(g.rv[0], g.rv[1]) >= 2 * c.via_radius + 1_500_000);
        // Without rings of their own both sides keep the larger distance from everyone.
        let plain = Plan::with_micro(&rules, pitch, false, false);
        assert!(plain.apart.is_empty() && plain.classes[1].k > usual.k);
    }

    #[test]
    fn fat_class_reserves_more() {
        let mut rules = DesignRules::default();
        rules.classes.push(NetClass {
            name: "Power".into(),
            clearance: 300_000,
            track_width: 500_000,
            via_diameter: 800_000,
            via_drill: 400_000,
            ..Default::default()
        });
        let plan = Plan::new(&rules, default_pitch(&rules));
        assert_eq!(plan.classes[0].k, 0);
        assert_eq!(plan.classes[1].k, 1);
        // Verify every separation requirement numerically.
        let g: Vec<_> = plan.classes.iter().map(|c| c.geom).collect();
        for (a, ca) in plan.classes.iter().enumerate() {
            for (b, cb) in plan.classes.iter().enumerate() {
                let p = i64::from(ca.k.max(cb.k) + 1) * plan.pitch;
                assert!(
                    p >= g[a].track_radius + g[b].track_radius + g[a].clearance.max(g[b].clearance)
                );
                let p = i64::from(ca.rv.max(cb.k) + 1) * plan.pitch;
                assert!(
                    p >= g[a].via_radius + g[b].track_radius + g[a].clearance.max(g[b].clearance)
                );
            }
        }
    }
}
