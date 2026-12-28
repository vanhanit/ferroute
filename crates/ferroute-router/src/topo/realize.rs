// SPDX-License-Identifier: AGPL-3.0-only
//! Rubber-band realisation: exact octilinear geometry for the sketched wires.
//!
//! 1. **Vias first.** Every via of a sketched connection is placed at its site (exactly
//!    checked against everything placed so far), so the wires around it see it.
//! 2. **Wires outside-in.** Wires are realised in order of their *depth* in the channels
//!    (outermost first, see [`Sketch::depth`]) — each hugs the obstacle or the wire realised
//!    before it at exactly the required clearance, which is the rubber band's spacing.
//!    A wire is the cheapest octilinear path ([`super::vis`]) over the clearance-grown
//!    octagon corners of the obstacles of its *sleeve* (the triangles it passes and their
//!    neighbours) and of the copper realised there; a failure widens the sleeve, then
//!    the window, before the connection is left to the lattice fallback.
//! 3. **Parallel batches.** Consecutive wires whose regions (everything their search can
//!    read) are pairwise disjoint form a batch, searched in parallel and committed in
//!    order — the same result for any thread count (INV-DET-1).
//! 4. **Relaxation.** Gauss–Seidel rounds re-realise each wire against all others and keep
//!    it when it got cheaper: the rubber bands pull taut together; the topology (sleeves)
//!    stays fixed.

use super::Term;
use super::sketch::{End, Route, SVia, Sketch};
use super::space::Space;
use super::tri::{Graph, NONE, PieceKind, VKind};
use super::vis::{self, Costs, Found, Goal, Query, Seg, Start, Vertex};
use ferroute_board::{LayerId, LayerSet, NetId, Origin, PadId, Track, Via, ViaKind};
use ferroute_drc::quality;
use ferroute_geom::oct::Oct;
use ferroute_geom::{Coord, Dir8, Point, Rect};
use rayon::prelude::*;

/// Geometry rules of one net.
#[derive(Copy, Clone, Debug)]
pub struct NetGeom {
    pub width: Coord,
    pub clearance: Coord,
    pub via: (Coord, Coord),
    pub micro: (Coord, Coord),
}

/// Everything realisation reads.
pub struct Ctx<'a> {
    pub graph: &'a Graph,
    pub sketch: &'a Sketch,
    pub terms: &'a [Term],
    pub geom: &'a (dyn Fn(NetId) -> NetGeom + Sync),
    pub layers: &'a [LayerId],
    pub all_layers: LayerSet,
    pub costs: Costs,
    pub relax_rounds: u32,
    /// No further relaxation round starts once it has expired.
    pub deadline: &'a crate::deadline::Deadline,
    pub max_pops: usize,
}

impl std::fmt::Debug for Ctx<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Ctx").field("terms", &self.terms.len()).finish_non_exhaustive()
    }
}

/// A sketched connection to realise.
#[derive(Clone, Debug)]
pub struct Conn {
    pub net: NetId,
    pub route: Route,
}

/// The result of realisation.
#[derive(Clone, Debug, Default)]
pub struct Realised {
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    /// Connections (indices) that could not be realised.
    pub failed: Vec<usize>,
    pub wires: usize,
    pub relaxed: usize,
    pub batches: usize,
    /// Connections given up because a via site of theirs was taken.
    pub via_conflicts: usize,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum EndGeom {
    Term(u32),
    Point(Point),
    Attach(u32),
}

#[derive(Clone, Debug)]
struct Task {
    conn: usize,
    wire: u32,
    z: usize,
    net: NetId,
    start: EndGeom,
    end: EndGeom,
    faces: Vec<u32>,
    /// The other wires of the connection.
    peers: Vec<u32>,
}

#[derive(Clone, Debug)]
struct Done {
    pts: Vec<Point>,
    ids: Vec<u32>,
    cost: u64,
    level: u8,
}

/// Sleeve faces grown by `rings` vertex-rings.
fn grow(g: &Graph, z: usize, faces: &[u32], rings: u8) -> Vec<u32> {
    let lg = &g.layers[z];
    let mut set: Vec<u32> = faces.iter().copied().filter(|&f| f != NONE).collect();
    set.sort_unstable();
    set.dedup();
    for _ in 0..rings {
        let mut next = set.clone();
        for &f in &set {
            for &v in &lg.faces[f as usize].v {
                next.extend(lg.vfaces[v as usize].iter().copied());
            }
        }
        next.sort_unstable();
        next.dedup();
        set = next;
    }
    set
}

fn piece_inflation(
    space: &Space<'_>,
    net: NetId,
    kind: PieceKind,
    other: NetId,
    g: NetGeom,
) -> Coord {
    let board = space.board();
    let rules = &board.rules;
    let half = g.width / 2;
    let same = other == net && net != NetId::NONE;
    half + match kind {
        PieceKind::Edge => rules.edge_clearance,
        PieceKind::Keepout => 0,
        PieceKind::Hole => {
            if same {
                0
            } else {
                rules.hole_clearance
            }
        }
        PieceKind::Fill => board.clearance_between(net, other).max(rules.max_clearance()),
        // Own copper is hugged at the net's own clearance (closer would be a sliver).
        PieceKind::Pad(p) if !same && board.own_clearance(p).is_some() => {
            board.own_clearance(p).unwrap_or(0)
        }
        PieceKind::Pad(_) | PieceKind::Copper => board.clearance_between(net, other),
    }
}

fn corners_of(o: &Oct, out: &mut Vec<Vertex>) {
    for c in o.corners() {
        out.push(Vertex { at: c.at, arrive: vis::line(c.axis) | vis::line(c.diag) });
    }
}

/// A realised wire before it is committed.
struct Ran {
    pts: Vec<Point>,
    cost: u64,
    /// Own wire the path T-attaches to.
    attached: Option<u32>,
}

/// A search prepared for one task at one sleeve level.
struct Prepared {
    /// Retry level the region and walls were prepared for (3: no pad-axis walls).
    level: u8,
    verts: Vec<Vertex>,
    starts: Vec<Start>,
    goals: Vec<Goal>,
    attach: Vec<(Point, Point)>,
    /// Wire of each attach segment.
    attach_wire: Vec<u32>,
    anchors: Vec<Point>,
    start_anchor: Option<Point>,
    goal_anchor: Option<Point>,
    prefix: Vec<Point>,
    region: Rect,
    /// Sleeve sides the wire may not cross (keeps the geometry in its topology).
    walls: Vec<(Point, Point)>,
    /// Starts and goals without the straight-through preference at a via, searched when
    /// the preferred ones find no path.
    plain: Option<(Vec<Start>, Vec<Goal>)>,
    /// Directions, away from the via, of the other layer's wire at the start and at the
    /// end (see [`Ctx::through_dir`]), and the straight run each side needs there.
    through: [Option<Dir8>; 2],
    reach: Coord,
}

/// What a path pays for a via jog when two candidate paths of a wire are compared (the
/// engine's quality weight of a defect, nm). Pricing S-jogs too was tried: more right angles,
/// fewer guard wins on ci seeds 2–9.
const VIA_JOG_PRICE: u64 = 2_000_000;

/// Slack of a last-retry wire over its sketch estimate: a quarter of the estimate plus this
/// (nm). The retry leaves the pad by another break-out; one that ends three times the
/// sketch's length (demo_2layer: 66 mm for a 23 mm sketch) is a detour, not the sketch.
const DETOUR_SLACK: u64 = 2_000_000;

/// Octile length of a polyline (nm).
fn octile_len(pts: &[Point]) -> u64 {
    pts.windows(2).map(|w| vis::octile(w[1] - w[0])).sum()
}

impl Prepared {
    /// Via jogs of `pts` against the other layer's wires at its ends: an end at a via whose
    /// first (last) segment does not continue that wire straight on for `reach`.
    fn jogs(&self, pts: &[Point]) -> u64 {
        let bent = |d: Option<Dir8>, a: Point, b: Point| {
            d.is_some_and(|d| {
                Dir8::from_vector(b - a) != Some(d) || vis::octile(b - a) < self.reach_u()
            })
        };
        let n = pts.len();
        if n < 2 {
            return 0;
        }
        u64::from(bent(self.through[0].map(Dir8::opposite), pts[0], pts[1]))
            + u64::from(bent(self.through[1], pts[n - 2], pts[n - 1]))
    }

    fn reach_u(&self) -> u64 {
        u64::try_from(self.reach.max(0)).unwrap_or(0)
    }

    /// `cost` plus the price of the via jogs of `pts`.
    fn priced(&self, pts: &[Point], cost: u64) -> u64 {
        cost + VIA_JOG_PRICE * self.jogs(pts)
    }
}

/// Does `a`–`b` cross `p`–`q` at an interior point of both (strict straddle)?
fn crosses(a: Point, b: Point, p: Point, q: Point) -> bool {
    use ferroute_geom::orient;
    i16::from(orient(a, b, p)) * i16::from(orient(a, b, q)) < 0
        && i16::from(orient(p, q, a)) * i16::from(orient(p, q, b)) < 0
}

impl Ctx<'_> {
    /// Does the path `pts` of `t`, found without the pad-axis walls (level 3), follow its
    /// sketch: no wrap round a pad it starts or ends at, and no longer than the polyline
    /// through the midpoints of the channels the sketch crosses (an over-estimate of the
    /// taut wire where channels are long), plus [`DETOUR_SLACK`] and a quarter?
    fn follows_sketch(&self, space: &Space<'_>, t: &Task, pts: &[Point]) -> bool {
        let (Some(&a), Some(&b)) = (pts.first(), pts.last()) else { return true };
        let board = space.board();
        let pad_at = |e: EndGeom, at: Point| match e {
            EndGeom::Term(k) => {
                let term = &self.terms[k as usize];
                term.pad.filter(|&pad| !term.via_in_pad && board.pad_position(pad) == at)
            }
            _ => None,
        };
        let mut back = pts.to_vec();
        back.reverse();
        if pad_at(t.start, a).is_some_and(|pad| quality::wrap_hit(board, pad, pts).is_some())
            || pad_at(t.end, b).is_some_and(|pad| quality::wrap_hit(board, pad, &back).is_some())
        {
            return false;
        }
        let lg = &self.graph.layers[t.z];
        let mut est = vec![a];
        est.extend(self.sketch.wires[t.wire as usize].edges.iter().map(|&e| {
            let [p, q] = lg.edges[e as usize].v.map(|v| lg.at(v));
            Point::new(p.x.midpoint(q.x), p.y.midpoint(q.y))
        }));
        est.push(b);
        let est = octile_len(&est);
        octile_len(pts) <= est + est / 4 + DETOUR_SLACK
    }

    fn end_point(&self, e: EndGeom) -> Option<Point> {
        match e {
            EndGeom::Term(t) => Some(self.terms[t as usize].at),
            EndGeom::Point(p) => Some(p),
            EndGeom::Attach(_) => None,
        }
    }

    /// The search for wire `t` at retry `level`. With `tree_pads`, a wire that joins its
    /// net's tree may also end at a free break-out of a pad the tree reaches
    /// ([`Ctx::tree_pad_goals`]); only relaxation offers that, once every connection of the
    /// round is copper, so a first pass keeps the sketched ends the other wires were
    /// planned around (offered there too, it cost demo_2layer its guard win).
    #[allow(clippy::too_many_lines)]
    fn prepare(
        &self,
        space: &Space<'_>,
        done: &[Option<Done>],
        t: &Task,
        level: u8,
        tree_pads: bool,
    ) -> Option<Prepared> {
        let g = (self.geom)(t.net);
        let lg = &self.graph.layers[t.z];
        let layer = lg.layer;
        let reach = space.reach();
        // Region seed: the sleeve, grown by one ring of faces (level 1) or three (level 2).
        let mut seed: Vec<Point> = Vec::new();
        let mut pieces: Vec<u32> = Vec::new();
        let ends: Vec<Point> = [t.start, t.end].iter().filter_map(|&e| self.end_point(e)).collect();
        for f in grow(self.graph, t.z, &t.faces, if level == 1 { 1 } else { 3 }) {
            for &v in &lg.faces[f as usize].v {
                let vx = &lg.verts[v as usize];
                seed.push(vx.at);
                if vx.core != NONE {
                    pieces.push(vx.core);
                }
                if let VKind::Obstacle(k) = vx.kind {
                    pieces.push(k);
                }
            }
        }
        seed.extend(&ends);
        if let EndGeom::Attach(w2) = t.end
            && let Some(d) = &done[w2 as usize]
        {
            seed.extend(&d.pts);
        }
        let r0 = Rect::from_points(&seed)?.inflate(g.width + 2 * reach);
        pieces.sort_unstable();
        pieces.dedup();
        let mut verts: Vec<Vertex> = Vec::new();
        for &k in &pieces {
            let pc = &self.graph.pieces[k as usize];
            if !pc.layers.contains(layer) {
                continue;
            }
            let r = piece_inflation(space, t.net, pc.kind, pc.net, g);
            corners_of(&Oct::of_hull(&pc.hull, r), &mut verts);
        }
        for id in space.tracks_in(r0) {
            let s = &space.tracks.segs[id as usize];
            if s.layer != layer {
                continue;
            }
            let c = space.board().clearance_between(t.net, s.net);
            corners_of(&Oct::of_hull(&s.hull(), g.width / 2 + c), &mut verts);
        }
        for id in space.vias_in(r0) {
            let v = &space.vias[id as usize];
            if !v.layers.contains(layer) {
                continue;
            }
            let c = space.board().clearance_between(t.net, v.net);
            corners_of(&Oct::of_hull(&v.hull(), g.width / 2 + c), &mut verts);
        }
        verts.sort_unstable_by_key(|v| (v.at.x, v.at.y, v.arrive));
        verts.dedup_by_key(|v| v.at);
        let mut anchors: Vec<Point> = Vec::new();
        let (mut start_anchor, mut goal_anchor) = (None, None);
        let mut prefix = Vec::new();
        let mut starts = match t.start {
            EndGeom::Term(k) => {
                let term = &self.terms[k as usize];
                if let Some(c) = term.anchor {
                    anchors.push(c);
                    prefix.push(c);
                    start_anchor = Some(c);
                }
                self.end_terms(t, k, level)
                    .into_iter()
                    .map(|k| {
                        let term = &self.terms[k as usize];
                        Start {
                            at: term.at,
                            heading: term.heading,
                            forced: false,
                            tag: k,
                            avoid: term.axes & !term.heading.map_or(0, vis::bit),
                            zone: g.width + g.clearance,
                        }
                    })
                    .collect()
            }
            EndGeom::Point(p) => {
                anchors.push(p);
                start_anchor = Some(p);
                vec![Start { at: p, heading: None, forced: false, tag: NONE, avoid: 0, zone: 0 }]
            }
            EndGeom::Attach(_) => return None,
        };
        let mut goals = Vec::new();
        let mut attach = Vec::new();
        let mut attach_wire: Vec<u32> = Vec::new();
        match t.end {
            EndGeom::Term(k) => {
                let term = &self.terms[k as usize];
                if let Some(c) = term.anchor {
                    anchors.push(c);
                    goal_anchor = Some(c);
                }
                for k in self.end_terms(t, k, level) {
                    let term = &self.terms[k as usize];
                    goals.push(Goal {
                        at: term.at,
                        arrive: term.heading.map(ferroute_geom::Dir8::opposite),
                        lmin: 0,
                        tag: k,
                        avoid: term.axes & !term.heading.map_or(0, vis::bit),
                        zone: g.width + g.clearance,
                    });
                }
            }
            EndGeom::Point(p) => {
                anchors.push(p);
                goal_anchor = Some(p);
                goals.push(Goal { at: p, arrive: None, lmin: 0, tag: NONE, avoid: 0, zone: 0 });
                // A via shared with other connections of the net: the wires already ending
                // at it are its copper too, and a T onto one of them joins the via without
                // running alongside that wire.
                for (w2, d) in done.iter().enumerate() {
                    let Some(d) = d else { continue };
                    let wire = &self.sketch.wires[w2];
                    if wire.net != t.net
                        || wire.z != t.z
                        || (d.pts.first() != Some(&p) && d.pts.last() != Some(&p))
                    {
                        continue;
                    }
                    for s in d.pts.windows(2) {
                        if (s[1] - s[0]).is_octilinear() {
                            attach.push((s[0], s[1]));
                            attach_wire.push(u32::try_from(w2).unwrap_or(NONE));
                        }
                    }
                }
            }
            EndGeom::Attach(_) => {
                // Own realised wires of other connections on this layer.
                for (w2, d) in done.iter().enumerate() {
                    let Some(d) = d else { continue };
                    let wire = &self.sketch.wires[w2];
                    // Only the tree grown before this connection: attaching to a later
                    // connection could close a cycle that leaves the tree disconnected.
                    if wire.net != t.net
                        || wire.z != t.z
                        || wire.conn >= self.sketch.wires[t.wire as usize].conn
                    {
                        continue;
                    }
                    for s in d.pts.windows(2) {
                        if (s[1] - s[0]).is_octilinear() {
                            attach.push((s[0], s[1]));
                            attach_wire.push(u32::try_from(w2).unwrap_or(NONE));
                        }
                    }
                }
                if attach.is_empty() {
                    return None;
                }
                if tree_pads {
                    goals = self.tree_pad_goals(t, &attach_wire, g.width + g.clearance);
                }
            }
        }
        let mut pts: Vec<Point> = verts.iter().map(|v| v.at).collect();
        pts.push(r0.min);
        pts.push(r0.max);
        pts.extend(attach.iter().flat_map(|&(a, b)| [a, b]));
        let region = Rect::from_points(&pts)?.inflate(g.width / 2 + reach + 2);
        // Walls: sides of the sleeve's triangles the wire does not cross, except sides at
        // free points (unused via sites, the frame), where the side does not matter.
        let wire = &self.sketch.wires[t.wire as usize];
        let free = |v: u32| match lg.verts[v as usize].kind {
            VKind::Site(s) => self.sketch.site_nets[s as usize].is_empty(),
            VKind::Frame => true,
            _ => false,
        };
        let mut walls: Vec<(Point, Point)> = Vec::new();
        for &f in t.faces.iter().filter(|&&f| f != NONE) {
            for &e in &lg.faces[f as usize].e {
                if wire.edges.contains(&e) {
                    continue;
                }
                let ed = &lg.edges[e as usize];
                let own_end =
                    |v: u32| [wire.start, wire.end].contains(&super::sketch::End::Vertex(v));
                if free(ed.v[0]) || free(ed.v[1]) || own_end(ed.v[0]) || own_end(ed.v[1]) {
                    continue;
                }
                walls.push((lg.at(ed.v[0]), lg.at(ed.v[1])));
            }
        }
        // Spokes (level 1 only): the wire crosses each channel inside its own slot.
        if level == 1 {
            let g = (self.geom)(t.net);
            #[allow(clippy::cast_precision_loss)]
            let clearance = g.clearance as f64;
            for &e in &wire.edges {
                let Some((lo, hi)) = self.sketch.slot(self.graph, t.z, e, t.wire, clearance) else {
                    continue;
                };
                let ed = &lg.edges[e as usize];
                let (a, b) = (lg.at(ed.v[0]), lg.at(ed.v[1]));
                let len = a.dist(b);
                if len <= 0.0 {
                    continue;
                }
                let at = |d: f64| {
                    let f = d / len;
                    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                    Point::new(
                        a.x + ((b.x - a.x) as f64 * f).round() as i64,
                        a.y + ((b.y - a.y) as f64 * f).round() as i64,
                    )
                };
                let (pl, ph) = (at(lo), at(hi));
                walls.push((a, pl));
                walls.push((ph, b));
                // Slot ends are where a taut wire bends around the spokes.
                for q in [pl, ph] {
                    verts.push(Vertex { at: q, arrive: vis::ANY });
                }
            }
        }
        // A wire leaves (and reaches) a pad along its break-out axis and does not wrap
        // around the pad: the pad's other entry axes are walls for two pitches past their
        // break-outs (the sketch chose this break-out for the channel on its side). The
        // last retry (level 3) may leave by any free break-out of the pad instead.
        let board = space.board();
        for e in [t.start, t.end] {
            let EndGeom::Term(k) = e else { continue };
            let term = &self.terms[k as usize];
            let (Some(pad), Some(h), Some(c)) = (term.pad, term.heading, term.anchor) else {
                continue;
            };
            if level >= 3 || term.via_in_pad || c != board.pad_position(pad) {
                continue;
            }
            let hull = board.pad_hull(pad);
            let (hx, hy) = h.delta();
            let (hx, hy) = (i64::from(hx), i64::from(hy));
            for (dx, dy) in [(-hy, hx), (hy, -hx), (-hx, -hy)] {
                let Some(d) = Dir8::from_delta(dx, dy) else { continue };
                if term.axes & vis::bit(d) == 0 {
                    continue;
                }
                let b = super::breakout(&hull, c, (dx, dy));
                walls.push((b, vis::off(b, d, vis::steps(d, 2 * (g.width + g.clearance)))));
            }
        }
        walls.sort_unstable_by_key(|&(a, b)| (a.x, a.y, b.x, b.y));
        walls.dedup();
        // At a via whose other side is realised, the wire continues straight through it
        // and bends only clear of the via (no via jog).
        let reach = ferroute_drc::quality::via_jog_reach(g.via.0, g.width) + 1;
        let through = |e: EndGeom| match e {
            EndGeom::Point(p) => self.through_dir(done, t, p),
            _ => None,
        };
        let (from, into) = (through(t.start), through(t.end));
        let plain = (from.is_some() || into.is_some()).then(|| (starts.clone(), goals.clone()));
        if let (Some(d), Some(s)) = (from, starts.first_mut()) {
            let h = d.opposite();
            *s = Start {
                heading: Some(h),
                forced: true,
                avoid: vis::ANY & !vis::bit(h),
                zone: reach,
                ..*s
            };
        }
        if let (Some(d), Some(gl)) = (into, goals.first_mut()) {
            *gl = Goal { arrive: Some(d), lmin: reach, zone: reach, ..*gl };
        }
        Some(Prepared {
            level,
            verts,
            starts,
            goals,
            attach,
            attach_wire,
            anchors,
            start_anchor,
            goal_anchor,
            prefix,
            region,
            walls,
            plain,
            through: [from, into],
            reach,
        })
    }

    /// Terminals the end `k` of `t` may use: `k` itself, and at level 3 every break-out
    /// of the same pad on the wire's layer that no other sketched wire ends at.
    fn end_terms(&self, t: &Task, k: u32, level: u8) -> Vec<u32> {
        let term = &self.terms[k as usize];
        let (Some(pad), true) = (term.pad, level >= 3 && !term.via_in_pad) else {
            return vec![k];
        };
        let layer = self.graph.layers[t.z].layer;
        let used = self.used_terms(t.wire);
        (0..self.terms.len())
            .filter(|&u| {
                let o = &self.terms[u];
                u == k as usize
                    || (o.pad == Some(pad)
                        && o.anchor == term.anchor
                        && !o.via_in_pad
                        && o.layers.contains(layer)
                        && !used[u])
            })
            .map(|u| u32::try_from(u).unwrap_or(NONE))
            .collect()
    }

    /// Terminals some live sketched wire other than `except` ends at.
    fn used_terms(&self, except: u32) -> Vec<bool> {
        let mut used = vec![false; self.terms.len()];
        for (w, wire) in self.sketch.wires.iter().enumerate() {
            if !wire.alive || w == except as usize {
                continue;
            }
            let lg = &self.graph.layers[wire.z];
            for e in [wire.start, wire.end] {
                if let super::sketch::End::Vertex(v) = e
                    && let VKind::Terminal(u) = lg.verts[v as usize].kind
                {
                    used[u as usize] = true;
                }
            }
        }
        used
    }

    /// Goals of a wire that joins its net's tree (a sketched T-attach): the free
    /// break-outs, on the wire's layer, of the pads the tree's wires `attach_wire` end at.
    /// The tree reaches those pads already, so ending there joins the same tree, and the
    /// straight run into a free side of a pad often beats the T onto the wire beside it.
    fn tree_pad_goals(&self, t: &Task, attach_wire: &[u32], zone: Coord) -> Vec<Goal> {
        let lg = &self.graph.layers[t.z];
        let mut pads: Vec<(PadId, Point)> = Vec::new();
        for &w2 in attach_wire {
            let wire = &self.sketch.wires[w2 as usize];
            for e in [wire.start, wire.end] {
                if let End::Vertex(v) = e
                    && let VKind::Terminal(u) = lg.verts[v as usize].kind
                    && let term = &self.terms[u as usize]
                    && let (Some(pad), Some(c), false) = (term.pad, term.anchor, term.via_in_pad)
                {
                    pads.push((pad, c));
                }
            }
        }
        pads.sort_unstable_by_key(|&(pad, c)| (pad.0, c.x, c.y));
        pads.dedup();
        if pads.is_empty() {
            return Vec::new();
        }
        let used = self.used_terms(t.wire);
        (0..self.terms.len())
            .filter(|&u| {
                let o = &self.terms[u];
                !used[u]
                    && !o.via_in_pad
                    && o.layers.contains(lg.layer)
                    && o.pad.zip(o.anchor).is_some_and(|pc| pads.contains(&pc))
            })
            .map(|u| {
                let o = &self.terms[u];
                Goal {
                    at: o.at,
                    arrive: o.heading.map(Dir8::opposite),
                    lmin: 0,
                    tag: u32::try_from(u).unwrap_or(NONE),
                    avoid: o.axes & !o.heading.map_or(0, vis::bit),
                    zone,
                }
            })
            .collect()
    }

    /// The pad centre a goal's stub runs to (none for via and attach goals).
    fn goal_stub(&self, g: &Goal) -> Option<Point> {
        self.terms.get(g.tag as usize).and_then(|o| o.anchor)
    }

    /// Direction, away from the via at `p`, of the one realised wire of `t`'s connection
    /// on another layer that ends there (none if several do or none has).
    fn through_dir(&self, done: &[Option<Done>], t: &Task, p: Point) -> Option<Dir8> {
        let mut found = None;
        for &w2 in &t.peers {
            let Some(d) = &done[w2 as usize] else { continue };
            if self.sketch.wires[w2 as usize].z == t.z {
                continue;
            }
            let n = d.pts.len();
            let away = if n >= 2 && d.pts[0] == p {
                d.pts[1] - p
            } else if n >= 2 && d.pts[n - 1] == p {
                d.pts[n - 2] - p
            } else {
                continue;
            };
            if found.is_some() {
                return None;
            }
            found = Some(Dir8::from_vector(away)?);
        }
        found
    }

    fn run(&self, space: &Space<'_>, t: &Task, p: &Prepared) -> Option<Ran> {
        let g = (self.geom)(t.net);
        let layer = self.graph.layers[t.z].layer;
        let w = g.width;
        // Stubs from / to pad centres must be legal on their own: only the starts and goals
        // whose stub is are searched.
        let stub_ok = |c: Option<Point>, at: Point| {
            c.is_none_or(|c| {
                let mut an = p.anchors.clone();
                if !an.contains(&c) {
                    an.push(c);
                }
                space.track_ok(t.net, layer, c, at, w, &an)
            })
        };
        let legal_starts = |v: &[Start]| -> Vec<Start> {
            v.iter().copied().filter(|s| stub_ok(p.prefix.first().copied(), s.at)).collect()
        };
        let legal_goals = |v: &[Goal]| -> Vec<Goal> {
            v.iter().copied().filter(|g| stub_ok(self.goal_stub(g), g.at)).collect()
        };
        let (starts, goals) = (legal_starts(&p.starts), legal_goals(&p.goals));
        if starts.is_empty() || (goals.is_empty() && p.attach.is_empty()) {
            tracing::debug!(net = t.net.0, "topo: stub illegal");
            return None;
        }
        // Own copper (the start / goal pad or via) may be touched only next to the wire's
        // own ends: by segments within one pitch of a break-out or via point.
        let zone = u64::try_from(g.width + g.clearance).unwrap_or(0);
        let near = |q: Point, e: Point| vis::octile(q - e) <= zone;
        let anchors_for = |a: Point, b: Point| -> Vec<Point> {
            let mut an = Vec::new();
            let at_start = |q: Point| starts.iter().any(|s| near(q, s.at));
            if at_start(a) || at_start(b) {
                an.extend(p.start_anchor);
            }
            for g in goals.iter().filter(|g| near(a, g.at) || near(b, g.at)) {
                if let Some(c) = self.goal_stub(g).or(p.goal_anchor)
                    && !an.contains(&c)
                {
                    an.push(c);
                }
            }
            an
        };
        let ok = |a: Point, b: Point, s: Seg| -> bool {
            match s {
                Seg::Leg => {
                    !p.walls.iter().any(|&(u, v)| crosses(a, b, u, v))
                        && space.track_ok(t.net, layer, a, b, w, &anchors_for(a, b))
                }
                Seg::Attach(_) => {
                    space.track_ok_at(t.net, layer, (a, b), w, &anchors_for(a, b), Some(b))
                }
            }
        };
        let q = Query {
            verts: &p.verts,
            starts: &starts,
            goals: &goals,
            attach: &p.attach,
            ok: &ok,
            costs: vis::Costs {
                short: u64::try_from(g.width + g.clearance).unwrap_or(0),
                ..self.costs
            },
            max_pops: self.max_pops,
            width: g.width,
        };
        // With a straight-through preference, the plain search too: the straight path wins
        // unless it costs more than the via jog it saves.
        let found = match &p.plain {
            None => vis::search(&q),
            Some((plain_starts, plain_goals)) => {
                let price = |f: &Found| p.priced(&f.pts, f.cost);
                let (ps, pg) = (legal_starts(plain_starts), legal_goals(plain_goals));
                match (vis::search(&q), vis::search(&Query { starts: &ps, goals: &pg, ..q })) {
                    (Some(a), Some(b)) => Some(if price(&b) < price(&a) { b } else { a }),
                    (a, b) => a.or(b),
                }
            }
        };
        let Some(Found { pts, cost, hit, .. }) = found else {
            tracing::debug!(
                net = t.net.0,
                z = t.z,
                verts = p.verts.len(),
                start = ?p.starts.first().map(|s| s.at),
                goal = ?p.goals.first().map(|g| g.at),
                "topo: no visibility path"
            );
            return None;
        };
        let pts = vis::slide_start_jog(&q, &pts).unwrap_or(pts);
        let stub = match hit {
            vis::Hit::Goal(_) => pts.last().and_then(|&e| {
                let alt = p.plain.iter().flat_map(|(_, g)| g.iter());
                p.goals.iter().chain(alt).find(|g| g.at == e).and_then(|g| self.goal_stub(g))
            }),
            vis::Hit::Attach(..) => None,
        };
        let mut all = p.prefix.clone();
        all.extend(pts);
        all.extend(stub);
        let attached = match hit {
            vis::Hit::Attach(k, _) => p.attach_wire.get(k as usize).copied(),
            vis::Hit::Goal(_) => None,
        };
        Some(Ran { pts: vis::merge(&all), cost, attached })
    }
}

fn tracks_of(pts: &[Point], net: NetId, layer: LayerId, width: Coord) -> Vec<Track> {
    pts.windows(2)
        .filter(|s| s[0] != s[1])
        .map(|s| Track {
            start: s[0],
            end: s[1],
            width,
            layer,
            net,
            locked: false,
            origin: Origin::Routed,
        })
        .collect()
}

fn via_of(ctx: &Ctx<'_>, net: NetId, at: Point, v: SVia) -> Via {
    let g = (ctx.geom)(net);
    let (diameter, drill) = if v.kind == ViaKind::Micro { g.micro } else { g.via };
    let layers = if v.kind == ViaKind::Through {
        ctx.all_layers
    } else {
        LayerSet::span(ctx.layers[v.lo], ctx.layers[v.hi])
    };
    Via {
        pos: at,
        diameter,
        drill,
        layers,
        kind: v.kind,
        net,
        locked: false,
        origin: Origin::Routed,
        rings: ferroute_board::Rings::Every,
    }
}

/// Mutable realisation state.
struct State {
    done: Vec<Option<Done>>,
    failed: Vec<bool>,
    conn_vias: Vec<Vec<u32>>,
    wires_of: Vec<Vec<u32>>,
    /// Wires another wire T-attaches to: they keep their geometry.
    pinned: Vec<bool>,
    /// The wire each wire T-attaches to.
    attach_of: Vec<Option<u32>>,
}

impl State {
    /// Gives up on connection `ci`: its copper leaves the space.
    fn kill(&mut self, space: &mut Space<'_>, ci: usize) {
        if self.failed[ci] {
            return;
        }
        self.failed[ci] = true;
        let mut gone = Vec::new();
        for &w in &self.wires_of[ci] {
            if let Some(d) = self.done[w as usize].take() {
                for id in d.ids {
                    space.remove_track(id);
                }
                gone.push(w);
            }
        }
        // A via shared with a live connection of the same net (one site, several drops or
        // branches) stays.
        for &id in &self.conn_vias[ci] {
            let shared = self
                .conn_vias
                .iter()
                .enumerate()
                .any(|(cj, ids)| cj != ci && !self.failed[cj] && ids.contains(&id));
            if !shared {
                space.remove_via(id);
            }
        }
        // Connections T-attached to the removed wires would be left dangling.
        let hanging: Vec<usize> = (0..self.failed.len())
            .filter(|&cj| {
                !self.failed[cj]
                    && self.wires_of[cj].iter().any(|&w| {
                        self.done[w as usize].is_some()
                            && self.attach_of[w as usize].is_some_and(|a| gone.contains(&a))
                    })
            })
            .collect();
        for cj in hanging {
            self.kill(space, cj);
        }
    }

    fn commit(&mut self, ctx: &Ctx<'_>, space: &mut Space<'_>, t: &Task, r: Ran, level: u8) {
        if let Some(w) = r.attached {
            self.pinned[w as usize] = true;
            self.attach_of[t.wire as usize] = Some(w);
        }
        let Ran { pts, cost, .. } = r;
        let g = (ctx.geom)(t.net);
        let layer = ctx.graph.layers[t.z].layer;
        let ids =
            tracks_of(&pts, t.net, layer, g.width).iter().map(|tr| space.add_track(tr)).collect();
        self.done[t.wire as usize] = Some(Done { pts, ids, cost, level });
    }
}

/// Realises `conns` into `space`.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn realize(ctx: &Ctx<'_>, space: &mut Space<'_>, conns: &[Conn]) -> Realised {
    let mut out = Realised::default();
    let nw = ctx.sketch.wires.len();
    let mut st = State {
        done: vec![None; nw],
        failed: vec![false; conns.len()],
        conn_vias: vec![Vec::new(); conns.len()],
        wires_of: vec![Vec::new(); conns.len()],
        pinned: vec![false; nw],
        attach_of: vec![None; nw],
    };
    // Connection of every sketch wire (`usize::MAX`: not being realised).
    let mut conn_of_wire = vec![usize::MAX; nw];
    for (ci, c) in conns.iter().enumerate() {
        for &w in &c.route.wires {
            conn_of_wire[w as usize] = ci;
        }
    }
    // 1. Vias (and via-in-pad vias at terminals).
    for (ci, c) in conns.iter().enumerate() {
        let mut ok = true;
        let mut conflict = false;
        for v in &c.route.vias {
            let at = ctx.graph.sites[v.site as usize].at;
            let via = via_of(ctx, c.net, at, *v);
            // Another connection of the net already placed this via: share it.
            if let Some(id) = space.vias_in(Rect::new(at, at)).into_iter().find(|&id| {
                let o = &space.vias[id as usize];
                o.net == c.net
                    && o.pos == at
                    && o.layers.0 & via.layers.0 == via.layers.0
                    && o.diameter >= via.diameter
            }) {
                st.conn_vias[ci].push(id);
            } else if space.via_ok(&via, &[]) {
                st.conn_vias[ci].push(space.add_via(&via));
            } else {
                tracing::debug!(net = c.net.0, ?at, "topo: via site taken");
                ok = false;
                conflict = true;
            }
        }
        for &w in &c.route.wires {
            let wire = &ctx.sketch.wires[w as usize];
            for end in [wire.start, wire.end] {
                let End::Vertex(v) = end else { continue };
                let VKind::Terminal(t) = ctx.graph.layers[wire.z].verts[v as usize].kind else {
                    continue;
                };
                let term = &ctx.terms[t as usize];
                if !term.via_in_pad {
                    continue;
                }
                if space
                    .vias_in(Rect::new(term.at, term.at))
                    .iter()
                    .any(|&id| space.vias[id as usize].pos == term.at)
                {
                    continue;
                }
                let g = (ctx.geom)(c.net);
                let via = Via {
                    pos: term.at,
                    diameter: g.via.0,
                    drill: g.via.1,
                    layers: ctx.all_layers,
                    kind: ViaKind::Through,
                    net: c.net,
                    locked: false,
                    origin: Origin::Routed,
                    rings: ferroute_board::Rings::Every,
                };
                if space.via_ok(&via, &[term.at]) {
                    st.conn_vias[ci].push(space.add_via(&via));
                } else {
                    ok = false;
                }
            }
        }
        if !ok {
            out.via_conflicts += usize::from(conflict);
            st.kill(space, ci);
        }
    }
    // Break-out stubs of every terminal a sketched wire uses are reserved for its net: a
    // wire realised earlier must not hug its pad across them (the stub and one pitch
    // beyond the break-out). Reservations are lifted before emission.
    let mut reserved: Vec<u32> = Vec::new();
    for c in conns {
        let g = (ctx.geom)(c.net);
        for &w in &c.route.wires {
            let wire = &ctx.sketch.wires[w as usize];
            let lg = &ctx.graph.layers[wire.z];
            for end in [wire.start, wire.end] {
                let End::Vertex(v) = end else { continue };
                let VKind::Terminal(t) = lg.verts[v as usize].kind else { continue };
                let term = &ctx.terms[t as usize];
                let (Some(a), Some(d)) = (term.anchor, term.heading) else { continue };
                let (dx, dy) = d.delta();
                let full = (g.width + g.clearance) / if d.is_diagonal() { 2 } else { 1 };
                // The longest legal reservation: a pitch beyond the break-out, half of
                // that, or just the stub.
                for reach in [full, full / 2, 0] {
                    let tip = term.at + Point::new(i64::from(dx) * reach, i64::from(dy) * reach);
                    if !space.track_ok(c.net, lg.layer, a, tip, g.width, &[a]) {
                        continue;
                    }
                    reserved.push(space.reserve_track(&Track {
                        start: a,
                        end: tip,
                        width: g.width,
                        layer: lg.layer,
                        net: c.net,
                        locked: false,
                        origin: Origin::Routed,
                    }));
                    break;
                }
            }
        }
    }
    // 2. Wire tasks, outermost first.
    let mut tasks: Vec<Task> = Vec::new();
    for (ci, c) in conns.iter().enumerate() {
        if st.failed[ci] {
            continue;
        }
        for &w in &c.route.wires {
            let wire = &ctx.sketch.wires[w as usize];
            let lg = &ctx.graph.layers[wire.z];
            let geom_of = |e: End| -> Option<EndGeom> {
                match e {
                    End::Attach(w2) => Some(EndGeom::Attach(w2)),
                    End::Vertex(v) => match lg.verts[v as usize].kind {
                        VKind::Terminal(t) => Some(EndGeom::Term(t)),
                        VKind::Site(s) => Some(EndGeom::Point(ctx.graph.sites[s as usize].at)),
                        _ => None,
                    },
                }
            };
            let (Some(start), Some(end)) = (geom_of(wire.start), geom_of(wire.end)) else {
                st.kill(space, ci);
                break;
            };
            st.wires_of[ci].push(w);
            tasks.push(Task {
                conn: ci,
                wire: w,
                z: wire.z,
                net: wire.net,
                start,
                end,
                faces: wire.faces.clone(),
                peers: c.route.wires.iter().copied().filter(|&w2| w2 != w).collect(),
            });
        }
    }
    let mut order: Vec<usize> = (0..tasks.len()).collect();
    order.sort_by_key(|&i| (ctx.sketch.depth(tasks[i].wire), tasks[i].conn, i));
    let target_dead = |st: &State, t: &Task| match t.end {
        EndGeom::Attach(w2) => {
            let c2 = conn_of_wire[w2 as usize];
            c2 == usize::MAX || st.failed[c2]
        }
        _ => false,
    };
    let mut pending: Vec<usize> = order.clone();
    while !pending.is_empty() {
        let mut stalled: Vec<usize> = Vec::new();
        for &i in &pending {
            if !st.failed[tasks[i].conn] && target_dead(&st, &tasks[i]) {
                stalled.push(tasks[i].conn);
            }
        }
        for ci in stalled {
            st.kill(space, ci);
        }
        pending.retain(|&i| !st.failed[tasks[i].conn]);
        if pending.is_empty() {
            break;
        }
        // A batch: consecutive ready tasks with disjoint regions.
        let mut batch: Vec<(usize, Prepared)> = Vec::new();
        let mut rest: Vec<usize> = Vec::new();
        let mut closed = false;
        for &i in &pending {
            let t = &tasks[i];
            let ready = match t.end {
                EndGeom::Attach(w2) => st.done[w2 as usize].is_some(),
                _ => true,
            };
            if closed || !ready {
                rest.push(i);
                continue;
            }
            let Some(p) = ctx.prepare(space, &st.done, t, 1, false) else {
                rest.push(i);
                continue;
            };
            if batch.iter().any(|(_, q)| q.region.intersects(p.region)) {
                rest.push(i);
                closed = true;
                continue;
            }
            batch.push((i, p));
        }
        if batch.is_empty() {
            // Nothing can run: the first pending task waits on something that will never
            // be realised (or cannot even be prepared).
            let i = pending[0];
            let ci = tasks[i].conn;
            st.kill(space, ci);
            continue;
        }
        out.batches += 1;
        let sp: &Space<'_> = space;
        let found: Vec<Option<Ran>> =
            batch.par_iter().map(|(i, p)| ctx.run(sp, &tasks[*i], p)).collect();
        let mut retry: Vec<usize> = Vec::new();
        for ((i, _), f) in batch.iter().zip(found) {
            match f {
                Some(r) => st.commit(ctx, space, &tasks[*i], r, 1),
                None => retry.push(*i),
            }
        }
        // A wider sleeve, sequentially and in order. (A last try in a window around the
        // whole connection cost half of the realisation time on dense ball grids for about
        // 1 % of the wires, and changed no ci result.)
        for i in retry {
            let t = &tasks[i];
            if st.failed[t.conn] {
                continue;
            }
            if let Some(p) = ctx.prepare(space, &st.done, t, 2, false)
                && let Some(r) = ctx.run(space, t, &p)
            {
                st.commit(ctx, space, t, r, 2);
            } else if let Some(p) = ctx.prepare(space, &st.done, t, 3, false)
                && let Some(r) = ctx.run(space, t, &p)
                && ctx.follows_sketch(space, t, &r.pts)
            {
                st.commit(ctx, space, t, r, 3);
            } else {
                tracing::debug!(net = t.net.0, conn = t.conn, "topo: wire not realised");
                st.kill(space, t.conn);
            }
        }
        pending = rest;
    }
    for id in reserved {
        space.remove_track(id);
    }
    // 3. Relaxation: re-realise each wire against all others; keep cheaper results.
    let complete = !st.failed.iter().any(|&f| f);
    for _ in 0..ctx.relax_rounds {
        if ctx.deadline.expired() {
            break;
        }
        let mut changed = 0usize;
        let live: Vec<usize> = order
            .iter()
            .copied()
            .filter(|&i| {
                let t = &tasks[i];
                !st.failed[t.conn] && st.done[t.wire as usize].is_some()
            })
            .collect();
        let mut k = 0;
        while k < live.len() {
            // Batch of consecutive disjoint wires: lift them out, re-search, commit.
            let mut batch: Vec<(usize, Prepared, Done)> = Vec::new();
            while k < live.len() {
                let i = live[k];
                let t = &tasks[i];
                if st.pinned[t.wire as usize] {
                    k += 1;
                    continue;
                }
                let Some(d) = st.done[t.wire as usize].take() else {
                    k += 1;
                    continue;
                };
                for &id in &d.ids {
                    space.remove_track(id);
                }
                let keep = |d: Done| Ran { pts: d.pts, cost: d.cost, attached: None };
                let level = d.level;
                // The spoke slots of level 1 hold room for the channel's other wires. Once
                // every connection is copper they only bend wires around room nobody needs
                // (sub-width steps on ball grids), so the wire is relaxed without them,
                // against the copper and the sleeve walls. While some connection failed
                // they keep the room its next-round wires need (relaxing without them then
                // cost demo_2layer and copper_logo their guard wins); only a wire with a
                // step narrower than the track (copper overlapping itself) drops them.
                let w = u64::try_from((ctx.geom)(t.net).width).unwrap_or(0);
                let stepped = d.pts.windows(2).any(|s| vis::octile(s[1] - s[0]) < w);
                let lv = if complete || stepped { level.max(2) } else { level };
                let Some(p) = ctx.prepare(space, &st.done, t, lv, complete) else {
                    st.commit(ctx, space, t, keep(d), level);
                    k += 1;
                    continue;
                };
                if batch.iter().any(|(_, q, _)| q.region.intersects(p.region)) {
                    st.commit(ctx, space, t, keep(d), level);
                    break;
                }
                batch.push((i, p, d));
                k += 1;
            }
            if batch.is_empty() {
                k += 1;
                continue;
            }
            let sp: &Space<'_> = space;
            let found: Vec<Option<Ran>> =
                batch.par_iter().map(|(i, p, _)| ctx.run(sp, &tasks[*i], p)).collect();
            for ((i, p, d), f) in batch.into_iter().zip(found) {
                let level = d.level;
                match f {
                    Some(r)
                        if p.priced(&r.pts, r.cost) < p.priced(&d.pts, d.cost)
                            && (p.level < 3 || ctx.follows_sketch(space, &tasks[i], &r.pts)) =>
                    {
                        changed += 1;
                        st.commit(ctx, space, &tasks[i], r, level);
                    }
                    _ => st.commit(
                        ctx,
                        space,
                        &tasks[i],
                        Ran { pts: d.pts, cost: d.cost, attached: None },
                        level,
                    ),
                }
            }
        }
        out.relaxed += changed;
        if changed == 0 {
            break;
        }
    }
    for t in &tasks {
        if st.failed[t.conn] {
            continue;
        }
        if let Some(d) = &st.done[t.wire as usize] {
            let g = (ctx.geom)(t.net);
            out.tracks.extend(tracks_of(&d.pts, t.net, ctx.graph.layers[t.z].layer, g.width));
            out.wires += 1;
        }
    }
    let mut emitted = std::collections::BTreeSet::new();
    for (ci, ids) in st.conn_vias.iter().enumerate() {
        if !st.failed[ci] {
            out.vias.extend(
                ids.iter()
                    .filter(|&&id| emitted.insert(id))
                    .map(|&id| space.vias[id as usize].clone()),
            );
        }
    }
    out.failed = st.failed.iter().enumerate().filter(|(_, f)| **f).map(|(i, _)| i).collect();
    out
}
