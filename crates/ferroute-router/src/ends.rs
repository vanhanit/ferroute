// SPDX-License-Identifier: AGPL-3.0-only
//! No trace of the finished board ends in nothing.
//!
//! Routing leaves tails that join nothing any more: what a re-route no longer needs, or a
//! trace that runs on for millimetres inside the pour it was to reach. [`settle`] looks at
//! every loose end of new copper ([`ferroute_drc::quality::loose_ends`]). What can go without
//! parting anything goes, track by track and through vias. What is needed is cut back to where
//! it first joins something. If that is a pour, it goes on to a via of its net close by, so
//! that it ends on something even where nobody sees the pour.

use crate::access::octilinear_paths;
use ferroute_board::{Board, LayerId, NetId, Track, Via};
use ferroute_drc::quality::{LooseEnd, loose_ends};
use ferroute_drc::{ItemRef, connectivity::analyse, copper_items};
use ferroute_geom::{Coord, Dir8, Hull, Point, Polygon, Segment, orient};
use std::collections::{BTreeMap, BTreeSet};

/// Step in which a track is cut back inside a pour (nm).
const STEP: Coord = 50_000;
/// How far a trace may go on inside its pour to end on a via (nm).
const REACH: Coord = 3_000_000;
/// How far a trace that grazes its pour may go on to lie in it (nm).
const GRAZE: Coord = 1_000_000;

/// What to do about one loose end. Indices are those of the board's tracks and vias.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Change {
    pub gone: Vec<usize>,
    pub gone_vias: Vec<usize>,
    pub new: Vec<Track>,
}

/// Changes that leave none of the tracks from index `tracks` on and of the vias from `vias` on
/// with a loose end, as far as that goes. `board` carries its finished fills. Each change is
/// sound on its own; whether it is legal is for the caller to check.
#[must_use]
pub fn settle(board: &Board, tracks: usize, vias: usize) -> Vec<Change> {
    let ours = |i: ItemRef| match i {
        ItemRef::Track(k) => k as usize >= tracks,
        ItemRef::Via(k) => k as usize >= vias,
        _ => false,
    };
    let nets: BTreeSet<NetId> =
        loose_ends(board).iter().filter(|e| ours(e.item)).map(|e| e.net).collect();
    nets.into_iter().flat_map(|net| Net::of(board, net, tracks, vias).settle()).collect()
}

/// Where a track or via of [`Net`] is from: the board's index, or the change that added it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum From {
    Given,
    Board(usize),
    Change(usize),
}

/// The copper of one net alone, and what has been done about it.
struct Net {
    board: Board,
    tracks: Vec<From>,
    vias: Vec<From>,
    /// Pairs of pads without a connection, at most.
    missing: usize,
    changes: Vec<Change>,
    /// Ends that stay, and the change to go on with at an end that has become loose.
    done: BTreeSet<(Point, LayerId)>,
    chain: BTreeMap<Point, usize>,
}

impl Net {
    fn of(board: &Board, net: NetId, first_track: usize, first_via: usize) -> Self {
        let from = |k: usize, first: usize| if k < first { From::Given } else { From::Board(k) };
        let mut b = board.clone();
        let (tracks, on_tracks) = (board.tracks.iter().enumerate())
            .filter(|(_, t)| t.net == net)
            .map(|(k, t)| (from(k, first_track), t.clone()))
            .unzip();
        let (vias, on_vias) = (board.vias.iter().enumerate())
            .filter(|(_, v)| v.net == net)
            .map(|(k, v)| (from(k, first_via), v.clone()))
            .unzip();
        (b.tracks, b.vias) = (on_tracks, on_vias);
        b.arcs.retain(|a| a.net == net);
        b.zones.retain(|z| z.net == net);
        b.pads.iter_mut().filter(|p| p.net != net).for_each(|p| p.net = NetId::NONE);
        let (changes, done, chain) = (Vec::new(), BTreeSet::new(), BTreeMap::new());
        let mut own = Self { board: b, tracks, vias, missing: 0, changes, done, chain };
        own.missing = own.open();
        own
    }

    fn open(&self) -> usize {
        analyse(&self.board, &copper_items(&self.board)).connections_missing
    }

    fn settle(mut self) -> Vec<Change> {
        while let Some(end) = self.next_end() {
            let kept = match end.item {
                ItemRef::Via(k) => !self.drop_via(k as usize),
                ItemRef::Track(k) => !self.drop_track(k as usize, end.at),
                _ => true,
            };
            if kept {
                self.done.insert((end.at, end.layer));
                if let ItemRef::Track(k) = end.item {
                    self.shorten(k as usize, &end);
                }
            }
        }
        self.changes.retain(|c| *c != Change::default());
        self.changes
    }

    fn next_end(&self) -> Option<LooseEnd> {
        let given = |e: &LooseEnd| match e.item {
            ItemRef::Track(k) => self.tracks[k as usize] == From::Given,
            ItemRef::Via(k) => self.vias[k as usize] == From::Given,
            _ => true,
        };
        loose_ends(&self.board)
            .into_iter()
            .find(|e| !given(e) && !self.done.contains(&(e.at, e.layer)))
    }

    /// The change to note something under that happens at `at` to copper `from` there.
    fn change_at(&mut self, at: Point, from: From) -> &mut Change {
        let k = match (from, self.chain.get(&at)) {
            (From::Change(k), _) | (_, Some(&k)) => k,
            _ => {
                self.changes.push(Change::default());
                self.changes.len() - 1
            }
        };
        self.chain.insert(at, k);
        &mut self.changes[k]
    }

    /// Notes that track `t`, `from` there, goes from the board.
    fn note_gone(&mut self, at: Point, from: From, t: &Track) {
        let c = self.change_at(at, from);
        match from {
            From::Board(k) => c.gone.push(k),
            _ => c.new.retain(|n| n != t),
        }
    }

    /// Takes track `k` with its loose end `at` away if nothing needs it.
    fn drop_track(&mut self, k: usize, at: Point) -> bool {
        let t = self.board.tracks.remove(k);
        let root = if t.start == at { t.end } else { t.start };
        if self.open() > self.missing || self.only_grazes(&t, root, at) {
            self.board.tracks.insert(k, t);
            return false;
        }
        let from = self.tracks.remove(k);
        self.note_gone(at, from, &t);
        let change = self.chain[&at];
        self.chain.insert(root, change);
        true
    }

    /// Whether the trace that `t`, just taken away, went on from at `root` now meets the pour
    /// it is needed for with its rim alone, while `t` led right into it.
    fn only_grazes(&mut self, t: &Track, root: Point, end: Point) -> bool {
        let here = Track { start: root, end: root, ..t.clone() };
        if self.pour_entry(&here, root, root).is_some() || self.pour_entry(t, root, end).is_none() {
            return false;
        }
        let ends_here = |o: &Track| o.layer == t.layer && (o.start == root || o.end == root);
        let mut next = (0..self.board.tracks.len()).filter(|&j| ends_here(&self.board.tracks[j]));
        let (Some(j), None) = (next.next(), next.next()) else { return false };
        let o = self.board.tracks.remove(j);
        let needed = self.open() > self.missing;
        self.board.tracks.insert(j, o);
        needed
    }

    fn drop_via(&mut self, k: usize) -> bool {
        let v = self.board.vias.remove(k);
        let mut links = Vec::new();
        if self.open() > self.missing {
            let mut ways = self.links(&v);
            if !self.joins(&ways) {
                self.board.vias.insert(k, v);
                return false;
            }
            // The shortest that do.
            for i in (0..ways.len()).rev() {
                let way = std::mem::take(&mut ways[i]);
                if !self.joins(&ways) {
                    ways[i] = way;
                }
            }
            links = ways.concat();
        }
        self.board.tracks.extend(links.iter().cloned());
        if let From::Board(k) = self.vias.remove(k) {
            let c = self.change_at(v.pos, From::Board(k));
            c.gone_vias.push(k);
            c.new.extend(links.iter().cloned());
        }
        let from = From::Change(self.chain[&v.pos]);
        self.tracks.extend(links.iter().map(|_| from));
        true
    }

    /// Whether the net is as whole as before with `ways`.
    fn joins(&mut self, ways: &[Vec<Track>]) -> bool {
        let had = self.board.tracks.len();
        self.board.tracks.extend(ways.iter().flatten().cloned());
        let whole = self.open() <= self.missing;
        self.board.tracks.truncate(had);
        whole
    }

    /// Traces from the middle of `v`, just taken away, to each track and pad its ring joined,
    /// the shortest first.
    fn links(&self, v: &Via) -> Vec<Vec<Track>> {
        let hull = v.hull();
        let mut out = Vec::new();
        for i in copper_items(&self.board) {
            let joined = i.net == v.net && i.hull.clearance_violated(&hull, 1);
            let on = |t: &Track| i.layers.contains(t.layer);
            // The width of what leads to the via holds for the rest of the way, too.
            let ends_here = |t: &&Track| t.start == v.pos || t.end == v.pos;
            let Some(like) = self.board.tracks.iter().filter(ends_here).find(|t| on(t)) else {
                continue;
            };
            let to = match i.item {
                ItemRef::Track(k) => {
                    let t = &self.board.tracks[k as usize];
                    Segment::new(t.start, t.end).nearest_to(v.pos)
                }
                ItemRef::Pad(p) => self.board.pad_position(p),
                _ => continue,
            };
            if !joined || to == v.pos {
                continue;
            }
            let ways = octilinear_paths(v.pos, to).into_iter();
            let long = |w: &Vec<Point>| w.windows(2).map(|w| span(w[0], w[1])).sum::<Coord>();
            let leg = |w: &[Point]| Track { start: w[0], end: w[1], ..like.clone() };
            let way = ways.min_by_key(long).unwrap_or_default();
            out.push(way.windows(2).filter(|w| w[0] != w[1]).map(leg).collect::<Vec<_>>());
        }
        out.sort_by_key(|w| w.iter().map(length).sum::<Coord>());
        out
    }

    /// Cuts track `k`, which is needed, back from its loose `end` to where it first joins what
    /// it is needed for. If that is a pour, a via of the net close by is its new end.
    fn shorten(&mut self, k: usize, end: &LooseEnd) {
        let t = self.board.tracks[k].clone();
        let root = if t.start == end.at { t.end } else { t.start };
        let mut cuts = self.junctions(k, root, end.at);
        cuts.extend(self.pour_entry(&t, root, end.at).map(|p| (p, true)));
        cuts.sort_by_key(|(p, _)| (*p - root).norm2());
        for (cut, pour) in cuts {
            let new = Track { start: root, end: cut, ..t.clone() };
            self.board.tracks[k] = new.clone();
            if self.open() > self.missing {
                self.board.tracks[k] = t.clone();
                continue;
            }
            let more = if pour { self.on_to_a_via(&new) } else { Vec::new() };
            self.done.insert((cut, t.layer));
            if cut == end.at && more.is_empty() {
                return;
            }
            let from = self.tracks[k];
            self.note_gone(end.at, from, &t);
            let c = self.chain[&end.at];
            self.tracks[k] = From::Change(c);
            self.changes[c].new.push(new);
            self.tracks.extend(more.iter().map(|_| From::Change(c)));
            self.changes[c].new.extend(more.iter().cloned());
            self.board.tracks.extend(more);
            return;
        }
        if !self.turn_in(k, root, end) {
            self.lengthen(k, root, end);
        }
    }

    /// Leads track `k`, which touches the pad, via or trace it is needed for with its rim alone
    /// on the way from `root` to its loose `end`, to the middle of that.
    fn turn_in(&mut self, k: usize, root: Point, end: &LooseEnd) -> bool {
        let t = self.board.tracks[k].clone();
        let ahead = end.at - root;
        let hull = t.hull();
        // The best way to each thing it touches: the shortest beside it.
        let mut ways: Vec<((Coord, Coord), Vec<Point>)> = Vec::new();
        for i in copper_items(&self.board) {
            let other = i.item != ItemRef::Track(index(k)) && i.net == t.net;
            if !other || !i.layers.contains(t.layer) || !i.hull.clearance_violated(&hull, 1) {
                continue;
            }
            let mut best: Option<((Coord, Coord), Vec<Point>)> = None;
            for from in places(root, end.at) {
                let to = match i.item {
                    ItemRef::Pad(p) => self.board.pad_position(p),
                    ItemRef::Via(v) => self.board.vias[v as usize].pos,
                    ItemRef::Track(o) => {
                        let o = &self.board.tracks[o as usize];
                        Segment::new(o.start, o.end).nearest_to(from)
                    }
                    _ => continue,
                };
                for mut way in octilinear_paths(from, to) {
                    way.dedup();
                    if way.get(1).is_none_or(|p| (*p - from).dot(ahead) < 0) {
                        continue;
                    }
                    let on = |p: &Point| i.hull.clearance_violated(&Hull::disk(*p, 0), 1);
                    let steps = way.windows(2).flat_map(|w| places(w[0], w[1]));
                    let bare = STEP * steps.filter(|p| !on(p)).count() as Coord;
                    way.insert(0, root);
                    let long = way.windows(2).map(|w| span(w[0], w[1])).sum();
                    if best.as_ref().is_none_or(|b| (bare, long) < b.0) {
                        best = Some(((bare, long), way));
                    }
                }
            }
            ways.extend(best);
        }
        ways.sort();
        let leg = |w: &[Point]| Track { start: w[0], end: w[1], ..t.clone() };
        let legs = |w: &[Point]| w.windows(2).filter(|w| w[0] != w[1]).map(leg).collect();
        ways.iter().any(|(_, w)| self.replace(k, end.at, legs(w)))
    }

    /// Puts `new` in the place of track `k` with its loose end `at`, if that parts nothing.
    fn replace(&mut self, k: usize, at: Point, new: Vec<Track>) -> bool {
        let old = self.board.tracks.remove(k);
        let source = self.tracks.remove(k);
        self.board.tracks.extend(new.iter().cloned());
        if self.open() > self.missing {
            self.board.tracks.truncate(self.board.tracks.len() - new.len());
            self.board.tracks.insert(k, old);
            self.tracks.insert(k, source);
            return false;
        }
        self.note_gone(at, source, &old);
        let c = self.chain[&at];
        self.done.extend(new.iter().map(|t| (t.end, t.layer)));
        self.tracks.extend(new.iter().map(|_| From::Change(c)));
        self.changes[c].new.extend(new);
        true
    }

    /// Leads track `k`, which only grazes the pour it is needed for, into it: from the place
    /// between `root` and its loose `end` that is nearest to where its whole width fits.
    fn lengthen(&mut self, k: usize, root: Point, end: &LooseEnd) {
        let t = self.board.tracks[k].clone();
        let Some(ahead) = Dir8::from_vector(end.at - root) else { return };
        let gap = |&(a, b): &(Point, Point)| (b - a).norm2();
        let headings: Vec<Dir8> = Dir8::ALL.into_iter().filter(|d| d.turn(ahead) <= 2).collect();
        let into = |from: Point| {
            let entry = |d: &Dir8| {
                let (x, y) = d.delta();
                let far = Point::new(Coord::from(x) * GRAZE, Coord::from(y) * GRAZE);
                self.pour_entry(&t, from, from + far)
            };
            headings.iter().filter_map(entry).map(|to| (from, to)).min_by_key(gap)
        };
        let ways = places(root, end.at).into_iter().filter_map(into);
        let Some((from, to)) = ways.min_by_key(gap) else { return };
        let mut new = vec![Track { start: root, end: from, ..t.clone() }];
        new.retain(|t| t.start != t.end);
        new.push(Track { start: from, end: to, ..t.clone() });
        new.extend(self.on_to_a_via(&new[new.len() - 1]));
        self.replace(k, end.at, new);
    }

    /// Places on track `k`, between `root` and `end`, where other copper of the net ends, or
    /// nearest to the middle of a pad it runs over.
    fn junctions(&self, k: usize, root: Point, end: Point) -> Vec<(Point, bool)> {
        let layer = self.board.tracks[k].layer;
        let on = |p: &Point| orient(root, end, *p) == 0 && (*p - root).dot(*p - end) < 0;
        let tracks = self.board.tracks.iter().enumerate();
        let tracks = tracks.filter(|(j, o)| *j != k && o.layer == layer);
        let arcs = self.board.arcs.iter().filter(|a| a.layer == layer);
        let vias = self.board.vias.iter().filter(|v| v.layers.contains(layer));
        let net = self.board.tracks[k].net;
        let pads = self.board.pad_ids().filter(|&p| {
            let pad = self.board.pad(p);
            pad.net == net && pad.layers.contains(layer)
        });
        let pads = pads.filter_map(|p| {
            let at = Segment::new(root, end).nearest_to(self.board.pad_position(p));
            self.board.pad_hull(p).contains_disk(at, 0).then_some(at)
        });
        tracks
            .flat_map(|(_, o)| [o.start, o.end])
            .chain(arcs.flat_map(|a| [a.start, a.end]))
            .chain(vias.map(|v| v.pos))
            .chain(pads)
            .filter(on)
            .map(|p| (p, false))
            .collect()
    }

    fn fills(&self, layer: LayerId) -> impl Iterator<Item = &Polygon> {
        let of_layer = move |f: &&ferroute_board::ZoneFill| f.layer == layer;
        self.board.zones.iter().flat_map(|z| &z.fills).filter(of_layer).flat_map(|f| &f.polys)
    }

    /// The first place from `root` to `end` where the end of track `t` lies in a pour with its
    /// whole width.
    fn pour_entry(&self, t: &Track, root: Point, end: Point) -> Option<Point> {
        let inside = |p: &Point| self.fills(t.layer).any(|f| f.contains_disk(*p, t.width / 2));
        places(root, end).into_iter().skip(1).find(inside)
    }

    /// A short way inside the pour from the end of `t` to a via of its net.
    fn on_to_a_via(&self, t: &Track) -> Vec<Track> {
        let from = t.end;
        let Some(fill) = self.fills(t.layer).find(|f| f.contains_disk(from, t.width / 2)) else {
            return Vec::new();
        };
        let ahead = t.end - t.start;
        let vias = self.board.vias.iter().filter(|v| v.layers.contains(t.layer));
        let mut ways: Vec<(Coord, Vec<Track>)> = vias
            .flat_map(|v| octilinear_paths(from, v.pos))
            .filter(|p| (p[1] - p[0]).dot(ahead) >= 0 || t.start == t.end)
            .map(|p| {
                let leg = |w: &[Point]| Track { start: w[0], end: w[1], ..t.clone() };
                let legs: Vec<Track> = p.windows(2).filter(|w| w[0] != w[1]).map(leg).collect();
                (legs.iter().map(length).sum(), legs)
            })
            .filter(|(l, _)| *l <= REACH)
            .collect();
        ways.sort_by_key(|(l, _)| *l);
        let inside = |t: &Track| fill.contains_hull_with_clearance(&t.hull(), 0);
        ways.into_iter().find(|(_, w)| w.iter().all(inside)).map_or_else(Vec::new, |(_, w)| w)
    }
}

/// Points every [`STEP`] from `a` to `b`, both included.
fn places(a: Point, b: Point) -> Vec<Point> {
    let d = b - a;
    let steps = (d.x.abs().max(d.y.abs()) / STEP).max(1);
    (0..steps).map(|i| a + Point::new(d.x / steps * i, d.y / steps * i)).chain([b]).collect()
}

fn index(k: usize) -> u32 {
    u32::try_from(k).unwrap_or(u32::MAX)
}

fn length(t: &Track) -> Coord {
    span(t.start, t.end)
}

/// Distance, rounded (nm).
fn span(a: Point, b: Point) -> Coord {
    #[allow(clippy::cast_possible_truncation)]
    let l = a.dist(b) as Coord;
    l
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{IslandRemoval, LayerSet, Origin, PadConnection, Zone, ZoneFill};
    use ferroute_geom::Rect;

    const N: NetId = NetId(1);

    #[test]
    fn a_trace_that_grazes_its_pour_goes_on_into_it() {
        // Its end stops 0.05 mm short of the pour, which only its rim touches.
        let mut b = board(&[[80, 50, 150, 50, 1]], &[(80, 50)], Some(pour(70, 40, 140, 160)));
        b.tracks.push(Track {
            start: pt10(50, 50),
            end: Point::new(mm(7) - 50_000, mm(5)),
            width: 200_000,
            layer: LayerId(0),
            net: N,
            locked: false,
            origin: Origin::Routed,
        });
        let (out, changes) = settled(&b);
        assert_eq!(changes, 1);
        assert_eq!(out.tracks[2].start, out.tracks[1].end);
        assert_eq!(out.tracks.last().unwrap().end, pt10(80, 50));
    }

    #[test]
    fn a_trace_that_runs_beside_its_pour_turns_into_it() {
        let mut b = board(&[[80, 50, 150, 50, 1]], &[(80, 60)], Some(pour(40, 58, 140, 160)));
        b.tracks[0].start = pt10(80, 60);
        b.tracks[0].end = pt10(150, 60);
        b.tracks.push(Track { start: pt10(150, 60), end: pt10(150, 50), ..b.tracks[0].clone() });
        let y = mm(5) + 700_000;
        let at = |x: i64| Point::new(mm(x), y);
        let front = Track { layer: LayerId(0), ..b.tracks[0].clone() };
        b.tracks.push(Track { start: pt10(50, 50), end: Point::new(mm(5) + 700_000, y), ..front });
        b.tracks.push(Track { start: Point::new(mm(5) + 700_000, y), end: at(10), ..front });
        settled(&b);
    }

    #[test]
    fn a_trace_that_passes_its_pad_with_its_rim_turns_into_it() {
        // B is 1.7 mm across: the trace passes 0.9 mm above its centre and ends beyond it.
        let y = mm(5) - 900_000;
        let mut b = board(&[[50, 50, 50, 41, 0], [50, 41, 170, 41, 0]], &[], None);
        assert_eq!(
            (b.tracks[1].start.y, b.pad_position(ferroute_board::PadId(1))),
            (y, pt10(150, 50))
        );
        b.pads[1].shape = ferroute_board::PadShape::Rect { w: 1_700_000, h: 1_700_000 };
        let (out, changes) = settled(&b);
        assert_eq!(changes, 1);
        assert_eq!(out.tracks.last().unwrap().end, pt10(150, 50), "{:?}", out.tracks);
        assert!(out.tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
    }

    /// The way from A to B leads over the ring of a via whose other layer nobody uses.
    #[test]
    fn a_via_that_joins_two_traces_of_one_layer_becomes_a_trace() {
        let mut b = board(&[[50, 50, 100, 50, 0]], &[(100, 50)], None);
        let x = mm(10) + 350_000;
        let past = [pt10(150, 50), pt10(150, 30), Point::new(x, mm(3)), Point::new(x, mm(7))];
        let past = [&past[..], &[pt10(150, 70), pt10(150, 50)]].concat();
        let leg = |w: &[Point]| Track { start: w[0], end: w[1], ..b.tracks[0].clone() };
        let legs: Vec<Track> = past.windows(2).map(leg).collect();
        b.tracks.extend(legs);
        assert_eq!(loose_ends(&b).len(), 1);
        let (out, _) = settled(&b);
        assert!(out.vias.is_empty());
        let link = out.tracks.last().unwrap();
        assert_eq!((link.start, link.end), (pt10(100, 50), Point::new(x, mm(5))));
    }

    fn pour(x0: i64, y0: i64, x1: i64, y1: i64) -> Zone {
        let area = Polygon::from_rect(Rect::new(pt10(x0, y0), pt10(x1, y1)));
        Zone {
            name: String::new(),
            net: N,
            layers: LayerSet::single(LayerId(0)),
            outline: area.clone(),
            fills: vec![ZoneFill { layer: LayerId(0), polys: vec![area] }],
            cutouts: Vec::new(),
            clearance: 200_000,
            min_thickness: 250_000,
            priority: 0,
            pad_connection: PadConnection::default(),
            islands: IslandRemoval::default(),
            yields: false,
            fixed: false,
            thermal_gap: 500_000,
            thermal_bridge_width: 500_000,
        }
    }

    /// Two pads joined by a track, further tracks (in tenths of a millimetre, on a layer) and
    /// vias, and a pour.
    fn board(tracks: &[[i64; 5]], vias: &[(i64, i64)], zone: Option<Zone>) -> Board {
        let mut b = BoardBuilder::new(mm(40), mm(20), 2);
        assert_eq!(b.net("N"), N);
        b.header("A", pt10(50, 50), 0.0, &[N]);
        b.header("B", pt10(150, 50), 0.0, &[N]);
        for &[x0, y0, x1, y1, l] in tracks {
            let layer = u8::try_from(l).unwrap();
            b.track(pt10(x0, y0), pt10(x1, y1), 200_000, layer, N, Origin::Routed);
        }
        for &(x, y) in vias {
            b.via(pt10(x, y), 600_000, 300_000, N, Origin::Routed);
        }
        let mut b = b.build();
        b.zones.extend(zone);
        b
    }

    fn settled(b: &Board) -> (Board, usize) {
        let changes = settle(b, 0, 0);
        let mut out = b.clone();
        let gone = |f: fn(&Change) -> &[usize]| -> BTreeSet<usize> {
            changes.iter().flat_map(f).copied().collect()
        };
        let (tracks, vias) = (gone(|c| &c.gone), gone(|c| &c.gone_vias));
        let kept = b.tracks.iter().enumerate().filter(|(k, _)| !tracks.contains(k));
        out.tracks = kept.map(|(_, t)| t.clone()).collect();
        out.tracks.extend(changes.iter().flat_map(|c| c.new.iter().cloned()));
        let kept = b.vias.iter().enumerate().filter(|(k, _)| !vias.contains(k));
        out.vias = kept.map(|(_, v)| v.clone()).collect();
        let open = |b: &Board| analyse(b, &copper_items(b)).connections_missing;
        assert_eq!(open(&out), open(b));
        assert_eq!(loose_ends(&out), []);
        (out, changes.len())
    }

    /// A branch that goes over a via to nowhere: all of it, and what runs on past a junction.
    #[test]
    fn dead_ends_go_through_vias_and_up_to_the_last_junction() {
        let link = [50, 50, 150, 50, 0];
        let branch = [[100, 50, 100, 90, 0], [100, 90, 130, 90, 1], [130, 90, 130, 120, 1]];
        let b = board(&[link, branch[0], branch[1], branch[2]], &[(100, 90)], None);
        let (out, changes) = settled(&b);
        assert_eq!((out.tracks, out.vias.len(), changes), (vec![b.tracks[0].clone()], 0, 1));
        // The way from A to B leaves this track half way.
        let b =
            board(&[[50, 50, 50, 120, 0], [50, 90, 110, 90, 0], [110, 90, 150, 50, 0]], &[], None);
        let (out, _) = settled(&b);
        assert!(out.tracks.iter().any(|t| (t.start, t.end) == (pt10(50, 50), pt10(50, 90))));
        assert_eq!(out.tracks.len(), 3);
    }

    /// Both pads reach the pour by a trace. They end on the via in it, or where they enter it.
    #[test]
    fn a_trace_into_a_pour_goes_no_farther_than_needed_and_ends_on_a_via() {
        let ways = [[50, 50, 50, 170, 0], [150, 50, 150, 170, 0]];
        let area = pour(20, 80, 180, 180);
        let stitched = board(&ways, &[(60, 100), (140, 100)], Some(area.clone()));
        let mut two = area.clone();
        two.layers = two.layers.with(LayerId(1));
        two.fills.push(ZoneFill { layer: LayerId(1), ..two.fills[0].clone() });
        let (out, _) = settled(&Board { zones: vec![two], ..stitched });
        assert!(out.tracks.iter().map(length).sum::<Coord>() < 12_000_000);
        // One of two ways from a pad into the pour is enough.
        let b =
            board(&[ways[0], ways[1], [50, 50, 80, 80, 0], [80, 80, 80, 130, 0]], &[], Some(area));
        let changes = settle(&b, 0, 0);
        assert_eq!(changes.iter().map(|c| c.gone.len()).sum::<usize>(), 4);
        let left: Vec<_> = changes.iter().flat_map(|c| &c.new).map(|t| t.end).collect();
        assert_eq!(left.len(), 2, "{left:?}");
        assert!(left.iter().all(|p| (pt10(0, 80).y..pt10(0, 90).y).contains(&p.y)), "{left:?}");
    }

    /// A trace that joins a pad on its way, a little off its middle, and runs on for nothing.
    #[test]
    fn a_trace_ends_in_the_last_pad_it_joins() {
        let y = mm(5) + 2_000;
        let mut b = board(&[[50, 50, 180, 50, 0]], &[], None);
        (b.tracks[0].start.y, b.tracks[0].end.y) = (y, y);
        let (out, _) = settled(&b);
        let ends: Vec<_> = out.tracks.iter().map(|t| (t.start, t.end)).collect();
        assert_eq!(ends, [(Point::new(mm(5), y), Point::new(mm(15), y))]);
    }
}
