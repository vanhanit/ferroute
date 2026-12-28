// SPDX-License-Identifier: AGPL-3.0-only
//! Channel graph: a Delaunay triangulation per copper layer.
//!
//! Every fixed obstacle becomes a convex *piece* (copper items, bare holes, board-edge,
//! keep-out and foreign-fill boundary segments). Its octagon corners ([`Oct::corners`]) and
//! points along long sides are the triangulation's obstacle vertices; pad break-outs (and
//! other terminals) and candidate via sites are vertices too, so wires start, end and
//! change layer at vertices — which keeps the topological sketch purely combinatorial.
//!
//! A triangulation edge between vertices owned by different pieces is a **channel**: its
//! `gap` is the exact-predicate distance between the two cores (0 for the same piece), the
//! room wires of a net share there. An edge that crosses a third core, or lies in a region
//! a net may not enter (outside the board, a keep-out, another net's fill), is closed for
//! everyone or open for one net only. Triangles inside an obstacle are unreachable because
//! all their edges are closed.
//!
//! The triangulation (crate `spade`, exact `robust` predicates on integer-valued `f64`
//! coordinates ≤ 2³⁰) is built from deduplicated, sorted vertices with `bulk_load_stable`,
//! so it is a deterministic function of the board.

use super::space::Space;
use ferroute_board::{Board, LayerId, LayerSet, NetId, Origin, PadId, Via, ViaKind};
use ferroute_drc::{BucketGrid, ItemRef};
use ferroute_geom::oct::Oct;
use ferroute_geom::{Coord, Dir8, Hull, Point, Rect, Segment};
use spade::{DelaunayTriangulation, Point2, PositionInTriangulation, Triangulation};

pub const NONE: u32 = u32::MAX;
const CELL: Coord = 2_000_000;

/// What a piece is.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PieceKind {
    Pad(PadId),
    Copper,
    Hole,
    Edge,
    Keepout,
    Fill,
}

/// A convex fixed obstacle.
#[derive(Clone, Debug)]
pub struct Piece {
    pub hull: Hull,
    pub layers: LayerSet,
    pub net: NetId,
    pub kind: PieceKind,
}

/// What a vertex is.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VKind {
    Obstacle(u32),
    Terminal(u32),
    Site(u32),
    Frame,
}

#[derive(Copy, Clone, Debug)]
pub struct Vert {
    pub at: Point,
    pub kind: VKind,
    /// Piece whose core the vertex lies on (`NONE`: a free point).
    pub core: u32,
}

/// Who may cross an edge.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Open {
    All,
    Net(NetId),
    Closed,
}

impl Open {
    #[must_use]
    pub fn admits(self, net: NetId) -> bool {
        match self {
            Self::All => true,
            Self::Net(n) => n == net,
            Self::Closed => false,
        }
    }

    fn and(self, o: Self) -> Self {
        match (self, o) {
            (Self::Closed, _) | (_, Self::Closed) => Self::Closed,
            (Self::All, x) | (x, Self::All) => x,
            (Self::Net(a), Self::Net(b)) => {
                if a == b {
                    Self::Net(a)
                } else {
                    Self::Closed
                }
            }
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Edge {
    /// Endpoints; entries on the edge are ordered from `v[0]` to `v[1]`.
    pub v: [u32; 2],
    /// Faces on the left / right of `v[0] → v[1]` (`NONE` outside the hull).
    pub f: [u32; 2],
    /// Distance between the two endpoint cores (nm).
    pub gap: f64,
    pub open: Open,
}

#[derive(Copy, Clone, Debug)]
pub struct Face {
    /// Counter-clockwise vertices.
    pub v: [u32; 3],
    /// `e[i]` joins `v[i]` and `v[(i + 1) % 3]`.
    pub e: [u32; 3],
}

/// The channel graph of one copper layer.
pub struct LayerGraph {
    pub layer: LayerId,
    pub verts: Vec<Vert>,
    pub edges: Vec<Edge>,
    pub faces: Vec<Face>,
    /// Faces around each vertex (ascending).
    pub vfaces: Vec<Vec<u32>>,
    /// Vertex of each terminal on this layer (`NONE` if the terminal is not here).
    pub term_vert: Vec<u32>,
    /// Vertex of each via site on this layer (`NONE` if the site is not free here).
    pub site_vert: Vec<u32>,
    dt: DelaunayTriangulation<Point2<f64>>,
    /// spade face index → face id.
    face_of: Vec<u32>,
}

impl std::fmt::Debug for LayerGraph {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LayerGraph")
            .field("layer", &self.layer)
            .field("verts", &self.verts.len())
            .field("faces", &self.faces.len())
            .finish_non_exhaustive()
    }
}

/// A terminal vertex request.
#[derive(Copy, Clone, Debug)]
pub struct TermSpec {
    pub at: Point,
    pub layers: LayerSet,
    /// Piece the terminal belongs to (its pad), `NONE` for a free point.
    pub core: u32,
}

/// A candidate via site.
#[derive(Copy, Clone, Debug)]
pub struct Site {
    pub at: Point,
    /// Layers on which a default via is legal here.
    pub free: LayerSet,
}

/// The channel graphs of all routable layers.
pub struct Graph {
    pub pieces: Vec<Piece>,
    pub layers: Vec<LayerGraph>,
    pub sites: Vec<Site>,
    /// Radius of the default via the sites were checked with (nm).
    pub via_radius: f64,
}

impl std::fmt::Debug for Graph {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Graph")
            .field("pieces", &self.pieces.len())
            .field("layers", &self.layers)
            .field("sites", &self.sites.len())
            .finish()
    }
}

fn p2(p: Point) -> Point2<f64> {
    #[allow(clippy::cast_precision_loss)]
    Point2::new(p.x as f64, p.y as f64)
}

/// Splits `a`–`b` into pieces no longer than `max` (integer interior points).
fn split(a: Point, b: Point, max: Coord) -> Vec<Point> {
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let n = ((a.dist(b) / max.max(1) as f64).ceil() as i64).max(1);
    (0..=n)
        .map(|k| {
            let f = |p: Coord, q: Coord| {
                p + Coord::try_from(i128::from(q - p) * i128::from(k) / i128::from(n)).unwrap_or(0)
            };
            Point::new(f(a.x, b.x), f(a.y, b.y))
        })
        .collect()
}

/// The fixed obstacles of `space` as convex pieces.
#[must_use]
pub fn pieces(space: &Space<'_>, sample: Coord) -> Vec<Piece> {
    let board = space.board();
    let all = board.all_layers();
    let mut out: Vec<Piece> = Vec::new();
    for it in &space.st.items {
        let kind = match it.item {
            ItemRef::Pad(p) => PieceKind::Pad(p),
            _ => PieceKind::Copper,
        };
        out.push(Piece { hull: it.hull.clone(), layers: it.layers, net: it.net, kind });
    }
    for h in &space.st.holes {
        out.push(Piece { hull: h.hull.clone(), layers: all, net: h.net, kind: PieceKind::Hole });
    }
    let mut segs =
        |poly: &ferroute_geom::Polygon, layers: LayerSet, net: NetId, kind: PieceKind| {
            for e in poly.edges() {
                let pts = split(e.a, e.b, sample);
                for w in pts.windows(2) {
                    out.push(Piece { hull: Hull::capsule(w[0], w[1], 0), layers, net, kind });
                }
            }
        };
    segs(&board.outline.outer, all, NetId::NONE, PieceKind::Edge);
    for h in &board.outline.holes {
        segs(h, all, NetId::NONE, PieceKind::Edge);
    }
    for k in board.keepouts.iter().filter(|k| k.no_tracks) {
        segs(&k.area, k.layers, NetId::NONE, PieceKind::Keepout);
    }
    for k in board.rule_keepouts.iter().filter(|k| k.items.tracks && k.nets.is_none()) {
        for ring in std::iter::once(&k.area).chain(&k.holes) {
            segs(ring, k.layers, NetId::NONE, PieceKind::Keepout);
        }
    }
    for f in &space.st.fills {
        segs(f.poly, LayerSet::single(f.layer), f.net, PieceKind::Fill);
    }
    out
}

/// Points of `o`'s boundary: corners plus samples on sides longer than `sample`.
fn boundary_points(o: &Oct, sample: Coord) -> Vec<Point> {
    let cs: Vec<Point> = o.corners().iter().map(|c| c.at).collect();
    let mut out = Vec::with_capacity(cs.len());
    for (i, &a) in cs.iter().enumerate() {
        out.push(a);
        let b = cs[(i + 1) % cs.len()];
        let d = b - a;
        if cs.len() > 1 && d.is_octilinear() && d.x.abs().max(d.y.abs()) > sample {
            let n = (d.x.abs().max(d.y.abs()) + sample.max(1) - 1) / sample.max(1);
            let (sx, sy) = (d.x.signum(), d.y.signum());
            let step = d.x.abs().max(d.y.abs()) / n;
            for k in 1..n {
                out.push(a + Point::new(sx * step * k, sy * step * k));
            }
        }
    }
    out
}

fn inside_board(board: &Board, p: Point) -> bool {
    board.outline.outer.contains(p) && !board.outline.holes.iter().any(|h| h.contains(p))
}

/// Who may be at `p` on `layer` (outside the board, keep-outs, foreign fills).
fn region(space: &Space<'_>, layer: LayerId, p: Point) -> Open {
    let board = space.board();
    if !inside_board(board, p) {
        return Open::Closed;
    }
    if board.keepouts.iter().any(|k| k.no_tracks && k.layers.contains(layer) && k.area.contains(p))
    {
        return Open::Closed;
    }
    if board
        .rule_keepouts
        .iter()
        .any(|k| k.items.tracks && k.nets.is_none() && k.layers.contains(layer) && k.contains(p))
    {
        return Open::Closed;
    }
    let mut open = Open::All;
    for f in &space.st.fills {
        if f.layer == layer && f.bbox.contains(p) && f.index.contains(p) {
            let net = if f.net == NetId::NONE {
                board.tied_net(f.zone, layer, &Hull::disk(p, 0))
            } else {
                f.net
            };
            open = open.and(Open::Net(net));
        }
    }
    open
}

/// Incentre and inradius of a triangle (f64, reporting-grade; rounded to nm).
fn incentre(a: Point, b: Point, c: Point) -> (Point, f64) {
    let (la, lb, lc) = (b.dist(c), c.dist(a), a.dist(b));
    let s = la + lb + lc;
    if s <= 0.0 {
        return (a, 0.0);
    }
    #[allow(clippy::cast_precision_loss)]
    let f =
        |pa: Coord, pb: Coord, pc: Coord| (la * pa as f64 + lb * pb as f64 + lc * pc as f64) / s;
    #[allow(clippy::cast_possible_truncation)]
    let p = Point::new(f(a.x, b.x, c.x).round() as Coord, f(a.y, b.y, c.y).round() as Coord);
    #[allow(clippy::cast_precision_loss)]
    let area2 = ((b - a).cross(c - a)).unsigned_abs() as f64;
    (p, area2 / s)
}

/// Circumcentre of a triangle (f64, rounded to nm; `None` when degenerate).
fn circumcentre(a: Point, b: Point, c: Point) -> Option<Point> {
    #[allow(clippy::cast_precision_loss)]
    let (ax, ay, bx, by, cx, cy) =
        (a.x as f64, a.y as f64, b.x as f64, b.y as f64, c.x as f64, c.y as f64);
    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if d.abs() < 1.0 {
        return None;
    }
    let (a2, b2, c2) = (ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy);
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    #[allow(clippy::cast_possible_truncation)]
    Some(Point::new(ux.round() as Coord, uy.round() as Coord))
}

/// Via sites, legal for a default via on at least one layer and at least `spacing` apart
/// (greedy in priority order). Candidates, best first: *dog-bone* points next to every pad
/// (on its diagonals and axes, just clear of it), then circumcentres and incentres of roomy
/// triangles of the obstacle-only triangulations.
fn via_sites(
    space: &Space<'_>,
    layers: &[LayerId],
    obstacle: &[Vec<Point>],
    via: (Coord, Coord),
    spacing: Coord,
) -> Vec<Site> {
    let board = space.board();
    let (dia, drill) = via;
    let cl = board.rules.max_clearance();
    #[allow(clippy::cast_precision_loss)]
    let need = dia as f64 / 2.0 + cl as f64;
    let mut cand: Vec<(u8, Point)> = Vec::new();
    // Dog-bones: the nearest via positions along a pad's diagonals and axes.
    let reach = dia / 2 + cl;
    for it in &space.st.items {
        let ItemRef::Pad(p) = it.item else { continue };
        let c = board.pad_position(p);
        let o = Oct::of_hull(&it.hull, 0);
        let q = ceil_half_pub(o.s[1] - (c.x + c.y) + ferroute_geom::oct::diag_ceil(reach));
        let q2 = ceil_half_pub(o.d[1] - (c.x - c.y) + ferroute_geom::oct::diag_ceil(reach));
        let (ex, ey) = (o.x[1] - c.x + reach, o.y[1] - c.y + reach);
        let (wx, wy) = (c.x - o.x[0] + reach, c.y - o.y[0] + reach);
        for d in [
            Point::new(q, q),
            Point::new(-q, -q),
            Point::new(q2, -q2),
            Point::new(-q2, q2),
            Point::new(ex, 0),
            Point::new(-wx, 0),
            Point::new(0, ey),
            Point::new(0, -wy),
        ] {
            cand.push((0, c + d));
        }
    }
    for pts in obstacle {
        let Ok(dt) = DelaunayTriangulation::<Point2<f64>>::bulk_load_stable(
            pts.iter().map(|&p| p2(p)).collect(),
        ) else {
            continue;
        };
        for f in dt.inner_faces() {
            let [a, b, c] = f.vertices().map(|v| pts[v.fix().index()]);
            let (i, r) = incentre(a, b, c);
            if r < need {
                continue;
            }
            if let Some(cc) = circumcentre(a, b, c)
                && ferroute_geom::orient(a, b, cc) >= 0
                && ferroute_geom::orient(b, c, cc) >= 0
                && ferroute_geom::orient(c, a, cc) >= 0
            {
                cand.push((1, cc));
            }
            cand.push((2, i));
        }
    }
    cand.retain(|&(_, p)| inside_board(board, p));
    cand.sort_unstable_by_key(|&(k, p)| (k, p.x, p.y));
    cand.dedup_by_key(|e| e.1);
    let mut taken: std::collections::BTreeMap<(i64, i64), Vec<Point>> =
        std::collections::BTreeMap::new();
    let cell = spacing.max(1);
    let mut out = Vec::new();
    for (_, p) in cand {
        let (cx, cy) = (p.x.div_euclid(cell), p.y.div_euclid(cell));
        let crowded = (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                taken.get(&(cx + dx, cy + dy)).is_some_and(|v| {
                    v.iter().any(|q| (*q - p).norm2() < u128::from(spacing.unsigned_abs()).pow(2))
                })
            })
        });
        if crowded {
            continue;
        }
        let mut free = LayerSet(0);
        for &l in layers {
            let v = Via {
                pos: p,
                diameter: dia,
                drill,
                layers: LayerSet::single(l),
                kind: ViaKind::Through,
                net: NetId::NONE,
                locked: false,
                origin: Origin::Routed,
                rings: ferroute_board::Rings::Every,
            };
            if space.via_ok(&v, &[]) {
                free = LayerSet(free.0 | LayerSet::single(l).0);
            }
        }
        if free.is_empty() {
            continue;
        }
        taken.entry((cx, cy)).or_default().push(p);
        out.push(Site { at: p, free });
    }
    out
}

/// `⌈v / 2⌉`.
#[must_use]
pub const fn ceil_half_pub(v: Coord) -> Coord {
    v.div_euclid(2) + v.rem_euclid(2)
}

impl Graph {
    /// Builds the channel graphs of `layers` for the terminals `terms`.
    #[must_use]
    #[allow(clippy::too_many_lines)]
    pub fn build(
        space: &Space<'_>,
        layers: &[LayerId],
        terms: &[TermSpec],
        sample: Coord,
        via: (Coord, Coord),
    ) -> Self {
        let board = space.board();
        let pieces = pieces(space, sample);
        let boxes: Vec<Rect> = pieces.iter().map(|p| p.hull.bbox()).collect();
        let pgrid = BucketGrid::new(&boxes, CELL);
        let frame = board
            .outline
            .bbox()
            .unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN))
            .inflate(2_000_000);
        let frame_pts: Vec<Point> = {
            let r = frame;
            let c = [r.min, Point::new(r.max.x, r.min.y), r.max, Point::new(r.min.x, r.max.y)];
            (0..4)
                .flat_map(|i| {
                    let s = split(c[i], c[(i + 1) % 4], 4 * sample);
                    s[..s.len() - 1].to_vec()
                })
                .collect()
        };
        // Obstacle vertices per layer.
        let mut obst: Vec<Vec<(Point, u32)>> = vec![Vec::new(); layers.len()];
        for (k, pc) in pieces.iter().enumerate() {
            let o = Oct::of_hull(&pc.hull, 0);
            let pts = boundary_points(&o, sample);
            for (z, &l) in layers.iter().enumerate() {
                if pc.layers.contains(l) {
                    let k = u32::try_from(k).unwrap_or(NONE);
                    obst[z].extend(pts.iter().map(|&p| (p, k)));
                }
            }
        }
        let obstacle_only: Vec<Vec<Point>> = obst
            .iter()
            .map(|v| {
                let mut pts: Vec<Point> =
                    v.iter().map(|e| e.0).chain(frame_pts.iter().copied()).collect();
                pts.sort_unstable_by_key(|p| (p.x, p.y));
                pts.dedup();
                pts
            })
            .collect();
        let spacing = via.0 + board.rules.max_clearance().max(board.rules.hole_to_hole);
        let sites = via_sites(space, layers, &obstacle_only, via, spacing);
        let mut out_layers = Vec::with_capacity(layers.len());
        for (z, &layer) in layers.iter().enumerate() {
            // (point, priority, kind, core)
            let mut raw: Vec<(Point, u8, VKind, u32)> = Vec::new();
            for (t, ts) in terms.iter().enumerate() {
                if ts.layers.contains(layer) {
                    raw.push((
                        ts.at,
                        0,
                        VKind::Terminal(u32::try_from(t).unwrap_or(NONE)),
                        ts.core,
                    ));
                }
            }
            for (s, site) in sites.iter().enumerate() {
                if site.free.contains(layer) {
                    raw.push((site.at, 1, VKind::Site(u32::try_from(s).unwrap_or(NONE)), NONE));
                }
            }
            for &(p, k) in &obst[z] {
                raw.push((p, 2, VKind::Obstacle(k), k));
            }
            for &p in &frame_pts {
                raw.push((p, 3, VKind::Frame, NONE));
            }
            raw.sort_by_key(|e| {
                (
                    e.0.x,
                    e.0.y,
                    e.1,
                    match e.2 {
                        VKind::Terminal(t) | VKind::Site(t) | VKind::Obstacle(t) => t,
                        VKind::Frame => NONE,
                    },
                )
            });
            let mut verts: Vec<Vert> = Vec::new();
            let mut term_vert = vec![NONE; terms.len()];
            let mut site_vert = vec![NONE; sites.len()];
            for (p, _, kind, core) in raw {
                let same = verts.last().is_some_and(|v| v.at == p);
                if !same {
                    verts.push(Vert { at: p, kind, core });
                }
                let id = u32::try_from(verts.len() - 1).unwrap_or(NONE);
                match kind {
                    VKind::Terminal(t) => term_vert[t as usize] = id,
                    VKind::Site(s) if !same => site_vert[s as usize] = id,
                    _ => {}
                }
            }
            let dt = DelaunayTriangulation::<Point2<f64>>::bulk_load_stable(
                verts.iter().map(|v| p2(v.at)).collect(),
            )
            .unwrap_or_default();
            debug_assert_eq!(dt.num_vertices(), verts.len());
            let core_hull = |v: &Vert| -> Hull {
                if v.core == NONE {
                    Hull::disk(v.at, 0)
                } else {
                    pieces[v.core as usize].hull.clone()
                }
            };
            let mut face_of = vec![NONE; dt.num_all_faces()];
            let mut faces: Vec<Face> = Vec::new();
            for f in dt.inner_faces() {
                face_of[f.fix().index()] = u32::try_from(faces.len()).unwrap_or(NONE);
                let es = f.adjacent_edges();
                faces.push(Face {
                    v: es.map(|e| u32::try_from(e.from().fix().index()).unwrap_or(NONE)),
                    e: es.map(|e| u32::try_from(e.as_undirected().fix().index()).unwrap_or(NONE)),
                });
            }
            let mut edges: Vec<Edge> = Vec::with_capacity(dt.num_undirected_edges());
            for u in dt.undirected_edges() {
                let d = u.as_directed();
                let (a, b) = (d.from().fix().index(), d.to().fix().index());
                let fl = d.face().as_inner().map_or(NONE, |f| face_of[f.fix().index()]);
                let fr = d.rev().face().as_inner().map_or(NONE, |f| face_of[f.fix().index()]);
                let (va, vb) = (&verts[a], &verts[b]);
                let same_core = va.core != NONE && va.core == vb.core;
                let gap = if same_core { 0.0 } else { core_hull(va).distance(&core_hull(vb)) };
                let mut open = if same_core || gap <= 0.0 || fl == NONE || fr == NONE {
                    Open::Closed
                } else {
                    let mid = Point::new(
                        (va.at.x + vb.at.x).div_euclid(2),
                        (va.at.y + vb.at.y).div_euclid(2),
                    );
                    region(space, layer, mid)
                };
                if open != Open::Closed {
                    // Third cores crossed by the open segment (ends shrunk by 1/32).
                    let dd = vb.at - va.at;
                    let s = Segment::new(
                        va.at + Point::new(dd.x / 32, dd.y / 32),
                        vb.at - Point::new(dd.x / 32, dd.y / 32),
                    );
                    for k in pgrid.query(Rect::new(s.a, s.b), &boxes) {
                        if k == va.core || k == vb.core {
                            continue;
                        }
                        let pc = &pieces[k as usize];
                        if !pc.layers.contains(layer) || !pc.hull.segment_clearance_violated(s, 0) {
                            continue;
                        }
                        open = open.and(if pc.kind == PieceKind::Fill {
                            Open::Net(pc.net)
                        } else {
                            Open::Closed
                        });
                        if open == Open::Closed {
                            break;
                        }
                    }
                }
                let idx = u.fix().index();
                if edges.len() <= idx {
                    edges.resize(
                        idx + 1,
                        Edge { v: [NONE; 2], f: [NONE; 2], gap: 0.0, open: Open::Closed },
                    );
                }
                edges[idx] = Edge {
                    v: [u32::try_from(a).unwrap_or(NONE), u32::try_from(b).unwrap_or(NONE)],
                    f: [fl, fr],
                    gap,
                    open,
                };
            }
            let mut vfaces = vec![Vec::new(); verts.len()];
            for (fi, f) in faces.iter().enumerate() {
                for &v in &f.v {
                    vfaces[v as usize].push(u32::try_from(fi).unwrap_or(NONE));
                }
            }
            out_layers.push(LayerGraph {
                layer,
                verts,
                edges,
                faces,
                vfaces,
                term_vert,
                site_vert,
                dt,
                face_of,
            });
        }
        #[allow(clippy::cast_precision_loss)]
        let via_radius = via.0 as f64 / 2.0;
        Self { pieces, layers: out_layers, sites, via_radius }
    }
}

impl LayerGraph {
    /// Face containing `p` (lowest id when on an edge or vertex; `NONE` outside).
    #[must_use]
    pub fn locate(&self, p: Point) -> u32 {
        match self.dt.locate(p2(p)) {
            PositionInTriangulation::OnFace(f) => self.face_of[f.index()],
            PositionInTriangulation::OnEdge(e) => {
                let d = self.dt.directed_edge(e);
                let a = d.face().as_inner().map_or(NONE, |f| self.face_of[f.fix().index()]);
                let b = d.rev().face().as_inner().map_or(NONE, |f| self.face_of[f.fix().index()]);
                a.min(b)
            }
            PositionInTriangulation::OnVertex(v) => {
                self.vfaces[v.index()].first().copied().unwrap_or(NONE)
            }
            _ => NONE,
        }
    }

    /// Faces around vertex `v` that a wire leaving it along `d` enters.
    #[must_use]
    pub fn faces_along(&self, v: u32, d: Dir8) -> Vec<u32> {
        let (dx, dy) = d.delta();
        let at = self.verts[v as usize].at;
        for step in [16i64, 256, 4096] {
            let q = at + Point::new(i64::from(dx) * step, i64::from(dy) * step);
            let f = self.locate(q);
            if f != NONE && self.vfaces[v as usize].contains(&f) {
                // On an edge through v: both faces of that edge qualify.
                let mut out = vec![f];
                if let PositionInTriangulation::OnEdge(e) = self.dt.locate(p2(q)) {
                    let d = self.dt.directed_edge(e);
                    for g in [d.face(), d.rev().face()] {
                        if let Some(g) = g.as_inner() {
                            let g = self.face_of[g.fix().index()];
                            if g != f && self.vfaces[v as usize].contains(&g) {
                                out.push(g);
                            }
                        }
                    }
                }
                out.sort_unstable();
                return out;
            }
        }
        self.vfaces[v as usize].clone()
    }

    /// Point of vertex `v`.
    #[must_use]
    pub fn at(&self, v: u32) -> Point {
        self.verts[v as usize].at
    }

    /// Side index (0..3) of edge `e` in face `f`.
    #[must_use]
    pub fn side(&self, f: u32, e: u32) -> Option<usize> {
        self.faces[f as usize].e.iter().position(|&x| x == e)
    }

    /// The face across edge `e` from `f`.
    #[must_use]
    pub fn across(&self, e: u32, f: u32) -> u32 {
        let ed = &self.edges[e as usize];
        if ed.f[0] == f { ed.f[1] } else { ed.f[0] }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::BoardBuilder;

    const MM: Coord = 1_000_000;

    #[test]
    fn channel_between_two_pads_has_the_pad_gap() {
        let mut bb = BoardBuilder::new(20 * MM, 20 * MM, 2);
        let (na, nb, nc, nd) = (bb.net("A"), bb.net("B"), bb.net("C"), bb.net("D"));
        bb.smd2("R1", Point::new(6 * MM, 10 * MM), 0.0, na, nb);
        bb.smd2("R2", Point::new(14 * MM, 10 * MM), 0.0, nc, nd);
        let b = bb.build();
        let sp = Space::new(&b);
        // A via too big for any triangle: no sites, so the pads face each other directly.
        let g = Graph::build(&sp, &[LayerId(0), LayerId(1)], &[], 2 * MM, (30 * MM, 300_000));
        assert!(g.sites.is_empty());
        let lg = &g.layers[0];
        assert!(!lg.faces.is_empty());
        // R1's right pad and R2's left pad face each other across x ∈ (6.8+0.45, 13.2−0.45).
        let gap = (13.2 - 0.45 - (6.8 + 0.45)) * 1e6;
        assert!(
            lg.edges.iter().any(|e| e.open == Open::All && (e.gap - gap).abs() < 1_000.0),
            "no channel of the pad gap"
        );
        // Edges between corners of one pad are closed.
        for e in &lg.edges {
            let (a, c) = (lg.verts[e.v[0] as usize], lg.verts[e.v[1] as usize]);
            if a.core != NONE && a.core == c.core {
                assert_eq!(e.open, Open::Closed);
            }
        }
        // The frame lies outside the board: its faces are reachable only through closed
        // edges (every edge touching a frame vertex is closed).
        for e in &lg.edges {
            if [e.v[0], e.v[1]].iter().any(|&v| lg.verts[v as usize].kind == VKind::Frame) {
                assert_eq!(e.open, Open::Closed);
            }
        }
        assert_ne!(lg.locate(Point::new(10 * MM, 3 * MM)), NONE);
        // Normal vias: sites appear, free on both layers, and the graph is deterministic.
        let g = Graph::build(&sp, &[LayerId(0), LayerId(1)], &[], 2 * MM, (600_000, 300_000));
        assert!(g.sites.iter().any(|s| s.free == LayerSet(0b11)));
        let g2 = Graph::build(&sp, &[LayerId(0), LayerId(1)], &[], 2 * MM, (600_000, 300_000));
        assert_eq!(g2.layers[0].edges.len(), g.layers[0].edges.len());
        assert_eq!(
            g2.sites.iter().map(|s| s.at).collect::<Vec<_>>(),
            g.sites.iter().map(|s| s.at).collect::<Vec<_>>()
        );
    }
}
