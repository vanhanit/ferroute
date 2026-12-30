// SPDX-License-Identifier: AGPL-3.0-only
//! # ferroute-drc — the deterministic DRC oracle
//!
//! A standalone, exact design-rule checker. It is the *final authority* on legality in
//! ferroute: the router, the nudger and every accelerator only *propose* geometry; a run
//! is accepted only if this oracle reports no violation introduced by ferroute.
//!
//! Guarantees:
//! * **Exactness** — every legality decision uses the integer predicates of
//!   `ferroute-geom` (no floating point), under INV-GEOM-1.
//! * **Determinism** — the report is sorted, so it is identical for identical input
//!   regardless of thread count or hash seeds.
//! * **Conservativeness** — shapes are convex supersets of the true copper, so a clean
//!   report implies the true design is clean for the checked rules.
//!
//! Checked rules: copper clearance & shorts (per net-class, KiCad "max of both"
//! semantics), copper-to-edge clearance and out-of-board copper, hole-to-hole spacing,
//! copper-to-hole clearance, keep-out areas, courtyard overlap, minimum track width /
//! via size, and connectivity (unrouted connections + completion ratio).

pub use ferroute_board::custom::Severity;
use ferroute_board::custom::{ConstraintKind, ItemCtx, ItemType};
use ferroute_board::{
    Board, FootprintId, LayerId, LayerSet, NetId, Origin, PadId, Rings, Side, Via, ViaKind,
};
use ferroute_geom::{Coord, Hull, Point, Rect};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};

pub mod connectivity;
pub mod dfm;
pub mod electrical;
pub mod fill;
pub mod pairs;
pub mod quality;
pub mod refill;
pub mod rules;
pub mod stitching;
pub mod thermal;
pub mod zones;
pub use connectivity::{Connectivity, Unconnected};

/// What the oracle checks.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DrcConfig {
    pub copper: bool,
    pub edge: bool,
    pub holes: bool,
    pub keepouts: bool,
    pub courtyards: bool,
    pub sizes: bool,
    pub connectivity: bool,
    /// Skip clearance checks between pads of the same footprint (library geometry is
    /// outside ferroute's responsibility; KiCad reports these separately).
    pub skip_intra_footprint_pads: bool,
}

impl Default for DrcConfig {
    fn default() -> Self {
        Self {
            copper: true,
            edge: true,
            holes: true,
            keepouts: true,
            courtyards: true,
            sizes: true,
            connectivity: true,
            skip_intra_footprint_pads: true,
        }
    }
}

/// Category of a violation.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ViolationKind {
    /// Copper of different nets overlaps.
    Short,
    /// Copper of different nets closer than the required clearance.
    Clearance,
    /// Copper closer to the board edge than `edge_clearance` (or outside the board).
    EdgeClearance,
    HoleToHole,
    HoleClearance,
    Keepout,
    CourtyardOverlap,
    TrackWidth,
    ViaDiameter,
    ViaDrill,
    /// Via / pad annular ring narrower than a custom `annular_width` rule.
    AnnularWidth,
    /// Track wider than a custom `track_width` `max`.
    TrackWidthMax,
    /// Via copper diameter above a custom `via_diameter` `max`.
    ViaDiameterMax,
    /// Via drill above a custom `hole_size` `max`.
    ViaDrillMax,
    /// Annular ring wider than a custom `annular_width` `max`.
    AnnularWidthMax,
    /// Plated or unplated pad hole below a custom `hole_size` `min`.
    PadDrill,
    /// Pad hole above a custom `hole_size` `max`.
    PadDrillMax,
    /// A via whose copper span does not fit its kind (e.g. a micro via over more than two
    /// adjacent layers, a blind via with both ends on outer layers).
    ViaSpan,
    /// A pad's thermal relief reaches the fill with fewer than `min_resolved_spokes` spokes
    /// (KiCad `starved_thermal`, see [`thermal`]).
    StarvedThermal,
}

/// Reference to a board item.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ItemRef {
    Pad(PadId),
    Track(u32),
    /// Index into `board.arcs`.
    Arc(u32),
    Via(u32),
    Footprint(FootprintId),
    Keepout(u32),
    /// Index into `board.zones` (copper pour).
    Zone(u32),
    BoardEdge,
}

/// A single rule violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Violation {
    pub kind: ViolationKind,
    pub a: ItemRef,
    pub b: Option<ItemRef>,
    pub layer: Option<LayerId>,
    /// Approximate location (for markers).
    pub at: Point,
    /// Measured gap / size in nm (reporting only).
    pub actual: f64,
    /// Required gap / size in nm.
    pub required: Coord,
    /// `true` when the violation involves copper created by ferroute or a footprint
    /// ferroute moved. The router invariant is: *no introduced violations, ever*.
    pub introduced: bool,
    /// [`Severity::Error`] fails the gate; warnings are reported but never fail it.
    /// Suppressed (`ignore` / `exclusion`) violations are not reported at all.
    #[serde(default)]
    pub severity: Severity,
}

/// Full DRC result.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DrcReport {
    pub violations: Vec<Violation>,
    pub connectivity: Connectivity,
}

impl DrcReport {
    /// No *error* violations (warnings do not count; connectivity not considered).
    #[must_use]
    pub fn is_clean(&self) -> bool {
        self.errors().next().is_none()
    }

    /// Hard violations (severity error).
    pub fn errors(&self) -> impl Iterator<Item = &Violation> {
        self.violations.iter().filter(|v| v.severity == Severity::Error)
    }

    /// Non-error violations (custom rules with `(severity warning)`).
    pub fn warnings(&self) -> impl Iterator<Item = &Violation> {
        self.violations.iter().filter(|v| v.severity == Severity::Warning)
    }

    /// Error violations caused by ferroute (routed copper / moved footprints).
    pub fn introduced(&self) -> impl Iterator<Item = &Violation> {
        self.errors().filter(|v| v.introduced)
    }

    #[must_use]
    pub fn count(&self, kind: ViolationKind) -> usize {
        self.violations.iter().filter(|v| v.kind == kind).count()
    }
}

/// A copper item flattened for checking.
#[derive(Clone, Debug)]
pub struct CopperItem {
    pub item: ItemRef,
    pub hull: Hull,
    pub layers: LayerSet,
    pub net: NetId,
    pub bbox: Rect,
    /// Footprint owning the item (pads only).
    pub footprint: Option<FootprintId>,
    pub introduced: bool,
}

impl CopperItem {
    /// The clearance the item asks for by itself (pads only).
    #[must_use]
    pub fn own_clearance(&self, board: &Board) -> Option<Coord> {
        let ItemRef::Pad(p) = self.item else { return None };
        board.own_clearance(p)
    }

    /// What copper of `net` keeps to the item, custom rules aside.
    #[must_use]
    pub fn clearance_to(&self, board: &Board, net: NetId) -> Coord {
        self.own_clearance(board).unwrap_or_else(|| board.clearance_between(net, self.net))
    }
}

impl CopperItem {
    /// The layers on which other copper of the net joins the item. A plated pad drawn on some
    /// layers only is in the way on all of them ([`Board::ring_layers`]).
    #[must_use]
    pub fn joining_layers(&self, board: &Board) -> LayerSet {
        match self.item {
            ItemRef::Pad(p) => LayerSet(self.layers.0 & board.pad(p).layers.0),
            _ => self.layers,
        }
    }
}

/// Collects every copper item of the board (pads with copper, tracks, vias).
#[must_use]
pub fn copper_items(board: &Board) -> Vec<CopperItem> {
    let moved: Vec<bool> = board.footprints.iter().map(|f| f.placement != f.original).collect();
    let mut v = Vec::with_capacity(
        board.pads.len() + board.tracks.len() + board.arcs.len() + board.vias.len(),
    );
    for id in board.pad_ids() {
        let pad = board.pad(id);
        if pad.layers.is_empty() {
            continue;
        }
        let hull = board.pad_hull(id);
        v.push(CopperItem {
            item: ItemRef::Pad(id),
            bbox: hull.bbox(),
            hull,
            layers: board.ring_layers(id),
            net: pad.net,
            footprint: Some(pad.footprint),
            introduced: moved[pad.footprint.idx()],
        });
    }
    for (i, t) in board.tracks.iter().enumerate() {
        let hull = t.hull();
        v.push(CopperItem {
            item: ItemRef::Track(u32::try_from(i).unwrap_or(u32::MAX)),
            bbox: hull.bbox(),
            hull,
            layers: LayerSet::single(t.layer),
            net: t.net,
            footprint: None,
            introduced: t.origin == Origin::Routed,
        });
    }
    // Arcs: one item per covering capsule (a convex superset of the arc copper, INV-DRC-1).
    for (i, arc) in board.arcs.iter().enumerate() {
        for hull in arc.hulls() {
            v.push(CopperItem {
                item: ItemRef::Arc(idx(i)),
                bbox: hull.bbox(),
                hull,
                layers: LayerSet::single(arc.layer),
                net: arc.net,
                footprint: None,
                introduced: arc.origin == Origin::Routed,
            });
        }
    }
    for (i, via) in board.vias.iter().enumerate() {
        let hull = via.hull();
        v.push(CopperItem {
            item: ItemRef::Via(u32::try_from(i).unwrap_or(u32::MAX)),
            bbox: hull.bbox(),
            hull,
            layers: via.layers,
            net: via.net,
            footprint: None,
            introduced: via.origin == Origin::Routed,
        });
    }
    v
}

/// [`copper_items`] without the rings that KiCad leaves out ([`Rings::Used`]). Not for the
/// router: new copper of the net brings a ring back.
#[must_use]
pub fn existing_copper(board: &Board) -> Vec<CopperItem> {
    let mut items = copper_items(board);
    let thin: Vec<(usize, LayerSet)> = items
        .iter()
        .enumerate()
        .filter_map(|(i, it)| match rings_of(board, it.item) {
            Rings::Used { keep } => Some((i, keep)),
            Rings::Every => None,
        })
        .collect();
    if thin.is_empty() {
        return items;
    }
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);
    let fills = zones::fill_polys(board);
    let rings: Vec<(usize, LayerSet)> = thin
        .into_par_iter()
        .map(|(i, keep)| {
            let it = &items[i];
            let mut layers = LayerSet(keep.0 & it.layers.0);
            for k in grid.query(it.bbox, &boxes) {
                let o = &items[k as usize];
                // A ring alone brings no other ring back.
                let meets = o.net == it.net
                    && o.item != it.item
                    && rings_of(board, o.item) == Rings::Every
                    && o.hull.clearance_violated(&it.hull, 1);
                if meets {
                    layers.0 |= it.layers.0 & o.layers.0;
                }
            }
            for f in fills.iter().filter(|f| f.net == it.net && it.layers.contains(f.layer)) {
                if !layers.contains(f.layer) && f.index.contains(it.bbox.center()) {
                    layers = layers.with(f.layer);
                }
            }
            (i, layers)
        })
        .collect();
    for (i, layers) in rings {
        items[i].layers = layers;
    }
    items
}

fn rings_of(board: &Board, item: ItemRef) -> Rings {
    match item {
        ItemRef::Via(i) => board.vias[i as usize].rings,
        ItemRef::Pad(p) => board.pad(p).rings,
        _ => Rings::Every,
    }
}

/// Uniform bucket grid over bounding boxes; yields each candidate pair exactly once.
#[derive(Debug)]
pub struct BucketGrid {
    origin: Point,
    cell: Coord,
    nx: i64,
    ny: i64,
    cells: Vec<Vec<u32>>,
}

impl BucketGrid {
    /// Builds a grid over `boxes` (already inflated by the caller as needed).
    #[must_use]
    pub fn new(boxes: &[Rect], cell: Coord) -> Self {
        let cell = cell.max(1);
        let all = boxes
            .iter()
            .copied()
            .reduce(Rect::union)
            .unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN));
        let nx = (all.width() / cell + 1).clamp(1, 4096);
        let ny = (all.height() / cell + 1).clamp(1, 4096);
        let cell = cell.max(all.width() / nx + 1).max(all.height() / ny + 1);
        let mut g = Self { origin: all.min, cell, nx, ny, cells: Vec::new() };
        #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
        {
            g.cells = vec![Vec::new(); (nx * ny) as usize];
        }
        for (i, b) in boxes.iter().enumerate() {
            let (x0, y0, x1, y1) = g.range(*b);
            for cy in y0..=y1 {
                for cx in x0..=x1 {
                    #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
                    g.cells[(cy * nx + cx) as usize].push(u32::try_from(i).unwrap_or(u32::MAX));
                }
            }
        }
        g
    }

    fn range(&self, b: Rect) -> (i64, i64, i64, i64) {
        let f = |v: Coord, o: Coord, n: i64| ((v - o).div_euclid(self.cell)).clamp(0, n - 1);
        (
            f(b.min.x, self.origin.x, self.nx),
            f(b.min.y, self.origin.y, self.ny),
            f(b.max.x, self.origin.x, self.nx),
            f(b.max.y, self.origin.y, self.ny),
        )
    }

    fn cell_of(&self, p: Point) -> (i64, i64) {
        let (x, y, _, _) = self.range(Rect::new(p, p));
        (x, y)
    }

    /// Candidate pairs `(i, j)` with `i < j` whose boxes intersect, each exactly once.
    #[must_use]
    pub fn pairs(&self, boxes: &[Rect]) -> Vec<(u32, u32)> {
        let mut out: Vec<(u32, u32)> = (0..self.cells.len())
            .into_par_iter()
            .flat_map_iter(|ci| {
                let cell = &self.cells[ci];
                let mut local = Vec::new();
                #[allow(clippy::cast_possible_wrap)]
                let (cx, cy) = (ci as i64 % self.nx, ci as i64 / self.nx);
                for (k, &i) in cell.iter().enumerate() {
                    for &j in &cell[k + 1..] {
                        let (a, b) = (boxes[i as usize], boxes[j as usize]);
                        if !a.intersects(b) {
                            continue;
                        }
                        // Report the pair only in the cell holding the min corner of the overlap.
                        let m = Point::new(a.min.x.max(b.min.x), a.min.y.max(b.min.y));
                        if self.cell_of(m) == (cx, cy) {
                            local.push(if i < j { (i, j) } else { (j, i) });
                        }
                    }
                }
                local
            })
            .collect();
        out.sort_unstable();
        out
    }

    /// Indices whose boxes intersect `q` (deduplicated, sorted).
    #[must_use]
    pub fn query(&self, q: Rect, boxes: &[Rect]) -> Vec<u32> {
        let (x0, y0, x1, y1) = self.range(q);
        let mut v = Vec::new();
        for cy in y0..=y1 {
            for cx in x0..=x1 {
                #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
                for &i in &self.cells[(cy * self.nx + cx) as usize] {
                    if boxes[i as usize].intersects(q) {
                        v.push(i);
                    }
                }
            }
        }
        v.sort_unstable();
        v.dedup();
        v
    }
}

fn mid(a: Rect, b: Rect) -> Point {
    let lo = Point::new(a.min.x.max(b.min.x), a.min.y.max(b.min.y));
    let hi = Point::new(a.max.x.min(b.max.x), a.max.y.min(b.max.y));
    Point::new(lo.x / 2 + hi.x / 2, lo.y / 2 + hi.y / 2)
}

/// An arc is covered by several capsules; collapse the violations of its pieces that share
/// (kind, items, layer) into the worst one. Input must be sorted; violations without an
/// arc are never touched.
fn dedup_arc_pieces(violations: &mut Vec<Violation>) {
    let involves_arc =
        |v: &Violation| matches!(v.a, ItemRef::Arc(_)) || matches!(v.b, Some(ItemRef::Arc(_)));
    let mut out: Vec<Violation> = Vec::with_capacity(violations.len());
    for v in violations.drain(..) {
        if involves_arc(&v)
            && let Some(last) = out.last_mut()
            && (last.kind, last.a, last.b, last.layer) == (v.kind, v.a, v.b, v.layer)
        {
            if v.actual < last.actual {
                *last = v;
            }
            continue;
        }
        out.push(v);
    }
    *violations = out;
}

/// Rule-evaluation context of a board item (`A.Type`, `A.NetName`, ...).
#[must_use]
pub fn item_ctx(board: &Board, item: ItemRef, net: NetId) -> ItemCtx<'static> {
    let kind = match item {
        ItemRef::Pad(_) => ItemType::Pad,
        ItemRef::Via(_) => ItemType::Via,
        ItemRef::Footprint(_) => ItemType::Footprint,
        ItemRef::Track(_)
        | ItemRef::Arc(_)
        | ItemRef::Keepout(_)
        | ItemRef::Zone(_)
        | ItemRef::BoardEdge => ItemType::Track,
    };
    let ctx = ItemCtx::new(net, kind);
    match item {
        ItemRef::Pad(p) => ItemCtx {
            own_clearance: board.own_clearance(p),
            ..ctx.in_footprint(board.pad(p).footprint)
        },
        ItemRef::Footprint(f) => ctx.in_footprint(f),
        _ => ctx,
    }
}

fn first_common_layer(a: LayerSet, b: LayerSet) -> Option<LayerId> {
    LayerSet(a.0 & b.0).iter().next()
}

/// Runs the full DRC.
#[must_use]
pub fn check(board: &Board, cfg: &DrcConfig) -> DrcReport {
    let items = existing_copper(board);
    let mut violations = Vec::new();
    let r = &board.rules;
    let max_req = max_copper_clearance(board)
        .max(r.hole_clearance)
        .max(r.effective_hole_to_hole())
        .max(r.max_custom_min(ConstraintKind::HoleClearance));
    let inflate = (max_req + 1) / 2 + 1;
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox.inflate(inflate)).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);

    if cfg.copper {
        violations.extend(check_copper(board, cfg, &items, &grid, &boxes));
    }
    if cfg.edge {
        violations.extend(check_edges(board, &items));
    }
    if cfg.holes {
        violations.extend(check_holes(board, &items));
    }
    if cfg.copper {
        violations.extend(zones::check_fills(board, &items));
        violations.extend(thermal::check_starved_thermals(board, &items));
    }
    if cfg.keepouts {
        violations.extend(check_keepouts(board, &items));
        violations.extend(check_disallow(board, &items));
    }
    if cfg.courtyards {
        violations.extend(check_courtyards(board));
    }
    if cfg.sizes {
        violations.extend(check_sizes(board));
    }
    violations.sort_by(|a, b| {
        (a.kind, a.a, a.b, a.layer).cmp(&(b.kind, b.a, b.b, b.layer)).then(a.at.cmp(&b.at))
    });
    dedup_arc_pieces(&mut violations);
    apply_severity(board, &mut violations);
    let connectivity = if cfg.connectivity {
        connectivity::analyse(board, &items)
    } else {
        Connectivity::default()
    };
    DrcReport { violations, connectivity }
}

/// Constraint a violation kind is governed by (`None` = not a custom-rule constraint).
const fn constraint_of(kind: ViolationKind) -> Option<ConstraintKind> {
    Some(match kind {
        ViolationKind::Clearance => ConstraintKind::Clearance,
        ViolationKind::EdgeClearance => ConstraintKind::EdgeClearance,
        ViolationKind::HoleClearance => ConstraintKind::HoleClearance,
        ViolationKind::HoleToHole => ConstraintKind::HoleToHole,
        ViolationKind::TrackWidth | ViolationKind::TrackWidthMax => ConstraintKind::TrackWidth,
        ViolationKind::ViaDiameter | ViolationKind::ViaDiameterMax => ConstraintKind::ViaDiameter,
        ViolationKind::ViaDrill
        | ViolationKind::ViaDrillMax
        | ViolationKind::PadDrill
        | ViolationKind::PadDrillMax => ConstraintKind::HoleSize,
        ViolationKind::AnnularWidth | ViolationKind::AnnularWidthMax => {
            ConstraintKind::AnnularWidth
        }
        _ => return None,
    })
}

/// Net of a board item (`NetId::NONE` for items without one).
fn net_of(board: &Board, item: ItemRef) -> NetId {
    let at = |i: u32| usize::try_from(i).unwrap_or(usize::MAX);
    match item {
        ItemRef::Pad(id) => board.pad(id).net,
        ItemRef::Track(i) => board.tracks.get(at(i)).map_or(NetId::NONE, |t| t.net),
        ItemRef::Arc(i) => board.arcs.get(at(i)).map_or(NetId::NONE, |t| t.net),
        ItemRef::Via(i) => board.vias.get(at(i)).map_or(NetId::NONE, |v| v.net),
        _ => NetId::NONE,
    }
}

/// Re-classifies violations by the `(severity ..)` of the custom rule that governs them:
/// warnings stay in the report as non-errors, `ignore` / `exclusion` drop them.
fn apply_severity(board: &Board, violations: &mut Vec<Violation>) {
    if board.rules.custom.is_empty() {
        return;
    }
    violations.retain_mut(|v| {
        let Some(severity) = severity_of(board, v) else { return true };
        v.severity = severity;
        !v.severity.is_suppressed()
    });
}

/// Severity the custom rules give `v` (`None`: no rule kind governs it).
fn severity_of(board: &Board, v: &Violation) -> Option<Severity> {
    let ctx = |item: ItemRef| {
        let c = item_ctx(board, item, net_of(board, item));
        v.layer.map_or(c, |l| c.on(l))
    };
    let kind = constraint_of(v.kind).filter(|_| !board.rules.custom.is_empty())?;
    let b = v.b.filter(|b| *b != ItemRef::BoardEdge).map(ctx);
    Some(board.rules.severity_for(board, kind, &ctx(v.a), b.as_ref()))
}

/// The largest clearance any two copper items of `board` may have to keep.
#[must_use]
pub fn max_copper_clearance(board: &Board) -> Coord {
    let rules = &board.rules;
    let custom = rules.max_custom_min(ConstraintKind::Clearance);
    rules.max_clearance().max(custom).max(board.max_own_clearance())
}

/// `true` if [`check`] would report an introduced copper error (clearance or short) between
/// an item `of` selects and any other: for a few items far cheaper than the full check.
#[must_use]
pub fn copper_clash(board: &Board, cfg: &DrcConfig, of: impl Fn(&CopperItem) -> bool) -> bool {
    if !cfg.copper {
        return false;
    }
    let items = copper_items(board);
    let reach = max_copper_clearance(board) + 1;
    let is_error =
        |v: &Violation| v.introduced && severity_of(board, v).is_none_or(|s| s == Severity::Error);
    items.iter().enumerate().filter(|(_, a)| of(a)).any(|(i, a)| {
        let near = a.bbox.inflate(reach);
        items.iter().enumerate().filter(|(_, b)| near.intersects(b.bbox)).any(|(j, b)| {
            // In the full check's order: a rule may tell the two items apart.
            let (a, b) = if i < j { (a, b) } else { (b, a) };
            copper_violation(board, cfg, a, b).as_ref().is_some_and(is_error)
        })
    })
}

fn check_copper(
    board: &Board,
    cfg: &DrcConfig,
    items: &[CopperItem],
    grid: &BucketGrid,
    boxes: &[Rect],
) -> Vec<Violation> {
    grid.pairs(boxes)
        .into_par_iter()
        .filter_map(|(i, j)| copper_violation(board, cfg, &items[i as usize], &items[j as usize]))
        .collect()
}

/// By how much KiCad lets copper miss its clearance (nm). Only copper that was on the board
/// before gets it: what ferroute adds keeps the whole distance.
const KICAD_TOLERANCE: Coord = 500;

/// The clearance violation between two copper items, if any (severity not yet applied).
fn copper_violation(
    board: &Board,
    cfg: &DrcConfig,
    a: &CopperItem,
    b: &CopperItem,
) -> Option<Violation> {
    if (a.net == b.net && a.net != NetId::NONE) || a.item == b.item {
        return None;
    }
    if !a.layers.intersects(b.layers) {
        return None;
    }
    if cfg.skip_intra_footprint_pads && a.footprint.is_some() && a.footprint == b.footprint {
        return None;
    }
    let own = a.own_clearance(board).max(b.own_clearance(board));
    let req = if let Some(own) = own {
        own
    } else if board.rules.custom.is_empty() {
        board.clearance_between(a.net, b.net)
    } else {
        board.rules.clearance_for_layers(
            board,
            &item_ctx(board, a.item, a.net).shaped(&a.hull),
            &item_ctx(board, b.item, b.net).shaped(&b.hull),
            LayerSet(a.layers.0 & b.layers.0),
        )
    };
    let introduced = a.introduced || b.introduced;
    let slack = if introduced { 0 } else { KICAD_TOLERANCE.min(req) };
    if !a.hull.clearance_violated(&b.hull, req - slack) {
        return None;
    }
    let overlap = a.hull.clearance_violated(&b.hull, 0);
    Some(Violation {
        kind: if overlap { ViolationKind::Short } else { ViolationKind::Clearance },
        a: a.item,
        b: Some(b.item),
        layer: first_common_layer(a.layers, b.layers),
        at: mid(a.bbox, b.bbox),
        actual: a.hull.distance(&b.hull),
        required: req,
        introduced,
        severity: Severity::Error,
    })
}

fn check_edges(board: &Board, items: &[CopperItem]) -> Vec<Violation> {
    let edge_req = |it: &CopperItem| {
        if board.rules.custom.is_empty() {
            board.rules.edge_clearance
        } else {
            let ctx = item_ctx(board, it.item, it.net).shaped(&it.hull);
            let mut ls = it.layers.iter();
            let first = ls.next().map_or(ctx, |l| ctx.on(l));
            std::iter::once(board.rules.edge_clearance_for(board, &first))
                .chain(ls.map(|l| board.rules.edge_clearance_for(board, &ctx.on(l))))
                .max()
                .unwrap_or(0)
        }
    };
    items
        .par_iter()
        .filter(|it| !board.outline.admits(&it.hull, edge_req(it)))
        .map(|it| Violation {
            kind: ViolationKind::EdgeClearance,
            a: it.item,
            b: Some(ItemRef::BoardEdge),
            layer: it.layers.iter().next(),
            at: it.bbox.center(),
            actual: board
                .outline
                .outer
                .edges()
                .map(|e| it.hull.distance(&Hull::capsule(e.a, e.b, 0)))
                .fold(f64::INFINITY, f64::min),
            required: edge_req(it),
            introduced: it.introduced,
            severity: Severity::Error,
        })
        .collect()
}

struct Hole {
    item: ItemRef,
    hull: Hull,
    /// Copper layers the hole passes through (a blind via's hole ends at its span).
    layers: LayerSet,
    net: NetId,
    introduced: bool,
}

fn holes(board: &Board, items: &[CopperItem]) -> Vec<Hole> {
    let mut v = Vec::new();
    for id in board.pad_ids() {
        let pad = board.pad(id);
        if let Some(d) = pad.drill {
            let moved =
                board.footprint(pad.footprint).placement != board.footprint(pad.footprint).original;
            v.push(Hole {
                item: ItemRef::Pad(id),
                hull: board
                    .footprint_pad_hole(id)
                    .unwrap_or_else(|| Hull::disk(board.pad_position(id), d.diameter / 2)),
                layers: board.all_layers(),
                net: pad.net,
                introduced: moved,
            });
        }
    }
    for (i, via) in board.vias.iter().enumerate() {
        let _ = items;
        v.push(Hole {
            item: ItemRef::Via(u32::try_from(i).unwrap_or(u32::MAX)),
            hull: Hull::disk(via.pos, via.drill / 2),
            layers: via.layers,
            net: via.net,
            introduced: via.origin == Origin::Routed,
        });
    }
    v
}

fn check_holes(board: &Board, items: &[CopperItem]) -> Vec<Violation> {
    let hs = holes(board, items);
    let r = &board.rules;
    let mut out = Vec::new();
    // A via that touches a net tie from its own net's pad. KiCad lets the hole of some that
    // overlap the tie pass; new ones never get that near.
    for (i, v) in board.vias.iter().enumerate() {
        let hole = Hull::disk(v.pos, v.drill / 2);
        let introduced = v.origin == Origin::Routed;
        let Some(z) = board.hole_near_tie(v.layers, &hole) else { continue };
        let tie = || board.zones[z as usize].fill_polys().filter(|(l, _)| v.layers.contains(*l));
        let on_tie = |h: &Hull| tie().any(|(_, p)| p.hull_violates(h, 0));
        if !introduced && on_tie(&v.hull()) && !on_tie(&hole) {
            continue;
        }
        let gap = |p: &ferroute_geom::Polygon| {
            let edges = p.edges().map(|e| hole.distance(&Hull::capsule(e.a, e.b, 0)));
            if p.contains(v.pos) { 0.0 } else { edges.fold(f64::INFINITY, f64::min) }
        };
        out.push(Violation {
            kind: ViolationKind::HoleClearance,
            a: ItemRef::Via(u32::try_from(i).unwrap_or(u32::MAX)),
            b: Some(ItemRef::Zone(z)),
            layer: tie().next().map(|(l, _)| l),
            at: v.pos,
            actual: tie().map(|(_, p)| gap(p)).fold(f64::INFINITY, f64::min),
            required: r.hole_clearance,
            introduced,
            severity: Severity::Error,
        });
    }
    // Hole-to-hole (net independent).
    let reach_h2h = r.effective_hole_to_hole();
    let hb: Vec<Rect> = hs.iter().map(|h| h.hull.bbox().inflate(reach_h2h / 2 + 1)).collect();
    let hg = BucketGrid::new(&hb, 2_000_000);
    for (i, j) in hg.pairs(&hb) {
        let (a, b) = (&hs[i as usize], &hs[j as usize]);
        let req = if r.custom.is_empty() {
            r.hole_to_hole
        } else {
            r.hole_to_hole_for(
                board,
                &item_ctx(board, a.item, a.net).shaped(&a.hull),
                &item_ctx(board, b.item, b.net).shaped(&b.hull),
            )
        };
        if a.hull.clearance_violated(&b.hull, req) {
            out.push(Violation {
                kind: ViolationKind::HoleToHole,
                a: a.item,
                b: Some(b.item),
                layer: None,
                at: mid(a.hull.bbox(), b.hull.bbox()),
                actual: a.hull.distance(&b.hull),
                required: req,
                introduced: a.introduced || b.introduced,
                severity: Severity::Error,
            });
        }
    }
    // Copper-to-hole for copper of other nets.
    let cb: Vec<Rect> = items.iter().map(|it| it.bbox).collect();
    let cg = BucketGrid::new(&cb, 2_000_000);
    for h in &hs {
        let reach = r.hole_clearance.max(r.max_custom_min(ConstraintKind::HoleClearance));
        for k in cg.query(h.hull.bbox().inflate(reach + 1), &cb) {
            let it = &items[k as usize];
            if it.item == h.item
                || (it.net == h.net && it.net != NetId::NONE)
                || !it.layers.intersects(h.layers)
            {
                continue;
            }
            let req = if r.custom.is_empty() {
                r.hole_clearance
            } else {
                r.hole_clearance_for(
                    board,
                    &item_ctx(board, h.item, h.net).shaped(&h.hull),
                    &item_ctx(board, it.item, it.net).shaped(&it.hull),
                )
            };
            // KiCad tests a pad's copper against another item's hole only for a positive
            // hole clearance (`doTestHole` is guarded by `clearance > 0`); tracks are
            // tested even at 0 because they cannot lie inside a hole.
            if req <= 0 && matches!(it.item, ItemRef::Pad(_)) {
                continue;
            }
            if it.hull.clearance_violated(&h.hull, req) {
                out.push(Violation {
                    kind: ViolationKind::HoleClearance,
                    a: h.item,
                    b: Some(it.item),
                    layer: it.layers.iter().next(),
                    at: h.hull.anchor(),
                    actual: it.hull.distance(&h.hull),
                    required: req,
                    introduced: h.introduced || it.introduced,
                    severity: Severity::Error,
                });
            }
        }
    }
    out
}

fn check_keepouts(board: &Board, items: &[CopperItem]) -> Vec<Violation> {
    let mut out = Vec::new();
    for (ki, k) in board.keepouts.iter().enumerate() {
        let kref = ItemRef::Keepout(u32::try_from(ki).unwrap_or(u32::MAX));
        for it in items {
            let forbidden = match it.item {
                ItemRef::Track(_) | ItemRef::Arc(_) => k.no_tracks,
                ItemRef::Via(_) => k.no_vias,
                ItemRef::Pad(_) => k.no_pads,
                _ => false,
            };
            if forbidden && it.layers.intersects(k.layers) && k.area.hull_violates(&it.hull, 0) {
                out.push(Violation {
                    kind: ViolationKind::Keepout,
                    a: it.item,
                    b: Some(kref),
                    layer: first_common_layer(it.layers, k.layers),
                    at: it.bbox.center(),
                    actual: 0.0,
                    required: 0,
                    introduced: it.introduced,
                    severity: Severity::Error,
                });
            }
        }
        if k.no_footprints {
            for (fi, fp) in board.footprints.iter().enumerate() {
                let fid = FootprintId(u32::try_from(fi).unwrap_or(u32::MAX));
                if k.bars_footprint(fid, fp.side, board.layer_count())
                    && fp.courtyards().iter().any(|c| c.intersects(&k.area))
                {
                    out.push(Violation {
                        kind: ViolationKind::Keepout,
                        a: ItemRef::Footprint(fid),
                        b: Some(kref),
                        layer: None,
                        at: fp.placement.pos,
                        actual: 0.0,
                        required: 0,
                        introduced: fp.placement != fp.original,
                        severity: Severity::Error,
                    });
                }
            }
        }
    }
    out
}

/// Items where a `disallow` rule bars them. Reported as keep-outs numbered after the
/// board's own ([`Board::keepouts`]).
fn check_disallow(board: &Board, items: &[CopperItem]) -> Vec<Violation> {
    let mut out = Vec::new();
    for (ki, k) in board.rule_keepouts.iter().enumerate().filter(|(_, k)| !k.routing_only) {
        let index = u32::try_from(board.keepouts.len() + ki).unwrap_or(u32::MAX);
        let mut hit = |a: ItemRef, layer: Option<LayerId>, at: Point, introduced: bool| {
            out.push(Violation {
                kind: ViolationKind::Keepout,
                a,
                b: Some(ItemRef::Keepout(index)),
                layer,
                at,
                actual: 0.0,
                required: 0,
                introduced,
                severity: k.severity,
            });
        };
        for it in items {
            let barred = match it.item {
                ItemRef::Track(_) | ItemRef::Arc(_) => k.items.tracks,
                ItemRef::Via(_) => k.items.vias,
                ItemRef::Pad(_) => k.items.pads,
                _ => false,
            };
            let barred = barred
                && it.layers.intersects(k.layers)
                && k.bars_net(it.net)
                && !matches!(it.item, ItemRef::Pad(p) if !k.bars_part(board.pad(p).footprint));
            if barred && k.touches(&it.hull) {
                let layer = first_common_layer(it.layers, k.layers);
                hit(it.item, layer, it.bbox.center(), it.introduced);
            }
        }
        for (fi, fp) in board.footprints.iter().enumerate().filter(|_| k.items.footprints) {
            let fid = FootprintId(u32::try_from(fi).unwrap_or(u32::MAX));
            if k.bars_footprint(fid, fp.side, board.layer_count())
                && fp.courtyards().iter().any(|c| c.intersects(&k.area))
            {
                hit(ItemRef::Footprint(fid), None, fp.placement.pos, fp.placement != fp.original);
            }
        }
    }
    out
}

/// `true` when two courtyards overlap for KiCad (`courtyards_overlap`), which moves each of
/// them in by [`ferroute_board::regions::COURTYARD_DEPTH_NM`] first. An outline too fine for
/// that counts as drawn, where touching is no overlap if both are convex.
fn courtyards_overlap(a: &ferroute_geom::Polygon, b: &ferroute_geom::Polygon) -> bool {
    fn convex(p: &ferroute_geom::Polygon) -> bool {
        let n = p.pts.len();
        let mut sign = 0i128;
        for i in 0..n {
            let (u, v, w) = (p.pts[i], p.pts[(i + 1) % n], p.pts[(i + 2) % n]);
            let c = i128::from(v.x - u.x) * i128::from(w.y - v.y)
                - i128::from(v.y - u.y) * i128::from(w.x - v.x);
            if c != 0 {
                if sign != 0 && (c > 0) != (sign > 0) {
                    return false;
                }
                sign = c;
            }
        }
        true
    }
    // `p` separates when every vertex of `o` lies on or beyond one of its edges.
    fn separated_by(p: &ferroute_geom::Polygon, o: &ferroute_geom::Polygon) -> bool {
        let n = p.pts.len();
        let ccw = p.area2() > 0;
        (0..n).any(|i| {
            let (u, v) = (p.pts[i], p.pts[(i + 1) % n]);
            o.pts.iter().all(|&q| {
                let c = i128::from(v.x - u.x) * i128::from(q.y - u.y)
                    - i128::from(v.y - u.y) * i128::from(q.x - u.x);
                if ccw { c <= 0 } else { c >= 0 }
            })
        })
    }
    if a.pts.len() < 3 || b.pts.len() < 3 {
        return false;
    }
    if !a.intersects(b) {
        return false;
    }
    let core = |p: &ferroute_geom::Polygon| p.inset(ferroute_board::regions::COURTYARD_DEPTH_NM);
    if let Some((a, b)) = core(a).zip(core(b)) {
        return a.intersects(&b);
    }
    !(convex(a) && convex(b) && (separated_by(a, b) || separated_by(b, a)))
}

/// Courtyard overlap between footprints on the same side (exact polygon test).
#[must_use]
pub fn check_courtyards(board: &Board) -> Vec<Violation> {
    let cys: Vec<_> = board.footprints.iter().map(ferroute_board::Footprint::courtyards).collect();
    let boxes: Vec<Rect> = cys
        .iter()
        .map(|c| c.iter().filter_map(ferroute_geom::Polygon::bbox).reduce(Rect::union))
        .map(|b| b.unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN)))
        .collect();
    let grid = BucketGrid::new(&boxes, 5_000_000);
    grid.pairs(&boxes)
        .into_iter()
        .filter_map(|(i, j)| {
            let (fa, fb) = (&board.footprints[i as usize], &board.footprints[j as usize]);
            if fa.side != fb.side
                || !fa.has_courtyard
                || !fb.has_courtyard
                || !cys[i as usize]
                    .iter()
                    .any(|a| cys[j as usize].iter().any(|b| courtyards_overlap(a, b)))
            {
                return None;
            }
            Some(Violation {
                kind: ViolationKind::CourtyardOverlap,
                a: ItemRef::Footprint(FootprintId(i)),
                b: Some(ItemRef::Footprint(FootprintId(j))),
                layer: Some(LayerId(if fa.side == Side::Front {
                    0
                } else {
                    board.layer_count().saturating_sub(1)
                })),
                at: mid(boxes[i as usize], boxes[j as usize]),
                actual: 0.0,
                required: 0,
                introduced: fa.placement != fa.original || fb.placement != fb.original,
                severity: Severity::Error,
            })
        })
        .collect()
}

fn check_sizes(board: &Board) -> Vec<Violation> {
    let r = &board.rules;
    let custom = !r.custom.is_empty();
    let track_min = |net: NetId, layer: LayerId| {
        if custom {
            r.min_track_width_for(board, &ItemCtx::new(net, ItemType::Track).on(layer))
        } else {
            r.min_track_width
        }
    };
    let mut out = Vec::new();
    let track_max = |net: NetId, layer: LayerId| {
        if custom {
            let ctx = ItemCtx::new(net, ItemType::Track).on(layer);
            r.max_limit_for(board, ConstraintKind::TrackWidth, &ctx, None)
        } else {
            None
        }
    };
    let mut width_check =
        |item: ItemRef, at: Point, width: Coord, net: NetId, layer: LayerId, origin: Origin| {
            let req = track_min(net, layer);
            if width < req {
                out.push(size_violation(ViolationKind::TrackWidth, item, at, width, req, origin));
            }
            if let Some(mx) = track_max(net, layer).filter(|&mx| width > mx) {
                out.push(size_violation(ViolationKind::TrackWidthMax, item, at, width, mx, origin));
            }
        };
    for (i, t) in board.tracks.iter().enumerate() {
        width_check(ItemRef::Track(idx(i)), t.start, t.width, t.net, t.layer, t.origin);
    }
    for (i, t) in board.arcs.iter().enumerate() {
        width_check(ItemRef::Arc(idx(i)), t.start, t.width, t.net, t.layer, t.origin);
    }
    for (i, v) in board.vias.iter().enumerate() {
        let hull = v.hull();
        let mut ctx = ItemCtx::new(v.net, ItemType::Via).shaped(&hull);
        if let Some(l) = v.layers.iter().next() {
            ctx = ctx.on(l);
        }
        let (min_d, min_drill) = if v.kind == ViaKind::Micro {
            // Microvias are laser drilled: they have their own (smaller) minimum sizes.
            (r.min_microvia_diameter, r.min_microvia_drill)
        } else if custom {
            (r.min_via_diameter_for(board, &ctx), r.min_hole_size_for(board, &ctx))
        } else {
            (r.min_via_diameter, r.min_via_drill)
        };
        if !span_fits_kind(v, board.layer_count()) {
            out.push(Violation {
                kind: ViolationKind::ViaSpan,
                a: ItemRef::Via(idx(i)),
                b: None,
                layer: None,
                at: v.pos,
                actual: 0.0,
                required: 0,
                introduced: v.origin == Origin::Routed,
                severity: Severity::Error,
            });
        }
        if v.diameter < min_d {
            out.push(size_violation(
                ViolationKind::ViaDiameter,
                ItemRef::Via(idx(i)),
                v.pos,
                v.diameter,
                min_d,
                v.origin,
            ));
        }
        if v.drill < min_drill {
            out.push(size_violation(
                ViolationKind::ViaDrill,
                ItemRef::Via(idx(i)),
                v.pos,
                v.drill,
                min_drill,
                v.origin,
            ));
        }
        if custom {
            let at = ItemRef::Via(idx(i));
            let max_of = |k| r.max_limit_for(board, k, &ctx, None);
            for (kind, actual, mx) in [
                (ViolationKind::ViaDiameterMax, v.diameter, max_of(ConstraintKind::ViaDiameter)),
                (ViolationKind::ViaDrillMax, v.drill, max_of(ConstraintKind::HoleSize)),
            ] {
                if let Some(mx) = mx.filter(|&m| actual > m) {
                    out.push(size_violation(kind, at, v.pos, actual, mx, v.origin));
                }
            }
        }
        if custom || r.min_annular > 0 {
            let ring = (v.diameter - v.drill) / 2;
            out.extend(annular_violations(
                board,
                &ctx,
                ItemRef::Via(idx(i)),
                v.pos,
                ring,
                v.origin,
            ));
        }
    }
    if custom || r.min_annular > 0 {
        out.extend(pad_hole_violations(board));
    }
    out
}

/// Annular-ring violations of one ring width: the board's minimum, or a custom rule's `min` / `max`.
fn annular_violations(
    board: &Board,
    ctx: &ItemCtx<'_>,
    item: ItemRef,
    at: Point,
    ring: Coord,
    origin: Origin,
) -> Vec<Violation> {
    let r = &board.rules;
    let mut out = Vec::new();
    let ring_min = r.min_annular_for(board, ctx);
    if ring < ring_min {
        out.push(size_violation(ViolationKind::AnnularWidth, item, at, ring, ring_min, origin));
    }
    if let Some(mx) =
        r.max_limit_for(board, ConstraintKind::AnnularWidth, ctx, None).filter(|&m| ring > m)
    {
        out.push(size_violation(ViolationKind::AnnularWidthMax, item, at, ring, mx, origin));
    }
    out
}

/// Custom `hole_size` / `annular_width` rules for pad holes. Pads of a footprint ferroute
/// moved count as introduced. Pads whose copper is an arbitrary convex polygon have no
/// well-defined ring and are only checked for hole size.
fn pad_hole_violations(board: &Board) -> Vec<Violation> {
    let r = &board.rules;
    let mut out = Vec::new();
    for id in board.pad_ids() {
        let pad = board.pad(id);
        let Some(d) = pad.drill else { continue };
        let dd = d.min_dimension(); // a slot is judged by its width
        let fp = board.footprint(pad.footprint);
        let origin = if fp.placement != fp.original { Origin::Routed } else { Origin::Existing };
        let at = board.pad_position(id);
        let item = ItemRef::Pad(id);
        let ctx = ItemCtx::new(pad.net, ItemType::Pad).in_footprint(pad.footprint);
        let min = r.custom_min_for(board, ConstraintKind::HoleSize, &ctx, None);
        if dd < min {
            out.push(size_violation(ViolationKind::PadDrill, item, at, dd, min, origin));
        }
        if let Some(mx) =
            r.max_limit_for(board, ConstraintKind::HoleSize, &ctx, None).filter(|&m| dd > m)
        {
            out.push(size_violation(ViolationKind::PadDrillMax, item, at, dd, mx, origin));
        }
        if d.plated
            && let Some(m) = dfm::pad_min_dimension(&pad.shape)
        {
            out.extend(annular_violations(
                board,
                &ctx,
                item,
                at,
                (m - d.min_dimension()) / 2,
                origin,
            ));
        }
    }
    out
}

/// `true` when the copper span of `v` is valid for its kind on a board of `layers` copper
/// layers: through = every layer; blind = one outer end, not through; buried = no outer
/// layer; micro = two adjacent layers, one of them outer.
fn span_fits_kind(v: &Via, layers: u8) -> bool {
    let ids: Vec<LayerId> = v.layers.iter().collect();
    let (Some(&lo), Some(&hi)) = (ids.first(), ids.last()) else { return false };
    let contiguous = usize::from(hi.0 - lo.0) + 1 == ids.len();
    let (first, last) = (lo.0 == 0, hi.0 + 1 == layers);
    contiguous
        && match v.kind {
            ViaKind::Through => true, // legacy boards may omit the keyword of partial spans
            ViaKind::Blind => first != last,
            ViaKind::Buried => !first && !last,
            ViaKind::Micro => (first || last) && ids.len() == 2,
        }
}

fn size_violation(
    kind: ViolationKind,
    a: ItemRef,
    at: Point,
    actual: Coord,
    required: Coord,
    origin: Origin,
) -> Violation {
    #[allow(clippy::cast_precision_loss)]
    let actual = actual as f64;
    Violation {
        kind,
        a,
        b: None,
        layer: None,
        at,
        actual,
        required,
        introduced: origin == Origin::Routed,
        severity: Severity::Error,
    }
}

fn idx(i: usize) -> u32 {
    u32::try_from(i).unwrap_or(u32::MAX)
}

/// Groups violations by kind (for summaries).
#[must_use]
pub fn summary(report: &DrcReport) -> FxHashMap<ViolationKind, usize> {
    let mut m = FxHashMap::default();
    for v in &report.violations {
        *m.entry(v.kind).or_insert(0) += 1;
    }
    m
}

#[cfg(test)]
mod custom_tests;
#[cfg(test)]
mod tests;

#[cfg(test)]
mod via_span_tests;
