// SPDX-License-Identifier: AGPL-3.0-only
//! # ferroute-router
//!
//! Negotiated-congestion (PathFinder, McMurchie & Ebeling 1995) router on a multi-layer
//! **octilinear** lattice, with:
//!
//! * exact per-class legality against fixed obstacles ([`legality`]),
//! * a reservation plan that makes inter-net clearance a *theorem* of the lattice
//!   ([`plan`]),
//! * pin access with exact stubs for off-grid pads ([`access`]),
//! * deterministic parallel batches whose result equals sequential routing
//!   ([`negotiate`]),
//! * and a final gate through the independent DRC oracle (`ferroute-drc`): copper that
//!   would introduce a violation is never emitted.
#![cfg_attr(test, allow(clippy::disallowed_methods))] // tests compare against std (INV-DET-3)

pub mod access;
pub mod batch;
pub mod blockers;
pub mod capdrop;
pub mod chamfer;
pub mod crit;
pub mod curves;
pub mod deadline;
pub mod detour;
pub mod diffpair;
pub mod direct;
pub mod emit;
pub mod ends;
pub mod escape;
pub mod giveway;
pub mod grid;
pub mod islandvia;
pub mod junction;
pub mod lean;
pub mod legality;
pub mod lns;
pub mod matched;
pub mod meander;
pub mod negotiate;
pub mod pairgeom;
pub mod pairmeander;
pub mod pairsec;
pub mod pairskew;
pub mod pairstub;
pub mod pairvia;
pub mod plan;
pub mod plane;
pub mod pour;
pub mod progress;
pub mod returnvia;
pub mod ring;
pub mod search;
pub mod shorten;
pub mod smooth;
pub mod spread;
pub mod straighten;
pub mod supply;
pub mod topo;
pub mod topology;
pub mod transition;
pub mod tune;
pub mod uncut;
pub mod vias;
pub mod vspan;
pub mod window;

use access::{Stub, Terminal, pad_terminals};
use ferroute_board::{Board, BoardEdit, LayerSet, NetId, PadId};
use ferroute_drc::{BucketGrid, DrcConfig, ItemRef, connectivity::UnionFind, copper_items};
use ferroute_geom::{Coord, Point, Rect};
use grid::Grid;
use legality::{AccelField, ClassLegality, Obstacles, allows};
use negotiate::{NegotiationConfig, NegotiationStats, NetJob, negotiate};
use plan::{Plan, default_pitch};
use rayon::prelude::*;
use search::Costs;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::time::Instant;

/// Which accelerator computes the obstacle distance field used to skip far-away sites.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Accel {
    /// Exact checks everywhere (reference behaviour).
    None,
    /// GPU if available, else multi-core CPU field.
    Auto,
    Cpu,
    Gpu,
}

/// Which routing core decides topology and geometry.
///
/// The library default is the lattice, the primitive the topological core builds on (its
/// fallback and best-of). The `ferroute` CLI, bench and IPC route default to
/// [`Core::Topo`], which the engine guards so it never ends at a higher weighted quality
/// cost than the lattice.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Core {
    /// Negotiated congestion on the octilinear lattice ([`negotiate`]).
    #[default]
    Lattice,
    /// Topological (rubber-band) routing: planar sketch on a Delaunay channel graph, then
    /// gridless octilinear geometry ([`topo`]); the lattice completes what it leaves open.
    Topo,
}

impl Core {
    /// Parses `lattice` / `topo` (case-insensitive).
    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "lattice" => Some(Self::Lattice),
            "topo" | "topological" => Some(Self::Topo),
            _ => None,
        }
    }
}

/// When a negotiation is followed by swaps (`negotiate::swap`).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum Swaps {
    /// Never: for re-routes of a few nets, which have little to swap and run many times.
    Off,
    /// After the first routing of the whole board, where there is a time limit. Swaps close
    /// connections faster than anything else that comes later, so they stand in for the other
    /// routings of the whole board, and what they leave open goes straight to the windows.
    /// Small boards ([`lns::LnsConfig::small_board`]) are swapped only where there is no time
    /// for those routings: they end better.
    #[default]
    Timed,
    /// Always.
    Always,
}

impl Swaps {
    /// The setting for every routing after the first one.
    #[must_use]
    pub const fn later(self) -> Self {
        match self {
            Self::Timed | Self::Off => Self::Off,
            Self::Always => Self::Always,
        }
    }
}

/// Router configuration.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RouterConfig {
    /// Routing core (library default [`Core::Lattice`]; the CLI, bench and IPC route default
    /// to [`Core::Topo`]).
    #[serde(default)]
    pub core: Core,
    /// Settings of the topological core ([`topo`]).
    #[serde(default)]
    pub topo: topo::TopoConfig,
    /// Pad break-out directions already used by fixed copper of the pad's own net (the
    /// topological core passes its own to the lattice fallback); empty by default.
    #[serde(skip)]
    pub taken_dirs: Vec<(PadId, ferroute_geom::Dir8)>,
    /// Lattice pitch (default: default-class track width + clearance).
    pub pitch: Option<Coord>,
    /// The same lattice with every pitch split in so many (2: four times the nodes), for a
    /// window whose connection has no way on the coarse one.
    #[serde(skip)]
    pub split_pitch: Coord,
    /// How many times finer the lattice is than `pitch`, or the pitch chosen for the board. What
    /// counts lattice steps (costs, search windows) keeps its length, and the coupled pairs
    /// their own lattice. `None`: as the engine sees fit, here 1.
    #[serde(default)]
    pub finer: Option<u32>,
    /// Pads may also be left beside the middle of a side, the trace running on to the centre
    /// inside the pad: for a window whose connection has no way otherwise.
    #[serde(skip)]
    pub side_entries: bool,
    /// A trace may also end inside a pad off its centre, as near to it as is legal: for a
    /// window whose connection has no way to the centre at all.
    #[serde(skip)]
    pub off_centre_ends: bool,
    /// A probe for a window ([`blockers::probe`]) looks for a way on the whole board instead of
    /// near the two ends: big copper areas may force a connection a long way round.
    #[serde(skip)]
    pub all_round: bool,
    /// Restrict routing to these copper layers (default: all routable layers).
    pub layers: Option<LayerSet>,
    pub max_iterations: u32,
    pub via_cost: f32,
    pub bend45_cost: f32,
    pub bend90_cost: f32,
    /// Extra cost for a bend immediately after a via (keeps vias in line with traces).
    pub via_turn_cost: f32,
    /// Penalty for a pad break-out with a short (< pitch) outward leg.
    pub kink_cost: f32,
    pub pres_fac_first: f32,
    pub pres_fac_mult: f32,
    pub hist_fac: f32,
    /// Initial search-window margin around a net's terminals (lattice steps).
    pub margin: u32,
    /// Seed for deterministic tie-breaking of the net order.
    pub seed: u64,
    pub accel: Accel,
    /// Route only these nets (default: all).
    pub nets: Option<Vec<NetId>>,
    /// After negotiation, a net in conflict keeps the connections that are not in conflict
    /// instead of giving up all of its routes. Off while a search compares whole routings (a
    /// net that is half there leaves the re-routes less to gain); [`lns::add_branches`] sets
    /// it for the last pass.
    #[serde(skip)]
    pub keep_branches: bool,
    /// A negotiation that makes no progress stops early, and the fewest nets give way
    /// ([`giveway`]) instead of the least important ones. Opens fewer connections on big
    /// boards; on small ones the windows that follow end worse from it.
    #[serde(skip)]
    pub fewest_give_way: bool,
    /// Whether the connections a negotiation leaves open are swapped for others until fewer
    /// are open (`negotiate::swap`).
    #[serde(skip)]
    pub swaps: Swaps,
    /// Route only inside this area (default: the whole board): the lattice covers nothing
    /// else, and pads outside do not count. Set by local window re-routes.
    #[serde(skip)]
    pub area: Option<Rect>,
    /// Nets routed first, in this order, before the usual HPWL+seed order.
    #[serde(default)]
    pub first: Vec<NetId>,
    /// Favoured track directions per layer ([`lean`]); `None` = none.
    #[serde(default)]
    pub lean: Option<lean::Lean>,
    /// Maximum number of detour-driven re-ordering rounds after the first pass.
    #[serde(default = "default_order_rounds")]
    pub order_rounds: u32,
    /// Allow vias inside same-net SMD pads (opt-in: such vias must be filled and capped,
    /// IPC-4761 type VII, an extra fabrication cost). Pins gain a via-in-pad break-out
    /// (priced like any via) and routed vias may be relocated into the pad centre.
    /// Off by default.
    #[serde(default)]
    pub via_in_pad: bool,
    /// With `via_in_pad`: at most this many vias inside pads (`None` = unlimited). Via-in-pad
    /// is a last resort: the board is routed without it first and only the nets that still
    /// fail may use it, kept only if that completes more nets.
    #[serde(default)]
    pub via_in_pad_budget: Option<u32>,
    /// With `via_in_pad`: price of a via inside a pad, in ordinary vias: a net that may use
    /// one still takes a via beside the pad where that costs less.
    #[serde(default = "default_via_in_pad_cost")]
    pub via_in_pad_cost: f32,
    /// Internal: restrict via-in-pad to these nets (set by the last-resort stage).
    #[serde(default)]
    pub via_in_pad_nets: Option<Vec<NetId>>,
    /// Allow a via inside an exposed pad ([`Board::is_exposed_pad`]: a QFN's centre pad,
    /// whose axes run into the pin rows), its only break-out. On by default; filled and
    /// capped like any via-in-pad. It is a repair: only the window re-route of an open
    /// connection at such a pad offers it ([`window::improve_windows`]), accepted only if
    /// more connections complete.
    #[serde(default = "default_true")]
    pub via_in_exposed_pads: bool,
    /// Allow a via inside a test pad ([`Board::is_test_pad`]). On by default: a test pad is
    /// only probed or hand-soldered, so the via needs no filling or capping (no extra
    /// fabrication cost) and is priced like any via.
    #[serde(default = "default_true")]
    pub via_in_test_pads: bool,
    /// Where a trace of the net's width does not fit between the pads beside its own, the
    /// break-out may be narrower: at most 2 mm from the pad, and never below
    /// [`ferroute_board::constraints::neck_width`]. The rest has the full width.
    #[serde(default = "default_true")]
    pub neck_down: bool,
    /// Internal: the exposed pad the current window re-route may put a via into.
    #[serde(skip)]
    pub exposed_via_pad: Option<PadId>,
    /// Via kinds the router may create (default: through vias only). Blind, buried and
    /// micro vias occupy only the layers they span, which frees routing space on the
    /// others, but need HDI fabrication (extra cost).
    #[serde(default)]
    pub via_policy: ferroute_board::ViaPolicy,
    /// Cost of a micro via relative to a through via.
    #[serde(default = "default_micro_factor")]
    pub micro_via_factor: f32,
    /// Cost of a blind or buried via relative to a through via.
    #[serde(default = "default_span_factor")]
    pub span_via_factor: f32,
    /// Coordinated rip-up & re-route of small net neighbourhoods after the first passes.
    #[serde(default)]
    pub lns: lns::LnsConfig,
    /// Plan the break-out of area arrays (BGA/LGA) before lattice routing ([`escape`]).
    /// Boards without an area array are unaffected.
    #[serde(default = "default_escape")]
    pub escape: bool,
    /// Outermost array ring that gets a planned escape (`0` = outer ring only).
    #[serde(default = "default_escape_rings")]
    pub escape_rings: usize,
    /// Couple pairs whose fans do not fit with free trunk ends and a lead per pad
    /// ([`diffpair::PairSearch::lead_ins`]).
    #[serde(default = "default_pair_lead_ins")]
    pub pair_lead_ins: bool,
    /// Extra cost factor for other nets' copper on a layer with a refillable pour of
    /// another net ([`pour`]); `0` disables the term.
    #[serde(default = "default_pour_cost")]
    pub pour_track_cost: f32,
    /// Extra cost factor of a fast net's track where it has no ground or supply plane beside
    /// it ([`pour`]); `0` disables the term.
    #[serde(default = "default_plane_gap_cost")]
    pub plane_gap_cost: f32,
    /// Regions of pour layers to avoid (from a diagnosed pour split, see [`pour`]).
    #[serde(default)]
    pub pour_avoid: Vec<pour::PourAvoid>,
    /// Re-stitch mode for refilled pours: for these nets only the *largest* fill component
    /// counts as the plane; every other pad island (also one sitting in a small fill
    /// fragment) gets a short link and via into it.
    #[serde(default)]
    pub stitch_nets: Vec<NetId>,
    /// The pours are still as drawn, and this routing will cut them: pads count as joined
    /// only through what will be left ([`uncut`]).
    #[serde(default)]
    pub uncut_pours: bool,
    /// Batched negotiation ([`batch`]): nets searched in fixed-size batches against a
    /// frozen congestion snapshot with the integer sweep search (the GPU-shaped path).
    /// `None` (default) = the per-net A* negotiation.
    #[serde(default)]
    pub batch: Option<batch::BatchConfig>,
    /// Cooperative stop signal ([`deadline`]): once it expires, the negotiation, the order
    /// and LNS rounds and the window stage stop at their next checkpoint and the best
    /// state so far is finished (gate, post-passes) and returned. Never by default.
    #[serde(skip)]
    pub deadline: deadline::Deadline,
    /// Pair stages already routed ([`diffpair::Memo`]); clones of the configuration share them.
    #[serde(skip)]
    pub pair_memo: diffpair::Memo,
}

const fn default_plane_gap_cost() -> f32 {
    4.0
}

fn default_pair_lead_ins() -> bool {
    true
}

const fn default_pour_cost() -> f32 {
    0.0
}

const fn default_escape_rings() -> usize {
    escape::DEFAULT_MAX_RING
}

const fn default_escape() -> bool {
    true
}

const fn default_true() -> bool {
    true
}

/// The nets `net` should stay beside (`[[loop]]`), with the traces they have on `board`.
fn beside(board: &Board, grid: &Grid, net: NetId) -> Vec<negotiate::Beside> {
    let rules = board.policy.loops.iter();
    let of = |(other, weight): (NetId, f64)| {
        let mut fixed = Vec::new();
        for t in board.tracks.iter().filter(|t| t.net == other) {
            let (d, n) = (t.end - t.start, t.start.chebyshev(t.end) / grid.pitch + 1);
            for k in 0..=n {
                let p = Point::new(t.start.x + d.x * k / n, t.start.y + d.y * k / n);
                if let Some((i, j)) = grid.near(p) {
                    fixed.push(j * grid.nx + i);
                }
            }
        }
        fixed.sort_unstable();
        fixed.dedup();
        #[allow(clippy::cast_possible_truncation)]
        negotiate::Beside { net: other, weight: weight as f32, fixed }
    };
    rules.filter_map(|r| r.partner(net).map(|p| (p, r.weight()))).map(of).collect()
}

/// May `pad` of `net` hold a via? Any SMD pad with [`RouterConfig::via_in_pad`] (only for
/// the nets of [`RouterConfig::via_in_pad_nets`] when that is set), the exposed pad a
/// window re-route repairs ([`RouterConfig::exposed_via_pad`]) and test pads
/// ([`RouterConfig::via_in_test_pads`]).
pub(crate) fn via_in_pad_allowed(
    board: &Board,
    cfg: &RouterConfig,
    net: NetId,
    pad: PadId,
) -> bool {
    (cfg.via_in_pad && cfg.via_in_pad_nets.as_ref().is_none_or(|v| v.contains(&net)))
        || cfg.exposed_via_pad == Some(pad)
        || (cfg.via_in_test_pads && board.is_test_pad(pad))
}

const fn default_via_in_pad_cost() -> f32 {
    3.0
}

const fn default_order_rounds() -> u32 {
    3
}

const fn default_micro_factor() -> f32 {
    vspan::MICRO_FACTOR
}

const fn default_span_factor() -> f32 {
    vspan::SPAN_FACTOR
}

impl RouterConfig {
    /// [`RouterConfig::finer`], at least 1.
    #[must_use]
    pub fn finer(&self) -> u32 {
        self.finer.unwrap_or(1).max(1)
    }
}

impl Default for RouterConfig {
    fn default() -> Self {
        Self {
            core: Core::default(),
            topo: topo::TopoConfig::default(),
            taken_dirs: Vec::new(),
            pitch: None,
            split_pitch: 1,
            finer: None,
            side_entries: false,
            off_centre_ends: false,
            all_round: false,
            layers: None,
            max_iterations: 50,
            via_cost: 8.0,
            bend45_cost: 0.3,
            bend90_cost: 1.0,
            via_turn_cost: 2.0,
            kink_cost: 20.0,
            pres_fac_first: 0.6,
            pres_fac_mult: 1.6,
            hist_fac: 0.5,
            margin: 8,
            seed: 1,
            accel: Accel::Auto,
            nets: None,
            keep_branches: false,
            fewest_give_way: false,
            swaps: Swaps::default(),
            area: None,
            first: Vec::new(),
            lean: None,
            order_rounds: default_order_rounds(),
            via_in_pad: false,
            via_in_pad_budget: None,
            via_in_pad_cost: default_via_in_pad_cost(),
            via_in_pad_nets: None,
            via_in_exposed_pads: true,
            exposed_via_pad: None,
            via_in_test_pads: true,
            neck_down: true,
            via_policy: ferroute_board::ViaPolicy::default(),
            micro_via_factor: vspan::MICRO_FACTOR,
            span_via_factor: vspan::SPAN_FACTOR,
            lns: lns::LnsConfig::default(),
            escape: default_escape(),
            escape_rings: default_escape_rings(),
            pair_lead_ins: default_pair_lead_ins(),
            pour_track_cost: default_pour_cost(),
            plane_gap_cost: default_plane_gap_cost(),
            pour_avoid: Vec::new(),
            stitch_nets: Vec::new(),
            uncut_pours: false,
            batch: None,
            deadline: deadline::Deadline::never(),
            pair_memo: diffpair::Memo::default(),
        }
    }
}

/// Routing statistics (deterministic fields only; timings are separate).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RouteStats {
    /// The lattice pitch to ask for again ([`RouterConfig::pitch`]): on a lattice that is
    /// [`RouterConfig::finer`], so many of its steps.
    pub pitch: Coord,
    pub grid: (u32, u32, u32),
    pub reservation: Vec<(u32, u32)>,
    pub hole_channel: u32,
    pub nets_attempted: usize,
    pub nets_routed: usize,
    pub nets_failed: usize,
    pub tracks: usize,
    pub vias: usize,
    /// Of those vias, the blind / buried / micro ones (HDI fabrication, extra cost).
    #[serde(default)]
    pub blind_vias: usize,
    #[serde(default)]
    pub buried_vias: usize,
    #[serde(default)]
    pub micro_vias: usize,
    /// Of those vias, the ones inside an SMD pad (need filling and capping).
    #[serde(default)]
    pub via_in_pad: usize,
    /// Nets that were allowed to use via-in-pad as a last resort (0 = stage not run).
    #[serde(default)]
    pub via_in_pad_tried: usize,
    /// Nets completed only thanks to via-in-pad (0 with `via_in_pad_tried > 0` = dropped).
    #[serde(default)]
    pub via_in_pad_gain: usize,
    /// Pad-to-pad connections of nets with a pour whose plane was unreachable.
    #[serde(default)]
    /// Redundant same-net copper loops left in the emitted copper (non-pour nets).
    pub self_loops: usize,
    /// Pairs of non-adjacent same-net segments whose copper overlaps.
    pub self_overlaps: usize,
    /// Short segments between two opposite turns.
    pub s_jogs: usize,
    pub plane_fallback_links: usize,
    /// 90° bends left in the emitted copper after the chamfer pass.
    pub right_angle_bends: usize,
    /// Avoidable bends next to same-net pads left in the emitted copper.
    pub near_pad_bends: usize,
    /// Same-net copper pairs closer than the clearance without touching (slivers).
    pub slivers: usize,
    /// Vias at which traces jog (bend next to the via or a bent layer change).
    pub via_jogs: usize,
    /// Copper of fast nets without a ground or supply plane beside it (µm), plus the price
    /// of the loops of `[[loop]]` rules ([`ferroute_drc::electrical::return_path_um`]).
    #[serde(default)]
    pub plane_gap_um: u64,
    pub wirelength_nm: f64,
    pub negotiation: NegotiationStats,
    pub accel_backend: String,
    /// Nets removed by the final DRC gate (should always be 0; non-zero indicates a
    /// gap between the lattice theory and the oracle and is reported as a bug).
    pub drc_gate_rips: usize,
    /// Detour-driven re-ordering rounds that were run (0 = first pass was kept as is).
    pub order_rounds_run: u32,
    /// Balls of area arrays that received planned escape copper ([`escape`]).
    #[serde(default)]
    pub escape_balls: usize,
    /// Dog-bone vias placed by the escape stage.
    #[serde(default)]
    pub escape_vias: usize,
    /// Large-neighbourhood re-route attempts that were run.
    #[serde(default)]
    pub lns_rounds_run: u32,
    /// Of those, the ones that improved the result and were kept.
    #[serde(default)]
    pub lns_accepted: u32,
    /// Sum of detour excess (mm) of the returned outcome.
    pub detour_excess_mm: f64,
    /// Differential pairs routed as coupled units (`P/N` names).
    #[serde(default)]
    pub coupled_pairs: Vec<String>,
    /// Pairs the router could not couple and left to the ordinary single-net router
    /// (`P/N: reason`); reported, never hidden.
    #[serde(default)]
    pub uncoupled_pairs: Vec<String>,
    /// Per coupled pair: sections, coupled share, vias per half, skew (`P/N: …`).
    #[serde(default)]
    pub pair_reports: Vec<String>,
    /// The coupled pairs' stage reports, re-measured into [`Self::pair_reports`] on the
    /// finished board (by the router on its own result, again by the engine after its passes).
    #[serde(skip)]
    pub pair_details: Vec<diffpair::PairDetail>,
    /// What the topological core did (`None` for the lattice core).
    #[serde(default)]
    pub topo: Option<topo::TopoStats>,
}

/// Weight of one via in [`RouteStats::quality_cost_um`], as equivalent trace length (µm).
pub const VIA_COST_UM: u64 = 4_000;
/// Weight of one routing-quality defect (sliver, right angle, via jog, pad-edge bend).
pub const DEFECT_COST_UM: u64 = 2_000;
/// Weight of a fast net's copper without a reference plane, on top of its length.
pub const PLANE_GAP_WEIGHT: u64 = 4;

impl RouteStats {
    /// One weighted cost an expert would use (µm, lower is better): wire length plus a few
    /// millimetres per via and per quality defect (sliver, right angle, via jog, pad-edge
    /// bend), and [`PLANE_GAP_WEIGHT`] times the length of fast nets over gaps in their
    /// reference plane. Vias and defects are not worth any amount of extra wire.
    #[must_use]
    pub fn quality_cost_um(&self) -> u64 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let wl = (self.wirelength_nm / 1e3) as u64;
        let defects =
            (self.slivers + self.right_angle_bends + self.via_jogs + self.near_pad_bends) as u64;
        wl + self.vias as u64 * VIA_COST_UM
            + defects * DEFECT_COST_UM
            + self.plane_gap_um * PLANE_GAP_WEIGHT
    }
}

/// Wall-clock timings (not deterministic; excluded from reproducibility checks).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Timings {
    pub legality_ms: f64,
    pub negotiation_ms: f64,
    pub gate_ms: f64,
}

/// Router output.
#[derive(Clone, Debug, Default)]
pub struct RouteOutcome {
    pub edit: BoardEdit,
    pub stats: RouteStats,
    pub timings: Timings,
    /// Nets left (partially) unrouted.
    pub failed: Vec<NetId>,
}

impl RouteOutcome {
    /// Whether swaps went on from what the negotiation left open ([`Swaps`]).
    const fn swapped(&self) -> bool {
        self.stats.negotiation.swaps > 0
    }
}

/// Router errors.
#[derive(Debug, thiserror::Error)]
pub enum RouteError {
    #[error("invalid board: {0}")]
    InvalidBoard(String),
    #[error("no routable copper layers")]
    NoRoutableLayers,
    #[error("routing lattice too large ({0} nodes); increase the pitch")]
    GridTooLarge(usize),
}

/// SplitMix64 — tiny, well-known, stable mixing function used for all seeded decisions
/// (stable across dependency upgrades, unlike external RNG crates).
#[must_use]
pub const fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = x;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Groups each net's pads into islands already connected by existing copper.
#[must_use]
pub fn pad_islands(board: &Board) -> Vec<Vec<Vec<PadId>>> {
    pad_islands_with_planes(board).0
}

/// [`pad_islands`] plus, per net and island, whether the island touches a stored fill of
/// its net (a plane): such islands need no via to the pour.
#[must_use]
pub fn pad_islands_with_planes(board: &Board) -> (Vec<Vec<Vec<PadId>>>, Vec<Vec<bool>>) {
    let d = island_detail(board, &[]);
    (d.groups, d.on_plane)
}

/// Pad islands with plane contact and the fill structure behind it ([`island_detail`]).
pub(crate) struct IslandDetail {
    groups: Vec<Vec<Vec<PadId>>>,
    on_plane: Vec<Vec<bool>>,
    /// Union-find root of every island (parallel to `groups`).
    group_root: Vec<Vec<u32>>,
    /// Union-find root of every `fill_polys` entry.
    fill_root: Vec<u32>,
    /// Per net: root of the largest fill component (hub of a re-stitch), if any.
    main_root: Vec<Option<u32>>,
    /// Per board track: index of the island (in its net's `groups`) it belongs to, if its
    /// copper reaches a pad of its net.
    pub(crate) track_island: Vec<Option<usize>>,
    /// The same per board via.
    pub(crate) via_island: Vec<Option<usize>>,
}

/// Islands of `board`. For the nets in `stitch`, `on_plane` is true only for islands joined
/// to the net's largest fill component (by fill area, then lowest root), not to any fill.
fn island_detail(board: &Board, stitch: &[NetId]) -> IslandDetail {
    let items = copper_items(board);
    let boxes: Vec<Rect> = items.iter().map(|it| it.bbox.inflate(1)).collect();
    let grid = BucketGrid::new(&boxes, 2_000_000);
    let mut uf = UnionFind::new(items.len() + ferroute_drc::zones::fill_count(board));
    for (i, j) in grid.pairs(&boxes) {
        let (a, b) = (&items[i as usize], &items[j as usize]);
        if a.net == b.net
            && a.net != NetId::NONE
            && a.joining_layers(board).intersects(b.joining_layers(board))
            && a.hull.clearance_violated(&b.hull, ferroute_drc::connectivity::CONTACT_TOLERANCE)
        {
            uf.union(i, j);
        }
    }
    // Pads (and copper) of a net joined through its stored pour need no route.
    for (a, b) in ferroute_drc::zones::fill_links(board, &items) {
        uf.union(a, b);
    }
    let polys = ferroute_drc::zones::fill_polys(board);
    let fill_root: Vec<u32> = (0..polys.len())
        .map(|k| uf.find(u32::try_from(items.len() + k).unwrap_or(u32::MAX)))
        .collect();
    let mut plane_roots: Vec<Vec<u32>> = vec![Vec::new(); board.nets.len()];
    let mut main_root: Vec<Option<u32>> = vec![None; board.nets.len()];
    for (f, &r) in polys.iter().zip(&fill_root) {
        if f.net != NetId::NONE {
            plane_roots[f.net.idx()].push(r);
        }
    }
    for &net in stitch {
        let mut area: std::collections::BTreeMap<u32, i128> = std::collections::BTreeMap::new();
        for (f, &r) in polys.iter().zip(&fill_root).filter(|(f, _)| f.net == net) {
            let (w, h) = (f.bbox.max.x - f.bbox.min.x, f.bbox.max.y - f.bbox.min.y);
            *area.entry(r).or_insert(0) += i128::from(w) * i128::from(h);
        }
        // Largest area first; the BTreeMap order makes the lowest root win ties.
        main_root[net.idx()] = area
            .iter()
            .fold(None, |best: Option<(u32, i128)>, (&r, &a)| match best {
                Some((_, ba)) if ba >= a => best,
                _ => Some((r, a)),
            })
            .map(|(r, _)| r);
    }
    let mut groups: Vec<Vec<Vec<PadId>>> = vec![Vec::new(); board.nets.len()];
    let mut root_of: Vec<Vec<u32>> = vec![Vec::new(); board.nets.len()];
    for (k, it) in items.iter().enumerate() {
        let ItemRef::Pad(p) = it.item else { continue };
        if it.net == NetId::NONE {
            continue;
        }
        let r = uf.find(u32::try_from(k).unwrap_or(u32::MAX));
        let n = it.net.idx();
        match root_of[n].iter().position(|&x| x == r) {
            Some(pos) => groups[n][pos].push(p),
            None => {
                root_of[n].push(r);
                groups[n].push(vec![p]);
            }
        }
    }
    let on_plane =
        root_of
            .iter()
            .enumerate()
            .map(|(n, roots)| {
                let stitching = stitch.iter().any(|s| s.idx() == n);
                roots
                    .iter()
                    .map(|r| {
                        if stitching {
                            main_root[n] == Some(*r)
                        } else {
                            plane_roots[n].contains(r)
                        }
                    })
                    .collect()
            })
            .collect();
    let mut track_island: Vec<Option<usize>> = vec![None; board.tracks.len()];
    let mut via_island: Vec<Option<usize>> = vec![None; board.vias.len()];
    for (k, it) in items.iter().enumerate() {
        let slot = match it.item {
            ItemRef::Track(t) => track_island.get_mut(t as usize),
            ItemRef::Via(v) => via_island.get_mut(v as usize),
            _ => None,
        };
        if it.net == NetId::NONE {
            continue;
        }
        let r = uf.find(u32::try_from(k).unwrap_or(u32::MAX));
        if let Some(slot) = slot {
            *slot = root_of[it.net.idx()].iter().position(|&x| x == r);
        }
    }
    IslandDetail {
        groups,
        on_plane,
        group_root: root_of,
        fill_root,
        main_root,
        track_island,
        via_island,
    }
}

/// Routes `board` (pads at their current placements; existing copper is kept fixed).
///
/// # Errors
/// [`RouteError`] for invalid boards or impossible lattices.
pub fn route(board: &Board, cfg: &RouterConfig) -> Result<RouteOutcome, RouteError> {
    if !cfg.via_in_pad {
        return route_passes(board, cfg);
    }
    // Via-in-pad is a last resort: route without it, then let only the failing nets use it.
    let plain = RouterConfig { via_in_pad: false, via_in_pad_nets: None, ..cfg.clone() };
    let mut first = route_passes(board, &plain)?;
    let mut tried: Vec<NetId> = first.failed.clone();
    if cfg.via_in_pad_budget.is_some() {
        tried.truncate(cfg.via_in_pad_budget.unwrap_or(0) as usize);
    }
    if tried.is_empty() {
        return Ok(first);
    }
    let mut best: Option<(RouteOutcome, usize)> = None;
    for _ in 0..3 {
        let staged = RouterConfig { via_in_pad_nets: Some(tried.clone()), ..cfg.clone() };
        let second = route_passes(board, &staged)?;
        let over = cfg.via_in_pad_budget.is_some_and(|b| second.stats.via_in_pad > b as usize);
        if over && tried.len() > 1 {
            // Too many pad vias: allow fewer nets and try again.
            tried.truncate(tried.len() / 2);
            continue;
        }
        if !over {
            best = Some((second, tried.len()));
        }
        break;
    }
    match best {
        Some((mut second, n)) if second.failed.len() < first.failed.len() => {
            second.stats.via_in_pad_tried = n;
            second.stats.via_in_pad_gain = first.failed.len() - second.failed.len();
            Ok(second)
        }
        other => {
            first.stats.via_in_pad_tried = other.map_or(tried.len(), |(_, n)| n);
            Ok(first)
        }
    }
}

/// The best of `first` and the other ways to negotiate the board ([`lean`]), with the
/// tables and settings it was routed with.
fn other_ways(
    board: &Board,
    cfg: &RouterConfig,
    prep: Prepared,
    first: RouteOutcome,
) -> Result<(Prepared, RouteOutcome, RouterConfig), RouteError> {
    let cfg = &RouterConfig { swaps: cfg.swaps.later(), ..cfg.clone() };
    let raster = match cfg.pitch {
        None => lean::raster_pitch(board, prep.pitch * Coord::from(cfg.split_pitch.max(1))),
        Some(_) => None,
    }
    .map(|p| RouterConfig { pitch: Some(p), ..cfg.clone() });
    let other = raster.as_ref().map(|c| prepare(board, c)).transpose()?;
    let sets = std::iter::once((&prep, cfg)).chain(other.as_ref().zip(raster.as_ref()));
    let mut ways: Vec<(&Prepared, RouterConfig)> = sets
        .flat_map(|(p, c)| {
            [lean::Lean::Horizontal, lean::Lean::Vertical]
                .map(|l| (p, RouterConfig { lean: Some(l), ..c.clone() }))
        })
        .collect();
    let on_raster = ways.len() - 2;
    if !cfg.fewest_give_way {
        ways.push((&prep, RouterConfig { fewest_give_way: true, ..cfg.clone() }));
    }
    let mut best = first;
    // What a routing is worth shows once the connections that still fit are in.
    let fill = |c: &RouterConfig, out: RouteOutcome| -> Result<_, RouteError> {
        let out = lns::add_branches(board, c, out)?;
        Ok((lean::rank(board, &out), out))
    };
    let mut best_rank = fill(cfg, best.clone())?.0;
    let mut won: Option<usize> = None;
    let routed: Vec<_> = ways
        .par_iter()
        .map(|(p, c)| fill(c, route_prepared(p, c)?))
        .collect::<Result<_, RouteError>>()?;
    for (k, (r, cand)) in routed.into_iter().enumerate() {
        tracing::info!(way = k, open = r.0, cost_um = r.1, best = best_rank.0, "another way");
        if r < best_rank {
            (best, best_rank, won) = (cand, r, Some(k));
        }
    }
    let settings = won.map_or_else(|| cfg.clone(), |k| ways[k].1.clone());
    let on_raster = won.is_some_and(|k| (2..2 + on_raster).contains(&k));
    let prep = other.filter(|_| on_raster).unwrap_or(prep);
    Ok((prep, best, settings))
}

/// Whether the traces of every net have one width on all layers, as the topological core
/// takes for granted.
#[must_use]
pub fn one_width_each(board: &Board) -> bool {
    board.rules.classes.iter().all(|c| c.narrower.is_empty())
}

fn route_passes(board: &Board, cfg: &RouterConfig) -> Result<RouteOutcome, RouteError> {
    if cfg.core == Core::Topo && one_width_each(board) {
        return topo::route(board, cfg);
    }
    // Lattice, links and legality do not depend on the net order: built once for all rounds.
    let t0 = Instant::now();
    let mut prep = prepare(board, cfg)?;
    let prepare_ms = t0.elapsed().as_secs_f64() * 1e3;
    let mut best = route_prepared(&prep, cfg)?;
    let mut chosen = cfg.clone();
    let whole = cfg.nets.is_none() && cfg.batch.is_none();
    // Routing the whole board again takes long and rarely gets as far as swaps do.
    let order_rounds = if best.swapped() { 0 } else { cfg.order_rounds };
    if whole && order_rounds > 0 && !best.failed.is_empty() {
        (prep, best, chosen) = other_ways(board, cfg, prep, best)?;
    }
    let cfg = &chosen;
    let first_ms = t0.elapsed().as_secs_f64() * 1e3 - prepare_ms;
    let mut best_q = detour::quality(board, &best);
    let mut run = 0u32;
    for _ in 0..order_rounds {
        if cfg.deadline.expired() {
            break;
        }
        let d = detour::net_detours(board, &best.edit);
        let mut first = detour::worst_nets(&d, &best.failed);
        if first.is_empty() {
            break;
        }
        run += 1;
        let extra: Vec<NetId> = cfg.first.iter().copied().filter(|n| !first.contains(n)).collect();
        first.extend(extra);
        let cand = route_prepared(&prep, &RouterConfig { first, ..cfg.clone() })?;
        let q = detour::quality(board, &cand);
        if q.improves_on(&best_q) {
            best = cand;
            best_q = q;
        } else {
            break;
        }
    }
    best.stats.order_rounds_run = run;
    let orders_ms = t0.elapsed().as_secs_f64() * 1e3 - prepare_ms - first_ms;
    let t_lns = Instant::now();
    if cfg.lns.rounds > 0 {
        best = lns::improve(board, cfg, best)?;
        best_q = detour::quality(board, &best);
    }
    tracing::debug!(
        prepare_ms,
        first_ms,
        orders = run,
        orders_ms,
        lns_ms = t_lns.elapsed().as_secs_f64() * 1e3,
        "route passes"
    );
    #[allow(clippy::cast_precision_loss)]
    {
        best.stats.detour_excess_mm = best_q.excess_um as f64 / 1000.0;
    }
    Ok(best)
}

/// The part of a routing pass that depends only on the board and the board-level settings
/// (`pitch`, `layers`, `nets`, `accel`) — not on the net order: lattice, pair stage, direct
/// links and the exact legality tables. Reusable across passes that differ only in order.
#[derive(Debug)]
pub struct Prepared {
    grid: Grid,
    plan: Plan,
    pitch: Coord,
    stage: diffpair::PairStage,
    pair_tracks: Vec<ferroute_board::Track>,
    /// The input board with the pair stage's copper added (`original` of the pass).
    pre: Board,
    /// `pre` plus the direct links.
    work: Board,
    /// Tracks of the input board: the first ones of `work`.
    given_tracks: usize,
    /// Vias the board had before this call.
    given_vias: usize,
    links: Vec<direct::Link>,
    taken: Vec<(PadId, ferroute_geom::Dir8)>,
    /// Planned area-array escapes (already part of `work`).
    escapes: Vec<escape::Escape>,
    obs: Obstacles,
    legal: Vec<ClassLegality>,
    accel_name: String,
    legality_ms: f64,
    /// Via kinds and costs (`via_policy` and the cost factors are board-level settings).
    vm: vspan::ViaModel,
}

/// One routing pass with the net order given by `cfg.first`, then HPWL and seed.
///
/// # Errors
/// [`RouteError`] for invalid boards or impossible lattices.
pub fn route_once(board: &Board, cfg: &RouterConfig) -> Result<RouteOutcome, RouteError> {
    route_prepared(&prepare(board, cfg)?, cfg)
}

/// Guarded gridless clean-up of emitted copper: redundant loops, octilinear shortcuts,
/// via relocation, de-jogging and chamfering. Every pass returns its input unchanged unless
/// the oracle finds the result at least as good.
///
/// `open`: connections are still open, so straightening may make a via jog where that
/// frees space ([`straighten::Opts::via_lines`]).
pub(crate) fn polish(
    original: &Board,
    edit: &BoardEdit,
    cfg: &RouterConfig,
    open: bool,
) -> BoardEdit {
    let opts = |relaxed| straighten::Opts { relaxed, via_lines: !open };
    let ms = |t: Instant| t.elapsed().as_secs_f64() * 1e3;
    // Redundant same-net copper loops go first, so the passes below see a tree.
    let lap = Instant::now();
    let edit = topology::repair(original, edit);
    let topology_ms = ms(lap);
    let lap = Instant::now();
    let edit = straighten::straighten_with(original, &edit, opts(false));
    let straighten1_ms = ms(lap);
    let lap = Instant::now();
    // Vias move onto the lines of their traces, then the traces are straightened again.
    let edit = vias::relocate_vias_for(original, &edit, &|n| {
        cfg.via_in_pad && cfg.via_in_pad_nets.as_ref().is_none_or(|v| v.contains(&n))
    });
    let vias_ms = ms(lap);
    let lap = Instant::now();
    let edit = straighten::straighten_with(original, &edit, opts(false));
    let straighten2_ms = ms(lap);
    let lap = Instant::now();
    // Short zig-zags and S-jogs next to pads.
    let edit = straighten::straighten_with(original, &edit, opts(true));
    let dejog_ms = ms(lap);
    let lap = Instant::now();
    // No trace bends 90°: every right angle becomes two 45° bends where exactly legal.
    let edit = chamfer::chamfer(original, &edit);
    tracing::debug!(
        topology_ms,
        straighten1_ms,
        vias_ms,
        straighten2_ms,
        dejog_ms,
        chamfer_ms = ms(lap),
        "post-pass timings"
    );
    edit
}

/// Routing-quality counts of `original` with `edit` applied.
pub(crate) struct Measured {
    pub(crate) right_angle_bends: usize,
    pub(crate) near_pad_bends: usize,
    pub(crate) slivers: usize,
    pub(crate) via_jogs: usize,
    pub(crate) plane_gap_um: u64,
    pub(crate) via_in_pad: usize,
    pub(crate) topo: topology::Audit,
}

pub(crate) fn measure(original: &Board, edit: &BoardEdit) -> Measured {
    let mut after = original.clone();
    after.apply(edit);
    Measured {
        right_angle_bends: ferroute_drc::quality::right_angles(&after).len(),
        near_pad_bends: ferroute_drc::quality::near_pad_bends(&after).len(),
        slivers: ferroute_drc::quality::slivers(&after).len(),
        via_jogs: ferroute_drc::quality::via_jogs(&after).len(),
        plane_gap_um: ferroute_drc::electrical::return_path_um(&after),
        via_in_pad: edit
            .new_vias
            .iter()
            .filter(|v| after.via_in_pad(v).is_some_and(|p| !after.is_test_pad(p)))
            .count(),
        topo: topology::audit(&after),
    }
}

/// Board-level settings shared by both routing cores.
pub(crate) struct Setup {
    pub(crate) grid: Grid,
    /// [`RouterConfig::finer`] steps of the lattice.
    pub(crate) pitch: Coord,
    pub(crate) vm: vspan::ViaModel,
    pub(crate) plan: Plan,
}

/// How many nodes the lattice of `board` has.
///
/// # Errors
/// [`RouteError`] for invalid boards or impossible lattices.
pub fn lattice_nodes(board: &Board, cfg: &RouterConfig) -> Result<usize, RouteError> {
    Ok(setup(board, cfg)?.grid.len())
}

/// Validates the board and fixes the routable layers, lattice, via model and plan.
pub(crate) fn setup(board: &Board, cfg: &RouterConfig) -> Result<Setup, RouteError> {
    board.validate().map_err(|e| RouteError::InvalidBoard(e.to_string()))?;
    let layers: Vec<_> = (0..board.layer_count())
        .map(ferroute_board::LayerId)
        .filter(|&l| {
            board.copper_layers[l.0 as usize].routable && cfg.layers.is_none_or(|s| s.contains(l))
        })
        .collect();
    if layers.is_empty() {
        return Err(RouteError::NoRoutableLayers);
    }
    let bbox0 =
        board.outline.bbox().ok_or_else(|| RouteError::InvalidBoard("no outline".into()))?;
    let (pitch, origin) = choose_lattice(board, bbox0, cfg.pitch);
    let finer = Coord::from(cfg.finer());
    let pitch = pitch / (cfg.split_pitch.max(1) * finer);
    let bbox = board.outline.bbox().ok_or_else(|| RouteError::InvalidBoard("no outline".into()))?;
    let mut cover = Rect::new(origin, bbox.max);
    if let Some(a) = cfg.area {
        // The same lattice, cut to the area.
        let down = |v: Coord, o: Coord| o + (v - o).max(0) / pitch * pitch;
        cover.min = Point::new(down(a.min.x, origin.x), down(a.min.y, origin.y));
        cover.max = Point::new(
            a.max.x.clamp(cover.min.x, bbox.max.x.max(cover.min.x)),
            a.max.y.clamp(cover.min.y, bbox.max.y.max(cover.min.y)),
        );
    }
    let grid = Grid::covering(cover, pitch, layers);
    let vm = vspan::ViaModel::new(
        cfg.via_policy,
        &grid,
        board.copper_layers.len(),
        cfg.micro_via_factor,
        cfg.span_via_factor,
    );
    let plan = Plan::with_micro(&board.rules, pitch, vm.policy.micro, cfg.batch.is_none());
    if grid.len() > (1 << 26) {
        return Err(RouteError::GridTooLarge(grid.len()));
    }
    Ok(Setup { grid, pitch: pitch * finer, vm, plan })
}

/// Fixed copper placed before the main search: coupled differential pairs, direct pad
/// links and area-array escapes.
pub(crate) struct Prestage {
    pub(crate) stage: diffpair::PairStage,
    pub(crate) pair_tracks: Vec<ferroute_board::Track>,
    /// The input board with the pair stage's copper.
    pub(crate) pre: Board,
    /// `pre` plus links and escapes (all `Existing`).
    pub(crate) work: Board,
    pub(crate) links: Vec<direct::Link>,
    pub(crate) taken: Vec<(PadId, ferroute_geom::Dir8)>,
    pub(crate) escapes: Vec<escape::Escape>,
}

/// The coupled pairs get one in this many parts of the time there is.
const PAIR_SHARE: u32 = 4;

/// Runs the pair stage (with the given centre-line search), the direct links and the
/// escape planner.
pub(crate) fn prestage(
    board: &Board,
    cfg: &RouterConfig,
    grid: &Grid,
    pitch: Coord,
    vm: &vspan::ViaModel,
    centre: diffpair::CentreSearch,
) -> Prestage {
    let search = diffpair::PairSearch { centre, lead_ins: cfg.pair_lead_ins };
    // Differential pairs first, as coupled units; their copper is fixed for everything else.
    // The other nets need time, too.
    let stop = cfg.deadline.share(PAIR_SHARE);
    let stage = cfg.pair_memo.route(board, &grid.layers, pitch, cfg.nets.as_deref(), search, &stop);
    let pair_tracks = stage.tracks();
    let pair_nets = stage.nets(board);
    let mut pre = board.clone();
    pre.tracks.extend(
        pair_tracks.iter().map(|t| ferroute_board::Track {
            origin: ferroute_board::Origin::Existing,
            ..t.clone()
        }),
    );
    pre.vias.extend(
        stage
            .vias()
            .into_iter()
            .map(|v| ferroute_board::Via { origin: ferroute_board::Origin::Existing, ..v }),
    );
    pre.arcs.extend(
        stage
            .arcs()
            .into_iter()
            .map(|a| ferroute_board::ArcTrack { origin: ferroute_board::Origin::Existing, ..a }),
    );
    let board = &pre;
    // Direct pad-to-pad links next; they become fixed copper of their nets.
    let links = direct::direct_links(
        board,
        &Obstacles::from_board(board),
        &plan::class_geoms(&board.rules),
        &grid.layers,
    );
    // Only the requested nets get links (the rest is fixed copper of the caller); coupled
    // pairs are already connected.
    let links: Vec<direct::Link> = links
        .into_iter()
        .filter(|l| cfg.nets.as_ref().is_none_or(|v| v.contains(&l.track.net)))
        .filter(|l| !pair_nets.contains(&l.track.net))
        .collect();
    let mut work = board.clone();
    work.tracks.extend(
        links.iter().flat_map(|l| l.tracks()).map(|t| ferroute_board::Track {
            origin: ferroute_board::Origin::Existing,
            ..t.clone()
        }),
    );
    work.vias.extend(
        links
            .iter()
            .flat_map(|l| l.vias.iter())
            .map(|v| ferroute_board::Via { origin: ferroute_board::Origin::Existing, ..v.clone() }),
    );
    let mut taken: Vec<(PadId, ferroute_geom::Dir8)> = links.iter().flat_map(|l| l.ends).collect();
    taken.extend(cfg.taken_dirs.iter().copied());
    // Area arrays (BGA/LGA): planned escapes become fixed copper of their nets.
    let mut escapes: Vec<escape::Escape> = Vec::new();
    if cfg.escape {
        let arrays = escape::detect_arrays(&work);
        if !arrays.is_empty() {
            escapes = plan_escapes(&work, grid, vm, &arrays, cfg, &pair_nets);
            for e in &escapes {
                work.tracks.extend(e.tracks.iter().map(|t| ferroute_board::Track {
                    origin: ferroute_board::Origin::Existing,
                    ..t.clone()
                }));
                work.vias.extend(e.vias.iter().map(|v| ferroute_board::Via {
                    origin: ferroute_board::Origin::Existing,
                    ..v.clone()
                }));
            }
        }
    }
    Prestage { stage, pair_tracks, pre, work, links, taken, escapes }
}

/// Builds the order-independent part of a routing pass (see [`Prepared`]).
///
/// # Errors
/// [`RouteError`] for invalid boards or impossible lattices.
pub fn prepare(board: &Board, cfg: &RouterConfig) -> Result<Prepared, RouteError> {
    let given_tracks = board.tracks.len();
    let given_vias = board.vias.len();
    let Setup { grid, pitch, vm, plan } = setup(board, cfg)?;
    let t0 = Instant::now();
    let Prestage { stage, pair_tracks, pre, work, links, taken, escapes, .. } =
        prestage(board, cfg, &grid, pitch, &vm, diffpair::CentreSearch::Lattice);
    let board = &work;
    let obs = Obstacles::from_board(board);
    let (accel, accel_name) = build_accel(&grid, &obs, &plan, cfg.accel);
    // Only the classes of the nets to route are asked for (a window routes a few nets of a
    // board that may have dozens of classes).
    let class_of = |n: &ferroute_board::Net| usize::from(n.class).min(plan.classes.len() - 1);
    let wanted: Option<BTreeSet<usize>> = cfg
        .nets
        .as_ref()
        .map(|nets| nets.iter().filter_map(|n| board.nets.get(n.idx())).map(class_of).collect());
    let legal: Vec<ClassLegality> = plan
        .classes
        .iter()
        .enumerate()
        .map(|(i, cp)| {
            if wanted.as_ref().is_none_or(|w| w.contains(&i)) {
                legality::compute_with(&grid, &obs, &cp.geom, accel.as_ref(), &vm)
            } else {
                ClassLegality::blocked(&grid, &vm)
            }
        })
        .collect();
    // Routes never run across pads: pads are entered only through their stubs.
    let interior = access::pad_interior_nodes(board, &grid);
    let mut legal = legal;
    for t in &mut legal {
        for &n in &interior {
            t.node[n as usize] = legality::BLOCKED;
        }
    }
    let legality_ms = t0.elapsed().as_secs_f64() * 1e3;
    Ok(Prepared {
        grid,
        plan,
        pitch,
        stage,
        pair_tracks,
        pre,
        work,
        given_tracks,
        given_vias,
        links,
        taken,
        escapes,
        obs,
        legal,
        accel_name,
        legality_ms,
        vm,
    })
}

/// Routes with the prepared tables; `cfg` must agree with the one given to [`prepare`] on
/// `pitch`, `layers`, `nets` and `accel` (net order, costs and iteration limits are free).
///
/// # Errors
/// [`RouteError`] for invalid boards or impossible lattices.
pub fn route_prepared(prep: &Prepared, cfg: &RouterConfig) -> Result<RouteOutcome, RouteError> {
    route_prepared_if(prep, cfg, &|_, _| true)
        .map(|o| o.unwrap_or_else(|| unreachable!("every candidate is viable")))
}

/// Whether a routed candidate (its copper and failed nets, before the gridless polish) can
/// still be accepted by the caller. The polish changes neither, so a refusal here saves it.
pub(crate) type Viable<'a> = &'a (dyn Fn(&BoardEdit, &[NetId]) -> bool + Sync);

/// [`route_prepared`], `None` when `viable` refuses the candidate before its polish.
#[allow(clippy::too_many_lines)]
pub(crate) fn route_prepared_if(
    prep: &Prepared,
    cfg: &RouterConfig,
    viable: Viable<'_>,
) -> Result<Option<RouteOutcome>, RouteError> {
    let Prepared {
        grid,
        plan,
        pitch,
        stage,
        pair_tracks,
        pre: original,
        work: board,
        taken,
        obs,
        legal,
        accel_name,
        legality_ms,
        vm,
        ..
    } = prep;
    let (pitch, legality_ms) = (*pitch, *legality_ms);
    let board_pairs = diffpair::pair_list(original);
    // Halves of a pair that could not be coupled and may not use a via at all stay on one
    // layer (never silently add vias); if that is impossible the net is reported failed.
    let no_via_nets: Vec<NetId> = stage
        .uncoupled
        .iter()
        .map(|(k, _)| board_pairs[*k])
        .filter(|p| {
            [p.p, p.n].iter().any(|n| {
                original.nets.get(n.idx()).is_some_and(|c| c.constraints.max_vias == Some(0))
            })
        })
        .flat_map(|p| [p.p, p.n])
        .collect();
    let mut links = prep.links.clone();
    let mut escapes = prep.escapes.clone();
    // Jobs.
    let finer = cfg.finer();
    #[allow(clippy::cast_precision_loss)]
    let steps = |cost: f32| cost * finer as f32;
    let base_costs = Costs {
        via: steps(cfg.via_cost),
        bend45: steps(cfg.bend45_cost),
        bend90: steps(cfg.bend90_cost),
        via_turn: steps(cfg.via_turn_cost),
        kink: steps(cfg.kink_cost),
        pad_via: cfg.via_in_pad_cost,
    };
    let (poured, stitch) = uncut::view(board, cfg);
    let detail = island_detail(&poured, &stitch);
    let (islands, island_on_plane) = (&detail.groups, &detail.on_plane);
    let fills = ferroute_drc::zones::fill_polys(&poured);
    let mut stubs: Vec<Stub> = Vec::new();
    let mut jobs: Vec<NetJob> = Vec::new();
    let mut failed: Vec<NetId> = Vec::new();
    let mut plane_fallback_links = 0usize;
    for net in board.net_ids().skip(1) {
        if cfg.nets.as_ref().is_some_and(|v| !v.contains(&net)) {
            continue;
        }
        let groups = &islands[net.idx()];
        let class = usize::from(board.nets[net.idx()].class).min(plan.classes.len() - 1);
        let cp = &plan.classes[class];
        // One per trace width, where custom rules make it differ between layers.
        let by_width: Vec<plan::ClassPlan> =
            cp.geom.by_width().map(|geom| plan::ClassPlan { geom, ..cp.clone() }).collect();
        let on_plane = &island_on_plane[net.idx()];
        let given = |k: &usize| board.tracks[*k].net == net;
        let old: Vec<&ferroute_board::Track> =
            (0..prep.given_tracks).filter(given).map(|k| &board.tracks[k]).collect();
        let (old_nodes, old_edges) =
            access::trace_keepout(grid, old.iter().copied(), cp.geom.track_radius);
        let np = crit::net_policy(
            board,
            grid,
            net,
            search::net_costs(&base_costs, &board.nets[net.idx()].constraints),
        );
        let group_terms = |stubs: &mut Vec<Stub>, gi: usize| -> Vec<Terminal> {
            let mut ts = Vec::new();
            for &pad in &groups[gi] {
                // A ball that is already broken out: the route starts at the escape end.
                if let Some(t) = escape_terminal(grid, &legal[class], net, &escapes, pad) {
                    ts.push(t);
                    continue;
                }
                let first = stubs.len();
                for cp in &by_width {
                    let before = stubs.len();
                    ts.extend(pad_terminals(
                        board,
                        grid,
                        obs,
                        &legal[class],
                        cp,
                        plan,
                        net,
                        pad,
                        (cfg.side_entries, cfg.off_centre_ends),
                        stubs,
                    ));
                    if cfg.neck_down {
                        let wide = stubs.len() > before;
                        ts.extend(access::neck_terminals(
                            board,
                            grid,
                            obs,
                            &legal[class],
                            cp,
                            plan,
                            net,
                            pad,
                            (wide, cfg.side_entries),
                            stubs,
                        ));
                    }
                }
                // A through-hole pad needs no entry on a layer where the net may have no trace.
                let price = |t: &Terminal| np.layer_mul.get(grid.coords(t.node).2 as usize);
                let open = |t: &Terminal| price(t).is_none_or(|p| p.is_finite());
                let mine = |t: &Terminal| t.stub.is_some_and(|s| s as usize >= first);
                if ts.iter().any(|t| mine(t) && open(t)) {
                    ts.retain(|t| !mine(t) || open(t));
                }
                // A direction already used by a direct link is not a break-out any more.
                ts.retain(|t| {
                    t.stub.is_none_or(|sid| {
                        (sid as usize) < first || !taken.contains(&(pad, stubs[sid as usize].dir))
                    })
                });
                if via_in_pad_allowed(board, cfg, net, pad) {
                    let first = stubs.len();
                    for cp in &by_width {
                        ts.extend(access::via_terminals(
                            board,
                            grid,
                            obs,
                            &legal[class],
                            cp,
                            plan,
                            net,
                            pad,
                            stubs,
                        ));
                    }
                    let free = cfg.exposed_via_pad == Some(pad) || board.is_test_pad(pad);
                    stubs[first..].iter_mut().for_each(|s| s.capped = !free);
                }
            }
            // Traces and vias the net had on the board before are as good to join as its pads.
            let mine: Vec<usize> = (0..prep.given_tracks)
                .filter(|&k| board.tracks[k].net == net && detail.track_island[k] == Some(gi))
                .collect();
            let my_vias: Vec<usize> = (0..prep.given_vias)
                .filter(|&k| board.vias[k].net == net && detail.via_island[k] == Some(gi))
                .collect();
            if !mine.is_empty() || !my_vias.is_empty() {
                let others = groups.iter().enumerate().filter(|&(o, _)| o != gi);
                let goals: Vec<Point> =
                    others.flat_map(|(_, g)| g).map(|&p| board.pad_position(p)).collect();
                for cp in &by_width {
                    ts.extend(access::trace_terminals(
                        board,
                        grid,
                        obs,
                        &legal[class],
                        cp,
                        plan,
                        &mine,
                        &my_vias,
                        &groups[gi],
                        &goals,
                        stubs,
                    ));
                }
            }
            // A break-out over a trace the net already has leads nowhere new; where there is
            // nothing else, it is still better than an open connection.
            let new = |t: &Terminal| {
                old_nodes.binary_search(&t.node).is_err()
                    && t.stub.is_none_or(|s| {
                        let s = &stubs[s as usize];
                        s.tap || !old.iter().any(|o| access::runs_over(board, s, o))
                    })
            };
            if ts.iter().any(new) {
                ts.retain(new);
            }
            ts
        };
        let no_via = no_via_nets.contains(&net);
        // Vias the net already has (pair trunk, direct links, escapes, kept copper) count
        // against its limit.
        let via_budget = board.nets[net.idx()].constraints.max_vias.map(|m| {
            let have = board.vias.iter().filter(|v| v.net == net).count();
            m.saturating_sub(u32::try_from(have).unwrap_or(u32::MAX))
        });
        let push_job = |jobs: &mut Vec<NetJob>, term_groups: Vec<Vec<Terminal>>, plane| {
            let tbox = term_groups
                .iter()
                .flatten()
                .map(|t| {
                    let (i, j, _) = grid.coords(t.node);
                    (i, j, i, j)
                })
                .reduce(|a, b| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3)))
                .unwrap_or((0, 0, 0, 0));
            let mine: Vec<&escape::Escape> = escapes.iter().filter(|e| e.net == net).collect();
            let (mut fixed_nodes, mut fixed_edges) = (old_nodes.clone(), old_edges.clone());
            if !mine.is_empty() {
                let (nodes, edges) = escape::keepout(grid, &mine, cp.geom.track_radius);
                fixed_nodes.extend(nodes);
                fixed_edges.extend(edges);
            }
            jobs.push(NetJob {
                net,
                class,
                islands: term_groups,
                tbox,
                costs: np.costs,
                plane,
                fixed_nodes,
                fixed_edges,
                layer_mul: np.layer_mul.clone(),
                cong_scale: np.cong_scale,
                no_via,
                via_budget,
                detour_cap: board.nets[net.idx()].constraints.is_high_speed(),
                tier: np.tier,
                beside: beside(board, grid, net),
            });
        };
        // Where to look for plane sites: around each pad's centre and, for pads wider than
        // the search window (exposed pads), around their side midpoints, where break-outs
        // of large pads leave.
        let centres_of = |g: &[PadId]| -> Vec<ferroute_geom::Point> {
            let reach = plane::WINDOW * i64::from(finer) * grid.pitch;
            g.iter()
                .flat_map(|&p| {
                    let (c, bb) = (board.pad_position(p), board.pad_hull(p).bbox());
                    let mut v = vec![c];
                    if (bb.max.x - bb.min.x).max(bb.max.y - bb.min.y) / 2 > reach {
                        let (mx, my) = ((bb.min.x + bb.max.x) / 2, (bb.min.y + bb.max.y) / 2);
                        v.extend([
                            ferroute_geom::Point::new(bb.min.x, my),
                            ferroute_geom::Point::new(bb.max.x, my),
                            ferroute_geom::Point::new(mx, bb.min.y),
                            ferroute_geom::Point::new(mx, bb.max.y),
                        ]);
                    }
                    v
                })
                .collect()
        };
        let all_centres = centres_of(&groups.iter().flatten().copied().collect::<Vec<_>>());
        // Re-stitch nets: only the hub fill component is a plane (see `stitch_nets`).
        let stitching = stitch.contains(&net);
        let hub_fills: Vec<ferroute_drc::zones::FillPoly<'_>> = if stitching {
            fills
                .iter()
                .zip(&detail.fill_root)
                .filter(|(f, r)| f.net == net && detail.main_root[net.idx()] == Some(**r))
                .map(|(f, _)| f.clone())
                .collect()
        } else {
            Vec::new()
        };
        let net_fills: &[ferroute_drc::zones::FillPoly<'_>] =
            if stitching { &hub_fills } else { &fills };
        let plane_terms = if groups.is_empty() {
            Vec::new()
        } else {
            // Grow the window until the pour is in sight (pads inside a cut-out).
            plane::windows(grid.pitch, finer)
                .into_iter()
                .map(|w| {
                    plane::plane_terminals(
                        grid,
                        &legal[class],
                        &cp.geom,
                        net,
                        net_fills,
                        &all_centres,
                        w,
                    )
                })
                .find(|t| !t.is_empty())
                .unwrap_or_default()
        };
        if plane_terms.is_empty() {
            // No pour to reach: the pads of the net connect among themselves.
            if groups.len() < 2 {
                continue;
            }
            let mut term_groups: Vec<Vec<Terminal>> =
                (0..groups.len()).map(|gi| group_terms(&mut stubs, gi)).collect();
            term_groups.retain(|t| !t.is_empty());
            // Pads without a way out stay open; the others need not wait for them.
            if term_groups.len() < 2 || (cfg.area.is_none() && term_groups.len() < groups.len()) {
                failed.push(net);
            }
            if term_groups.len() < 2 {
                continue;
            }
            push_job(&mut jobs, term_groups, Vec::new());
            continue;
        }
        // A net with a pour: every pad island that does not touch the fill gets a dog-bone
        // to the plane. Islands close together are one job (`plane::together`): where a via
        // of its own costs more than a trace to its neighbour's, a pad takes the trace. On
        // crowded boards the vias of every pad by itself take the room signals need. Apart
        // from that the jobs stay small: local negotiation, independent rip-up. Islands that
        // cannot reach the plane at all (nothing to land a via on, or walled in) link to the
        // nearest island that can.
        let mut unreachable: Vec<(usize, Vec<Terminal>)> = Vec::new();
        let mut reachable: Vec<(usize, Vec<Terminal>)> = Vec::new();
        let mut sites: Vec<Vec<Terminal>> = Vec::new();
        for (gi, g) in groups.iter().enumerate().filter(|&(gi, _)| !on_plane[gi]) {
            let mut pad_terms = group_terms(&mut stubs, gi);
            if pad_terms.is_empty() {
                failed.push(net);
                continue;
            }
            if stitching {
                // The island may also leave from via sites inside its own (small) fill.
                let own: Vec<ferroute_drc::zones::FillPoly<'_>> = fills
                    .iter()
                    .zip(&detail.fill_root)
                    .filter(|(f, r)| f.net == net && **r == detail.group_root[net.idx()][gi])
                    .map(|(f, _)| f.clone())
                    .collect();
                pad_terms.extend(plane::plane_terminals(
                    grid,
                    &legal[class],
                    &cp.geom,
                    net,
                    &own,
                    &centres_of(g),
                    plane::WINDOW * i64::from(finer),
                ));
            }
            // The nearest plane sites the island can actually reach: the search window grows
            // (a pad inside a pour cut-out reaches the plane at the cut-out's edge).
            let from: Vec<_> = pad_terms.iter().map(|t| t.node).collect();
            let reach = plane::windows(grid.pitch, finer).into_iter().find_map(|w| {
                let terms = plane::plane_terminals(
                    grid,
                    &legal[class],
                    &cp.geom,
                    net,
                    net_fills,
                    &centres_of(g),
                    w,
                );
                (!terms.is_empty()
                    && plane::reaches_within(grid, &legal[class], net, &from, &terms, w))
                .then_some(terms)
            });
            if reach.is_none() {
                tracing::debug!(
                    net = net.0,
                    at = ?board.pad_position(g[0]),
                    pad_terms = pad_terms.len(),
                    "plane island cannot reach its pour"
                );
            }
            if let Some(terms) = reach {
                reachable.push((gi, pad_terms));
                sites.push(terms);
            } else {
                unreachable.push((gi, pad_terms));
            }
        }
        let centres: Vec<Vec<Point>> =
            reachable.iter().map(|(gi, _)| centres_of(&groups[*gi])).collect();
        for mine in plane::together(&centres, plane::NEIGHBOUR_NM, plane::MOST_TOGETHER) {
            let pads = mine.iter().map(|&k| reachable[k].1.clone());
            let mut islands: Vec<Vec<Terminal>> = pads.collect();
            islands.extend(mine.iter().map(|&k| std::mem::take(&mut sites[k])));
            push_job(&mut jobs, islands, (mine.len()..2 * mine.len()).collect());
        }
        if stitching {
            tracing::info!(
                net = net.0,
                islands = groups.len(),
                hub_terminals = plane_terms.len(),
                reachable = reachable.len(),
                unreachable = unreachable.len(),
                "re-stitch jobs"
            );
        }
        // Each unreachable island links to the nearest islands that have a dog-bone (their
        // terminals pooled as alternatives of one target island), or to the plane if none.
        for (gi, terms) in unreachable {
            let anchor = board.pad_position(groups[gi][0]);
            let dist = |gj: usize| {
                groups[gj]
                    .iter()
                    .map(|&p| (board.pad_position(p) - anchor).norm2())
                    .min()
                    .unwrap_or(u128::MAX)
            };
            reachable.sort_by_key(|(gj, _)| (dist(*gj), *gj));
            let pool: Vec<Terminal> =
                reachable.iter().take(8).flat_map(|(_, t)| t.iter().cloned()).collect();
            plane_fallback_links += 1;
            push_job(
                &mut jobs,
                vec![terms, if pool.is_empty() { plane_terms.clone() } else { pool }],
                Vec::new(),
            );
        }
    }
    let mut order: Vec<usize> = (0..jobs.len()).collect();
    order.sort_by_key(|&j| {
        let b = jobs[j].tbox;
        let hpwl = (b.2 - b.0) + (b.3 - b.1);
        // Dog-bones go last: signals claim their channels first, the dog-bones then take
        // whatever interstices stay free. What stays in conflict in the end is another matter:
        // there the signals give way (`negotiate`, legalisation).
        let dogbone = !jobs[j].plane.is_empty();
        let rank = cfg.first.iter().position(|&n| n == jobs[j].net).unwrap_or(usize::MAX);
        // Critical nets (pairs, clocks, high-speed) first: later nets route around them.
        (rank, jobs[j].tier, dogbone, hpwl, splitmix64(cfg.seed ^ u64::from(jobs[j].net.0)))
    });
    let ncfg = NegotiationConfig {
        keep_branches: cfg.keep_branches,
        fewest_give_way: cfg.fewest_give_way,
        // Late in a run with a limit time is always short, but re-routes of some nets are not
        // what the finishing depends on.
        swaps: if cfg.nets.is_some() { cfg.swaps.later() } else { cfg.swaps },
        small_board: cfg.lns.small_board,
        deadline: cfg.deadline.clone(),
        max_iterations: cfg.max_iterations,
        pres_fac_first: cfg.pres_fac_first,
        pres_fac_mult: cfg.pres_fac_mult,
        hist_fac: cfg.hist_fac,
        costs: base_costs,
        margin: cfg.margin * finer,
        vm: vm.clone(),
        pour: pour::build(grid, board, cfg.pour_track_cost, &cfg.pour_avoid, cfg.plane_gap_cost),
        lean: cfg.lean.map_or_else(Vec::new, |lean| {
            let planes = ferroute_board::policy::plane_layers(board);
            let plane = |l: &ferroute_board::LayerId| planes.iter().any(|p| p.layer == *l);
            lean::dir_costs(lean, &grid.layers.iter().map(plane).collect::<Vec<_>>())
        }),
        batch: cfg.batch,
    };
    let t1 = Instant::now();
    let (routes, nstats) = negotiate(
        grid,
        legal,
        plan,
        &jobs,
        &stubs,
        &access::stub_conflicts(&stubs, plan),
        &ncfg,
        &order,
    );
    let negotiation_ms = t1.elapsed().as_secs_f64() * 1e3;

    // Emit + final DRC gate.
    let t2 = Instant::now();
    let mut per_net: Vec<(NetId, Vec<ferroute_board::Track>, Vec<ferroute_board::Via>, bool)> =
        jobs.iter()
            .zip(&routes)
            .map(|(job, r)| {
                let (t, v) =
                    emit::emit(board, grid, &stubs, job.net, &plan.classes[job.class].geom, r);
                (job.net, t, v, r.complete)
            })
            .collect();
    // INV-RULE-1 backstop: a net with several jobs (dog-bones) or fixed vias could still
    // end up over its via limit; its last routes give way and are reported failed.
    let over_limit = enforce_via_limits(board, &mut per_net);
    if !over_limit.is_empty() {
        tracing::warn!(?over_limit, "routes dropped to keep nets within max_vias");
    }
    let mut gate_rips = 0usize;
    let mut link_rips: Vec<NetId> = Vec::new();
    loop {
        let edit = assemble(&per_net, &links, &escapes);
        let mut after = original.clone();
        after.apply(&edit);
        let rep = ferroute_drc::check(
            &after,
            &DrcConfig { courtyards: false, connectivity: false, ..DrcConfig::default() },
        );
        let mut bad: Vec<NetId> = Vec::new();
        for v in rep.introduced() {
            for item in std::iter::once(v.a).chain(v.b) {
                match item {
                    ItemRef::Track(t) if t as usize >= original.tracks.len() => {
                        bad.push(after.tracks[t as usize].net);
                    }
                    ItemRef::Arc(a) if a as usize >= original.arcs.len() => {
                        bad.push(after.arcs[a as usize].net);
                    }
                    ItemRef::Via(t) if t as usize >= original.vias.len() => {
                        bad.push(after.vias[t as usize].net);
                    }
                    _ => {}
                }
            }
        }
        bad.sort_unstable();
        bad.dedup();
        // Only nets of this pass can be ripped (the pair stage's copper is verified apart).
        bad.retain(|n| {
            per_net.iter().any(|e| e.0 == *n)
                || links.iter().any(|l| l.track.net == *n)
                || escapes.iter().any(|e| e.net == *n)
        });
        if bad.is_empty() {
            break;
        }
        tracing::error!(
            ?bad,
            first = ?rep.introduced().take(4).collect::<Vec<_>>(),
            "DRC gate removed routed nets (router/oracle disagreement)"
        );
        let mut removed = false;
        for e in &mut per_net {
            if bad.contains(&e.0) && (e.3 || !e.1.is_empty() || !e.2.is_empty()) {
                e.1.clear();
                e.2.clear();
                e.3 = false;
                gate_rips += 1;
                removed = true;
            }
        }
        // A net's direct pad-to-pad links are part of its copper too.
        let before = links.len();
        links.retain(|l| {
            let rip = bad.contains(&l.track.net);
            if rip {
                link_rips.push(l.track.net);
            }
            !rip
        });
        removed |= links.len() != before;
        let before = escapes.len();
        escapes.retain(|e| !bad.contains(&e.net));
        removed |= escapes.len() != before;
        if !removed {
            // Nothing left to rip: stop instead of spinning. The pipeline's final oracle gate
            // still refuses any output with an introduced violation.
            tracing::error!(?bad, "DRC gate cannot remove the remaining violations");
            break;
        }
    }
    // Gridless clean-up of the emitted copper (guarded by the oracle inside).
    // Redundant same-net copper loops go first, so the passes below see a tree.
    tracing::debug!(gate_loop_ms = t2.elapsed().as_secs_f64() * 1e3, "gate loop");
    let open = !failed.is_empty() || !link_rips.is_empty() || per_net.iter().any(|e| !e.3);
    failed.extend(per_net.iter().filter(|e| !e.3).map(|e| e.0));
    failed.extend(link_rips.iter().copied());
    failed.sort_unstable();
    failed.dedup();
    let routed = assemble(&per_net, &links, &escapes);
    let with_stage = |mut edit: BoardEdit| {
        // Coupled pairs are emitted exactly as built: the gridless passes only see them as
        // fixed obstacles (they are Existing copper of `original`).
        edit.new_tracks.splice(0..0, pair_tracks.iter().cloned());
        edit.new_vias.splice(0..0, stage.vias());
        edit.new_arcs.splice(0..0, stage.arcs());
        edit
    };
    if !viable(&with_stage(routed.clone()), &failed) {
        return Ok(None);
    }
    let polished = polish(original, &routed, cfg, open);
    let gate_ms = t2.elapsed().as_secs_f64() * 1e3;
    let Measured {
        right_angle_bends,
        near_pad_bends,
        slivers,
        via_jogs,
        plane_gap_um,
        via_in_pad,
        topo,
    } = measure(original, &polished);
    // `original` already holds the pair stage's copper.
    let after = {
        let mut b = original.clone();
        b.apply(&polished);
        b
    };
    let edit = with_stage(polished);
    let pair_details = diffpair::details(original, stage);
    let stats = RouteStats {
        pitch,
        grid: (grid.nx, grid.ny, grid.nl()),
        reservation: plan.classes.iter().map(plan::ClassPlan::extents).collect(),
        hole_channel: plan.via_gap,
        nets_attempted: jobs.len(),
        nets_routed: per_net.iter().filter(|e| e.3).count(),
        nets_failed: failed.len(),
        tracks: edit.new_tracks.len(),
        vias: edit.new_vias.len(),
        blind_vias: edit
            .new_vias
            .iter()
            .filter(|v| v.kind == ferroute_board::ViaKind::Blind)
            .count(),
        buried_vias: edit
            .new_vias
            .iter()
            .filter(|v| v.kind == ferroute_board::ViaKind::Buried)
            .count(),
        micro_vias: edit
            .new_vias
            .iter()
            .filter(|v| v.kind == ferroute_board::ViaKind::Micro)
            .count(),
        via_in_pad,
        self_loops: topo.self_loops,
        self_overlaps: topo.self_overlaps,
        s_jogs: topo.s_jogs,
        via_in_pad_tried: 0,
        via_in_pad_gain: 0,
        plane_fallback_links,
        right_angle_bends,
        near_pad_bends,
        slivers,
        via_jogs,
        plane_gap_um,
        wirelength_nm: edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() + 0.0,
        negotiation: nstats,
        accel_backend: accel_name.clone(),
        drc_gate_rips: gate_rips,
        order_rounds_run: 0,
        escape_balls: escapes.len(),
        escape_vias: escapes.iter().map(|e| e.vias.len()).sum(),
        lns_rounds_run: 0,
        lns_accepted: 0,
        detour_excess_mm: 0.0,
        coupled_pairs: stage.coupled.iter().map(|c| board_pairs[c.pair].name(original)).collect(),
        topo: None,
        pair_reports: diffpair::final_reports(&after, &pair_details),
        pair_details,
        uncoupled_pairs: stage
            .uncoupled
            .iter()
            .map(|(k, why)| {
                let limit = if no_via_nets.contains(&board_pairs[*k].p) {
                    " [max_vias = 0: both nets stay on one layer, reported unmet if impossible]"
                } else {
                    ""
                };
                format!("{}: {why}{limit}", board_pairs[*k].name(original))
            })
            .collect(),
    };
    Ok(Some(RouteOutcome {
        edit,
        stats,
        timings: Timings { legality_ms, negotiation_ms, gate_ms },
        failed,
    }))
}

/// Chooses the lattice pitch and origin.
///
/// Straight pad approaches need pad *axes* on lattice lines, so the origin is chosen per
/// axis: the x offset that puts the most pad centres on lattice columns and, independently,
/// the y offset that puts the most on lattice rows. Unless `pitch` is given, pitches from
/// the minimum (default-class width + clearance) up to +15 % in 0.05 mm steps are tried
/// and the one aligning the most pad axes wins (ties → the smaller pitch, i.e. more
/// routing capacity). Deterministic.
#[must_use]
pub fn choose_lattice(
    board: &Board,
    bbox: Rect,
    pitch: Option<Coord>,
) -> (Coord, ferroute_geom::Point) {
    const STEP: Coord = 50_000;
    let centres: Vec<ferroute_geom::Point> = board
        .pad_ids()
        .filter(|&id| !board.pad(id).layers.is_empty() && board.pad(id).net != NetId::NONE)
        .map(|id| board.pad_position(id))
        .collect();
    let best_offset = |vals: &mut dyn Iterator<Item = Coord>, min: Coord, p: Coord| {
        let mut counts: std::collections::BTreeMap<Coord, u32> = std::collections::BTreeMap::new();
        for v in vals {
            *counts.entry((v - min).rem_euclid(p)).or_insert(0) += 1;
        }
        counts
            .iter()
            .max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))
            .map_or((0, 0), |(&r, &c)| (r, c))
    };
    let evaluate = |p: Coord| {
        let (rx, sx) = best_offset(&mut centres.iter().map(|c| c.x), bbox.min.x, p);
        let (ry, sy) = best_offset(&mut centres.iter().map(|c| c.y), bbox.min.y, p);
        // Largest origin ≤ bbox.min congruent to the chosen residues.
        let ox = if rx == 0 { bbox.min.x } else { bbox.min.x + rx - p };
        let oy = if ry == 0 { bbox.min.y } else { bbox.min.y + ry - p };
        (sx + sy, ferroute_geom::Point::new(ox, oy))
    };
    let candidates: Vec<Coord> = match pitch {
        Some(p) => vec![p],
        None => {
            let p0 = default_pitch(&board.rules);
            let first = (p0 + STEP - 1) / STEP * STEP;
            std::iter::once(p0)
                .chain((first..=p0 + p0 * 15 / 100).step_by(50_000).filter(|&p| p > p0))
                .collect()
        }
    };
    let mut best: Option<(u32, Coord, ferroute_geom::Point)> = None;
    for p in candidates {
        let (score, origin) = evaluate(p);
        if best.is_none_or(|b| score > b.0) {
            best = Some((score, p, origin));
        }
    }
    best.map_or((default_pitch(&board.rules), bbox.min), |b| (b.1, b.2))
}

type NetCopper = (NetId, Vec<ferroute_board::Track>, Vec<ferroute_board::Via>, bool);

fn assemble(
    per_net: &[NetCopper],
    links: &[direct::Link],
    escapes: &[escape::Escape],
) -> BoardEdit {
    BoardEdit {
        new_arcs: Vec::new(),
        moves: Vec::new(),
        new_tracks: links
            .iter()
            .flat_map(|l| l.tracks().cloned())
            .chain(escapes.iter().flat_map(|e| e.tracks.iter().cloned()))
            .chain(per_net.iter().flat_map(|e| e.1.iter().cloned()))
            .collect(),
        new_vias: links
            .iter()
            .flat_map(|l| l.vias.iter().cloned())
            .chain(escapes.iter().flat_map(|e| e.vias.iter().cloned()))
            .chain(per_net.iter().flat_map(|e| e.2.iter().cloned()))
            .collect(),
        zone_fills: Vec::new(),
        new_zones: Vec::new(),
    }
}

/// Terminal at the end of the planned escape of `pad`, when the escape is still usable:
/// its end node must be legal for `net`.
fn escape_terminal(
    grid: &Grid,
    leg: &ClassLegality,
    net: NetId,
    escapes: &[escape::Escape],
    pad: PadId,
) -> Option<access::Terminal> {
    let end = escapes.iter().find(|e| e.pad == pad)?.end;
    let l = grid.grid_layer(end.layer)?;
    let (i, j) = (
        u32::try_from((end.point.x - grid.origin.x) / grid.pitch).ok()?,
        u32::try_from((end.point.y - grid.origin.y) / grid.pitch).ok()?,
    );
    let node = grid.idx(i, j, l);
    allows(leg.node[node as usize], net).then_some(access::Terminal {
        node,
        stub: None,
        heading: Some(end.heading),
    })
}

/// Escape plan for the area `arrays` of `work` (see [`escape`]): lone balls of requested
/// nets without a pour of their own, outside coupled pairs.
/// One emitted job: net, tracks, vias, complete.
type EmittedJob = (NetId, Vec<ferroute_board::Track>, Vec<ferroute_board::Via>, bool);

/// Drops the last emitted routes of every net whose vias (those already on `board` plus
/// the emitted ones) exceed its `max_vias`, until it is within the limit; dropped routes
/// become incomplete (reported failed). Returns the nets that lost a route.
fn enforce_via_limits(board: &Board, per_net: &mut [EmittedJob]) -> Vec<NetId> {
    let mut hit = Vec::new();
    let nets: std::collections::BTreeSet<NetId> = per_net.iter().map(|e| e.0).collect();
    for net in nets {
        let Some(limit) = board.nets.get(net.idx()).and_then(|n| n.constraints.max_vias) else {
            continue;
        };
        let have = board.vias.iter().filter(|v| v.net == net).count();
        let mut total =
            have + per_net.iter().filter(|e| e.0 == net).map(|e| e.2.len()).sum::<usize>();
        for e in per_net.iter_mut().rev().filter(|e| e.0 == net) {
            if total <= limit as usize {
                break;
            }
            if e.2.is_empty() {
                continue;
            }
            total -= e.2.len();
            e.1.clear();
            e.2.clear();
            e.3 = false;
            hit.push(net);
        }
    }
    hit.sort_unstable();
    hit.dedup();
    hit
}

fn plan_escapes(
    work: &Board,
    grid: &Grid,
    vm: &vspan::ViaModel,
    arrays: &[escape::Array],
    cfg: &RouterConfig,
    pair_nets: &[NetId],
) -> Vec<escape::Escape> {
    let (islands, on_plane) = pad_islands_with_planes(work);
    let pours: Vec<NetId> = ferroute_drc::zones::fill_polys(work).iter().map(|f| f.net).collect();
    let mut lone = vec![false; work.pads.len()];
    for (n, groups) in islands.iter().enumerate() {
        for (g, grp) in groups.iter().enumerate() {
            if grp.len() == 1 && !on_plane[n][g] {
                lone[grp[0].idx()] = true;
            }
        }
    }
    let eligible = |pad: PadId| {
        let net = work.pad(pad).net;
        lone[pad.idx()]
            && !pours.contains(&net)
            && !pair_nets.contains(&net)
            && cfg.nets.as_ref().is_none_or(|v| v.contains(&net))
            // An escape adds a via: never for a net that may not have one (INV-RULE-1).
            && work.nets[net.idx()].constraints.max_vias != Some(0)
    };
    let obs = Obstacles::from_board(work);
    escape::plan(
        work,
        &obs,
        &plan::class_geoms(&work.rules),
        grid,
        vm,
        arrays,
        cfg.escape_rings,
        &eligible,
    )
}

fn build_accel(
    grid: &Grid,
    obs: &Obstacles,
    plan: &Plan,
    pref: Accel,
) -> (Option<AccelField>, String) {
    let bp = match pref {
        Accel::None => return (None, "exact".into()),
        Accel::Auto => ferroute_gpu::BackendPreference::Auto,
        Accel::Cpu => ferroute_gpu::BackendPreference::Cpu,
        Accel::Gpu => ferroute_gpu::BackendPreference::Gpu,
    };
    let Ok(backend) = ferroute_gpu::select_backend(bp) else {
        return (None, "exact (accelerator unavailable)".into());
    };
    let reach = obs.reach
        + plan.classes.iter().map(|c| c.geom.track_radius.max(c.geom.clearance)).max().unwrap_or(0)
        + 2 * plan.pitch;
    match AccelField::compute(grid, obs, backend.as_ref(), reach.max(1)) {
        Ok(f) => {
            let name = f.backend.to_owned();
            (Some(f), name)
        }
        Err(e) => (None, format!("exact (accelerator error: {e})")),
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod via_span_tests;

#[cfg(test)]
mod escape_tests;
#[cfg(test)]
mod own_copper_tests;

#[cfg(test)]
mod custom_rule_tests;

#[cfg(test)]
mod policy_tests;

#[cfg(test)]
mod batch_tests;
#[cfg(test)]
mod lean_tests;
#[cfg(test)]
mod pin_row_tests;
