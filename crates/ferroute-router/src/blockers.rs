// SPDX-License-Identifier: AGPL-3.0-only
//! What is in the way of an open connection.
//!
//! [`probe`] routes the connection as if the traces of other nets were not there; the copper
//! it then runs into ([`Way::nets`]) is what blocks it. Nets held in place make the probe
//! look for another way.

use crate::lns::LnsConfig;
use crate::{Core, RouteError, RouterConfig};
use ferroute_board::{ArcTrack, Board, BoardEdit, LayerSet, NetId, Track, Via};
use ferroute_drc::connectivity::Unconnected;
use ferroute_geom::{Coord, Hull, Rect};
use std::collections::BTreeSet;

/// Room round the two ends that a probe may use (nm), unless it may go all round.
const ROOM: Coord = 10_000_000;

/// Copper a connection would like to have.
#[derive(Clone, Debug)]
pub struct Way {
    copper: Vec<(Hull, LayerSet)>,
    net: NetId,
}

impl Way {
    /// The new copper of `edit`, all of `net`.
    #[must_use]
    pub fn of(net: NetId, edit: &BoardEdit) -> Self {
        let tracks = edit.new_tracks.iter().map(|t| (t.hull(), LayerSet::single(t.layer)));
        let vias = edit.new_vias.iter().map(|v| (v.hull(), v.layers));
        Self { copper: tracks.chain(vias).collect(), net }
    }

    /// Whether copper of `net` is too close to it.
    #[must_use]
    pub fn meets(&self, board: &Board, net: NetId, hull: &Hull, layers: LayerSet) -> bool {
        net != self.net && {
            let gap = board.clearance_between(self.net, net);
            self.copper.iter().any(|(h, l)| l.intersects(layers) && h.clearance_violated(hull, gap))
        }
    }

    /// The nets of `tracks`, `arcs` and `vias` that are in the way.
    pub fn nets<'a>(
        &self,
        board: &Board,
        tracks: impl IntoIterator<Item = &'a Track>,
        arcs: impl IntoIterator<Item = &'a ArcTrack>,
        vias: impl IntoIterator<Item = &'a Via>,
    ) -> BTreeSet<NetId> {
        let on = LayerSet::single;
        let tracks =
            tracks.into_iter().filter(|t| self.meets(board, t.net, &t.hull(), on(t.layer)));
        let arc = |a: &&ArcTrack| {
            a.hulls().iter().any(|h| self.meets(board, a.net, h, LayerSet::single(a.layer)))
        };
        let arcs = arcs.into_iter().filter(arc);
        let vias = vias.into_iter().filter(|v| self.meets(board, v.net, &v.hull(), v.layers));
        tracks.map(|t| t.net).chain(arcs.map(|a| a.net)).chain(vias.map(|v| v.net)).collect()
    }

    /// The box round it.
    #[must_use]
    pub fn bbox(&self) -> Option<Rect> {
        self.copper.iter().map(|(h, _)| h.bbox()).reduce(Rect::union)
    }
}

/// The lattice of a connection's windows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pitch {
    /// The board's.
    Whole,
    /// Twice as fine ([`RouterConfig::split_pitch`]).
    Half,
    /// The board's, and the connection may go round by anywhere on the board
    /// ([`RouterConfig::all_round`]).
    WholeAllRound,
    /// Twice as fine, and pads may be left beside the middle of a side
    /// ([`RouterConfig::side_entries`]).
    HalfBesideTheMiddle,
    /// The same, four times as fine.
    QuarterBesideTheMiddle,
    /// The same, and traces may end in a pad off its centre ([`RouterConfig::off_centre_ends`]).
    QuarterOffTheCentre,
}

impl Pitch {
    /// From the coarsest to the last resort.
    pub const ALL: [Self; 6] = [
        Self::Whole,
        Self::Half,
        Self::WholeAllRound,
        Self::HalfBesideTheMiddle,
        Self::QuarterBesideTheMiddle,
        Self::QuarterOffTheCentre,
    ];

    /// Whether pads are left beside the middle of a side on it, or traces end off the centre.
    #[must_use]
    pub fn is_last_resort(self) -> bool {
        !matches!(self, Self::Whole | Self::Half | Self::WholeAllRound)
    }

    /// `cfg` on this lattice.
    #[must_use]
    pub fn of(self, cfg: &RouterConfig) -> RouterConfig {
        RouterConfig {
            split_pitch: match self {
                Self::Whole | Self::WholeAllRound => 1,
                Self::Half | Self::HalfBesideTheMiddle => 2,
                Self::QuarterBesideTheMiddle | Self::QuarterOffTheCentre => 4,
            },
            side_entries: self.is_last_resort(),
            all_round: self == Self::WholeAllRound,
            off_centre_ends: self == Self::QuarterOffTheCentre,
            ..cfg.clone()
        }
    }
}

/// New copper for `open` on `board`, from which the traces that may be in the way are gone.
///
/// # Errors
/// [`RouteError`] from the router.
pub fn probe(
    board: &Board,
    open: &Unconnected,
    router: &RouterConfig,
) -> Result<BoardEdit, RouteError> {
    let cfg = RouterConfig {
        core: Core::Lattice,
        nets: Some(vec![open.net]),
        area: (!router.all_round).then(|| Rect::new(open.a, open.b).inflate(ROOM)),
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..router.lns },
        batch: None,
        ..router.clone()
    };
    Ok(crate::route(board, &cfg)?.edit)
}
