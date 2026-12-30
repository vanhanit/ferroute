// SPDX-License-Identifier: AGPL-3.0-only
//! Shorter trees for the nets of a finished routing.
//!
//! Negotiation reacts to conflicts only: a net that found its way taken goes round, and stays
//! there when the others have long moved on. Here every net is first routed as if the traces
//! that may move were not there. Where that is much cheaper than what the net has, the net and
//! the traces in the way of the better tree are routed again together, and the result stays if
//! the weighted cost of the whole board falls ([`Metrics::cost_um`]) and nothing opens.

use crate::blockers::Way;
use crate::lns::{
    Accept, Accepted, Crossing, LnsConfig, Metrics, coupled_free, fixed_board, gate, measure,
    merged, refresh_stats, replan_local,
};
use crate::{Core, RouteError, RouteOutcome, RouterConfig, VIA_COST_UM};
use ferroute_board::{Board, BoardEdit, NetId};
use ferroute_drc::connectivity;
use ferroute_geom::{Coord, Point, Rect};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};

/// Nets tried side by side, from the same copper. A fixed number, so that the result does not
/// depend on the machine.
const BATCH: usize = 8;
/// Least gain (µm of [`Metrics::cost_um`]) worth a try.
const WORTH: u64 = 2_000;
/// Most other nets that move for one.
const MAX_MOVED: usize = 10;
/// Room round a net's pads that its better tree may use (nm).
const ROOM: Coord = 5_000_000;
/// Times all nets are gone through at most.
const PASSES: usize = 3;
/// Another pass only follows one that saved at least one part in so many.
const LEAST_PASS: u64 = 200;

/// The better tree of a net, and how much it would save.
struct Wish {
    net: NetId,
    way: Way,
    bbox: Rect,
    cost: u64,
}

/// Wire and vias of `net` in `edit`, weighted (µm).
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn cost(edit: &BoardEdit, net: NetId) -> u64 {
    let tracks = edit.new_tracks.iter().filter(|t| t.net == net).map(|t| t.start.dist(t.end));
    let arcs = edit.new_arcs.iter().filter(|a| a.net == net).map(ferroute_board::ArcTrack::length);
    let vias = edit.new_vias.iter().filter(|v| v.net == net).count() as u64;
    (tracks.chain(arcs).sum::<f64>() / 1e3) as u64 + vias * VIA_COST_UM
}

/// Boxes of the traces and vias that only one of two edits has.
fn differences(a: &BoardEdit, b: &BoardEdit) -> Vec<Rect> {
    type Item = (Point, Point, NetId, Option<ferroute_board::LayerId>);
    let items = |e: &BoardEdit| -> BTreeSet<Item> {
        let tracks = e.new_tracks.iter().map(|t| (t.start, t.end, t.net, Some(t.layer)));
        let arcs = e.new_arcs.iter().map(|t| (t.start, t.end, t.net, Some(t.layer)));
        let vias = e.new_vias.iter().map(|v| (v.pos, v.pos, v.net, None));
        tracks.chain(arcs).chain(vias).collect()
    };
    let (a, b) = (items(a), items(b));
    a.symmetric_difference(&b).filter_map(|i| Rect::from_points(&[i.0, i.1])).collect()
}

/// Connections missing on `board` with `edit` once the pours are cut back round it.
fn open_once_cut(board: &Board, edit: &BoardEdit) -> usize {
    let mut b = board.clone();
    b.apply(edit);
    for (zone, fills) in ferroute_drc::fill::fill_zones(&b).fills {
        b.zones[zone as usize].fills = fills;
    }
    connectivity::analyse(&b, &ferroute_drc::copper_items(&b)).connections_missing
}

/// The changes that `found` made to `base`, as far as they go together.
fn merge(board: &Board, base: &BoardEdit, found: &[(Accepted, NetId)]) -> Option<Accepted> {
    let (first, rest) = found.split_first()?;
    Some(rest.iter().fold(first.0.clone(), |cur, (next, _)| {
        merged(board, base, &cur, &next.out.edit, Accept::Cheaper).unwrap_or(cur)
    }))
}

/// `net` routed on `bare`, where the traces that may move are gone.
fn wish(bare: &Board, cfg: &RouterConfig, net: NetId) -> Result<Option<Wish>, RouteError> {
    let pads: Vec<Point> =
        bare.pad_ids().filter(|&p| bare.pad(p).net == net).map(|p| bare.pad_position(p)).collect();
    let sub = RouterConfig {
        core: Core::Lattice,
        nets: Some(vec![net]),
        area: Rect::from_points(&pads).map(|r| r.inflate(ROOM)),
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..cfg.lns },
        swaps: crate::Swaps::Off,
        batch: None,
        ..cfg.clone()
    };
    let out = crate::route(bare, &sub)?;
    let way = Way::of(net, &out.edit);
    let bbox = way.bbox();
    Ok(bbox.filter(|_| out.failed.is_empty()).map(|bbox| Wish {
        net,
        way,
        bbox,
        cost: cost(&out.edit, net),
    }))
}

/// Gives nets of `out` (a routing of `board`) shorter trees.
/// Never returns anything worse than `out`.
///
/// # Errors
/// [`RouteError`] from the router.
pub fn shorten(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    let Some(first) = gate(board, &out.edit) else { return Ok(out) };
    let nets: BTreeSet<NetId> = out
        .edit
        .new_tracks
        .iter()
        .map(|t| t.net)
        .chain(out.edit.new_vias.iter().map(|v| v.net))
        .collect();
    let loose = coupled_free(board, &out, &nets.into_iter().collect::<Vec<_>>());
    let bare = fixed_board(board, &out.edit, &loose);
    let metrics: Metrics = measure(board, &out.edit, &out.failed);
    let mut cur = Accepted { out, metrics, gate: first };
    crate::progress::step(|| format!("shorter ways: looking at {} nets", loose.len()));
    let wishes: Vec<Wish> = loose
        .par_iter()
        .map(|&n| if cfg.deadline.expired() { Ok(None) } else { wish(&bare, cfg, n) })
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .flatten()
        .collect();
    let before = cur.metrics;
    let cut_open = open_once_cut(board, &cur.out.edit);
    // Where copper changed, in order, and how much of that a net had seen when its try failed.
    let mut changes: Vec<Rect> = Vec::new();
    let mut seen: BTreeMap<NetId, usize> = BTreeMap::new();
    for _ in 0..PASSES {
        let gain = |w: &Wish, cur: &Accepted| cost(&cur.out.edit, w.net).saturating_sub(w.cost);
        let mut todo: Vec<(u64, &Wish)> =
            wishes.iter().map(|w| (gain(w, &cur), w)).filter(|g| g.0 >= WORTH).collect();
        todo.retain(|(_, w)| {
            seen.get(&w.net).is_none_or(|&s| changes[s..].iter().any(|r| r.intersects(w.bbox)))
        });
        todo.sort_by_key(|(g, w)| (std::cmp::Reverse(*g), w.net));
        let was = cur.metrics.cost_um();
        for batch in todo.chunks(BATCH) {
            if cfg.deadline.expired() {
                break;
            }
            crate::progress::tick(|| {
                format!("shorter ways: {:.1} mm of track", cur.metrics.wire_um as f64 / 1e3)
            });
            let results: Vec<Option<Accepted>> = batch
                .par_iter()
                .map(|(_, w)| better(board, cfg, &cur, w, &loose))
                .collect::<Result<_, RouteError>>()?;
            let base = cur.out.edit.clone();
            let mut found: Vec<(Accepted, NetId)> = Vec::new();
            for (next, (_, w)) in results.into_iter().zip(batch) {
                match next {
                    Some(next) => found.push((next, w.net)),
                    None => _ = seen.insert(w.net, changes.len()),
                }
            }
            // The best comes first: what does not go with it stays out.
            found.sort_by_key(|(f, net)| (f.metrics.cost_um(), *net));
            let Some(mut all) = merge(board, &base, &found) else { continue };
            tracing::debug!(found = found.len(), "shorter ways: cutting pours");
            if open_once_cut(board, &all.out.edit) > cut_open {
                // Some of them cut a pour that joins pads: those stay as they were.
                let open: Vec<usize> =
                    found.par_iter().map(|(f, _)| open_once_cut(board, &f.out.edit)).collect();
                let (good, bad): (Vec<_>, Vec<_>) =
                    found.into_iter().zip(open).partition(|(_, open)| *open <= cut_open);
                tracing::debug!(bad = bad.len(), good = good.len(), "shorter ways: a pour was cut");
                seen.extend(bad.iter().map(|((_, net), _)| (*net, changes.len())));
                let good: Vec<(Accepted, NetId)> = good.into_iter().map(|(f, _)| f).collect();
                let Some(rest) = merge(board, &base, &good) else { continue };
                all = rest;
                if good.len() > 1 && open_once_cut(board, &all.out.edit) > cut_open {
                    all = good.into_iter().next().expect("two").0;
                }
            }
            changes.extend(differences(&base, &all.out.edit));
            cur = all;
        }
        if cfg.deadline.expired() || cur.metrics.cost_um() + was / LEAST_PASS > was {
            break;
        }
    }
    tracing::debug!(
        wire_um = before.wire_um,
        now_um = cur.metrics.wire_um,
        vias = before.vias,
        now_vias = cur.metrics.vias,
        "shorter ways done"
    );
    if cur.metrics != before {
        refresh_stats(board, &mut cur.out, &cur.metrics);
    }
    Ok(cur.out)
}

/// `cur` with the tree `w` would like, or the best the traces in its way leave room for. Where
/// moving those gains nothing, the net alone is routed again round all others.
fn better(
    board: &Board,
    cfg: &RouterConfig,
    cur: &Accepted,
    w: &Wish,
    loose: &[NetId],
) -> Result<Option<Accepted>, RouteError> {
    let edit = &cur.out.edit;
    let hit = w.way.nets(board, &edit.new_tracks, &edit.new_arcs, &edit.new_vias);
    let movable = hit.len() <= MAX_MOVED && hit.iter().all(|n| loose.contains(n));
    let together = movable.then(|| (w.way.clone(), hit.clone()));
    let alone = (!hit.is_empty()).then(|| (Way::of(w.net, &BoardEdit::default()), BTreeSet::new()));
    for (way, others) in together.into_iter().chain(alone) {
        let hood: Vec<NetId> = std::iter::once(w.net).chain(others).collect();
        let tries = crate::window::orders(board, w.net, &hood);
        let crossing = Crossing::Tree(way, w.net, w.bbox);
        let found = replan_local(board, cfg, cur, &hood, &tries, &crossing, Accept::Cheaper, None)?;
        tracing::debug!(
            net = w.net.0,
            in_the_way = hit.len(),
            moved = hood.len() - 1,
            cost_before = cur.metrics.cost_um(),
            cost_after = found.as_ref().map(|a| a.metrics.cost_um()),
            wished = w.cost,
            "shorter way"
        );
        if found.is_some() {
            return Ok(found);
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::default_pitch;
    use ferroute_board::builder::{BoardBuilder, mm, pt10};
    use ferroute_board::{LayerId, Origin, Track};

    /// Net A goes round net B, which a stroke of its own would let pass: B's pads lie on both
    /// sides of A's straight way, but B could go round itself just as well.
    fn detour() -> (Board, RouteOutcome) {
        let mut b = BoardBuilder::new(mm(40), mm(30), 1);
        let (a, n, x) = (b.net("A"), b.net("B"), b.net("X"));
        b.smd2("R1", pt10(50, 150), 0.0, x, a);
        b.smd2("R2", pt10(350, 150), 0.0, a, x);
        b.smd2("R3", pt10(200, 120), 0.0, n, x);
        b.smd2("R4", pt10(200, 100), 0.0, n, x);
        let board = b.build();
        let track = |net, p: (i32, i32), q: (i32, i32)| Track {
            start: pt10(p.0.into(), p.1.into()),
            end: pt10(q.0.into(), q.1.into()),
            width: 200_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let edit = BoardEdit {
            new_tracks: vec![
                // A: down, along the lower edge, up again.
                track(a, (58, 150), (58, 250)),
                track(a, (58, 250), (342, 250)),
                track(a, (342, 250), (342, 150)),
                // B: from R3 round over A's straight way to R4.
                track(n, (192, 120), (192, 200)),
                track(n, (192, 200), (150, 200)),
                track(n, (150, 200), (150, 100)),
                track(n, (150, 100), (192, 100)),
            ],
            ..BoardEdit::default()
        };
        let mut out = RouteOutcome { edit, ..RouteOutcome::default() };
        out.stats.pitch = default_pitch(&board.rules);
        crate::lns::recount(&board, &mut out);
        (board, out)
    }

    #[test]
    fn a_net_gets_its_straight_way_back() {
        let (board, out) = detour();
        let was = gate(&board, &out.edit).expect("legal").missing;
        let cfg = RouterConfig { nets: Some(vec![]), ..RouterConfig::default() };
        let nets = [board.net_by_name("A").unwrap(), board.net_by_name("B").unwrap()];
        let before: u64 = nets.iter().map(|&n| cost(&out.edit, n)).sum();
        let done = shorten(&board, &cfg, out.clone()).expect("shorten");
        assert_eq!(gate(&board, &done.edit).expect("legal").missing, was);
        let after: u64 = nets.iter().map(|&n| cost(&done.edit, n)).sum();
        assert!(cost(&done.edit, nets[0]) < 29_000, "A is straight: {}", cost(&done.edit, nets[0]));
        assert!(before > 60_000 && after < 34_000, "{before} -> {after}");
        assert_eq!(done.edit, shorten(&board, &cfg, out).expect("again").edit, "deterministic");
    }

    /// A's straight way runs through the pour that joins the two pads of G: A keeps its way
    /// round the pour's end.
    #[test]
    fn a_net_does_not_cut_a_pour_that_joins_pads() {
        use ferroute_board::{LayerSet, PadConnection, Zone, ZoneFill};
        let mut b = BoardBuilder::new(mm(40), mm(30), 1);
        let (a, g, x) = (b.net("A"), b.net("G"), b.net("X"));
        b.smd2("R1", pt10(200, 50), 90.0, x, a);
        b.smd2("R2", pt10(200, 250), 90.0, a, x);
        b.smd2("R3", pt10(60, 150), 0.0, g, g);
        b.smd2("R4", pt10(280, 150), 0.0, g, g);
        let mut board = b.build();
        let layer = LayerId(0);
        let outline = ferroute_geom::Polygon::from_rect(Rect::new(pt10(20, 120), pt10(320, 180)));
        board.zones.push(Zone {
            name: String::new(),
            net: g,
            layers: LayerSet::single(layer),
            outline: outline.clone(),
            cutouts: Vec::new(),
            fills: vec![ZoneFill { layer, polys: vec![outline] }],
            clearance: 200_000,
            min_thickness: 150_000,
            priority: 0,
            pad_connection: PadConnection::Solid,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: ferroute_board::IslandRemoval::Always,
            yields: true,
            fixed: false,
        });
        let ends: Vec<Point> = board
            .pad_ids()
            .filter(|&p| board.pad(p).net == a)
            .map(|p| board.pad_position(p))
            .collect();
        let (from, to, east) = (ends[0], ends[1], pt10(360, 0).x);
        let path = [from, Point::new(east, from.y), Point::new(east, to.y), to];
        let new_tracks = path
            .windows(2)
            .map(|w| Track {
                start: w[0],
                end: w[1],
                width: 200_000,
                layer,
                net: a,
                locked: false,
                origin: Origin::Routed,
            })
            .collect();
        let edit = BoardEdit { new_tracks, ..BoardEdit::default() };
        let mut out = RouteOutcome { edit, ..RouteOutcome::default() };
        out.stats.pitch = default_pitch(&board.rules);
        crate::lns::recount(&board, &mut out);
        assert_eq!(
            open_once_cut(&board, &out.edit),
            open_once_cut(&board, &BoardEdit::default()) - 1
        );
        let open = open_once_cut(&board, &out.edit);
        let cfg = RouterConfig { nets: Some(vec![]), ..RouterConfig::default() };
        let done = shorten(&board, &cfg, out).expect("shorten");
        assert_eq!(open_once_cut(&board, &done.edit), open);
    }
}
