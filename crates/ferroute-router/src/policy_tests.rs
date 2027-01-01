// SPDX-License-Identifier: AGPL-3.0-only
//! Tests of the policy wiring: plane layers, per-net layers, auto pairs, criticality order,
//! plane fan-out and via-in-pad as a last resort.
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{
    IslandRemoval, LayerId, LayerSet, Origin, PadConnection, Zone, ZoneFill,
    constraints::NetConstraints,
};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::{Point, Polygon, Rect};

fn cfg() -> RouterConfig {
    RouterConfig { accel: Accel::None, ..RouterConfig::default() }
}

pub(crate) fn zone(net: NetId, layer: u8, w: i64, h: i64, fill: bool) -> Zone {
    let outline = Polygon::from_rect(Rect::new(Point::new(0, 0), Point::new(mm(w), mm(h))));
    let inner = Polygon::from_rect(Rect::new(
        Point::new(300_000, 300_000),
        Point::new(mm(w) - 300_000, mm(h) - 300_000),
    ));
    Zone {
        name: String::new(),
        net,
        layers: LayerSet::single(LayerId(layer)),
        outline,
        cutouts: Vec::new(),
        fills: if fill {
            vec![ZoneFill { layer: LayerId(layer), polys: vec![inner] }]
        } else {
            vec![]
        },
        clearance: 200_000,
        min_thickness: 200_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        islands: IslandRemoval::Always,
        yields: false,
        fixed: false,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
    }
}

/// 4 layers, In1 = GND plane; `signals` parallel signal nets between part pairs.
fn plane_board(signals: usize) -> (Board, Vec<NetId>) {
    let mut b = BoardBuilder::new(mm(40), mm(30), 4);
    let gnd = b.net("GND");
    let mut nets = Vec::new();
    for i in 0..signals {
        let s = b.net(&format!("S{i}"));
        let y = 40 + 40 * i64::try_from(i).unwrap_or(0);
        b.smd2(&format!("R{i}"), pt10(80, y), 0.0, s, gnd);
        b.smd2(&format!("Q{i}"), pt10(300, y), 0.0, s, gnd);
        nets.push(s);
    }
    let mut board = b.build();
    board.zones.push(zone(gnd, 1, 40, 30, false));
    (board, nets)
}

fn routed(board: &Board, cfg: &RouterConfig) -> (Board, RouteOutcome) {
    let out = route(board, cfg).expect("route");
    let mut after = board.clone();
    after.apply(&out.edit);
    (after, out)
}

#[test]
fn signals_never_use_a_gnd_plane_layer() {
    let (board, nets) = plane_board(4);
    let (after, out) = routed(&board, &cfg());
    for t in &out.edit.new_tracks {
        assert!(!nets.contains(&t.net) || t.layer != LayerId(1), "signal on the GND plane: {t:?}");
    }
    assert_eq!(check(&after, &DrcConfig::default()).introduced().count(), 0);
}

/// Two through-hole pins on a board with a GND plane below the top layer, and a trace of
/// another net across the board on the top and the second inner layer.
fn pins_behind_a_wall() -> (Board, NetId) {
    let mut b = BoardBuilder::new(mm(30), mm(14), 4);
    let (gnd, sig, wall) = (b.net("GND"), b.net("SIG"), b.net("WALL"));
    b.header("J1", pt10(60, 70), 0.0, &[sig]);
    b.header("J2", pt10(240, 70), 0.0, &[sig]);
    for layer in [0, 2] {
        b.track(pt10(150, 5), pt10(150, 135), 200_000, layer, wall, Origin::Existing);
    }
    let mut board = b.build();
    board.zones.push(zone(gnd, 1, 30, 14, false));
    (board, sig)
}

#[test]
fn through_hole_pads_are_entered_on_every_layer() {
    let (board, sig) = pins_behind_a_wall();
    let (after, out) = routed(&board, &cfg());
    assert!(out.failed.is_empty(), "{:?}", out.stats);
    assert!(out.edit.new_vias.is_empty(), "a via beside a through-hole pin: {:?}", out.edit);
    assert!(
        out.edit.new_tracks.iter().all(|t| t.net == sig && t.layer == LayerId(3)),
        "{:?}",
        out.edit.new_tracks
    );
    assert_eq!(check(&after, &DrcConfig::default()).introduced().count(), 0);
}

#[test]
fn per_net_layers_are_honoured() {
    let (mut board, nets) = plane_board(2);
    let only = LayerSet::single(LayerId(0)).with(LayerId(2));
    board.nets[nets[0].idx()].constraints =
        NetConstraints { layers: Some(only), ..NetConstraints::default() };
    let (_, out) = routed(&board, &cfg());
    for t in out.edit.new_tracks.iter().filter(|t| t.net == nets[0]) {
        assert!(only.contains(t.layer), "net 0 left its layers: {t:?}");
    }
}

#[test]
fn critical_net_gets_the_straight_corridor() {
    let mut b = BoardBuilder::new(mm(30), mm(14), 2);
    let (clk, sig) = (b.net("CLK"), b.net("SIG"));
    b.smd2("R1", pt10(40, 70), 0.0, clk, NetId(0));
    b.smd2("R2", pt10(260, 70), 0.0, clk, NetId(0));
    b.smd2("R3", pt10(40, 90), 0.0, sig, NetId(0));
    b.smd2("R4", pt10(260, 90), 0.0, sig, NetId(0));
    let mut board = b.build();
    board.nets[clk.idx()].constraints.frequency_hz = Some(100_000_000);
    assert_eq!(ferroute_board::policy::criticality(&board, clk).tier, 1);
    let (_, out) = routed(&board, &cfg());
    assert!(out.failed.is_empty(), "{:?}", out.stats);
    let len = |n: NetId| -> f64 {
        out.edit.new_tracks.iter().filter(|t| t.net == n).map(|t| t.start.dist(t.end)).sum()
    };
    let direct = Point::new(mm(3) + 200_000, mm(7)).dist(Point::new(mm(25) + 200_000, mm(7)));
    assert!(len(clk) <= direct * 1.08, "clock detoured: {} vs {direct}", len(clk));
    assert!(out.edit.new_vias.iter().all(|v| v.net != clk), "clock used a via");
}

#[test]
fn smd_gnd_pad_connects_through_a_nearby_plane_via() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (gnd, s) = (b.net("GND"), b.net("S"));
    b.smd2("R1", pt10(150, 100), 0.0, s, gnd);
    let mut board = b.build();
    board.zones.push(zone(gnd, 1, 30, 20, true));
    let (after, out) = routed(&board, &cfg());
    let gnd_len: f64 =
        out.edit.new_tracks.iter().filter(|t| t.net == gnd).map(|t| t.start.dist(t.end)).sum();
    assert!(gnd_len < 3_000_000.0, "long GND trace: {gnd_len}");
    assert!(out.edit.new_vias.iter().any(|v| v.net == gnd), "no plane via");
    assert_eq!(check(&after, &DrcConfig::default()).introduced().count(), 0);
}

#[test]
fn signal_layers_keep_plane_drops_reachable() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 4);
    let (gnd, s) = (b.net("GND"), b.net("S"));
    b.smd2("R1", pt10(150, 100), 0.0, s, gnd);
    b.smd2("R2", pt10(150, 40), 0.0, s, gnd);
    let mut board = b.build();
    board.zones.push(zone(gnd, 1, 30, 20, true));
    board.policy.signal_layers = Some(LayerSet::single(LayerId(0)));
    assert!(!crate::crit::track_layer_allowed(&board, s, LayerId(3)), "outer layer re-allowed");
    assert!(crate::crit::track_layer_allowed(&board, gnd, LayerId(1)));
    let (after, out) = routed(&board, &cfg());
    assert_eq!(out.stats.nets_failed, 0);
    assert!(out.edit.new_vias.iter().any(|v| v.net == gnd), "no plane via");
    for t in &out.edit.new_tracks {
        assert_eq!(t.layer, LayerId(0), "track left the signal layers: {t:?}");
    }
    assert_eq!(check(&after, &DrcConfig::default()).introduced().count(), 0);
}

#[test]
fn via_in_pad_is_a_last_resort_for_failing_nets_only() {
    // Net A is walled in (needs via-in-pad), net B routes freely.
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (a, g, bn) = (b.net("A"), b.net("G"), b.net("B"));
    b.smd2("R1", pt10(100, 100), 0.0, a, NetId(0));
    b.smd2("R2", pt10(200, 100), 0.0, a, NetId(0));
    b.smd2("R3", pt10(100, 30), 0.0, bn, NetId(0));
    b.smd2("R4", pt10(200, 30), 0.0, bn, NetId(0));
    let (x0, x1, y0, y1) = (8_300_000, 10_000_000, 9_200_000, 10_800_000);
    let o = ferroute_board::Origin::Existing;
    for (p, q) in
        [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    {
        b.track(Point::new(p.0, p.1), Point::new(q.0, q.1), 200_000, 0, g, o);
    }
    let board = b.build();
    let (_, out) = routed(&board, &RouterConfig { via_in_pad: true, ..cfg() });
    assert!(out.failed.is_empty(), "{:?}", out.stats);
    assert_eq!(out.stats.via_in_pad, 1);
    assert_eq!(out.stats.via_in_pad_gain, 1, "{:?}", out.stats);
    assert!(out.edit.new_vias.iter().filter(|v| board.via_in_pad(v).is_some()).all(|v| v.net == a));
    // R2 has room for a via beside it, which is cheaper unless vias in pads cost less.
    let cheap = RouterConfig { via_in_pad: true, via_in_pad_cost: 0.1, ..cfg() };
    assert_eq!(routed(&board, &cheap).1.stats.via_in_pad, 2);
    let zero = RouterConfig { via_in_pad: true, via_in_pad_budget: Some(0), ..cfg() };
    let (_, out0) = routed(&board, &zero);
    assert_eq!(out0.stats.via_in_pad, 0);
    assert_eq!(out0.stats.nets_failed, 1);
}

#[test]
fn via_in_pad_is_untouched_when_everything_routes_without_it() {
    let (board, _) = plane_board(1);
    let (_, out) = routed(&board, &RouterConfig { via_in_pad: true, ..cfg() });
    assert_eq!(out.stats.via_in_pad, 0);
    assert_eq!(out.stats.via_in_pad_tried, 0);
}

fn pair_board(max_vias: Option<u32>) -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(20), 2);
    let (p, n) = (b.net("X_P"), b.net("X_N"));
    b.header("J1", Point::new(mm(5), mm(8)), 0.0, &[p, n]);
    b.header("J2", Point::new(mm(30), mm(8)), 0.0, &[p, n]);
    let mut board = b.build();
    for net in [p, n] {
        board.nets[net.idx()].constraints.max_vias = max_vias;
    }
    ferroute_board::autopair::resolve_auto_pairs(&mut board);
    board
}

#[test]
fn auto_pair_is_routed_coupled_on_one_layer() {
    let board = pair_board(None);
    assert_eq!(board.auto_pairs.len(), 1);
    let (_, out) = routed(&board, &cfg());
    assert_eq!(out.stats.coupled_pairs, ["X_P/X_N"], "{:?}", out.stats.uncoupled_pairs);
    let layers: std::collections::BTreeSet<_> =
        out.edit.new_tracks.iter().map(|t| t.layer).collect();
    assert_eq!(layers.len(), 1);
    assert!(out.edit.new_vias.is_empty());
}

#[test]
fn zero_via_pair_stays_on_one_layer_or_is_reported() {
    let board = pair_board(Some(0));
    let (_, out) = routed(&board, &cfg());
    assert!(out.edit.new_vias.is_empty(), "silently added vias: {:?}", out.stats);
    let coupled = !out.stats.coupled_pairs.is_empty();
    let reported = out.stats.uncoupled_pairs.iter().any(|w| w.contains("max_vias = 0"))
        || !out.failed.is_empty();
    assert!(coupled || reported, "{:?}", out.stats);
}

/// Ground on In1 with a slot 3 mm wide from the top edge to 24 of 30 mm, and one net whose
/// straight line crosses it.
fn slotted_board(fast: bool, slot: (i64, i64)) -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(30), 4);
    let (gnd, s) = (b.net("GND"), b.net("S0"));
    b.smd2("R1", pt10(80, 180), 0.0, NetId::NONE, s);
    b.smd2("R2", pt10(310, 180), 0.0, s, NetId::NONE);
    let mut board = b.build();
    if fast {
        board.nets[s.idx()].constraints.frequency_hz = Some(100_000_000);
    }
    let mut z = zone(gnd, 1, 40, 30, true);
    let (x0, x1) = slot;
    let at = |x, y| pt10(x, y);
    z.fills[0].polys[0] = Polygon::new(vec![
        at(3, 3),
        at(x0, 3),
        at(x0, 240),
        at(x1, 240),
        at(x1, 3),
        at(397, 3),
        at(397, 297),
        at(3, 297),
    ]);
    board.zones.push(z);
    board
}

/// Millimetres of track without a plane beside it, and in total.
fn bare_and_total(board: &Board, cost: f32) -> (f64, f64) {
    use ferroute_drc::electrical::planes::Planes;
    let out = route(board, &RouterConfig { plane_gap_cost: cost, ..cfg() }).expect("routes");
    assert!(out.failed.is_empty());
    let planes = Planes::of(board);
    let (mut bare, mut total) = (0.0, 0.0);
    for t in &out.edit.new_tracks {
        let len = t.start.dist(t.end) / 1e6;
        total += len;
        for s in planes.stretches(&planes.references(t.layer), t.start, t.end) {
            if s.net.is_none() {
                bare += (s.t1 - s.t0) * len;
            }
        }
    }
    (bare, total)
}

#[test]
fn a_fast_net_goes_round_a_gap_in_its_plane() {
    let slot = (180, 210);
    let (bare, direct) = bare_and_total(&slotted_board(true, slot), 0.0);
    assert!((bare - 3.0).abs() < 0.1, "straight across without the cost: {bare}");
    let (bare, total) = bare_and_total(&slotted_board(true, slot), 4.0);
    // Less than a lattice step over the slot's corner is no gap.
    assert!(bare < 0.45 && total < direct + 10.0, "round the slot: {bare} of {total} mm");
    // A net that is not fast does not pay.
    let (bare, total) = bare_and_total(&slotted_board(false, slot), 4.0);
    assert!((bare - 3.0).abs() < 0.1 && (total - direct).abs() < 0.1);
}

#[test]
fn a_gap_the_board_asks_for_costs_nothing() {
    let mut board = slotted_board(true, (180, 210));
    let direct = bare_and_total(&board, 0.0);
    board.keepouts.push(ferroute_board::Keepout {
        area: Polygon::from_rect(Rect::new(pt10(175, 0), pt10(215, 245))),
        layers: board.all_layers(),
        no_tracks: false,
        no_vias: false,
        no_pads: false,
        no_footprints: false,
        no_pours: true,
        owner: None,
    });
    assert_eq!(bare_and_total(&board, 4.0), direct);
}

#[test]
fn traces_keep_the_clearance_a_pad_asks_for_by_itself() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (a, x, y) = (b.net("A"), b.net("X"), b.net("Y"));
    b.smd2("R1", pt10(40, 100), 0.0, x, a);
    b.smd2("R2", pt10(260, 100), 0.0, a, y);
    b.smd2("F1", pt10(150, 112), 0.0, NetId::NONE, NetId::NONE);
    let plain = b.build();
    let near = |board: &Board| {
        let (out, r) = routed(board, &cfg());
        assert!(r.failed.is_empty(), "{:?}", r.stats);
        let pads = board.footprints[2].pads.clone();
        let shapes: Vec<_> = pads.iter().map(|&p| board.pad_hull(p)).collect();
        let gaps = out.tracks.iter().flat_map(|t| shapes.iter().map(move |h| t.hull().distance(h)));
        (gaps.fold(f64::INFINITY, f64::min), check(&out, &DrcConfig::default()).is_clean())
    };
    assert!(near(&plain).0 < 900_000.0, "the straight way passes near by: {}", near(&plain).0);
    let mut wide = plain.clone();
    for &p in &plain.footprints[2].pads {
        wide.pads[p.idx()].clearance = Some(mm(1));
    }
    let (gap, clean) = near(&wide);
    assert!(gap >= 1_000_000.0 && clean, "{gap}");
}
