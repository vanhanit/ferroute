// SPDX-License-Identifier: AGPL-3.0-only
//! Copper pours are obstacles for other nets and connect pads of their own net.

use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{Board, LayerId, LayerSet, PadConnection, Zone, ZoneFill};
use ferroute_drc::{DrcConfig, ItemRef, check};
use ferroute_geom::Polygon;
use ferroute_router::{Accel, RouterConfig, pad_islands, route};

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
    Polygon::new(vec![pt10(x0, y0), pt10(x1, y0), pt10(x1, y1), pt10(x0, y1)])
}

/// `S` must go from R1 (left) to R2 (right) past a GND pour (x 12..18, y 6..19.5 mm on
/// both layers) that already connects the two GND pads inside it.
fn board(layers: &[u8]) -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (s, q, q2, gnd) = (b.net("S"), b.net("Q"), b.net("Q2"), b.net("GND"));
    b.smd2("R1", pt10(50, 100), 0.0, q, s);
    b.smd2("R2", pt10(250, 100), 0.0, s, q2);
    b.smd2("G1", pt10(135, 100), 0.0, gnd, gnd);
    b.smd2("G2", pt10(165, 150), 0.0, gnd, gnd);
    let mut board = b.build();
    let fill = |l: u8| ZoneFill { layer: LayerId(l), polys: vec![rect(120, 60, 180, 195)] };
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::all(2),
        outline: rect(120, 60, 180, 195),
        cutouts: Vec::new(),
        fills: layers.iter().map(|&l| fill(l)).collect(),
        clearance: 300_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: Default::default(),
        yields: false,
        fixed: false,
    });
    board
}

fn cfg() -> RouterConfig {
    RouterConfig { accel: Accel::None, ..RouterConfig::default() }
}

#[test]
fn pad_islands_include_pads_joined_by_a_fill() {
    let b = board(&[0]);
    let gnd = b.net_by_name("GND").unwrap();
    assert_eq!(pad_islands(&b)[gnd.idx()].len(), 1);
    let mut none = b;
    none.zones[0].pad_connection = PadConnection::None;
    assert_eq!(pad_islands(&none)[gnd.idx()].len(), 4);
}

#[test]
fn signal_routes_around_the_pour_and_gnd_needs_nothing() {
    let b = board(&[0, 1]);
    let out = route(&b, &cfg()).expect("route");
    assert!(out.failed.is_empty(), "{:?} {:?}", out.failed, out.stats);
    assert_eq!(out.stats.drc_gate_rips, 0);
    let mut after = b.clone();
    after.apply(&out.edit);
    let gnd = b.net_by_name("GND").unwrap();
    assert!(after.tracks.iter().all(|t| t.net != gnd) && after.vias.iter().all(|v| v.net != gnd));
    assert!(!after.tracks.is_empty());
    let rep = check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:#?}", rep.violations);
    assert!(rep.violations.iter().all(|v| v.b != Some(ItemRef::Zone(0))), "{:#?}", rep.violations);
    assert_eq!(rep.connectivity.connections_missing, 0, "{:?}", rep.connectivity);
}

#[test]
fn a_fill_on_one_layer_only_blocks_that_layer() {
    let b = board(&[0]);
    let out = route(&b, &cfg()).expect("route");
    assert!(out.failed.is_empty());
    let mut after = b;
    after.apply(&out.edit);
    let rep = check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:#?}", rep.violations);
    assert_eq!(rep.connectivity.connections_missing, 0);
}

/// Two GND SMD pads on F.Cu, a GND pour on B.Cu only: each pad drops a short stub and a
/// via that lands wholly inside the pour (no via in a pad), without a trace between pads.
#[test]
fn plane_nets_reach_their_pour_with_dog_bone_vias() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (q, gnd) = (b.net("Q"), b.net("GND"));
    b.smd2("G1", pt10(60, 100), 0.0, gnd, q);
    b.smd2("G2", pt10(240, 100), 0.0, gnd, q);
    let mut board = b.build();
    let poly = rect(30, 30, 270, 170);
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::all(2),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(1), polys: vec![poly.clone()] }],
        clearance: 300_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: Default::default(),
        yields: false,
        fixed: false,
    });
    let out = route(&board, &cfg()).expect("route");
    assert!(out.failed.is_empty(), "{:?} {:?}", out.failed, out.stats);
    let mut after = board.clone();
    after.apply(&out.edit);
    let gvias: Vec<_> = after.vias.iter().filter(|v| v.net == gnd).collect();
    assert_eq!(gvias.len(), 2, "{gvias:?}");
    for v in &gvias {
        assert!(poly.contains_disk(v.pos, v.diameter / 2), "via copper inside the pour");
        assert!(after.via_in_pad(v).is_none(), "no via in a pad");
    }
    let rep = check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:#?}", rep.violations);
    assert_eq!(rep.connectivity.connections_missing, 0, "{:?}", rep.connectivity);
}

/// A 4 × 4 checkerboard of GND and VCC balls (1.27 mm pitch) over non-yielding GND (In1)
/// and VCC (In2) planes: through vias of either net would cut the other plane, so the
/// balls join on the top layer. Connections of one net never cross each other there at
/// 45° (INV-ROUTE-3: no acid traps), even when the route stays incomplete.
#[test]
fn same_net_connections_never_cross_at_an_acute_angle() {
    use ferroute_board::builder::PadSpec;
    use ferroute_board::{PadShape, Side};
    use ferroute_geom::Point;
    let mut b = BoardBuilder::new(mm(20), mm(20), 4);
    let (gnd, vcc) = (b.net("GND"), b.net("VCC"));
    let pitch = 1_270_000;
    let mut pads = Vec::new();
    for i in 0..4i64 {
        for j in 0..4i64 {
            pads.push(PadSpec {
                number: format!("{}", i * 4 + j + 1),
                local_pos: Point::new((2 * i - 3) * pitch / 2, (2 * j - 3) * pitch / 2),
                shape: PadShape::Circle { diameter: 500_000 },
                drill: None,
                net: if (i + j) % 2 == 0 { gnd } else { vcc },
            });
        }
    }
    b.footprint("U1", pt10(100, 100), 0.0, Side::Front, &pads);
    let mut board = b.build();
    for (net, layer) in [(gnd, LayerId(1)), (vcc, LayerId(2))] {
        board.zones.push(Zone {
            name: String::new(),
            net,
            layers: LayerSet::single(layer),
            outline: rect(5, 5, 195, 195),
            cutouts: Vec::new(),
            fills: vec![ZoneFill { layer, polys: vec![rect(5, 5, 195, 195)] }],
            clearance: 200_000,
            min_thickness: 200_000,
            priority: 0,
            pad_connection: PadConnection::ThermalRelief,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: Default::default(),
            yields: false,
            fixed: false,
        });
    }
    let out = route(&board, &RouterConfig { max_iterations: 30, ..cfg() }).expect("route");
    let mut after = board.clone();
    after.apply(&out.edit);
    let traps = ferroute_drc::quality::acute_angles(&after);
    assert!(traps.is_empty(), "acid traps {traps:?}");
    let rep = check(&after, &DrcConfig::default());
    assert_eq!(rep.introduced().count(), 0);
}

/// The easy way for `S` leads through a channel where a GND pad has the places for its via.
fn drop_or_signal() -> Board {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (s, q, q2, gnd) = (b.net("S"), b.net("Q"), b.net("Q2"), b.net("GND"));
    b.smd2("R1", pt10(40, 100), 0.0, q, s);
    b.smd2("R2", pt10(260, 100), 0.0, s, q2);
    b.smd2("G1", pt10(142, 114), 0.0, gnd, gnd);
    // The channel: x 10..20 mm, y 9.5..10.5 mm; the GND pads stand in a niche beside it.
    let wall = |x0, y0, x1, y1| rect(x0, y0, x1, y1).bbox().unwrap();
    b.keepout(wall(100, 0, 200, 95), true, true);
    b.keepout(wall(100, 105, 125, 200), true, true);
    b.keepout(wall(159, 105, 200, 200), true, true);
    b.keepout(wall(125, 124, 159, 200), true, true);
    let mut board = b.build();
    let poly = rect(5, 5, 295, 195);
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::single(LayerId(1)),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(1), polys: vec![poly] }],
        clearance: 300_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: Default::default(),
        yields: false,
        fixed: false,
    });
    board
}

/// A pad has few places for its via to the plane; a signal may find another way later. So
/// where the first routing cannot settle a conflict between the two, the signal goes.
#[test]
fn a_signal_gives_way_to_the_via_that_joins_a_pad_to_its_plane() {
    let mut b = drop_or_signal();
    let mut once = cfg();
    (once.order_rounds, once.lns.rounds) = (0, 0);
    let (s, gnd) = (b.net_by_name("S").unwrap(), b.net_by_name("GND").unwrap());
    let out = route(&b, &once).expect("route");
    assert!(!out.failed.contains(&gnd), "{:?}", out.failed);
    // A critical one does not give way.
    b.nets[s.idx()].constraints.priority = Some(1);
    let out = route(&b, &once).expect("route");
    assert!(!out.failed.contains(&s), "{:?}", out.failed);
}

/// Two ground pads side by side whose plane `poly` is on the other side: the vias that
/// routing adds for them.
fn vias_of_two_neighbours(poly: Polygon) -> usize {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (q, q2, gnd) = (b.net("Q"), b.net("Q2"), b.net("GND"));
    b.smd2("G1", pt10(100, 100), 0.0, q, gnd);
    b.smd2("G2", pt10(140, 100), 0.0, gnd, q2);
    let mut board = b.build();
    board.zones.push(Zone {
        name: String::new(),
        net: gnd,
        layers: LayerSet::single(LayerId(1)),
        outline: poly.clone(),
        cutouts: Vec::new(),
        fills: vec![ZoneFill { layer: LayerId(1), polys: vec![poly] }],
        clearance: 300_000,
        min_thickness: 250_000,
        priority: 0,
        pad_connection: PadConnection::ThermalRelief,
        thermal_gap: Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: Default::default(),
        yields: false,
        fixed: false,
    });
    let out = route(&board, &cfg()).expect("route");
    assert!(out.failed.is_empty(), "{:?} {:?}", out.failed, out.stats);
    let mut after = board.clone();
    after.apply(&out.edit);
    let rep = check(&after, &DrcConfig::default());
    assert!(rep.introduced().next().is_none(), "{:#?}", rep.violations);
    assert_eq!(rep.connectivity.connections_missing, 0, "{:?}", rep.connectivity);
    after.vias.iter().filter(|v| v.net == gnd).count()
}

/// A via of its own is the better supply for a pad. Where there is room for a single one
/// only, a trace to the neighbour is as good a way to the plane.
#[test]
fn neighbouring_pads_share_a_via_only_where_two_do_not_fit() {
    assert_eq!(vias_of_two_neighbours(rect(20, 20, 280, 180)), 2);
    assert_eq!(vias_of_two_neighbours(rect(114, 94, 126, 106)), 1);
}
