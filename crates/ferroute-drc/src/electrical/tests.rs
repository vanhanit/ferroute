// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{IslandRemoval, Keepout, Origin, PadConnection, Zone, ZoneFill};
use ferroute_geom::{Polygon, Rect};

const F: u8 = 0;

/// A solid pour of `net` on `layer` over `x0..x1` (mm) and the full 20 mm height.
fn pour(board: &mut Board, net: NetId, layer: u8, x0: i64, x1: i64) {
    let outline = Polygon::from_rect(Rect::new(pt10(x0 * 10, 0), pt10(x1 * 10, 200)));
    let layer = LayerId(layer);
    board.zones.push(Zone {
        name: String::new(),
        net,
        layers: ferroute_board::LayerSet::EMPTY.with(layer),
        fills: vec![ZoneFill { layer, polys: vec![outline.clone()] }],
        outline,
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
    });
}

/// 40 × 20 mm, 4 layers, with nets GND, +3V3 and two fast ones.
fn board() -> (BoardBuilder, [NetId; 4]) {
    let mut b = BoardBuilder::new(mm(40), mm(20), 4);
    let ids = ["GND", "+3V3", "FAST_A", "FAST_B"].map(|n| b.net(n));
    (b, ids)
}

fn fast_net(board: &mut Board, net: NetId) {
    board.nets[net.idx()].constraints.frequency_hz = Some(125_000_000);
}

fn run(board: &Board) -> Vec<Finding> {
    audit(board, &AuditConfig::default())
}

fn only(f: &[Finding], check: Check) -> Vec<&Finding> {
    f.iter().filter(|x| x.check == check).collect()
}

#[test]
fn a_trace_over_an_unbroken_plane_is_silent() {
    let (mut b, [gnd, _, a, _]) = board();
    b.track(pt10(20, 100), pt10(380, 100), 200_000, F, a, Origin::Existing);
    let mut board = b.build();
    fast_net(&mut board, a);
    pour(&mut board, gnd, 1, 0, 40);
    assert!(run(&board).is_empty(), "{:?}", run(&board));
}

#[test]
fn a_gap_in_the_plane_is_measured_over_corners() {
    let (mut b, [gnd, _, a, _]) = board();
    // The plane is missing from x = 15 to 21 mm; the trace turns inside the gap.
    b.track(pt10(20, 100), pt10(180, 100), 200_000, F, a, Origin::Existing);
    b.track(pt10(180, 100), pt10(180, 120), 200_000, F, a, Origin::Existing);
    b.track(pt10(180, 120), pt10(380, 120), 200_000, F, a, Origin::Existing);
    let mut board = b.build();
    fast_net(&mut board, a);
    pour(&mut board, gnd, 1, 0, 15);
    pour(&mut board, gnd, 1, 21, 40);
    let f = run(&board);
    let g = only(&f, Check::ReferenceGap);
    assert_eq!((g.len(), f.len()), (1, 1), "{f:?}");
    assert!((g[0].value - 8.0).abs() < 0.01, "3 + 2 + 3 mm: {}", g[0].value);
    assert_eq!(g[0].level, Level::Warning);
    // The same gap where the board forbids pours is only noted.
    board.keepouts.push(Keepout {
        area: Polygon::from_rect(Rect::new(pt10(150, 0), pt10(210, 200))),
        layers: board.all_layers(),
        no_tracks: false,
        no_vias: false,
        no_pads: false,
        no_footprints: false,
        no_pours: true,
        owner: None,
    });
    let f = run(&board);
    assert_eq!(f[0].level, Level::Note);
    assert!(f[0].message.contains("forbids pours"), "{}", f[0].message);
}

#[test]
fn crossing_a_narrow_split_between_two_planes_is_found() {
    let (mut b, [gnd, v33, a, _]) = board();
    b.track(pt10(20, 100), pt10(380, 100), 200_000, F, a, Origin::Existing);
    let mut board = b.build();
    fast_net(&mut board, a);
    pour(&mut board, gnd, 1, 0, 20);
    pour(&mut board, v33, 1, 20, 40);
    // 0.4 mm apart, far below the gap limit.
    let z = &mut board.zones[1];
    z.fills[0].polys[0] = Polygon::from_rect(Rect::new(pt10(204, 0), pt10(400, 200)));
    let f = run(&board);
    assert_eq!(only(&f, Check::SplitCrossing).len(), 1, "{f:?}");
    assert!(f[0].message.contains("GND and +3V3"), "{}", f[0].message);
    assert!((f[0].at.x - 20_200_000).abs() < 10_000, "{:?}", f[0].at);
}

#[test]
fn slow_nets_and_status_pins_are_not_checked() {
    let (mut b, [gnd, ..]) = board();
    let slow = b.net("ENABLE");
    let led = b.net("ETH_LED_LINK");
    let named = b.net("ETH_TXD0");
    for (net, y) in [(slow, 50), (led, 100), (named, 150)] {
        b.track(pt10(20, y), pt10(380, y), 200_000, F, net, Origin::Existing);
    }
    let mut board = b.build();
    pour(&mut board, gnd, 1, 0, 15);
    let f = run(&board);
    assert_eq!(f.len(), 1, "{f:?}");
    assert_eq!((f[0].net, f[0].level), (named, Level::Note), "fast by its name only");
}

#[test]
fn a_layer_change_needs_a_ground_via_close_by() {
    let (mut b, [gnd, _, a, _]) = board();
    b.track(pt10(20, 100), pt10(200, 100), 200_000, F, a, Origin::Existing);
    b.track(pt10(200, 100), pt10(380, 100), 200_000, 3, a, Origin::Existing);
    b.via(pt10(200, 100), 600_000, 300_000, a, Origin::Existing);
    let mut board = b.build();
    fast_net(&mut board, a);
    pour(&mut board, gnd, 1, 0, 40);
    pour(&mut board, gnd, 2, 0, 40);
    let f = run(&board);
    assert_eq!(only(&f, Check::ReturnVia).len(), 1, "{f:?}");
    let mut via = board.vias[0].clone();
    (via.net, via.pos) = (gnd, pt10(215, 100));
    board.vias.push(via);
    assert!(run(&board).is_empty(), "{:?}", run(&board));
    // Between planes of two nets a via cannot help; a capacitor can.
    let v33 = NetId(2);
    board.zones[1].net = v33;
    let f = run(&board);
    assert!(f.iter().any(|x| x.message.contains("no capacitor between")), "{f:?}");
}

#[test]
fn a_capacitor_carries_the_return_between_two_planes() {
    let (mut b, [gnd, v33, a, _]) = board();
    b.track(pt10(20, 100), pt10(200, 100), 200_000, F, a, Origin::Existing);
    b.track(pt10(200, 100), pt10(380, 100), 200_000, 3, a, Origin::Existing);
    b.via(pt10(200, 100), 600_000, 300_000, a, Origin::Existing);
    b.smd2("C1", pt10(200, 130), 0.0, v33, gnd);
    let mut board = b.build();
    fast_net(&mut board, a);
    pour(&mut board, gnd, 1, 0, 40);
    pour(&mut board, v33, 2, 0, 40);
    assert!(only(&run(&board), Check::ReturnVia).is_empty(), "{:?}", run(&board));
}

#[test]
fn crosstalk_grows_with_length_and_falls_with_distance() {
    let noise = |gap10: i64, len10: i64| {
        let (mut b, [gnd, _, a, x]) = board();
        b.track(pt10(20, 100), pt10(20 + len10, 100), 200_000, F, a, Origin::Existing);
        let y = 100 + gap10;
        b.track(pt10(20, y), pt10(20 + len10, y), 200_000, F, x, Origin::Existing);
        let mut board = b.build();
        fast_net(&mut board, a);
        fast_net(&mut board, x);
        // 0.2 mm prepreg over the plane.
        board.stackup.board_thickness = 600_000;
        pour(&mut board, gnd, 1, 0, 40);
        let f = run(&board);
        only(&f, Check::Crosstalk).first().map(|f| f.value)
    };
    let close = noise(4, 300).expect("0.4 mm apart for 30 mm");
    // K = 1/(1 + 2²) = 20 %, L = 30 of the 60 mm an edge of 0.8 ns needs.
    assert!((close - 10.0).abs() < 0.1, "{close}");
    assert!(noise(4, 200).expect("shorter") < close);
    assert_eq!(noise(4, 100), None, "3.3 % is below the note limit");
    assert_eq!(noise(12, 300), None, "six heights apart");
}

#[test]
fn the_halves_of_a_pair_are_meant_to_couple() {
    let (mut b, [gnd, ..]) = board();
    let (p, n) = (b.net("USB_D+"), b.net("USB_D-"));
    b.track(pt10(20, 100), pt10(380, 100), 200_000, F, p, Origin::Existing);
    b.track(pt10(20, 104), pt10(380, 104), 200_000, F, n, Origin::Existing);
    let mut board = b.build();
    board.diff_pairs.push(ferroute_board::DiffPair {
        p,
        n,
        gap: 200_000,
        width: None,
        max_uncoupled: None,
        skew_max: None,
        route_uncoupled: false,
        zdiff_mohm: None,
    });
    board.stackup.board_thickness = 600_000;
    pour(&mut board, gnd, 1, 0, 40);
    assert!(only(&run(&board), Check::Crosstalk).is_empty(), "{:?}", run(&board));
}

#[test]
fn supply_pins_want_a_capacitor_close_by() {
    let found = |cap: Option<i64>| {
        let (mut b, [gnd, v33, ..]) = board();
        b.header("U1", pt10(100, 100), 0.0, &[v33, gnd]);
        b.header("J1", pt10(380, 100), 0.0, &[v33, gnd]);
        if let Some(x) = cap {
            b.smd2("C1", pt10(x, 100), 0.0, v33, gnd);
        }
        run(&b.build())
    };
    assert!(found(Some(130)).is_empty(), "{:?}", found(Some(130)));
    let far = found(Some(250));
    assert_eq!(far.len(), 1, "connectors are not decoupled: {far:?}");
    assert_eq!((far[0].check, far[0].level), (Check::Decoupling, Level::Note));
    assert!(far[0].message.starts_with("U1 pin 1 (+3V3)"), "{}", far[0].message);
    let none = found(None);
    assert_eq!(none[0].level, Level::Warning);
}

#[test]
fn capacitors_want_a_short_way_down_to_their_planes() {
    let found = |vias: &[i64], plane: bool| {
        let (mut b, [gnd, v33, ..]) = board();
        b.smd2("C1", pt10(100, 100), 0.0, v33, gnd);
        for &x in vias {
            b.via(pt10(x, 100), 600_000, 300_000, gnd, Origin::Existing);
        }
        let mut board = b.build();
        if plane {
            pour(&mut board, gnd, 1, 0, 40);
        }
        run(&board)
    };
    assert!(found(&[], false).is_empty(), "no plane, nothing to reach");
    let none = found(&[], true);
    assert_eq!((none.len(), none[0].check, none[0].level), (1, Check::Decoupling, Level::Note));
    assert!(none[0].message.contains("(GND)") && none[0].message.contains("no via"), "{none:?}");
    let far = found(&[200], true);
    assert!(far[0].value > 5.0 && far[0].message.contains("nearest via"), "{far:?}");
    assert!(found(&[200, 120], true).is_empty(), "{:?}", found(&[200, 120], true));
}

#[test]
fn switch_nodes_and_sense_lines_need_no_capacitor() {
    let (mut b, [gnd, ..]) = board();
    let (sw, sense) = (b.net("Net-(U1-SW)"), b.net("USB_VBUS_SENSE"));
    b.header("U1", pt10(100, 100), 0.0, &[sw, sense, gnd]);
    let board = b.build();
    assert!(run(&board).is_empty(), "{:?}", run(&board));
}

#[test]
fn pin_types_say_which_pins_draw_from_a_supply() {
    use ferroute_board::rails::PinKind::{Ground, Power, Signal};
    // MOTOR is fed by a pin, STAR a ground by its pin; the select line only sounds like both.
    let (mut b, _) = board();
    let nets = ["MOTOR", "VBUS_CS_N", "STAR"].map(|n| b.net(n));
    b.header("U1", pt10(100, 100), 0.0, &nets);
    b.smd2("C1", pt10(130, 100), 0.0, nets[0], nets[2]);
    let mut board = b.build();
    assert!(run(&board).is_empty(), "names say nothing: {:?}", run(&board));
    for (p, k) in board.pads.iter_mut().zip([Power, Signal, Ground]) {
        p.pin = Some(k);
    }
    assert!(run(&board).is_empty(), "{:?}", run(&board));
    board.pads.retain(|p| p.pin.is_some());
    let f = run(&board);
    assert_eq!((f.len(), f[0].check), (1, Check::Decoupling), "{f:?}");
    assert!(f[0].message.contains("between MOTOR and ground"), "{}", f[0].message);
}

#[test]
fn a_supply_area_among_traces_is_no_reference_plane() {
    let (mut b, [gnd, v33, a, _]) = board();
    b.track(pt10(20, 100), pt10(130, 100), 200_000, F, a, Origin::Existing);
    let mut board = b.build();
    fast_net(&mut board, a);
    pour(&mut board, v33, 1, 0, 15);
    pour(&mut board, gnd, 1, 38, 40);
    assert_eq!(only(&run(&board), Check::ReferenceGap).len(), 1, "17 of 40 mm: an area");
    pour(&mut board, v33, 1, 15, 21);
    assert!(run(&board).is_empty(), "a supply plane: {:?}", run(&board));
}

#[test]
fn several_gaps_of_a_net_are_one_finding() {
    let (mut b, [gnd, _, a, _]) = board();
    b.track(pt10(20, 100), pt10(380, 100), 200_000, F, a, Origin::Existing);
    let mut board = b.build();
    fast_net(&mut board, a);
    for (x0, x1) in [(0, 10), (12, 20), (25, 40)] {
        pour(&mut board, gnd, 1, x0, x1);
    }
    let f = run(&board);
    assert_eq!(f.len(), 1, "{f:?}");
    assert!((f[0].value - 7.0).abs() < 0.01 && f[0].message.contains("2 places"), "{f:?}");
    assert!((f[0].at.x - 22_500_000).abs() < 10_000, "the longest: {:?}", f[0].at);
}

/// Two 0.2 mm traces of a pair, `gap` apart, for 30 mm over a plane 0.1 mm below.
fn pair_board(names: [&str; 2], gap: i64, zdiff_ohm: Option<u32>) -> Board {
    let (mut b, [gnd, ..]) = board();
    let (p, n) = (b.net(names[0]), b.net(names[1]));
    let y = pt10(20, 100);
    let shift = Point::new(0, gap + 200_000);
    b.track(y, pt10(320, 100), 200_000, F, p, Origin::Existing);
    b.track(y + shift, pt10(320, 100) + shift, 200_000, F, n, Origin::Existing);
    let mut board = b.build();
    board.diff_pairs.push(ferroute_board::DiffPair {
        p,
        n,
        gap,
        width: None,
        max_uncoupled: None,
        skew_max: None,
        route_uncoupled: false,
        zdiff_mohm: zdiff_ohm.map(|z| z * 1000),
    });
    board.stackup.board_thickness = 300_000;
    board.stackup.outer_dielectric = 100_000;
    pour(&mut board, gnd, 1, 0, 40);
    board
}

#[test]
fn pairs_far_from_their_impedance_are_reported() {
    // About 77 Ω at 0.1 mm and 90 Ω at 0.4 mm gap.
    let found = |names, gap, rule| {
        let f = run(&pair_board(names, gap, rule));
        only(&f, Check::Impedance).into_iter().cloned().collect::<Vec<_>>()
    };
    let usb = ["USB_D+", "USB_D-"];
    let f = found(usb, 100_000, None);
    assert_eq!((f.len(), f[0].level), (1, Level::Note), "{f:?}");
    assert!((70.0..80.0).contains(&f[0].value) && (f[0].limit - 90.0).abs() < 1e-9, "{f:?}");
    assert!(f[0].message.contains("F.Cu (0.200 mm traces, 0.100 mm gap)"), "{}", f[0].message);
    assert!(found(usb, 400_000, None).is_empty(), "{:?}", found(usb, 400_000, None));
    // Ethernet pairs want 100 Ω; a rule decides over the name; other names are not judged.
    assert_eq!(found(["ETH_TX+", "ETH_TX-"], 100_000, None).len(), 1);
    let ruled = found(usb, 400_000, Some(120));
    assert_eq!((ruled.len(), ruled[0].level), (1, Level::Warning));
    assert!(found(usb, 100_000, Some(75)).is_empty());
    assert!(found(["X+", "X-"], 100_000, None).is_empty());
}

#[test]
fn single_traces_far_from_their_impedance_are_reported() {
    let found = |width, rule: Option<u32>| {
        let (mut b, [gnd, ..]) = board();
        let n = b.net("RF");
        b.track(pt10(20, 100), pt10(320, 100), width, F, n, Origin::Existing);
        let mut board = b.build();
        board.stackup.board_thickness = 300_000;
        board.stackup.outer_dielectric = 100_000;
        board.nets[n.idx()].constraints.impedance_mohm = rule.map(|z| z * 1000);
        pour(&mut board, gnd, 1, 0, 40);
        only(&run(&board), Check::Impedance).into_iter().cloned().collect::<Vec<_>>()
    };
    let f = found(400_000, Some(50));
    assert_eq!((f.len(), f[0].level), (1, Level::Warning), "{f:?}");
    assert!((25.0..35.0).contains(&f[0].value), "{f:?}");
    assert!(f[0].message.contains("0.400 mm"), "{}", f[0].message);
    assert!(found(160_000, Some(50)).is_empty(), "{:?}", found(160_000, Some(50)));
    assert!(found(400_000, None).is_empty(), "no rule, no target");
}
