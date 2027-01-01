// SPDX-License-Identifier: AGPL-3.0-only
//! Pairs whose pads leave no room for a symmetric fan.
use super::*;
use ferroute_board::PadShape;
use ferroute_board::Side;
use ferroute_board::builder::{BoardBuilder, PadSpec, mm};

const TOP: [LayerId; 1] = [LayerId(0)];

fn smd(i: usize, x: i64, y: i64, net: NetId) -> PadSpec {
    PadSpec {
        number: i.to_string(),
        local_pos: Point::new(x, y),
        shape: PadShape::Rect { w: 600_000, h: 600_000 },
        drill: None,
        net,
    }
}

/// Two parts 40 mm apart with P above N, 2.6 mm apart; a foreign pad sits between the pads
/// of each part, 1.6 mm in front of them, right where the fan would close.
fn blocked_fans() -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(30), 1);
    let (p, n, gnd) = (b.net("D+"), b.net("D-"), b.net("GND"));
    let part =
        |s: i64| [smd(1, 0, -1_300_000, p), smd(2, 0, 1_300_000, n), smd(3, s * 1_600_000, 0, gnd)];
    b.footprint("U1", Point::new(mm(10), mm(15)), 0.0, Side::Front, &part(1));
    b.footprint("U2", Point::new(mm(50), mm(15)), 0.0, Side::Front, &part(-1));
    let mut board = b.build();
    board.diff_pairs.push(DiffPair {
        p,
        n,
        gap: 200_000,
        width: Some(250_000),
        max_uncoupled: None,
        skew_max: Some(100_000),
        route_uncoupled: false,
        zdiff_mohm: None,
    });
    board
}

/// [`blocked_fans`] where fans that close farther out are blocked, too.
fn walled_fans() -> Board {
    let mut b = blocked_fans();
    let gnd = b.pads[2].net;
    for x in [13_200_000, 15_000_000, 45_000_000, 46_800_000] {
        b.tracks.push(Track {
            start: Point::new(x, 14_900_000),
            end: Point::new(x, 15_100_000),
            width: 300_000,
            layer: LayerId(0),
            net: gnd,
            locked: true,
            origin: Origin::Existing,
        });
    }
    b
}

/// [`walled_fans`] whose foreign pads have nothing to connect to, so the pair has no one to
/// make room for.
fn lonely_fans() -> Board {
    let mut b = walled_fans();
    b.pads[5].net = NetId::NONE;
    b
}

#[test]
fn a_blocked_fan_gets_a_lead_per_pad() {
    let b = walled_fans();
    let stage = route_pairs(&b, &TOP, 450_000, None);
    assert_eq!(stage.uncoupled, vec![]);
    let copper = Copper { tracks: stage.tracks(), ..Copper::default() };
    assert!(admissible(&b, &copper, defects(&b)));
    let m = pair_metrics(&copper.on(&b), &b.diff_pairs[0]).expect("copper");
    assert!(m.coupled > mm(28), "{m:?}");
    assert!(crate::pad_islands(&copper.on(&b)).iter().skip(1).take(2).all(|i| i.len() == 1));
}

#[test]
fn the_search_goes_a_long_way_round_a_wall() {
    // A wall between the parts, open only 11 mm to the side.
    let mut b = blocked_fans();
    let gnd = b.pads[2].net;
    b.tracks.push(Track {
        start: Point::new(mm(30), mm(4)),
        end: Point::new(mm(30), mm(29) + 900_000),
        width: 200_000,
        layer: LayerId(0),
        net: gnd,
        locked: true,
        origin: Origin::Existing,
    });
    let stage = route_pairs(&b, &TOP, 150_000, None);
    assert_eq!(stage.uncoupled, vec![]);
    let copper = Copper { tracks: stage.tracks(), ..Copper::default() };
    assert!(admissible(&b, &copper, defects(&b)));
}

#[test]
fn a_pair_whose_lane_was_taken_goes_first_in_a_second_round() {
    // One lane past a wall: A can go round it the long way, B's parts are walled in with it.
    let mut b = BoardBuilder::new(mm(60), mm(40), 1);
    let (ap, an, bp, bn, gnd) = (b.net("A+"), b.net("A-"), b.net("B+"), b.net("B-"), b.net("GND"));
    let part = |p, n| [smd(1, 0, -700_000, p), smd(2, 0, 700_000, n)];
    for (x, name) in [(10, "1"), (50, "2")] {
        let at = |y| Point::new(mm(x), mm(y));
        b.footprint(&format!("UA{name}"), at(14), 0.0, Side::Front, &part(ap, an));
        b.footprint(&format!("UB{name}"), at(20), 0.0, Side::Front, &part(bp, bn));
    }
    let mut board = b.build();
    let mut wall = |a: (i64, i64), e: (i64, i64)| {
        board.tracks.push(Track {
            start: Point::new(a.0, a.1),
            end: Point::new(e.0, e.1),
            width: 200_000,
            layer: LayerId(0),
            net: gnd,
            locked: true,
            origin: Origin::Existing,
        });
    };
    // The wall between the halves of the board has one gap of 1.4 mm level with A's pads and
    // one at its far end that only A can reach.
    wall((mm(30), mm(3)), (mm(30), 13_300_000));
    wall((mm(30), 14_700_000), (mm(30), mm(39) + 800_000));
    wall((mm(4), mm(23)), (mm(56), mm(23)));
    for (p, n) in [(ap, an), (bp, bn)] {
        board.diff_pairs.push(DiffPair {
            p,
            n,
            gap: 200_000,
            width: Some(250_000),
            max_uncoupled: None,
            skew_max: Some(100_000),
            route_uncoupled: false,
            zdiff_mohm: None,
        });
    }
    let stage = route_pairs(&board, &TOP, 150_000, None);
    assert_eq!(stage.uncoupled, vec![]);
    assert_eq!(stage.coupled.iter().map(|c| c.pair).collect::<Vec<_>>(), vec![0, 1]);
}

#[test]
fn a_trunk_leaves_room_for_a_pair_still_to_come() {
    let b = lonely_fans();
    let islands = crate::pad_islands(&b);
    let at = Point::new(mm(30), mm(15));
    let nearest = |waiting: &[Point]| {
        let pair = &b.diff_pairs[0];
        let waiting = Hints { pads: waiting.to_vec(), ..Hints::default() };
        let (copper, _) = route_pair(
            &b,
            &islands,
            pair,
            &TOP,
            450_000,
            PairSearch::default(),
            waiting,
            &Deadline::never(),
        )
        .expect("routes");
        let gap = |t: &Track| Hull::capsule(t.start, t.end, 0).distance(&Hull::disk(at, 0));
        copper.tracks.iter().map(gap).fold(f64::MAX, f64::min)
    };
    assert!(nearest(&[]) < 1_000_000.0, "the straight way passes there");
    assert!(nearest(&[at]) > 2_000_000.0, "a waiting pair's pad there is given room");
}

#[test]
fn lead_ins_can_be_switched_off_and_are_reported() {
    let b = walled_fans();
    let with = |lead_ins| {
        let search = PairSearch { lead_ins, ..PairSearch::default() };
        route_pairs_with(&b, &TOP, 450_000, None, search, &Deadline::never())
    };
    assert!(with(true).coupled[0].report.lead_ins);
    let off = with(false);
    assert_eq!((off.coupled.len(), off.uncoupled.len()), (0, 1));
}

#[test]
fn a_trunk_leaves_room_for_a_via_beside_an_unrouted_pad() {
    // A pad 0.7 mm beside the straight way; its net's other pad is far off (or missing).
    let gap = |partner: bool| {
        let mut b = lonely_fans();
        let sig = NetId(u32::try_from(b.nets.len()).unwrap());
        b.nets.push(ferroute_board::Net { name: "SIG".into(), ..b.nets[1].clone() });
        for (i, y) in [(0, 15_300_000), (1, mm(28))] {
            if i == 0 || partner {
                let mut f = b.footprints[0].clone();
                f.placement.pos = Point::new(mm(30), y);
                f.original = f.placement;
                let pad = b.pads[0].clone();
                let id = PadId(u32::try_from(b.pads.len()).unwrap());
                f.pads = vec![id];
                b.pads.push(ferroute_board::Pad {
                    net: sig,
                    local_pos: Point::ORIGIN,
                    footprint: ferroute_board::FootprintId(
                        u32::try_from(b.footprints.len()).unwrap(),
                    ),
                    ..pad
                });
                b.footprints.push(f);
            }
        }
        let stage = route_pairs(&b, &TOP, 450_000, None);
        assert_eq!(stage.uncoupled, vec![]);
        let pad = Hull::disk(Point::new(mm(30), 15_300_000), 0);
        stage.tracks().iter().map(|t| t.hull().distance(&pad) - 300_000.0).fold(f64::MAX, f64::min)
    };
    let c = &lonely_fans().rules.classes[0];
    #[allow(clippy::cast_precision_loss)]
    let room = (c.via_diameter + 2 * c.clearance) as f64;
    assert!(gap(false) < room, "a pad with nothing to connect to needs none");
    assert!(gap(true) >= room, "a via fits between the pad and the pair");
}

#[test]
fn a_lead_reaches_a_goal_off_its_lattice_in_octilinear_steps() {
    // The goal lies off the start's lattice by any amount and is reached along any direction.
    let b = BoardBuilder::new(mm(20), mm(20), 1).build();
    let obs = Obstacles::from_board(&b);
    let cg = ClassGeom {
        on: ferroute_board::LayerSet(u64::MAX),
        narrower: Default::default(),
        track_width: 150_000,
        track_radius: 75_000,
        clearance: 200_000,
        via_diameter: 600_000,
        via_radius: 300_000,
        via_drill: 300_000,
        micro_diameter: 300_000,
        micro_drill: 100_000,
        class: 0,
    };
    let net = NetId(0);
    let probe = Probe { obs: &obs, avoid: &[], cg, layer: LayerId(0), nets: [net, net] };
    let start = (Point::new(mm(10), mm(10)), Dir8::ALL[0]);
    let window = Rect::new(Point::new(mm(5), mm(5)), Point::new(mm(15), mm(15)));
    for dir in Dir8::ALL {
        for off in [(12_300, 0), (0, 31_100), (17_100, 40_300), (-22_900, 8_500)] {
            let goal = (start.0 + Point::new(2_500_000 + off.0, 1_200_000 + off.1), dir);
            let ends = Ends { start, goal, pitch: 50_000, lmin: 150_000, window };
            let (_, pts) = centre_line(&probe, &ends).expect("nothing is in the way");
            assert_eq!(pts.last(), Some(&goal.0));
            assert!(pts.windows(2).all(|w| (w[1] - w[0]).is_octilinear()), "{dir:?}: {pts:?}");
            let last = pts[pts.len() - 1] - pts[pts.len() - 2];
            assert_eq!(dir8(last), Some(dir), "{pts:?}");
            assert!(last.x.abs().max(last.y.abs()) >= 100_000, "{pts:?}");
        }
    }
}

/// Two pairs on neighbouring pins of a chip that can only be left to the west, into a lane
/// `lane` nm wide that ends north of it; both go on east, over a row of parts.
fn shared_lane(lane: i64) -> Board {
    let mut b = BoardBuilder::new(mm(60), mm(40), 1);
    let (ap, an, bp, bn, gnd) = (b.net("A+"), b.net("A-"), b.net("B+"), b.net("B-"), b.net("GND"));
    let pin = |i: usize, y: i64, net| PadSpec {
        shape: PadShape::Rect { w: 1_620_000, h: 280_000 },
        ..smd(i, 0, y, net)
    };
    let pins =
        [pin(1, -750_000, bn), pin(2, -250_000, bp), pin(3, 250_000, an), pin(4, 750_000, ap)];
    b.footprint("U1", Point::new(mm(20), mm(20)), 0.0, Side::Front, &pins);
    let far = |p, n| [smd(1, 0, -550_000, n), smd(2, 0, 550_000, p)];
    b.footprint("J1", Point::new(mm(50), mm(12)), 0.0, Side::Front, &far(bp, bn));
    b.footprint("J2", Point::new(mm(50), mm(6)), 0.0, Side::Front, &far(ap, an));
    let mut board = b.build();
    let mut wall = |a: (i64, i64), e: (i64, i64)| {
        board.tracks.push(Track {
            start: Point::new(a.0, a.1),
            end: Point::new(e.0, e.1),
            width: 200_000,
            layer: LayerId(0),
            net: gnd,
            locked: true,
            origin: Origin::Existing,
        });
    };
    let west = 19_190_000 - lane - 100_000;
    wall((west, mm(18)), (west, mm(24)));
    wall((west, mm(24)), (mm(22), mm(24)));
    wall((mm(22), mm(24)), (mm(22), mm(15)));
    wall((mm(22), mm(15)), (mm(48), mm(15)));
    for (p, n) in [(ap, an), (bp, bn)] {
        board.diff_pairs.push(DiffPair {
            p,
            n,
            gap: 200_000,
            width: Some(150_000),
            max_uncoupled: None,
            skew_max: None,
            route_uncoupled: false,
            zdiff_mohm: None,
        });
    }
    board
}

#[test]
fn a_pair_keeps_to_the_edge_of_a_lane_another_needs_too() {
    // Whichever goes first takes the middle, unless it knows where the other will run.
    for lane in [1_460_000, 1_780_000, 2_100_000] {
        let b = shared_lane(lane);
        let stage = route_pairs(&b, &TOP, 150_000, None);
        let copper = Copper { tracks: stage.tracks(), ..Copper::default() };
        assert!(legal_defects(&b, &copper).is_some());
        assert_eq!(stage.uncoupled, vec![], "lane {lane}");
        assert!(stage.coupled.iter().all(|c| c.report.gaps == 0), "lane {lane}");
    }
}

#[test]
fn a_way_round_beats_two_via_pairs() {
    // One pair on a chip: fans fit to the east, into a pocket left only through vias; the lane
    // to the west has no room for a fan, but goes round.
    let mut b = BoardBuilder::new(mm(60), mm(40), 2);
    let (p, n, gnd) = (b.net("A+"), b.net("A-"), b.net("GND"));
    let pin = |i: usize, y: i64, net| PadSpec {
        shape: PadShape::Rect { w: 1_620_000, h: 280_000 },
        ..smd(i, 0, y, net)
    };
    let at = Point::new(mm(20), mm(20));
    b.footprint("U1", at, 0.0, Side::Front, &[pin(1, -250_000, n), pin(2, 250_000, p)]);
    let far = [smd(1, 0, -550_000, n), smd(2, 0, 550_000, p)];
    b.footprint("J1", Point::new(mm(40), mm(16)), 0.0, Side::Front, &far);
    let mut board = b.build();
    let mut wall = |a: (i64, i64), e: (i64, i64)| {
        board.tracks.push(Track {
            start: Point::new(a.0, a.1),
            end: Point::new(e.0, e.1),
            width: 200_000,
            layer: LayerId(0),
            net: gnd,
            locked: true,
            origin: Origin::Existing,
        });
    };
    let (west, chip, east) = (17_800_000, 20_600_000, mm(28));
    wall((west, mm(17)), (west, mm(26)));
    wall((west, mm(26)), (east, mm(26)));
    wall((east, mm(26)), (east, mm(17)));
    wall((east, mm(17)), (chip, mm(17)));
    wall((chip, mm(17)), (chip, 19_300_000));
    wall((chip, 20_700_000), (chip, mm(26)));
    let mut pair = DiffPair {
        p,
        n,
        gap: 200_000,
        width: Some(150_000),
        max_uncoupled: None,
        skew_max: None,
        route_uncoupled: false,
        zdiff_mohm: None,
    };
    let route = |pair: &DiffPair, lead_ins| {
        let b = Board { diff_pairs: vec![pair.clone()], ..board.clone() };
        let search = PairSearch { lead_ins, ..PairSearch::default() };
        let stage = route_pairs_with(
            &b,
            &[LayerId(0), LayerId(1)],
            150_000,
            None,
            search,
            &Deadline::never(),
        );
        assert_eq!(stage.uncoupled, vec![]);
        (stage.vias().len(), stage.coupled[0].report.uncoupled)
    };
    let (vias, fans) = route(&pair, false);
    assert_eq!(vias, 4);
    let (vias, leads) = route(&pair, true);
    assert_eq!(vias, 0, "goes round");
    // Not where that breaks the pair's uncoupled-length limit and the via pairs do not.
    assert!(leads > fans, "{leads} {fans}");
    pair.max_uncoupled = Some(fans);
    assert_eq!(route(&pair, true).0, 4);
}

/// The pairs come first, but they may not use up the time of the other nets.
#[test]
fn the_pair_stage_takes_a_quarter_of_the_time_at_most() {
    let board = shared_lane(3_000_000);
    let looks = |of: u64| {
        let (deadline, looks) = crate::tests::ticking(of);
        let cfg = crate::RouterConfig { deadline, ..crate::RouterConfig::default() };
        let s = crate::setup(&board, &cfg).expect("board");
        crate::prestage(&board, &cfg, &s.grid, s.pitch, &s.vm, CentreSearch::Lattice);
        looks.load(std::sync::atomic::Ordering::Relaxed)
    };
    // Without a limit it looks at the clock more than 400 times.
    let used = looks(100);
    assert!((25..50).contains(&used), "{used}");
}

#[test]
fn a_pair_stage_is_remembered_only_for_the_same_board() {
    let b = blocked_fans();
    let memo = Memo::default();
    let ask =
        |b: &Board| memo.route(b, &TOP, 100_000, None, PairSearch::default(), &Deadline::never());
    let first = ask(&b);
    assert_eq!(first, route_pairs(&b, &TOP, 100_000, None));
    assert_eq!(ask(&b), first);
    assert_eq!(memo.0.lock().unwrap().len(), 1);
    let _ = ask(&walled_fans());
    assert_eq!(memo.0.lock().unwrap().len(), 2);
}
