// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{LayerId, NetId, Origin};
use ferroute_drc::electrical::crosstalk::coupled_um;

const W: Coord = 200_000;

/// `n` S-shaped wires 0.4 mm apart along 20 mm, their pads 2.5 mm apart.
fn bundle(n: i64, fast: bool) -> (Board, BoardEdit) {
    let mut b = BoardBuilder::new(mm(60), mm(40), 2);
    let nets: Vec<NetId> = (0..n).map(|k| b.net(&format!("S{k}"))).collect();
    let mut edit = BoardEdit::default();
    for (k, &net) in (0..n).zip(&nets) {
        let y = 100 + 25 * k;
        b.smd2(&format!("R{k}"), pt10(50, y), 0.0, NetId::NONE, net);
        b.smd2(&format!("Q{k}"), pt10(500, y + 60), 0.0, net, NetId::NONE);
    }
    let mut board = b.build();
    for (k, &net) in (0..n).zip(&nets) {
        if fast {
            board.nets[net.idx()].constraints.frequency_hz = Some(100_000_000);
        }
        let pads = &board.pads_by_net()[net.idx()];
        let (p, q) = (board.pad_position(pads[0]), board.pad_position(pads[1]));
        // Down to the bundle, along it and down to the other pad.
        let y = pt10(0, 150).y + 400_000 * k;
        let (dy, ey) = (y - p.y, q.y - y);
        let x0 = pt10(120, 0).x - 400_000 * k * dy.signum();
        let x1 = pt10(400, 0).x - 400_000 * k * ey.signum();
        let pts = [
            p,
            Point::new(x0, p.y),
            Point::new(x0 + dy.abs(), y),
            Point::new(x1, y),
            Point::new(x1 + ey.abs(), q.y),
            q,
        ];
        edit.new_tracks.extend(pts.windows(2).map(|w| Track {
            start: w[0],
            end: w[1],
            width: W,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        }));
    }
    (board, edit)
}

fn after(b: &Board, e: &BoardEdit) -> Board {
    let mut a = b.clone();
    a.apply(e);
    a
}

fn copper(e: &BoardEdit) -> f64 {
    e.new_tracks.iter().map(|t| t.start.dist(t.end)).sum()
}

fn clean(b: &Board, e: &BoardEdit) -> bool {
    let q = quality_with_overlaps(b, e);
    q.introduced == 0 && q.acid == 0 && q.missing == 0 && q.overlaps == 0
}

#[test]
fn a_bundle_of_fast_wires_opens_at_the_same_length() {
    let (board, edit) = bundle(4, true);
    assert!(clean(&board, &edit), "{:?}", quality_with_overlaps(&board, &edit));
    let out = spread(&board, &edit);
    let (was, now) = (coupled_um(&after(&board, &edit)), coupled_um(&after(&board, &out)));
    assert!(now * 2 < was, "coupled length {was} → {now} µm");
    assert!(clean(&board, &out));
    assert!(copper(&out) < copper(&edit) + 1_000.0);
    assert_eq!(out.new_tracks.len(), edit.new_tracks.len(), "no bend added");
    assert!(out.new_tracks.iter().all(|t| (t.end - t.start).is_octilinear()));
    assert_eq!(out, spread(&board, &edit), "deterministic");
}

#[test]
fn a_leg_that_goes_on_in_the_boards_own_copper_is_no_step() {
    // The first wire's last run belongs to the board: the leg before it stays long enough.
    let (mut board, mut edit) = bundle(3, true);
    let mut own = edit.new_tracks.remove(4);
    let leg = edit.new_tracks[3].clone();
    own.origin = Origin::Existing;
    board.tracks.push(own);
    let out = spread(&board, &edit);
    assert!(clean(&board, &out));
    let last = out.new_tracks.iter().find(|t| t.net == leg.net && t.end == leg.end);
    let short = 2.0 * (W + 200_000) as f64;
    assert!(last.is_some_and(|t| t.start.dist(t.end) >= short.min(leg.start.dist(leg.end))));
    let jogs = |e: &BoardEdit| ferroute_drc::quality::summary(&after(&board, e)).s_jogs;
    assert!(jogs(&out) <= jogs(&edit));
}

#[test]
fn slow_wires_and_the_halves_of_a_pair_stay() {
    let (board, edit) = bundle(4, false);
    assert_eq!(spread(&board, &edit), edit);
    let (mut board, edit) = bundle(2, true);
    board.diff_pairs.push(ferroute_board::DiffPair {
        p: NetId(1),
        n: NetId(2),
        gap: 200_000,
        width: None,
        max_uncoupled: None,
        skew_max: None,
        route_uncoupled: false,
        zdiff_mohm: None,
    });
    assert_eq!(spread(&board, &edit), edit);
}

#[test]
fn a_short_step_between_opposite_turns_is_a_jog() {
    let pts = |x: i64| [(0, 0), (10, 0), (10 + x, x), (90, x)].map(|(x, y)| pt10(x, y));
    assert_eq!((steps(&pts(5), 900_000), steps(&pts(20), 900_000)), (1, 0));
    let split = [(0, 0), (10, 0), (12, 2), (15, 5), (90, 5)].map(|(x, y)| pt10(x, y));
    assert_eq!(steps(&split, 900_000), 1, "in two pieces");
    let bump = [(0, 0), (10, 10), (15, 10), (25, 0)].map(|(x, y)| pt10(x, y));
    assert_eq!(steps(&bump, 900_000), 0, "both turns the same way");
}

#[test]
fn a_slide_keeps_the_directions_and_the_length() {
    // A step: what one leg gains the other loses.
    let s =
        [(0, 0), (10, 10), (30, 10), (40, 20)].map(|(x, y)| Point::new(x * 100_000, y * 100_000));
    let out = slid(&s, 200_000, 100_000).expect("slides");
    assert_eq!((out[1].x - out[1].y, out[2].x - out[2].y), (0, 2_000_000));
    assert_ne!(out[1].y, s[1].y);
    assert!(slid(&s, 5_000_000, 100_000).is_none(), "past the end of a leg");
    // A bump: sliding its top one way shortens it, the other way lengthens it.
    let bump =
        [(0, 0), (10, 10), (30, 10), (40, 0)].map(|(x, y)| Point::new(x * 100_000, y * 100_000));
    let by = |d| length(&slid(&bump, d, 100_000).expect("slides")) - length(&bump);
    assert!(by(200_000) * by(-200_000) < 0.0);
}
