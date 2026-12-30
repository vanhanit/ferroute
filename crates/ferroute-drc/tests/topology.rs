// SPDX-License-Identifier: AGPL-3.0-only
//! Path-topology quality metrics: loops, retraced copper, S-jogs, excess turning, detours
//! and pad hooks (see `ferroute_drc::quality`).

use ferroute_board::builder::{BoardBuilder, mm};
use ferroute_board::{Board, LayerId, NetId, Origin, Track};
use ferroute_drc::quality::{
    detours, excess_turning, pad_hooks, s_jogs, self_loops, self_overlaps, summary,
};
use ferroute_geom::Point;

const W: i64 = 250_000;

fn p(x: f64, y: f64) -> Point {
    #[allow(clippy::cast_possible_truncation)]
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

fn empty() -> (Board, NetId) {
    let mut b = BoardBuilder::new(mm(60), mm(40), 2);
    let n = b.net("N");
    (b.build(), n)
}

/// A polyline of tracks (width 0.25 mm, layer 0) through `pts` (mm).
fn path(board: &mut Board, net: NetId, pts: &[(f64, f64)]) {
    for w in pts.windows(2) {
        board.tracks.push(Track {
            start: p(w[0].0, w[0].1),
            end: p(w[1].0, w[1].1),
            width: W,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        });
    }
}

#[test]
fn a_closed_ring_is_a_loop_even_when_it_closes_0_1_um_off() {
    let (mut b, n) = empty();
    path(&mut b, n, &[(10.0, 10.0), (14.0, 10.0), (14.0, 14.0), (10.0, 14.0)]);
    assert!(self_loops(&b).is_empty(), "an open path is no loop");
    let mut closing = Track { ..b.tracks[0].clone() };
    closing.start = p(10.0, 14.0);
    closing.end = Point::new(p(10.0, 10.0).x, p(10.0, 10.0).y + 100); // 0.1 um short of the start
    b.tracks.push(closing);
    let loops = self_loops(&b);
    assert_eq!(loops.len(), 1, "{loops:?}");
    assert_eq!(loops[0].net, n);
}

#[test]
fn a_t_junction_ring_and_a_tree_are_told_apart() {
    let (mut b, n) = empty();
    // A tree: trunk with a branch ending on its interior (T) is no loop.
    path(&mut b, n, &[(10.0, 10.0), (20.0, 10.0)]);
    path(&mut b, n, &[(15.0, 10.0), (15.0, 15.0)]);
    assert!(self_loops(&b).is_empty());
    // Closing the branch back onto the trunk makes a ring.
    path(&mut b, n, &[(15.0, 15.0), (18.0, 15.0), (18.0, 10.0)]);
    assert_eq!(self_loops(&b).len(), 1);
}

#[test]
fn a_pour_net_is_exempt_from_loops() {
    let (mut b, n) = empty();
    path(&mut b, n, &[(10.0, 10.0), (14.0, 10.0), (14.0, 14.0), (10.0, 14.0), (10.0, 10.0)]);
    assert_eq!(self_loops(&b).len(), 1);
    b.zones.push(ferroute_board::Zone {
        name: String::new(),
        net: n,
        layers: ferroute_board::LayerSet::single(LayerId(0)),
        outline: ferroute_geom::Polygon::new(vec![p(0.0, 0.0), p(5.0, 0.0), p(5.0, 5.0)]),
        cutouts: Vec::new(),
        fills: vec![],
        clearance: 200_000,
        min_thickness: 200_000,
        priority: 0,
        pad_connection: ferroute_board::PadConnection::default(),
        thermal_gap: ferroute_board::Zone::DEFAULT_THERMAL_GAP,
        thermal_bridge_width: ferroute_board::Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        islands: ferroute_board::IslandRemoval::default(),
        yields: false,
        fixed: false,
    });
    assert!(self_loops(&b).is_empty());
}

#[test]
fn a_hairpin_overlaps_itself_but_a_chamfer_and_a_wide_u_do_not() {
    let (mut hair, n) = empty();
    // East, 0.1 mm north, back west: the two long legs are 0.1 mm apart (< 0.25 mm width).
    path(&mut hair, n, &[(10.0, 10.0), (20.0, 10.0), (20.0, 10.1), (10.0, 10.1)]);
    assert_eq!(self_overlaps(&hair).len(), 1);

    let (mut chamfer, n) = empty();
    path(&mut chamfer, n, &[(10.0, 10.0), (20.0, 10.0), (22.0, 12.0), (22.0, 20.0)]);
    assert!(self_overlaps(&chamfer).is_empty());

    let (mut wide, n) = empty();
    path(&mut wide, n, &[(10.0, 10.0), (20.0, 10.0), (20.0, 11.0), (10.0, 11.0)]);
    assert!(self_overlaps(&wide).is_empty());
}

#[test]
fn collinear_retraced_copper_is_an_overlap() {
    let (mut b, n) = empty();
    path(&mut b, n, &[(10.0, 10.0), (20.0, 10.0)]);
    path(&mut b, n, &[(12.0, 10.05), (18.0, 10.05)]);
    assert_eq!(self_overlaps(&b).len(), 1);
}

#[test]
fn an_s_jog_is_a_short_segment_between_opposite_turns() {
    let (mut b, n) = empty();
    // 0.3 mm step between two eastbound runs: shorter than 2 * (0.25 + clearance).
    path(&mut b, n, &[(5.0, 10.0), (10.0, 10.0), (10.0, 10.3), (15.0, 10.3)]);
    assert_eq!(s_jogs(&b).len(), 1);

    let (mut far, n) = empty();
    path(&mut far, n, &[(5.0, 10.0), (10.0, 10.0), (10.0, 12.0), (15.0, 12.0)]);
    assert!(s_jogs(&far).is_empty(), "a 2 mm step is a deliberate jog");

    let (mut stair, n) = empty();
    // A short step between two *same-sign* turns is a chamfer, not an S.
    path(&mut stair, n, &[(5.0, 10.0), (10.0, 10.0), (10.0, 10.3), (9.0, 10.3)]);
    assert!(s_jogs(&stair).is_empty());
}

#[test]
fn a_chain_that_spirals_through_360_degrees_is_excessive() {
    let (mut b, n) = empty();
    // E, S, W, N, E, S: five 90-degree turns = 450 degrees.
    path(
        &mut b,
        n,
        &[
            (10.0, 10.0),
            (20.0, 10.0),
            (20.0, 20.0),
            (12.0, 20.0),
            (12.0, 12.0),
            (18.0, 12.0),
            (18.0, 18.0),
        ],
    );
    let e = excess_turning(&b);
    assert_eq!(e.len(), 1, "{e:?}");
    assert_eq!(e[0].degrees, 450);

    let (mut l, n) = empty();
    path(&mut l, n, &[(10.0, 10.0), (20.0, 10.0), (20.0, 20.0)]);
    assert!(excess_turning(&l).is_empty());
}

#[test]
fn detour_ratio_is_length_over_octile_distance() {
    let (mut b, n) = empty();
    // 10 mm apart, routed 22 mm: ratio 2.2.
    path(&mut b, n, &[(10.0, 10.0), (10.0, 16.0), (20.0, 16.0), (20.0, 10.0)]);
    let d = detours(&b);
    assert_eq!(d.len(), 1, "{d:?}");
    assert_eq!(d[0].ratio_milli, 2200);
    let s = summary(&b);
    assert_eq!((s.detour_mild, s.detour_severe), (1, 1));

    let (mut m, n) = empty();
    path(&mut m, n, &[(10.0, 10.0), (10.0, 12.0), (20.0, 12.0), (20.0, 10.0)]);
    // 14 / 10 = 1.4 exactly: not above the mild limit.
    assert!(detours(&m).is_empty());

    let (mut straight, n) = empty();
    path(&mut straight, n, &[(10.0, 10.0), (20.0, 10.0), (25.0, 15.0)]);
    assert!(detours(&straight).is_empty());
}

/// Header J1 with two pads on net N; the second pad is at `pad2`.
fn header() -> (Board, NetId, Point) {
    let mut bb = BoardBuilder::new(mm(60), mm(40), 2);
    let n = bb.net("N");
    bb.header("J1", p(10.0, 10.0), 0.0, &[n, n]);
    let b = bb.build();
    let ids: Vec<_> = b.pad_ids().collect();
    let pad2 = b.pad_position(ids[1]);
    (b, n, pad2)
}

fn mmf(v: i64) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let f = v as f64 / 1e6;
    f
}

#[test]
fn a_u_turn_past_its_own_pad_is_a_hook_but_an_s_or_straight_exit_is_not() {
    let (mut b, n, c) = header();
    let (x, y) = (mmf(c.x), mmf(c.y));
    // East 1.1 mm (out of the 0.85 mm pad radius), north 0.8 mm, then west across the pad it
    // came from.
    path(&mut b, n, &[(x, y), (x + 1.1, y), (x + 1.1, y + 0.8), (x - 3.0, y + 0.8)]);
    let hooks = pad_hooks(&b);
    assert_eq!(hooks.len(), 1, "{hooks:?}");

    let (mut s, n, c) = header();
    let (x, y) = (mmf(c.x), mmf(c.y));
    path(&mut s, n, &[(x, y), (x + 1.1, y), (x + 1.1, y + 0.8), (x + 4.0, y + 0.8)]);
    assert!(pad_hooks(&s).is_empty(), "an S-bend turns net 0 degrees");

    let (mut st, n, c) = header();
    let (x, y) = (mmf(c.x), mmf(c.y));
    path(&mut st, n, &[(x, y), (x + 6.0, y)]);
    assert!(pad_hooks(&st).is_empty());
}

#[test]
fn metrics_are_deterministic_and_the_summary_matches_the_parts() {
    let (mut b, n) = empty();
    path(&mut b, n, &[(10.0, 10.0), (20.0, 10.0), (20.0, 10.1), (10.0, 10.1)]);
    path(&mut b, n, &[(30.0, 10.0), (30.0, 16.0), (40.0, 16.0), (40.0, 10.0)]);
    let (s1, s2) = (summary(&b), summary(&b));
    assert_eq!(s1, s2);
    assert_eq!(s1.self_overlaps, self_overlaps(&b).len());
    assert_eq!(s1.s_jogs, s_jogs(&b).len());
    assert_eq!(s1.excess_turning, excess_turning(&b).len());
    assert_eq!(s1.self_loops, self_loops(&b).len());
}
