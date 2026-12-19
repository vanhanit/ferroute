// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use ferroute_board::builder::{BoardBuilder, mm, pt10};
use ferroute_board::{BoardEdit, Mobility, Origin};
use ferroute_drc::{DrcConfig, ViolationKind, check};

#[test]
fn glob_matching() {
    assert!(glob("R*", "R12"));
    assert!(glob("R?", "R1"));
    assert!(!glob("R?", "R12"));
    assert!(glob("*", ""));
    assert!(glob("U*1", "U101"));
    assert!(!glob("C*", "R1"));
    assert!(glob("FB*", "FB3"));
}

/// R2 connects to J1 and R1 but sits far away on the right.
fn stretched() -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let a = b.net("A");
    let c = b.net("C");
    let j = b.header("J1", pt10(50, 100), 0.0, &[a, c]);
    b.mobility(j, Mobility::Locked);
    b.smd2("R1", pt10(120, 100), 0.0, a, c);
    b.smd2("R2", pt10(300, 150), 0.0, a, c);
    b.build()
}

fn edit_of(r: &PlaceResult) -> BoardEdit {
    BoardEdit { moves: r.moves.clone(), ..BoardEdit::default() }
}

#[test]
fn policy_respects_locks_and_existing_copper() {
    let mut board = stretched();
    // Existing track on R1 pad 1 → R1 must be auto-fixed.
    let p = board.pad_position(board.footprints[1].pads[0]);
    board.tracks.push(ferroute_board::Track {
        start: p,
        end: p + Point::new(mm(1), 0),
        width: 250_000,
        layer: ferroute_board::LayerId(0),
        net: board.pad(board.footprints[1].pads[0]).net,
        locked: false,
        origin: Origin::Existing,
    });
    let n = apply_policy(&mut board, &MovePolicy::default());
    assert_eq!(n, 1);
    assert_eq!(board.footprints[0].mobility, Mobility::Locked);
    assert_eq!(board.footprints[1].mobility, Mobility::Fixed);
    assert!(board.footprints[2].mobility.is_movable());
}

#[test]
fn footprints_owning_a_rule_area_never_move() {
    // A rule area does not follow its nudged footprint (KiCad stores it in board
    // coordinates), so its owner must stay where it is.
    let mut board = stretched();
    let owner = board.footprints[2].pads[0];
    let owner = board.pad(owner).footprint;
    board.keepouts.push(ferroute_board::Keepout {
        area: ferroute_geom::Polygon::from_rect(ferroute_geom::Rect::new(
            Point::new(0, 0),
            Point::new(mm(1), mm(1)),
        )),
        layers: ferroute_board::LayerSet::single(ferroute_board::LayerId(0)),
        no_tracks: false,
        no_vias: true,
        no_pads: false,
        no_footprints: false,
        no_pours: false,
        owner: Some(owner),
    });
    assert_eq!(apply_policy(&mut board, &MovePolicy::default()), 1);
    assert_eq!(board.footprints[owner.idx()].mobility, Mobility::Fixed);
}

#[test]
fn negated_movable_patterns_select_the_complement() {
    let policy = |inc: &[&str], exc: &[&str]| MovePolicy {
        include: inc.iter().map(ToString::to_string).collect(),
        exclude: exc.iter().map(ToString::to_string).collect(),
        ..MovePolicy::default()
    };
    // R1 and R2 are unlocked; J1 is locked and stays locked.
    let mut board = stretched();
    assert_eq!(apply_policy(&mut board, &policy(&["!R2"], &[])), 1);
    assert!(board.footprints[1].mobility.is_movable());
    assert_eq!(board.footprints[2].mobility, Mobility::Fixed);
    let mut board = stretched();
    assert_eq!(apply_policy(&mut board, &policy(&["*"], &["!R1"])), 1);
    assert!(board.footprints[1].mobility.is_movable());
    let mut board = stretched();
    assert_eq!(apply_policy(&mut board, &policy(&[], &[])), 0, "empty include moves nothing");
    let w = policy(&["R*", "NOPE*", "!ZZ"], &[]).warnings(&board);
    assert_eq!(w.len(), 2);
    assert!(w[0].contains("NOPE*") && w[1].contains("excludes no footprint"));
    assert!(policy(&["!"], &[]).pattern_sets().is_err());
}

#[test]
fn nudger_shortens_wires_legally_and_deterministically() {
    let mut board = stretched();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(10), ..MovePolicy::default() });
    let cfg = PlaceConfig { seed: 9, ..PlaceConfig::default() };
    let r = optimize(&board, &cfg);
    assert!(!r.moves.is_empty(), "{r:?}");
    assert!(r.after.wire_mm < r.before.wire_mm, "{:?} -> {:?}", r.before, r.after);
    let edit = edit_of(&r);
    edit.check_invariants(&board).expect("INV-EDIT-1");
    assert!(
        r.moves.iter().all(|m| board.footprint(m.footprint).reference != "J1"),
        "locked J1 moved"
    );
    let mut after = board.clone();
    after.apply(&edit);
    let rep = check(&after, &DrcConfig::default());
    assert_eq!(rep.count(ViolationKind::CourtyardOverlap), 0, "{:#?}", rep.violations);
    assert!(rep.introduced().next().is_none(), "{:#?}", rep.violations);
    // Determinism, including across thread pools.
    let pool = rayon::ThreadPoolBuilder::new().num_threads(1).build().expect("pool");
    let r2 = pool.install(|| optimize(&board, &cfg));
    assert_eq!(r.moves, r2.moves);
}

#[test]
fn nothing_movable_means_no_moves() {
    let board = stretched();
    let r = optimize(&board, &PlaceConfig::default());
    assert!(r.moves.is_empty());
    assert_eq!(r.movable, 0);
}

proptest::proptest! {
    #![proptest_config(proptest::prelude::ProptestConfig::with_cases(16))]
    #[test]
    fn nudger_never_violates_hard_constraints(seed in 0u64..100_000) {
        let mut b = BoardBuilder::new(mm(30), mm(25), 2);
        let nets: Vec<_> = (0..4).map(|i| b.net(&format!("N{i}"))).collect();
        let mut s = seed;
        for k in 0..8 {
            s = splitmix64(s);
            let x = 40 + i64::try_from(s % 6).unwrap() * 40;
            let y = 40 + i64::try_from((s >> 8) % 4).unwrap() * 45;
            if k > 0 && (s >> 16) % 3 == 0 { continue; }
            b.smd2(&format!("R{k}"), pt10(x, y), 0.0, nets[(s >> 20) as usize % 4], nets[(s >> 24) as usize % 4]);
        }
        let mut board = b.build();
        apply_policy(&mut board, &MovePolicy { max_displacement: mm(3), ..MovePolicy::default() });
        let before = check(&board, &DrcConfig::default());
        let r = optimize(&board, &PlaceConfig { seed, moves_per_fp: 100, starts: 2, ..PlaceConfig::default() });
        let edit = edit_of(&r);
        proptest::prop_assert!(edit.check_invariants(&board).is_ok());
        let mut after = board.clone();
        after.apply(&edit);
        let rep = check(&after, &DrcConfig::default());
        // Moves may fix pre-existing overlaps but must never create new violations.
        let new_viol = rep.introduced().filter(|v| !before.violations.iter().any(|b| b.kind == v.kind && b.a == v.a && b.b == v.b)).count();
        proptest::prop_assert_eq!(new_viol, 0, "{:#?}", rep.violations);
    }
}

#[test]
fn moved_coordinates_land_on_the_placement_grid() {
    let mut board = stretched();
    // Put R2 off-grid first: each coordinate it moves along must still be snapped.
    board.footprints[2].placement.pos =
        board.footprints[2].placement.pos + Point::new(12_345, -6_789);
    board.footprints[2].original = board.footprints[2].placement;
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(10), ..MovePolicy::default() });
    for grid in [50_000, 100_000, 250_000] {
        let r = optimize(&board, &PlaceConfig { seed: 3, grid, ..PlaceConfig::default() });
        assert!(!r.moves.is_empty());
        for m in &r.moves {
            assert!(lands_on_grid(m.from.pos, m.to.pos, grid), "{m:?} off the {grid} nm grid");
        }
    }
    assert!(lands_on_grid(Point::new(12_345, 7), Point::new(12_345, 100_000), 100_000));
    assert!(lands_on_grid(Point::new(12_345, 7), Point::new(-200_000, 7), 100_000));
    assert!(!lands_on_grid(Point::new(12_345, 7), Point::new(12_345, 8), 100_000));
}

/// R1 sits 0.05 mm off the 0.1 mm grid, in line with the locked R0. Pulled toward R0 along
/// the run, it keeps its off-grid y (per-axis grid), so the line survives.
#[test]
fn a_move_along_one_axis_keeps_the_other_coordinate() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (x, a, y) = (b.net("X"), b.net("A"), b.net("Y"));
    let r0 = b.smd2("R0", Point::new(5_000_000, 10_250_000), 0.0, x, a);
    b.mobility(r0, Mobility::Locked);
    b.smd2("R1", Point::new(8_400_000, 10_250_000), 0.0, a, y);
    let mut board = b.build();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(5), ..MovePolicy::default() });
    for seed in 1..=4 {
        let r = optimize(&board, &PlaceConfig { seed, ..PlaceConfig::default() });
        let m = r.moves.iter().find(|m| m.to.pos != m.from.pos).expect("R1 moves");
        assert!(m.to.pos.x < m.from.pos.x, "seed {seed}: {m:?}");
        assert_eq!(m.to.pos.y, 10_250_000, "seed {seed}: {m:?}");
        let mut after = board.clone();
        after.apply(&edit_of(&r));
        assert_eq!(broken_lines(&after), 0, "seed {seed}");
    }
}

/// The prefilter only skips geometry that provably cannot matter: verdicts equal those of
/// a prefilter that never skips, for random candidate placements (incl. rotations).
#[test]
fn prefilter_never_changes_the_legality_verdict() {
    let mut b = BoardBuilder::new(mm(30), mm(24), 2);
    let n: Vec<_> = (0..6).map(|i| b.net(&format!("N{i}"))).collect();
    let mut rng = ferroute_geom::rng::Rng::new(7);
    for i in 0..40 {
        let (x, y) = (rng.range_i64(30, 270), rng.range_i64(30, 210));
        let rot = [0.0, 90.0, 45.0, 30.0][rng.below(4) as usize];
        b.smd2(&format!("R{i}"), pt10(x, y), rot, n[i % 6], n[(i + 1) % 6]);
    }
    let mut board = b.build();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(4), ..MovePolicy::default() });
    let pf = Prefilter::new(&board);
    let never = Prefilter {
        court: vec![Coord::MAX / 8; board.footprints.len()],
        pads: vec![Coord::MAX / 8; board.footprints.len()],
    };
    let placements: Vec<Placement> = board.footprints.iter().map(|f| f.placement).collect();
    let (mut yes, mut no) = (0, 0);
    for _ in 0..4000 {
        let fid = FootprintId(u32::try_from(rng.below(board.footprints.len() as u64)).unwrap());
        let mut cand = placements[fid.idx()];
        let (dx, dy) = (rng.range_i64(-30, 30) * 100_000, rng.range_i64(-30, 30) * 100_000);
        cand.pos = cand.pos + Point::new(dx, dy);
        if rng.below(4) == 0 {
            cand.rot = cand.rot.add(Angle::from_degrees(90.0));
        }
        let a = legal_with(&board, &pf, &placements, fid, cand);
        let c = legal_with(&board, &never, &placements, fid, cand);
        assert_eq!(a, c, "verdict differs for {fid:?} at {cand:?}");
        if a {
            yes += 1;
        } else {
            no += 1;
        }
    }
    assert!(yes > 50 && no > 50, "test must exercise both verdicts ({yes}/{no})");
}

/// The incremental cost equals the full cost bit for bit, through accepted and rejected
/// moves (so annealing decisions are unchanged).
#[test]
fn incremental_cost_equals_full_cost_bit_for_bit() {
    let mut b = BoardBuilder::new(mm(30), mm(24), 2);
    let n: Vec<_> = (0..7).map(|i| b.net(&format!("N{i}"))).collect();
    let mut rng = ferroute_geom::rng::Rng::new(11);
    for i in 0..30 {
        let (x, y) = (rng.range_i64(30, 270), rng.range_i64(30, 210));
        let rot = [0.0, 90.0][rng.below(2) as usize];
        b.smd2(&format!("R{i}"), pt10(x, y), rot, n[i % 7], n[(i * 3 + 1) % 7]);
    }
    let mut board = b.build();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(4), ..MovePolicy::default() });
    let cfg = PlaceConfig { net_weights: vec![(n[2], 6.0), (n[5], 0.0)], ..PlaceConfig::default() };
    let model = Model::new(&board, &cfg);
    let mut cur: Vec<Placement> = board.footprints.iter().map(|f| f.placement).collect();
    let mut cc = model.cache(&cur);
    assert_eq!(model.cost_cached(&mut cc), model.cost(&cur));
    for step in 0..600 {
        let fid = FootprintId(u32::try_from(rng.below(board.footprints.len() as u64)).unwrap());
        let mut cand = cur[fid.idx()];
        let (dx, dy) = (rng.range_i64(-20, 20) * 100_000, rng.range_i64(-20, 20) * 100_000);
        cand.pos = cand.pos + Point::new(dx, dy);
        if rng.below(5) == 0 {
            cand.rot = cand.rot.add(Angle::from_degrees(90.0));
        }
        let old = cur[fid.idx()];
        cur[fid.idx()] = cand;
        let (c, undo) = model.eval_move(&mut cc, fid, cand);
        assert_eq!(c, model.cost(&cur), "step {step}");
        if rng.below(2) == 0 {
            cur[fid.idx()] = old;
            cc.undo(undo);
        }
        assert_eq!(model.cost_cached(&mut cc), model.cost(&cur), "state after step {step}");
    }
}

/// R1 has its pads swapped relative to its targets (A target right, B target left).
fn swapped() -> Board {
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let a = b.net("A");
    let c = b.net("B");
    let jb = b.header("JB", pt10(100, 150), 0.0, &[c]);
    let ja = b.header("JA", pt10(300, 150), 0.0, &[a]);
    b.mobility(jb, Mobility::Locked);
    b.mobility(ja, Mobility::Locked);
    b.smd2("R1", pt10(200, 150), 0.0, a, c);
    b.build()
}

#[test]
fn rotation_untangles_swapped_pads_on_grid_and_in_bounds() {
    let mut board = swapped();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(3), ..MovePolicy::default() });
    let r = optimize(&board, &PlaceConfig { seed: 5, ..PlaceConfig::default() });
    let m = r.moves.iter().find(|m| board.footprint(m.footprint).reference == "R1").expect("R1");
    assert_eq!(m.to.rot.sub(m.from.rot).quadrant(), Some(2), "{m:?}");
    assert!(r.after.wire_mm < r.before.wire_mm, "{:?} -> {:?}", r.before, r.after);
    assert_eq!((m.to.pos.x % 100_000, m.to.pos.y % 100_000), (0, 0));
    edit_of(&r).check_invariants(&board).expect("INV-EDIT-1");
    assert!(r.moves.iter().all(|m| board.footprint(m.footprint).reference == "R1"));
}

#[test]
fn rotation_disabled_never_rotates() {
    let mut board = swapped();
    apply_policy(
        &mut board,
        &MovePolicy { max_displacement: mm(3), allow_rotation: false, ..MovePolicy::default() },
    );
    let r = optimize(&board, &PlaceConfig { seed: 5, ..PlaceConfig::default() });
    assert!(r.moves.iter().all(|m| m.to.rot == m.from.rot));
}

/// A neighbour right above R1 blocks the pure +90° rotation; a shift repairs it.
#[test]
fn colliding_rotation_is_repaired_by_a_shift() {
    let mut b = BoardBuilder::new(mm(40), mm(30), 2);
    let n: Vec<_> = (0..4).map(|i| b.net(&format!("N{i}"))).collect();
    b.smd2("R1", pt10(200, 150), 0.0, n[0], n[1]);
    b.smd2("R2", pt10(200, 162), 0.0, n[2], n[3]);
    let mut board = b.build();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(5), ..MovePolicy::default() });
    let pf = Prefilter::new(&board);
    let cur: Vec<Placement> = board.footprints.iter().map(|f| f.placement).collect();
    let fid = FootprintId(0);
    let pure = Placement { pos: cur[0].pos, rot: cur[0].rot.add(Angle::from_degrees(90.0)) };
    assert!(!legal_with(&board, &pf, &cur, fid, pure), "setup: pure rotation must collide");
    let got = rotate_and_repair(&board, &pf, &cur, fid, Angle::from_degrees(90.0), 100_000)
        .expect("repair");
    assert_eq!(got.rot, pure.rot);
    assert_ne!(got.pos, pure.pos);
    assert!(legal_with(&board, &pf, &cur, fid, got));
    assert_eq!((got.pos.x % 100_000, got.pos.y % 100_000), (0, 0));
}

/// R1 sits in line with the pin it connects to (both off the placement grid). A step
/// across the run by less than a track pitch would make the link need a step: with
/// `keep_lines` the nudger charges it and keeps the line.
#[test]
fn nudging_with_keep_lines_never_breaks_a_pad_alignment_by_less_than_a_track_pitch() {
    let mut b = BoardBuilder::new(mm(30), mm(20), 2);
    let (x, a, y) = (b.net("X"), b.net("A"), b.net("Y"));
    let r0 = b.smd2("R0", Point::new(5_000_000, 10_250_000), 0.0, x, a);
    b.mobility(r0, Mobility::Locked);
    b.smd2("R1", Point::new(8_400_000, 10_250_000), 0.0, a, y);
    let mut board = b.build();
    apply_policy(&mut board, &MovePolicy { max_displacement: mm(5), ..MovePolicy::default() });
    let class = &board.rules.classes[0];
    let pitch = class.track_width + class.clearance;
    assert_eq!(broken_lines(&board), 0);
    // R1 0.05 mm across the run breaks the line: charged only with keep_lines.
    let mut cur: Vec<Placement> = board.footprints.iter().map(|f| f.placement).collect();
    let aligned = cur.clone();
    cur[1].pos = cur[1].pos + Point::new(0, 50_000);
    let mut stepped = board.clone();
    stepped.footprints[1].placement = cur[1];
    assert_eq!(broken_lines(&stepped), 1);
    let charge = |keep_lines: bool| {
        let cfg = PlaceConfig { keep_lines, ..PlaceConfig::default() };
        let m = Model::new(&board, &cfg);
        m.cost(&cur).wire_mm - m.cost(&aligned).wire_mm
    };
    assert!(charge(false) < 0.1 && charge(true) > 1.0, "{} {}", charge(false), charge(true));
    for seed in 1..=4 {
        let r = optimize(&board, &PlaceConfig { seed, keep_lines: true, ..PlaceConfig::default() });
        let mut after = board.clone();
        after.apply(&edit_of(&r));
        let pads: Vec<Point> =
            after.pads_by_net()[a.idx()].iter().map(|&p| after.pad_position(p)).collect();
        let dy = (pads[0].y - pads[1].y).abs();
        assert!(dy == 0 || dy >= pitch, "seed {seed}: pads {pads:?} {dy} nm apart across the run");
        assert_eq!(broken_lines(&after), 0);
    }
}

#[test]
fn norm_ceil_is_exact() {
    // √(10¹⁶ + 1) = 10⁸ + 5·10⁻⁹ rounds to 10⁸ in f64, whose ceiling is one short.
    assert_eq!(norm_ceil(Point::new(100_000_000, 1)), 100_000_001);
    assert_eq!(norm_ceil(Point::new(3, -4)), 5);
    assert_eq!(norm_ceil(Point::new(0, 0)), 0);
}

#[test]
fn a_back_side_rule_area_does_not_keep_front_parts_out() {
    let mut board = stretched();
    board.footprints[1].mobility =
        Mobility::Movable { max_displacement: mm(5), allow_rotation: false };
    let fid = FootprintId(1);
    let mut cand = board.footprints[1].placement;
    cand.pos = cand.pos + Point::new(mm(3), 0);
    let keepout = |layer| ferroute_board::Keepout {
        area: ferroute_geom::Polygon::from_rect(ferroute_geom::Rect::new(
            cand.pos - Point::new(mm(1), mm(1)),
            cand.pos + Point::new(mm(1), mm(1)),
        )),
        layers: ferroute_board::LayerSet::single(ferroute_board::LayerId(layer)),
        no_tracks: false,
        no_vias: false,
        no_pads: false,
        no_footprints: true,
        no_pours: false,
        owner: None,
    };
    let placements: Vec<Placement> = board.footprints.iter().map(|f| f.placement).collect();
    board.keepouts.push(keepout(1));
    assert!(legal(&board, &placements, fid, cand), "B.Cu area must not bar a front part");
    board.keepouts[0] = keepout(0);
    assert!(!legal(&board, &placements, fid, cand), "F.Cu area bars it");
}
