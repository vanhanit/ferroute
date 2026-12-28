// SPDX-License-Identifier: AGPL-3.0-only
//! [`copper_clash`] answers for some items what the full check says about them.

use ferroute_board::builder::{BoardBuilder, mm};
use ferroute_board::custom::{Cond, ConstraintKind, CustomRule, Limits, Severity};
use ferroute_board::{Board, LayerId, LayerSet, NetId, Origin, Track, Via, ViaKind};
use ferroute_drc::{DrcConfig, ItemRef, ViolationKind, check, copper_clash};
use ferroute_geom::Point;
use ferroute_geom::rng::Rng;

/// Tracks and vias of three nets thrown onto a small board; some were there before.
fn random_board(seed: u64) -> Board {
    let mut rng = Rng::new(seed);
    let mut b = BoardBuilder::new(mm(12), mm(12), 2);
    let nets = [b.net("A"), b.net("B"), b.net("C")];
    let mut board = b.build();
    let at = |rng: &mut Rng| {
        let mut c = || mm(1) + i64::try_from(rng.below(10_000)).expect("small") * 1_000;
        Point::new(c(), c())
    };
    for k in 0..9_u64 {
        let net = nets[usize::try_from(rng.below(3)).expect("small")];
        let origin = if rng.below(3) == 0 { Origin::Existing } else { Origin::Routed };
        if k % 4 == 3 {
            let at = at(&mut rng);
            board.vias.push(Via {
                pos: at,
                diameter: 600_000,
                drill: 300_000,
                layers: LayerSet(0b11),
                kind: ViaKind::Through,
                net,
                locked: false,
                origin,
                rings: ferroute_board::Rings::Every,
            });
            continue;
        }
        let start = at(&mut rng);
        let end = start + Point::new(mm(1), 0);
        let layer = LayerId(u8::try_from(rng.below(2)).expect("small"));
        board.tracks.push(Track { start, end, width: 200_000, layer, net, locked: false, origin });
    }
    // A wider custom clearance on every other board, a warning only on every fourth.
    if seed % 2 == 1 {
        let limits = Limits { min: Some(500_000), ..Limits::default() };
        board.rules.custom.push(CustomRule {
            name: "wide".into(),
            condition: Cond::True,
            layer: None,
            constraints: vec![(ConstraintKind::Clearance, limits)],
            severity: if seed % 4 == 1 { Severity::Warning } else { Severity::Error },
        });
    }
    board
}

fn net_of(board: &Board, item: ItemRef) -> NetId {
    let at = |i: u32| usize::try_from(i).expect("index");
    match item {
        ItemRef::Track(i) => board.tracks[at(i)].net,
        ItemRef::Via(i) => board.vias[at(i)].net,
        _ => NetId::NONE,
    }
}

#[test]
fn a_clash_is_an_introduced_copper_error_of_the_full_check() {
    let cfg = DrcConfig::default();
    let mut seen = [0; 2];
    for seed in 0..400 {
        let board = random_board(seed);
        let rep = check(&board, &cfg);
        for net in (0..board.nets.len()).map(|n| NetId(u32::try_from(n).expect("small"))) {
            let want = rep.introduced().any(|v| {
                matches!(v.kind, ViolationKind::Clearance | ViolationKind::Short)
                    && [Some(v.a), v.b].into_iter().flatten().any(|i| net_of(&board, i) == net)
            });
            let got = copper_clash(&board, &cfg, |it| it.net == net);
            assert_eq!(got, want, "seed {seed} net {net:?}");
            seen[usize::from(got)] += 1;
        }
    }
    assert!(seen.iter().all(|&n| n > 100), "both answers are exercised: {seen:?}");
}
