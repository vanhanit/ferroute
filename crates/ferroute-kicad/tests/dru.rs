// SPDX-License-Identifier: AGPL-3.0-only
//! Loading a board with a sibling `.kicad_dru`.

use ferroute_board::custom::ConstraintKind;
use ferroute_kicad::read_board_file;
use std::path::Path;

fn fixture(name: &str) -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/boards").join(name)
}

#[test]
fn sibling_dru_is_loaded_and_resolved() {
    let kb = read_board_file(&fixture("demo_dru.kicad_pcb")).unwrap();
    assert!(kb.rules_warnings.is_empty(), "{:?}", kb.rules_warnings);
    let mut b = kb.board;
    assert_eq!(b.rules.custom.len(), 3);
    let (v33, gnd, sda) = (
        b.net_by_name("+3V3").unwrap(),
        b.net_by_name("GND").unwrap(),
        b.net_by_name("SDA").unwrap(),
    );
    assert_eq!(b.rules.max_clearance_for_net(&b, v33), 500_000);
    assert_eq!(b.rules.min_width_for_net(&b, sda), 300_000);
    assert_eq!(b.rules.min_width_for_net(&b, gnd), 0, "Power class is not constrained");
    let notes = ferroute_board::constraints::resolve(&mut b);
    assert!(notes.iter().any(|n| n.contains("SDA") && n.contains("0.3 mm")), "{notes:?}");
    assert_eq!(b.rules.class_of(&b, sda).track_width, 300_000);
    // Of every two nets a rule keeps apart, one takes its clearance: the power nets do.
    let clearance = |n| b.rules.class_of(&b, n).clearance;
    assert_eq!((clearance(v33), clearance(gnd), clearance(sda)), (400_000, 500_000, 200_000));
    assert!(b.rules.has_custom(ConstraintKind::TrackWidth));
}

#[test]
fn board_without_dru_has_no_custom_rules() {
    let kb = read_board_file(&fixture("demo_2layer.kicad_pcb")).unwrap();
    assert!(kb.board.rules.custom.is_empty());
    assert!(kb.rules_warnings.is_empty());
}

#[test]
fn disallow_rules_places_and_net_ties_are_read() {
    let b = read_board_file(&fixture("place_rules.kicad_pcb")).unwrap().board;
    let rules: Vec<_> = b.rule_keepouts.iter().map(|k| (k.rule.as_str(), k.nets.clone())).collect();
    let only = |n| Some(vec![b.net_by_name(n).unwrap()]);
    assert_eq!(rules, [("no_vias_under_U1", None), ("quiet", only("S1")), ("quiet", only("S2"))]);
    assert!(b.rule_keepouts[1].items.tracks && b.rule_keepouts[1].items.vias);
    assert_eq!(b.areas.len(), 1, "an area that forbids nothing by itself still has a name");
    let tie = &b.part_copper[0];
    assert_eq!((b.footprint(tie.footprint).reference.as_str(), tie.pads.len()), ("NT1", 2));
    assert!(b.zones[tie.zone as usize].fixed);
    assert!(b.footprints.iter().all(|f| f.courtyard_exact));
}

#[test]
fn what_a_disallow_rule_cannot_check_is_said() {
    let r = ferroute_kicad::dru::parse_dru(
        "(version 1)\n(rule a (condition \"A.fromTo('x','y')\") (constraint disallow zone via))\n\
         (rule b (condition \"A.insideCourtyard('A')\") (constraint disallow micro_via))",
    )
    .unwrap();
    assert_eq!(r.disallow.len(), 2);
    let said = r.warnings.join("\n");
    for part in ["fromTo", "disallow zone is not", "insideCourtyard", "disallow micro_via is not"] {
        assert!(said.contains(part), "{part}: {said}");
    }
}
