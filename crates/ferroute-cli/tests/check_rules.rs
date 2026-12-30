// SPDX-License-Identifier: AGPL-3.0-only
//! Custom rules that name parts, footprints and pours, and what a check says about the ones it
//! does not understand; courtyards of several rings; copper beside a net tie.

use ferroute_drc::{DrcConfig, ItemRef, ViolationKind as V, check};
use ferroute_kicad::{KicadBoard, ReadOptions, read_board};

/// A 40 mm board of two layers with nets A and B.
fn read(items: &str, rules: &str) -> KicadBoard {
    let src = format!(
        r#"(kicad_pcb (version 20241229) (generator pcbnew) (general (thickness 1.6))
        (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (31 "F.CrtYd" user) (25 "Edge.Cuts" user))
        (net 0 "") (net 1 "A") (net 2 "B") {items}
        (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (width 0.1)))"#
    );
    let dru = (!rules.is_empty()).then(|| format!("(version 1)\n{rules}"));
    read_board(&src, &ReadOptions { dru, clear_rules_only: true, ..ReadOptions::default() })
        .unwrap()
}

/// A part with one 1 mm pad of `net` and square courtyards of 2 mm round `rings`.
fn part(name: &str, at: (i32, i32), net: &str, rings: &[(i32, i32)]) -> String {
    let yard = |(x, y): &(i32, i32)| {
        let (x0, y0, x1, y1) = (x - 1, y - 1, x + 1, y + 1);
        format!(
            r#"(fp_rect (start {x0} {y0}) (end {x1} {y1}) (layer "F.CrtYd") (stroke (width 0.05) (type solid)))"#
        )
    };
    let yards: String = rings.iter().map(yard).collect();
    format!(
        r#"(footprint "Lib:Spot" (layer "F.Cu") (at {} {}) (property "Reference" "{name}") {yards}
        (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net {net})))"#,
        at.0, at.1
    )
}

fn track(from: (f64, f64), to: (f64, f64), net: u8) -> String {
    format!(
        r#"(segment (start {} {}) (end {} {}) (width 0.2) (layer "F.Cu") (net {net}))"#,
        from.0, from.1, to.0, to.1
    )
}

/// Kinds of the violations found.
fn found(kb: &KicadBoard) -> Vec<V> {
    check(&kb.board, &DrcConfig::default()).violations.iter().map(|v| v.kind).collect()
}

#[test]
fn a_rule_about_a_part_spares_that_part_alone() {
    let ring = [(0, 0)];
    let parts = part("J1", (10, 10), r#"1 "A""#, &ring) + &part("U2", (20, 10), r#"1 "A""#, &ring);
    let wire = track((10.0, 10.0), (20.0, 10.0), 1);
    let area = r#"(zone (net 0) (net_name "") (name "card") (layer "F.Cu")
        (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))
        (polygon (pts (xy 5 5) (xy 25 5) (xy 25 15) (xy 5 15))))"#;
    let of = |condition: &str| {
        let rule = format!(
            r#"(rule card (condition "A.insideArea('card') && {condition}") (constraint disallow pad))"#
        );
        let kb = read(&format!("{parts} {wire} {area}"), &rule);
        assert!(kb.unclear_rules.is_empty() && kb.rules_warnings.is_empty());
        let r = check(&kb.board, &DrcConfig::default());
        let name = |v: &ferroute_drc::Violation| match (v.a, v.b) {
            (ItemRef::Pad(p), _) | (_, Some(ItemRef::Pad(p))) => {
                kb.board.footprint(kb.board.pad(p).footprint).reference.clone()
            }
            _ => String::new(),
        };
        r.violations.iter().map(name).collect::<Vec<_>>()
    };
    assert_eq!(of("A.Reference == 'j1'"), ["J1"], "text compares without case");
    assert_eq!(of("A.Reference != 'J1'"), ["U2"], "a track has no reference");
    assert_eq!(of("A.Library_Link == 'Lib:*'"), ["J1", "U2"]);
    assert_eq!(of("A.Library_Link != 'lib:spot'"), [""; 0]);
}

#[test]
fn a_rule_that_is_not_understood_gives_no_verdict() {
    let near = track((5.0, 10.0), (15.0, 10.0), 1) + &track((5.0, 10.6), (15.0, 10.6), 2);
    let wide = |c: &str| {
        read(&near, &format!(r#"(rule wide (condition "{c}") (constraint clearance (min 1mm)))"#))
    };
    let kb = wide("A.Pad_Type == 'x'");
    assert_eq!((found(&kb), kb.unclear_rules.as_slice()), (vec![], &["wide".to_owned()][..]));
    assert_eq!(found(&wide("A.NetName == 'a'")), [V::Clearance]);
}

#[test]
fn a_part_may_stand_between_the_rings_of_a_courtyard() {
    let feet = [(-5, -5), (5, -5), (5, 5), (-5, 5)];
    let of = |at| {
        let parts =
            part("H1", (20, 20), r#"1 "A""#, &feet) + &part("U1", at, r#"2 "B""#, &[(0, 0)]);
        found(&read(&parts, ""))
    };
    assert_eq!(of((20, 24)), []);
    assert_eq!(of((25, 24)), [V::CourtyardOverlap]);
}

#[test]
fn rules_say_how_many_spokes_a_pour_needs() {
    let pour = r#"(zone (net 1) (net_name "A") (name "rail: A") (layer "F.Cu") (connect_pads (clearance 0.2)) (min_thickness 0.2)
        (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.4))
        (polygon (pts (xy 15 15) (xy 25 15) (xy 25 25) (xy 15 25)))
        (filled_polygon (layer "F.Cu") (pts (xy 15 15) (xy 19 15) (xy 19 19.8) (xy 19.6 19.8) (xy 19.6 20.2) (xy 19 20.2) (xy 19 25) (xy 15 25))))"#;
    let of = |rules: &str| found(&read(&(part("U1", (20, 20), r#"1 "A""#, &[]) + pour), rules));
    let least = |n: u8, name: &str| {
        format!(
            r#"(rule s (condition "A.Type == 'Zone' && A.Name == '{name}' || B.Name == '{name}'") (constraint min_resolved_spokes {n}))"#
        )
    };
    assert_eq!(of(""), [V::StarvedThermal], "KiCad asks for two");
    assert_eq!(of(&least(1, "RAIL: *")), []);
    assert_eq!(of(&least(1, "other")), [V::StarvedThermal]);
    let solid = r#"(rule z (condition "A.Reference == 'U1'") (constraint zone_connection solid))"#;
    assert_eq!(of(solid), []);
    let inner = solid.replace("(constraint", "(layer inner) (constraint");
    assert_eq!(of(&inner), [V::StarvedThermal]);
}

#[test]
fn copper_leaves_a_net_tie_from_its_own_pad() {
    let tie = r#"(footprint "Lib:Tie" (layer "F.Cu") (at 20 20) (property "Reference" "NT1") (net_tie_pad_groups "1,2")
        (fp_poly (pts (xy -1 -0.25) (xy 1 -0.25) (xy 1 0.25) (xy -1 0.25)) (stroke (width 0) (type solid)) (fill solid) (layer "F.Cu"))
        (pad "1" smd rect (at -1 0) (size 1 0.5) (layers "F.Cu") (net 1 "A"))
        (pad "2" smd rect (at 1 0) (size 1 0.5) (layers "F.Cu") (net 2 "B")))"#;
    let of = |wires: &str| found(&read(&format!("{tie} {wires}"), ""));
    // Straight up from the pad, and beside its edge.
    assert_eq!(of(&track((19.0, 20.0), (19.0, 15.0), 1)), []);
    // 0.1 mm beside the pad, then beside the bridge between the pads.
    assert_eq!(of(&track((19.0, 15.0), (19.0, 19.55), 1)), []);
    assert_eq!(of(&track((20.1, 15.0), (20.1, 19.55), 1)), [V::Clearance]);
}
