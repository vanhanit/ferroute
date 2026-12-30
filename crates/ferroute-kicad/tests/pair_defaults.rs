// SPDX-License-Identifier: AGPL-3.0-only
//! Net-class `diff_pair_*` values from `.kicad_pro` feed the auto-pair discovery.

use ferroute_board::autopair::resolve_auto_pairs;
use ferroute_kicad::project::{read_project_rules, write_project_json};
use ferroute_kicad::{ReadOptions, read_board};

const BOARD: &str = r#"(kicad_pcb (version 20240108) (generator pcbnew) (general (thickness 1.6)) (paper "A4")
 (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
 (net 0 "") (net 1 "USB_D+") (net 2 "USB_D-")
 (footprint "L:X" (layer "F.Cu") (at 5 5)
  (fp_text reference "J1" (at 0 0) (layer "F.SilkS"))
  (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "USB_D+"))
  (pad "2" smd rect (at 2 0) (size 1 1) (layers "F.Cu") (net 2 "USB_D-"))
  (pad "3" smd rect (at 0 2) (size 1 1) (layers "F.Cu") (net 1 "USB_D+"))
  (pad "4" smd rect (at 2 2) (size 1 1) (layers "F.Cu") (net 2 "USB_D-")))
 (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (width 0.1)))"#;

const PRO: &str = r#"{ "net_settings": {
  "classes": [
    {"name": "Default", "clearance": 0.1, "track_width": 0.2, "diff_pair_gap": 0.0},
    {"name": "USB", "diff_pair_width": 0.3, "diff_pair_gap": 0.15},
    {"name": "Other", "diff_pair_via_gap": 0.4}
  ],
  "netclass_assignments": {"USB_D+": "USB", "USB_D-": "USB"}
}}"#;

fn board(pro: Option<&str>, dru: Option<&str>) -> ferroute_board::Board {
    let opts = ReadOptions {
        project_json: pro.map(str::to_owned),
        dru: dru.map(str::to_owned),
        ..ReadOptions::default()
    };
    read_board(BOARD, &opts).unwrap().board
}

#[test]
fn netclass_pair_values_are_read_with_default_inheritance() {
    let b = board(Some(PRO), None);
    let by = |name: &str| b.policy.class_pairs.iter().find(|c| c.class == name).unwrap();
    assert_eq!((by("USB").width, by("USB").gap), (Some(300_000), Some(150_000)));
    // Default has gap 0 = unset and no width; "Other" only sets a via gap.
    assert!(b.policy.class_pairs.iter().all(|c| c.class != "Default"));
    assert_eq!(
        (by("Other").width, by("Other").gap, by("Other").via_gap),
        (None, None, Some(400_000))
    );
}

#[test]
fn auto_pair_uses_netclass_width_and_gap_floored_at_clearance() {
    let mut b = board(Some(PRO), None);
    let notes = resolve_auto_pairs(&mut b);
    assert_eq!(b.auto_pairs.len(), 1);
    let d = &b.auto_pairs[0];
    // Class gap 0.15 mm is below the 0.1 clearance? No: 0.15 >= 0.1, so it stands.
    assert_eq!((d.width, d.gap), (Some(300_000), 150_000));
    assert!(notes[0].contains("netclass diff_pair_gap"), "{notes:?}");
}

#[test]
fn dru_diff_pair_gap_is_the_fallback_and_default_is_reported() {
    let pro = r#"{ "net_settings": { "classes": [{"name": "Default", "clearance": 0.1}] } }"#;
    let dru = "(version 1)(rule pair (condition \"A.NetName == 'USB_D+'\") (constraint diff_pair_gap (min 0.22)))";
    let mut b = board(Some(pro), Some(dru));
    let notes = resolve_auto_pairs(&mut b);
    assert_eq!(b.auto_pairs[0].gap, 220_000, "{notes:?}");
    assert!(notes[0].contains(".kicad_dru diff_pair_gap"), "{notes:?}");
    let mut b = board(Some(pro), None);
    let notes = resolve_auto_pairs(&mut b);
    assert_eq!((b.auto_pairs[0].width, b.auto_pairs[0].gap), (None, 100_000));
    assert!(notes[0].contains("default gap = clearance"), "{notes:?}");
}

#[test]
fn project_writer_round_trips_pair_values() {
    let b = board(Some(PRO), None);
    let json = write_project_json(&b);
    let mut again = board(None, None);
    read_project_rules(&json, &mut again).unwrap();
    let usb = |b: &ferroute_board::Board| {
        b.policy.class_pairs.iter().find(|c| c.class == "USB").cloned().unwrap()
    };
    assert_eq!(usb(&again), usb(&b));
}

/// Each case as KiCad 10 judges two parallel tracks of the pair.
#[test]
fn a_class_gap_narrower_than_its_clearance_holds_within_the_pair() {
    let class = |name: &str, (clearance, gap): (f64, f64)| {
        format!(r#"{{"name": "{name}", "clearance": {clearance}, "diff_pair_gap": {gap}}}"#)
    };
    let between = |a, b, min: f64, dru: Option<&str>| {
        let pro = format!(
            r#"{{"board": {{"design_settings": {{"rules": {{"min_clearance": {min}}}}}}},
                "net_settings": {{"classes": [{}, {}, {}],
                "netclass_assignments": {{"USB_D+": "A", "USB_D-": "B"}}}}}}"#,
            class("Default", (0.2, 0.25)),
            class("A", a),
            class("B", b)
        );
        let b = board(Some(&pro), dru);
        let (p, n) = (b.net_by_name("USB_D+").unwrap(), b.net_by_name("USB_D-").unwrap());
        assert!(b.clearance_between(p, p) >= 200_000, "only between the two");
        let ctx = |net| ferroute_board::custom::ItemCtx {
            net: Some(net),
            ..ferroute_board::custom::ItemCtx::UNKNOWN
        };
        let ruled = b.rules.clearance_for(&b, &ctx(p), &ctx(n));
        assert!(dru.is_some() || ruled == b.clearance_between(p, n));
        ruled
    };
    assert_eq!(between((0.2, 0.15), (0.2, 0.15), 0.0, None), 150_000);
    assert_eq!(between((0.2, 0.15), (0.3, 0.35), 0.0, None), 150_000);
    assert_eq!(between((0.2, 0.25), (0.2, 0.15), 0.0, None), 150_000);
    assert_eq!(between((0.2, 0.15), (0.3, 0.18), 0.0, None), 180_000);
    assert_eq!(between((0.2, 0.25), (0.3, 0.35), 0.0, None), 300_000);
    assert_eq!(between((0.2, 0.15), (0.2, 0.15), 0.18, None), 180_000);
    let rule = "(version 1)(rule a (constraint clearance (min 0.19mm)))";
    assert_eq!(between((0.2, 0.15), (0.2, 0.15), 0.0, Some(rule)), 190_000);
}
