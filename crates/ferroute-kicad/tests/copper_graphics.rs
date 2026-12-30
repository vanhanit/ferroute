// SPDX-License-Identifier: AGPL-3.0-only
//! Copper graphics (`gr_*`/`fp_*` on copper layers) are read as fixed zones (supersets).
#![allow(clippy::disallowed_methods)] // tests compare against std (INV-DET-3)
mod common;

use common::{load, mm};
use ferroute_board::{LayerId, NetId, Zone};
use ferroute_geom::{Hull, Point, Polygon};
use ferroute_kicad::{KicadBoard, ReadOptions, read_board, write_new_board};

const LAYERS: &str = r#"(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))"#;
const RECT: &str = r#"(gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (width 0.1))"#;

fn board(extra: &str) -> String {
    format!(
        "(kicad_pcb (version 20211014) (generator pcbnew) (general (thickness 1.6)) (paper \"A4\") {LAYERS} (net 0 \"\") (net 1 \"GND\") {extra} {RECT})"
    )
}

fn read(extra: &str) -> KicadBoard {
    read_board(&board(extra), &ReadOptions::default()).unwrap()
}

#[test]
fn a_mask_opening_admits_only_the_nets_it_already_lays_bare() {
    let opening = |x: f64, layer: &str| {
        format!(
            "(gr_rect (start {x} 10) (end {} 14) (layer \"{layer}\") (width 0) (fill solid))",
            x + 4.0
        )
    };
    let gnd = "(segment (start 12 5) (end 12 20) (width 0.3) (layer \"F.Cu\") (net 1))";
    let more = "(net 2 \"A\")";
    let src = format!("{more} {gnd} {} {}", opening(10.0, "F.Mask"), opening(20.0, "B.Mask"));
    let b = read(&src).board;
    let (g, a) = (b.net_by_name("GND").unwrap(), b.net_by_name("A").unwrap());
    let at = |x: f64| Hull::disk(pt(x, 12.0), mm(0.1));
    let (front, back) = (LayerId(0), LayerId(1));
    assert!(!b.bars_track(g, front, &at(11.0)) && b.bars_track(a, front, &at(11.0)));
    assert!(!b.bars_track(a, back, &at(11.0)), "the other side stays covered");
    assert!(b.bars_track(g, back, &at(21.0)), "nothing may lie in an empty opening");
    assert!(b.bars_via(a, b.all_layers(), &at(21.0)) && !b.bars_track(a, back, &at(30.0)));

    let off =
        r#"{"board":{"design_settings":{"rule_severities":{"solder_mask_bridge":"ignore"}}}}"#;
    let opts = ReadOptions { project_json: Some(off.into()), ..ReadOptions::default() };
    assert!(read_board(&board(&src), &opts).unwrap().board.rule_keepouts.is_empty());
}

fn covers(z: &Zone, layer: u8, p: Point) -> bool {
    z.fill_polys().any(|(l, poly)| l == LayerId(layer) && poly.contains(p))
}

fn pt(x: f64, y: f64) -> Point {
    Point::new(mm(x), mm(y))
}

#[test]
fn a_filled_poly_is_a_fixed_zone_of_its_net_and_layer() {
    let kb = read(
        r#"(gr_poly (pts (xy 10 10) (xy 20 10) (xy 20 20) (xy 10 20)) (layer "B.Cu") (width 0.2) (fill solid) (net 1))"#,
    );
    let b = &kb.board;
    assert_eq!(b.zones.len(), 1);
    let z = &b.zones[0];
    assert!(z.fixed && !z.yields);
    assert_eq!(z.net, b.net_by_name("GND").unwrap());
    assert!(covers(z, 1, pt(15.0, 15.0)));
    assert!(!covers(z, 0, pt(15.0, 15.0)), "other layer");
    // The outline stroke extends the copper by half the width.
    assert!(covers(z, 1, pt(9.95, 15.0)));
    assert!(!covers(z, 1, pt(9.5, 15.0)));
}

#[test]
fn a_filled_poly_joins_the_pads_it_touches_and_is_one_shape() {
    let pads = |id: u8, x: u8| {
        format!(
            r#"(footprint "p{id}" (layer "B.Cu") (at {x} 15) (fp_text reference "R{id}" (at 0 0) (layer "B.SilkS"))
               (pad "1" smd rect (at 0 0) (size 1 1) (layers "B.Cu") (net 1 "GND") (zone_connect 0)))"#
        )
    };
    let area = r#"(gr_poly (pts (xy 10 10) (xy 20 10) (xy 20 20) (xy 10 20)) (layer "B.Cu") (width 0) (fill solid) (net 1))"#;
    let kb = read(&format!("{} {} {area}", pads(1, 11), pads(2, 19)));
    assert_eq!(kb.board.zones[0].fill_polys().count(), 1);
    for p in kb.board.pad_ids() {
        assert!(
            kb.board.zones[0].joins_pad(&kb.board, p, ferroute_board::LayerId(0)),
            "a pad's pour setting has no say"
        );
    }
}

#[test]
fn no_net_graphic_has_net_none_and_unfilled_rect_is_only_a_stroke() {
    let kb = read(
        r#"(gr_rect (start 10 10) (end 20 20) (layer "F.Cu") (stroke (width 0.5) (type solid)) (fill none))"#,
    );
    let z = &kb.board.zones[0];
    assert_eq!(z.net, NetId::NONE);
    assert!(!covers(z, 0, pt(15.0, 15.0)), "interior is empty");
    assert!(covers(z, 0, pt(10.0, 15.0)));
    assert!(covers(z, 0, pt(10.2, 15.0)));
}

#[test]
fn circles_are_circumscribed() {
    let kb = read(
        r#"(gr_circle (center 20 20) (end 25 20) (layer "F.Cu") (width 0.2) (fill yes) (net 1))"#,
    );
    let z = &kb.board.zones[0];
    for deg in (0..360).step_by(7) {
        let a = f64::from(deg).to_radians();
        let p = pt(20.0 + 5.1 * a.cos(), 20.0 + 5.1 * a.sin());
        assert!(covers(z, 0, p), "angle {deg}");
    }
    assert!(!covers(z, 0, pt(20.0 + 5.5, 20.0)));
    // Unfilled: a ring.
    let kb = read(
        r#"(gr_circle (center 20 20) (end 25 20) (layer "F.Cu") (stroke (width 0.2) (type solid)) (fill none))"#,
    );
    let z = &kb.board.zones[0];
    assert!(!covers(z, 0, pt(20.0, 20.0)));
    assert!(covers(z, 0, pt(25.0, 20.0)));
    assert!(covers(z, 0, pt(20.0, 25.05)));
}

#[test]
fn lines_and_arcs_are_stroked_capsules() {
    let kb = read(
        r#"(gr_line (start 5 5) (end 15 5) (layer "F.Cu") (width 1))
           (gr_arc (start 20 10) (mid 25 15) (end 20 20) (layer "F.Cu") (width 1))"#,
    );
    assert_eq!(kb.board.zones.len(), 2);
    assert!(covers(&kb.board.zones[0], 0, pt(10.0, 5.45)));
    assert!(covers(&kb.board.zones[0], 0, pt(15.4, 5.0)));
    assert!(!covers(&kb.board.zones[0], 0, pt(10.0, 5.6)));
    // Arc centre (20, 15), radius 5: every point of the true arc is covered.
    let z = &kb.board.zones[1];
    for k in 0..=40 {
        let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 40.0;
        assert!(covers(z, 0, pt(20.0 + 5.0 * a.cos(), 15.0 + 5.0 * a.sin())), "k={k}");
    }
    assert!(!covers(z, 0, pt(20.0, 15.0)));
}

#[test]
fn curves_are_covered_by_their_control_hull() {
    let kb = read(
        r#"(gr_curve (pts (xy 5 30) (xy 10 20) (xy 20 40) (xy 30 30)) (layer "B.Cu") (width 0.2))"#,
    );
    let z = &kb.board.zones[0];
    for k in 0..=20 {
        let t = f64::from(k) / 20.0;
        let u = 1.0 - t;
        let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
        let xs = [5.0, 10.0, 20.0, 30.0];
        let ys = [30.0, 20.0, 40.0, 30.0];
        let x: f64 = xs.iter().zip(w).map(|(a, b)| a * b).sum();
        let y: f64 = ys.iter().zip(w).map(|(a, b)| a * b).sum();
        assert!(covers(z, 1, pt(x, y)), "t={t}");
    }
}

#[test]
fn text_and_text_boxes_are_bounding_boxes() {
    let kb = read(
        r#"(gr_text "LOGO" (at 20 20 90) (layer "B.Cu") (effects (font (size 2 2) (thickness 0.3))))
           (gr_text "hidden" (at 5 5) (layer "F.Cu") (effects (font (size 1 1)) hide))
           (gr_text "silk" (at 30 30) (layer "F.SilkS") (effects (font (size 1 1))))
           (gr_text_box "BOX" (start 25 5) (end 35 9) (layer "F.Cu") (stroke (width 0.2) (type solid)))"#,
    );
    let b = &kb.board;
    assert_eq!(b.zones.len(), 2, "hidden and non-copper text are skipped");
    let t = &b.zones[0];
    // 4 glyphs of width 2 rotated by 90 degrees: tall, not wide.
    assert!(covers(t, 1, pt(20.0, 20.0)));
    assert!(covers(t, 1, pt(20.0, 23.5)));
    assert!(covers(t, 1, pt(20.0, 16.5)));
    assert!(!covers(t, 1, pt(23.5, 20.0)));
    assert!(covers(&b.zones[1], 0, pt(30.0, 7.0)));
}

#[test]
fn footprint_copper_graphics_are_read_at_the_footprint_placement() {
    let kb = read(
        r#"(footprint "X:Y" (layer "F.Cu") (at 20 20 90) (property "Reference" "U1")
             (fp_rect (start -2 -1) (end 2 1) (layer "F.Cu") (width 0.1) (fill solid))
             (fp_line (start 0 -5) (end 0 5) (layer "F.SilkS") (width 0.1))
             (fp_rect (start -3 -3) (end 3 3) (layer "F.CrtYd") (width 0.05)))"#,
    );
    let b = &kb.board;
    assert_eq!(b.zones.len(), 1);
    let z = &b.zones[0];
    assert!(z.fixed && z.net == NetId::NONE);
    // Rotated by 90 degrees: 2 x 4 mm becomes 4 mm tall.
    assert!(covers(z, 0, pt(20.0, 21.9)));
    assert!(!covers(z, 0, pt(21.5, 20.0)));
    assert!(
        kb.warnings.iter().any(|w| w.contains("copper graphic inside U1")),
        "{:?}",
        kb.warnings
    );
}

#[test]
fn edge_cuts_and_non_copper_graphics_are_unaffected() {
    let kb = read(
        r#"(gr_poly (pts (xy 10 10) (xy 20 10) (xy 20 20)) (layer "F.SilkS") (width 0.1) (fill solid))
           (gr_line (start 1 1) (end 9 9) (layer "Edge.Cuts") (width 0.1))"#,
    );
    assert!(kb.board.zones.is_empty());
    let outline: &Polygon = &kb.board.outline.outer;
    assert!(outline.contains(pt(20.0, 20.0)));
}

#[test]
fn copper_graphics_do_not_disturb_edits_and_are_never_written() {
    let src = std::fs::read_to_string(common::fixture("demo_2layer.kicad_pcb")).unwrap();
    let logo = r#"  (gr_poly (pts (xy 100 100) (xy 105 100) (xy 105 105)) (layer "B.Cu") (width 0.1) (fill yes) (net "GND") (uuid "00000000-0000-4000-8000-000000000001"))
"#;
    let at = src.rfind(')').unwrap();
    let with_logo = format!("{}{}{}", &src[..at], logo, &src[at..]);
    let kb = read_board(&with_logo, &ReadOptions::default()).unwrap();
    let plain = load("demo_2layer.kicad_pcb");
    assert_eq!(kb.board.zones.len(), plain.board.zones.len() + 1);
    assert!(kb.board.zones.last().unwrap().fixed);
    // Zones of the file keep their positions; the fixed one is appended.
    assert!(kb.board.zones[..plain.board.zones.len()].iter().all(|z| !z.fixed));
    // From-scratch writer: no node for the graphic (it would be double-written).
    let out = write_new_board(&kb.board, 1);
    let again = read_board(&out, &ReadOptions::default()).unwrap();
    assert_eq!(again.board.zones.len(), plain.board.zones.len());
}

#[test]
fn zone_fill_edits_leave_graphic_nodes_byte_identical() {
    use ferroute_board::{BoardEdit, ZoneFill};
    let extra = r#"(gr_poly (pts (xy 10 10) (xy 20 10) (xy 20 20)) (layer "B.Cu") (width 0.1) (fill yes) (net 1))
  (zone (net 1) (net_name "GND") (layer "F.Cu") (uuid "aaaa") (min_thickness 0.2)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5))
    (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9) (xy 1 9)))
    (filled_polygon (layer "F.Cu") (pts (xy 1 1) (xy 9 1) (xy 9 9) (xy 1 9))))
  (gr_circle (center 30 30) (end 32 30) (layer "F.Cu") (width 0.2) (fill yes))"#;
    let mut kb = read(extra);
    assert_eq!(kb.board.zones.len(), 3);
    assert!(!kb.board.zones[0].fixed && kb.board.zones[1].fixed && kb.board.zones[2].fixed);
    let before = kb.doc.to_kicad_string();
    let tri = Polygon::new(vec![pt(2.0, 2.0), pt(3.5, 2.0), pt(2.0, 3.0)]);
    let edit = BoardEdit {
        zone_fills: vec![(0, vec![ZoneFill { layer: LayerId(0), polys: vec![tri] }])],
        ..BoardEdit::default()
    };
    kb.doc.apply_edit(&kb.board, &edit, 1).unwrap();
    let after = kb.doc.to_kicad_string();
    assert_ne!(before, after);
    for node in ["(gr_poly", "(gr_circle"] {
        let cut = |s: &str| s[s.find(node).unwrap()..].lines().next().unwrap().to_owned();
        assert_eq!(cut(&before), cut(&after));
    }
}
