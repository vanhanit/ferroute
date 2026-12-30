// SPDX-License-Identifier: AGPL-3.0-only
//! Copper zones (pours): stored fills are parsed, keep-out zones stay keep-outs.
mod common;

use common::mm;
use ferroute_board::{LayerId, LayerSet, PadConnection as P};
use ferroute_kicad::{KicadBoard, ReadOptions, read_board};

const LAYERS: &str = r#"(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))"#;
const RECT: &str = r#"(gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (width 0.1))"#;

fn read(extra: &str) -> KicadBoard {
    let src = format!(
        "(kicad_pcb (version 20211014) (generator pcbnew) (general (thickness 1.6)) (paper \"A4\") {LAYERS} (net 0 \"\") (net 1 \"N1\") {extra} {RECT})"
    );
    read_board(&src, &ReadOptions::default()).unwrap()
}

const ZONE_FILLED: &str = r#"(zone (net 1) (net_name "N1") (layers "F.Cu" "B.Cu") (priority 2)
    (connect_pads no (clearance 0.3)) (min_thickness 0.2)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5))
    (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9) (xy 1 9)))
    (filled_polygon (layer "F.Cu") (pts (xy 1 1) (xy 9 1) (xy 9 5) (xy 5 5) (xy 5 9) (xy 1 9)))
    (filled_polygon (layer "B.Cu") (island) (pts (xy 2 2) (xy 3 2) (xy 3 3))))"#;

#[test]
fn zone_fills_are_parsed() {
    let kb = read(ZONE_FILLED);
    let b = &kb.board;
    assert!(kb.warnings.iter().all(|w| !w.contains("ignored")), "{:?}", kb.warnings);
    assert_eq!(b.zones.len(), 1);
    let z = &b.zones[0];
    assert_eq!(z.net, b.net_by_name("N1").unwrap());
    assert_eq!(z.layers, LayerSet::span(LayerId(0), LayerId(1)));
    assert_eq!((z.priority, z.clearance, z.min_thickness), (2, mm(0.3), mm(0.2)));
    assert_eq!(z.pad_connection, P::None);
    assert!(!z.is_unfilled());
    assert_eq!(z.fills.len(), 2);
    assert_eq!(z.fills[0].layer, LayerId(0));
    assert_eq!(z.fills[0].polys[0].pts.len(), 6);
    assert_eq!(z.fills[1].layer, LayerId(1));
    assert!(b.keepouts.is_empty());
}

#[test]
fn zone_pad_connection_modes_and_kicad10_net_names() {
    let mode = |m: &str| {
        let z = format!(
            r#"(zone (net 1) (net_name "N1") (layer "F.Cu") (connect_pads {m} (clearance 0.2)) (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9))))"#
        );
        read(&z).board.zones[0].pad_connection
    };
    assert_eq!(mode("yes"), P::Solid);
    assert_eq!(mode("thru_hole_only"), P::ThruHoleOnly);
    assert_eq!(mode("no"), P::None);
    let z = read(
        r#"(zone (net 1) (layer "F.Cu") (connect_pads (clearance 0.2)) (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9))))"#,
    );
    assert_eq!(z.board.zones[0].pad_connection, P::ThermalRelief);
    let src = format!(
        r#"(kicad_pcb (version 20251028) (generator pcbnew) (general (thickness 1.6)) (paper "A4") {LAYERS} (zone (net "GND") (layer "F.Cu") (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9)))) {RECT})"#
    );
    let kb = read_board(&src, &ReadOptions::default()).unwrap();
    assert_eq!(kb.board.nets[kb.board.zones[0].net.idx()].name, "GND");
}

#[test]
fn keepout_zones_stay_keepouts() {
    let kb = read(
        r#"(zone (net 0) (net_name "") (layer "F.Cu") (keepout (tracks not_allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))
            (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9) (xy 1 9))))"#,
    );
    assert_eq!(kb.board.keepouts.len(), 1);
    assert!(kb.board.zones.is_empty());
}

#[test]
fn zones_do_not_change_untouched_output() {
    let kb = read(ZONE_FILLED);
    let text = kb.doc.to_kicad_string();
    assert!(text.contains("filled_polygon"));
    let again = read_board(&text, &ReadOptions::default()).unwrap();
    assert_eq!(again.doc.to_kicad_string(), text);
}

#[test]
fn zone_connect_and_thermal_overrides_are_parsed() {
    let fp = r#"(footprint "X:Y" (layer "F.Cu") (at 5 5) (zone_connect 3) (thermal_width 0.4) (thermal_gap 0.3)
        (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "N1") (zone_connect 2) (thermal_bridge_width 0.25) (thermal_gap 0.2))
        (pad "2" smd rect (at 2 0) (size 1 1) (layers "F.Cu") (net 1 "N1")))"#;
    let zone = r#"(zone (net 1) (net_name "N1") (layer "F.Cu") (connect_pads (clearance 0.2)) (min_thickness 0.2)
        (fill yes (thermal_gap 0.6) (thermal_bridge_width 0.7)) (polygon (pts (xy 1 1) (xy 9 1) (xy 9 9))))"#;
    let b = read(&format!("{fp} {zone}")).board;
    let (p1, p2) = (&b.pads[0], &b.pads[1]);
    assert_eq!(p1.zone_connect, Some(P::Solid));
    assert_eq!((p1.thermal_gap, p1.thermal_bridge_width), (Some(mm(0.2)), Some(mm(0.25))));
    assert_eq!(p2.zone_connect, None);
    let f = &b.footprints[0];
    assert_eq!(f.zone_connect, Some(P::ThruHoleOnly));
    assert_eq!((f.thermal_gap, f.thermal_bridge_width), (Some(mm(0.3)), Some(mm(0.4))));
    let z = &b.zones[0];
    assert_eq!((z.thermal_gap, z.thermal_bridge_width), (mm(0.6), mm(0.7)));
    // Resolution: pad > footprint > zone.
    let t1 = z.thermal_for(&b, ferroute_board::PadId(0), ferroute_board::LayerId(0));
    let t2 = z.thermal_for(&b, ferroute_board::PadId(1), ferroute_board::LayerId(0));
    assert_eq!((t1.connection, t1.gap, t1.bridge_width), (P::Solid, mm(0.2), mm(0.25)));
    assert_eq!((t2.connection, t2.gap, t2.bridge_width), (P::Solid, mm(0.3), mm(0.4)));
}

#[test]
fn further_polygons_inside_the_outline_are_cutouts() {
    let z = read(
        r#"(zone (net 1) (net_name "N1") (layer "F.Cu") (connect_pads (clearance 0.2))
    (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))
    (polygon (pts (xy 5 5) (xy 9 5) (xy 9 9) (xy 5 9))))"#,
    );
    let zone = &z.board.zones[0];
    assert_eq!(zone.outline.pts.len(), 4);
    assert_eq!(zone.cutouts.len(), 1);
    assert_eq!(zone.cutouts[0].pts[0], ferroute_geom::Point::new(mm(5.0), mm(5.0)));
}

#[test]
fn a_no_pour_rule_area_is_kept_as_a_keepout() {
    let z = read(
        r#"(zone (net 0) (net_name "") (layer "F.Cu") (hatch edge 0.5)
    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))
    (polygon (pts (xy 2 2) (xy 6 2) (xy 6 6) (xy 2 6))))"#,
    );
    let k = &z.board.keepouts;
    assert_eq!(k.len(), 1);
    assert!(k[0].no_pours && !k[0].no_tracks && !k[0].no_vias);
}

/// KiCad: the pad's own clearance, else the footprint's; a pad's 0 means none at all.
#[test]
fn pads_know_the_clearance_they_ask_for_by_themselves() {
    let pad = |own: &str| {
        format!(r#"(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "N1") {own})"#)
    };
    let part = |own: &str, pads: &str| {
        format!(r#"(footprint "X:Y" (layer "F.Cu") (at 5 5) {own} {pads})"#)
    };
    let own = |own, p: &str| read(&part(own, &pad(p))).board.pads[0].clearance;
    assert_eq!(own("", ""), None);
    assert_eq!(own("", "(clearance 0.6)"), Some(mm(0.6)));
    assert_eq!(own("(clearance 0.4)", ""), Some(mm(0.4)));
    assert_eq!(own("(clearance 0.4)", "(clearance 0.6)"), Some(mm(0.6)));
    assert_eq!(own("(clearance 0.4)", "(clearance 0)"), None);
}

/// A stepped courtyard drawn as loose lines, as KiCad's IC footprints have it: the notch at
/// its corner is outside.
#[test]
fn a_stepped_courtyard_keeps_its_shape() {
    let ring = [(-2, -1), (2, -1), (2, 1), (1, 1), (1, 2), (-2, 2)];
    let line = |i: usize| {
        let ((a, b), (c, d)) = (ring[i], ring[(i + 1) % ring.len()]);
        format!(r#"(fp_line (start {a} {b}) (end {c} {d}) (layer "F.CrtYd"))"#)
    };
    let part = |order: &[usize]| {
        let lines: String = order.iter().map(|&i| line(i)).collect();
        read(&format!(r#"(footprint "X:Y" (layer "F.Cu") (at 5 5) {lines})"#)).board
    };
    let b = part(&[3, 0, 5, 2, 4, 1]);
    let f = &b.footprints[0];
    let inside = |x: f64, y: f64| {
        f.courtyard().contains(ferroute_geom::Point::new(mm(5.0 + x), mm(5.0 + y)))
    };
    assert!(f.courtyard_exact && f.courtyard_local.pts.len() == 6);
    assert_eq!((inside(0.5, 1.5), inside(1.5, 1.5), inside(1.5, 0.5)), (true, false, true));
    // KiCad closes gaps of up to 0.02 mm; here the last line overshoots its corner.
    let gap = |mm: &str| {
        let lines: String = [0, 1, 2, 3, 4].iter().map(|&i| line(i)).collect();
        let last = format!(r#"(fp_line (start -2 2) (end -2 {mm}) (layer "F.CrtYd"))"#);
        read(&format!(r#"(footprint "X:Y" (layer "F.Cu") (at 5 5) {lines}{last})"#)).board
    };
    for (end, closes) in [("-1.02", true), ("-0.98", true), ("-1.021", false), ("-0.979", false)] {
        let f = &gap(end).footprints[0];
        assert_eq!(f.courtyard_exact, closes, "{end}");
        assert_eq!(f.courtyard_local.pts.len(), if closes { 6 } else { 5 }, "{end}");
    }
    // An outline that does not close is not known: its hull stands in for it.
    let b = part(&[0, 1, 2, 3, 4]);
    assert!(!b.footprints[0].courtyard_exact);
}
