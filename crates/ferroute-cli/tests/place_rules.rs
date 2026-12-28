// SPDX-License-Identifier: AGPL-3.0-only
//! Rules about places (`place_rules.kicad_dru`): courtyard and area conditions, `disallow`
//! and net ties. The expected verdicts are those of KiCad 10.0.8's own DRC.

use ferroute_board::{Board, LayerId, LayerSet, Origin, Track, Via, ViaKind};
use ferroute_drc::{DrcConfig, check};
use ferroute_geom::Point;
use std::path::{Path, PathBuf};
use std::process::Command;

fn fixture() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/boards/place_rules.kicad_pcb")
}

fn load(p: &Path) -> Board {
    let kb = ferroute_kicad::read_board_file(p).unwrap();
    assert!(kb.rules_warnings.is_empty(), "{:?}", kb.rules_warnings);
    kb.board
}

fn at(x: f64, y: f64) -> Point {
    let nm = ferroute_geom::units::mm_to_nm;
    Point::new(nm(x), nm(y))
}

/// Tracks `(x0, y0, x1, y1, width)` in mm of `net` on `layer`.
fn track(b: &mut Board, net: &str, layer: u8, [x0, y0, x1, y1, w]: [f64; 5]) {
    let net = b.net_by_name(net).unwrap();
    b.tracks.push(Track {
        start: at(x0, y0),
        end: at(x1, y1),
        width: ferroute_geom::units::mm_to_nm(w),
        layer: LayerId(layer),
        net,
        locked: false,
        origin: Origin::Existing,
    });
}

fn clean(b: &Board) -> bool {
    check(b, &DrcConfig::default()).violations.is_empty()
}

#[test]
fn tracks_get_kicads_verdict() {
    let cases: &[(&str, bool, &str, u8, [f64; 5])] = &[
        ("only vias are barred under U1", true, "S3", 0, [118.0, 112.0, 122.0, 112.0, 0.2]),
        ("S1 crosses the quiet area", false, "S1", 1, [127.0, 108.0, 132.0, 108.0, 0.2]),
        ("S3 may cross it", true, "S3", 1, [127.0, 108.0, 132.0, 108.0, 0.2]),
        ("S1 runs along its edge", true, "S1", 0, [127.0, 102.9, 132.0, 102.9, 0.2]),
        ("GND leaves the tie sideways", true, "GND", 0, [121.5, 125.0, 121.5, 123.0, 0.2]),
        ("GND leaves the tie away", true, "GND", 0, [121.5, 125.0, 119.0, 125.0, 0.2]),
        ("GND runs into the tie", false, "GND", 0, [121.5, 125.0, 122.0, 125.0, 0.2]),
        ("S3 passes too near the tie", false, "S3", 0, [121.0, 124.6, 123.0, 124.6, 0.2]),
        ("0.15 mm from U2.2, inside U2", true, "S1", 0, [109.55, 124.0, 109.55, 126.0, 0.25]),
        ("0.08 mm from U2.2, inside U2", false, "S1", 0, [109.62, 124.0, 109.62, 126.0, 0.25]),
    ];
    for &(what, legal, net, layer, seg) in cases {
        let mut b = load(&fixture());
        assert!(clean(&b));
        track(&mut b, net, layer, seg);
        assert_eq!(clean(&b), legal, "{what}");
    }
    // The finer spacing ends with the courtyard.
    let mut b = load(&fixture());
    track(&mut b, "S1", 0, [109.55, 124.0, 109.55, 127.0, 0.25]);
    track(&mut b, "S2", 0, [109.85, 125.1, 109.85, 127.0, 0.15]);
    assert!(!clean(&b));
}

#[test]
fn vias_get_kicads_verdict() {
    for (net, x, y, legal) in [
        ("S3", 120.0, 112.0, false),
        ("S3", 126.301, 115.0, true),
        // Beside its own pad of the net tie: the hole keeps 0.25 mm from the tie's copper.
        ("GND", 121.15, 125.0, false),
        ("GND", 121.05, 125.0, true),
    ] {
        let mut b = load(&fixture());
        let net = b.net_by_name(net).unwrap();
        b.vias.push(Via {
            pos: at(x, y),
            diameter: 600_000,
            drill: 300_000,
            layers: LayerSet(b.all_layers().0),
            net,
            kind: ViaKind::Through,
            locked: false,
            origin: Origin::Existing,
            rings: ferroute_board::Rings::Every,
        });
        assert_eq!(clean(&b), legal, "via at ({x}, {y})");
    }
}

#[test]
fn both_cores_route_the_board_by_its_place_rules() {
    let dir = tempfile::tempdir().unwrap();
    for core in ["lattice", "topo"] {
        let out = dir.path().join(format!("{core}.kicad_pcb"));
        let run = Command::new(env!("CARGO_BIN_EXE_ferroute"))
            .args(["route", fixture().to_str().unwrap(), "--core", core, "-o"])
            .arg(&out)
            .output()
            .unwrap();
        let text = String::from_utf8_lossy(&run.stdout).into_owned();
        assert!(run.status.success() && text.contains("completion 100.0%"), "{core}: {text}");
        let b = load(&out);
        assert!(clean(&b), "{core}");
        let u1 = b.footprints.iter().find(|f| f.reference == "U1").unwrap().courtyard();
        assert!(b.vias.iter().all(|v| !u1.hull_violates(&v.hull(), 1)), "{core}: via under U1");
    }
}
