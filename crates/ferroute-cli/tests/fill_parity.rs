// SPDX-License-Identifier: AGPL-3.0-only
//! Generated pour fills vs the fills KiCad stored in the fixtures.

use ferroute_board::BoardEdit;
use ferroute_drc::fill::fill_zones;
use ferroute_drc::{DrcConfig, Severity, check};
use ferroute_geom::boolean::{Region, regions_of};
use std::collections::BTreeSet;
use std::path::Path;

fn area(polys: &[ferroute_geom::Polygon]) -> (i128, usize) {
    let r = regions_of(polys);
    (r.iter().map(Region::area2).sum(), r.len())
}

fn errors(b: &ferroute_board::Board) -> BTreeSet<String> {
    check(b, &DrcConfig::default())
        .violations
        .iter()
        .filter(|v| v.severity == Severity::Error)
        .map(|v| format!("{:?} {:?} {:?}", v.kind, v.a, v.b))
        .collect()
}

#[test]
fn generated_fills_match_the_stored_fills_of_every_fixture() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/boards");
    let mut names: Vec<_> = std::fs::read_dir(&dir)
        .expect("fixtures")
        .map(|e| e.expect("entry").path())
        .filter(|p| p.extension().is_some_and(|e| e == "kicad_pcb"))
        .collect();
    names.sort();
    let mut table = Vec::new();
    let mut bad = Vec::new();
    for path in names {
        let kb = ferroute_kicad::read_board_file(&path).expect("read");
        let board = kb.board;
        if board.zones.iter().all(|z| z.is_unfilled() || z.fixed) {
            continue;
        }
        let name = path.file_stem().unwrap().to_string_lossy().into_owned();
        let mut r = fill_zones(&board);
        // Hand-made fixtures have planes without any same-net copper on their layer: the
        // island policy then (correctly) drops the whole fill, which KiCad's stored fill
        // does not show. Compare the geometry of such layers with islands kept.
        let mut kept = board.clone();
        for z in &mut kept.zones {
            z.islands = ferroute_board::IslandRemoval::Never;
        }
        let relaxed = fill_zones(&kept);
        let mut note = vec![String::new(); r.fills.len()];
        for (i, (zi, fills)) in r.fills.iter_mut().enumerate() {
            let alt = relaxed.fills.iter().find(|(z, _)| z == zi).expect("zone");
            for (f, g) in fills.iter_mut().zip(&alt.1) {
                if f.polys.is_empty() && !g.polys.is_empty() {
                    f.polys.clone_from(&g.polys);
                    note[i] = " [islands kept: no same-net copper on the layer]".into();
                }
            }
        }
        let mut after = board.clone();
        after.apply(&BoardEdit { zone_fills: r.fills.clone(), ..BoardEdit::default() });
        for (i, (zi, fills)) in r.fills.iter().enumerate() {
            let zone = &board.zones[*zi as usize];
            for (old, new) in zone.fills.iter().zip(fills) {
                let ((a0, n0), (a1, n1)) = (area(&old.polys), area(&new.polys));
                let ratio = if a0 == 0 { 1.0 } else { a1 as f64 / a0 as f64 };
                table.push(format!(
                    "{name} zone {zi} layer {}: area {:.2} -> {:.2} mm2 ({:+.2} %), islands {n0} -> {n1}{}",
                    old.layer.0,
                    a0 as f64 / 2e12,
                    a1 as f64 / 2e12,
                    (ratio - 1.0) * 100.0,
                    note[i]
                ));
                if (ratio - 1.0).abs() > 0.05 || n0.abs_diff(n1) > 1 {
                    bad.push(format!("{name} zone {zi}: area ratio {ratio}, islands {n0} vs {n1}"));
                }
            }
        }
        let (before, now) = (errors(&board), errors(&after));
        let introduced: Vec<_> = now.difference(&before).collect();
        if !introduced.is_empty() {
            bad.push(format!("{name}: introduced {introduced:#?}"));
        }
    }
    eprintln!("{}", table.join("\n"));
    assert!(bad.is_empty(), "{bad:#?}");
}
