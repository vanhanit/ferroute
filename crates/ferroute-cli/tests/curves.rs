// SPDX-License-Identifier: AGPL-3.0-only
//! `--curves`: bends become arcs, and nothing else gets worse.

use ferroute_drc::{DrcConfig, check, rules::check_constraints};
use std::path::{Path, PathBuf};
use std::process::Command;

fn route(name: &str, dir: &Path, more: &[&str]) -> ferroute_board::Board {
    let board = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join(format!("../../testdata/boards/{name}.kicad_pcb"));
    let out: PathBuf = dir.join(format!("{name}{}.kicad_pcb", more.len()));
    let run = Command::new(env!("CARGO_BIN_EXE_ferroute"))
        .args(["route", board.to_str().unwrap(), "--core", "lattice", "--ripup-all", "-o"])
        .arg(&out)
        .args(more)
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&run.stdout).into_owned();
    assert!(run.status.success() && text.contains("completion 100.0%"), "{name}: {text}");
    assert_eq!(more.is_empty(), !text.contains("bends are curves"), "{name}: {text}");
    ferroute_kicad::read_board_file(&out).unwrap().board
}

#[test]
fn bends_become_curves_on_request() {
    let dir = tempfile::tempdir().unwrap();
    let rules = dir.path().join("rules.toml");
    std::fs::write(&rules, "[routing]\ncurves_mm = 2.0\n").unwrap();
    for (name, least) in [("diff_pair", 12), ("pour_gnd", 2), ("demo_dru", 25)] {
        let plain = route(name, dir.path(), &[]);
        let short = ["--curves"];
        let by_rule = ["--rules", rules.to_str().unwrap()];
        for more in [&short[..], &by_rule[..]] {
            let b = route(name, dir.path(), more);
            assert!(b.arcs.len() >= plain.arcs.len() + least, "{name}: {}", b.arcs.len());
            assert!(check(&b, &DrcConfig::default()).violations.is_empty(), "{name}");
            assert!(check_constraints(&b).len() <= check_constraints(&plain).len(), "{name}");
            assert_eq!(b.vias.len(), plain.vias.len(), "{name}");
            let widest = b.arcs.iter().filter_map(|a| a.geom().circle()).map(|c| c.r);
            let limit = if more == short { 5.01e6 } else { 2.01e6 };
            assert!(widest.fold(0.0, f64::max) < limit, "{name}");
        }
    }
}
