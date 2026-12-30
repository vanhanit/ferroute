// SPDX-License-Identifier: AGPL-3.0-only
//! `ferroute check`: judging a board without routing it.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn ferroute(args: &[&str]) -> (Output, String) {
    let o = Command::new(env!("CARGO_BIN_EXE_ferroute"))
        .args(args)
        .current_dir(root())
        .output()
        .expect("run ferroute");
    let text = String::from_utf8_lossy(&o.stdout).into_owned();
    (o, text)
}

const DEMO: &str = "testdata/boards/demo_2layer.kicad_pcb";

#[test]
fn check_reads_only_and_reports_as_text_json_and_svg() {
    let dir = tempfile::tempdir().expect("tmp");
    let (json, svg) = (dir.path().join("c.json"), dir.path().join("c.svg"));
    let before = std::fs::read(root().join(DEMO)).expect("fixture");
    let (o, text) = ferroute(&[
        "check",
        DEMO,
        "--rules",
        "testdata/rules/demo_2layer.toml",
        "--json",
        json.to_str().expect("utf-8"),
        "--svg",
        svg.to_str().expect("utf-8"),
    ]);
    assert_eq!(o.status.code(), Some(0), "{text}");
    assert!(text.contains("[unrouted]"), "the fixture is not routed: {text}");
    assert_eq!(std::fs::read(root().join(DEMO)).expect("fixture"), before);
    let v: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&json).expect("json")).expect("valid");
    let listed = v["findings"].as_array().expect("findings").len() as u64;
    let sum = ["errors", "warnings", "notes"].iter().map(|k| v[k].as_u64().expect("count"));
    assert_eq!(listed, sum.sum::<u64>());
    assert!(std::fs::read_to_string(&svg).expect("svg").starts_with("<"));
}

#[test]
fn check_fails_only_on_the_group_asked_for() {
    // An unrouted board breaks no rule, but its open connections are a warning.
    let code = |on: &str| ferroute(&["check", DEMO, "--fail-on", on]).0.status.code();
    assert_eq!((code("never"), code("error"), code("warning")), (Some(0), Some(0), Some(1)));
}

#[test]
fn quality_defects_are_listed_with_their_places() {
    let dir = tempfile::tempdir().expect("tmp");
    let json = dir.path().join("c.json");
    let board = "testdata/boards/pour_gnd.kicad_pcb";
    let (_, text) = ferroute(&["check", board, "--json", json.to_str().expect("utf-8")]);
    let line = text.lines().find(|l| l.starts_with("  loose-end: ")).expect("two given ends");
    assert!(line.contains(" on F.Cu at (") || line.contains(" on B.Cu at ("), "{line}");
    let v: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&json).expect("json")).expect("valid");
    let places = v["quality_places"].as_array().expect("places");
    let ends = places.iter().filter(|p| p["kind"] == "loose-end");
    assert_eq!(ends.count() as u64, v["quality"]["loose_ends"].as_u64().expect("count"));
    assert!(places.iter().all(|p| p["x_mm"].is_f64() && p["net"].is_string()));
}
