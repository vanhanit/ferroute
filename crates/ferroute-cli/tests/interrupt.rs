// SPDX-License-Identifier: AGPL-3.0-only
//! `timeout 10m ferroute route …` must leave a board behind, and a waiting user a sign of life.
#![cfg(unix)]

use std::io::{BufRead, BufReader, Read};
use std::path::Path;
use std::process::{Command, Stdio};

#[test]
fn an_interrupted_run_writes_the_best_board_so_far() {
    let dir = tempfile::tempdir().expect("tempdir");
    let out = dir.path().join("out.kicad_pcb");
    let board =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/boards/demo_2layer.kicad_pcb");
    let mut run = Command::new(env!("CARGO_BIN_EXE_ferroute"))
        .args(["route", "--allow-move", "--allow-incomplete", "-o"])
        .args([&out, &board])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn");
    let mut err = BufReader::new(run.stderr.take().expect("stderr"));
    let mut first = String::new();
    err.read_line(&mut first).expect("first line");
    assert!(first.contains("connections open"), "progress from the start: {first}");
    let pid = run.id().to_string();
    assert!(Command::new("kill").args(["-TERM", &pid]).status().expect("kill").success());
    let mut rest = String::new();
    err.read_to_string(&mut rest).expect("stderr");
    assert!(rest.contains("stopping: writing the best board so far"), "{rest}");
    let done = run.wait_with_output().expect("wait");
    let text = String::from_utf8_lossy(&done.stdout);
    assert!(done.status.success(), "{:?}: {text}", done.status);
    assert!(text.contains("stopped early"), "{text}");
    assert!(std::fs::read_to_string(&out).expect("board").contains("(segment"));
}
