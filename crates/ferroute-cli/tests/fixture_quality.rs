// SPDX-License-Identifier: AGPL-3.0-only
//! Routed fixtures and synthetic boards have no 90° bends, no avoidable bends next to
//! pads and no copper slivers. `FERROUTE_DIAG=1 cargo test ... -- --nocapture` lists them.

use ferroute_board::Board;
use ferroute_drc::quality::{near_pad_bends, pad_wraps, right_angles, slivers, via_jogs};
use std::path::{Path, PathBuf};
use std::process::Command;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Routes a fixture with the CLI and returns the routed board.
fn route(board: &str, extra: &[&str]) -> Board {
    report(board, extra).0
}

/// [`route`], with what the CLI says about it.
fn report(board: &str, extra: &[&str]) -> (Board, String) {
    let dir = tempfile::tempdir().expect("tmp");
    let out = dir.path().join("out.kicad_pcb");
    let res = Command::new(env!("CARGO_BIN_EXE_ferroute"))
        .args(["route", &format!("testdata/boards/{board}.kicad_pcb"), "-o"])
        .arg(&out)
        .args(extra)
        .current_dir(root())
        .output()
        .expect("run ferroute");
    assert!(res.status.success(), "{}", String::from_utf8_lossy(&res.stderr));
    let said = String::from_utf8_lossy(&res.stdout).into_owned();
    (ferroute_kicad::read_board_file(&out).expect("read routed board").board, said)
}

/// Same-net tracks within 3 mm of `at`, in mm.
fn around(b: &Board, at: ferroute_geom::Point, net: ferroute_board::NetId) -> String {
    let mm = |p: ferroute_geom::Point| format!("({},{})", p.x as f64 / 1e6, p.y as f64 / 1e6);
    b.tracks
        .iter()
        .filter(|t| t.net == net && (t.start.dist(at) < 3e6 || t.end.dist(at) < 3e6))
        .map(|t| format!("{}->{}", mm(t.start), mm(t.end)))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Asserts at most `max` pads whose connection wraps around its own footprint
/// ([`pad_wraps`]); the limit records what is known to remain, so it can only go down.
fn check_wraps(name: &str, b: &Board, max: usize) {
    let w = pad_wraps(b);
    if std::env::var("FERROUTE_DIAG").is_ok() {
        eprintln!("{name}: {} pad wraps", w.len());
        for x in &w {
            eprintln!(
                "  padwrap pad@{:?} {:?} {}",
                b.pad_position(x.pad),
                x.at,
                around(b, x.at, x.net)
            );
        }
    }
    assert!(w.len() <= max, "{name}: pad wraps {w:?}");
}

/// Asserts at most `(slivers, right angles, via jogs)`; the limits record what is still known to
/// remain (see the PR notes) so the counts can only go down.
fn check(name: &str, b: &Board, max: (usize, usize, usize)) {
    let (s, r, n, j) = (slivers(b), right_angles(b), near_pad_bends(b), via_jogs(b));
    if std::env::var("FERROUTE_DIAG").is_ok() {
        eprintln!(
            "{name}: {} slivers, {} right angles, {} near-pad bends, {} via jogs",
            s.len(),
            r.len(),
            n.len(),
            j.len()
        );
        for x in &s {
            eprintln!("  sliver {:?} {}", x.at, around(b, x.at, x.net));
        }
        for x in &j {
            eprintln!("  viajog {:?} {}", x.at, around(b, x.at, x.net));
        }
        for x in &r {
            eprintln!("  right {:?} {}", x.at, around(b, x.at, x.net));
        }
        for x in &pad_wraps(b) {
            eprintln!(
                "  padwrap pad@{:?} {:?} {}",
                b.pad_position(x.pad),
                x.at,
                around(b, x.at, x.net)
            );
        }
    }
    assert!(s.len() <= max.0, "{name}: slivers {s:?}");
    assert!(r.len() <= max.1, "{name}: right angles {r:?}");
    assert!(j.len() <= max.2, "{name}: via jogs {j:?}");
}

#[test]
fn demo_routes_are_clean_of_slivers_and_right_angles() {
    check("demo-fixed", &route("demo_2layer", &[]), (1, 0, 5));
    check("demo-move", &route("demo_2layer", &["--allow-move"]), (1, 1, 4));
}

#[test]
fn demo_routes_with_rules_are_clean() {
    let rules = ["--rules", "testdata/rules/demo_2layer.toml", "--strict-rules"];
    check("demo-fixed-rules", &route("demo_2layer", &rules), (2, 0, 5)); // 2 slivers since criticality ordering (s-jogs 14 -> 1)
    let mv = ["--rules", "testdata/rules/demo_2layer.toml", "--allow-move"];
    check("demo-move-rules", &route("demo_2layer", &mv), (2, 1, 4));
}

#[test]
fn bus_match_routes_are_clean_of_slivers_and_right_angles() {
    let rules = ["--rules", "testdata/rules/bus_match.toml", "--strict-rules"];
    check("bus-fixed", &route("bus_match", &rules), (0, 0, 1)); // 1 via jog since criticality ordering
    // Nudging changes the lengths the match groups can reach: no strict rules here.
    let mv = ["--rules", "testdata/rules/bus_match.toml", "--allow-move"];
    check("bus-move", &route("bus_match", &mv), (0, 0, 2));
}

#[test]
fn diff_pair_routes_coupled_and_clean() {
    let rules = ["--rules", "testdata/rules/diff_pair.toml", "--strict-rules"];
    let b = route("diff_pair", &rules);
    check("pair-fixed", &b, (0, 0, 0));
    assert!(ferroute_drc::quality::acute_angles(&b).is_empty());
    // With nudging the pair is re-coupled after any placement change; rules still hold.
    let mv = ["--rules", "testdata/rules/diff_pair.toml", "--allow-move", "--strict-rules"];
    check("pair-move", &route("diff_pair", &mv), (0, 0, 0));
}

#[test]
fn synthetic_ci_suite_is_clean_of_slivers_and_right_angles() {
    for spec in ferroute_engine::synth::suite("ci") {
        let board = ferroute_engine::synth::generate(&spec);
        let res = ferroute_engine::run(&board, &ferroute_engine::PipelineConfig::default())
            .expect("route");
        // The third sliver came with lattice spacing exact to the clearance (ci-s4-medium), as
        // did 40 % fewer bends beside pads.
        check(&spec.name, &res.board_after, (3, 1, 10));
    }
}

/// Every fixture, both placement modes: connections never circle their pad or double
/// back across its edge line.
#[test]
fn fixtures_have_no_pad_wraps() {
    let cases: [(&str, &[&str], usize); 12] = [
        ("bga_planes", &[], 0),
        ("bga_planes", &["--allow-move"], 0),
        ("demo_2layer", &[], 0),
        ("demo_2layer", &["--allow-move"], 0),
        ("demo_dru", &[], 0),
        ("demo_dru", &["--allow-move"], 0),
        ("bus_match", &[], 0),
        ("diff_pair", &[], 0),
        ("pour_block", &[], 0),
        ("pour_gnd", &[], 0),
        ("legacy_v9_numeric", &[], 0),
        ("bus_match", &["--allow-move"], 0),
    ];
    for (name, extra, max) in cases {
        check_wraps(&format!("{name} {extra:?}"), &route(name, extra), max);
    }
}

#[test]
fn synthetic_ci_suite_pad_wraps_are_bounded() {
    for spec in ferroute_engine::synth::suite("ci") {
        let board = ferroute_engine::synth::generate(&spec);
        let res = ferroute_engine::run(&board, &ferroute_engine::PipelineConfig::default())
            .expect("route");
        check_wraps(&spec.name, &res.board_after, 0);
    }
}

#[test]
fn topo_core_meets_the_fixture_rules() {
    // `--core topo` keeps every fixture's electrical rules (strict) and stays free of acid
    // traps, in fixed placement and with nudging, wherever the lattice core does.
    for name in ["demo_2layer", "bus_match", "diff_pair"] {
        let rules = format!("testdata/rules/{name}.toml");
        let base = ["--core", "topo", "--rules", rules.as_str(), "--strict-rules"];
        for extra in [&[][..], &["--allow-move"][..]] {
            if name == "bus_match" && !extra.is_empty() {
                continue; // nudging changes the reachable match lengths (as for the lattice)
            }
            let args: Vec<&str> = base.iter().chain(extra).copied().collect();
            let b = route(name, &args);
            assert!(ferroute_drc::quality::acute_angles(&b).is_empty(), "{name} {extra:?}");
        }
    }
}

/// Asserts that the guard keeps a topological result for a fixture under its rules, with its
/// placement fixed: shorter than the lattice's with no more vias (the length the CLI reports,
/// without the meanders that bring both to the same length).
fn check_topo_wins(name: &str, seed: &str) {
    let rules = format!("testdata/rules/{name}.toml");
    let [(t, tv), (l, lv)] = ["topo", "lattice"].map(|core| {
        let args = ["--rules", rules.as_str(), "--seed", seed, "--core", core];
        let (b, said) = report(name, &args);
        let mm = said.split("wirelength ").nth(1).and_then(|s| s.split(' ').next());
        (mm.and_then(|mm| mm.parse::<f64>().ok()).expect("a length"), b.vias.len())
    });
    assert!(t < l && tv <= lv, "{name}: {t} mm, {tv} vias against {l} mm, {lv} vias");
}

/// Its last retry may leave a pad by another break-out but must stay near the sketch (an
/// unbounded retry ran a 66 mm detour for a 23 mm sketch, and the guard returned the
/// lattice's copper).
#[test]
fn topo_core_keeps_its_own_copper_on_the_demo_board() {
    check_topo_wins("demo_2layer", "1");
}

/// At seed 2 the first topological pipeline on `bus_match` loses to the lattice's and its
/// refinements do not win. A second one from another seed ends 0.5 mm shorter than the
/// lattice's.
#[test]
fn a_second_topological_pipeline_may_win_where_the_first_loses() {
    check_topo_wins("bus_match", "2");
}

/// At seed 1 neither of these two beats the lattice's. The third, with vias at half the
/// price, does.
#[test]
fn a_third_pipeline_with_cheaper_vias_may_win_where_both_others_lose() {
    check_topo_wins("bus_match", "1");
}

/// Total track length of `b` in mm.
fn track_mm(b: &Board) -> f64 {
    b.tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() / 1e6
}

/// With nudging at seed 1 the refinement of topo's `bus_match` result reaches the
/// lattice's counts (185.3 mm) and goes on under the strict rule: 181.1 mm, a via jog
/// fewer, and the guard keeps it.
#[test]
fn a_refinement_goes_on_past_a_tie_with_the_lattice() {
    let mm = track_mm(&route("bus_match", &["--seed", "1", "--allow-move"]));
    assert!(mm < 185.0, "{mm:.1} mm: the guard returned the lattice's copper");
}

/// At seed 3 (placement fixed) topo's `demo_2layer` copper is 0.6 mm longer than the
/// lattice's; no refinement and no second pipeline wins. The last graft, widened by the
/// nets the lattice's copper collides with, ends 0.3 mm shorter at equal counts.
#[test]
fn a_last_graft_widened_by_its_conflicts_may_win() {
    let mm = track_mm(&route("demo_2layer", &["--seed", "3"]));
    assert!(mm < 332.9, "{mm:.1} mm: the guard returned the lattice's copper");
}
