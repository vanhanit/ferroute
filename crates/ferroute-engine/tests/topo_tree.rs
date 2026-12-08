// SPDX-License-Identifier: AGPL-3.0-only
//! A topological branch that joins its net's tree may end at a free side of a pad the tree
//! already reaches, not only on the tree's copper.

use ferroute_engine::synth;
use ferroute_geom::Point;
use ferroute_router::topo::TopoConfig;
use ferroute_router::{Core, RouterConfig, route};

/// On `bus_match` the GND pads of R1 and R2 sit 5 mm apart in one column. The sketch joins
/// R2 to the tree by a T onto the wire that reaches R1 from the header; realised that way
/// the branch ran between R1's pads into a right angle. Relaxation ends it on R1-2's free
/// lower side instead: one straight vertical track from pad centre to pad centre.
#[test]
fn a_branch_joins_its_tree_at_a_free_pad_side() {
    let board = synth::bus_match();
    // The topological copper itself, not the better of it and a lattice pass.
    let topo = TopoConfig { best_of: false, ..TopoConfig::default() };
    let cfg = RouterConfig { core: Core::Topo, topo, ..RouterConfig::default() };
    let out = route(&board, &cfg).expect("route");
    assert!(out.failed.is_empty(), "{:?}", out.failed);
    let gnd = board.net_by_name("GND").expect("GND");
    let (r1, r2) = (Point::new(22_800_000, 5_000_000), Point::new(22_800_000, 10_000_000));
    let straight =
        out.edit.new_tracks.iter().any(|t| {
            t.net == gnd && [t.start, t.end].contains(&r1) && [t.start, t.end].contains(&r2)
        });
    let gnd_tracks: Vec<_> =
        out.edit.new_tracks.iter().filter(|t| t.net == gnd).map(|t| (t.start, t.end)).collect();
    assert!(straight, "R1-2 and R2-2 not joined by one straight track: {gnd_tracks:?}");
}
