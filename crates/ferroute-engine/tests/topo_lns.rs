// SPDX-License-Identifier: AGPL-3.0-only
//! The topological core's copper goes through the same neighbourhood re-routes (LNS) as
//! the lattice's.

use ferroute_engine::synth;
use ferroute_router::lns::{LnsConfig, measure};
use ferroute_router::topo::TopoConfig;
use ferroute_router::{Core, RouterConfig, route};

/// On `bus_match` the sketch sends GND through a via hop beside R3 and round the header
/// J1; re-routing GND together with its neighbours shortens it with fewer vias.
#[test]
fn topological_copper_is_improved_by_neighbourhood_reroutes() {
    let board = synth::bus_match();
    // The topological copper itself, not the better of it and a lattice pass.
    let topo = TopoConfig { best_of: false, ..TopoConfig::default() };
    let with = RouterConfig { core: Core::Topo, topo, ..RouterConfig::default() };
    let without =
        RouterConfig { lns: LnsConfig { rounds: 0, ..LnsConfig::default() }, ..with.clone() };
    let (a, b) = (route(&board, &without).expect("route"), route(&board, &with).expect("route"));
    let (ma, mb) = (measure(&board, &a.edit, &a.failed), measure(&board, &b.edit, &b.failed));
    assert!(b.stats.lns_accepted > 0, "no neighbourhood accepted: {ma:?}");
    assert!(mb.improves_on(&ma), "{ma:?} -> {mb:?}");
}
