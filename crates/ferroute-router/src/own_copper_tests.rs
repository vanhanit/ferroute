// SPDX-License-Identifier: AGPL-3.0-only
//! New traces and the copper their net already has.

use crate::topo::tests::random_board;
use crate::{RouterConfig, route};
use ferroute_board::Origin;
use ferroute_drc::quality;
use ferroute_geom::rng::Rng;

/// A board that lost some of its traces is routed again: the new ones may join what is left,
/// but neither run over it nor leave it at a sharp angle.
#[test]
fn new_traces_join_old_copper_squarely() {
    let cfg = RouterConfig::default();
    let (mut sharp, mut open) = (0, 0);
    for seed in 0..12 {
        let board = random_board(seed, 12, 2);
        let mut half = board.clone();
        half.apply(&route(&board, &cfg).expect("first").edit);
        assert!(quality::acute_angles(&half).is_empty(), "seed {seed}: before");
        let mut rng = Rng::new(seed);
        half.tracks.retain(|_| !rng.next_u64().is_multiple_of(3));
        half.tracks.iter_mut().for_each(|t| t.origin = Origin::Existing);
        half.vias.iter_mut().for_each(|v| v.origin = Origin::Existing);
        let was = quality::acute_angles(&half).len();
        let again = route(&half, &cfg).expect("again");
        open += again.failed.len();
        half.apply(&again.edit);
        sharp += quality::acute_angles(&half).len().saturating_sub(was);
    }
    assert_eq!((sharp, open), (0, 0), "(sharp angles, open nets)");
}
