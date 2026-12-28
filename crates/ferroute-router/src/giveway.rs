// SPDX-License-Identifier: AGPL-3.0-only
//! Which nets give up their routes when a negotiation ends with nets still in conflict.
//!
//! Two nets in conflict cannot both stay, so the nets that give way are a vertex cover of
//! the conflict graph. The greedy one takes the net with the most conflicts per connection
//! it would lose, again and again; going through the nets by priority alone takes several
//! nets away because of one that crosses them all.

use std::cmp::Reverse;
use std::collections::BTreeSet;

/// What the choice depends on, per net.
#[derive(Clone, Copy, Debug)]
pub struct Claim {
    /// Critical nets give way only to each other.
    pub critical: bool,
    /// Connections the net has routed.
    pub routed: usize,
}

/// The nets that give way, in the order they were picked. `clashes[j]` lists the nets that
/// `j` is in conflict with (symmetric), `last` the nets by falling readiness to give way,
/// which decides between equals.
#[must_use]
pub fn cover(clashes: &[BTreeSet<usize>], claims: &[Claim], last: &[usize]) -> Vec<usize> {
    let mut left: Vec<usize> = clashes.iter().map(BTreeSet::len).collect();
    let mut place = vec![0; clashes.len()];
    for (k, &j) in last.iter().enumerate() {
        place[j] = k;
    }
    let mut open: BTreeSet<usize> = (0..clashes.len()).filter(|&j| left[j] > 0).collect();
    let mut out = Vec::new();
    // An ordinary net in conflict with a critical one goes in any case.
    let rank: Vec<u8> = (0..clashes.len())
        .map(|j| match claims[j].critical {
            true => 0,
            false => 1 + u8::from(clashes[j].iter().any(|&o| claims[o].critical)),
        })
        .collect();
    let worse = |left: &[usize], a: usize, b: usize| {
        let per = |x: usize, y: usize| left[x] as u128 * claims[y].routed.max(1) as u128;
        (rank[a], per(a, b), Reverse(place[a])).cmp(&(rank[b], per(b, a), Reverse(place[b])))
    };
    while let Some(j) = open.iter().copied().max_by(|&a, &b| worse(&left, a, b)) {
        open.remove(&j);
        out.push(j);
        for &o in clashes[j].iter().filter(|o| open.contains(o)).collect::<Vec<_>>() {
            left[o] -= 1;
            if left[o] == 0 {
                open.remove(&o);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn graph(n: usize, edges: &[(usize, usize)]) -> Vec<BTreeSet<usize>> {
        let mut g = vec![BTreeSet::new(); n];
        for &(a, b) in edges.iter().filter(|(a, b)| a != b) {
            g[a].insert(b);
            g[b].insert(a);
        }
        g
    }

    fn plain(routed: &[usize]) -> Vec<Claim> {
        routed.iter().map(|&routed| Claim { critical: false, routed }).collect()
    }

    #[test]
    fn the_net_that_crosses_all_others_gives_way() {
        let g = graph(5, &[(4, 0), (4, 1), (4, 2), (4, 3)]);
        assert_eq!(cover(&g, &plain(&[1; 5]), &[0, 1, 2, 3, 4]), [4]);
    }

    #[test]
    fn a_net_with_many_connections_counts_for_more() {
        let g = graph(3, &[(2, 0), (2, 1)]);
        assert_eq!(cover(&g, &plain(&[1, 1, 9]), &[0, 1, 2]), [0, 1]);
    }

    #[test]
    fn critical_nets_give_way_only_to_each_other() {
        let g = graph(4, &[(3, 0), (3, 1), (3, 2)]);
        let mut c = plain(&[1; 4]);
        c[3].critical = true;
        assert_eq!(cover(&g, &c, &[0, 1, 2, 3]), [0, 1, 2]);
        c[0].critical = true;
        assert_eq!(cover(&g, &c, &[0, 1, 2, 3]), [1, 2, 0]);
    }

    #[test]
    fn who_must_make_room_for_a_critical_net_goes_first() {
        let g = graph(3, &[(0, 1), (1, 2)]);
        let mut c = plain(&[1, 9, 1]);
        c[0].critical = true;
        assert_eq!(cover(&g, &c, &[2, 1, 0]), [1]);
    }

    proptest! {
        #[test]
        fn nothing_in_conflict_is_left(
            edges in proptest::collection::vec((0usize..12, 0usize..12), 0..40),
            critical in proptest::collection::vec(any::<bool>(), 12),
        ) {
            let g = graph(12, &edges);
            let claims: Vec<Claim> =
                critical.iter().map(|&critical| Claim { critical, routed: 1 }).collect();
            let gone: BTreeSet<usize> =
                cover(&g, &claims, &(0..12).collect::<Vec<_>>()).into_iter().collect();
            prop_assert!(edges.iter().all(|(a, b)| a == b || gone.contains(a) || gone.contains(b)));
        }
    }
}
