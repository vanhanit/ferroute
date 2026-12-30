// SPDX-License-Identifier: AGPL-3.0-only
//! Automatic differential-pair discovery by net name.
//!
//! Conventions, tried in this order (a net claimed by an earlier one is not reused):
//! `X+`/`X-`, `X_P`/`X_N`, `X_DP`/`X_DN`, `XP`/`XN`. A pair needs a non-empty common
//! stem and both nets with at least two pads. Pairs already covered by an explicit
//! `[[pair]]` ([`Board::diff_pairs`]) are left alone; discovered pairs go to
//! [`Board::auto_pairs`] so nothing changes until a consumer opts in. `[routing]
//! auto_pairs = false` switches discovery off.
//!
//! Width and gap, first match wins: the KiCad netclass `diff_pair_width` / `diff_pair_gap`
//! of the two nets (the larger when they differ), then a `.kicad_dru` `diff_pair_gap`, then
//! the default (net-class clearance, no width), which is reported as such. The gap is
//! never below the clearance between the two ([`Board::clearance_between`]) or a `.kicad_dru` `diff_pair_gap`.

use crate::custom::Severity;
use crate::pairs::DiffPair;
use crate::policy::LoopRule;
use crate::{Board, NetId};
use ferroute_geom::Coord;
use ferroute_geom::units::nm_to_mm;

/// `(positive, negative)` suffix conventions, in precedence order.
const CONVENTIONS: [(&str, &str); 4] = [("+", "-"), ("_P", "_N"), ("_DP", "_DN"), ("P", "N")];

/// A name-based pair candidate.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct PairCandidate {
    pub p: NetId,
    pub n: NetId,
}

/// Every same-stem `(positive, negative)` net pair by name alone, in positive-net order.
#[must_use]
pub fn pair_candidates(board: &Board) -> Vec<PairCandidate> {
    let mut claimed = vec![false; board.nets.len()];
    let mut out = Vec::new();
    for (sp, sn) in CONVENTIONS {
        for i in 1..board.nets.len() {
            if claimed[i] {
                continue;
            }
            let Some(stem) = board.nets[i].name.strip_suffix(sp).filter(|s| !s.is_empty()) else {
                continue;
            };
            let Some(j) = board.net_by_name(&format!("{stem}{sn}")) else { continue };
            if claimed[j.idx()] {
                continue;
            }
            claimed[i] = true;
            claimed[j.idx()] = true;
            out.push(PairCandidate { p: NetId(u32::try_from(i).unwrap_or(u32::MAX)), n: j });
        }
    }
    out.sort_unstable_by_key(|c| c.p);
    out
}

/// Explicit pairs followed by auto-discovered ones.
pub fn all_pairs(board: &Board) -> impl Iterator<Item = &DiffPair> {
    board.diff_pairs.iter().chain(board.auto_pairs.iter())
}

/// Where a pair's width/gap came from.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Source {
    Netclass,
    Dru,
    Default,
}

fn class_pair_rules(board: &Board, net: NetId) -> Option<&crate::policy::ClassPairRules> {
    let name = board.rules.class_of(board, net).name.as_str();
    let find = |n: &str| board.policy.class_pairs.iter().find(|c| c.class == n);
    find(name).or_else(|| name.rsplit_once('/').and_then(|(base, _)| find(base)))
}

/// As in KiCad, a class whose `diff_pair_gap` is narrower than its clearance lets the two
/// halves of a pair (by KiCad's naming) that close together, whatever the other half's
/// class asks for. With two such classes KiCad takes the one it reads last; here the wider
/// gap counts. Fills [`crate::DesignRules::pair_gaps`].
pub fn admit_narrow_pair_gaps(board: &mut Board) {
    let gap = |n: NetId| {
        let clearance = board.rules.class_of(board, n).clearance;
        class_pair_rules(board, n)?.gap.filter(|&g| g > 0 && g < clearance)
    };
    let mut gaps = vec![None; board.nets.len()];
    if board.policy.class_pairs.iter().any(|c| c.gap.is_some()) {
        for (i, net) in board.nets.iter().enumerate().skip(1) {
            let me = NetId(u32::try_from(i).unwrap_or(u32::MAX));
            let other =
                crate::custom::dp_base_name(&net.name).and_then(|(_, o)| board.net_by_name(&o));
            gaps[i] = other.and_then(|o| Some((o, gap(me).max(gap(o))?)));
        }
    }
    board.rules.pair_gaps = if gaps.iter().any(Option::is_some) { gaps } else { Vec::new() };
}

fn pair_defaults(board: &Board, p: NetId, n: NetId) -> (Option<Coord>, Coord, Source) {
    let clearance = board.clearance_between(p, n);
    let (cp, cn) = (class_pair_rules(board, p), class_pair_rules(board, n));
    let width = cp.and_then(|c| c.width).max(cn.and_then(|c| c.width));
    let class_gap = cp.and_then(|c| c.gap).max(cn.and_then(|c| c.gap)).filter(|&g| g > 0);
    let dru = board
        .rules
        .diff_pair_gap_for_net(board, p)
        .max(board.rules.diff_pair_gap_for_net(board, n));
    let (base, source) = match (class_gap, dru) {
        (Some(g), _) => (g, Source::Netclass),
        (None, d) if d > 0 => (d, Source::Dru),
        _ => (clearance, Source::Default),
    };
    (width.filter(|&w| w > 0), base.max(dru).max(clearance), source)
}

/// Discovers pairs by name and stores them in `board.auto_pairs` (replacing earlier
/// results; idempotent). Returns one note per pair. Empty when `auto_pairs` is off.
pub fn resolve_auto_pairs(board: &mut Board) -> Vec<String> {
    board.auto_pairs.clear();
    if !board.policy.auto_pairs {
        return Vec::new();
    }
    let counts = crate::policy::pad_counts(board);
    let (mut found, mut notes) = (Vec::new(), Vec::new());
    for c in pair_candidates(board) {
        if board.diff_pairs.iter().any(|d| d.contains(c.p) || d.contains(c.n)) {
            continue;
        }
        if counts[c.p.idx()] < 2 || counts[c.n.idx()] < 2 {
            continue;
        }
        // A real pair runs between the same parts (D_P to R1 and D_N to R2 share a name
        // stem but are no pair).
        if !same_parts(board, c.p, c.n) {
            continue;
        }
        let known = board.policy.loops.iter().any(|l| l.partner(c.p) == Some(c.n));
        if known || is_sense_pair(board, c) {
            if !known {
                notes.push(kelvin_note(board, c));
                board.policy.loops.push(LoopRule::between(c.p, c.n));
            }
            continue;
        }
        let (width, gap, _) = pair_defaults(board, c.p, c.n);
        let skew_max = tighter(
            board.rules.diff_pair_skew_for_net(board, c.p),
            board.rules.diff_pair_skew_for_net(board, c.n),
        );
        let uncoupled = board.rules.uncoupled_limit(board, c.p, c.n);
        found.push(DiffPair {
            p: c.p,
            n: c.n,
            gap,
            width,
            max_uncoupled: uncoupled.map(|(max, _)| max),
            skew_max,
            route_uncoupled: uncoupled.is_some_and(|(_, s)| s != Severity::Error),
            zdiff_mohm: None,
        });
    }
    board.auto_pairs = found;
    notes.extend(auto_pair_notes(board));
    notes
}

/// Whether the names say that the pair senses a voltage (a shunt's Kelvin lines): slow and
/// apart from any impedance, it only must enclose little area.
fn is_sense_pair(board: &Board, c: PairCandidate) -> bool {
    let up = board.nets[c.p.idx()].name.to_ascii_uppercase();
    let base = up.rsplit('/').next().unwrap_or("");
    base.split(|c: char| !c.is_ascii_alphanumeric()).any(|t| {
        ["SNS", "SENSE", "SEN", "ISNS", "ISENSE", "VSNS", "VSENSE", "SHUNT", "KELVIN"].contains(&t)
    })
}

fn kelvin_note(board: &Board, c: PairCandidate) -> String {
    let name = |n: NetId| board.nets[n.idx()].name.as_str();
    format!(
        "{} and {}: taken as the Kelvin pair of a sensor or shunt: judged by the area of its loop, not \
         as a differential pair (`[[pair]] kind` says otherwise)",
        name(c.p),
        name(c.n)
    )
}

/// The smaller of two optional limits (`None` = unlimited).
pub(crate) fn tighter(a: Option<Coord>, b: Option<Coord>) -> Option<Coord> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (x, y) => x.or(y),
    }
}

/// Whether `p` and `n` run between the same parts: pads on exactly the same footprints,
/// or on at least two shared ones (driver and receiver) with each half's own extra parts
/// two-terminal terminations, as many on one half as on the other (e.g. a series or
/// termination resistor per half).
fn same_parts(board: &Board, p: NetId, n: NetId) -> bool {
    let (fp, fn_) = (footprints_of(board, p), footprints_of(board, n));
    if fp == fn_ {
        return true;
    }
    let two_terminal =
        |f: &crate::FootprintId| board.pads.iter().filter(|q| q.footprint == *f).count() <= 2;
    let only_p: Vec<_> = fp.difference(&fn_).collect();
    let only_n: Vec<_> = fn_.difference(&fp).collect();
    fp.intersection(&fn_).count() >= 2
        && only_p.len() == only_n.len()
        && only_p.iter().chain(&only_n).all(|f| two_terminal(f))
}

/// The footprints that carry pads of `net` (sorted, deduplicated).
fn footprints_of(board: &Board, net: NetId) -> std::collections::BTreeSet<crate::FootprintId> {
    board.pads.iter().filter(|p| p.net == net).map(|p| p.footprint).collect()
}

/// One note per auto-discovered pair (name, width, gap and their source).
#[must_use]
pub fn auto_pair_notes(board: &Board) -> Vec<String> {
    board
        .auto_pairs
        .iter()
        .map(|d| {
            let (_, _, src) = pair_defaults(board, d.p, d.n);
            let how = match src {
                Source::Netclass => "netclass diff_pair_gap",
                Source::Dru => ".kicad_dru diff_pair_gap",
                Source::Default => "default gap = clearance (no netclass or .kicad_dru pair gap)",
            };
            let w =
                d.width.map_or_else(|| "net widths".to_owned(), |w| format!("{} mm", nm_to_mm(w)));
            format!("auto pair {}: width {w}, gap {} mm ({how})", d.name(board), nm_to_mm(d.gap))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::{BoardBuilder, mm};
    use crate::policy::ClassPairRules;
    use ferroute_geom::Point;

    /// Board whose nets `names` each have one pad on connector JA and one on JB (a `1:`
    /// prefix gives a single-pad net on JA only), so same-stem nets share their parts.
    fn board(names: &[&str]) -> Board {
        let mut b = BoardBuilder::new(mm(60), mm(40), 2);
        let mut a = Vec::new();
        let mut z = Vec::new();
        for n in names {
            let (name, second) = n.strip_prefix("1:").map_or((*n, true), |r| (r, false));
            let net = b.net(name);
            a.push(net);
            z.push(if second { net } else { NetId::NONE });
        }
        b.header("JA", Point::new(mm(5), mm(5)), 0.0, &a);
        b.header("JB", Point::new(mm(40), mm(5)), 0.0, &z);
        b.build()
    }

    #[test]
    fn the_sense_lines_of_a_shunt_are_no_differential_pair() {
        let mut b = board(&["/line_A/SNS_P", "/line_A/SNS_N", "ISENSE+", "ISENSE-", "D+", "D-"]);
        let notes = resolve_auto_pairs(&mut b);
        assert_eq!(b.auto_pairs.iter().map(|p| p.name(&b)).collect::<Vec<_>>(), ["D+/D-"]);
        assert_eq!(b.policy.loops.len(), 2);
        assert!(notes[0].starts_with("/line_A/SNS_P and /line_A/SNS_N: "), "{}", notes[0]);
        // Known loops are not added again.
        resolve_auto_pairs(&mut b);
        assert_eq!(b.policy.loops.len(), 2);
    }

    #[test]
    fn all_four_conventions_are_found_in_order() {
        let mut b =
            board(&["ETH+", "ETH-", "USB_P", "USB_N", "LVDS_DP", "LVDS_DN", "RXP", "RXN", "SIG"]);
        let notes = resolve_auto_pairs(&mut b);
        let names: Vec<String> = b.auto_pairs.iter().map(|p| p.name(&b)).collect();
        assert_eq!(names, ["ETH+/ETH-", "USB_P/USB_N", "LVDS_DP/LVDS_DN", "RXP/RXN"]);
        assert_eq!(notes.len(), 4);
        assert!(notes[0].contains("default gap = clearance"), "{}", notes[0]);
    }

    #[test]
    fn single_pad_members_unmatched_stems_and_explicit_pairs_are_skipped() {
        let mut b = board(&["A+", "1:A-", "B+", "C+", "C-"]);
        // C+ / C- already paired explicitly; A- has a single pad; B- does not exist.
        let (c1, c2) = (b.net_by_name("C+").unwrap(), b.net_by_name("C-").unwrap());
        let explicit = DiffPair {
            p: c1,
            n: c2,
            gap: 1,
            width: None,
            max_uncoupled: None,
            skew_max: None,
            route_uncoupled: false,
            zdiff_mohm: None,
        };
        b.diff_pairs.push(explicit);
        resolve_auto_pairs(&mut b);
        assert!(b.auto_pairs.is_empty());
    }

    #[test]
    fn disabled_by_policy_and_idempotent() {
        let mut b = board(&["X+", "X-"]);
        resolve_auto_pairs(&mut b);
        resolve_auto_pairs(&mut b);
        assert_eq!(b.auto_pairs.len(), 1);
        b.policy.auto_pairs = false;
        assert!(resolve_auto_pairs(&mut b).is_empty());
        assert!(b.auto_pairs.is_empty());
    }

    #[test]
    fn netclass_pair_rules_win_over_dru_and_default() {
        let mut b = board(&["X+", "X-"]);
        b.policy.class_pairs.push(ClassPairRules {
            class: "Default".into(),
            width: Some(110_000),
            gap: Some(250_000),
            via_gap: None,
        });
        let notes = resolve_auto_pairs(&mut b);
        let d = &b.auto_pairs[0];
        assert_eq!((d.width, d.gap), (Some(110_000), 250_000));
        assert!(notes[0].contains("netclass diff_pair_gap"), "{}", notes[0]);
        assert_eq!(all_pairs(&b).count(), 1);
    }

    #[test]
    fn gap_is_never_below_clearance() {
        let mut b = board(&["X+", "X-"]);
        let clr = b.rules.classes[0].clearance;
        b.policy.class_pairs.push(ClassPairRules {
            class: "Default".into(),
            width: None,
            gap: Some(clr / 2),
            via_gap: None,
        });
        resolve_auto_pairs(&mut b);
        assert_eq!(b.auto_pairs[0].gap, clr);
    }

    #[test]
    fn candidates_ignore_pad_counts() {
        let b = board(&["1:Q+", "1:Q-"]);
        assert_eq!(pair_candidates(&b).len(), 1);
    }

    #[test]
    fn same_stem_nets_to_different_parts_are_not_paired() {
        use crate::builder::{BoardBuilder, mm, pt10};
        let mut b = BoardBuilder::new(mm(45), mm(25), 2);
        let p = b.net("D_P");
        let n = b.net("D_N");
        b.header("J1", pt10(40, 80), 0.0, &[p, n]);
        b.smd2("R1", pt10(400, 80), 0.0, p, NetId::NONE);
        b.smd2("R2", pt10(250, 105), 0.0, n, NetId::NONE);
        let mut board = b.build();
        resolve_auto_pairs(&mut board);
        assert!(board.auto_pairs.is_empty(), "{:?}", board.auto_pairs);
        // Same parts on both halves: paired.
        let mut b = BoardBuilder::new(mm(45), mm(25), 2);
        let p = b.net("D_P");
        let n = b.net("D_N");
        b.header("J1", pt10(40, 80), 0.0, &[p, n]);
        b.header("J2", pt10(400, 80), 0.0, &[p, n]);
        let mut board = b.build();
        resolve_auto_pairs(&mut board);
        assert_eq!(board.auto_pairs.len(), 1);
    }

    #[test]
    fn halves_with_their_own_terminations_are_paired() {
        use crate::builder::{BoardBuilder, mm, pt10};
        // PHY → connector, each half with its own termination resistor to a centre tap.
        let mut b = BoardBuilder::new(mm(45), mm(25), 2);
        let p = b.net("TD+");
        let n = b.net("TD-");
        let ct = b.net("CT");
        b.header("U1", pt10(40, 80), 0.0, &[p, n]);
        b.header("J1", pt10(400, 80), 0.0, &[p, n]);
        b.smd2("R1", pt10(200, 150), 0.0, p, ct);
        b.smd2("R2", pt10(250, 150), 0.0, n, ct);
        let mut board = b.build();
        resolve_auto_pairs(&mut board);
        assert_eq!(board.auto_pairs.len(), 1, "{:?}", board.auto_pairs);
        // Only one half terminated: no pair.
        let mut b = BoardBuilder::new(mm(45), mm(25), 2);
        let p = b.net("TD+");
        let n = b.net("TD-");
        b.header("U1", pt10(40, 80), 0.0, &[p, n]);
        b.header("J1", pt10(400, 80), 0.0, &[p, n]);
        b.smd2("R1", pt10(200, 150), 0.0, p, NetId::NONE);
        let mut board = b.build();
        resolve_auto_pairs(&mut board);
        assert!(board.auto_pairs.is_empty(), "{:?}", board.auto_pairs);
    }

    #[test]
    fn dru_uncoupled_rule_sets_the_auto_pair_limit() {
        use crate::custom::{Cond, ConstraintKind, CustomRule, LayerFilter, Limits};
        let rule = |max, severity, layer| CustomRule {
            name: "uncoupled".into(),
            condition: Cond::True,
            layer,
            constraints: vec![(
                ConstraintKind::DiffPairUncoupled,
                Limits { max: Some(max), ..Limits::default() },
            )],
            severity,
        };
        let mut b = board(&["X+", "X-"]);
        let mut limit = |r| {
            b.rules.custom.push(r);
            resolve_auto_pairs(&mut b);
            (b.auto_pairs[0].max_uncoupled, b.auto_pairs[0].route_uncoupled)
        };
        // An error leaves the pair open rather than break the rule, a warning does not.
        assert_eq!(limit(rule(2_000_000, Severity::Error, None)), (Some(2_000_000), false));
        // The last rule that surely applies decides, as in KiCad.
        assert_eq!(limit(rule(5_000_000, Severity::Warning, None)), (Some(5_000_000), true));
        // One that holds on some layers can only make it stricter.
        let outer = Some(LayerFilter::Outer);
        assert_eq!(limit(rule(9_000_000, Severity::Error, outer)), (Some(5_000_000), false));
        assert_eq!(limit(rule(1_000_000, Severity::Ignore, None)), (None, false));
    }

    #[test]
    fn dru_skew_rule_sets_the_auto_pair_skew_limit() {
        use crate::custom::{Cond, ConstraintKind, CustomRule, Limits};
        let mut b = board(&["X+", "X-"]);
        resolve_auto_pairs(&mut b);
        assert_eq!(b.auto_pairs[0].skew_max, None);
        b.rules.custom.push(CustomRule {
            name: "skew".into(),
            condition: Cond::True,
            layer: None,
            constraints: vec![(
                ConstraintKind::Skew,
                Limits { max: Some(300_000), ..Limits::default() },
            )],
            severity: Severity::Error,
        });
        resolve_auto_pairs(&mut b);
        assert_eq!(b.auto_pairs[0].skew_max, Some(300_000));
        assert_eq!(b.auto_pairs[0].skew(), 300_000);
    }
}
