// SPDX-License-Identifier: AGPL-3.0-only
//! Small text helpers shared by every crate (single implementation, DRY).

/// Glob match supporting `*` (any run) and `?` (one character); case-sensitive like
/// KiCad references and net names.
#[must_use]
pub fn glob(pattern: &str, text: &str) -> bool {
    if pattern.is_ascii() && text.is_ascii() {
        return glob_in(pattern.as_bytes(), text.as_bytes(), *b"*?", |a, b| a == b);
    }
    let chars = |s: &str| s.chars().collect::<Vec<char>>();
    glob_in(&chars(pattern), &chars(text), ['*', '?'], |a, b| a == b)
}

/// [`glob`] without regard to case, as KiCad compares the names in rule conditions.
#[must_use]
pub fn glob_any_case(pattern: &str, text: &str) -> bool {
    if pattern.is_ascii() && text.is_ascii() {
        let same = |a: u8, b: u8| a.eq_ignore_ascii_case(&b);
        return glob_in(pattern.as_bytes(), text.as_bytes(), *b"*?", same);
    }
    glob(&pattern.to_lowercase(), &text.to_lowercase())
}

fn glob_in<T: Copy + PartialEq>(
    p: &[T],
    t: &[T],
    [any, one]: [T; 2],
    same: impl Fn(T, T) -> bool,
) -> bool {
    let (mut pi, mut ti) = (0usize, 0usize);
    let mut star: Option<(usize, usize)> = None;
    while ti < t.len() {
        if pi < p.len() && (p[pi] == one || same(p[pi], t[ti])) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == any {
            star = Some((pi, ti));
            pi += 1;
        } else if let Some((sp, st)) = star {
            pi = sp + 1;
            ti = st + 1;
            star = Some((sp, st + 1));
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == any {
        pi += 1;
    }
    pi == p.len()
}

/// A malformed entry in a pattern list.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum PatternError {
    /// A lone `!` negates nothing; write `!PATTERN` (or `\!` for a literal `!`).
    #[error("pattern {0:?}: `!` needs a pattern to negate (use `\\!` for a literal `!`)")]
    BareNegation(String),
}

/// A list of glob patterns with negation, the one matcher for every net/reference list.
///
/// A name matches iff it matches at least one positive pattern (a list without positive
/// patterns behaves as if it had `*`) and none of the `!`-prefixed patterns. `\!` escapes a
/// literal leading `!`. An empty set is [`is_empty`](Self::is_empty) and matches nothing:
/// each context decides what an empty list means.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PatternSet {
    raw: Vec<String>,
    positive: Vec<String>,
    negative: Vec<String>,
}

impl PatternSet {
    /// Parses list entries; each may itself be comma separated (CLI style). Entries are
    /// trimmed and blanks ignored.
    ///
    /// # Errors
    /// [`PatternError::BareNegation`] for an entry that is only `!`.
    pub fn parse<S: AsRef<str>>(entries: &[S]) -> Result<Self, PatternError> {
        let mut set = Self::default();
        for e in entries.iter().flat_map(|e| e.as_ref().split(',')) {
            let e = e.trim();
            if e.is_empty() {
                continue;
            }
            set.raw.push(e.to_owned());
            if e == "!" {
                return Err(PatternError::BareNegation(e.to_owned()));
            } else if let Some(neg) = e.strip_prefix('!') {
                set.negative.push(neg.to_owned());
            } else if let Some(lit) = e.strip_prefix("\\!") {
                set.positive.push(format!("!{lit}"));
            } else {
                set.positive.push(e.to_owned());
            }
        }
        Ok(set)
    }

    /// The entries as written (trimmed, comma-split), for storing or re-parsing.
    #[must_use]
    pub fn entries(&self) -> Vec<String> {
        self.raw.clone()
    }

    /// `true` when the list has no entries (callers define what that means).
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.raw.is_empty()
    }

    /// `true` when at least one explicit (non-negated) pattern is present.
    #[must_use]
    pub fn has_positive(&self) -> bool {
        !self.positive.is_empty()
    }

    /// Whether `name` is selected (see the type docs). Always `false` for an empty set.
    #[must_use]
    pub fn matches(&self, name: &str) -> bool {
        !self.is_empty() && self.included(name) && !self.negative.iter().any(|p| glob(p, name))
    }

    fn included(&self, name: &str) -> bool {
        self.positive.is_empty() || self.positive.iter().any(|p| glob(p, name))
    }

    /// Entries (as written) that select or exclude nothing among `names`: a positive
    /// pattern matching no name, a negation removing no otherwise-selected name.
    #[must_use]
    pub fn unmatched(&self, names: &[&str]) -> Vec<String> {
        let mut out = Vec::new();
        for e in &self.raw {
            let hit = if let Some(neg) = e.strip_prefix('!') {
                names.iter().any(|n| self.included(n) && glob(neg, n))
            } else {
                let p = e.strip_prefix("\\!").map_or_else(|| e.clone(), |l| format!("!{l}"));
                names.iter().any(|n| glob(&p, n))
            };
            if !hit {
                out.push(e.clone());
            }
        }
        out
    }
}

impl std::fmt::Display for PatternSet {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.raw.join(", "))
    }
}

#[cfg(test)]
mod tests {
    use super::{PatternError, PatternSet, glob, glob_any_case};

    fn set(p: &[&str]) -> PatternSet {
        PatternSet::parse(p).expect("valid patterns")
    }

    #[test]
    fn negation_semantics() {
        let only_neg = set(&["!USB_*"]);
        assert!(only_neg.matches("SDA") && !only_neg.matches("USB_DP"));
        let mixed = set(&["SPI_*", "I2C_*", "!SPI_CS*"]);
        assert!(mixed.matches("SPI_CLK") && mixed.matches("I2C_SDA"));
        assert!(!mixed.matches("SPI_CS0") && !mixed.matches("GND"));
        let plain = set(&["SCL", "SDA"]);
        assert!(plain.matches("SCL") && !plain.matches("SCLK"));
        let two_neg = set(&["!GND", "!+3V3"]);
        assert!(two_neg.matches("SDA") && !two_neg.matches("GND") && !two_neg.matches("+3V3"));
    }

    #[test]
    fn escape_empty_and_errors() {
        let lit = set(&["\\!weird"]);
        assert!(lit.matches("!weird") && !lit.matches("weird"));
        let e = PatternSet::default();
        assert!(e.is_empty() && !e.matches("x") && !e.has_positive());
        assert_eq!(PatternSet::parse(&["A", "!"]), Err(PatternError::BareNegation("!".into())));
        assert!(PatternSet::parse(&[" ! "]).is_err());
        assert!(PatternSet::parse(&[" , "]).expect("blank").is_empty());
    }

    #[test]
    fn comma_split_display_and_unmatched() {
        let a = set(&["A*, B*", "!AX"]);
        assert!(a.matches("AB") && a.matches("B1") && !a.matches("AX"));
        assert_eq!(a.to_string(), "A*, B*, !AX");
        assert_eq!(a, set(&["A*", "B*", "!AX"]));
        let names = ["AB", "B1", "C"];
        assert_eq!(a.unmatched(&names), ["!AX"]);
        assert_eq!(set(&["Z*", "!C"]).unmatched(&names), ["Z*", "!C"]);
        assert!(set(&["!C"]).unmatched(&names).is_empty());
    }

    #[test]
    fn globbing() {
        assert!(glob("*", "anything"));
        assert!(glob("*", ""));
        assert!(glob("+3V*", "+3V3"));
        assert!(glob("R*", "R12"));
        assert!(glob("D?", "D1"));
        assert!(!glob("D?", "D12"));
        assert!(glob("*GND*", "AGND_SENSE"));
        assert!(!glob("GND", "GNDA"));
        assert!(glob("a*b*c", "aXXbYYc"));
        assert!(!glob("a*b*c", "aXXbYY"));
        assert!(glob("U*1", "U101"));
        assert!(!glob("C*", "R1"));
        assert!(glob_any_case("/pwm_*", "/PWM_A") && !glob("/pwm_*", "/PWM_A"));
        assert!(glob_any_case("ÄB?", "äbc") && !glob_any_case("ab", "abc"));
    }
}
