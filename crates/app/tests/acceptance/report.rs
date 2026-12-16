//! The verdicts of a fixture, cached for the pins that share one
//! generation, and the baseline table as printed rows.
//! Provenance: our own test support; no vendor material consulted.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use super::check::{Check, Verdict, judge};
use super::fixture::Fixture;
use super::run::{Outcome, run};

/// A fixture's outcome with the checker's verdicts on it.
pub struct Judged {
    pub outcome: Outcome,
    pub verdicts: Vec<(Check, Verdict)>,
}

pub fn judged(f: &Fixture, outcome: Outcome) -> Judged {
    let verdicts = if let Outcome::Made(m) = &outcome { judge(f, m) } else { Vec::new() };
    Judged { outcome, verdicts }
}

type Once = Arc<OnceLock<Judged>>;
static MADE: Mutex<BTreeMap<String, Once>> = Mutex::new(BTreeMap::new());

/// `f` through [`run`] and the checker, one time for each fixture and asks.
fn pinned(f: &Fixture) -> Once {
    let key = format!("{} {:?}", f.id, f.asks);
    let cell = MADE.lock().unwrap_or_else(PoisonError::into_inner).entry(key).or_default().clone();
    cell.get_or_init(|| judged(f, run(f)));
    cell
}

/// The pin: `f` is made by the Adaptive plan, and each check of `theme`
/// passes: what the Offset rings fallback does well proves nothing here.
/// Every finding is printed, not the first one only.
pub fn holds(f: &Fixture, theme: &[Check]) {
    let cell = pinned(f);
    let j = cell.get().expect("just made");
    match &j.outcome {
        Outcome::Unsupported(why) => panic!("{}: {why}", f.id),
        Outcome::Refused(why) => panic!("{}: refused: {why}", f.id),
        Outcome::Made(m) => {
            let bad: Vec<String> = j.verdicts.iter().filter(|(c, v)| (theme.contains(c) || *c == Check::Strategy) && !matches!(v, Verdict::Pass(_))).map(|(c, v)| format!("  {c:?}: {v:?}")).collect();
            assert!(bad.is_empty(), "{}: {}\n{}\nnotes:\n  {}", f.id, f.what, bad.join("\n"), m.path.notes.join("\n  "));
        }
    }
}

/// The checks that fail, by name: what a probe pins.
pub fn failing(j: &Judged) -> Vec<Check> {
    j.verdicts.iter().filter(|(_, v)| matches!(v, Verdict::Fail(_))).map(|(c, _)| *c).collect()
}

/// `j` as rows of the baseline, each led by `ACC|`.
pub fn rows(f: &Fixture, road: &str, j: &Judged) -> String {
    let row = |check: &str, state: &str, text: &str| format!("ACC|{}|{road}|{check}|{state}|{}\n", f.id, text.replace('|', "/").replace('\n', " "));
    match &j.outcome {
        Outcome::Unsupported(why) => row("generate", "not supported", why),
        Outcome::Refused(why) => row("generate", "REFUSED", why),
        Outcome::Made(m) => {
            let mut out = row("generate", "made", &format!("{} moves", m.path.moves.len()));
            for (c, v) in &j.verdicts {
                let (state, text) = match v {
                    Verdict::Pass(t) => ("pass", t),
                    Verdict::Fail(t) => ("FAIL", t),
                    Verdict::NotJudged(t) => ("not judged", t),
                };
                out += &row(&format!("{c:?}"), state, text);
            }
            // One line for each kind of warning, with its count.
            let mut kinds: BTreeMap<&str, (usize, bool, &str)> = BTreeMap::new();
            for (w, holds) in &m.warnings {
                let kind = w.split([' ', ':']).next().unwrap_or("");
                kinds.entry(kind).or_insert((0, *holds, w)).0 += 1;
            }
            for (kind, (n, holds, w)) in kinds {
                out += &row(&format!("warning {kind}"), if holds { "holds the post" } else { "advisory" }, &format!("{n} x, the first: {w}"));
            }
            for n in &m.path.notes {
                out += &row("note", "", n);
            }
            out
        }
    }
}
