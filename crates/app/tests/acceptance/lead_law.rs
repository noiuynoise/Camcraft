//! The verdict on the leads of a path (decision DF): the arcs asked for,
//! but a lead that does not fit may be straight if a warning names it. The
//! path is counted by its shape; the warning must give the same leads, and
//! few enough that the path is still the one that was asked for.
//! Provenance: the plan's own law.

use super::check::Verdict;
use super::geom::pt_seg;
use super::leads::{Plain, Read, Want};
use super::run::Named;

/// The share of straight leads a path may have. The survey behind decision
/// DE fitted 98% of 1449 flat lead-ins; five times its misfits is a path
/// whose leads mostly are what the user asked, with room for a tight part.
pub const STRAIGHT: f64 = 0.10;

/// The share allowed the flat ones (DG): none where the leads are asked no
/// wider than the least turn, since the area opened by that turn has room
/// for them at every point of its border.
pub fn straight(lead: Option<f64>, turn: Option<f64>) -> f64 {
    if lead.zip(turn).is_some_and(|(l, t)| l <= t) { 0.0 } else { STRAIGHT }
}

/// How near (mm) a named place must be to the lead it names.
const PLACE: f64 = 0.1;

/// The leads onto (`onto`) or off the walks of a path, against what was
/// asked and what the warnings name.
pub fn judge(r: &Read, want: &Want, named: &[Named], onto: bool) -> Verdict {
    if r.walks == 0 {
        return Verdict::NotJudged("no walk".into());
    }
    if let Some((i, why)) = r.bad.first().filter(|_| want.radius.or(want.rise).is_some()) {
        return Verdict::Fail(format!("{} of {} leads are wrong ({} walks); move {i}: {why}", r.bad.len(), r.owed, r.walks));
    }
    let mut said = Vec::new();
    for (asked, what, plain, owed, most) in [(want.radius, "flat", &r.plain, r.owed, want.straight), (want.rise, "upright", &r.plain_upright, r.owed_upright, STRAIGHT)] {
        let share = plain.len() as f64 / owed.max(1) as f64;
        let count = format!("{} of {owed} {what} leads are straight ({:.0}%)", plain.len(), 100.0 * share);
        if asked.is_none() {
            said.push(format!("{what} arcs not asked"));
            continue;
        }
        let each = plain.iter().map(|p| format!("move {} at X{:.2} Y{:.2}: {}", p.at, p.run[0].0, p.run[0].1, p.why)).collect::<Vec<_>>().join("; ");
        let here: Vec<&Named> = named.iter().filter(|n| n.onto == onto && n.upright == (what == "upright")).collect();
        if let Some(p) = plain.iter().find(|p| !here.iter().any(|n| names(n, p))) {
            return Verdict::Fail(format!("{count}; no warning names the one at move {}. {each}", p.at));
        }
        if here.len() != plain.len() {
            return Verdict::Fail(format!("{count}; the warnings name {}. {each}", here.len()));
        }
        if share > most {
            return Verdict::Fail(format!("{count}, all named; {:.0}% at most. {each}", 100.0 * most));
        }
        said.push(if plain.is_empty() { count } else { format!("{count}: {each}") });
    }
    let said = format!("{} walks; {}", r.walks, said.join("; "));
    if want.radius.or(want.rise).is_none() { Verdict::NotJudged(said) } else { Verdict::Pass(said) }
}

fn names(n: &Named, p: &Plain) -> bool {
    p.run.windows(2).any(|w| pt_seg(n.at, w[0], w[1]) <= PLACE)
}
