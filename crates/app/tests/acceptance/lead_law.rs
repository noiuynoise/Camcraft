//! The verdict on the leads of a path (decision DF): the arcs asked for,
//! but a lead that does not fit may be straight if a warning names it. The
//! path is counted by its shape; the warning must give the same leads, and
//! few enough that the path is still the one that was asked for.
//! Provenance: the plan's own law.

use super::check::{Verdict, WALL_TOL};
use super::fixture::Fixture;
use super::geom::{P2, edges, pt_seg};
use super::leads::{Plain, Read, Want};
use super::run::Named;

/// The share of straight leads a path may have. The survey behind decision
/// DE fitted 98% of 1449 flat lead-ins; five times its misfits is a path
/// whose leads mostly are what the user asked, with room for a tight part.
pub const STRAIGHT: f64 = 0.10;

/// What no wall can stop (DG): a pass that keeps the least turn `R` has room
/// beside it for a flat arc of 0.9 `R` with an upright one of 0.5 `R` before
/// it. There a lead that a wall stops is a fault of the plan, warned or not.
const FLAT: f64 = 0.9;
const UPRIGHT: f64 = 0.5;

/// How near (mm) a named place must be to the lead it names.
const PLACE: f64 = 0.1;

/// The leads onto (`onto`) or off the walks of a path, against what was
/// asked and what the warnings name.
pub fn judge(f: &Fixture, r: &Read, want: &Want, named: &[Named], onto: bool) -> Verdict {
    if r.walks == 0 {
        return Verdict::NotJudged("no walk".into());
    }
    if let Some((i, why)) = r.bad.first().filter(|_| want.radius.or(want.rise).is_some()) {
        return Verdict::Fail(format!("{} of {} leads are wrong ({} walks); move {i}: {why}", r.bad.len(), r.owed, r.walks));
    }
    let mut said = Vec::new();
    for (asked, what, plain, owed, sure) in [(want.radius, "flat", &r.plain, r.owed, FLAT), (want.rise, "upright", &r.plain_upright, r.owed_upright, UPRIGHT)] {
        let share = plain.len() as f64 / owed.max(1) as f64;
        let count = format!("{} of {owed} {what} leads are straight ({:.0}%)", plain.len(), 100.0 * share);
        let Some(radius) = asked else {
            said.push(format!("{what} arcs not asked"));
            continue;
        };
        let blocked = |p: &Plain| room(f, p, radius, what == "upright") < f.off() - WALL_TOL;
        let each = |p: &Plain| {
            let named = named.iter().find(|n| n.onto == onto && names(n, p)).map_or("no reason given", |n| &n.why);
            let wall = if blocked(p) { "a wall is in the arc's way" } else { "the arc is clear of the walls" };
            format!("move {} at X{:.2} Y{:.2}: {}, {wall}, {named}", p.at, p.run[0].0, p.run[0].1, p.why)
        };
        let each = plain.iter().map(each).collect::<Vec<_>>().join("; ");
        let here: Vec<&Named> = named.iter().filter(|n| n.onto == onto && n.upright == (what == "upright")).collect();
        if let Some(p) = plain.iter().find(|p| !here.iter().any(|n| names(n, p))) {
            return Verdict::Fail(format!("{count}; no warning names the one at move {}. {each}", p.at));
        }
        if here.len() != plain.len() {
            return Verdict::Fail(format!("{count}; the warnings name {}. {each}", here.len()));
        }
        let walled = plain.iter().filter(|p| blocked(p)).count();
        if walled > 0 && f.asks.min_radius.is_some_and(|t| radius <= sure * t + 1e-9) {
            return Verdict::Fail(format!("{count}; {walled} for a wall, where the least turn leaves room. {each}"));
        }
        if share > STRAIGHT {
            return Verdict::Fail(format!("{count}, all named; {:.0}% at most. {each}", 100.0 * STRAIGHT));
        }
        said.push(if plain.is_empty() { count } else { format!("{count}: {each}") });
    }
    let said = format!("{} walks; {}", r.walks, said.join("; "));
    if want.radius.or(want.rise).is_none() { Verdict::NotJudged(said) } else { Verdict::Pass(said) }
}

/// How near a wall the centre comes on the arc asked for in place of `p`: a
/// quarter turn onto its end from the freer side, or the straight stretch
/// behind it that an upright arc covers.
fn room(f: &Fixture, p: &Plain, radius: f64, upright: bool) -> f64 {
    let ((x, y), (tx, ty)) = p.end;
    let free = |q: P2| if f.in_wall(q) { 0.0 } else { f.walls().into_iter().flat_map(edges).map(|(a, b)| pt_seg(q, a, b)).fold(f64::INFINITY, f64::min) };
    let least = |at: &dyn Fn(f64) -> P2| (0..=32).map(|k| free(at(f64::from(k) / 32.0))).fold(f64::INFINITY, f64::min);
    if upright {
        return least(&|s| (x - radius * s * tx, y - radius * s * ty));
    }
    let side = |n: f64| {
        least(&|s| {
            let (sin, cos) = (s * std::f64::consts::FRAC_PI_2).sin_cos();
            let (back, off) = (radius * sin, n * radius * (1.0 - cos));
            (x - back * tx - off * ty, y - back * ty + off * tx)
        })
    };
    side(1.0).max(side(-1.0))
}

fn names(n: &Named, p: &Plain) -> bool {
    p.run.windows(2).any(|w| pt_seg(n.at, w[0], w[1]) <= PLACE)
}
