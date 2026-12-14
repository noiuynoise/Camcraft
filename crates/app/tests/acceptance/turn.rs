//! The minimum cutting radius (A8, F18) by the roads of today: ACC-4 has a
//! sharp inside corner. Each road holds it on the posted path, read by the
//! checker, or the product refuses by name; the corner left is named.
//! Provenance: our own test support; no vendor material consulted.

use super::check::{Check, Verdict};
use super::fixture::{Asks, Fixture, acc2, acc4, acc4_thin};
use super::report::judged;
use super::run::{Outcome, run_by};
use super::tune::whole;
use camcraft_app::machining2d::AdaptiveMethod::{self, Spiral, Trochoidal};
use camcraft_app::operation::OpParams;

fn turning(f: Fixture, rho: f64) -> Fixture {
    f.asking(Asks { min_radius: Some(rho), ..Asks::default() })
}

fn asked(f: &Fixture, method: AdaptiveMethod) -> Outcome {
    run_by(&Fixture { method, ..f.clone() }, |w, f| whole().lower(w, f))
}

/// The road holds the minimum, clears what a cutter of that radius
/// reaches, by the Adaptive plan, within the load.
fn holds(f: &Fixture, method: AdaptiveMethod) {
    let j = judged(f, asked(f, method));
    let Outcome::Made(m) = &j.outcome else { panic!("{} {method:?}: {:?}", f.id, j.outcome) };
    for want in [Check::MinRadius, Check::AreaLeft, Check::PartClear, Check::Strategy, Check::Load, Check::DescentInAir] {
        let got = j.verdicts.iter().find(|(c, _)| *c == want).map(|(_, v)| v);
        println!("{} {method:?} {:?} {want:?}: {got:?}", f.id, f.asks.min_radius);
        assert!(matches!(got, Some(Verdict::Pass(_))), "{} {method:?} {want:?}: {got:?}\n{}", f.id, m.path.notes.join("\n"));
    }
}

#[test]
fn the_sharp_corner_of_acc4_is_turned_at_the_minimum_and_its_rest_is_named() {
    let f = turning(acc4(), 2.0);
    holds(&f, Spiral);
    let Outcome::Made(m) = asked(&f, Spiral) else { panic!("made above") };
    // (1 - pi/4) (r + rho)^2 less what a plain tool leaves, at (-5, -5):
    // asked for, so a note and no warning (decision DH).
    let left: Vec<_> = m.warnings.iter().filter(|w| w.0.starts_with("CornerLeft")).collect();
    assert!(left.is_empty(), "expected stock: {left:?}");
    assert_eq!(camcraft_app::machining2d::corners_kept(&m.path.notes).len(), 2, "one a level: {:?}", m.path.notes);
}

/// What the radius leaves in a corner is no fault where the radius is asked
/// (the check reads the stock a path that never turns tighter can reach),
/// and the same path, judged as if no radius were asked, leaves it as a fault.
#[test]
fn the_corner_stock_a_radius_leaves_is_a_fault_only_without_the_radius() {
    let f = turning(acc4(), 2.0);
    let Outcome::Made(m) = asked(&f, Spiral) else { panic!("made above") };
    let left = |f: &Fixture| judged(f, Outcome::Made(m.clone())).verdicts.into_iter().find(|(c, _)| *c == Check::AreaLeft).map(|(_, v)| v);
    let with = left(&f);
    assert!(matches!(with, Some(Verdict::Pass(_))), "radius asked: {with:?}");
    let without = left(&acc4());
    assert!(matches!(without, Some(Verdict::Fail(ref why)) if why.contains("reachable stock left")), "no radius: {without:?}");
    assert!(!m.warnings.iter().any(|w| w.0.starts_with("CornerLeft")), "asked for, no warning: {:?}", m.warnings);
}

/// Decision DH: 2 mm of stock round the L. Its sharp inside corner is taken
/// by light passes under the load, to under the floor of what counts as left.
#[test]
fn the_sharp_corner_of_an_l_in_thin_stock_is_cleared_under_the_load() {
    let f = acc4_thin();
    let j = judged(&f, asked(&f, Spiral));
    let Outcome::Made(m) = &j.outcome else { panic!("{:?}", j.outcome) };
    println!("{:?}\n{}", j.verdicts, m.path.notes.join("\n"));
    for want in [Check::AreaLeft, Check::PartClear, Check::Strategy, Check::Load, Check::DescentInAir] {
        let got = j.verdicts.iter().find(|(c, _)| *c == want).map(|(_, v)| v);
        assert!(matches!(got, Some(Verdict::Pass(_))), "{want:?}: {got:?}");
    }
    assert!(m.path.notes.iter().any(|n| n.contains("inside corner at (") && n.contains("light passes")), "{:?}", m.path.notes);
}

#[test]
fn a_convex_part_is_rolled_round_at_the_tool_radius() {
    let f = turning(acc2(), 2.0);
    holds(&f, Spiral);
    let Outcome::Made(m) = asked(&f, Spiral) else { panic!("made above") };
    assert!(!m.warnings.iter().any(|w| w.0.starts_with("CornerLeft")), "no inside corner: {:?}", m.warnings);
}

#[test]
fn the_trochoidal_road_holds_it_or_is_refused_by_name() {
    let f = turning(acc4(), 2.0);
    match asked(&f, Trochoidal) {
        Outcome::Refused(why) => assert!(why.contains("minimum cutting radius"), "{why}"),
        Outcome::Made(_) => holds(&f, Trochoidal),
        Outcome::Unsupported(why) => panic!("{why}"),
    }
}

#[test]
fn a_radius_no_outside_corner_allows_is_refused_by_name() {
    let Outcome::Refused(why) = asked(&turning(acc4(), 6.0), Spiral) else { panic!("refused") };
    assert!(why.contains("the 6.000 mm minimum cutting radius is over the tool's own radius"), "{why}");
}

#[test]
fn an_arc_the_operation_makes_itself_obeys_the_minimum() {
    let refused = |f: &Fixture, change: &dyn Fn(&mut OpParams)| {
        let got = run_by(f, |w, f| whole().lower(w, f).map(|mut l| {
            change(&mut l.params);
            l
        }));
        match got {
            Outcome::Refused(why) => why,
            other => panic!("{other:?}"),
        }
    };
    let why = refused(&turning(acc4(), 2.0), &|p| {
        if let OpParams::Adaptive2D { blend_turns, blend_radius, .. } = p {
            (*blend_turns, *blend_radius) = (true, Some(1.0));
        }
    });
    assert!(why.contains("the corner arc of 1.000 mm is tighter"), "{why}");
}
