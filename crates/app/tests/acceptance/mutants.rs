//! Defects put into real paths: the checker must name each, on the same
//! roads on which the unharmed path passes. (The hand-built ones are in
//! `check_tests`, `lead_tests` and `review_tests`.)
//! Provenance: our own test support; no vendor material consulted.

use super::check::{Check, Verdict, judge};
use super::fixture::{Fixture, acc2, acc5};
use super::probes::{Area, Probe};
use super::run::{Made, Outcome, run_by};
use camcraft_app::cl::{Move, MoveKind, MoveRole, RoleSpan, Toolpath};
use camcraft_app::machining2d::PassStart;

/// The checks that fail on the unharmed real paths today, for the reasons above.
const KNOWN: [Check; 2] = [Check::LinkClear, Check::Feeds];

type Mv = (Move, Option<MoveRole>);

/// The path with `edit` on its moves: each starts where the last one ended.
fn edited(p: &Toolpath, edit: &dyn Fn(Vec<Mv>) -> Vec<Mv>) -> Toolpath {
    let mut out = p.clone();
    let mut at = p.moves[0].from;
    out.moves.clear();
    out.roles.clear();
    for (m, role) in edit(p.moves.iter().enumerate().map(|(i, m)| (*m, p.role_of(i))).collect()) {
        let m = Move { from: at, ..m };
        if (m.to.x - at.x).hypot(m.to.y - at.y).hypot(m.to.z - at.z) < 1e-9 {
            continue;
        }
        at = m.to;
        let i = out.moves.len();
        out.moves.push(m);
        match (role, out.roles.last_mut()) {
            (Some(r), Some(s)) if s.last + 1 == i && s.role == r => s.last = i,
            (Some(role), _) => out.roles.push(RoleSpan { first: i, last: i, role }),
            _ => {}
        }
    }
    out
}

fn link(m: &Mv) -> bool {
    matches!(m.1, Some(MoveRole::FloorLink | MoveRole::AwayLink))
}

#[test]
#[ignore = "heavy lane (release): two real paths and their mutants"]
fn real_paths_with_a_defect_are_caught() {
    let five = Fixture { id: "ACC-5/5 levels", stepdown: 4.0, ..acc5() };
    let mut slipped = Vec::new();
    for (f, area) in [(acc2(), Area::WholePart), (five, Area::ShelfFace)] {
        let probe = Probe { area, start: PassStart::Auto };
        let Outcome::Made(good) = run_by(&f, |w, f| probe.lower(w, f)) else { panic!("{}: no path", f.id) };
        // The program is the unharmed path's: the post has its own tests.
        let failing = |f: &Fixture, path: Toolpath| -> Vec<(Check, String)> {
            let m = Made { path, ..(*good).clone() };
            judge(f, &m).into_iter().filter(|(c, _)| *c != Check::Post).filter_map(|(c, v)| if let Verdict::Fail(w) = v { Some((c, w)) } else { None }).collect()
        };
        // KNOWN FAULTS of the product, not of the checker: its laps run on in
        // cleared stock for tens of mm, with corners, and call that a cut
        // (LinkClear); its floor hops come down at the cut feed (Feeds).
        // A defect is caught when its check fails with another verdict than
        // the unharmed path's.
        let harmless = failing(&f, good.path.clone());
        assert!(harmless.iter().all(|(c, _)| KNOWN.contains(c)), "{}: the unharmed path: {harmless:?}", f.id);
        let (top, down, bottom) = (f.top, f.stepdown, f.bottom);
        let asked = f.clone();
        let level = move |m: &Mv, from: f64, to: f64| m.0.to.z < from - 1e-6 && m.0.to.z > to - 1e-6;
        type Edit = Box<dyn Fn(Vec<Mv>) -> Vec<Mv>>;
        let all: Vec<(&str, Check, Edit)> = vec![
            ("links with no role", Check::LinkClear, Box::new(|v| v.into_iter().map(|m| if link(&m) { (m.0, None) } else { m }).collect())),
            ("links called cuts", Check::LinkClear, Box::new(|v| v.into_iter().map(|m| if link(&m) { (m.0, Some(MoveRole::Cut)) } else { m }).collect())),
            ("level links called cuts", Check::LinkClear, Box::new(|v| v.into_iter().map(|m| if link(&m) && m.0.to.z <= m.0.from.z + 1e-9 { (m.0, Some(MoveRole::Cut)) } else { m }).collect())),
            ("all roles off but one", Check::LinkClear, Box::new(|v| v.into_iter().enumerate().map(|(i, m)| if i == 1 { m } else { (m.0, None) }).collect())),
            ("cuts called links", Check::LinkClear, Box::new(|v| v.into_iter().map(|m| if m.1 == Some(MoveRole::Cut) { (m.0, Some(MoveRole::FloorLink)) } else { m }).collect())),
            ("cuts called leads", Check::LinkClear, Box::new(|v| v.into_iter().map(|m| if m.1 == Some(MoveRole::Cut) { (m.0, Some(MoveRole::Lead)) } else { m }).collect())),
            ("the first level dropped", Check::Load, Box::new(move |v| v.into_iter().filter(|m| m.0.kind == MoveKind::Rapid || !level(m, top, top - down)).collect())),
            ("all levels dropped but the last", Check::Load, Box::new(move |v| v.into_iter().filter(|m| !level(m, top, bottom + 1e-3)).collect())),
            ("fast descents", Check::Feeds, Box::new(move |v| v.into_iter().map(|(m, r)| if m.kind != MoveKind::Rapid && m.to.z < m.from.z - 1e-9 { (Move { feed: Some(9000.0), ..m }, r) } else { (m, r) }).collect())),
        ];
        for (what, by, edit) in &all {
            let found = failing(&f, edited(&good.path, edit));
            let was = harmless.iter().find(|(c, _)| c == by).map(|(_, w)| w);
            let named = found.iter().find(|(c, w)| c == by && Some(w) != was);
            println!("MUTANT|{}|{what}|{by:?}|{}", f.id, named.map_or("SLIPS", |(_, w)| w));
            if named.is_none() {
                slipped.push(format!("{}: {what}: {found:?}", f.id));
            }
        }
        // The same path, judged by a lower target: an overload of 15% up.
        // ACC-5's path peaks at 14.3% under a 14.6% target: x1.15 asks 12.7%, and
        // its limit (x1.05 + one cell) is 15.8%, so no peak could show it.
        for over in if f.id.starts_with("ACC-5") { vec![1.3, 1.4] } else { vec![1.15, 1.3, 1.4] } {
            let found = failing(&Fixture { load: f.load / over, ..asked.clone() }, good.path.clone());
            println!("MUTANT|{}|load x{over}|Load|{found:?}", f.id);
            if !found.iter().any(|(c, _)| *c == Check::Load) {
                slipped.push(format!("{}: load x{over}", f.id));
            }
        }
    }
    assert!(slipped.is_empty(), "not caught:\n{}", slipped.join("\n"));
}
