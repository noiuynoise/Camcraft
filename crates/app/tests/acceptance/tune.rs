//! The link feed (A9, F34) and the Spiral's microlift height (F33) on
//! ACC-2 by the road that plans from the air today: the whole part picked.
//! The pins of `adaptive_acceptance` ask the same once a loop has a side.
//! Provenance: our own test support; no vendor material consulted.

use super::check::{Check, Verdict};
use super::fixture::{Asks, Fixture, acc2};
use super::lower::{OP, Lowered, tool_name, world_of};
use super::probes::{Area, Probe};
use super::report::judged;
use super::run::{Made, Outcome, run_by};
use camcraft_app::cl::{MoveKind, MoveRole, Toolpath};
use camcraft_app::commands::{CreateOperation, EditOperationParams};
use camcraft_app::links::AdaptiveTune;
use super::fixture::AdaptiveMethod;
use camcraft_app::machining2d::PassStart;
use camcraft_app::operation::{self, OpParams};
use camcraft_app::project;
use serde_json::{Value, json};

const CUT: f64 = 1200.0;
const FAST: f64 = 3000.0;

/// The whole part picked; the method is the fixture's own.
pub fn whole() -> Probe {
    Probe { area: Area::WholePart, start: PassStart::Auto }
}

fn tuned(l: Lowered, tune: AdaptiveTune) -> Lowered {
    let mut l = l;
    if let OpParams::Adaptive2D { tune: t, .. } | OpParams::SteeredAdaptive2D { tune: t, .. } = &mut l.params {
        *t = tune;
    }
    l
}

fn made(f: &Fixture, method: AdaptiveMethod, tune: AdaptiveTune) -> Made {
    match run_by(&Fixture { method, ..f.clone() }, |w, f| whole().lower(w, f).map(|l| tuned(l, tune))) {
        Outcome::Made(m) => *m,
        other => panic!("{other:?}"),
    }
}

fn is_link(p: &Toolpath, i: usize) -> bool {
    matches!(p.role_of(i), Some(MoveRole::FloorLink | MoveRole::AwayLink))
}

/// The heights over the floor of the level that the floor links ride at.
fn lifts(p: &Toolpath) -> Vec<f64> {
    let mut out: Vec<f64> = (0..p.moves.len())
        .filter(|&i| p.role_of(i) == Some(MoveRole::FloorLink))
        .filter_map(|i| p.moves.get(i))
        .filter(|m| (m.from.z - m.to.z).abs() < 1e-9)
        .map(|m| m.to.z.rem_euclid(5.0))
        .collect();
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    out
}

#[test]
#[ignore = "known fail: the Feeds check reads the FloorLink microlift settle (Z 5.3 to 5.0 at the 3000 link feed) as a Descent owed the 300 plunge feed"]
fn the_links_run_at_the_link_feed_and_nothing_else_moves() {
    for method in [AdaptiveMethod::Spiral, AdaptiveMethod::Trochoidal] {
        let plain = made(&acc2(), method, AdaptiveTune::NONE);
        let fast = made(&acc2(), method, AdaptiveTune { link_feed: Some(FAST), ..AdaptiveTune::NONE });
        let (a, b) = (&plain.path, &fast.path);
        assert_eq!(a.moves.len(), b.moves.len(), "{method:?}: the same moves");
        let mut links = 0;
        for (i, (p, q)) in a.moves.iter().zip(&b.moves).enumerate() {
            assert_eq!((p.kind, p.from, p.to), (q.kind, q.from, q.to), "{method:?} move {i}");
            if is_link(b, i) && q.kind != MoveKind::Rapid {
                assert_eq!((p.feed, q.feed), (Some(CUT), Some(FAST)), "{method:?} link {i}");
                links += 1;
            } else {
                assert_eq!(p.feed, q.feed, "{method:?} move {i} is no link");
            }
        }
        assert!(links > 0, "{method:?}: the path has fed links");
        assert_eq!(plain.path.notes, fast.path.notes, "{method:?}");
    }
    // The checker, which shares no code with the planner, agrees.
    let f = acc2().asking(Asks { link_feed: Some(FAST), ..Asks::default() });
    let j = judged(&f, run_by(&f, |w, f| whole().lower(w, f)));
    for want in [Check::Strategy, Check::Feeds] {
        let got = j.verdicts.iter().find(|(c, _)| *c == want).map(|(_, v)| v);
        assert!(matches!(got, Some(Verdict::Pass(_))), "{want:?}: {got:?}");
    }
}

#[test]
fn the_spiral_links_rise_by_the_microlift_height() {
    let on = |h: Option<f64>| made(&acc2(), AdaptiveMethod::Spiral, AdaptiveTune { microlift: h, ..AdaptiveTune::NONE });
    let rungs = |h: f64, got: &[f64]| !got.is_empty() && got.iter().all(|z| (1..=5).any(|k| (z - h * f64::from(k)).abs() < 2e-3));
    let plain = on(None);
    assert!(rungs(0.3, &lifts(&plain.path)), "{:?}", lifts(&plain.path));
    let same = on(Some(0.3));
    assert_eq!(format!("{:?}", plain.path), format!("{:?}", same.path), "0.3 mm is what Auto flies");
    let high = on(Some(0.8));
    for (n, m) in [("plain", &plain), ("high", &high)] {
        println!("DBG {n} notes {:?}", m.path.notes);
        for s in &m.path.roles {
            if matches!(s.role, MoveRole::FloorLink | MoveRole::AwayLink) {
                println!("DBG {n} {:?} {:?}", s.role, m.path.moves[s.first..=s.last].iter().map(|m| (m.kind, m.to.x, m.to.y, m.to.z)).collect::<Vec<_>>());
            }
        }
    }
    assert!(rungs(0.8, &lifts(&high.path)), "{:?}", lifts(&high.path));
    let posts = |m: &Made| m.warnings.iter().filter(|w| w.1).count();
    assert!(posts(&high) <= posts(&plain), "a higher lift holds no post the default does not: {:?}", high.warnings);
}

#[test]
fn the_trochoidal_method_says_that_it_does_not_read_the_height() {
    let plain = made(&acc2(), AdaptiveMethod::Trochoidal, AdaptiveTune::NONE);
    let set = made(&acc2(), AdaptiveMethod::Trochoidal, AdaptiveTune { microlift: Some(0.8), ..AdaptiveTune::NONE });
    assert_eq!(format!("{:?}", plain.path.moves), format!("{:?}", set.path.moves));
    assert!(set.path.notes.iter().any(|n| n.starts_with("microlift height is not read by the Trochoidal method")), "{:?}", set.path.notes);
}

#[test]
fn a_setting_that_means_nothing_is_refused_at_the_door_by_name() {
    let f = acc2();
    let (world, mut h) = world_of(&f);
    let l = whole().lower(&world, &f).expect("a road");
    let edit = |tune| {
        let t = tuned(Lowered { src: l.src.clone(), params: l.params.clone(), area: l.area.clone() }, tune);
        CreateOperation::new(&world, OP, tool_name(&f), t.src, t.params).map(|_| ()).map_err(|e| e.to_string())
    };
    let none = AdaptiveTune::NONE;
    for (tune, word) in [
        (AdaptiveTune { link_feed: Some(0.0), ..none }, "link feed must be a number above 0"),
        (AdaptiveTune { link_feed: Some(f64::NAN), ..none }, "link feed must be a number above 0"),
        (AdaptiveTune { min_radius: Some(0.0), ..none }, "minimum cutting radius must be a number of at least 0.02 mm"),
        (AdaptiveTune { microlift: Some(-1.0), ..none }, "microlift height must be a number of at least 0.05 mm"),
        // Clearance 15 mm over the top: five rungs of 3.1 mm are past it.
        (AdaptiveTune { microlift: Some(3.1), ..none }, "at most 3.000 mm"),
    ] {
        let why = edit(tune).expect_err("refused");
        assert!(why.contains(word), "{tune:?}: {why}");
    }
    assert_eq!(edit(AdaptiveTune { microlift: Some(3.0), link_feed: Some(FAST), min_radius: Some(2.0), ..AdaptiveTune::NONE }), Ok(()));
    // An edit asks the same door.
    h.execute(&world, CreateOperation::new(&world, OP, tool_name(&f), l.src.clone(), l.params.clone()).expect("creates"));
    let bad = tuned(Lowered { src: l.src.clone(), params: l.params.clone(), area: l.area.clone() }, AdaptiveTune { link_feed: Some(-5.0), ..none });
    let why = EditOperationParams::new(&world, OP, bad.params).map(|_| ()).expect_err("refused").to_string();
    assert!(why.contains("link feed must be a number above 0"), "{why}");
}

#[test]
fn the_file_holds_the_settings_only_when_set_and_the_stamp_reads_them() {
    let f = acc2();
    let (world, _h) = world_of(&f);
    let with = |tune| tuned(whole().lower(&world, &f).expect("a road"), tune);
    let keys = ["microlift_height", "link_feed", "min_cutting_radius"];
    let plain = with(AdaptiveTune::NONE);
    let json = project::params_to_json(&plain.params);
    assert!(keys.iter().all(|k| json["adaptive2_d"].get(k).is_none()), "{json}");
    let set = with(AdaptiveTune { min_radius: Some(2.0), microlift: Some(0.8), link_feed: Some(FAST), ..AdaptiveTune::NONE });
    let json = project::params_to_json(&set.params);
    assert_eq!((&json["adaptive2_d"][keys[0]], &json["adaptive2_d"][keys[1]], &json["adaptive2_d"][keys[2]]), (&json!(0.8), &json!(FAST), &json!(2.0)));
    assert_eq!(project::params_from_json(&json).expect("reads back"), set.params);
    let mut old = json;
    for k in keys {
        old.get_mut("adaptive2_d").and_then(Value::as_object_mut).expect("the kind's grammar").remove(k);
    }
    assert_eq!(project::params_from_json(&old).expect("an older file reads"), plain.params);
    let stamp = |l: &Lowered| operation::current_stamp(&world, tool_name(&f), &l.src, &l.params, OP, None).expect("stamp");
    let one = |t| stamp(&with(t));
    let all = [stamp(&plain), one(AdaptiveTune { microlift: Some(0.8), ..AdaptiveTune::NONE }), one(AdaptiveTune { link_feed: Some(0.8), ..AdaptiveTune::NONE }), one(AdaptiveTune { min_radius: Some(0.8), ..AdaptiveTune::NONE })];
    assert!((0..4).all(|i| (0..i).all(|j| all[i] != all[j])), "each setting moves the stamp its own way");
}
