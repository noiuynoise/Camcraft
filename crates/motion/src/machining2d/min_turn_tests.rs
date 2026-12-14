//! The minimum cutting radius on plain walks and areas. Provenance: our
//! own tests; no vendor material.

use super::*;
use crate::cl::PathBuilder;
use crate::geo2d::Loop;
use crate::geometry::Point3;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn square(a: f64) -> Region {
    let l = Loop::new(vec![p(0.0, 0.0), p(a, 0.0), p(a, a), p(0.0, a)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

fn ring(l: &Loop) -> Vec<Point2> {
    let mut pts = l.points().to_vec();
    let mid = p(0.5 * (pts[0].x + pts[1].x), 0.5 * (pts[0].y + pts[1].y));
    pts.rotate_left(1);
    pts.insert(0, mid);
    pts.push(mid);
    pts
}

#[test]
fn a_sharp_corner_is_tight_and_an_opened_one_holds() {
    let sharp = [p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0)];
    let (r, at) = tight(&sharp, 2.0).expect("a corner is tight");
    assert!(r < 0.3 && at == p(10.0, 0.0), "{r} at {at:?}");
    for rho in [0.05, 0.5, 2.0, 4.0] {
        let open = opened(&square(20.0), rho).expect("opens");
        let walk = ring(&open.loops()[0]);
        assert_eq!(tight(&walk, rho), None, "rho {rho}");
        assert!(tight(&walk, 1.2 * rho).is_some(), "rho {rho}: the reading is no looser than 5%");
    }
    // A corner a hair from the end of a walk is read too.
    assert!(tight(&[p(0.0, 0.0), p(10.0, 0.0), p(10.0, 0.05)], 2.0).is_some());
}

#[test]
fn every_way_onto_a_pass_starts_where_asked_and_turns_at_the_radius() {
    let (to, u, rho) = (p(0.0, 0.0), p(1.0, 0.0), 2.0);
    for k in 0..24 {
        let a = f64::from(k) * std::f64::consts::TAU / 24.0;
        let from = p(7.0 * a.cos(), 7.0 * a.sin());
        let all = ways(from, to, u, rho);
        assert!(!all.is_empty(), "from {from:?}");
        for mut w in all {
            assert!((w[0].x - from.x).hypot(w[0].y - from.y) < 1e-9 && *w.last().expect("points") == to);
            w.push(p(5.0, 0.0));
            assert_eq!(tight(&w, rho), None, "from {from:?}");
        }
    }
    assert!(ways(p(0.0, 1.0), to, u, rho).is_empty(), "no tangent from inside both circles");
}

#[test]
fn the_corner_left_is_the_share_of_the_square_behind_the_arc() {
    let (r, rho) = (5.0, 2.0);
    let center = square(30.0);
    let open = opened(&center, rho).expect("opens");
    let left = corners(&center, &open, &square(60.0).union(&center.offset(r).expect("reach")).expect("all"), r).expect("corners");
    // Each corner: between the square corner's reach (a fillet r) and the
    // arc's (a fillet r + rho).
    let want = (1.0 - std::f64::consts::FRAC_PI_4) * ((r + rho) * (r + rho) - r * r);
    let notes = corner_notes(&left, 1000.0, -3.0, rho).expect("notes");
    assert!(corners_left(&notes).is_empty(), "expected, no warning: {notes:?}");
    let got = corners_kept(&notes);
    assert_eq!(got.len(), 4, "{notes:?}");
    for c in got {
        assert!((c.area - want).abs() < 0.1 && (c.share - 0.1 * c.area).abs() < 2e-3 && c.z == -3.0 && c.radius == rho, "{c:?}, want {want}");
    }
}

#[test]
fn a_corner_its_passes_do_not_clear_reads_back_from_its_note() {
    let short = [(square(2.0), "a reason".to_owned()), (square(0.5), "a reason".to_owned())];
    for rho in [0.0, 1.5] {
        let notes = short_notes(&short, 400.0, (-3.0, 1.0), rho);
        let got = corners_left(&notes);
        assert_eq!((notes.len(), got.len()), (1, 1), "the one over the floor: {notes:?}");
        assert!((got[0].area - 4.0).abs() < 1e-9 && (got[0].share - 1.0).abs() < 1e-9 && got[0].radius == rho && got[0].z == -3.0, "{got:?}");
        assert!(notes[0].ends_with("a reason") && corners_kept(&notes).is_empty(), "{notes:?}");
    }
}

#[test]
fn a_posted_path_is_refused_at_a_tight_cut_and_not_at_a_link() {
    let go = |role| {
        let mut b = PathBuilder::new(Point3::new(0.0, 0.0, 0.0));
        b.set_role(Some(role));
        for (x, y) in [(10.0, 0.0), (10.0, 10.0)] {
            b.push(MoveKind::Feed, Point3::new(x, y, 0.0), Some(500.0));
        }
        path_refusal(&b.finish(), 2.0)
    };
    let why = go(MoveRole::Cut).expect("refused");
    assert!(why.contains(TOO_TIGHT) && why.contains("(10.000, 0.000)"), "{why}");
    assert_eq!(go(MoveRole::Lead), None, "a lead has a radius of its own");
    assert_eq!(go(MoveRole::FloorLink), None);
}

#[test]
fn the_rings_hold_the_radius_and_leave_nothing_between_them() {
    for (a, rho) in [(40.0, 2.0), (40.0, 4.5), (11.0, 5.0), (23.0, 0.5)] {
        let rings = super::super::min_rings::rings(&square(a), (2.5, true), rho, 5.0, false).expect("rings");
        assert_eq!(too_tight(&rings, rho), None, "side {a}, rho {rho}");
    }
}
