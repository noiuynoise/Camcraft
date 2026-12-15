//! The guarantee of an opening (decision DG), over the legal centres of
//! every synthetic sheet fixture and on a neck. Provenance: our own tests.

use super::*;
use crate::adaptive_tune::AdaptiveTune;
use crate::geo2d::Loop;
use crate::machining2d::adaptive::fixture_maps;

/// The boundary of `reg`, its vertices and points at most 0.5 mm apart.
fn boundary(reg: &Region) -> Vec<Point2> {
    let mut out = Vec::new();
    for l in reg.loops() {
        let pts = l.points();
        for i in 0..pts.len() {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            let n = ((b.x - a.x).hypot(b.y - a.y) / 0.5).ceil().max(1.0) as usize;
            out.extend((0..n).map(|k| k as f64 / n as f64).map(|t| Point2::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))));
        }
    }
    out
}

/// How far (mm) a quarter arc of radius `r` from `p`, tangent to the
/// boundary there, to the left and to the right, leaves `reg`.
fn out_by(reg: &Region, p: Point2, t: Touch, r: f64) -> f64 {
    let n = t.normal;
    let mut worst = 0.0f64;
    for side in [1.0, -1.0] {
        for k in 0..=30 {
            let a = f64::from(k) * std::f64::consts::FRAC_PI_2 / 30.0;
            let (along, up) = (side * r * a.sin(), r * (1.0 - a.cos()));
            let q = Point2::new(p.x + up * n.x - along * n.y, p.y + up * n.y + along * n.x);
            if !reg.contains(q) {
                let e = nearest_on_boundary(reg, q);
                worst = worst.max((e.x - q.x).hypot(e.y - q.y));
            }
        }
    }
    worst
}

/// Every boundary point of `o` has its disc, and the arcs of 0.9 of the
/// radius and of the radius itself stay inside: the worst miss (mm).
fn guaranteed(name: &str, o: &Opening) -> f64 {
    let mut worst = 0.0f64;
    for p in boundary(&o.area) {
        let Some(t) = o.touch(p) else {
            let c = nearest_on_boundary(&o.core, p);
            panic!("{name}: no disc of {} touches {p:?}: the nearest is {:.5} off", o.radius, (c.x - p.x).hypot(c.y - p.y) - o.radius);
        };
        for share in [0.9, 1.0] {
            let d = out_by(&o.area, p, t, share * o.radius);
            assert!(d <= OPENING_TOL, "{name}: the arc of {share} x {} from {p:?} leaves the area by {d:.5}", o.radius);
            worst = worst.max(d);
        }
    }
    worst
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn every_boundary_point_of_the_legal_centres_holds_a_lead_of_the_minimum_radius() {
    let mut seen = 0;
    for rho in [0.3, 1.0, 2.0, 5.0] {
        let tune = AdaptiveTune { min_radius: Some(rho), ..AdaptiveTune::NONE };
        for (name, map) in fixture_maps(tune) {
            // No disc fits a fixture's whole area only where none is left.
            let Ok(map) = map else { continue };
            let o = map.round.as_ref().expect("a minimum radius opens the centres");
            assert!(o.area.difference(&map.legal).expect("geometry").area() == 0.0 && !o.area.is_empty(), "{name}: the passes' own centres");
            let worst = guaranteed(&format!("{name} at {rho}"), o);
            println!("{name} at {rho}: worst miss {worst:.5} mm");
            seen += 1;
        }
    }
    assert!(seen >= 80, "only {seen} areas judged");
}

#[test]
fn an_opening_without_a_minimum_radius_would_fail_the_guarantee() {
    for (name, map) in fixture_maps(AdaptiveTune::NONE).into_iter().filter(|(n, _)| n.starts_with('P')).take(1) {
        let legal = map.expect("map").legal;
        let sharp = Opening { core: legal.offset_round(-2.0, fine(2.0)).expect("core"), area: legal, radius: 2.0 };
        assert!(boundary(&sharp.area).into_iter().any(|p| sharp.touch(p).is_none()), "{name}: its corners hold no disc");
    }
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![l]).expect("region")
}

/// A neck of centres narrower than twice the radius is closed off, at its
/// mouths by an arc; one a hair wider stays open.
#[test]
fn a_neck_narrower_than_the_disc_is_closed_off() {
    let rooms = rect(0.0, 0.0, 20.0, 20.0).union(&rect(40.0, 0.0, 60.0, 20.0)).expect("rooms");
    for (half, open) in [(1.0, false), (1.99, false), (2.01, true)] {
        let a = rooms.union(&rect(19.0, 10.0 - half, 41.0, 10.0 + half)).expect("neck");
        let o = Opening::new(&a, 2.0, &a).expect("opens");
        assert_eq!(o.area.contains(Point2::new(30.0, 10.0)), open, "a neck {} wide", 2.0 * half);
        assert_eq!(o.area.loops().len(), if open { 1 } else { 2 });
        guaranteed("neck", &o);
    }
}
