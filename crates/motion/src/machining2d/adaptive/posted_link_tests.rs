//! The planned chords are the posted chords: the plan's crossing law
//! (`guard`) and the verifier's law (a) are one predicate, so a path may
//! cross only where a link posts something else than the plan read. Two
//! such places, each from the 2D Adaptive acceptance fixture ACC-2
//! (a solid heptagon in square stock): a link landing a rounding beside
//! its pass's start, and a link crossing itself. Ours.

use super::lift_link::{LinkLaw, Return, crosses_itself, legs};
use super::lift_split::Piece;
use super::lift_swept::Swept;
use super::raster::Raster;
use crate::cl::{MoveKind, PathBuilder, Toolpath};
use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::Point3;
use crate::machining2d::microlift::link_at;
use crate::verify::crossed_pairs;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

/// `first` cut at Z 0, the link `ret` from its end, then `next`.
fn posted(first: &[Point2], ret: &Return, next: &[Point2]) -> Toolpath {
    let mut b = PathBuilder::new(Point3::new(first[0].x, first[0].y, 0.0));
    let feed = |b: &mut PathBuilder, w: &[Point2]| {
        for q in &w[1..] {
            b.push(MoveKind::Feed, Point3::new(q.x, q.y, 0.0), Some(500.0));
        }
    };
    feed(&mut b, first);
    link_at(&mut b, ret, 0.0, 10.0, 500.0);
    feed(&mut b, next);
    b.finish()
}

/// Moves 11086 to 11145 of ACC-2: two passes along one part wall, the
/// second from a vertex of the first. The link landed on the lattice point
/// 0.4 nm beside that vertex, so the second pass's first chord crossed the
/// first pass, which the plan had only touched.
#[test]
fn a_pass_starts_exactly_where_it_was_planned() {
    let ride = [p(-13.863246, -30.93096), p(-14.192359364093669, -30.721523820782718), p(-15.006574, -30.203387), p(-15.498531, -29.961285), p(-15.0, -25.0)];
    let next = [ride[1], p(-14.521481387791795, -30.512082624402854), ride[2]];
    let ret = Return { lift: 0.3, high: false, up: Vec::new(), via: vec![p(-13.0, -29.0)], down: vec![ride[0], ride[1]] };
    let path = posted(&ride, &ret, &next);
    assert!(path.moves.iter().any(|m| m.from.x == next[0].x && m.to.x == next[1].x), "the first chord as planned");
    assert_eq!(crossed_pairs(&path, 0.01), Vec::<[usize; 2]>::new());
    // A pass truly across the ride is still a crossing.
    let across = [ride[1], p(-14.3, -31.0), p(-15.2, -29.0)];
    assert!(!crossed_pairs(&posted(&ride, &ret, &across), 0.01).is_empty());
}

/// Moves 10059 to 10061 of ACC-2 under Trochoidal: up along the tail, back
/// over it and down a lead on the same wall: the climb and the descent
/// cross within the heights they share.
#[test]
fn a_return_that_crosses_itself_is_not_taken() {
    let first = [p(24.946153, 22.898225), p(25.346153, 22.031559)];
    let end = p(25.838006, 20.965876);
    let ret = Return { lift: 0.3, high: false, up: vec![p(25.746152, 21.164892)], via: Vec::new(), down: vec![p(25.451128, 21.804111), end] };
    assert!(crosses_itself(&legs(first[1], &ret)));
    assert!(!crossed_pairs(&posted(&first, &ret, &[end, p(25.859442, 20.91943)]), 0.01).is_empty(), "the verifier says so too");
    let up = Return { up: Vec::new(), ..ret };
    assert!(!crosses_itself(&legs(first[1], &up)), "straight up, across and down crosses nothing");

    // The same shape in a channel cleared along y = 20 to 22: a return is
    // found, and it does not cross itself.
    let rect = |x0, y0, x1, y1| Loop::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]).and_then(|l| Region::new(vec![l])).expect("rectangle");
    let mut ras = Raster::from_region(&rect(0.0, 0.0, 60.0, 40.0), 0.1, 5.0).expect("raster");
    let rim = crate::quality::rim_for(10.0, 0.1);
    ras.walk(&[p(5.0, 20.0), p(55.0, 20.0)], 5.0, rim, 0.5);
    ras.walk(&[p(55.0, 22.0), p(5.0, 22.0)], 5.0, rim, 0.5);
    let (center, swept) = (rect(5.0, 5.0, 55.0, 35.0), Swept::new(5.0));
    let law = LinkLaw { ras: &ras, center: &center, links: &[], swept: &swept, stock: None, r: 5.0, rim, step: 0.5, bite: crate::load::deg_at_rim(0.005, 10.0, rim), orbit: (p(0.0, 0.0), 0.0), lift: super::lift::MICROLIFT, reach: 0.0 };
    let (at, start) = (p(20.0, 21.0), p(21.3, 20.999_999));
    let tail = [at, p(20.9, 21.0)];
    let piece = Piece { pts: vec![start, p(30.0, 21.0)], lead: vec![p(20.3, 21.000_001), start], tail: Vec::new(), fine: None };
    let back = Return { lift: 0.3, high: false, up: vec![tail[1]], via: Vec::new(), down: piece.lead.clone() };
    assert!(crosses_itself(&legs(at, &back)) && !law.legal(at, &back));
    let found = law.find(at, &tail, &piece, None).expect("another return");
    assert!(law.legal(at, &found), "{found:?}");
}
