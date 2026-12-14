//! V3 (2D Adaptive plan 3.7): a descent that its emitter stated as
//! `Descent { in_air: true }` and that meets standing stock holds the post
//! (a plunge, a helix whose sweep clips the block edge). The same plunge
//! outside the stock, tagged `in_air: false`, or into a column an earlier
//! cut cleared stays clean.
//!
//! Provenance: our own fixture; no vendor material.
//!
//! Gate map: covers camcraft_sim::verify (air_descent, feed_link, engine, warning).

use camcraft_sim::cl::{ArcMove, ArcPlane, Move, MoveKind, MoveRole, RoleSpan, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::Point3;
use camcraft_sim::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

fn rect(h: f64) -> Region {
    let l = Loop::new(vec![Point2::new(-h, -h), Point2::new(h, -h), Point2::new(h, h), Point2::new(-h, h)]);
    match l.and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("rect: {e:?}"),
    }
}

fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move {
        rotary: None,
        kind: MoveKind::Feed,
        from: Point3::new(a.0, a.1, a.2),
        to: Point3::new(b.0, b.1, b.2),
        feed: Some(300.0),
        arc: None,
        axis: None,
    }
}

/// The (V3) convictions of `moves`, tagged by `roles`, over a 30 x 30 block
/// whose top is Z 26.
fn judged(moves: Vec<Move>, roles: Vec<RoleSpan>) -> Vec<Warning> {
    let p = Toolpath { roles, moves, cycles: Vec::new(), notes: Vec::new(), comps: Vec::new(), threads: Vec::new(), probes: Vec::new(), breaks: Vec::new(), plasma: None };
    let (region, footprint) = (rect(40.0), rect(15.0));
    let tool = ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 30.0, shank_radius: 5.0, shank_len: 20.0, holder_radius: 5.0, holder_len: 1.0 };
    let cx = VerifyContext {
        region: &region,
        stock: Some(&footprint),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 26.0,
        clearance_z: 46.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        ..Default::default()
    };
    verify(&p, &cx).into_iter().filter(|w| matches!(w, Warning::AirDescentHitsStock { .. })).collect()
}

fn span(first: usize, last: usize, role: MoveRole) -> RoleSpan {
    RoleSpan { first, last, role }
}

const AIR: MoveRole = MoveRole::Descent { in_air: true };

#[test]
fn air_plunge_onto_untouched_stock_blocks_the_post() {
    let w = judged(vec![feed((0.0, 0.0, 30.0), (0.0, 0.0, 10.0))], vec![span(0, 0, AIR)]);
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(w[0].blocks_post());
    let Warning::AirDescentHitsStock { mm, .. } = w[0] else { panic!("{w:?}") };
    assert!(mm.is_finite() && mm > 1.0, "{mm}");
    let back = serde_json::to_string(&w[0]).and_then(|j| serde_json::from_str::<Warning>(&j));
    assert!(matches!(back, Ok(Warning::AirDescentHitsStock { at: 0, .. })), "{back:?}");
}

/// A helix (two half-turn arcs falling) centred outside the block whose
/// sweep (radius 5 disc) clips the block edge at x = 15.
#[test]
fn air_helix_clipping_the_block_edge_blocks_the_post() {
    let mut a = feed((19.0, 0.0, 30.0), (21.0, 0.0, 20.0));
    a.arc = Some(ArcMove { center: Point2::new(20.0, 0.0), ccw: true, plane: ArcPlane::Xy });
    let mut b = feed((21.0, 0.0, 20.0), (19.0, 0.0, 10.0));
    b.arc = Some(ArcMove { center: Point2::new(20.0, 0.0), ccw: true, plane: ArcPlane::Xy });
    let w = judged(vec![a, b], vec![span(0, 1, AIR)]);
    // One finding per move: both half turns clip the edge.
    assert_eq!(w.len(), 2, "{w:?}");
    assert!(w.iter().all(Warning::blocks_post));
}

/// A seat helix widened far past its proved disc, into the middle of the
/// block: the tag says what the descent is for, so it is judged whole and
/// blocks (the hand-built stand-in for a seat descent that strays).
#[test]
fn air_helix_widened_into_stock_blocks_the_post() {
    let mut a = feed((0.0, 0.0, 30.0), (8.0, 0.0, 20.0));
    a.arc = Some(ArcMove { center: Point2::new(4.0, 0.0), ccw: true, plane: ArcPlane::Xy });
    let mut b = feed((8.0, 0.0, 20.0), (0.0, 0.0, 10.0));
    b.arc = Some(ArcMove { center: Point2::new(4.0, 0.0), ccw: true, plane: ArcPlane::Xy });
    let w = judged(vec![a, b], vec![span(0, 1, AIR)]);
    assert_eq!(w.len(), 2, "{w:?}");
    assert!(w.iter().all(Warning::blocks_post));
}

#[test]
fn air_plunge_outside_the_stock_is_clean() {
    let w = judged(vec![feed((30.0, 0.0, 30.0), (30.0, 0.0, 10.0))], vec![span(0, 0, AIR)]);
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn plunge_stated_not_in_air_is_not_judged_here() {
    let w = judged(vec![feed((0.0, 0.0, 30.0), (0.0, 0.0, 10.0))], vec![span(0, 0, MoveRole::Descent { in_air: false })]);
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn air_plunge_into_a_cleared_column_is_clean() {
    let moves = vec![feed((-12.0, 0.0, 10.0), (12.0, 0.0, 10.0)), feed((0.0, 0.0, 30.0), (0.0, 0.0, 10.0))];
    let w = judged(moves, vec![span(0, 0, MoveRole::Cut), span(1, 1, AIR)]);
    assert!(w.is_empty(), "{w:?}");
}

/// A vertical arc posted as short sloped lines, level at `x` and running to -X.
fn landing(x: f64) -> Vec<Move> {
    let at = |k: usize| {
        let a = std::f64::consts::FRAC_PI_2 * k as f64 / 12.0;
        (x + a.cos(), 0.0, 11.0 - a.sin())
    };
    std::iter::once(feed((x + 1.0, 0.0, 30.0), at(0))).chain((0..12).map(|k| feed(at(k), at(k + 1)))).collect()
}

/// The disc reaches the block's edge (X 15) only where the arc runs under it:
/// each sloped line is judged at its own place and height.
#[test]
fn a_sloped_landing_is_judged_where_it_goes() {
    let w = judged(landing(20.5), vec![span(0, 12, AIR)]);
    assert!(w.is_empty(), "in the air: {w:?}");
    let w = judged(landing(19.5), vec![span(0, 12, AIR)]);
    assert!(!w.is_empty() && w.iter().all(Warning::blocks_post), "{w:?}");
    assert!(w.iter().all(|w| matches!(w, Warning::AirDescentHitsStock { at, .. } if *at > 1)), "the stem is clear: {w:?}");
}
