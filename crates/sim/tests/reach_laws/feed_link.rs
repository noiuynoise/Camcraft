//! V1 (2D Adaptive plan 3.7): a feed link that its emitter stated as a
//! floor link, away link or lead, and that runs through standing stock,
//! holds the post. A link at floor Z through an untouched block is
//! convicted once; the same link after cuts cleared its band, the same
//! move untagged, and a tagged link above the stock top stay clean.
//!
//! Provenance: our own fixture; no vendor material.
//!
//! Gate map: covers camcraft_sim::verify (feed_link, engine, warning).

use camcraft_sim::cl::{Move, MoveKind, MoveRole, RoleSpan, Toolpath};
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

/// The (V1) convictions of `moves`, tagged by `roles`, over a 30 x 30 block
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
    verify(&p, &cx).into_iter().filter(|w| matches!(w, Warning::FeedLinkInStock { .. })).collect()
}

fn span(first: usize, last: usize, role: MoveRole) -> RoleSpan {
    RoleSpan { first, last, role }
}

#[test]
fn floor_link_through_untouched_stock_blocks_the_post() {
    let w = judged(vec![feed((-10.0, 0.0, 10.0), (10.0, 0.0, 10.0))], vec![span(0, 0, MoveRole::FloorLink)]);
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(w[0].blocks_post());
}

#[test]
fn link_over_a_cleared_band_is_clean() {
    let moves = vec![feed((-12.0, 0.0, 10.0), (12.0, 0.0, 10.0)), feed((-10.0, 0.0, 10.0), (10.0, 0.0, 10.0))];
    let w = judged(moves, vec![span(0, 0, MoveRole::Cut), span(1, 1, MoveRole::FloorLink)]);
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn untagged_link_is_never_judged() {
    let w = judged(vec![feed((-10.0, 0.0, 10.0), (10.0, 0.0, 10.0))], Vec::new());
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn tagged_link_above_the_stock_is_clean() {
    let w = judged(vec![feed((-10.0, 0.0, 30.0), (10.0, 0.0, 30.0))], vec![span(0, 0, MoveRole::AwayLink)]);
    assert!(w.is_empty(), "{w:?}");
}
