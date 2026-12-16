//! Elevating a rapid link keeps each move's role and comp span (#2055).
//! Provenance: our own invariants; no vendor source consulted.

use super::*;
use crate::cl::{CompSide, CompSpan, MoveRole, RoleSpan};
use crate::geometry::Triangle;
use crate::verify::{AvoidItem, Cutter};

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A flat-topped slab (two triangles at `top`) over x,y in -10..10.
fn spec(top: f64) -> AvoidSpec {
    let tris = vec![
        Triangle::new(p(-10.0, -10.0, top), p(10.0, -10.0, top), p(10.0, 10.0, top)),
        Triangle::new(p(-10.0, -10.0, top), p(10.0, 10.0, top), p(-10.0, 10.0, top)),
    ];
    let cutter = Cutter {
        radius: 3.0,
        corner_r: 0.0,
        tip_angle: 0.0,
        flute_len: 15.0,
        shank_radius: 6.0,
        shank_len: 12.0,
        holder_radius: 14.0,
        holder_len: 20.0,
        body: None,
        neck: None,
        undercut: None,
    };
    AvoidSpec { items: vec![AvoidItem { label: "box".into(), tris, edges: vec![] }], cutter, clearance: 1.0 }
}

#[test]
fn elevation_keeps_the_role_and_comp_span_of_later_moves() {
    let rapid = Move::new(MoveKind::Rapid, p(-40.0, 0.0, 5.0), p(40.0, 0.0, 5.0), None);
    let feed = Move::new(MoveKind::Feed, p(40.0, 0.0, 5.0), p(40.0, 20.0, 5.0), Some(500.0));
    let mut path = Toolpath::new(vec![rapid, feed]);
    path.roles = vec![
        RoleSpan { first: 0, last: 0, role: MoveRole::AwayLink },
        RoleSpan { first: 1, last: 1, role: MoveRole::Cut },
    ];
    path.comps = vec![CompSpan {
        side: CompSide::Left,
        radius: 3.0,
        wear: false,
        first: 1,
        last: 1,
        programmed: vec![feed, feed],
    }];
    let notes = elevate_rapid_links(&mut path, &spec(8.0), None, 0.0);
    assert!(notes.is_empty(), "{notes:?}");
    assert!(path.moves.len() > 2, "the rapid was elevated");
    let last = path.moves.len() - 1;
    assert_eq!(path.moves[last].kind, MoveKind::Feed);
    assert_eq!(path.role_of(last), Some(MoveRole::Cut));
    for i in 0..last {
        assert_eq!(path.role_of(i), Some(MoveRole::AwayLink), "piece {i}");
    }
    assert_eq!((path.comps[0].first, path.comps[0].last), (last, last));
}
