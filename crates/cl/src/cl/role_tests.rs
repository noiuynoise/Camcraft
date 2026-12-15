//! The move-role side-table's laws: the builder tags and merges, `role_of`
//! answers, a transform keeps the roles it can map and clears the rest.

use super::*;
use crate::cl::transform::translate;
use crate::cl::transform::copies;
use crate::cl::{MoveKind, PathBuilder};
use crate::geometry::Point3;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn tagged() -> Toolpath {
    let mut b = PathBuilder::new(p(0.0, 0.0, 10.0));
    b.push(MoveKind::Rapid, p(0.0, 0.0, 5.0), None); // untagged
    b.set_role(Some(MoveRole::Descent { in_air: false }));
    b.push(MoveKind::Feed, p(0.0, 0.0, 0.0), Some(100.0));
    b.set_role(Some(MoveRole::Cut));
    b.push(MoveKind::Feed, p(10.0, 0.0, 0.0), Some(300.0));
    b.push(MoveKind::Feed, p(10.0, 10.0, 0.0), Some(300.0));
    b.set_role(None);
    b.push(MoveKind::Rapid, p(10.0, 10.0, 10.0), None);
    b.push(MoveKind::Rapid, p(0.0, 0.0, 10.0), None);
    b.finish()
}

#[test]
fn the_builder_merges_consecutive_moves_of_one_role() {
    let tp = tagged();
    assert_eq!(
        tp.roles,
        vec![
            RoleSpan { first: 1, last: 1, role: MoveRole::Descent { in_air: false } },
            RoleSpan { first: 2, last: 3, role: MoveRole::Cut },
        ]
    );
}

#[test]
fn role_of_answers_by_move_and_none_when_untagged() {
    let tp = tagged();
    assert_eq!(tp.role_of(0), None);
    assert_eq!(tp.role_of(1), Some(MoveRole::Descent { in_air: false }));
    assert_eq!(tp.role_of(3), Some(MoveRole::Cut));
    assert_eq!(tp.role_of(4), None);
    assert_eq!(tp.role_of(99), None);
}

#[test]
fn an_untagged_builder_leaves_the_table_empty() {
    let mut b = PathBuilder::new(p(0.0, 0.0, 0.0));
    b.push(MoveKind::Feed, p(1.0, 0.0, 0.0), Some(100.0));
    assert!(b.finish().roles.is_empty());
}

#[test]
fn a_translate_keeps_the_roles_one_to_one() {
    let tp = tagged();
    let out = translate(&tp, [5.0, 0.0, 0.0]).expect("shifts");
    assert_eq!(out.roles, tp.roles);
}

#[test]
fn a_copy_join_offsets_the_roles_of_each_copy() {
    let tp = tagged();
    let n = tp.moves.len();
    let out = copies(&tp, &[[0.0; 3], [40.0, 0.0, 0.0]], 25.0).expect("joins");
    assert_eq!(out.roles.len(), 4);
    assert_eq!(out.roles[..2], tp.roles[..]);
    let off = n + out.moves.len() - 2 * n; // copy 2 starts after the link
    assert_eq!(out.roles[2].first, tp.roles[0].first + off);
    assert_eq!(out.roles[3].last, tp.roles[1].last + off);
    assert_eq!(out.role_of(off + 2), Some(MoveRole::Cut));
}

#[test]
fn remap_spans_moves_each_span_onto_the_pieces_of_its_moves() {
    let mut tp = tagged(); // 6 moves: untagged, Descent, Cut, Cut, untagged, untagged
    let before = tp.roles.clone();
    // move 0 becomes 3 moves, the rest stay one each.
    let ranges: Vec<(usize, usize)> =
        std::iter::once((0, 2)).chain((1..6).map(|i| (i + 2, i + 2))).collect();
    tp.remap_spans(&ranges);
    assert_eq!(tp.roles.len(), before.len());
    for (n, o) in tp.roles.iter().zip(&before) {
        assert_eq!((n.first, n.last, n.role), (o.first + 2, o.last + 2, o.role));
    }
    // a span that covered an expanded move grows to cover all its pieces
    let mut tp2 = tagged();
    tp2.roles = vec![RoleSpan { first: 0, last: 1, role: MoveRole::AwayLink }];
    tp2.remap_spans(&ranges);
    assert_eq!((tp2.roles[0].first, tp2.roles[0].last), (0, 3));
}
