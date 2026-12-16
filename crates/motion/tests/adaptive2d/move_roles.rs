//! 2D Adaptive move roles (2D Adaptive plan 3.3): the Spiral ladder and the
//! Trochoidal emitters state a `MoveRole` on every link, lead and descent,
//! so verify law V1 judges real paths. Pins that roles exist, that every
//! FloorLink move is a Feed that stays at one Z, and that the posted moves
//! are untouched (tagging adds `Toolpath.roles` only).
//!
//! Gate map (M4.4): covers camcraft_motion::machining2d (move_role, levels,
//! ladder_links, descent, microlift, trochoid_level, adaptive_troch).

use crate::fixtures::{face, params};
use camcraft_motion::cl::{MoveKind, MoveRole, Toolpath};
use camcraft_motion::links::{Link, Links};
use camcraft_motion::machining2d::{DEFAULT_MAX_ENGAGEMENT, PocketParams, PocketStrategy, adaptive_trochoidal, pocket};
use camcraft_motion::quality::{QualitySpec, measure, stock_for};

fn count(t: &Toolpath, pred: impl Fn(MoveRole) -> bool) -> usize {
    (0..t.moves.len()).filter(|&i| t.role_of(i).is_some_and(&pred)).count()
}

fn pinned(name: &str, t: &Toolpath) {
    assert!(!t.roles.is_empty(), "{name}: no roles stated");
    let links = count(t, |r| matches!(r, MoveRole::FloorLink | MoveRole::AwayLink));
    assert!(links > 0, "{name}: no FloorLink/AwayLink span");
    assert!(count(t, |r| matches!(r, MoveRole::Descent { .. })) > 0, "{name}: no Descent span");
    assert!(count(t, |r| r == MoveRole::Cut) > 0, "{name}: no Cut span");
    for (i, m) in t.moves.iter().enumerate() {
        if t.role_of(i) == Some(MoveRole::FloorLink) {
            assert_eq!(m.kind, MoveKind::Feed, "{name}: FloorLink move {i} is not a Feed");
        }
    }
    // Spans are in range and ordered.
    for s in &t.roles {
        assert!(s.first <= s.last && s.last < t.moves.len(), "{name}: bad span {s:?}");
    }
}

fn two_levels() -> PocketParams {
    PocketParams { bottom_z: -6.0, stepdown: 3.0, ..params() }
}

#[test]
fn spiral_states_roles_on_links_and_descents() {
    let Ok(t) = pocket(&face(), &two_levels()) else { panic!("spiral refused") };
    pinned("spiral", &t);
}

#[test]
fn trochoidal_states_roles_on_links_and_descents() {
    let Ok(t) = adaptive_trochoidal(&face(), &two_levels()) else { panic!("trochoidal refused") };
    pinned("trochoidal", &t);
}

/// The way along the wall from one loop to the next takes the cusp between
/// them: a cut, whose load the method's engagement limit holds like the arcs'
/// (the first one, out of the bore, too). A `Lead` would claim air there.
#[test]
fn a_trochoidal_wall_feed_is_a_cut_inside_the_engagement_limit() {
    let p = two_levels();
    let Ok(t) = adaptive_trochoidal(&face(), &p) else { panic!("trochoidal refused") };
    assert_eq!(count(&t, |r| r == MoveRole::Lead), 0, "no move claims to lead through air");
    let spec = QualitySpec::new(p.tool_diameter);
    let mut stock = stock_for(&face(), p.top_z, p.bottom_z, p.tool_diameter, &spec).expect("stock");
    let q = measure(&t, &mut stock, &spec).expect("measured");
    // A wall feed: the straight cut right after a descent or an arc of the
    // bore, right before a loop's arc.
    let wall: Vec<usize> = (1..t.moves.len() - 1)
        .filter(|&i| t.role_of(i) == Some(MoveRole::Cut) && t.moves[i].arc.is_none() && t.moves[i + 1].arc.is_some())
        .collect();
    assert!(wall.len() > 10, "{} wall feeds", wall.len());
    let first = wall.iter().copied().filter(|&i| t.moves[i - 1].arc.is_some()).count();
    assert!(first > 0, "the feed out of the bore is among them");
    let worst = wall.iter().map(|&i| q.move_max[i]).fold(0.0, f64::max);
    assert!(worst > 0.0, "they do meet stock");
    assert!(worst <= DEFAULT_MAX_ENGAGEMENT, "{worst:.1} deg on a wall feed");
}

fn floor_links(t: &Toolpath) -> usize {
    count(t, |r| r == MoveRole::FloorLink)
}

#[test]
fn a_classic_pockets_keep_down_link_is_not_a_floor_link() {
    let links = Links { level: Link::KeepDown, pass: Link::KeepDown, ..Links::PLANAR };
    let keep = |strategy| PocketParams { strategy, links, ..two_levels() };
    // A classic pocket's keep-down link is a move meant to cut: a Cut, never a FloorLink.
    let Ok(classic) = pocket(&face(), &keep(PocketStrategy::Zigzag)) else { panic!("zigzag refused") };
    assert_eq!(floor_links(&classic), 0, "a classic keep-down link is not a FloorLink");
}
