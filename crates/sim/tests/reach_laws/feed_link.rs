//! V1 (2D Adaptive plan 3.7): a feed link that its emitter stated as a
//! floor link, away link or lead, and that runs through standing stock,
//! holds the post. A link at floor Z through an untouched block is
//! convicted once; the same link after cuts cleared its band, the same
//! move untagged, and a tagged link above the stock top stay clean.
//!
//! Provenance: our own fixture; no vendor material.
//!
//! Gate map: covers camcraft_sim::verify (feed_link, engine, warning).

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

/// The (V1) convictions of `moves`, tagged by `roles`, over a 30 x 30 block
/// whose top is Z 26.
fn judged(moves: Vec<Move>, roles: Vec<RoleSpan>) -> Vec<Warning> {
    judged_at(moves, roles, None)
}

/// [`judged`] with the side cut a lead may take.
fn judged_at(moves: Vec<Move>, roles: Vec<RoleSpan>, lead_load: Option<f64>) -> Vec<Warning> {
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
        lead_load,
        ..Default::default()
    };
    verify(&p, &cx).into_iter().filter(|w| matches!(w, Warning::FeedLinkInStock { .. } | Warning::LeadOverLoad { .. })).collect()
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

/// A link arc whose chord lies in a cleared band but whose bulge crosses
/// standing stock is convicted: an arc is not read by its chord.
#[test]
fn arc_link_bulging_into_stock_blocks_the_post() {
    let mut arc = feed((-10.0, 0.0, 10.0), (10.0, 0.0, 10.0));
    arc.arc = Some(ArcMove { center: Point2::new(0.0, 0.0), ccw: true, plane: ArcPlane::Xy });
    let moves = vec![feed((-12.0, 0.0, 10.0), (12.0, 0.0, 10.0)), arc];
    let w = judged(moves, vec![span(0, 0, MoveRole::Cut), span(1, 1, MoveRole::FloorLink)]);
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(w[0].blocks_post());
}

/// A move too long to march fails closed with a finite `mm`, and the
/// record round-trips through JSON (`Warning` is persisted).
#[test]
fn unmarchable_link_convicts_with_a_finite_mm_that_round_trips() {
    let w = judged(vec![feed((-1.0e9, 0.0, 10.0), (1.0e9, 0.0, 10.0))], vec![span(0, 0, MoveRole::FloorLink)]);
    assert_eq!(w.len(), 1, "{w:?}");
    let Warning::FeedLinkInStock { mm, .. } = w[0] else { panic!("{w:?}") };
    assert!(mm.is_finite(), "{mm}");
    let back = serde_json::to_string(&w[0]).and_then(|j| serde_json::from_str::<Warning>(&j));
    assert!(matches!(back, Ok(Warning::FeedLinkInStock { at: 0, .. })), "{back:?}");
}

/// The last quarter of a vertical arc of radius `rz` along +X, posted as short
/// sloped lines: straight down at `x - rz`, level at `(x, y, z)`.
fn landing(x: f64, y: f64, z: f64, rz: f64) -> Vec<Move> {
    let at = |k: usize| {
        let a = std::f64::consts::PI + std::f64::consts::FRAC_PI_2 * k as f64 / 12.0;
        (x + rz * a.cos(), y, z + rz + rz * a.sin())
    };
    (0..12).map(|k| feed(at(k), at(k + 1))).collect()
}

/// A cut band at `z`, then the landing: what the link laws say of it.
fn landed(z: f64, y: f64) -> Vec<Warning> {
    let mut moves = vec![feed((-12.0, 0.0, z), (12.0, 0.0, z))];
    moves.extend(landing(0.0, y, 10.0, 1.0));
    let n = moves.len() - 1;
    judged(moves, vec![span(0, 0, MoveRole::Cut), span(1, n, MoveRole::FloorLink)])
}

#[test]
fn a_vertical_arc_onto_the_cleared_floor_is_clean() {
    assert!(landed(10.0, 0.0).is_empty(), "{:?}", landed(10.0, 0.0));
}

#[test]
fn a_vertical_arc_beside_the_cleared_band_blocks_the_post() {
    let w = landed(10.0, 1.0);
    assert!(!w.is_empty() && w.iter().all(Warning::blocks_post), "{w:?}");
}

/// A skin of 0.5 mm still to cut: the sloped lines are judged at their own
/// height, so only those that go under the skin's top are named.
#[test]
fn a_vertical_arc_onto_uncut_floor_skin_blocks_only_below_the_skin() {
    let w = landed(10.5, 0.0);
    assert!(!w.is_empty() && w.len() < 12, "{w:?}");
    assert!(matches!(w[0], Warning::FeedLinkInStock { at, .. } if at > 1), "{w:?}");
}

/// The wall the film tolerance must not hide: a link past a standing wall
/// `t` thick between two cleared bands.
#[test]
fn a_link_through_a_wall_of_a_tenth_or_two_blocks_the_post() {
    for t in [0.2, 0.1] {
        let y = 5.0 + 0.5 * t;
        let moves = vec![feed((-20.0, y, 10.0), (20.0, y, 10.0)), feed((20.0, -y, 10.0), (-20.0, -y, 10.0)), feed((-10.0, 0.0, 10.0), (10.0, 0.0, 10.0))];
        let w = judged(moves, vec![span(0, 1, MoveRole::Cut), span(2, 2, MoveRole::FloorLink)]);
        assert_eq!(w.len(), 1, "wall {t}: {w:?}");
    }
    // The same wall grazed by the rim alone, 0.1 mm deep.
    let moves = vec![feed((-20.0, 0.0, 10.0), (20.0, 0.0, 10.0)), feed((-10.0, 0.1, 10.0), (10.0, 0.1, 10.0))];
    let w = judged(moves, vec![span(0, 0, MoveRole::Cut), span(1, 1, MoveRole::FloorLink)]);
    assert_eq!(w.len(), 1, "{w:?}");
}

/// A quarter arc of radius 6, level at Z 10, from the air at `(-9, ..)` past
/// the block's edge `y = -15` onto a side cut `ae` deep.
fn easing(ae: f64) -> Vec<Move> {
    let y = -20.0 + ae;
    let mut m = feed((-6.0, y - 6.0, 10.0), (0.0, y, 10.0));
    m.arc = Some(ArcMove { center: Point2::new(0.0, y - 6.0), ccw: false, plane: ArcPlane::Xy });
    vec![m]
}

const LOAD: Option<f64> = Some(0.15);

#[test]
fn a_lead_arc_that_eases_into_the_load_is_clean() {
    let lead = || vec![span(0, 0, MoveRole::Lead)];
    assert!(judged_at(easing(1.4), lead(), LOAD).is_empty(), "{:?}", judged_at(easing(1.4), lead(), LOAD));
    // With no load stated a lead may meet no stock at all.
    assert_eq!(judged_at(easing(1.4), lead(), None).len(), 1);
}

#[test]
fn a_lead_past_the_load_into_a_wall_or_a_slot_blocks_the_post() {
    let lead = |n: usize| vec![span(0, n, MoveRole::Lead)];
    let over = |w: &[Warning]| w.iter().any(|w| matches!(w, Warning::LeadOverLoad { load, limit, .. } if load > limit)) && w.iter().all(Warning::blocks_post);
    let w = judged_at(easing(3.0), lead(0), LOAD);
    assert!(over(&w), "twice the load: {w:?}");
    // Straight into the block from the air, in one line and in short ones.
    let w = judged_at(vec![feed((-21.0, 0.0, 10.0), (-10.0, 0.0, 10.0))], lead(0), LOAD);
    assert!(over(&w), "a slot: {w:?}");
    let short: Vec<Move> = (0..110).map(|k| feed((-21.0 + 0.1 * k as f64, 0.0, 10.0), (-20.9 + 0.1 * k as f64, 0.0, 10.0))).collect();
    let w = judged_at(short, lead(109), LOAD);
    assert!(over(&w), "a slot in short lines: {w:?}");
    // A wall 0.5 mm thick left across the cleared band.
    let moves = vec![feed((-20.0, 0.0, 10.0), (-5.25, 0.0, 10.0)), feed((20.0, 0.0, 10.0), (5.25, 0.0, 10.0)), feed((-8.0, 0.0, 10.0), (8.0, 0.0, 10.0))];
    let w = judged_at(moves, vec![span(0, 1, MoveRole::Cut), span(2, 2, MoveRole::Lead)], LOAD);
    assert!(over(&w), "a thin wall: {w:?}");
}

#[test]
fn a_lead_that_starts_in_stock_or_changes_height_is_no_side_cut() {
    let lead = || vec![span(0, 0, MoveRole::Lead)];
    let w = judged_at(vec![feed((0.0, -19.0, 10.0), (4.0, -19.0, 10.0))], lead(), LOAD);
    assert!(matches!(w[..], [Warning::FeedLinkInStock { at: 0, .. }]), "{w:?}");
    // The easing arc, falling: judged as a landing, so any stock blocks.
    let mut m = easing(1.0);
    m[0].from.z = 10.5;
    let w = judged_at(m, lead(), LOAD);
    assert!(matches!(w[..], [Warning::FeedLinkInStock { at: 0, .. }]), "{w:?}");
}

/// What an operation that owes its roles gets when some are lost.
fn owed(roles: Vec<RoleSpan>, owed: bool) -> Vec<Warning> {
    let moves = vec![feed((-30.0, 0.0, 10.0), (-25.0, 0.0, 10.0)), feed((-25.0, 0.0, 10.0), (10.0, 0.0, 10.0)), feed((10.0, 0.0, 10.0), (25.0, 0.0, 10.0))];
    let p = Toolpath { roles, ..Toolpath::new(moves) };
    let (region, stock) = (rect(40.0), rect(15.0));
    let tool = ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 30.0, shank_radius: 5.0, shank_len: 20.0, holder_radius: 5.0, holder_len: 1.0 };
    let cx = VerifyContext { region: &region, stock: Some(&stock), tool: &tool, mode: Mode::Area, stock_top_z: 26.0, clearance_z: 46.0, gouge_tol: 0.01, z_tol: 1e-6, roles_owed: owed, ..Default::default() };
    verify(&p, &cx).into_iter().filter(|w| matches!(w, Warning::MoveRoleMissing { .. } | Warning::FeedLinkInStock { .. })).collect()
}

/// Losing the tag cannot silence V1 where the operation owes it; a path of
/// any other operation is judged as before.
#[test]
fn a_lost_role_blocks_the_post_where_roles_are_owed() {
    let cut = |a, b| span(a, b, MoveRole::Cut);
    assert!(matches!(owed(vec![cut(0, 0), span(1, 1, MoveRole::FloorLink), cut(2, 2)], true)[..], [Warning::FeedLinkInStock { at: 1, .. }]));
    let w = owed(vec![cut(0, 0), cut(2, 2)], true);
    assert!(matches!(w[..], [Warning::MoveRoleMissing { at: 1, count: 1 }]) && w[0].blocks_post(), "{w:?}");
    assert!(matches!(owed(Vec::new(), true)[..], [Warning::MoveRoleMissing { at: 0, count: 3 }]));
    assert!(owed(Vec::new(), false).is_empty() && owed(vec![cut(0, 0)], false).is_empty());
}
