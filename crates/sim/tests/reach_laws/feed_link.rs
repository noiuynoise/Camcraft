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
use camcraft_sim::verify::{LeadLaw, Mode, ToolGeom, VerifyContext, Warning, verify};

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
    judged_law(moves, roles, None)
        .into_iter()
        .filter(|w| matches!(w, Warning::FeedLinkInStock { .. }))
        .collect()
}

/// Every warning of `moves` under the lead law `law`.
fn judged_law(moves: Vec<Move>, roles: Vec<RoleSpan>, law: Option<LeadLaw>) -> Vec<Warning> {
    let p = Toolpath { roles, moves, cycles: Vec::new(), notes: Vec::new(), comps: Vec::new(), threads: Vec::new(), probes: Vec::new(), breaks: Vec::new(), plasma: None, skipped: 0 };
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
        lead_law: law,
        ..Default::default()
    };
    verify(&p, &cx)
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

fn lead_hits(w: &[Warning]) -> Vec<&Warning> {
    w.iter().filter(|w| matches!(w, Warning::LeadOverLoad { .. } | Warning::FeedLinkInStock { .. })).collect()
}

/// A cut along X that clears the band `y in [-10, 0]`, then a lead along X
/// at `y = 0` that meets standing stock on one side only (about half the
/// tool diameter).
fn half_lead(law: Option<LeadLaw>, lead_role: MoveRole) -> Vec<Warning> {
    let moves = vec![feed((-12.0, -5.0, 10.0), (12.0, -5.0, 10.0)), feed((-10.0, 0.0, 10.0), (10.0, 0.0, 10.0))];
    judged_law(moves, vec![span(0, 0, MoveRole::Cut), span(1, 1, lead_role)], law)
}

#[test]
fn lead_under_the_load_passes_under_the_lead_law() {
    let w = half_lead(Some(LeadLaw { load: 0.7 }), MoveRole::Lead);
    assert!(lead_hits(&w).is_empty(), "{w:?}");
}

#[test]
fn lead_over_the_load_blocks_the_post_with_its_percentage() {
    let w = half_lead(Some(LeadLaw { load: 0.3 }), MoveRole::Lead);
    let hits = lead_hits(&w);
    assert_eq!(hits.len(), 1, "{w:?}");
    let Warning::LeadOverLoad { at: 1, pct, limit_pct } = *hits[0] else { panic!("{w:?}") };
    assert!((40.0..60.0).contains(&pct) && (limit_pct - 30.0).abs() < 1e-9, "{pct} {limit_pct}");
    assert!(hits[0].blocks_post());
}

#[test]
fn the_same_lead_without_the_lead_law_is_a_v1_conviction() {
    let w = half_lead(None, MoveRole::Lead);
    assert!(lead_hits(&w).iter().all(|w| matches!(w, Warning::FeedLinkInStock { .. })) && !lead_hits(&w).is_empty(), "{w:?}");
}

#[test]
fn a_floor_link_through_stock_stays_v1_under_the_lead_law() {
    let w = half_lead(Some(LeadLaw { load: 0.9 }), MoveRole::FloorLink);
    let hits = lead_hits(&w);
    assert!(!hits.is_empty() && hits.iter().all(|w| matches!(w, Warning::FeedLinkInStock { .. })), "{w:?}");
}

#[test]
fn a_lead_in_air_says_nothing_under_the_lead_law() {
    let w = judged_law(vec![feed((-10.0, 0.0, 30.0), (10.0, 0.0, 30.0))], vec![span(0, 0, MoveRole::Lead)], Some(LeadLaw { load: 0.0 }));
    assert!(lead_hits(&w).is_empty(), "{w:?}");
}

#[test]
fn a_lead_law_it_cannot_read_fails_closed_to_v1() {
    for load in [f64::NAN, f64::INFINITY, -0.5] {
        let w = half_lead(Some(LeadLaw { load }), MoveRole::Lead);
        let hits = lead_hits(&w);
        assert!(!hits.is_empty() && hits.iter().all(|w| matches!(w, Warning::FeedLinkInStock { .. }) && w.blocks_post()), "load {load}: {w:?}");
    }
}
