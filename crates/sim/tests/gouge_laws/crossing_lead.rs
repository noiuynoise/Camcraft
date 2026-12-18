//! Law (a) under the Steered lead law (user DE): a role-Lead feed crossing
//! an EARLIER role-Cut feed at the same planar Z is not a crossing; every
//! other pair is judged as ever, and `lead_law: None` keeps today's law.
//!
//! Gate map: covers camcraft_sim::verify (crossing).
//!
//! Provenance: our own fixtures; no vendor material.

use camcraft_sim::cl::{Move, MoveKind, MoveRole, RoleSpan, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::Point3;
use camcraft_sim::verify::{LeadLaw, Mode, ToolGeom, VerifyContext, Warning, crossed_pairs_all_lead, crossed_pairs_lead, verify};

fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move::new(MoveKind::Feed, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), Some(300.0))
}

/// Two chords crossing at (0,0); the first at Z `z0`, the second at `z1`.
fn pair(z0: f64, z1: f64, r0: Option<MoveRole>, r1: Option<MoveRole>) -> Toolpath {
    let mut roles = Vec::new();
    for (i, r) in [r0, r1].into_iter().enumerate() {
        if let Some(role) = r {
            roles.push(RoleSpan { first: i, last: i, role });
        }
    }
    Toolpath { moves: vec![feed((-5.0, 0.0, z0), (5.0, 0.0, z0)), feed((0.0, -5.0, z1), (0.0, 5.0, z1))], roles, ..Toolpath::default() }
}

fn crossings(p: &Toolpath, law: Option<LeadLaw>) -> Vec<Warning> {
    let square = |h: f64| Loop::new(vec![Point2::new(-h, -h), Point2::new(h, -h), Point2::new(h, h), Point2::new(-h, h)]);
    let region = match square(40.0).and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("region: {e:?}"),
    };
    let tool = ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 30.0, shank_radius: 5.0, shank_len: 20.0, holder_radius: 5.0, holder_len: 1.0 };
    let cx = VerifyContext { region: &region, tool: &tool, mode: Mode::Area, stock_top_z: 26.0, clearance_z: 46.0, gouge_tol: 0.01, z_tol: 1e-6, lead_law: law, ..Default::default() };
    verify(p, &cx).into_iter().filter(|w| matches!(w, Warning::Crossing { .. })).collect()
}

const LAW: Option<LeadLaw> = Some(LeadLaw { load: 0.3 });
const CUT: Option<MoveRole> = Some(MoveRole::Cut);
const LEAD: Option<MoveRole> = Some(MoveRole::Lead);

#[test]
fn a_lead_after_a_cut_at_one_z_is_exempt() {
    assert!(crossings(&pair(0.0, 0.0, CUT, LEAD), LAW).is_empty());
}

#[test]
fn without_the_law_a_lead_after_a_cut_still_crosses() {
    assert_eq!(crossings(&pair(0.0, 0.0, CUT, LEAD), None).len(), 1);
}

#[test]
fn a_cut_after_a_lead_still_crosses() {
    assert_eq!(crossings(&pair(0.0, 0.0, LEAD, CUT), LAW).len(), 1);
}

#[test]
fn lead_against_lead_floor_link_away_link_untagged_and_cut_against_cut_still_cross() {
    for (a, b) in [
        (LEAD, LEAD),
        (Some(MoveRole::FloorLink), LEAD),
        (Some(MoveRole::AwayLink), LEAD),
        (None, LEAD),
        (CUT, CUT),
        (Some(MoveRole::FloorLink), CUT),
        (CUT, Some(MoveRole::FloorLink)),
        (CUT, None),
    ] {
        assert_eq!(crossings(&pair(0.0, 0.0, a, b), LAW).len(), 1, "{a:?} then {b:?}");
    }
}

#[test]
fn a_lead_against_an_earlier_cut_at_another_z_is_nothing_as_today() {
    assert!(crossings(&pair(0.0, -1.0, CUT, LEAD), LAW).is_empty());
    assert!(crossings(&pair(0.0, -1.0, CUT, LEAD), None).is_empty());
}

#[test]
fn the_bucketed_and_all_pairs_readings_agree_with_the_exemption_on() {
    let roles = [None, CUT, LEAD, Some(MoveRole::FloorLink)];
    for (i, &r0) in roles.iter().enumerate() {
        for &r1 in &roles[i..] {
            for (a, b) in [(r0, r1), (r1, r0)] {
                for z1 in [0.0, -1.0] {
                    let p = pair(0.0, z1, a, b);
                    for lead in [false, true] {
                        assert_eq!(crossed_pairs_lead(&p, 0.01, lead), crossed_pairs_all_lead(&p, 0.01, lead), "{a:?} {b:?} z1 {z1} lead {lead}");
                    }
                }
            }
        }
    }
}
