//! 2D Adaptive acceptance (plan amendment A10): the net the whole rework is
//! judged by. Each fixture ACC-1 to ACC-5 is a synthetic part, its stock and
//! what a user picks and asks; `lower` makes it a real operation, the real
//! Generate command and post gate run, and one checker that shares no code
//! with the planner judges the posted path, check by check.
//!
//! - A pin is one fixture and one theme. A pin that fails today is ignored
//!   with the phase or amendment that mends it; that phase deletes the line.
//!   It fails where `lower` has no field for an ask, where the product
//!   refuses, where a check finds a fault, and on the Offset rings fallback
//!   whatever the theme. No pin is loosened to pass.
//! - A probe is today's nearest road to the same cut. `baseline` prints every
//!   road and check as `ACC|` rows and pins which checks fail: when a row
//!   moves, the change that moved it says why.
//! - The checker's own tests put a defect into a good hand-built path for
//!   each check (`acceptance::check_tests`).
//!
//! Run the pins in release: `cargo test --release --locked -p camcraft-app
//! --test adaptive_acceptance -- --include-ignored --nocapture`.
//!
//! Gate map: covers app::operation (generate, boundary, pass_start_stock),
//! app::commands (create, edit, generate), app::posting (post gate),
//! motion::machining2d (adaptive_auto_air, pocket_air_seat, zones, levels,
//! move_role), sim::verify (blocks_post, V1).
//! Provenance: our own acceptance laws and synthetic parts; no user part and
//! no vendor material consulted.

mod acceptance;

use acceptance::check::Check::{self, *};
use acceptance::fixture::{Asks, acc1, acc2, acc3, acc3b2, acc3b3, acc4, acc5};
use acceptance::probes::{Area, Probe};
use acceptance::report::holds;
use acceptance::run::{Outcome, run_by};
use camcraft_app::cl::MoveRole;
use camcraft_app::machining2d::{AdaptiveMethod, PassStart};

const CLEARS: &[Check] = &[PartClear, AreaLeft, Strategy];
const LOAD: &[Check] = &[Load];
const AIR: &[Check] = &[DescentInAir];
const LINKS: &[Check] = &[LinkClear];
const LEADS: &[Check] = &[LeadIn, LeadOut, LinkClear, PartClear];
const RADIUS: &[Check] = &[MinRadius, AreaLeft];
const FEEDS: &[Check] = &[Feeds];
const POSTS: &[Check] = &[Post];

/// A quarter circle of 3 mm on and off each walk.
const ARCS: Asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), min_radius: None, link_feed: None };
const TURN: Asks = Asks { lead_in: None, lead_out: None, min_radius: Some(2.0), link_feed: None };
const FAST: Asks = Asks { lead_in: None, lead_out: None, min_radius: None, link_feed: Some(3000.0) };

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation)"]
fn acc1_clears() {
    holds(&acc1(), CLEARS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation)"]
fn acc1_holds_the_load() {
    holds(&acc1(), LOAD);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation)"]
fn acc1_enters_in_air() {
    holds(&acc1(), AIR);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation)"]
fn acc1_links_run_clear() {
    holds(&acc1(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation), then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc1_leads_are_arcs() {
    holds(&acc1().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation)"]
fn acc1_keeps_the_min_radius() {
    holds(&acc1().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation)"]
fn acc1_links_at_the_link_feed() {
    holds(&acc1().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P4b (inside and outside in one operation, then P3 (A11: a film under a link holds the post)"]
fn acc1_posts() {
    holds(&acc1(), POSTS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc2_clears() {
    holds(&acc2(), CLEARS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc2_holds_the_load() {
    holds(&acc2(), LOAD);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc2_enters_in_air() {
    holds(&acc2(), AIR);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc2_links_run_clear() {
    holds(&acc2(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc2_leads_are_arcs() {
    holds(&acc2().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc2_keeps_the_min_radius() {
    holds(&acc2().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc2_links_at_the_link_feed() {
    holds(&acc2().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop, then P3 (A11: a film under a link holds the post)"]
fn acc2_posts() {
    holds(&acc2(), POSTS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D)"]
fn acc3_clears() {
    holds(&acc3(), CLEARS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D)"]
fn acc3_holds_the_load() {
    holds(&acc3(), LOAD);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D)"]
fn acc3_enters_in_air() {
    holds(&acc3(), AIR);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D)"]
fn acc3_links_run_clear() {
    holds(&acc3(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D), then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc3_leads_are_arcs() {
    holds(&acc3().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D)"]
fn acc3_keeps_the_min_radius() {
    holds(&acc3().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D)"]
fn acc3_links_at_the_link_feed() {
    holds(&acc3().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), P5 (DA, selected stock contour) and A4 (band under D, then P3 (A11: a film under a link holds the post)"]
fn acc3_posts() {
    holds(&acc3(), POSTS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_2mm_clears() {
    holds(&acc3b2(), CLEARS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_2mm_holds_the_load() {
    holds(&acc3b2(), LOAD);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_2mm_enters_in_air() {
    holds(&acc3b2(), AIR);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_2mm_links_run_clear() {
    holds(&acc3b2(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D), then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc3b_2mm_leads_are_arcs() {
    holds(&acc3b2().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_2mm_keeps_the_min_radius() {
    holds(&acc3b2().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_2mm_links_at_the_link_feed() {
    holds(&acc3b2().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D, then P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_posts() {
    holds(&acc3b2(), POSTS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_3mm_clears() {
    holds(&acc3b3(), CLEARS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_3mm_holds_the_load() {
    holds(&acc3b3(), LOAD);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_3mm_enters_in_air() {
    holds(&acc3b3(), AIR);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_3mm_links_run_clear() {
    holds(&acc3b3(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D), then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc3b_3mm_leads_are_arcs() {
    holds(&acc3b3().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_3mm_keeps_the_min_radius() {
    holds(&acc3b3().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D)"]
fn acc3b_3mm_links_at_the_link_feed() {
    holds(&acc3b3().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop) and A4 (band under D, then P3 (A11: a film under a link holds the post)"]
fn acc3b_3mm_posts() {
    holds(&acc3b3(), POSTS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc4_clears() {
    holds(&acc4(), CLEARS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc4_holds_the_load() {
    holds(&acc4(), LOAD);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc4_enters_in_air() {
    holds(&acc4(), AIR);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc4_links_run_clear() {
    holds(&acc4(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop), then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc4_leads_are_arcs() {
    holds(&acc4().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc4_keeps_the_min_radius() {
    holds(&acc4().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop)"]
fn acc4_links_at_the_link_feed() {
    holds(&acc4().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: S1 (A1-A3, machining side per loop, then P3 (A11: a film under a link holds the post)"]
fn acc4_posts() {
    holds(&acc4(), POSTS);
}

#[test]
#[ignore = "ACC: P4b (over the move budget: levels leave the 2D budget)"]
fn acc5_clears() {
    holds(&acc5(), CLEARS);
}

#[test]
#[ignore = "ACC: P4b (the rings fallback cuts slots)"]
fn acc5_holds_the_load() {
    holds(&acc5(), LOAD);
}

#[test]
#[ignore = "ACC: P4b (the rings fallback goes down in stock)"]
fn acc5_enters_in_air() {
    holds(&acc5(), AIR);
}

#[test]
#[ignore = "ACC: P4b (the rings fallback has no links to judge)"]
fn acc5_links_run_clear() {
    holds(&acc5(), LINKS);
}

#[test]
#[ignore = "ACC: P4b, then P2 (A6, A7, DB: arc lead-in and lead-out)"]
fn acc5_leads_are_arcs() {
    holds(&acc5().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: P4b"]
fn acc5_keeps_the_min_radius() {
    holds(&acc5().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: P4b"]
fn acc5_links_at_the_link_feed() {
    holds(&acc5().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P4b (posts today on the rings fallback only), then P3 (A11: a film under a link holds the post)"]
fn acc5_posts() {
    holds(&acc5(), POSTS);
}

/// The arc leads on a road that runs today (the whole part picked, Auto,
/// Spiral): every walk starts and ends on its arc or is counted in the one
/// `LeadStraight` warning, and the leads bring no new kind of finding that
/// holds the post. Judged by the path's roles and the verifier alone.
#[test]
fn acc2_whole_part_leads_are_arcs_or_counted() {
    let road = Probe { area: Area::WholePart, start: PassStart::Auto, method: AdaptiveMethod::Spiral };
    let made = |f: &acceptance::fixture::Fixture| match run_by(f, |w, f| road.lower(w, f)) {
        Outcome::Made(m) => m,
        other => panic!("{other:?}"),
    };
    let kinds = |m: &acceptance::run::Made| -> std::collections::BTreeSet<String> { m.warnings.iter().filter(|w| w.1).map(|w| w.0.split([' ', ':', '{']).next().unwrap_or_default().to_owned()).collect() };
    let (bare, led) = (made(&acc2()), made(&acc2().asking(ARCS)));
    let count = |role: MoveRole| (0..led.path.moves.len()).filter(|&i| led.path.role_of(i) == Some(role) && (role == MoveRole::Lead || i == 0 || led.path.role_of(i - 1) != Some(role))).count();
    let (leads, walks) = (count(MoveRole::Lead), count(MoveRole::Cut));
    let straight: usize = led.warnings.iter().filter_map(|w| w.0.split("LeadStraight { at: ").nth(1)?.split("arcs: ").nth(1)?.split(',').next()?.parse::<usize>().ok()).sum();
    println!("LEADS|ACC-2|walks {walks}|arcs {leads}|straight {straight}|holds the post: {:?}, without leads {:?}", kinds(&led), kinds(&bare));
    assert!((0..led.path.moves.len()).filter(|&i| led.path.role_of(i) == Some(MoveRole::Lead)).all(|i| led.path.moves[i].arc.is_some()), "a lead is an arc");
    assert!(leads * 10 >= walks * 18, "{leads} arcs on {walks} walks");
    assert!(kinds(&led).is_subset(&kinds(&bare)), "{:?} against {:?}", kinds(&led), kinds(&bare));
}
