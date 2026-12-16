//! 2D Adaptive acceptance (plan amendment A10): the net the whole rework is
//! judged by. Each fixture ACC-1 to ACC-6 is a synthetic part, its stock and
//! what a user picks and asks; `lower` makes it a real operation, the real
//! Generate command and post gate run, and one checker that shares no code
//! with the planner judges the posted path, check by check.
//!
//! - A pin is one fixture and one theme. A pin that fails today is ignored
//!   with the phase or amendment that mends it; that phase deletes the line.
//!   It fails where `lower` has no field for an ask, where the product
//!   refuses, where a check finds a fault, and on the Offset rings fallback
//!   whatever the theme. No pin is loosened to pass.
//! - `whole_pins` asks everything at once and holds every check.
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
use acceptance::report::holds;

// Each theme holds the part, the stock, the load, the way down and the post
// too: a path that keeps its leads by leaving stock keeps nothing.
const CLEARS: &[Check] = &[PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
const LOAD: &[Check] = CLEARS;
const AIR: &[Check] = CLEARS;
const POSTS: &[Check] = CLEARS;
const LINKS: &[Check] = &[LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
const LEADS: &[Check] = &[LeadIn, LeadOut, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
const RADIUS: &[Check] = &[MinRadius, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
const FEEDS: &[Check] = &[Feeds, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];

const NONE: Asks = Asks { lead_in: None, lead_out: None, rise_in: None, rise_out: None, min_radius: None, link_feed: None };
/// A quarter circle of 3 mm on and off each walk, and an upright one of 1 mm
/// (10% of D) before and after it.
const ARCS: Asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), rise_in: Some(1.0), rise_out: Some(1.0), ..NONE };
const TURN: Asks = Asks { min_radius: Some(2.0), ..NONE };
/// The normal leads for a least turn R: 0.9 R flat and 0.5 R upright (DG),
/// which no wall can stop.
const BOTH: Asks = Asks { min_radius: Some(2.0), lead_in: Some(1.8), lead_out: Some(1.8), ..ARCS };
const FAST: Asks = Asks { link_feed: Some(3000.0), ..NONE };
/// The user's real setup: the arcs, the least turn and the link feed at once.
const ALL: Asks = Asks { link_feed: FAST.link_feed, ..BOTH };

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P3 (A11: a film under a link holds the post)"]
fn acc1_clears() {
    holds(&acc1(), CLEARS);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P3 (A11: a film under a link holds the post)"]
fn acc1_holds_the_load() {
    holds(&acc1(), LOAD);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P3 (A11: a film under a link holds the post)"]
fn acc1_enters_in_air() {
    holds(&acc1(), AIR);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P3 (A11: a film under a link holds the post)"]
fn acc1_links_run_clear() {
    holds(&acc1(), LINKS);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc1_leads_are_arcs() {
    holds(&acc1().asking(BOTH), LEADS);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P2 (arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc1_keeps_the_min_radius() {
    holds(&acc1().asking(BOTH), RADIUS);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P3 (A11: a film under a link holds the post)"]
fn acc1_links_at_the_link_feed() {
    holds(&acc1().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P4b (inside and outside in one operation), then P3 (A11: a film under a link holds the post)"]
fn acc1_posts() {
    holds(&acc1(), POSTS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc2_clears() {
    holds(&acc2(), CLEARS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc2_holds_the_load() {
    holds(&acc2(), LOAD);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc2_enters_in_air() {
    holds(&acc2(), AIR);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc2_links_run_clear() {
    holds(&acc2(), LINKS);
}

#[test]
#[ignore = "ACC: P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc2_leads_are_arcs() {
    holds(&acc2().asking(BOTH), LEADS);
}

#[test]
#[ignore = "known fail: an arc lead-out is not supported on the old planner path (P2, A7)"]
fn acc2_keeps_the_min_radius() {
    holds(&acc2().asking(BOTH), RADIUS);
}

#[test]
#[ignore = "known fail: the Feeds check reads the FloorLink microlift settle (Z 5.3 to 5.0 at the 3000 link feed) as a Descent owed the 300 plunge feed; LinkClear and Post fail too (2 links called cuts, move 1 posted as another move: P3, A11)"]
fn acc2_links_at_the_link_feed() {
    holds(&acc2().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc2_posts() {
    holds(&acc2(), POSTS);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_clears() {
    holds(&acc3(), CLEARS);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_holds_the_load() {
    holds(&acc3(), LOAD);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_enters_in_air() {
    holds(&acc3(), AIR);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_links_run_clear() {
    holds(&acc3(), LINKS);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc3_leads_are_arcs() {
    holds(&acc3().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_keeps_the_min_radius() {
    holds(&acc3().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_links_at_the_link_feed() {
    holds(&acc3().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P5 (DA, selected stock contour) and A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3_posts() {
    holds(&acc3(), POSTS);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_clears() {
    holds(&acc3b2(), CLEARS);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_holds_the_load() {
    holds(&acc3b2(), LOAD);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_enters_in_air() {
    holds(&acc3b2(), AIR);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_links_run_clear() {
    holds(&acc3b2(), LINKS);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_leads_are_arcs() {
    holds(&acc3b2().asking(ARCS), LEADS);
}

#[test]
#[ignore = "known fail: the planner refuses it: the centre area has no room for an entry under a 2 mm minimum cutting radius"]
fn acc3b_2mm_keeps_the_min_radius() {
    holds(&acc3b2().asking(TURN), RADIUS);
}

#[test]
#[ignore = "known fail: the Feeds check reads the FloorLink microlift settle (Z 5.3 to 5.0 at the 3000 link feed) as a Descent owed the 300 plunge feed; Post fails too (move 1 posted as another move: P3, A11)"]
fn acc3b_2mm_links_at_the_link_feed() {
    holds(&acc3b2().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc3b_2mm_posts() {
    holds(&acc3b2(), POSTS);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_3mm_clears() {
    holds(&acc3b3(), CLEARS);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_3mm_holds_the_load() {
    holds(&acc3b3(), LOAD);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_3mm_enters_in_air() {
    holds(&acc3b3(), AIR);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P3 (A11: a film under a link holds the post)"]
fn acc3b_3mm_links_run_clear() {
    holds(&acc3b3(), LINKS);
}

#[test]
#[ignore = "ACC: A4 (band under D), then P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc3b_3mm_leads_are_arcs() {
    holds(&acc3b3().asking(ARCS), LEADS);
}

#[test]
#[ignore = "known fail: the planner refuses it: the Spiral path turns at 1.858 mm, under the 2 mm minimum cutting radius"]
fn acc3b_3mm_keeps_the_min_radius() {
    holds(&acc3b3().asking(TURN), RADIUS);
}

#[test]
#[ignore = "known fail: the Feeds check reads the FloorLink microlift settle (Z 5.3 to 5.0 at the 3000 link feed) as a Descent owed the 300 plunge feed; LinkClear and Post fail too (2 links called cuts, move 1 posted as another move: P3, A11)"]
fn acc3b_3mm_links_at_the_link_feed() {
    holds(&acc3b3().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post), and 4 Crossing findings"]
fn acc3b_3mm_posts() {
    holds(&acc3b3(), POSTS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc4_clears() {
    holds(&acc4(), CLEARS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc4_holds_the_load() {
    holds(&acc4(), LOAD);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc4_enters_in_air() {
    holds(&acc4(), AIR);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc4_links_run_clear() {
    holds(&acc4(), LINKS);
}

#[test]
#[ignore = "ACC: P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc4_leads_are_arcs() {
    holds(&acc4().asking(BOTH), LEADS);
}

#[test]
#[ignore = "known fail: an arc lead-out is not supported on the old planner path (P2, A7)"]
fn acc4_keeps_the_min_radius() {
    holds(&acc4().asking(BOTH), RADIUS);
}

#[test]
#[ignore = "known fail: the Feeds check reads the FloorLink microlift settle (Z 5.3 to 5.0 at the 3000 link feed) as a Descent owed the 300 plunge feed; LinkClear and Post fail too (2 links called cuts, move 1 posted as another move: P3, A11)"]
fn acc4_links_at_the_link_feed() {
    holds(&acc4().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc4_posts() {
    holds(&acc4(), POSTS);
}

#[test]
#[ignore = "ACC: P4b (over the move budget: levels leave the 2D budget), then P3 (A11: a film under a link holds the post)"]
fn acc5_clears() {
    holds(&acc5(), CLEARS);
}

#[test]
#[ignore = "ACC: P4b (the rings fallback cuts slots), then P3 (A11: a film under a link holds the post)"]
fn acc5_holds_the_load() {
    holds(&acc5(), LOAD);
}

#[test]
#[ignore = "ACC: P4b (the rings fallback goes down in stock), then P3 (A11: a film under a link holds the post)"]
fn acc5_enters_in_air() {
    holds(&acc5(), AIR);
}

#[test]
#[ignore = "ACC: P4b (the rings fallback has no links to judge), then P3 (A11: a film under a link holds the post)"]
fn acc5_links_run_clear() {
    holds(&acc5(), LINKS);
}

#[test]
#[ignore = "ACC: P4b, then P2 (A6, A7, DB, DD: arc leads), then P3 (A11: a film under a link holds the post)"]
fn acc5_leads_are_arcs() {
    holds(&acc5().asking(ARCS), LEADS);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc5_keeps_the_min_radius() {
    holds(&acc5().asking(TURN), RADIUS);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc5_links_at_the_link_feed() {
    holds(&acc5().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P4b (posts today on the rings fallback only), then P3 (A11: a film under a link holds the post)"]
fn acc5_posts() {
    holds(&acc5(), POSTS);
}
