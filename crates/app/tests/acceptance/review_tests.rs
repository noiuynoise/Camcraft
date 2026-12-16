//! The bad paths that once passed the checker (its independent review): each
//! one must now be named, by the check that owns it.
//! Provenance: hand-built paths of our own.

use super::check::{Check, Verdict};
use super::check_tests::{AWAY, CORNER, DOWN, FEED, LEAD_IN, LEAD_OUT, LINK, SIDE, Step, arc, fails, fixture, good, line, made, verdict};
use super::fixture::{Asks, Fixture, acc6};
use super::lead_tests::{passes, says};
use camcraft_app::cl::MoveRole::{self, AwayLink, Cut, Descent, FloorLink, Lead};

fn cut(x: f64, y: f64) -> Step {
    line(Cut, x, y, 0.0, FEED)
}

/// 1: a level dropped, so that the next cuts at twice the depth asked.
#[test]
fn a_dropped_level_cuts_too_deep() {
    let f = Fixture { stepdown: 5.0, ..fixture() };
    says(&f, &good(), Check::Load, "taller than the stepdown 5.00, the first: 10.00 mm");
    passes(&Fixture { stepdown: 9.995, ..fixture() }, &good(), &[Check::Load]);
    // With the level before it, the last one is right.
    let mut s: Vec<Step> = good().into_iter().map(|s| Step { to: (s.to.0, s.to.1, s.to.2.max(5.0)), ..s }).collect();
    s.push(Step { role: None, rapid: true, to: (23.0, -25.0, 12.0), arc: None, feed: 0.0 });
    s.extend(good());
    passes(&f, &s, &[Check::Load, Check::AreaLeft, Check::LeadIn, Check::LeadOut]);
}

/// 2: a feed with no role, and a link that is called a cut.
#[test]
fn a_link_without_its_role_is_named() {
    let mut s = good();
    s[AWAY].role = None;
    says(&fixture(), &s, Check::LinkClear, "1 feed moves have no role");
    let mut s = good();
    s[LEAD_OUT].role = None;
    says(&fixture(), &s, Check::LinkClear, "have no role");
    // Off the side, round in the air and back on it, all of it "cut".
    let plain = Fixture { asks: Asks::default(), ..fixture() };
    let mut s = good();
    s[SIDE] = cut(15.0, 0.0);
    s.splice(CORNER..CORNER, [cut(22.0, 0.0), cut(22.0, 1.0), cut(15.0, 1.0), cut(15.0, 10.0)]);
    says(&plain, &s, Check::LinkClear, "links are called cuts");
    passes(&plain, &good(), &[Check::LinkClear]);
}

/// 3: the hole of a pocket cleared by moves called descents.
#[test]
fn a_closed_pocket_takes_a_helix_and_no_dive() {
    let mut f = Fixture { climb: true, asks: Asks::default(), ..fixture() };
    f.part.wall = super::geom::rect(-30.0, -30.0, 30.0, 30.0);
    f.part.hole = Some(super::geom::rect(-15.0, -15.0, 15.0, 15.0));
    f.stock = ((-30.0, -30.0), (30.0, 30.0));
    let d = Descent { in_air: false };
    let top = |x| vec![Step { role: None, rapid: true, ..line(Cut, x, 0.0, 12.0, 0.0) }, line(d, x, 0.0, 10.0, 300.0)];
    // Half turns about the middle, each `drop` down, then one at the floor.
    let helix = |r: f64, drop: f64| {
        let mut s = top(r);
        let n = (10.0 / drop).ceil() as usize;
        let at = |k: usize| if k % 2 == 1 { -r } else { r };
        s.extend((1..=n).map(|k| Step { to: (at(k), 0.0, (10.0 - drop * k as f64).max(0.0)), feed: 300.0, ..arc(d, 0.0, 0.0, (0.0, 0.0), true) }));
        s.extend((n + 1..n + 3).map(|k| arc(Cut, at(k), 0.0, (0.0, 0.0), true)));
        s
    };
    passes(&f, &helix(2.0, 2.0), &[Check::DescentInAir]);
    says(&f, &helix(2.0, 2.5), Check::DescentInAir, "meet stock");
    says(&f, &helix(6.0, 2.0), Check::DescentInAir, "meet stock");
    says(&f, &helix(6.0, 1e-4 + 2.0), Check::Load, "stretch(es) over");
    // Straight down; then full slots called a way down, level or nearly so.
    let mut s = top(0.0);
    s.push(line(d, 0.0, 0.0, 0.0, 300.0));
    says(&f, &s, Check::DescentInAir, "meet stock");
    let mut s = helix(2.0, 2.0);
    s.extend([line(d, 9.0, 0.0, 0.0, FEED), line(d, -9.0, 0.0, 0.0, FEED)]);
    says(&f, &s, Check::Load, "stretch(es) over");
    let mut s = top(2.0);
    s.push(line(d, -9.0, 0.0, 9.9, 300.0));
    says(&f, &s, Check::DescentInAir, "meet stock");
}

/// 5: an overload in pieces, each too short to count alone.
#[test]
fn overload_in_short_pieces_adds_up() {
    // Teeth of 1 mm on the side: 1 mm long, 1 mm or 4 mm apart.
    let teeth = |gap: f64| {
        let f = Fixture { stock: ((-11.4, -80.0), (11.4, 80.0)), load: 0.06, asks: Asks::default(), ..fixture() };
        let mut s = vec![Step { role: None, rapid: true, to: (40.0, -90.0, 12.0), arc: None, feed: 0.0 }, line(Descent { in_air: true }, 40.0, -90.0, 0.0, 300.0)];
        let mut y = -78.0;
        while y < 78.0 {
            s.extend([cut(18.0, y), cut(15.6, y), cut(18.0, y)]);
            y += gap;
        }
        s.extend([cut(18.0, 90.0), cut(18.0, -90.0), cut(15.0, -90.0), cut(15.0, 90.0)]);
        (f, s)
    };
    for gap in [3.0, 8.0] {
        let (f, s) = teeth(gap);
        let v = verdict(&f, &made(&s), Check::Load);
        assert!(matches!(v, Verdict::Fail(_)), "teeth {gap} mm apart: {v:?}");
    }
}

/// 11: conventional cutting where climb is asked; a dive by rapid; and a
/// slanted rapid that is over the part while it is over it.
#[test]
fn a_reversed_lap_a_dive_by_rapid_and_a_slanted_rapid_are_read_right() {
    let g = good();
    let mut s = vec![Step { to: (23.0, -18.0, 12.0), ..g[0] }, Step { to: (23.0, -18.0, 0.0), ..g[DOWN] }];
    for i in (LEAD_IN..=LEAD_OUT).rev() {
        s.push(Step { to: g[i - 1].to, arc: g[i].arc.map(|(x, y, c)| (x, y, !c)), ..g[i] });
    }
    s.push(line(AwayLink, 26.0, -23.0, 0.0, LINK));
    fails(&fixture(), &made(&s), Check::Load, "conventional asked", &[]);
    let climb = Fixture { climb: true, ..fixture() };
    passes(&climb, &s, &[Check::Load]);
    says(&climb, &good(), Check::Load, "climb asked");
    let mut s = good();
    (s[DOWN].rapid, s[DOWN].role) = (true, None);
    says(&fixture(), &s, Check::DescentInAir, "rapid move 1 goes down to the height of the cut");
    let mut s = good();
    s[0].to = (0.0, 0.0, 12.0);
    s.insert(1, Step { to: (18.0, -23.0, 9.9), ..s[0] });
    passes(&fixture(), &s, &[Check::PartClear]);
    s[1].to.2 = 2.0;
    says(&fixture(), &s, Check::PartClear, "move 1");
}

/// 9: the feeds of the leads and of the Z parts.
#[test]
fn a_fast_lead_and_a_fast_descent_are_named() {
    for (i, words) in [(LEAD_IN, "cut move 2"), (LEAD_OUT, "cut move 10"), (DOWN, "Z move 1 (Descent)")] {
        let mut s = good();
        s[i].feed = 9000.0;
        fails(&fixture(), &made(&s), Check::Feeds, words, &[]);
    }
}

/// 8: a skin all round the wall that is thicker than the film.
#[test]
fn a_skin_all_round_is_left() {
    let f = Fixture { leave: 0.1, asks: Asks::default(), ..fixture() };
    says(&f, &good(), Check::PartClear, "5.100 asked");
    let big = Fixture { part: super::fixture::Part { wall: super::geom::rect(-9.9, -9.9, 9.9, 9.9), ..fixture().part }, asks: Asks::default(), ..fixture() };
    says(&big, &good(), Check::AreaLeft, "reachable stock left");
    passes(&Fixture { leave: 0.1, ..big }, &good(), &[Check::AreaLeft, Check::PartClear]);
}

/// The lead rule: an arc of no sweep, a link that kinks into the arc, an
/// arc whose cutter starts in the stock behind it.
#[test]
fn a_lead_is_a_whole_quarter_from_clear_floor() {
    let (sin, cos) = 0.5f64.to_radians().sin_cos();
    let mut s = good();
    s[LEAD_IN] = line(FloorLink, 18.0 - 3.0 * cos, -20.0 - 3.0 * sin, 0.0, LINK);
    s.insert(LEAD_IN + 1, arc(Lead, 15.0, -20.0, (18.0, -20.0), false));
    says(&fixture(), &s, Check::LeadIn, "an arc of 0.5 deg, 90 asked");
    let link = |from: (f64, f64)| {
        let mut s = good();
        (s[0].to, s[DOWN].to) = ((from.0, from.1, 12.0), (from.0, from.1, 0.0));
        s.insert(LEAD_IN, line(FloorLink, 18.0, -23.0, 0.0, LINK));
        s
    };
    passes(&fixture(), &link((26.0, -23.0)), &[Check::LeadIn, Check::LeadOut]);
    says(&fixture(), &link((18.0, -30.0)), Check::LeadIn, "a link meets the arc with a kink of 90.0 deg");
    let mut s = good();
    s[AWAY] = line(AwayLink, 30.0, -18.0, 0.0, LINK);
    says(&fixture(), &s, Check::LeadOut, "a link meets the arc with a kink of 90.0 deg");
    // Stock stands behind the arc's start: the front of the rim is free.
    let f = Fixture { stock: ((19.0, -11.4), (21.0, 11.4)), load: 0.6, ..fixture() };
    let mut s = good();
    (s[0].to, s[DOWN].to) = ((18.0, -15.9, 12.0), (18.0, -15.9, 0.0));
    s[LEAD_IN] = arc(Lead, 15.0, -12.9, (18.0, -12.9), false);
    says(&f, &s, Check::DescentInAir, "meet stock");
    // No arc, and down into the stock: the dive waives nothing.
    let mut s = good();
    (s[0].to, s[DOWN].to) = ((15.0, -8.0, 12.0), (15.0, -8.0, 0.0));
    s.remove(LEAD_IN);
    says(&fixture(), &s, Check::LeadIn, "1 of 1 flat leads are straight");
}

/// Floor finishing: the boss stands over the skin; a link at the skin's own
/// height goes through it.
#[test]
fn a_link_through_the_boss_at_the_skins_height_is_no_clear_link() {
    let f = acc6();
    let role = |r: MoveRole, x, y| line(r, x, y, 5.2, FEED);
    let s = vec![Step { role: None, rapid: true, to: (-60.0, 0.0, 25.0), arc: None, feed: 0.0 }, line(Descent { in_air: true }, -60.0, 0.0, 5.2, 300.0), role(FloorLink, 60.0, 0.0), role(Cut, 60.0, 1.0)];
    says(&f, &s, Check::PartClear, "nearest centre 0.000");
}
