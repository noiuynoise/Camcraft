//! The checker's own tests: one good hand-built lap round a small part, and
//! a defect put into it for each check. A check that does not name its own
//! defect is worth nothing.
//! Provenance: hand-built paths of our own.

use super::check::{Check, Verdict, judge, left_floor};
use super::cut::load_at;
use super::fixture::{Asks, Fixture, Part, acc1, acc2, acc4};
use super::post::nc_fault;
use super::run::{Made, NcMove};
use super::stock::{CELL, Stock};
use camcraft_app::cl::{MoveKind, MoveRole, PathBuilder};
use camcraft_app::geo2d::Point2;
use camcraft_app::geometry::Point3;

pub const FEED: f64 = 1200.0;
pub const LINK: f64 = 5000.0;

/// One step of a hand-built path.
#[derive(Clone, Copy, Debug)]
pub struct Step {
    pub role: Option<MoveRole>,
    pub rapid: bool,
    pub to: (f64, f64, f64),
    /// An arc's centre; counter-clockwise when the flag is set.
    pub arc: Option<(f64, f64, bool)>,
    pub feed: f64,
}

pub fn line(role: MoveRole, x: f64, y: f64, z: f64, feed: f64) -> Step {
    Step { role: Some(role), rapid: false, to: (x, y, z), arc: None, feed }
}

pub fn arc(role: MoveRole, x: f64, y: f64, c: (f64, f64), ccw: bool) -> Step {
    Step { role: Some(role), rapid: false, to: (x, y, 0.0), arc: Some((c.0, c.1, ccw)), feed: FEED }
}

/// A 20 mm square part with 1.4 mm of stock round it, one level 10 deep,
/// cut counter-clockwise round the outside: conventional.
pub fn fixture() -> Fixture {
    let square = super::geom::rect(-10.0, -10.0, 10.0, 10.0);
    let part = Part { wall: square, hole: None, shelf: None, base: None };
    let asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), min_radius: Some(2.0), link_feed: Some(LINK), ..Asks::default() };
    Fixture { id: "hand", part, stock: ((-11.4, -11.4), (11.4, 11.4)), load: 0.2, stepdown: 10.0, climb: false, asks, ..acc2() }
}

// The good lap's steps, by index.
pub const DOWN: usize = 1;
pub const LEAD_IN: usize = 2;
pub const SIDE: usize = 3;
pub const CORNER: usize = 4;
const LAST: usize = 9;
pub const LEAD_OUT: usize = 10;
pub const AWAY: usize = 11;

/// Down in the air, an arc onto X15, one lap r off the part with r 5 round
/// its corners, an arc off it, a feed link away.
pub fn good() -> Vec<Step> {
    use MoveRole::{AwayLink, Cut, Descent, Lead};
    vec![
        Step { role: None, rapid: true, to: (18.0, -23.0, 12.0), arc: None, feed: 0.0 },
        line(Descent { in_air: true }, 18.0, -23.0, 0.0, 300.0),
        arc(Lead, 15.0, -20.0, (18.0, -20.0), false),
        line(Cut, 15.0, 10.0, 0.0, FEED),
        arc(Cut, 10.0, 15.0, (10.0, 10.0), true),
        line(Cut, -10.0, 15.0, 0.0, FEED),
        arc(Cut, -15.0, 10.0, (-10.0, 10.0), true),
        line(Cut, -15.0, -10.0, 0.0, FEED),
        arc(Cut, -10.0, -15.0, (-10.0, -10.0), true),
        line(Cut, 20.0, -15.0, 0.0, FEED),
        arc(Lead, 23.0, -18.0, (20.0, -18.0), false),
        line(AwayLink, 23.0, -25.0, 0.0, LINK),
    ]
}

pub fn made(steps: &[Step]) -> Made {
    let mut b = PathBuilder::new(Point3::new(18.0, -23.0, 25.0));
    for s in steps {
        let to = Point3::new(s.to.0, s.to.1, s.to.2);
        b.set_role(s.role);
        match s.arc {
            Some((x, y, ccw)) => b.push_arc(MoveKind::Feed, to, Some(s.feed), Point2::new(x, y), ccw),
            None if s.rapid => b.push(MoveKind::Rapid, to, None),
            None => b.push(MoveKind::Feed, to, Some(s.feed)),
        }
        b.set_role(None);
    }
    let path = b.finish();
    assert_eq!(path.moves.len(), steps.len(), "every step is a move");
    let nc = path.moves.iter().map(|m| NcMove { to: [m.to.x, m.to.y, m.to.z], rapid: m.kind == MoveKind::Rapid, feed: m.feed.unwrap_or(0.0), arc: m.arc.map(|a| ((a.center.x, a.center.y), a.ccw)) }).collect();
    Made { path, warnings: Vec::new(), named: Vec::new(), post: Ok(nc) }
}

pub fn verdict(f: &Fixture, m: &Made, c: Check) -> Verdict {
    judge(f, m).into_iter().find(|(k, _)| *k == c).expect("every check answers").1
}

/// `steps` fail `c`, with `words` in the finding; and only the checks in
/// `with` beside it.
pub fn fails(f: &Fixture, m: &Made, c: Check, words: &str, with: &[Check]) {
    for (k, v) in judge(f, m) {
        match v {
            Verdict::Fail(why) if k == c => assert!(why.contains(words), "{k:?} names another defect: {why}"),
            Verdict::Fail(why) => assert!(with.contains(&k), "{k:?} fails too: {why}"),
            v => assert_ne!(k, c, "{k:?} misses its defect: {v:?}"),
        }
    }
}

#[test]
fn a_good_lap_passes_every_check() {
    for (c, v) in judge(&fixture(), &made(&good())) {
        assert!(matches!(v, Verdict::Pass(_)), "{c:?}: {v:?}");
    }
}

#[test]
fn part_clear_catches_a_centre_inside_r_and_a_cut_under_the_floor() {
    let mut s = good();
    (s[0].to.0, s[DOWN].to.0) = (17.95, 17.95);
    s[LEAD_IN] = arc(MoveRole::Lead, 14.95, -20.0, (17.95, -20.0), false);
    s[SIDE] = line(MoveRole::Cut, 14.95, 9.0, 0.0, FEED);
    s.insert(CORNER, line(MoveRole::Cut, 15.0, 10.0, 0.0, FEED));
    fails(&fixture(), &made(&s), Check::PartClear, "nearest centre 4.950", &[]);
    let deep: Vec<Step> = good().into_iter().map(|s| Step { to: (s.to.0, s.to.1, if s.rapid { s.to.2 } else { -0.5 }), ..s }).collect();
    fails(&fixture(), &made(&deep), Check::PartClear, "under the floor", &[Check::AreaLeft, Check::Load]);
}

#[test]
fn area_left_catches_a_side_never_cut_and_a_thin_skin() {
    let mut s = good();
    // The lap stops before the last side: its 1.4 mm stay.
    s.truncate(8);
    fails(&fixture(), &made(&s), Check::AreaLeft, "reachable stock left", &[Check::LeadOut]);
    // A skin of 0.15 mm on one side is 3 mm2: seen; the film is not.
    for (skin, seen) in [(0.15, true), (0.03, false)] {
        let mut s = good();
        s[SIDE] = line(MoveRole::Cut, 15.0 + skin, 9.0, 0.0, FEED);
        s.insert(SIDE + 1, line(MoveRole::Cut, 15.0, 10.0, 0.0, FEED));
        s[LEAD_IN] = arc(MoveRole::Lead, 15.0 + skin, -20.0, (18.0 + skin, -20.0), false);
        (s[0].to.0, s[DOWN].to.0) = (18.0 + skin, 18.0 + skin);
        let v = verdict(&fixture(), &made(&s), Check::AreaLeft);
        assert_eq!(matches!(v, Verdict::Fail(_)), seen, "skin {skin}: {v:?}");
    }
    assert_eq!((left_floor(100.0), left_floor(5000.0)), (1.0, 5.0), "the D3 floor");
}

#[test]
fn strategy_catches_the_rings_fallback_by_its_note_and_by_its_warning() {
    let mut m = made(&good());
    m.path.notes.push(format!("adaptive: the HSM plan x{}the pocket instead", camcraft_app::machining2d::RINGS_FALLBACK));
    fails(&fixture(), &m, Check::Strategy, "Offset rings", &[]);
    let mut m = made(&good());
    m.warnings.push(("StrategyFallback { areas: 1 }".into(), false));
    fails(&fixture(), &m, Check::Strategy, "Offset rings", &[]);
}

#[test]
fn load_reads_a_straight_wall_to_a_cell_and_catches_an_overload() {
    // A wall of stock at X0, the cutter going +Y with ae in it.
    let f = fixture();
    let s = Stock::of(&Fixture { stock: ((-40.0, -40.0), (0.0, 40.0)), part: Part { wall: super::geom::rect(-39.0, -1.0, -38.0, 1.0), ..f.part.clone() }, ..f.clone() });
    for ae in [0.5, 1.0, 1.4644, 3.0, 5.0] {
        let read = 10.0 * load_at(&s, (5.0 - ae, 0.0), (0.0, 1.0), 0.0, 5.0);
        assert!((read - ae).abs() <= CELL + 1e-9, "ae {ae} reads {read}");
    }
    assert_eq!(load_at(&s, (20.0, 0.0), (0.0, 1.0), 0.0, 5.0), 0.0, "air loads nothing");
    assert_eq!(load_at(&s, (-20.0, 0.0), (0.0, 1.0), 0.0, 5.0), 1.0, "a slot is a full load");
    // 1.4 mm is 14% of D: over a target of 9%, under twice it.
    fails(&Fixture { load: 0.09, ..fixture() }, &made(&good()), Check::Load, "over 10.4%", &[]);
}

#[test]
fn descents_catch_one_in_stock_and_allow_the_closed_pockets_own() {
    let mut s = good();
    // Down beside the part, in the stock, and cut from there.
    (s[0].to, s[DOWN].to) = ((15.0, -5.0, 12.0), (15.0, -5.0, 0.0));
    s.remove(LEAD_IN);
    fails(&fixture(), &made(&s), Check::DescentInAir, "meet stock", &[Check::AreaLeft, Check::LeadIn]);
    // In ACC-1 the hole's descent has no air to land in; the outside's has.
    let f = acc1();
    assert!(!f.air_owed((0.0, 0.0)) && f.air_owed((40.0, 0.0)));
}

/// The film a link may skim is the one no check calls stock; a skin past
/// it is read by how far it reaches into the disc.
#[test]
fn a_skin_under_a_link_is_read_by_its_reach_into_the_disc() {
    let mut s = Stock::of(&fixture());
    s.cut((15.25, -20.0), (15.25, 20.0), 5.0, 0.0);
    let met = s.met((15.0, -5.0), (15.0, 5.0), 5.0, 0.3).expect("the skin");
    assert!((met.into - 0.25).abs() <= CELL && (met.over - 9.7).abs() < 1e-9, "{met:?}");
    s.cut((15.0, -20.0), (15.0, 20.0), 5.0, 0.0);
    assert!(s.met((15.0, -5.0), (15.0, 5.0), 5.0, 0.3).is_none(), "cut, it is gone");
}

#[test]
fn min_radius_catches_a_tight_arc_and_a_sharp_corner() {
    let f = |r| Fixture { asks: Asks { min_radius: Some(r), ..fixture().asks }, ..fixture() };
    assert!(matches!(verdict(&f(2.9), &made(&good()), Check::MinRadius), Verdict::Pass(_)));
    // The lap turns at 5 mm; its 3 mm leads have a radius of their own (DG).
    assert!(matches!(verdict(&f(4.9), &made(&good()), Check::MinRadius), Verdict::Pass(_)));
    // The check allows 5% and the chord reading of the 5 mm lap is 5.07 mm, so 5.3 is inside the slack; 5.4 is not.
    fails(&f(5.4), &made(&good()), Check::MinRadius, "5.400 asked", &[]);
    fails(&f(5.5), &made(&good()), Check::MinRadius, "5.500 asked", &[]);
    // The corner of the lap square: X15 Y15 is a legal centre, no radius.
    let mut s = good();
    // Good corners posted in chords of 0.01 mm are good corners.
    for (r, chords) in [(5.0, 13), (5.0, 60)] {
        let mut p = good();
        let at = |k: usize| (k as f64 / chords as f64 * std::f64::consts::FRAC_PI_2).sin_cos();
        p.splice(CORNER..=CORNER, (1..=chords).map(|k| line(MoveRole::Cut, 10.0 + r * at(k).1, 10.0 + r * at(k).0, 0.0, FEED)));
        let v = verdict(&f(5.0), &made(&p), Check::MinRadius);
        assert!(matches!(v, Verdict::Pass(_)), "{chords} chords: {v:?}");
        fails(&f(6.0), &made(&p), Check::MinRadius, "6.000 asked", &[]);
    }
    // A corner of 20 deg, cut up small or not, is no turn of 2 mm.
    for cuts in [1, 20] {
        let mut p = good();
        let (sin, cos) = 20f64.to_radians().sin_cos();
        let mut kinked: Vec<Step> = vec![line(MoveRole::Cut, 15.0, 0.0, 0.0, FEED)];
        kinked.extend((1..=cuts).map(|k| 5.0 * f64::from(k) / f64::from(cuts)).map(|d| line(MoveRole::Cut, 15.0 + d * sin, d * cos, 0.0, FEED)));
        p.splice(SIDE..=SIDE, kinked);
        let v = verdict(&f(2.0), &made(&p), Check::MinRadius);
        assert!(matches!(v, Verdict::Fail(_)), "{cuts} pieces: {v:?}");
    }
    s[SIDE].to.1 = 15.0;
    // Turned in the air so sharply, it is two walks as well.
    s.remove(CORNER);
    fails(&f(2.0), &made(&s), Check::MinRadius, "2.000 asked", &[Check::LeadIn, Check::LeadOut, Check::LinkClear]);
}

/// An asked radius is not charged for the stock it cannot reach: in the
/// sharp inside corner of ACC-4 the legal set opened by it is smaller.
#[test]
fn the_reach_of_an_asked_radius_leaves_the_inside_corner() {
    let f = acc4();
    let s = Stock::of(&f);
    let n = |bend| s.reach(&f, f.r(), bend).iter().filter(|&&c| c).count() as f64 * CELL * CELL;
    let lost = n(None) - n(Some(4.0));
    // Plain geometry: the two crescents' difference, (1 - pi/4)(9^2 - 5^2).
    let want = (1.0 - std::f64::consts::FRAC_PI_4) * (81.0 - 25.0);
    assert!((lost - want).abs() < 1.0, "lost {lost:.2} mm2, {want:.2} by geometry");
}

#[test]
fn feeds_catch_a_slow_link_and_a_fast_cut() {
    let mut s = good();
    s[AWAY].feed = FEED;
    fails(&fixture(), &made(&s), Check::Feeds, "link move", &[]);
    let mut s = good();
    s[LAST].feed = LINK;
    fails(&fixture(), &made(&s), Check::Feeds, "cut move", &[]);
}

#[test]
fn post_catches_a_held_warning_a_refusal_and_a_program_that_strays() {
    let f = fixture();
    let mut m = made(&good());
    m.warnings = vec![("AreaLeftUncut: said only".into(), false)];
    assert!(matches!(verdict(&f, &m, Check::Post), Verdict::Pass(_)), "an advisory holds nothing");
    m.warnings.push(("Gouge { at: 3 }: move 3".into(), true));
    fails(&f, &m, Check::Post, "Gouge", &[]);
    let mut m = made(&good());
    m.post = Err("the stock simulation finds a gouge".into());
    fails(&f, &m, Check::Post, "the post gate refuses", &[]);
    let m = made(&good());
    let nc = m.post.clone().expect("posted");
    assert_eq!(nc_fault(&f, &m.path, &nc), None);
    // The program's own rapids over the stock, before and after.
    let up = NcMove { to: [0.0, 0.0, 30.0], rapid: true, feed: 0.0, arc: None };
    let mut wrapped = nc.clone();
    wrapped.insert(0, up);
    wrapped.push(up);
    assert_eq!(nc_fault(&f, &m.path, &wrapped), None);
    for (what, edit) in [("a move dropped", 0), ("a wrong feed", 1), ("a feed posted as a rapid", 2), ("a wrong place", 3), ("a feed through the part", 4), ("a rapid through the part", 5), ("a first rapid into the part", 6), ("a last move into the part", 7), ("G2 for G3", 8), ("another centre", 9), ("a line for an arc", 10)] {
        let mut nc = nc.clone();
        match edit {
            0 => drop(nc.remove(CORNER)),
            1 => nc[CORNER].feed = LINK,
            2 => nc[CORNER].rapid = true,
            4 | 5 => nc.insert(5, NcMove { to: [0.0; 3], rapid: edit == 5, ..up }),
            6 => nc[0].to = [0.0; 3],
            7 => nc.push(NcMove { to: [0.0; 3], ..up }),
            8 => nc[CORNER].arc = nc[CORNER].arc.map(|(c, ccw)| (c, !ccw)),
            9 => nc[CORNER].arc = nc[CORNER].arc.map(|((x, y), ccw)| ((x + 0.1, y), ccw)),
            10 => nc[CORNER].arc = None,
            _ => nc[CORNER].to[0] += 0.01,
        }
        assert!(nc_fault(&f, &m.path, &nc).is_some(), "{what} is not seen");
    }
}
