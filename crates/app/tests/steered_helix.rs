//! Steered 2D Adaptive helix entries through the app path (#seam-map step 9):
//! the stock that no start reaches from the air is entered with a helix.
//! - POCKET: a closed 30 x 30 pocket (walk 0 starts in a helix), at no
//!   minimum radius and at 2 mm.
//! - E5, P5: E and P notches open to one stock edge at 50 % load, at 2 mm;
//!   the planner cuts pieces off from the air after walk 0 and enters each
//!   piece with a helix.
//!
//! The operation's entry is Helix with a 3 mm radius, as the user sets it.
//!
//! Each runs at three Z levels (top 5, bottom 0, step 5/3), generates with no
//! blocking verify warning, has at least one helix descent in material and
//! no straight plunge in material, and posts.
//!
//! `dump_app_steered_helix_plans` (`#[ignore]`) writes the same plans as
//! viewer case JSON to `$VIEWER_OUT/helix-r0/` and `$VIEWER_OUT/helix-r2/`
//! (the case format is in the header of `steered_viewer_dump.rs`):
//!   VIEWER_OUT=/workspace/viewer-data cargo test --release --locked -p
//!   camcraft-app --test steered_helix -- --ignored --nocapture dump
//! Tool d 10 (EM-1000-4FL).
//! Gate map: covers app::operation (generate, Steered arm),
//! motion::machining2d (adaptive_steered), sim::verify (warning).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

mod acceptance;
mod viewer_case;

use acceptance::fixture::{Fixture, Loop, LoopPick, MachiningSide, acc2};
use acceptance::geom::{P2, rect};
use acceptance::run::{Outcome, run};
use camcraft_app::cl::{MoveRole, Toolpath};
use serde_json::json;
use viewer_case::{Poly, Shape, after, base, case, generate};

#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};
#[allow(dead_code, unused_imports)]
use acceptance::fixture::Asks;

// The acceptance pin files name these at the crate root.
#[allow(dead_code)]
const CLEARS: &[Check] = &[PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LOAD: &[Check] = CLEARS;
#[allow(dead_code)]
const AIR: &[Check] = CLEARS;
#[allow(dead_code)]
const POSTS: &[Check] = CLEARS;
#[allow(dead_code)]
const LINKS: &[Check] = &[LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const LEADS: &[Check] = &[LeadIn, LeadOut, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const RADIUS: &[Check] = &[MinRadius, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const FEEDS: &[Check] = &[Feeds, LinkClear, PartClear, AreaLeft, Load, DescentInAir, Post, Strategy];
#[allow(dead_code)]
const NONE: Asks = Asks { lead_in: None, lead_out: None, rise_in: None, rise_out: None, min_radius: None, link_feed: None };
#[allow(dead_code)]
const ARCS: Asks = Asks { lead_in: Some(3.0), lead_out: Some(3.0), rise_in: Some(1.0), rise_out: Some(1.0), ..NONE };
#[allow(dead_code)]
const BOTH: Asks = Asks { min_radius: Some(2.0), lead_in: Some(1.8), lead_out: Some(1.8), ..ARCS };
#[allow(dead_code)]
const FAST: Asks = Asks { link_feed: Some(3000.0), ..NONE };
#[allow(dead_code)]
const ALL: Asks = Asks { link_feed: FAST.link_feed, ..BOTH };

/// The slab wall of E5: a notch cut into it from +X, a 24 x 24 head and a
/// 12 mm bar that runs out through the +X stock edge (x 35).
const E_WALL: [P2; 12] = [
    (-60.0, -40.0),
    (60.0, -40.0),
    (60.0, -6.0),
    (24.0, -6.0),
    (24.0, -12.0),
    (0.0, -12.0),
    (0.0, 12.0),
    (24.0, 12.0),
    (24.0, 6.0),
    (60.0, 6.0),
    (60.0, 40.0),
    (-60.0, 40.0),
];
/// The slab wall of P5: a 30 mm channel cut into it from -X (out through the
/// -X stock edge, x -35) to x 28, with a 14 mm waist at x -10..10.
const P_WALL: [P2; 16] = [
    (-60.0, -40.0),
    (60.0, -40.0),
    (60.0, 40.0),
    (-60.0, 40.0),
    (-60.0, 15.0),
    (-10.0, 15.0),
    (-10.0, 7.0),
    (10.0, 7.0),
    (10.0, 15.0),
    (28.0, 15.0),
    (28.0, -15.0),
    (10.0, -15.0),
    (10.0, -7.0),
    (-10.0, -7.0),
    (-10.0, -15.0),
    (-60.0, -15.0),
];
const STOCK: f64 = 35.0;
/// The helix radius the operation sets in every case of this suite.
const HELIX_R: f64 = 3.0;

fn fixture(load: Option<f64>, r: Option<f64>) -> Fixture {
    let mut f = acc2();
    f.stock = ((-STOCK, -STOCK), (STOCK, STOCK));
    f.helix_radius = HELIX_R;
    if let Some(l) = load {
        f.load = l;
    }
    Fixture { stepdown: 5.0 / 3.0, ..base(f, r) }
}

/// The closed 30 x 30 pocket: the hole of a slab larger than the 70 x 70
/// stock, machined Inside.
fn pocket(r: Option<f64>) -> Shape {
    let outline = rect(-15.0, -15.0, 15.0, 15.0);
    let mut fixture = fixture(None, r);
    fixture.part.wall = rect(-60.0, -40.0, 60.0, 40.0);
    fixture.part.hole = Some(outline.clone());
    fixture.picks = vec![LoopPick { at: Loop::Hole, side: MachiningSide::Inside }];
    let stock = rect(-STOCK, -STOCK, STOCK, STOCK);
    // The viewer fills keep even-odd: the stock ring and the hole ring.
    Shape { id: "POCKET", name: "closed 30 x 30 pocket", fixture, stock_mesh: None, stock: stock.clone(), keep: vec![stock, outline] }
}

/// A notched slab wall machined Outside (the default pick) at 50 % load: the
/// stock inside the notch is the area.
fn notched(id: &'static str, name: &'static str, wall: Poly, r: Option<f64>) -> Shape {
    let mut fixture = fixture(Some(0.5), r);
    fixture.part.wall = wall.clone();
    let stock = rect(-STOCK, -STOCK, STOCK, STOCK);
    Shape { id, name, fixture, stock_mesh: None, stock: stock.clone(), keep: vec![stock, wall] }
}

fn e5(r: Option<f64>) -> Shape {
    notched("E5", "E notch open at +X, 50 % load", E_WALL.to_vec(), r)
}

fn p5(r: Option<f64>) -> Shape {
    notched("P5", "P channel open at -X, 50 % load", P_WALL.to_vec(), r)
}

/// Descents in material: (helices, straight plunges). A helix is a run of
/// in-material descent moves that travels in XY; a plunge is one that does not.
/// The drop that follows a link's lift (`AwayLink` rapid) is not an entry: it
/// falls onto the floor that the plan's replay proved cleared, and is not
/// counted.
fn descents(p: &Toolpath) -> (usize, usize) {
    let (mut helices, mut plunges) = (0, 0);
    let mut i = 0;
    while i < p.moves.len() {
        if p.role_of(i) != Some(MoveRole::Descent { in_air: false }) {
            i += 1;
            continue;
        }
        let (mut xy, start) = (0.0, i);
        while i < p.moves.len() && p.role_of(i) == Some(MoveRole::Descent { in_air: false }) {
            let m = &p.moves[i];
            xy += (m.to.x - m.from.x).hypot(m.to.y - m.from.y);
            i += 1;
        }
        let after_link = start.checked_sub(1).is_some_and(|j| p.role_of(j) == Some(MoveRole::AwayLink));
        if xy > 1e-6 {
            helices += 1;
        } else if !after_link {
            plunges += 1;
        }
    }
    (helices, plunges)
}

/// Generates, no blocking warning, a helix and no plunge in material, posts.
fn check(s: &Shape) {
    let m = match run(&s.fixture) {
        Outcome::Made(m) => m,
        Outcome::Refused(why) => panic!("{}: refused: {why}", s.id),
        Outcome::Unsupported(why) => panic!("{}: unsupported: {why}", s.id),
    };
    let (helices, plunges) = descents(&m.path);
    let rest = after(&m.path.notes, "rest ");
    println!("{} r {:?}: moves {}, helices {helices}, plunges {plunges}, rest {rest:?} %, warnings {:?}", s.id, s.fixture.asks.min_radius, m.path.moves.len(), m.warnings);
    assert!(m.path.role_of(0).is_some() && m.path.moves.iter().enumerate().any(|(i, _)| m.path.role_of(i) == Some(MoveRole::Cut)), "{}: no cutting", s.id);
    let blocking: Vec<_> = m.warnings.iter().filter(|w| w.1).collect();
    assert!(blocking.is_empty(), "{}: blocking warnings {blocking:?}", s.id);
    assert!(helices > 0, "{}: no helix in material", s.id);
    assert_eq!(plunges, 0, "{}: a straight plunge in material", s.id);
    assert!(m.path.notes.iter().any(|n| n.contains("helix")), "{}: the notes do not name the helix: {:?}", s.id, m.path.notes);
    assert!(m.post.is_ok(), "{}: post {:?}", s.id, m.post);
}

#[test]
fn steered_closed_pocket_enters_with_a_helix_and_posts() {
    check(&pocket(None));
}

#[test]
fn steered_closed_pocket_at_2mm_enters_with_a_helix_and_posts() {
    check(&pocket(Some(2.0)));
}

#[test]
fn steered_e5_at_2mm_enters_cut_off_pieces_with_a_helix_and_posts() {
    check(&e5(Some(2.0)));
}

#[test]
fn steered_p5_at_2mm_enters_cut_off_pieces_with_a_helix_and_posts() {
    check(&p5(Some(2.0)));
}

/// The entry's helix radius is the op's: none set is refused by name, a
/// radius under the minimum cutting radius is refused naming both, and a
/// piece that no centre has room for a helix of the op's radius is named as
/// not entered (stock left, never flown at another radius).
#[test]
fn steered_helix_radius_is_the_ops_and_refused_by_name() {
    for mut s in [pocket(Some(2.0)), p5(Some(2.0))] {
        s.fixture.helix_radius = 0.0;
        match run(&s.fixture) {
            Outcome::Refused(why) => assert!(why.contains("helix_radius must be greater than 0"), "{}: {why}", s.id),
            Outcome::Unsupported(why) => panic!("{}: unsupported: {why}", s.id),
            Outcome::Made(_) => panic!("{}: a helix with no radius was made", s.id),
        }
    }
    let mut s = e5(Some(2.0));
    s.fixture.helix_radius = 1.0;
    match run(&s.fixture) {
        Outcome::Refused(why) => assert!(why.contains("the helix radius 1 mm is under the minimum cutting radius"), "{why}"),
        Outcome::Unsupported(why) => panic!("unsupported: {why}"),
        Outcome::Made(_) => panic!("a helix under the minimum radius was made"),
    }
    let mut s = p5(Some(2.0));
    s.fixture.helix_radius = 5.0;
    match run(&s.fixture) {
        Outcome::Made(m) => {
            assert_eq!(descents(&m.path), (0, 0), "no entry is flown for the piece");
            assert!(
                m.path.notes.iter().any(|n| n.contains("is not entered: entry refused: no legal centre under the stock has room for a helix of radius 5 mm")),
                "{:?}",
                m.path.notes
            );
        }
        Outcome::Refused(why) => assert!(why.contains("no legal centre"), "{why}"),
        Outcome::Unsupported(why) => panic!("unsupported: {why}"),
    }
}

#[test]
#[ignore = "writes the viewer dumps under $VIEWER_OUT"]
fn dump_app_steered_helix_plans() {
    let Ok(out) = std::env::var("VIEWER_OUT") else { panic!("set VIEWER_OUT to the parent dir of helix-r0 and helix-r2") };
    for (dir, r) in [("helix-r0", None), ("helix-r2", Some(2.0))] {
        let d = std::path::Path::new(&out).join(dir);
        std::fs::create_dir_all(&d).expect("out dir");
        for s in [pocket(r), e5(r), p5(r)] {
            let res = generate(&s);
            let c = case(&s, &res);
            match &res {
                Ok((p, w)) => {
                    let (h, pl) = descents(p);
                    println!("{dir} {}: moves {}, helices {h}, plunges {pl}, rest {:?} %, walks {}, warnings {w:?}", s.id, p.moves.len(), after(&p.notes, "rest "), c["walks"].as_array().map_or(0, Vec::len));
                }
                Err(e) => println!("{dir} {}: REFUSED {e}", s.id),
            }
            let doc = json!({"cases": [c], "tool_r": 5.0});
            std::fs::write(d.join(format!("{}.json", s.id.to_lowercase())), serde_json::to_string(&doc).expect("json")).expect("write");
        }
    }
}
