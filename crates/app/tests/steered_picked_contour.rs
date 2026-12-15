//! A Steered 2D Adaptive op with a picked stock contour smaller than the setup
//! stock (seam-map step 8, part two). The contour is the plan's stock: no cut
//! leaves it, the first descent is in its air, verify holds nothing and says
//! StockDeclared, and the post passes although the post-level stock sim reads
//! the SETUP stock (decision steered-app-arm.md, "Picked contour at post").
//!
//! Run in release: `cargo test --release --locked -p camcraft-app --test
//! steered_picked_contour -- --nocapture`.
//!
//! Gate map: covers app::operation (job stock, Steered arm), sim::verify.
//! Provenance: our own synthetic fixture; no user part, no vendor material.

#[path = "acceptance/support.rs"]
mod acceptance;

use acceptance::check::{Verdict, judge};
// The acceptance module's pin files name these check sets at the crate root;
// this binary compiles them but runs none of them.
#[allow(dead_code, unused_imports)]
use acceptance::check::Check::{self, *};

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


use acceptance::fixture::{Asks, Fixture, acc2};
use acceptance::geom::rect;
use acceptance::run::{Outcome, run};
use camcraft_app::cl::MoveRole;
use camcraft_app::machining2d::AdaptiveMethod;

#[test]
#[ignore = "heavy lane (release): Steered picked-contour generate and post - run with --release -- --ignored"]
fn steered_picked_contour_is_the_plan_stock_and_posts() {
    // ACC-2: setup stock +-44; the contour is the box inset 5 mm (+-39).
    let outline = rect(-39.0, -39.0, 39.0, 39.0);
    let f = Fixture { method: AdaptiveMethod::Steered, contour: Some(outline.clone()), top: 15.0, bottom: 0.0, stepdown: 5.0, ..acc2() };
    let m = match run(&f) {
        Outcome::Made(m) => m,
        Outcome::Refused(why) => panic!("refused: {why}"),
        Outcome::Unsupported(why) => panic!("unsupported: {why}"),
    };
    println!("warnings {:?}", m.warnings);

    // Verify: nothing blocks, and the declared stock is said.
    let blocking: Vec<_> = m.warnings.iter().filter(|w| w.1).collect();
    assert!(blocking.is_empty(), "blocking warnings {blocking:?}");
    assert!(m.warnings.iter().any(|w| w.0.starts_with("StockDeclared")), "no StockDeclared in {:?}", m.warnings);

    // The plan's stock is the contour: its cuts reach less far than the plan
    // made on the setup stock (+-44), and no cutter centre is farther out than
    // the contour plus one tool radius (a cut wholly in air is only a link in).
    let reach = |m: &acceptance::run::Made| {
        let mut w = 0.0_f64;
        let mut n = 0;
        for (i, mv) in m.path.moves.iter().enumerate() {
            if m.path.role_of(i) != Some(MoveRole::Cut) {
                continue;
            }
            n += 1;
            for p in [mv.from, mv.to] {
                w = w.max(p.x.abs()).max(p.y.abs());
            }
        }
        (n, w)
    };
    let (cuts, picked) = reach(&m);
    let plain = Fixture { contour: None, ..f.clone() };
    let m0 = match run(&plain) {
        Outcome::Made(m) => m,
        _ => panic!("the setup-stock plan is not made"),
    };
    let (_, setup) = reach(&m0);
    println!("cuts {cuts}, cut reach: contour {picked:.3} mm, setup stock {setup:.3} mm");
    assert!(cuts > 0, "no cutting");
    assert!(picked <= 39.0 + f.tool_d / 2.0 + 1e-6, "a cut centre reaches {picked:.3} mm");
    assert!(picked < setup, "the contour plan reaches {picked:.3}, the setup plan {setup:.3}");

    // The first descent is in the air of the contour (and the rest, part clear).
    for (c, v) in judge(&f, &m) {
        if matches!(c, Check::DescentInAir | Check::PartClear) {
            assert!(matches!(v, Verdict::Pass(_)), "{c:?}: {v:?}");
        }
    }

    // The post passes: the setup stock it reads holds only more than the contour.
    assert!(m.post.is_ok(), "post {:?}", m.post.as_ref().err());
}
