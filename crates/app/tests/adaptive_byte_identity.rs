//! Byte-identity pin of the old 2D Adaptive methods (seam-map step 6).
//! Wiring the Steered arm into generate must not move one byte of what
//! Spiral and Trochoidal make. Each case below generates an operation as the
//! Generate button does, then hashes the toolpath (every move, its role and
//! its feed) and the posted program's moves. The hashes are golden values
//! taken before the Steered arm existed; a case that is refused hashes its
//! refusal text, so a refusal is pinned too.
//!
//! Run in release: `cargo test --release --locked -p camcraft-app --test
//! adaptive_byte_identity -- --nocapture`. To take new values (only for a
//! change that is meant to move the old methods), run with `PIN_PRINT=1`.
//!
//! Gate map: covers app::operation (generate), motion::machining2d
//! (adaptive_auto_air, pocket_air_seat, zones, levels, move_role).
//! Provenance: our own synthetic fixtures; no user part, no vendor material.

#[path = "acceptance/support.rs"]
mod acceptance;

use acceptance::fixture::{Asks, Fixture, Loop, LoopPick, MachiningSide, acc2, acc4, acc6c};
use acceptance::run::{Outcome, run};
use camcraft_app::machining2d::AdaptiveMethod;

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

/// FNV-1a: a hash that does not change with the compiler's version.
fn fnv(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3))
}

fn digest(o: &Outcome) -> u64 {
    match o {
        Outcome::Unsupported(w) => fnv(&format!("unsupported: {w}")),
        Outcome::Refused(w) => fnv(&format!("refused: {w}")),
        Outcome::Made(m) => fnv(&format!("{:?}\n{:?}\n{:?}", m.path, m.warnings, m.post)),
    }
}

fn case(base: Fixture, method: AdaptiveMethod, side: Option<MachiningSide>, min_radius: Option<f64>) -> (String, Fixture) {
    let mut f = Fixture { method, ..base };
    f.asks = Asks { min_radius, ..f.asks };
    if let Some(side) = side {
        f.picks = vec![LoopPick { at: Loop::Outline, side }];
    }
    (format!("{}/{method:?}/{side:?}/r{min_radius:?}", f.id), f)
}

fn cases() -> Vec<(String, Fixture)> {
    // ACC-2 and ACC-4 take a minute or more each in release: only what pins a
    // distinct path stays (ACC-6c is the cheap closed-island plan).
    let mut out = Vec::new();
    for method in [AdaptiveMethod::Spiral, AdaptiveMethod::Trochoidal] {
        for r in [None, Some(2.0)] {
            out.push(case(acc2(), method, None, r));
            out.push(case(acc6c(), method, None, r));
        }
        out.push(case(acc4(), method, None, None));
        out.push(case(acc2(), method, Some(MachiningSide::Inside), None));
    }
    out
}

/// (case, hash) taken on the code before the Steered arm.
const GOLDEN: &[(&str, u64)] = &[
    ("ACC-2/Spiral/None/rNone", 9322638153095036242),
    ("ACC-6c/Spiral/None/rNone", 9138761972837811818),
    ("ACC-2/Spiral/None/rSome(2.0)", 4224337665919251701),
    ("ACC-6c/Spiral/None/rSome(2.0)", 3142090946733211403),
    ("ACC-4/Spiral/None/rNone", 16983041916831240465),
    ("ACC-2/Spiral/Some(Inside)/rNone", 2249175692891364753),
    ("ACC-2/Trochoidal/None/rNone", 1259531812141942023),
    ("ACC-6c/Trochoidal/None/rNone", 12580187394785364275),
    ("ACC-2/Trochoidal/None/rSome(2.0)", 4054045204066317002),
    ("ACC-6c/Trochoidal/None/rSome(2.0)", 15754609154138966500),
    ("ACC-4/Trochoidal/None/rNone", 12524119305367840080),
    ("ACC-2/Trochoidal/Some(Inside)/rNone", 2249175692891364753),
];

#[test]
#[ignore = "heavy lane (release): the Spiral and Trochoidal byte-identity hashes - run with --release -- --ignored"]
fn spiral_and_trochoidal_are_byte_identical_to_before_the_steered_arm() {
    let print = std::env::var_os("PIN_PRINT").is_some();
    let got: Vec<(String, u64)> = cases()
        .into_iter()
        .map(|(n, f)| {
            let t = std::time::Instant::now();
            let h = digest(&run(&f));
            if print {
                eprintln!("PIN {n} {h} {:?}", t.elapsed());
            }
            (n, h)
        })
        .collect();
    if print {
        for (n, h) in &got {
            println!("    (\"{n}\", {h}),");
        }
        return;
    }
    assert_eq!(got.len(), GOLDEN.len(), "the case list moved: take the values again");
    for ((n, h), (gn, gh)) in got.iter().zip(GOLDEN) {
        assert_eq!(n, gn, "the case list moved");
        assert_eq!(h, gh, "{n}: the toolpath or the program changed");
    }
}
