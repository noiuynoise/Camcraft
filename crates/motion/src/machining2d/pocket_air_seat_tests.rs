//! Pins of the zone plan from the air (#5568, #6102): a 70 x 70 stock
//! centred on the origin, R = 5, two levels, the default load. The slot
//! that ends on the stock edge, the open bay, the corner notch and a slot
//! out of an oblique edge are planned by zones from one descent in the
//! air a level, with a helix or a plunge; a closed
//! pocket, a narrow mouth and a ramp entry keep a named fallback; Auto
//! and the closed pocket are unchanged to the byte. Ours.

use super::*;
use crate::cl::{MoveKind, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2};
use crate::load::DEFAULT_OPTIMAL_LOAD;
use crate::machining2d::{CornerRelief, PassStart, StartSide, pocket_started_on};

use super::super::pocket_hsm::{RINGS_FALLBACK, in_air};

const R: f64 = 5.0;
const TOP: f64 = 10.0;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

/// Two levels: z = 5 and z = 0 under a top at 10.
fn params(entry: Entry3D) -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: 40.0,
        retract_z: None,
        top_z: TOP,
        bottom_z: 0.0,
        stepdown: 5.0,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry,
        helix_radius: 2.0,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: crate::links::Links::PLANAR,
    }
}

fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

/// The open bay of the handoff probe: walls at x = 0 and y = +-20, open
/// past the stock edge at x = 35.
fn bay() -> Region {
    rect(0.0, -20.0, 48.0, 20.0)
}

/// The usual pick: a slot whose area ends exactly on the stock edge.
fn slot() -> Region {
    rect(0.0, -20.0, 35.0, 20.0)
}

fn side(start: PassStart, stock: Option<Region>) -> StartSide {
    StartSide { start, stock, around_part: false }
}

fn cut(region: &Region, start: PassStart, stock: Option<Region>, p: &PocketParams) -> Toolpath {
    match pocket_started_on(region, p, &[], &CornerRelief::default(), &side(start, stock)) {
        Ok(t) => t,
        Err(e) => panic!("{start:?}: {e}"),
    }
}

/// The XY points of a move, arcs sampled.
fn xy(m: &crate::cl::Move) -> Vec<Point2> {
    m.chords(0.01).into_iter().flat_map(|(a, b)| [a, b]).collect()
}

/// The descents from above the material: each run of downward moves that
/// starts at or above the top (the clearance rapid, the helix or plunge
/// under it), and every plunge.
fn descents(t: &Toolpath) -> Vec<&crate::cl::Move> {
    let mut out = Vec::new();
    let mut run = false;
    for m in &t.moves {
        let down = m.to.z < m.from.z - 1e-9;
        run = down && (run || m.from.z >= TOP - 1e-9);
        if run || (down && m.kind == MoveKind::Plunge) {
            out.push(m);
        }
    }
    out
}

fn air_entered(t: &Toolpath) {
    assert!(t.notes.iter().any(|n| n.starts_with(AIR_SEEDED)), "{:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.contains(RINGS_FALLBACK) || n.contains("bore helix")), "{:?}", t.notes);
    let ds = descents(t);
    assert!(ds.iter().filter(|m| m.from.z >= TOP - 1e-9).count() >= 2, "one descent a level at least");
    for m in ds {
        for e in xy(m) {
            // The old planner's oracle, not the kernel's.
            assert!(in_air(&stock(), e, R), "a descent in the stock at {e:?}: {m:?}");
        }
    }
}

/// Every move below the top is in the open centre area; inside the stock
/// it is the tool radius off the part (the stock less the area): read on
/// the part, not on the open centre.
fn never_in_the_part(t: &Toolpath, area: &Region, open: &Region) {
    let part = match stock().difference(area) {
        Ok(p) => p,
        Err(e) => panic!("{e}"),
    };
    let mut n = 0;
    for m in t.moves.iter().filter(|m| m.from.z < TOP - 1e-9 || m.to.z < TOP - 1e-9) {
        for q in xy(m) {
            n += 1;
            assert!(open.contains(q) || super::super::adaptive::boundary_dist(open, q) < 1e-3, "off the open centre at {q:?}");
            if stock().contains(q) {
                assert!(!part.contains(q) && super::super::adaptive::boundary_dist(&part, q) >= R - 1e-3, "in the part at {q:?}");
            }
        }
    }
    assert!(n > 100, "{n} points read");
}

fn open_of(area: &Region, p: &PocketParams) -> Region {
    match air_seeded(area, p, &side(PassStart::Outside, Some(stock())), AIR_SEEDED) {
        Ok(Some(Ok((_, open)))) => open,
        other => panic!("no air-seeded plan: {:?}", other.map(|o| o.map(|r| r.map(|_| ())))),
    }
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_slot_ending_on_the_stock_edge_is_planned_from_the_air() {
    let p = params(Entry3D::Helix);
    let t = cut(&slot(), PassStart::Outside, Some(stock()), &p);
    air_entered(&t);
    never_in_the_part(&t, &slot(), &open_of(&slot(), &p));
}

/// The open bay is planned by zones from the air too: every pass after
/// the descent is reached by a floor link, its far corners included (the
/// air-seeded growth before it needed a retract hop there).
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn the_open_bay_is_planned_from_the_air() {
    let p = params(Entry3D::Helix);
    let t = cut(&bay(), PassStart::Outside, Some(stock()), &p);
    air_entered(&t);
    never_in_the_part(&t, &bay(), &open_of(&bay(), &p));
}

/// The corner notch open on two edges is planned from the air at the
/// default load (its returns take the chord where that is shorter).
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_corner_notch_is_planned_from_the_air() {
    let p = params(Entry3D::Helix);
    let notch = rect(10.0, 10.0, 35.0, 35.0);
    let t = cut(&notch, PassStart::Outside, Some(stock()), &p);
    air_entered(&t);
    never_in_the_part(&t, &notch, &open_of(&notch, &p));
}

/// A 16 wide slot out of a stock edge at 30 deg is planned from the air
/// at the default load, its square end corners cleared.
#[test]
fn a_slot_out_of_an_oblique_edge_is_planned_from_the_air() {
    let k = 30f64.to_radians().tan();
    let Ok(l) = Loop::new(vec![Point2::new(-35.0, -35.0), Point2::new(35.0 - 35.0 * k, -35.0), Point2::new(35.0 + 35.0 * k, 35.0), Point2::new(-35.0, 35.0)]) else { panic!("loop") };
    let Ok(oblique) = Region::new(vec![l]) else { panic!("region") };
    let t = cut(&rect(0.0, -8.0, 42.0, 8.0), PassStart::Outside, Some(oblique), &params(Entry3D::Helix));
    assert!(t.notes.iter().any(|n| n.starts_with(AIR_SEEDED)), "{:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.contains(RINGS_FALLBACK) || n.contains("bore helix")), "{:?}", t.notes);
}

/// `t` is `plain` move for move and note for note (`what` names it).
fn assert_same(t: &Toolpath, plain: &Toolpath, what: &str) {
    assert_eq!(t.moves.len(), plain.moves.len(), "{what}: move count");
    assert!(format!("{:?}", t.moves) == format!("{:?}", plain.moves), "{what}: moves");
    assert_eq!(t.notes, plain.notes, "{what}: notes");
}

/// Auto on the open bay with a stock, through `pocket_started_on` (the
/// door of the Pocket and of every caller but the 2D Adaptive
/// operation's, `adaptive_auto_air`), plans as the plain pocket (Auto
/// with no stock is that call; both read in one run: no golden of a
/// build profile).
#[test]
fn the_open_bay_under_auto_is_unchanged() {
    let p = params(Entry3D::Helix);
    let Ok(plain) = super::super::pocket::pocket(&bay(), &p) else { panic!("plain") };
    assert_same(&cut(&bay(), PassStart::Auto, Some(stock()), &p), &plain, "Auto with a stock");
}

/// Under Outside a closed pocket has no air side, so the zone plan's hook
/// hands the plain Outside plan on as it is (both read in one run: no
/// golden of a build profile). Under Auto it is not called.
#[test]
fn a_closed_pocket_is_unchanged() {
    let p = params(Entry3D::Helix);
    let closed = rect(-30.0, -30.0, 30.0, 30.0);
    let r = 0.5 * p.tool_diameter;
    let Ok(center) = super::super::pocket_plan::non_sliver_center(&closed, r + p.stock_to_leave) else { panic!("center") };
    let Ok(out) = super::super::ring_side::resolve(&center, p.strategy, r, &side(PassStart::Outside, Some(stock()))) else { panic!("side") };
    let planned = || match super::super::adaptive_predrilled::passes_from(&closed, &center, &p, "this pocket", &out, &[]) {
        Ok((planned, _)) => planned,
        Err(e) => panic!("plain Outside: {e}"),
    };
    let Ok((hooked, open)) = instead(&closed, &p, &out, planned()) else { panic!("hook") };
    assert!(open.is_none(), "a closed pocket has no open area");
    let (walks, notes, strategy, room, joins) = planned();
    assert!(format!("{:?}", hooked.0) == format!("{walks:?}"), "walks");
    assert_eq!(hooked.1, notes, "notes");
    assert_eq!(hooked.2, strategy, "strategy");
    assert!(format!("{:?}{:?}", hooked.3, hooked.4) == format!("{room:?}{joins:?}"), "entry and joins");
    let t = cut(&closed, PassStart::Outside, Some(stock()), &p);
    assert!(!t.notes.iter().any(|n| n.starts_with(AIR_SEEDED) || n.starts_with(AIR_NOT_USED)), "{:?}", t.notes);
}

/// A room with an 8 mm neck to the stock edge: the tool does not fit the
/// mouth, so there is no air side and the named fallback stands.
#[test]
fn a_narrow_mouth_keeps_the_named_fallback() {
    let Ok(area) = rect(-15.0, -15.0, 15.0, 15.0).union(&rect(0.0, -4.0, 35.0, 4.0)) else { panic!("union") };
    let t = cut(&area, PassStart::Outside, Some(stock()), &params(Entry3D::Helix));
    assert!(t.notes.iter().any(|n| n.contains("in the air past the stock edge") && n.contains(RINGS_FALLBACK)), "{:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.starts_with(AIR_SEEDED)), "{:?}", t.notes);
}

/// A plunge descends in the air as a helix does (the zone plan leads in
/// from the open side, no bore to grow out of); a ramp cannot be proved
/// in the air, so it falls back, and the note says why.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_plunge_descends_in_the_air_and_a_ramp_falls_back_by_name() {
    let p = params(Entry3D::Plunge);
    let t = cut(&slot(), PassStart::Outside, Some(stock()), &p);
    air_entered(&t);
    never_in_the_part(&t, &slot(), &open_of(&slot(), &p));
    let t = cut(&slot(), PassStart::Outside, Some(stock()), &params(Entry3D::Ramp));
    assert!(t.notes.iter().any(|n| n.starts_with(AIR_NOT_USED) && n.contains("ramp")), "{:?}", t.notes);
}

