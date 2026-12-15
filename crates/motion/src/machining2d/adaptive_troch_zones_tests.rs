//! Pins of 2D Adaptive's trochoidal method under "Pass starts at" Outside
//! (#6102, #5568): an area open past the stock edge is planned by zones
//! from one plunge in the air a level - its channels by trochoidal loops,
//! the rest by passes held to the engagement limit - read on the old
//! planner's own air law (`pocket_hsm::in_air`); no move stands in the
//! part and no feed crosses another. A closed pocket, and Auto with no
//! stock outline, keep the base commit's lanes byte for byte (digests
//! read at c22fdf18d); the operation's Auto plans the open bay as Outside
//! does.

use super::super::adaptive_auto_air::{AUTO_FROM_AIR, TROCH_AUTO_AIR_SEEDED, adaptive_op_trochoidal};
use super::super::adaptive_troch::{AdaptiveTrochParams, WHO, adaptive_trochoidal_on, adaptive_trochoidal_with};
use super::super::pass_start::{PassStart, StartSide};
use super::super::pocket::{PocketParams, PocketStrategy};
use super::super::pocket_air_seat::TROCH_AIR_SEEDED;
use super::super::pocket_hsm::in_air;
use crate::cl::{MoveKind, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2, Region};
use crate::links::Links;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

/// The 70 x 70 stock about the origin.
fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

/// The stock whose right side runs at 30 deg.
fn oblique() -> Region {
    let k = 30f64.to_radians().tan();
    let Ok(l) = Loop::new(vec![Point2::new(-35.0, -35.0), Point2::new(35.0 - 35.0 * k, -35.0), Point2::new(35.0 + 35.0 * k, 35.0), Point2::new(-35.0, 35.0)]) else {
        panic!("loop")
    };
    let Ok(r) = Region::new(vec![l]) else { panic!("stock") };
    r
}

fn params(d: f64, bottom: f64) -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: d,
        stepover: 1.0,
        stock_to_leave: 0.0,
        clearance_z: 10.0,
        top_z: 0.0,
        bottom_z: bottom,
        stepdown: 3.0,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        retract_z: Some(2.0),
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: crate::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: Links::PLANAR,
    }
}

fn outside(stock: Region) -> StartSide {
    StartSide { start: PassStart::Outside, stock: Some(stock), around_part: false }
}

fn cut(region: &Region, p: &PocketParams, side: &StartSide) -> Toolpath {
    match adaptive_trochoidal_on(region, p, &AdaptiveTrochParams::default(), side) {
        Ok(t) => t,
        Err(e) => panic!("refused: {e}"),
    }
}

/// True when a cutting arc of the path changes its height (a helix).
fn has_helix(t: &Toolpath) -> bool {
    t.moves.iter().any(|m| m.kind != MoveKind::Rapid && m.arc.is_some() && (m.from.z - m.to.z).abs() > 1e-9)
}

/// The first sample of a move below the retract plane whose tool disc
/// stands in the part (the stock less the pocket area), 10 um short.
fn in_part(t: &Toolpath, region: &Region, stock: &Region, r: f64, retract: f64) -> Option<(f64, f64, f64)> {
    let Ok(part) = stock.difference(region) else { panic!("part") };
    let Ok(grown) = part.offset(r - 0.01) else { panic!("grown") };
    for m in &t.moves {
        for (a, b) in m.segments3(0.01) {
            for q in [a, b] {
                if q.z < retract - 1e-9 && grown.contains(Point2::new(q.x, q.y)) {
                    return Some((q.x, q.y, q.z));
                }
            }
        }
    }
    None
}

/// The descents from the retract plane into a level: every downward
/// move that starts at or above it, and every plunge.
fn descents(t: &Toolpath, retract: f64) -> Vec<Point2> {
    t.moves.iter().filter(|m| m.to.z < m.from.z - 1e-9 && (m.from.z >= retract - 1e-9 || m.kind == MoveKind::Plunge)).map(|m| Point2::new(m.to.x, m.to.y)).collect()
}

/// The checks every zone-planned trochoidal path keeps: planned from the
/// air (one plunge a level at least, each in air), no helix, nothing in
/// the part, no feed crossing another, and the engagement held on the
/// real stock (the area inside the stock).
fn from_the_air(region: &Region, stock: &Region, p: &PocketParams, t: &Toolpath) {
    let r = 0.5 * p.tool_diameter;
    assert!(t.notes.iter().any(|n| n.starts_with(TROCH_AIR_SEEDED)), "{:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.contains("bore helix")), "{:?}", t.notes);
    assert!(!has_helix(t), "a bore helix is posted");
    let retract = p.retract_z.unwrap_or(p.clearance_z);
    let ds = descents(t, retract);
    assert!(!ds.is_empty(), "no descent");
    for e in &ds {
        assert!(in_air(stock, *e, r), "a descent at {e:?} is not in air");
    }
    assert_eq!(in_part(t, region, stock, r, retract), None, "a move stands in the part");
    assert!(crate::verify::crossed_pairs(t, super::super::ARC_FIT_TOL).is_empty(), "a feed crosses another");
    let Ok(real) = region.intersect(stock) else { panic!("real") };
    let spec = crate::quality::QualitySpec::new(p.tool_diameter);
    let Ok(mut dex) = crate::quality::stock_for(&real, p.top_z, p.bottom_z, p.tool_diameter, &spec) else { panic!("dex") };
    let Ok(q) = crate::quality::measure(t, &mut dex, &spec) else { panic!("measure") };
    assert!(q.max_deg <= super::super::trochoid_slot::DEFAULT_MAX_ENGAGEMENT + ENGAGE_TOL, "{:.1} deg at {:?}: {:?}", q.max_deg, q.max_at, t.notes);
}

/// The measuring stock's read past the planner's (degrees): its cells and
/// rim differ from the planner's raster.
const ENGAGE_TOL: f64 = 5.0;

/// A 16 wide slot that ends on the stock edge, two levels: one lane of
/// loops along it from the air, then the passes that clear its corners.
#[test]
fn a_slot_that_ends_on_the_stock_edge_takes_a_lane_of_loops_from_the_air() {
    let region = rect(0.0, -8.0, 35.0, 8.0);
    let p = params(10.0, -6.0);
    let t = cut(&region, &p, &outside(stock()));
    from_the_air(&region, &stock(), &p, &t);
    assert!(t.notes.iter().any(|n| n.contains("a trochoidal lane of")), "{:?}", t.notes);
}

/// The narrow mouth to a bay (the Spiral fixture E): the neck the Spiral
/// method cannot open at the default load is cleared by loops, then the
/// bay behind it.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_narrow_mouth_is_opened_by_loops_then_the_bay() {
    let Ok(region) = rect(0.0, -12.0, 24.0, 12.0).union(&rect(23.0, -6.0, 45.0, 6.0)) else { panic!("union") };
    let p = params(10.0, -3.0);
    let t = cut(&region, &p, &outside(stock()));
    from_the_air(&region, &stock(), &p, &t);
    assert!(t.notes.iter().any(|n| n.contains("trochoidal zone") && n.contains("a trochoidal lane of")), "{:?}", t.notes);
}

/// A slot out of a stock edge at 30 deg, one level.
#[test]
fn an_oblique_edge_is_entered_from_the_air() {
    let region = rect(0.0, -8.0, 42.0, 8.0);
    let p = params(10.0, -3.0);
    let t = cut(&region, &p, &outside(oblique()));
    from_the_air(&region, &oblique(), &p, &t);
}

/// A closed pocket under Outside keeps the base path move for move; one
/// note says why.
#[test]
fn a_closed_pocket_keeps_its_bore_and_its_path() {
    let region = rect(0.0, -8.0, 30.0, 8.0);
    let p = params(10.0, -3.0);
    let Ok(base) = adaptive_trochoidal_with(&region, &p, &AdaptiveTrochParams::default()) else { panic!("base") };
    let out = cut(&region, &p, &outside(stock()));
    assert_eq!(out.moves, base.moves);
    assert!(has_helix(&out));
    let added: Vec<&String> = out.notes.iter().filter(|n| !base.notes.contains(n)).collect();
    assert_eq!(added.len(), 1, "{added:?}");
    assert!(added[0].contains("no open edge past the stock outline") && added[0].contains("bore helix"), "{added:?}");
}

/// A Retract return between loops keeps the bores, by name: the zone
/// plan reaches its loops on the floor.
#[test]
fn a_retract_return_keeps_the_bores_by_name() {
    let region = rect(0.0, -8.0, 35.0, 8.0);
    let p = params(10.0, -3.0);
    let t = AdaptiveTrochParams { ret: Some(super::super::trochoid_slot::TrochoidReturn::Retract), ..AdaptiveTrochParams::default() };
    let Ok(path) = adaptive_trochoidal_on(&region, &p, &t, &outside(stock())) else { panic!("refused") };
    assert!(has_helix(&path));
    assert!(path.notes.iter().any(|n| n.contains("retract") && n.contains("bore helix")), "{:?}", path.notes);
}

/// `t` is `plain` move for move and note for note (`what` names it).
fn assert_same(t: &Toolpath, plain: &Toolpath, what: &str) {
    assert_eq!(t.moves.len(), plain.moves.len(), "{what}: move count");
    assert!(format!("{:?}", t.moves) == format!("{:?}", plain.moves), "{what}: moves");
    assert_eq!(t.notes, plain.notes, "{what}: notes");
}

/// The plain Trochoidal path of `region` to `bottom`: no pass start read.
fn plain(region: &Region, bottom: f64) -> Toolpath {
    match adaptive_trochoidal_with(region, &params(10.0, bottom), &AdaptiveTrochParams::default()) {
        Ok(t) => t,
        Err(e) => panic!("plain: {e}"),
    }
}

/// Under Auto the paths of a closed pocket and an open slot are the plain
/// path move for move, and a closed pocket under Outside keeps the same
/// moves (all read in one run: no golden of a build profile).
#[test]
fn auto_and_a_closed_pocket_under_outside_post_the_base_path_byte_for_byte() {
    let cases = [("closed", rect(0.0, -8.0, 30.0, 8.0), -3.0), ("slot", rect(0.0, -8.0, 35.0, 8.0), -6.0)];
    for (name, region, bottom) in cases {
        let base = plain(&region, bottom);
        assert_same(&cut(&region, &params(10.0, bottom), &StartSide::from(PassStart::Auto)), &base, name);
        if name == "closed" {
            let out = cut(&region, &params(10.0, bottom), &outside(stock()));
            assert!(format!("{:?}", out.moves) == format!("{:?}", base.moves), "closed under Outside: moves");
            // The operation's Auto with the stock outline: no air side.
            let auto = op_auto(&region, bottom);
            assert_same(&auto, &base, "closed under the operation's Auto");
        }
    }
}

/// The operation's Trochoidal plan under Auto with the stock outline.
fn op_auto(region: &Region, bottom: f64) -> Toolpath {
    let auto = StartSide::from(PassStart::Auto);
    match adaptive_op_trochoidal(region, &params(10.0, bottom), &AdaptiveTrochParams::default(), &auto, Some(&stock())) {
        Ok((t, _)) => t,
        Err(e) => panic!("Auto: {e}"),
    }
}

/// The operation's Auto on the open bay to `bottom` is Outside's zone
/// plan move for move; its notes are Outside's under Auto's words, after
/// the one that says the entry is from the air.
fn auto_is_outside_on_the_bay(bottom: f64) {
    let bay = rect(0.0, -20.0, 48.0, 20.0);
    let (t, out) = (op_auto(&bay, bottom), cut(&bay, &params(10.0, bottom), &outside(stock())));
    assert_eq!(t.moves.len(), out.moves.len(), "move count");
    assert!(format!("{:?}", t.moves) == format!("{:?}", out.moves), "moves");
    let mut said = vec![format!("{WHO}: {AUTO_FROM_AIR}")];
    said.extend(out.notes.iter().map(|n| n.strip_prefix(TROCH_AIR_SEEDED).map_or_else(|| n.clone(), |rest| format!("{TROCH_AUTO_AIR_SEEDED}{rest}"))));
    assert_eq!(t.notes, said, "notes");
    assert!(t.notes.iter().any(|n| n.starts_with(TROCH_AUTO_AIR_SEEDED)), "{:?}", t.notes);
}

/// The open bay under the operation's Auto, two levels, is the Outside
/// plan.
#[test]
#[ignore = "heavy lane: motion heavy: lib (about 40 s in debug for the two-level bay, #6102)"]
fn auto_posts_the_outside_plan_on_the_open_bay() {
    auto_is_outside_on_the_bay(-6.0);
}

/// The open bay under the operation's Auto to one level in place of two.
#[test]
#[ignore = "light lane: the one-level open bay (release); the full test is auto_posts_the_outside_plan_on_the_open_bay"]
fn auto_posts_the_outside_plan_on_the_open_bay_light() {
    auto_is_outside_on_the_bay(-3.0);
}
