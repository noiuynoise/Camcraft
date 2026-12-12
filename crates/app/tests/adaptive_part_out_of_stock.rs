//! #6102 review: a 2D Adaptive plan from the air reads everything past the
//! stock outline as free air, so part material that stands past the stock
//! must be taken out of that air (`machining2d::part_air`, as `generate`
//! folds it: the part outside the stock joins the outline the air plans
//! read and leaves the area; the verdicts read it grown by the stock to
//! leave). These pins hold, on the open U pocket of
//! `examples/catalog/2d/adaptive-pocket` (6 mm tool, 0.5 mm stock to leave)
//! with a part block standing past the stock in front of its open edge:
//!
//! - law (b) convicts a hand-built move through that block when the
//!   verdicts read the fold, and missed it on the bare stock outline;
//! - under Outside and Auto every tool centre of the Spiral plan, its
//!   descent included, stays r + leave off the block (less the offsets'
//!   chord tolerance), where the plan on the bare outline came within it;
//!   the plan still verifies clean;
//! - what Auto does there: it plans from the air past the open side the
//!   block leaves (one descent above the block, X37.08 Y7.48), with its
//!   Auto note; no fallback.
//!
//! Gate map: covers motion::machining2d (part_air, adaptive_auto_air,
//! pocket_air_seat, zones), sim::verify (law (b), Area mode).
//! Provenance: our own regression of the review finding; no vendor
//! material consulted.

use camcraft_app::cl::{Move, MoveKind, Toolpath};
use camcraft_app::geo2d::{Loop, Point2, Region};
use camcraft_app::geometry::Point3;
use camcraft_app::machining2d::{
    AUTO_AIR_SEEDED, AUTO_FROM_AIR, CornerRelief, PassStart, PocketParams, PocketStrategy, StartSide, adaptive_op_spiral, part_air, zone_verify_region,
};
use camcraft_app::machining3d::Entry3D;
use camcraft_app::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

const TOL: f64 = 0.01;
const R: f64 = 3.0;
const LEAVE: f64 = 0.5;
/// The offsets' chord tolerance the zone plan's legal centres allow for.
const CHORD: f64 = 0.006;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    Region::new(vec![Loop::new(pts).expect("loop")]).expect("region")
}

/// The catalog case's floor: open at the stock edge X30.
fn pocket() -> Region {
    rect(-10.0, -10.0, 30.0, 10.0)
}

fn stock() -> Region {
    rect(-30.0, -20.0, 30.0, 20.0)
}

/// Part material past the stock, in front of the lower half of the mouth.
fn block() -> Region {
    rect(32.0, -25.0, 45.0, -2.0)
}

/// A neighbour part past the stock, in front of the upper half of the
/// mouth (`generate` folds the neighbour parts' shadow in with the part's;
/// `adaptive_part_air`'s own pin holds that).
fn neighbour() -> Region {
    rect(32.0, 2.0, 45.0, 25.0)
}

/// Each body past the stock, named.
fn bodies() -> [(&'static str, Region); 2] {
    [("part", block()), ("neighbour", neighbour())]
}

fn params() -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 3.0,
        stock_to_leave: LEAVE,
        clearance_z: 27.0,
        retract_z: None,
        top_z: 12.0,
        bottom_z: 6.5,
        stepdown: 3.0,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: camcraft_app::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: camcraft_app::links::Links::PLANAR,
    }
}

fn tool() -> ToolGeom {
    ToolGeom { radius: R, nose_radius: 0.0, flute_len: 30.0, shank_radius: R, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 }
}

fn gouges(path: &Toolpath, region: &Region) -> Vec<usize> {
    let (tool, stock) = (tool(), stock());
    let cx = VerifyContext {
        region,
        stock: Some(&stock),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 12.0,
        clearance_z: 27.0,
        stock_to_leave: LEAVE,
        gouge_tol: TOL,
        z_tol: 1e-6,
        ..Default::default()
    };
    verify(path, &cx).into_iter().filter_map(|w| if let Warning::Gouge { at } = w { Some(at) } else { None }).collect()
}

/// The distance of segment `ab` from segment `pq`.
fn seg_dist(a: Point2, b: Point2, p: Point2, q: Point2) -> f64 {
    let pt_seg = |x: Point2, s: Point2, t: Point2| {
        let (dx, dy) = (t.x - s.x, t.y - s.y);
        let l2 = dx * dx + dy * dy;
        let u = if l2 > 0.0 { (((x.x - s.x) * dx + (x.y - s.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        (x.x - s.x - u * dx).hypot(x.y - s.y - u * dy)
    };
    let cross = |o: Point2, s: Point2, t: Point2| (s.x - o.x) * (t.y - o.y) - (s.y - o.y) * (t.x - o.x);
    let (d1, d2, d3, d4) = (cross(a, b, p), cross(a, b, q), cross(p, q, a), cross(p, q, b));
    if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
        return 0.0;
    }
    pt_seg(a, p, q).min(pt_seg(b, p, q)).min(pt_seg(p, a, b)).min(pt_seg(q, a, b))
}

/// The least distance (mm) of any tool centre of a move below the
/// clearance plane (every cut, link and descent) from `part`, and where.
fn nearest(path: &Toolpath, part: &Region) -> (f64, Point2) {
    let mut best = (f64::INFINITY, Point2::new(f64::NAN, f64::NAN));
    for m in path.moves.iter().filter(|m| m.kind != MoveKind::Rapid || m.from.z.min(m.to.z) < 12.0) {
        for (a, b) in m.chords(1e-4) {
            if part.contains(a) {
                return (0.0, a);
            }
            for l in part.loops() {
                let p = l.points();
                for i in 0..p.len() {
                    let d = seg_dist(a, b, p[i], p[(i + 1) % p.len()]);
                    if d < best.0 {
                        best = (d, a);
                    }
                }
            }
        }
    }
    best
}

/// The Spiral plan under `start` on `outline` and `region`, as `generate`
/// hands them (Outside: `side.stock`; Auto: `air_stock`).
fn spiral(start: PassStart, region: &Region, outline: &Region) -> (Toolpath, bool) {
    let (side, air_stock) = match start {
        PassStart::Auto => (StartSide::from(PassStart::Auto), Some(outline.clone())),
        _ => (StartSide { start, stock: Some(outline.clone()), around_part: false }, None),
    };
    adaptive_op_spiral(region, &params(), &[], &CornerRelief::default(), &side, air_stock.as_ref()).expect("plans")
}

#[test]
fn law_b_convicts_a_move_through_the_part_past_the_stock() {
    for (what, body) in bodies() {
        let fold = part_air(&pocket(), &stock(), &body).expect("fold").expect("the body stands past the stock");
        // In the air beside the mouth, then across the body, at the floor.
        let path = Toolpath { moves: vec![Move::new(MoveKind::Feed, Point3::new(38.0, 0.0, 6.5), Point3::new(38.0, 20.0_f64.copysign(body_y(&body)), 6.5), Some(800.0))], ..Default::default() };
        let folded = zone_verify_region(fold.region.clone(), Some(&fold.verify_outline(LEAVE).expect("outline")), true, R, LEAVE).expect("verify region");
        assert_eq!(gouges(&path, &folded), vec![0], "{what}: the move across the body is convicted");
        let bare = zone_verify_region(pocket(), Some(&stock()), true, R, LEAVE).expect("verify region");
        assert!(gouges(&path, &bare).is_empty(), "{what}: the bare outline reads the body as air: the finding");
    }
}

/// The Y of the middle of `body`.
fn body_y(body: &Region) -> f64 {
    let (lo, hi) = body.bounds().expect("bounds");
    0.5 * (lo.y + hi.y)
}

#[test]
fn outside_and_auto_keep_every_centre_r_plus_leave_off_the_part() {
    for (what, body) in bodies() {
        let fold = part_air(&pocket(), &stock(), &body).expect("fold").expect("the body stands past the stock");
        let verify_region = zone_verify_region(fold.region.clone(), Some(&fold.verify_outline(LEAVE).expect("outline")), true, R, LEAVE).expect("verify region");
        for start in [PassStart::Outside, PassStart::Auto] {
            let (bare, bare_air) = spiral(start, &pocket(), &stock());
            let (d0, at0) = nearest(&bare, &body);
            assert!(bare_air && d0 < R + LEAVE, "{what} {start:?}: the plan on the bare outline came {d0:.3} mm off the body at {at0:?}: the finding");
            let (path, air) = spiral(start, &fold.region, &fold.outline);
            assert!(air, "{what} {start:?}: still a zone plan from the air, notes {:?}", path.notes);
            let (d, at) = nearest(&path, &body);
            assert!(d >= R + LEAVE - CHORD, "{what} {start:?}: a centre {d:.4} mm off the body at {at:?}");
            assert!(gouges(&path, &verify_region).is_empty(), "{what} {start:?}: verifies clean against the folded air");
            println!("{what} {start:?}: nearest {d:.4} mm (bare {d0:.4} mm), notes {:?}", &path.notes[..path.notes.len().min(3)]);
        }
    }
}

#[test]
fn auto_plans_from_the_air_the_part_leaves_open() {
    let fold = part_air(&pocket(), &stock(), &block()).expect("fold").expect("the block stands past the stock");
    let (path, air) = spiral(PassStart::Auto, &fold.region, &fold.outline);
    assert!(air, "notes {:?}", path.notes);
    assert!(path.notes.iter().any(|n| n.contains(AUTO_FROM_AIR)), "{:?}", path.notes);
    // The one descent stands in the air above the block, past the open
    // side it leaves (the block's top edge is Y-2).
    let entry = path.notes.iter().find(|n| n.starts_with(AUTO_AIR_SEEDED)).unwrap_or_else(|| panic!("the zone plan's entry note: {:?}", path.notes));
    assert_eq!(entry, &format!("{AUTO_AIR_SEEDED} (37.08, 7.48), past the open edge of the stock"));
}
