//! Plan A4 of the 2D Adaptive rework: a band of stock narrower than the
//! tool round a part, open to the air on its outer side, is cut from the
//! air beside it as a real operation - the Generate command and its
//! verify - and nothing blocks the post. Our own fixtures (a block in a
//! larger box stock).
//!
//! Gate map: covers pathkernel::region_air, motion::machining2d
//! (adaptive::zones, pocket_air_seat), sim::verify (Area mode, law V1).

mod area_support;
mod common;

use camcraft_app::cl::{MoveKind, Toolpath};
use camcraft_app::geo2d::Point2;
use camcraft_app::geometry::Point3;
use camcraft_app::machining2d::PassStart;
use camcraft_app::verify::Warning;

/// Plan A4: a 40 x 30 x 10 block at the origin in a stock `w` mm larger at
/// -X, -Y, +X and +Y, a 10 mm tool from Z10 to Z0 by 5: generated under
/// `start`, with the blocking warnings.
fn band_op(w: [f64; 4], start: PassStart) -> (Toolpath, Vec<Warning>) {
    use area_support::{ImportModel, OpParams, OpType, SrcRef, StockShape, operation};
    use common::solid_part::{plate_cell, walls};
    let (hx, hy) = (BAND_PART.0, BAND_PART.1);
    let mut f = Vec::new();
    let outline = common::solid_part::rect(-hx, -hy, hx, hy);
    walls(&outline, 0.0, 10.0, true, &mut f);
    plate_cell(&outline, None, 0.0, 10.0, &mut f);
    let world = area_support::world_with(Some(ImportModel::from_mesh("part", camcraft_app::geometry::Mesh::from_facets(f))), 0.0, 10.0);
    let mut h = area_support::History::default();
    let loc = camcraft_app::schema::Location { pos: Point3::new(0.5 * (w[2] - w[0]), 0.5 * (w[3] - w[1]), 0.0), ..Default::default() };
    let shape = StockShape::Box { dx: 2.0 * hx + w[0] + w[2], dy: 2.0 * hy + w[1] + w[3], dz: 10.0 };
    h.execute(&world, area_support::SetStock::new(&world, shape, loc).expect("stock"));
    let mut p = operation::retype_params(&area_support::pocket(10.0, 0.0), OpType::Adaptive2D as usize);
    if let OpParams::Adaptive2D { top_z, bottom_z, stepdown, pass_start, .. } = &mut p {
        *top_z = area_support::Height::fixed(10.0);
        *bottom_z = area_support::Height::fixed(0.0);
        *stepdown = 5.0;
        *pass_start = start;
    }
    let o = area_support::op(SrcRef::Entity("part".into()), p, Default::default());
    let (path, warnings) = operation::generate(&world, &o, "").unwrap_or_else(|e| panic!("{w:?} {start:?}: {e}"));
    (path, warnings.into_iter().filter(Warning::blocks_post).collect())
}

/// The half sizes of the bands' part.
const BAND_PART: (f64, f64) = (20.0, 15.0);

/// Every move of `path` below the top keeps the 5 mm cutter off the part,
/// and each side with a band in `w` is cut on its wall.
fn band_is_cut(path: &Toolpath, w: [f64; 4], what: &str) {
    let (hx, hy) = BAND_PART;
    let mut near = [f64::INFINITY; 4];
    for m in path.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.from.z.max(m.to.z) < 10.0 - 1e-6) {
        for (a, b) in m.chords(1e-4) {
            for q in [a, b, Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y))] {
                let d = (q.x.abs() - hx).max(0.0).hypot((q.y.abs() - hy).max(0.0));
                assert!(d >= 5.0 - 5e-3, "{what}: {d:.5} mm off the part at {q:?}");
                for (n, (off, along)) in near.iter_mut().zip([(-q.x - hx, q.y.abs() < 5.0), (-q.y - hy, q.x.abs() < 5.0), (q.x - hx, q.y.abs() < 5.0), (q.y - hy, q.x.abs() < 5.0)]) {
                    if along && off > 0.0 {
                        *n = n.min(off);
                    }
                }
            }
        }
    }
    assert!(near.iter().zip(w).all(|(n, w)| w == 0.0 || *n < 5.03), "{what}: a side is not cut to its wall: {near:?}");
}

/// Plan A4: the band, far narrower than the tool, is cut from the air
/// beside it, and nothing blocks the post.
#[test]
fn a_2_mm_band_round_a_part_generates_and_verifies_with_nothing_blocking() {
    for start in [PassStart::Outside, PassStart::Auto] {
        let what = format!("{start:?}");
        let (path, blocking) = band_op([2.0; 4], start);
        assert!(blocking.is_empty(), "{what}: {blocking:?}\nnotes {:?}", path.notes);
        assert!(path.notes.iter().any(|n| n.contains("the zone plan enters from the air at")), "{what}: {:?}", path.notes);
        band_is_cut(&path, [2.0; 4], &what);
    }
}

/// Plan A4: a band on some sides of the part, and one of uneven width.
/// Its laps are joined by floor links.
#[test]
fn a_band_on_some_sides_or_uneven_generates_and_verifies_with_nothing_blocking() {
    let mut bad = Vec::new();
    for w in [[0.0, 0.0, 2.0, 0.0], [0.0, 0.0, 2.0, 2.0], [0.0, 2.0, 0.0, 2.0], [2.0, 2.0, 2.0, 0.0], [2.0, 2.0, 12.0, 2.0]] {
        let (path, blocking) = band_op(w, PassStart::Auto);
        band_is_cut(&path, w, &format!("{w:?}"));
        if !blocking.is_empty() {
            bad.push(format!("{w:?}: {} of {} moves: {:?}", blocking.len(), path.moves.len(), &blocking[..blocking.len().min(6)]));
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
