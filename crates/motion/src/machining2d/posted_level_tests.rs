//! The posted level's readings (2D Adaptive plan F27-F29, D10) on paths
//! built by hand: a bare 60 x 40 block cut by rows of a D10 tool. Ours.

use super::*;
use crate::cl::PathBuilder;
use crate::geo2d::Loop;

const R: f64 = 5.0;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    let Ok(r) = Loop::new(pts).and_then(|l| Region::new(vec![l])) else { panic!("rect") };
    r
}

fn ask(load: f64) -> LevelAsk {
    LevelAsk {
        params: PocketParams {
            blend_radius: None,
            tool_diameter: 2.0 * R,
            stepover: 3.0,
            stock_to_leave: 0.0,
            clearance_z: 20.0,
            retract_z: None,
            top_z: 4.0,
            bottom_z: 0.0,
            stepdown: 2.0,
            feed: 800.0,
            plunge_feed: 200.0,
            climb: true,
            strategy: super::super::PocketStrategy::Adaptive,
            entry: crate::entry::Entry3D::Plunge,
            helix_radius: 2.0,
            optimal_load: load,
            blend_turns: false,
            links: crate::links::Links::PLANAR,
        },
        limit_deg: None,
        keep_out: false,
    }
}

/// The block and the air about it: every row runs out past its ends.
fn block() -> (Region, Region) {
    (rect(-20.0, -20.0, 80.0, 60.0), rect(0.0, 0.0, 60.0, 40.0))
}

/// Rows along X at each `ys` from the air, over the levels Z2 and Z0.
fn rows(ys: &[f64]) -> Toolpath {
    let mut b = PathBuilder::new(Point3::new(-10.0, -10.0, 20.0));
    for z in [2.0, 0.0] {
        for &y in ys {
            b.push(MoveKind::Rapid, Point3::new(-10.0, y, 20.0), None);
            b.set_role(Some(MoveRole::Descent { in_air: true }));
            b.push(MoveKind::Plunge, Point3::new(-10.0, y, z), Some(200.0));
            b.set_role(None);
            b.push(MoveKind::Feed, Point3::new(70.0, y, z), Some(800.0));
            b.push(MoveKind::Rapid, Point3::new(70.0, y, 20.0), None);
        }
    }
    b.finish()
}

/// Rows `step` apart from below the block to above it.
fn stepped(step: f64) -> Vec<f64> {
    (0..).map(|k| -R + (k + 1) as f64 * step).take_while(|y| *y < 40.0 + R + step).collect()
}

fn read_of(path: &Toolpath, a: &LevelAsk) -> Vec<Warning> {
    let (region, stock) = block();
    adaptive_readings(path, &region, Some(&stock), Some(a))
}

#[test]
fn a_level_cut_at_the_load_asked_reads_clean() {
    assert_eq!(read_of(&rows(&stepped(2.0)), &ask(0.2)), vec![]);
}

/// The rows jump 12 mm: a 2 mm strip stands the block's length long - 120 of
/// 2400 mm2 (the film of 0.02 mm a side aside) - and the row past it is a slot.
#[test]
fn a_strip_left_and_the_slot_past_it_are_named_with_their_place_and_figures() {
    let ys: Vec<f64> = stepped(2.0).into_iter().filter(|y| !(12.0..22.0).contains(y)).collect();
    let (below, above) = (ys.iter().copied().filter(|y| *y < 12.0).fold(0.0, f64::max), ys.iter().copied().find(|y| *y >= 22.0).unwrap_or(0.0));
    let w = read_of(&rows(&ys), &ask(0.2));
    let Some(Warning::StockLeftUncut { x_mm, y_mm, z_mm, area_mm2, share, .. }) = w.iter().find(|w| matches!(w, Warning::StockLeftUncut { .. })) else { panic!("{w:?}") };
    let wide = above - below - 2.0 * R - 2.0 * FILM;
    assert!((area_mm2 - 60.0 * wide).abs() < 0.5 && (share - area_mm2 / 2400.0).abs() < 1e-9, "{w:?}");
    assert!(*z_mm == 2.0 && *y_mm > below + R && *y_mm < above - R && (0.0..=60.0).contains(x_mm), "{w:?}");
    let Some(Warning::EngagementExceeded { at, place: Some(p), .. }) = w.iter().find(|w| matches!(w, Warning::EngagementExceeded { .. })) else { panic!("{w:?}") };
    assert!(p.load > 0.9 && p.limit == 0.2 && (p.y_mm - above).abs() < 1e-9, "{w:?}");
    let path = rows(&ys);
    assert!(path.moves[*at].kind == MoveKind::Feed && path.moves[*at].to.y == above && path.moves[*at].to.z == 2.0, "{w:?}");
}

/// A strip under the floor of decision D3 (1 mm2) is dust; "Do not touch"
/// items read the load only.
#[test]
fn dust_and_a_kept_area_are_not_stock_left() {
    let ys = stepped(2.0);
    let (_, stock) = block();
    let nib = rect(0.0, 0.0, 0.9, 0.9);
    let small = rect(-20.0, -20.0, 80.0, 60.0);
    let path = rows(&ys);
    let cut = level_moves(&path, 2.0, 4.0);
    // Only the nib is asked for: cut, nothing left.
    assert!(left(&cut, &floor_walks(&cut, 2.0), &small, &nib, 2.0, &ask(0.2).params, &mut Spent::default()).is_ok_and(|w| w.is_none()));
    let half = rows(&ys[..5]);
    let (region, _) = block();
    let a = LevelAsk { keep_out: true, ..ask(0.2) };
    assert!(adaptive_readings(&half, &region, Some(&stock), Some(&a)).is_empty());
    assert!(adaptive_readings(&half, &region, Some(&stock), Some(&ask(0.2))).iter().any(|w| matches!(w, Warning::StockLeftUncut { .. })));
}

/// Past a count budget the reading is named as not made, never passed.
#[test]
fn a_level_over_the_budget_is_named_not_measured() {
    let (region, stock) = (rect(-20.0, -20.0, 5020.0, 5020.0), rect(0.0, 0.0, 5000.0, 5000.0));
    let w = adaptive_readings(&rows(&[0.0]), &region, Some(&stock), Some(&ask(0.2)));
    assert!(w.iter().any(|w| matches!(w, Warning::LevelNotMeasured { load: true, work, most, .. } if work > most && *most > 0)), "{w:?}");
    assert!(w.iter().any(|w| matches!(w, Warning::StockLeftUncut { .. })), "the other reading still stands: {w:?}");
}

/// D10: Auto planned from the air warns at its first descent in the air;
/// without that note nothing is said.
#[test]
fn auto_from_the_air_warns_at_its_descent() {
    let (region, stock) = block();
    let mut path = rows(&stepped(2.0));
    assert_eq!(adaptive_readings(&path, &region, Some(&stock), None), vec![]);
    path.notes.push(format!("adaptive: {}", crate::machining2d::AUTO_FROM_AIR));
    let w = adaptive_readings(&path, &region, Some(&stock), None);
    assert!(matches!(w[..], [Warning::AutoDescentPastStock { at }] if path.moves[at].kind == MoveKind::Plunge), "{w:?}");
}

/// A level lost is a cut twice as deep as asked: nothing else of the path
/// shows it, so it is named where the next level first cuts.
#[test]
fn a_level_dropped_is_a_cut_too_deep() {
    let whole = rows(&stepped(2.0));
    let half = whole.moves.len() / 2;
    let path = Toolpath { moves: whole.moves[half..].to_vec(), ..Toolpath::default() };
    let w = read_of(&path, &ask(0.2));
    assert!(matches!(w[..], [Warning::CutTooDeep { at, depth_mm, limit_mm }] if path.moves[at].to.z == 0.0 && depth_mm == 4.0 && limit_mm == 2.0), "{w:?}");
}

/// A link run through the standing stock of a DEEPER level and called a cut:
/// the first level reads clean, this one is read itself and named.
#[test]
fn a_link_through_stock_relabelled_as_a_cut_is_still_measured() {
    let mut path = rows(&stepped(2.0));
    let k = path.moves.len() / 2;
    let up = path.moves[k].from;
    let slot = [(MoveKind::Rapid, Point3::new(-10.0, 30.0, 20.0)), (MoveKind::Plunge, Point3::new(-10.0, 30.0, 0.0)), (MoveKind::Feed, Point3::new(70.0, 30.0, 0.0)), (MoveKind::Rapid, Point3::new(70.0, 30.0, 20.0)), (MoveKind::Rapid, up)];
    let mut from = up;
    for (n, (kind, to)) in slot.into_iter().enumerate() {
        path.moves.insert(k + n, Move::new(kind, from, to, Some(800.0)));
        from = to;
    }
    path.roles = vec![crate::cl::RoleSpan { first: 0, last: path.moves.len() - 1, role: MoveRole::Cut }];
    let w = read_of(&path, &ask(0.2));
    assert!(matches!(w[..], [Warning::EngagementExceeded { at, .. }] if at == k + 2), "{w:?}");
}
