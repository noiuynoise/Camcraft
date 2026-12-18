//! #2766: `Region::without_slivers` removes the loops of near-zero area
//! that a boolean leaves, and keeps each real loop as it is.
//!
//! Gate map: covers camcraft_geometry::geo2d (slivers).
//! Provenance: our own regression of our own clean-up rule; no vendor
//! material consulted.

use camcraft_geometry::geo2d::{Loop, Point2, Region};

fn poly(pts: &[(f64, f64)]) -> Region {
    let l = Loop::new(pts.iter().map(|&(x, y)| Point2::new(x, y)).collect()).expect("a loop");
    Region::new(vec![l]).expect("a region")
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    poly(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

/// A 10 x 10 plate with a real 1 x 1 hole, a sliver hole of 3e-7 mm2 and
/// a sliver of material of 3e-7 mm2 that stands apart.
fn plate_with_slivers() -> Region {
    let hole = rect(2.0, 2.0, 3.0, 3.0);
    let sliver_hole = poly(&[(6.0, 6.0), (6.3, 6.0), (6.3, 6.000_002)]);
    let sliver_island = poly(&[(20.0, 0.0), (20.3, 0.0), (20.3, 0.000_002)]);
    rect(0.0, 0.0, 10.0, 10.0)
        .difference(&hole)
        .and_then(|r| r.difference(&sliver_hole))
        .and_then(|r| r.union(&sliver_island))
        .expect("booleans")
}

#[test]
fn without_slivers_drops_near_zero_loops_and_keeps_the_real_ones() {
    let r = plate_with_slivers();
    assert_eq!(r.loops().len(), 4, "the fixture has the plate, the hole and two slivers");
    let clean = r.without_slivers(1e-4);
    assert_eq!(clean.loops().len(), 2, "the plate and its real hole stay");
    for l in clean.loops() {
        assert!(r.loops().contains(l), "a kept loop is not changed");
    }
    assert!((clean.area() - 99.0).abs() < 1e-9, "area {}", clean.area());
    let tris = clean.triangles().expect("the clean region triangulates");
    assert!(!tris.is_empty());
}

#[test]
fn without_slivers_changes_nothing_for_a_clean_region_or_a_bad_measure() {
    let clean = rect(0.0, 0.0, 10.0, 10.0).difference(&rect(2.0, 2.0, 3.0, 3.0)).expect("difference");
    assert_eq!(clean.without_slivers(1e-4), clean);
    let r = plate_with_slivers();
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(r.without_slivers(bad), r, "measure {bad} removes nothing");
    }
}

/// The zone map's `rest` (#6102): the reach of a 10 mm tool round a bar
/// whose end is a 72-gon of R 7.5, less the part of it a 15 mm cut
/// reaches. The two follow the curved wall with differently rounded arc
/// polygons, so `rest` holds sliver loops and lobes pinched into loops.
fn d_bar_rest() -> Region {
    let (r, min_cut) = (5.0, 15.0);
    let stock = rect(0.0, 0.0, 100.0, 60.0);
    let ngon: Vec<(f64, f64)> = (0..72)
        .map(|k| {
            let a = f64::from(k) * std::f64::consts::TAU / 72.0;
            (35.0 + 7.5 * a.cos(), 30.0 + 7.5 * a.sin())
        })
        .collect();
    let rest = || -> Result<Region, camcraft_geometry::geo2d::GeoError> {
        let keep = poly(&ngon).union(&rect(35.0, 22.5, 80.0, 37.5))?;
        let area = stock.difference(&keep)?;
        let keep = stock.difference(&area)?;
        let remove = stock.intersect(&area)?;
        let window = rect(-5.0 * r, -5.0 * r, 100.0 + 5.0 * r, 60.0 + 5.0 * r);
        let legal = window.difference(&keep.offset(r + 0.006)?)?;
        let reach = remove.intersect(&legal.offset(r)?)?;
        let k = 0.5 * min_cut - r;
        let wide = legal.offset(-k)?.offset(k)?;
        reach.difference(&reach.intersect(&wide.offset(r)?)?)
    };
    rest().expect("the rest")
}

#[test]
fn the_rest_of_a_tessellated_round_end_is_clean_after_the_sliver_passes() {
    let rest = d_bar_rest();
    let refused = |r: &Region| r.loops().iter().filter(|l| Region::new(vec![(*l).clone()]).is_err()).count();
    assert!(refused(&rest) > 0, "the fixture holds a loop that crosses itself");
    // Here each refused loop is all sliver (every lobe under 1e-4 mm2):
    // the whole-loop pass drops it, where the lobe pass alone must refuse.
    let lobes = rest.without_pinched_slivers(1e-4).expect("the lobe pass");
    assert_eq!(lobes, rest, "no lobe pass keeps a loop with no real lobe");
    let clean = rest.without_outer_slivers(1e-4).and_then(|r| r.without_pinched_slivers(1e-4)).expect("the passes");
    assert_eq!(refused(&clean), 0, "every loop reads alone");
    let grown: f64 = clean.difference(&rest).expect("difference").loops().iter().map(|l| l.area().abs()).sum();
    assert!(grown <= 1e-12, "the region only shrinks: {grown:e}");
    let lost: f64 = rest.difference(&clean).expect("difference").loops().iter().map(|l| l.area().abs()).sum();
    assert!(lost < 1e-4 * rest.loops().len() as f64, "lost {lost:e} of {} loops", rest.loops().len());
}
