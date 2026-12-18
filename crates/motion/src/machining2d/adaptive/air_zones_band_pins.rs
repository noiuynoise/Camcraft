//! Pins on the bands of stock narrower than the tool round a part (plan
//! A4, the plot fixtures V-AO): cut from the air in laps at or under the
//! load, the last one on the wall, nothing left but inside-corner material.
//! Ours.

use super::super::air_zones;
use super::super::air_zones::AirZones;
use super::super::air_zones_fixtures::Fixture;
use super::super::lift_link::legs;
use super::super::zones::Ask;
use super::{fixture, flaw_of};
use crate::geo2d::{Point2, Region};
use crate::machining2d::pocket_hsm::over_budget;

/// Stock left over this area (mm2) or this share of the reachable stock is
/// left, not crumbs (the floor of plan D3).
const LEFT_MM2: f64 = 1.0;
const LEFT_SHARE: f64 = 0.001;
/// A link's disc may graze standing stock by the link law's own graze, read
/// on the planner's cells: by that and one cell (mm).
const LINK_GRAZE: f64 = super::super::lift_link::GRAZE + CELL;
/// The cell (mm) of the planner's stock for the fixtures' 10 mm tool.
const CELL: f64 = 10.0 / super::super::GRID_PER_D;
/// The film (mm) the offsets' arc margin leaves on a wall: not left stock.
const FILM: f64 = 0.02;

fn geo<T, E: std::fmt::Display>(r: Result<T, E>) -> T {
    r.unwrap_or_else(|e| panic!("{e}"))
}

/// The reachable stock no walk of `z` sweeps.
fn left(z: &AirZones, r: f64) -> Region {
    geo(z.map.reach.difference(&geo(Region::sweep(&z.walks, r + FILM))))
}

/// The floor-link leg whose disc meets stock still standing, if any, read
/// on exact sweeps of the walks before it. Under two cells of the planner's
/// stock is not read: the strip still to cut ends in a needle that thin on
/// the tip of a sharp part (AK), and its cells hold none of it.
fn link_in_stock(z: &AirZones, r: f64) -> Option<String> {
    let mut standing = z.map.reach.clone();
    for (k, w) in z.walks.iter().enumerate() {
        if let (Some(Some(ret)), Some(&from)) = (z.joins.get(k), k.checked_sub(1).and_then(|j| z.walks[j].last())) {
            for (p, q, _, _) in legs(from, ret) {
                let disc = geo(Region::sweep(&[vec![p, q]], r - LINK_GRAZE));
                let hit = geo(standing.intersect(&disc)).area();
                if hit > 2.0 * CELL * CELL {
                    return Some(format!("the link to walk {k} meets {hit:.3} mm2 of stock on ({:.2}, {:.2}) - ({:.2}, {:.2})", p.x, p.y, q.x, q.y));
                }
            }
        }
        standing = geo(standing.difference(&geo(Region::sweep(std::slice::from_ref(w), r + FILM))));
    }
    None
}

/// The distances from `at` (a point of the wall) along `n` (out of the
/// part) at which a cutting segment of `z` crosses, nearest first, and the
/// distance of the last segment walked there, cutting or not (a lap closed
/// over its blend may take only a film).
fn laps(z: &AirZones, at: Point2, n: (f64, f64)) -> (Vec<f64>, Option<f64>) {
    let (mut out, mut last) = (Vec::new(), None);
    for (w, m) in z.walks.iter().zip(&z.marks) {
        for (s, &load) in w.windows(2).zip(m) {
            // Along the wall (t) and off it (d).
            let td = |p: Point2| ((p.y - at.y) * n.0 - (p.x - at.x) * n.1, (p.x - at.x) * n.0 + (p.y - at.y) * n.1);
            let ((t0, d0), (t1, d1)) = (td(s[0]), td(s[1]));
            let d = d0 + (d1 - d0) * t0 / (t0 - t1);
            if (t0 <= 0.0) != (t1 <= 0.0) && d > 0.0 {
                last = Some(d);
                if load > super::super::BITE_LOAD {
                    out.push(d);
                }
            }
        }
    }
    out.sort_by(f64::total_cmp);
    (out, last)
}

/// The plan of band `id`, held to the requirements of A4.
fn band(id: &str) -> (Fixture, Ask, AirZones) {
    let (f, a, z) = sound(id);
    assert!(!z.notes.iter().any(|n| n.contains("left standing")), "{id}: {:?}", z.notes);
    let rest = left(&z, a.r).area();
    assert!(rest <= LEFT_MM2 && rest <= LEFT_SHARE * z.map.reach.area(), "{id}: {rest:.3} mm2 of {:.1} left", z.map.reach.area());
    (f, a, z)
}

/// Band `id` round a part with a sharp inside corner at `c`: the load
/// keeps the tool out of the corner's last crescent (its rim meets both
/// walls at once, a quarter turn, however thin the stock is). It is at most
/// what the tool's own radius keeps there, within a tool diameter of
/// the corner; nothing else is left (a run into the crescent may find no
/// landing: what stands at the end is read, not the notes).
fn cornered(id: &str, c: Point2) {
    let (_, a, z) = sound(id);
    let left = left(&z, a.r);
    let near = geo(Region::sweep(&[vec![c]], 2.0 * a.r));
    let (crescent, rest) = (geo(left.intersect(&near)).area(), geo(left.difference(&near)).area());
    println!("{id}: crescent {crescent:.3} mm2, elsewhere {rest:.3}");
    assert!(crescent <= (1.0 - std::f64::consts::FRAC_PI_4) * a.r * a.r, "{id}: {crescent:.3} mm2 left in the corner");
    assert!(rest <= LEFT_MM2 && rest <= LEFT_SHARE * z.map.reach.area(), "{id}: {rest:.3} mm2 left off the corner");
}

/// The plan of `id`, held to all but what it leaves.
fn sound(id: &str) -> (Fixture, Ask, AirZones) {
    let (f, a) = fixture(id);
    let z = air_zones(&f.area, &f.stock, &a).unwrap_or_else(|e| panic!("{id}: refused: {e}"));
    println!("{id}: worst {:.4} rest {:.3}% cut {:.0} air {:.0} lift {:.0} walks {} {:?}", z.worst.0, z.rest * 100.0, z.travel.cut, z.travel.air, z.travel.lift, z.walks.len(), z.notes);
    if let Some(why) = flaw_of(&f, &a, &z) {
        panic!("{id}: {why}");
    }
    assert_eq!(z.hops(), 0, "{id}: hops");
    assert_eq!(over_budget(&z.travel, 1), None, "{id}: {:?}", z.travel);
    assert_eq!(link_in_stock(&z, a.r), None, "{id}");
    (f, a, z)
}

/// The box part's bands (`sides`: a wall's middle, its outward normal, the
/// band's width) cut in `want` laps, each but the last closed over the
/// short blend that leads onto it: at any place one lap more than `want`
/// at most, at most places `want`. The last lap is on the wall.
fn lapped(id: &str, z: &AirZones, a: &Ask, sides: &[(f64, f64, (f64, f64), f64)], want: usize) {
    let (mut n, mut over) = (0, 0);
    for &(x, y, dir, w) in sides {
        for t in [-9.1, -4.7, 0.0, 4.7, 9.1] {
            let (mut d, last) = laps(z, Point2::new(x - dir.1 * t, y + dir.0 * t), dir);
            // A closing lap that takes a film under the bite is a lap.
            if let (Some(l), Some(&first)) = (last, d.first()) && l < first - FILM {
                d.insert(0, l);
            }
            assert!(d.len() == want || d.len() == want + 1, "{id}: a {w} mm band at ({x}, {y}) {t} in {want} laps: {d:?}");
            assert!(last.is_some_and(|l| l - a.r <= FILM), "{id}: the last lap at ({x}, {y}) {t} stands {last:?} off the wall: {d:?}");
            n += 1;
            over += usize::from(d.len() > want);
        }
    }
    assert!(2 * over <= n, "{id}: {over} of {n} places are cut in more than {want} laps");
}

/// The sides of the fixtures' box part, with the band widths `w` at -X,
/// -Y, +X, +Y.
fn sides(w: [f64; 4]) -> Vec<(f64, f64, (f64, f64), f64)> {
    let at = [(-20.0, 0.0, (-1.0, 0.0)), (0.0, -15.0, (0.0, -1.0)), (20.0, 0.0, (1.0, 0.0)), (0.0, 15.0, (0.0, 1.0))];
    at.iter().zip(w).filter(|(_, w)| *w > 0.0).map(|(&(x, y, n), w)| (x, y, n, w)).collect()
}

/// Band `id` of widths `w`, cut in as many laps as the load needs: the
/// widest band over the load width of a pass.
fn boxed(id: &str, w: [f64; 4]) {
    let (_, a, z) = band(id);
    let widest = w.iter().fold(0.0f64, |m, &v| m.max(v));
    lapped(id, &z, &a, &sides(w), (widest / a.step - 1e-6).ceil() as usize);
}

#[test]
fn v_2_mm_band_on_all_sides() {
    boxed("V", [2.0; 4]);
}

#[test]
fn w_3_mm_band_on_all_sides() {
    boxed("W", [3.0; 4]);
}

#[test]
fn x_2_mm_band_round_a_round_boss() {
    band("X");
}

#[test]
fn y_2_mm_band_along_an_l_with_a_sharp_inside_corner() {
    cornered("Y", Point2::new(-5.0, -5.0));
}

#[test]
fn z_uneven_band_2_and_12_mm() {
    band("Z");
}

#[test]
fn aa_half_mm_band() {
    boxed("AA", [0.5; 4]);
}

#[test]
fn ab_band_just_under_the_load_width() {
    boxed("AB", [1.3; 4]);
}

/// The same width all round, its corners round.
#[test]
fn ao_even_band_just_under_the_load_width() {
    boxed("AO", [1.3; 4]);
}

#[test]
fn ac_band_just_over_the_load_width() {
    boxed("AC", [1.6; 4]);
}

#[test]
fn ad_5_mm_band_on_all_sides() {
    boxed("AD", [5.0; 4]);
}

#[test]
fn ae_8_mm_band_on_all_sides() {
    boxed("AE", [8.0; 4]);
}

#[test]
fn af_band_as_wide_as_the_tool() {
    boxed("AF", [10.0; 4]);
}

#[test]
fn ag_2_mm_band_on_one_side() {
    boxed("AG", [0.0, 0.0, 2.0, 0.0]);
}

#[test]
fn ah_2_mm_band_on_two_sides_at_a_corner() {
    boxed("AH", [0.0, 0.0, 2.0, 2.0]);
}

#[test]
fn ai_2_mm_band_on_two_opposite_sides() {
    boxed("AI", [0.0, 2.0, 0.0, 2.0]);
}

#[test]
fn aj_2_mm_band_on_three_sides() {
    boxed("AJ", [2.0, 2.0, 2.0, 0.0]);
}

#[test]
fn ak_band_round_a_triangle() {
    band("AK");
}

#[test]
fn al_2_mm_band_along_an_l_with_a_round_inside_corner() {
    band("AL");
}

#[test]
fn am_even_band_round_sharp_outside_corners() {
    boxed("AM", [2.0; 4]);
}

#[test]
fn an_5_mm_band_along_an_l_with_a_sharp_inside_corner() {
    cornered("AN", Point2::new(-5.0, -5.0));
}

#[test]
fn v5_2_mm_band_at_load_half() {
    boxed("V5", [2.0; 4]);
}

#[test]
fn ae5_8_mm_band_at_load_half() {
    boxed("AE5", [8.0; 4]);
}
