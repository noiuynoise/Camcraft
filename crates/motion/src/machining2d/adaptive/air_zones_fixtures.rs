//! The zone plan's plot fixtures A-U and their load / method variants
//! (#6102): synthetic stocks and areas for the plot sheet and the pins
//! on it. A-G are the prototype's (`air_zones_tests::fixtures`). Ours.

use super::air_zones::AirZones;
use super::air_zones_tests::{fixtures, poly, rect};
use super::zones::WalkKind;
use crate::geo2d::Region;
use crate::load::DEFAULT_OPTIMAL_LOAD;

/// One plot fixture: `id` (a `t` ends the Trochoidal method's, a `5`
/// the load 0.5's), its caption, area, stock and load (ae/D).
#[derive(Clone)]
pub(super) struct Fixture {
    pub id: String,
    pub name: String,
    pub area: Region,
    pub stock: Region,
    pub load: f64,
}

impl Fixture {
    /// Does this fixture plan with the Trochoidal method (loops on)?
    pub fn troch(&self) -> bool {
        self.id.ends_with('t')
    }
}

fn ngon(cx: f64, cy: f64, rad: f64, n: usize) -> Region {
    let pts: Vec<(f64, f64)> = (0..n)
        .map(|k| {
            let a = k as f64 * std::f64::consts::TAU / n as f64;
            (cx + rad * a.cos(), cy + rad * a.sin())
        })
        .collect();
    poly(&pts)
}

fn u(a: &Region, b: &Region) -> Region {
    a.union(b).unwrap_or_else(|e| panic!("union {e}"))
}

fn d(a: &Region, b: &Region) -> Region {
    a.difference(b).unwrap_or_else(|e| panic!("difference {e}"))
}

/// Every fixture, in the sheet's order.
pub(super) fn sheet_fixtures() -> Vec<Fixture> {
    let dl = DEFAULT_OPTIMAL_LOAD;
    let mut v: Vec<Fixture> = Vec::new();
    let mut add = |id: &str, name: &str, area: Region, stock: &Region, load: f64| {
        v.push(Fixture { id: id.into(), name: name.into(), area, stock: stock.clone(), load });
    };
    for (name, area, stock) in fixtures() {
        add(&name[..1], &name[3..], area, &stock, dl);
    }
    let stock = rect(-35.0, -35.0, 35.0, 35.0);
    let big = rect(-48.0, -48.0, 48.0, 48.0);
    let l_part = u(&rect(-35.0, -35.0, -15.0, 20.0), &rect(-35.0, -35.0, 10.0, -15.0));
    add("H", "L part against two stock edges", d(&big, &l_part), &stock, dl);
    let t_part = u(&rect(-25.0, 22.0, 25.0, 35.0), &rect(-6.0, -15.0, 6.0, 23.0));
    add("I", "T part from the +Y stock edge", d(&big, &t_part), &stock, dl);
    let two = |g: f64| u(&rect(-17.0 - g / 2.0, -10.0, -g / 2.0, 10.0), &rect(g / 2.0, -10.0, 17.0 + g / 2.0, 10.0));
    add("J", "two islands, 6 mm gap (< tool)", d(&big, &two(6.0)), &stock, dl);
    add("K", "two islands, 14 mm gap (> tool)", d(&big, &two(14.0)), &stock, dl);
    add("L", "part overhanging the +X stock edge", d(&big, &rect(5.0, -15.0, 50.0, 15.0)), &stock, dl);
    add("M", "ring: 4 mm at +X (< tool), 13 mm elsewhere", d(&big, &rect(-22.0, -22.0, 31.0, 22.0)), &stock, dl);
    let s_n = rect(0.0, 0.0, 100.0, 60.0);
    let keep_n = u(&ngon(35.0, 30.0, 7.5, 72), &rect(35.0, 22.5, 80.0, 37.5));
    add("N", "D-ended bar, 72-gon r 7.5 (loopdiag pin)", d(&s_n, &keep_n), &s_n, dl);
    add("O", "round boss, 96-gon r 15, off centre", d(&big, &ngon(5.0, -3.0, 15.0, 96)), &stock, dl);
    let p_area = u(&u(&rect(-48.0, -15.0, -10.0, 15.0), &rect(-11.0, -7.0, 11.0, 7.0)), &rect(10.0, -15.0, 28.0, 15.0));
    add("P", "channel 30 / 14 / 30 wide, open at -X only", p_area, &stock, dl);
    add("Q", "long 14 wide channel, open at both ends", rect(-70.0, -7.0, 70.0, 7.0), &rect(-60.0, -25.0, 60.0, 25.0), dl);
    add("R", "40 wide slot open at +Y and -Y", rect(-20.0, -48.0, 20.0, 48.0), &stock, dl);
    let s_s = d(&stock, &rect(-12.0, 12.0, 12.0, 40.0));
    add("S", "concave (U) stock round a boss", d(&big, &rect(-15.0, -22.0, 15.0, 0.0)), &s_s, dl);
    let dia = poly(&[(35.0, 0.0), (15.0, 20.0), (-5.0, 0.0), (15.0, -20.0)]);
    add("T", "diamond touching +X stock edge at a point", d(&big, &dia), &stock, dl);
    let keep_u = u(&ngon(-5.0, 0.0, 7.5, 96), &rect(-5.0, -7.5, 20.0, 7.5));
    add("U", "D-ended bar, 96-gon r 7.5, open all round", d(&big, &keep_u), &stock, dl);
    // The load 0.5 variants, then the Trochoidal method's.
    let by = |v: &[Fixture], id: &str| v.iter().find(|f| f.id == id).cloned().unwrap_or_else(|| panic!("no fixture {id}"));
    let mut more = Vec::new();
    for (id, src) in [("E5", "E"), ("H5", "H"), ("P5", "P")] {
        more.push(Fixture { id: id.into(), load: 0.5, ..by(&v, src) });
    }
    v.extend(more);
    let mut more = Vec::new();
    for (id, src, load) in [("Et", "E", dl), ("Pt", "P", dl), ("Qt", "Q", dl), ("Mt", "M", dl), ("Rt", "R", dl), ("Jt", "J", dl), ("E5t", "E", 0.5), ("P5t", "P", 0.5), ("Q5t", "Q", 0.5)] {
        let f = by(&v, src);
        more.push(Fixture { id: id.into(), name: format!("{} [Trochoidal]", f.name), load, ..f });
    }
    v.extend(more);
    v
}

/// The kind of each walk of `z`, as the plot tools name it: "spiral",
/// "troch" (a trochoidal lane's loops) or "neck" (a clearing pass of a
/// trochoidal zone). Read off the plan's typed kinds, not its notes.
pub(super) fn walk_kinds(z: &AirZones) -> Vec<&'static str> {
    z.kinds
        .iter()
        .map(|k| match k {
            WalkKind::Spiral => "spiral",
            WalkKind::Lane => "troch",
            WalkKind::Neck => "neck",
        })
        .collect()
}

/// The level's regions of every Spiral sheet fixture under `tune`.
pub(crate) fn fixture_maps(tune: crate::adaptive_tune::AdaptiveTune) -> Vec<(String, Result<super::zones::Map, super::zones::ZoneError>)> {
    let all = sheet_fixtures().into_iter().filter(|f| !f.troch());
    all.map(|f| (f.id.clone(), super::zones::Map::new(&f.area, &f.stock, &super::zones::Ask { tune, ..super::air_zones_tests::ask_at(f.load) }))).collect()
}
