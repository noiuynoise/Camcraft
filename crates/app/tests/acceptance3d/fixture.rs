//! The 3D Adaptive acceptance fixtures 3D-1 to 3D-5 (phase 4 of the 3D
//! adaptive design): plain data. A fixture says what the user has (a part,
//! a box of stock) and what he asks (the heights, the coarse and fine steps,
//! the allowances); `run` makes it a real operation, `check` judges the
//! posted path against the fixture alone.
//! Provenance: our own synthetic geometry; no user part, no vendor material.

use super::mesh::{block_with_sloped_cavity, circle_ring, rect_ring, stacked, Ring};
use camcraft_app::geometry::Mesh;

#[derive(Clone, Debug)]
pub struct Fixture {
    pub id: &'static str,
    pub theme: &'static str,
    pub part: Mesh,
    /// The stock box: full extents, centred in XY, Z from 0.
    pub stock: (f64, f64, f64),
    pub top: f64,
    pub bottom: f64,
    pub coarse: f64,
    pub fine: f64,
    pub radial: f64,
    pub axial: f64,
}

impl Fixture {
    /// The same fixture at another fine stepdown.
    pub fn with_fine(&self, fine: f64) -> Fixture {
        Fixture { fine, ..self.clone() }
    }
}

/// 3D-1: a 45 degree ramp on a plate that fills the stock, open on all sides.
pub fn ramp() -> Fixture {
    let part = stacked(&[
        rect_ring(0.0, (-50.0, 50.0), (-40.0, 40.0)),
        rect_ring(5.0, (-50.0, 50.0), (-40.0, 40.0)),
        rect_ring(5.0, (-30.0, 10.0), (-20.0, 20.0)),
        rect_ring(20.0, (-30.0, -5.0), (-20.0, 20.0)),
    ]);
    Fixture { id: "3D-1", theme: "stair law, pass order", part, stock: (100.0, 80.0, 20.0), top: 20.0, bottom: 6.0, coarse: 7.5, fine: 2.5, radial: 0.0, axial: 0.0 }
}

/// 3D-2: a dome-topped round boss on a round plate.
pub fn dome() -> Fixture {
    let n = 48;
    let mut rings: Vec<Ring> = vec![circle_ring(0.0, 40.0, n), circle_ring(5.0, 40.0, n), circle_ring(5.0, 20.0, n), circle_ring(10.0, 20.0, n)];
    // A sphere of radius 25 about z = -5: radius 20 at z 10, flat top at 19.5.
    for k in 1..=19 {
        let z = 10.0 + 0.5 * k as f64;
        rings.push(circle_ring(z, (625.0 - (z + 5.0).powi(2)).sqrt(), n));
    }
    Fixture { id: "3D-2", theme: "curved slope: band width varies along the wall", part: stacked(&rings), stock: (90.0, 90.0, 20.0), top: 20.0, bottom: 5.0, coarse: 7.5, fine: 2.5, radial: 0.0, axial: 0.0 }
}

/// 3D-3: a mushroom - a 16 mm stem under a 40 mm cap that overhangs it.
/// Bottom Z sits at 8 so the cut stays inside the 15 mm flute of the
/// 6 mm end mill; the stem still stands 6 mm under the cap.
pub fn mushroom() -> Fixture {
    let part = stacked(&[
        rect_ring(0.0, (-8.0, 8.0), (-8.0, 8.0)),
        rect_ring(14.0, (-8.0, 8.0), (-8.0, 8.0)),
        rect_ring(14.0, (-20.0, 20.0), (-20.0, 20.0)),
        rect_ring(18.0, (-20.0, 20.0), (-20.0, 20.0)),
        rect_ring(22.0, (-10.0, 10.0), (-10.0, 10.0)),
    ]);
    Fixture { id: "3D-3", theme: "an overhang is never undercut", part, stock: (70.0, 70.0, 22.0), top: 22.0, bottom: 8.0, coarse: 10.0, fine: 2.5, radial: 0.0, axial: 0.0 }
}

/// 3D-4: a closed cavity with 45 degree walls in a block the stock's size.
pub fn cavity() -> Fixture {
    let part = block_with_sloped_cavity(40.0, 30.0, 20.0, 25.0, 20.0, 10.0);
    Fixture { id: "3D-4", theme: "coarse levels helix in; fine levels still enter from air", part, stock: (80.0, 60.0, 20.0), top: 20.0, bottom: 10.0, coarse: 5.0, fine: 1.25, radial: 0.0, axial: 0.0 }
}

/// 3D-5: a block with vertical walls (Bottom Z at 6, inside the flute).
pub fn block() -> Fixture {
    let part = stacked(&[rect_ring(0.0, (-15.0, 15.0), (-15.0, 15.0)), rect_ring(20.0, (-15.0, 15.0), (-15.0, 15.0))]);
    Fixture { id: "3D-5", theme: "no fine passes", part, stock: (70.0, 70.0, 20.0), top: 20.0, bottom: 6.0, coarse: 10.0, fine: 2.5, radial: 0.0, axial: 0.0 }
}

pub fn all() -> Vec<Fixture> {
    vec![ramp(), dome(), mushroom(), cavity(), block()]
}
