//! Test parts for 3D Adaptive, built by hand as closed, outward-facing
//! meshes: a stack of axis-aligned rectangles joined ring to ring. Two
//! rings at one Z make a horizontal step (an overhang's underside when the
//! upper ring is larger). Provenance: our own test geometry.

use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::{Point3, Triangle};

/// One ring of a stacked solid: a rectangle `[x0, x1] x [y0, y1]` at `z`.
#[derive(Clone, Copy, Debug)]
pub struct Ring {
    pub z: f64,
    pub x0: f64,
    pub x1: f64,
    pub y0: f64,
    pub y1: f64,
}

impl Ring {
    pub fn new(z: f64, x: (f64, f64), y: (f64, f64)) -> Self {
        Ring { z, x0: x.0, x1: x.1, y0: y.0, y1: y.1 }
    }
    fn corners(&self) -> [Point3; 4] {
        [
            Point3::new(self.x0, self.y0, self.z),
            Point3::new(self.x1, self.y0, self.z),
            Point3::new(self.x1, self.y1, self.z),
            Point3::new(self.x0, self.y1, self.z),
        ]
    }
}

fn push(out: &mut Vec<Triangle>, a: Point3, b: Point3, c: Point3) {
    let u = (b.x - a.x, b.y - a.y, b.z - a.z);
    let v = (c.x - a.x, c.y - a.y, c.z - a.z);
    let n = (u.1 * v.2 - u.2 * v.1, u.2 * v.0 - u.0 * v.2, u.0 * v.1 - u.1 * v.0);
    if n.0.abs() + n.1.abs() + n.2.abs() > 1e-12 {
        out.push(Triangle::new(a, b, c));
    }
}

/// The closed solid through `rings`, bottom to top.
pub fn stacked(rings: &[Ring]) -> Vec<Triangle> {
    let mut out = Vec::new();
    let (Some(first), Some(last)) = (rings.first(), rings.last()) else { return out };
    let b = first.corners();
    push(&mut out, b[0], b[2], b[1]);
    push(&mut out, b[0], b[3], b[2]);
    for w in rings.windows(2) {
        let (lo, hi) = (w[0].corners(), w[1].corners());
        for k in 0..4 {
            let j = (k + 1) % 4;
            push(&mut out, lo[k], lo[j], hi[j]);
            push(&mut out, lo[k], hi[j], hi[k]);
        }
    }
    let t = last.corners();
    push(&mut out, t[0], t[1], t[2]);
    push(&mut out, t[0], t[2], t[3]);
    out
}

/// A 45 degree ramp: 60 x 40 at the base, 20 tall, the +X face sloped.
pub fn wedge() -> Vec<Triangle> {
    stacked(&[Ring::new(0.0, (0.0, 60.0), (0.0, 40.0)), Ring::new(20.0, (0.0, 40.0), (0.0, 40.0))])
}

/// A square pyramid frustum: 60 x 60 at the base, 4 x 4 at the top, 28 tall
/// (every face at 45 degrees).
pub fn pyramid() -> Vec<Triangle> {
    stacked(&[Ring::new(0.0, (0.0, 60.0), (0.0, 60.0)), Ring::new(28.0, (28.0, 32.0), (28.0, 32.0))])
}

/// A mushroom: a 16 x 16 stem from 0 to 14, a 40 x 40 cap from 14 to 22
/// that overhangs the stem by 12 on every side, its top sloped in to 20 x 20.
pub fn mushroom() -> Vec<Triangle> {
    stacked(&[
        Ring::new(0.0, (22.0, 38.0), (22.0, 38.0)),
        Ring::new(14.0, (22.0, 38.0), (22.0, 38.0)),
        Ring::new(14.0, (10.0, 50.0), (10.0, 50.0)),
        Ring::new(18.0, (10.0, 50.0), (10.0, 50.0)),
        Ring::new(22.0, (20.0, 40.0), (20.0, 40.0)),
    ])
}

/// A plain block with vertical walls: 30 x 30 x 20 in the middle of the stock.
pub fn block() -> Vec<Triangle> {
    stacked(&[Ring::new(0.0, (15.0, 45.0), (15.0, 45.0)), Ring::new(20.0, (15.0, 45.0), (15.0, 45.0))])
}

/// An axis-aligned rectangle region.
pub fn rect(x: (f64, f64), y: (f64, f64)) -> Region {
    let pts = vec![Point2::new(x.0, y.0), Point2::new(x.1, y.0), Point2::new(x.1, y.1), Point2::new(x.0, y.1)];
    match Loop::new(pts).and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("test rectangle: {e}"),
    }
}

/// The stock outline every fixture is cut from: the part's box grown by 10.
pub fn stock_for(part: &[Triangle]) -> Region {
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for t in part {
        for p in [t.a, t.b, t.c] {
            x0 = x0.min(p.x);
            y0 = y0.min(p.y);
            x1 = x1.max(p.x);
            y1 = y1.max(p.y);
        }
    }
    rect((x0 - 10.0, x1 + 10.0), (y0 - 10.0, y1 + 10.0))
}
