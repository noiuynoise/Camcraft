//! The stock body a declared contour stands for: the contour's region
//! extruded over the setup stock's height. It is what every reader of the
//! operation's stock (planner and checks) sees instead of the setup stock.
//! Provenance: our own construction; a prism over a triangulated region.

use crate::geo2d::{Point2, Region};
use crate::geometry::{Point3, Triangle};
use crate::machining2d::GenError;

/// The closed, outward prism of `region` between `z0` and `z1`.
pub(super) fn prism(region: &Region, z0: f64, z1: f64) -> Result<Vec<Triangle>, GenError> {
    if !(z0.is_finite() && z1.is_finite() && z1 > z0) {
        return Err(GenError::Invalid("the declared stock contour has no height to stand on - the setup stock has no thickness".into()));
    }
    let caps = region.triangles()?;
    let at = |p: Point2, z: f64| Point3::new(p.x, p.y, z);
    let mut out = Vec::with_capacity(2 * caps.len());
    for [a, b, c] in caps {
        // The cap's winding is read, so it faces out whichever way the fill came.
        let up = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > 0.0;
        let (b, c) = if up { (b, c) } else { (c, b) };
        out.push(Triangle::new(at(a, z1), at(b, z1), at(c, z1)));
        out.push(Triangle::new(at(a, z0), at(c, z0), at(b, z0)));
    }
    // Material stays on the left of every loop (outer CCW, holes CW), so the
    // outward normal is on the right of each edge.
    for l in region.loops() {
        let pts = l.points();
        for k in 0..pts.len() {
            let (a, b) = (pts[k], pts[(k + 1) % pts.len()]);
            out.push(Triangle::new(at(a, z0), at(b, z0), at(b, z1)));
            out.push(Triangle::new(at(a, z0), at(b, z1), at(a, z1)));
        }
    }
    Ok(out)
}
