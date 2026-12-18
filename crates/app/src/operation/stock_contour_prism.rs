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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo2d::Loop;

    fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
        Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop")
    }

    /// The signed volume of a closed mesh by the divergence theorem: positive
    /// where every facet faces out.
    fn volume(tris: &[Triangle]) -> f64 {
        tris.iter()
            .map(|t| {
                let (a, b, c) = (t.a, t.b, t.c);
                (a.x * (b.y * c.z - b.z * c.y) - a.y * (b.x * c.z - b.z * c.x) + a.z * (b.x * c.y - b.y * c.x)) / 6.0
            })
            .sum()
    }

    #[test]
    fn a_prism_is_closed_and_faces_out_with_a_hole_too() {
        let plain = Region::new(vec![square(0.0, 0.0, 10.0, 10.0)]).expect("region");
        assert!((volume(&prism(&plain, 1.0, 6.0).expect("prism")) - 500.0).abs() < 1e-6);
        let holed = Region::new(vec![square(0.0, 0.0, 10.0, 10.0), square(4.0, 4.0, 6.0, 6.0)]).expect("region");
        let v = volume(&prism(&holed, 0.0, 5.0).expect("prism"));
        assert!((v - 96.0 * 5.0).abs() < 1e-6, "{v}");
    }

    #[test]
    fn a_stock_with_no_height_is_refused_by_name() {
        let r = Region::new(vec![square(0.0, 0.0, 1.0, 1.0)]).expect("region");
        assert!(prism(&r, 2.0, 2.0).is_err() && prism(&r, f64::NAN, 2.0).is_err());
    }
}
