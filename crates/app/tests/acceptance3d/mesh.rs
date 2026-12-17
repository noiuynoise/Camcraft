//! Hand-built closed meshes for the 3D Adaptive acceptance fixtures: solids
//! stacked from rings of one vertex count (squares, or polygons round a
//! dome), and a block with a sloped closed cavity. Every triangle is turned
//! to face outward by a hint, so a fixture cannot carry a flipped face.
//! Provenance: our own synthetic geometry; no user part, no vendor material.

use camcraft_app::geometry::{Mesh, Point3, Triangle};

/// One ring of a stacked solid: a convex polygon (counter-clockwise from
/// above) at height `z`.
#[derive(Clone, Debug)]
pub struct Ring {
    pub z: f64,
    pub pts: Vec<(f64, f64)>,
}

pub fn rect_ring(z: f64, x: (f64, f64), y: (f64, f64)) -> Ring {
    Ring { z, pts: vec![(x.0, y.0), (x.1, y.0), (x.1, y.1), (x.0, y.1)] }
}

pub fn circle_ring(z: f64, r: f64, n: usize) -> Ring {
    let pts = (0..n)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            (r * a.cos(), r * a.sin())
        })
        .collect();
    Ring { z, pts }
}

fn sub(a: Point3, b: Point3) -> (f64, f64, f64) {
    (a.x - b.x, a.y - b.y, a.z - b.z)
}

/// Push `a b c`, turned so its normal points along `hint` (dropped when
/// degenerate).
fn tri(out: &mut Vec<Triangle>, a: Point3, b: Point3, c: Point3, hint: (f64, f64, f64)) {
    let (u, v) = (sub(b, a), sub(c, a));
    let n = (u.1 * v.2 - u.2 * v.1, u.2 * v.0 - u.0 * v.2, u.0 * v.1 - u.1 * v.0);
    let len = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
    if len < 1e-12 {
        return;
    }
    if n.0 * hint.0 + n.1 * hint.1 + n.2 * hint.2 >= 0.0 {
        out.push(Triangle::new(a, b, c));
    } else {
        out.push(Triangle::new(a, c, b));
    }
}

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// Outward hint of a side face between two rings: away from the rings'
/// centre in XY, plus `up` (+1 for a step out going up, which faces down).
fn side_hint(a: Point3, b: Point3, c: Point3, centre: (f64, f64), vertical: f64) -> (f64, f64, f64) {
    let m = ((a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0);
    (m.0 - centre.0, m.1 - centre.1, vertical)
}

/// The closed solid through `rings`, bottom to top.
pub fn stacked(rings: &[Ring]) -> Mesh {
    let mut out = Vec::new();
    let (Some(first), Some(last)) = (rings.first(), rings.last()) else { return Mesh::from_facets(out) };
    let n = first.pts.len();
    let centre = |r: &Ring| {
        let k = r.pts.len() as f64;
        (r.pts.iter().map(|q| q.0).sum::<f64>() / k, r.pts.iter().map(|q| q.1).sum::<f64>() / k)
    };
    let c0 = centre(first);
    let fan = |out: &mut Vec<Triangle>, r: &Ring, up: f64| {
        let c = centre(r);
        for i in 0..r.pts.len() {
            let j = (i + 1) % r.pts.len();
            tri(out, p(c.0, c.1, r.z), p(r.pts[i].0, r.pts[i].1, r.z), p(r.pts[j].0, r.pts[j].1, r.z), (0.0, 0.0, up));
        }
    };
    fan(&mut out, first, -1.0);
    for w in rings.windows(2) {
        let (lo, hi) = (&w[0], &w[1]);
        let area = |r: &Ring| {
            let k = r.pts.len();
            (0..k).map(|i| r.pts[i].0 * r.pts[(i + 1) % k].1 - r.pts[(i + 1) % k].0 * r.pts[i].1).sum::<f64>() * 0.5
        };
        // A flat step: faces up when the ring above is smaller, down when larger.
        let flat = (hi.z - lo.z).abs() < 1e-12;
        let vertical = if flat { if area(hi) < area(lo) { 1.0 } else { -1.0 } } else { 0.0 };
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b) = (p(lo.pts[i].0, lo.pts[i].1, lo.z), p(lo.pts[j].0, lo.pts[j].1, lo.z));
            let (c, d) = (p(hi.pts[j].0, hi.pts[j].1, hi.z), p(hi.pts[i].0, hi.pts[i].1, hi.z));
            let h1 = if flat { (0.0, 0.0, vertical) } else { side_hint(a, b, c, c0, 0.0) };
            let h2 = if flat { (0.0, 0.0, vertical) } else { side_hint(a, c, d, c0, 0.0) };
            tri(&mut out, a, b, c, h1);
            tri(&mut out, a, c, d, h2);
        }
    }
    fan(&mut out, last, 1.0);
    Mesh::from_facets(out)
}

/// A block `[-hx, hx] x [-hy, hy] x [0, h]` with a closed cavity: a square
/// mouth of half-sides `(mx, my)` at the top narrowing at 45 degrees to a
/// flat floor at `floor`.
pub fn block_with_sloped_cavity(hx: f64, hy: f64, h: f64, mx: f64, my: f64, floor: f64) -> Mesh {
    let mut out = Vec::new();
    let d = h - floor;
    let (fx, fy) = (mx - d, my - d);
    let o = |z: f64| [p(-hx, -hy, z), p(hx, -hy, z), p(hx, hy, z), p(-hx, hy, z)];
    let m = [p(-mx, -my, h), p(mx, -my, h), p(mx, my, h), p(-mx, my, h)];
    let f = [p(-fx, -fy, floor), p(fx, -fy, floor), p(fx, fy, floor), p(-fx, fy, floor)];
    let (ob, ot) = (o(0.0), o(h));
    // Bottom, down.
    tri(&mut out, ob[0], ob[1], ob[2], (0.0, 0.0, -1.0));
    tri(&mut out, ob[0], ob[2], ob[3], (0.0, 0.0, -1.0));
    for i in 0..4 {
        let j = (i + 1) % 4;
        // Outer walls, outward.
        tri(&mut out, ob[i], ob[j], ot[j], side_hint(ob[i], ob[j], ot[j], (0.0, 0.0), 0.0));
        tri(&mut out, ob[i], ot[j], ot[i], side_hint(ob[i], ot[j], ot[i], (0.0, 0.0), 0.0));
        // Top rim between the outline and the mouth, up.
        tri(&mut out, ot[i], ot[j], m[j], (0.0, 0.0, 1.0));
        tri(&mut out, ot[i], m[j], m[i], (0.0, 0.0, 1.0));
        // Cavity walls, facing into the cavity (towards its axis) and up.
        let inward = |a: Point3, b: Point3, c: Point3| {
            let s = side_hint(a, b, c, (0.0, 0.0), 0.0);
            (-s.0, -s.1, 1.0)
        };
        tri(&mut out, m[i], m[j], f[j], inward(m[i], m[j], f[j]));
        tri(&mut out, m[i], f[j], f[i], inward(m[i], f[j], f[i]));
    }
    // Cavity floor, up.
    tri(&mut out, f[0], f[1], f[2], (0.0, 0.0, 1.0));
    tri(&mut out, f[0], f[2], f[3], (0.0, 0.0, 1.0));
    Mesh::from_facets(out)
}

/// The outward volume of a mesh (positive when every face points out).
#[allow(dead_code)]
pub fn volume(m: &Mesh) -> f64 {
    m.facets
        .iter()
        .map(|t| (t.a.x * (t.b.y * t.c.z - t.b.z * t.c.y) - t.a.y * (t.b.x * t.c.z - t.b.z * t.c.x) + t.a.z * (t.b.x * t.c.y - t.b.y * t.c.x)) / 6.0)
        .sum()
}
