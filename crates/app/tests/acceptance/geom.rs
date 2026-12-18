//! Plane geometry of the acceptance suite: polygons, distances, the mesh of
//! a stepped prism. Written for the checker alone, so that no verdict reads
//! the planner's own region kernel.
//! Provenance: elementary computational geometry (even-odd test, segment
//! distances, mitred offset of a convex polygon); ours.

use camcraft_app::geometry::{Mesh, Point3, Triangle};

pub type P2 = (f64, f64);

/// The distance of `p` from segment `ab`.
pub fn pt_seg(p: P2, a: P2, b: P2) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

/// The distance of segment `ab` from segment `pq`, 0 where they cross.
pub fn seg_seg(a: P2, b: P2, p: P2, q: P2) -> f64 {
    let cross = |o: P2, s: P2, t: P2| (s.0 - o.0) * (t.1 - o.1) - (s.1 - o.1) * (t.0 - o.0);
    if cross(a, b, p) * cross(a, b, q) < 0.0 && cross(p, q, a) * cross(p, q, b) < 0.0 {
        return 0.0;
    }
    pt_seg(a, p, q).min(pt_seg(b, p, q)).min(pt_seg(p, a, b)).min(pt_seg(q, a, b))
}

/// The edges of the closed polygon `l`.
pub fn edges(l: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()]))
}

/// Even-odd test of `p` in the closed polygon `l`.
pub fn inside(l: &[P2], p: P2) -> bool {
    edges(l).filter(|&(a, b)| (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) + a.0).count() % 2 == 1
}

/// The signed area of `l`: positive when it is counter-clockwise.
pub fn area(l: &[P2]) -> f64 {
    0.5 * edges(l).map(|(a, b)| a.0 * b.1 - b.0 * a.1).sum::<f64>()
}

pub fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<P2> {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

/// `n + 1` points on the arc about `c` from `a0` to `a1` (degrees).
pub fn arc(c: P2, r: f64, a0: f64, a1: f64, n: usize) -> Vec<P2> {
    (0..=n)
        .map(|k| {
            let t = (a0 + (a1 - a0) * k as f64 / n as f64).to_radians();
            (c.0 + r * t.cos(), c.1 + r * t.sin())
        })
        .collect()
}

pub fn circle(c: P2, r: f64, n: usize) -> Vec<P2> {
    let mut l = arc(c, r, 0.0, 360.0, n);
    l.pop();
    l
}

/// The counter-clockwise convex polygon `l`, each edge moved out by `d`.
pub fn offset_convex(l: &[P2], d: f64) -> Vec<P2> {
    let n = l.len();
    let line = |i: usize| {
        let (a, b) = (l[i % n], l[(i + 1) % n]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len = dx.hypot(dy);
        ((a.0 + d * dy / len, a.1 - d * dx / len), (dx / len, dy / len))
    };
    (0..n)
        .map(|i| {
            let ((p, u), (q, v)) = (line(i + n - 1), line(i));
            let t = ((q.0 - p.0) * v.1 - (q.1 - p.1) * v.0) / (u.0 * v.1 - u.1 * v.0);
            (p.0 + t * u.0, p.1 + t * u.1)
        })
        .collect()
}

fn at(p: P2, z: f64) -> Point3 {
    Point3::new(p.0, p.1, z)
}

/// The walls over the counter-clockwise `l`, facing out of it (`out`) or,
/// a hole's, into it.
fn walls(f: &mut Vec<Triangle>, l: &[P2], z0: f64, z1: f64, out: bool) {
    for (a, b) in edges(l) {
        let (a, b) = if out { (a, b) } else { (b, a) };
        f.push(Triangle::new(at(a, z0), at(b, z0), at(b, z1)));
        f.push(Triangle::new(at(a, z0), at(b, z1), at(a, z1)));
    }
}

/// The flat face inside the counter-clockwise `l` at `z`.
fn cap(f: &mut Vec<Triangle>, l: &[P2], z: f64, up: bool) {
    for [a, b, c] in camcraft_app::vise::mesh::triangulate(l).expect("a simple polygon") {
        let (b, c) = if up { (b, c) } else { (c, b) };
        f.push(Triangle::new(at(l[a], z), at(l[b], z), at(l[c], z)));
    }
}

/// The flat face between two counter-clockwise loops of one point count.
fn ring_cap(f: &mut Vec<Triangle>, o: &[P2], i: &[P2], z: f64, up: bool) {
    assert_eq!(o.len(), i.len(), "the ring's loops share their angles");
    for k in 0..o.len() {
        let m = (k + 1) % o.len();
        for [a, b, c] in [[i[k], o[k], o[m]], [i[k], o[m], i[m]]] {
            let (b, c) = if up { (b, c) } else { (c, b) };
            f.push(Triangle::new(at(a, z), at(b, z), at(c, z)));
        }
    }
}

/// The prism of `outer`, less the through hole `hole`, from `z0` to `z1`.
pub fn prism(outer: &[P2], hole: Option<&[P2]>, z0: f64, z1: f64) -> Mesh {
    let mut f = Vec::new();
    walls(&mut f, outer, z0, z1, true);
    match hole {
        Some(h) => {
            walls(&mut f, h, z0, z1, false);
            ring_cap(&mut f, outer, h, z0, false);
            ring_cap(&mut f, outer, h, z1, true);
        }
        None => {
            cap(&mut f, outer, z0, false);
            cap(&mut f, outer, z1, true);
        }
    }
    Mesh::from_facets(f)
}

/// The block `base` (no two edges in line at its first point) from `z0`
/// to `zs` with the step `upper` on it to `z1`; `shelf` is the open floor
/// beside the step. The three share every corner, so the shell is closed.
pub fn stepped(base: &[P2], upper: &[P2], shelf: &[P2], z0: f64, zs: f64, z1: f64) -> Mesh {
    assert!((area(base) - area(upper) - area(shelf)).abs() < 1e-6, "the step and the shelf tile the block");
    let mut f = Vec::new();
    walls(&mut f, base, z0, zs, true);
    walls(&mut f, upper, zs, z1, true);
    for k in 1..base.len() - 1 {
        f.push(Triangle::new(at(base[0], z0), at(base[k + 1], z0), at(base[k], z0)));
    }
    cap(&mut f, shelf, zs, true);
    cap(&mut f, upper, z1, true);
    Mesh::from_facets(f)
}

/// `o` and `i`, both round the origin, with a corner each at every angle
/// where either has one: the ring between them is then plain quads.
fn rays(o: &[P2], i: &[P2]) -> (Vec<P2>, Vec<P2>) {
    let turn = std::f64::consts::TAU;
    let mut at: Vec<f64> = o.iter().chain(i).map(|p| p.1.atan2(p.0).rem_euclid(turn)).collect();
    at.sort_by(f64::total_cmp);
    at.dedup_by(|a, b| *a - *b < 1e-7);
    let on = |l: &[P2], a: f64| {
        let d = (a.cos(), a.sin());
        if let Some(&p) = l.iter().find(|p| (p.1.atan2(p.0).rem_euclid(turn) - a).abs() < 1e-7) {
            return p;
        }
        let far = edges(l)
            .filter_map(|(p, q)| {
                let e = (q.0 - p.0, q.1 - p.1);
                let den = d.0 * e.1 - d.1 * e.0;
                let (s, t) = ((p.0 * e.1 - p.1 * e.0) / den, (p.0 * d.1 - p.1 * d.0) / den);
                (den.abs() > 1e-12 && s > 0.0 && (-1e-9..=1.0 + 1e-9).contains(&t)).then_some(s)
            })
            .fold(0.0, f64::max);
        (far * d.0, far * d.1)
    };
    (at.iter().map(|&a| on(o, a)).collect(), at.iter().map(|&a| on(i, a)).collect())
}

/// The flat face of `l`, which sees the origin from every corner.
fn fan(f: &mut Vec<Triangle>, l: &[P2], z: f64, up: bool) {
    for (a, b) in edges(l) {
        let (a, b) = if up { (a, b) } else { (b, a) };
        f.push(Triangle::new(at((0.0, 0.0), z), at(a, z), at(b, z)));
    }
}

/// The plate `o` from `z0` to `zs` with the boss `i` on it to `z1`.
pub fn pedestal(o: &[P2], i: &[P2], z0: f64, zs: f64, z1: f64) -> Mesh {
    let ((o, i), mut f) = (rays(o, i), Vec::new());
    walls(&mut f, &o, z0, zs, true);
    walls(&mut f, &i, zs, z1, true);
    fan(&mut f, &o, z0, false);
    ring_cap(&mut f, &o, &i, zs, true);
    fan(&mut f, &i, z1, true);
    Mesh::from_facets(f)
}

/// The block `o` from `z0` to `z1` with the pocket `i` in it down to `zs`.
pub fn pocketed(o: &[P2], i: &[P2], z0: f64, zs: f64, z1: f64) -> Mesh {
    let ((o, i), mut f) = (rays(o, i), Vec::new());
    walls(&mut f, &o, z0, z1, true);
    walls(&mut f, &i, zs, z1, false);
    fan(&mut f, &o, z0, false);
    ring_cap(&mut f, &o, &i, z1, true);
    fan(&mut f, &i, zs, true);
    Mesh::from_facets(f)
}
