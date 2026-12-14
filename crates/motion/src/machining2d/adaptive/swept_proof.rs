//! The proof of `lift_swept`: is a capsule cut whole? A quadtree over it,
//! each square judged at its centre (the distance to a segment set is
//! 1-Lipschitz) against the few segments its parent left it, after a look
//! at spots of the rim for a witness against. Textbook computational
//! geometry (de Berg et al., "Computational Geometry", quadtrees). Ours.

use crate::geo2d::{Point2, Region};

use super::lift_split::seg_dist;
use super::lift_swept::Swept;

/// The smallest square the proof divides to (mm, its side; half-diagonal
/// 0.7 um): what is not proved by then is refused. `FIT` is past `EDGE`,
/// so a landing ON an earlier cut's own path is not proved by that cut
/// alone - the stock about it must have been swept by its neighbours
/// too, as it is anywhere but along a wall.
const MIN_SIDE: f64 = 0.001;

/// Most squares one proof may open; past it the landing is refused.
const MAX_SQUARES: usize = 4_000_000;

/// The spots of each end's half circle, and the step along the sides (mm),
/// read before a proof is tried (`Proof::rim_witness`).
const RIM_SPOTS: usize = 16;
const RIM_STEP: f64 = 0.2;

/// One proof of a capsule (`Swept::proved`).
pub(super) struct Proof<'a> {
    swept: &'a Swept,
    link: bool,
    stock: Option<&'a Region>,
    a: Point2,
    b: Point2,
    rad: f64,
    lim: f64,
    spent: usize,
    hint: usize,
}

impl<'a> Proof<'a> {
    pub(super) fn new(swept: &'a Swept, (a, b, rad): (Point2, Point2, f64), lim: f64, stock: Option<&'a Region>, link: bool) -> Self {
        Proof { swept, link, stock, a, b, rad, lim, spent: 0, hint: 0 }
    }

    /// Is every point of the capsule cut, or off the stock?
    pub(super) fn holds(mut self) -> bool {
        let (a, b) = (self.a, self.b);
        let len = (b.x - a.x).hypot(b.y - a.y);
        // Squares over the capsule, each split where it must.
        let half = self.rad.max(0.5 * MIN_SIDE);
        let n = (len / half).ceil().max(1.0);
        if n > MAX_SQUARES as f64 || self.rim_witness(len) {
            return false;
        }
        if len <= 0.0 {
            return self.square(a, half, None);
        }
        let at = |t: f64| Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
        (0..=n as usize).all(|k| self.square(at(k as f64 / n), 1.5 * half, None))
    }

    /// Does a point of the capsule's rim stand in stock no segment cut?
    /// Where one does the proof cannot close: most refused links end here.
    fn rim_witness(&mut self, len: f64) -> bool {
        let dir = if len > 0.0 { (self.b.y - self.a.y).atan2(self.b.x - self.a.x) } else { 0.0 };
        let turn = std::f64::consts::PI / RIM_SPOTS as f64;
        let rim = |c: Point2, t: f64| Point2::new(c.x + self.rad * t.cos(), c.y + self.rad * t.sin());
        let mut spots: Vec<Point2> = (0..=RIM_SPOTS).map(|k| k as f64 * turn - std::f64::consts::FRAC_PI_2).flat_map(|t| [rim(self.b, dir + t), rim(self.a, dir + t + std::f64::consts::PI)]).collect();
        let n = (len / RIM_STEP).ceil().min(MAX_SQUARES as f64);
        spots.extend((1..n as usize).map(|k| k as f64 / n).flat_map(|t| {
            let c = Point2::new(self.a.x + (self.b.x - self.a.x) * t, self.a.y + (self.b.y - self.a.y) * t);
            [rim(c, dir + std::f64::consts::FRAC_PI_2), rim(c, dir - std::f64::consts::FRAC_PI_2)]
        }));
        spots.into_iter().any(|q| !self.swept.near(q, self.lim, &mut self.hint, self.link) && self.stock.is_none_or(|s| s.contains(q)))
    }

    /// Is the square of half side `half` about `p` proved? `cand`: the
    /// segments that may cover a point of it (`None`: not gathered yet).
    fn square(&mut self, p: Point2, half: f64, cand: Option<&[u32]>) -> bool {
        self.spent += 1;
        if self.spent > MAX_SQUARES {
            return false;
        }
        let diag = half * std::f64::consts::SQRT_2;
        // Wholly off the capsule: nothing of it to prove.
        let off = seg_dist(p, self.a, self.b);
        if off - diag > self.rad {
            return true;
        }
        let far = |i: u32| self.swept.to_seg(p, i as usize, self.link);
        let fresh: Vec<u32> = match cand {
            Some(c) => c.to_vec(),
            None if diag <= 0.5 * self.swept.r => self.swept.about(p, self.swept.r + diag),
            None => Vec::new(),
        };
        let gathered = cand.is_some() || diag <= 0.5 * self.swept.r;
        let (mut kept, mut least) = (Vec::with_capacity(fresh.len()), f64::INFINITY);
        for i in fresh {
            let d = far(i);
            if d <= self.lim - diag {
                return true;
            }
            least = least.min(d);
            if d <= self.lim + diag {
                kept.push(i);
            }
        }
        let air = self.stock.map(|s| (!s.contains(p), edge_dist(s, p)));
        if air.is_some_and(|(out, d)| out && d >= diag) {
            return true;
        }
        // Its centre is a witness: in the capsule, in stock, not cut.
        let witness = gathered && off <= self.rad && least > self.lim && air.is_none_or(|(out, _)| !out);
        if witness || 2.0 * half <= MIN_SIDE {
            return false;
        }
        let q = 0.5 * half;
        [(-q, -q), (q, -q), (-q, q), (q, q)].into_iter().all(|(sx, sy)| self.square(Point2::new(p.x + sx, p.y + sy), q, gathered.then_some(&kept[..])))
    }
}

/// The distance from `p` to the boundary of `g`.
fn edge_dist(g: &Region, p: Point2) -> f64 {
    g.loops()
        .iter()
        .flat_map(|l| {
            let q = l.points();
            (0..q.len()).map(move |i| (q[i], q[(i + 1) % q.len()]))
        })
        .fold(f64::INFINITY, |d, (a, b)| d.min(seg_dist(p, a, b)))
}
