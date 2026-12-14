//! The last resort of the plan made from the air: the return over the
//! retract plane, where no lifted one is proved clear. Up off the pass,
//! across in rapid, down in rapid beside the next start to the least lift,
//! and onto the floor along a short ramp. The rapid's whole column and the
//! ramp's whole disc stand over stock already cut or air, on the grid and
//! exactly (`lift_swept`). Ours.

use crate::geo2d::{Point2, Region};
use crate::machining2d::slots::chord_clears;

use super::front::dist;
use super::lift_link::{LinkLaw, Return, crosses_any, legs, ramp_run};
use super::lift_split::Piece;

/// The ways round a start a ramp onto it is tried from, where its lead
/// gives none.
const SIDES: usize = 16;

impl LinkLaw<'_> {
    /// The return over the retract plane onto `p` on `stock`: down the
    /// shortest end of its lead a ramp long that is clear, else straight
    /// onto its start from the first clear side. `None` where neither is.
    pub(super) fn over(&self, p: &Piece, stock: &Region) -> Option<Return> {
        let &to = p.pts.first()?;
        let ok = |down: &[Point2]| {
            let &top = down.first()?;
            let ret = Return { lift: self.lift, high: true, up: Vec::new(), via: Vec::new(), down: down.to_vec() };
            let lg = legs(top, &ret);
            let clear = self.center.contains(top)
                && self.ras.stock_clear(top, self.r)
                && self.swept.column_clear(top, stock)
                && lg.iter().all(|l| self.off_orbit(l.0, l.1) && chord_clears(self.center, l.0, l.1) && self.swept.link_clear(l.0, l.1, stock))
                && self.ras.peek(down, self.rim, self.step) <= self.bite
                && !crosses_any(&lg, self.links);
            clear.then_some(ret)
        };
        let ramp = ramp_run(self.lift);
        let mut run = 0.0;
        for k in (0..p.lead.len().saturating_sub(1)).rev() {
            run += dist(p.lead[k], p.lead[k + 1]);
            if run < ramp {
                continue;
            }
            if let Some(ret) = ok(&p.lead[k..]) {
                return Some(ret);
            }
            if run > 4.0 * ramp {
                break;
            }
        }
        (0..SIDES).find_map(|k| {
            let t = k as f64 * std::f64::consts::TAU / SIDES as f64;
            ok(&[Point2::new(to.x + ramp * t.cos(), to.y + ramp * t.sin()), to])
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::lift_swept::Swept;
    use super::super::raster::Raster;
    use super::*;
    use crate::geo2d::Loop;

    const R: f64 = 5.0;

    fn p(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
        let Ok(l) = Loop::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]) else { panic!("loop") };
        let Ok(r) = Region::new(vec![l]) else { panic!("region") };
        r
    }

    /// Two bays cut in one block, a wall 10 mm thick left between them: no
    /// lifted return reaches the second, the one over the plane does, down
    /// onto cleared floor only. Where the start stands in stock by more than
    /// the film there is none.
    #[test]
    fn a_wall_between_two_bays_is_crossed_over_the_retract_plane() {
        let stock = rect(0.0, 0.0, 70.0, 10.0);
        let center = rect(5.0, 5.0, 65.0, 5.0 + 1e-3);
        let Ok(mut ras) = Raster::from_region(&stock, 2.0 * R / 120.0, R) else { panic!("raster") };
        let rim = crate::quality::rim_for(2.0 * R, ras.h);
        let mut swept = Swept::new(R);
        for cut in [[p(5.0, 5.0), p(25.0, 5.0)], [p(45.0, 5.0), p(65.0, 5.0)]] {
            ras.walk(&cut, R, rim, 0.5);
            swept.cut(&cut);
        }
        // The bays' rims, so that a disc on the centre line is clear whole.
        let off: Vec<Point2> = [5.04, 4.96].iter().flat_map(|&y| [p(5.0, y), p(25.0, y)]).collect();
        let on: Vec<Point2> = [5.04, 4.96].iter().flat_map(|&y| [p(45.0, y), p(65.0, y)]).collect();
        (swept.cut(&off), swept.cut(&on));
        let center = center.offset(0.5).unwrap_or(center);
        let law = LinkLaw { ras: &ras, center: &center, links: &[], swept: &swept, stock: Some(&stock), r: R, rim, step: 0.5, bite: crate::load::deg_at_rim(0.005, 2.0 * R, rim), orbit: (p(0.0, 0.0), 0.0), lift: super::super::lift::MICROLIFT, reach: 0.0 };
        let from = p(15.0, 5.0);
        let onto = |x: f64| Piece { pts: vec![p(x, 5.0), p(x + 5.0, 5.0)], lead: (0..=8).map(|k| p(x + 4.0 - 0.5 * k as f64, 5.0)).collect(), tail: Vec::new(), fine: None };
        assert_eq!(law.find(from, &[], &onto(50.0), None), None, "a lifted link through the wall");
        let Some(ret) = law.over(&onto(50.0), &stock) else { panic!("no return over the plane") };
        assert!(ret.high && ret.down.last() == Some(&p(50.0, 5.0)));
        for (a, b, ..) in legs(from, &ret) {
            assert!(swept.link_clear(a, b, &stock), "{a:?} -> {b:?}");
        }
        assert_eq!(law.over(&onto(44.5), &stock), None, "a start half a millimetre in the wall");
    }
}
