//! How a pass's closed ring is reached (`zones`): from the last ring by
//! a blend that leaves it along itself and comes onto the new one
//! tangent to it - the walk then closes the ring over the blend, so two
//! rings a pass depth apart cost one lap each and the length of the
//! blend; else from an approach point clear of the material, by a floor
//! link. Each point of the blend stands between a point of the new ring
//! and the point of the last one nearest it: where both ride a wall it
//! rides that wall. A spiral of offset passes (Held & Spielberger 2009,
//! Comput.-Aided Des. 41(7)) with a short blend; our own design.

use crate::geo2d::{Point2, Region};

use super::clear::{SEG, Shop, Stretch};
use super::path::{Ring, densify, dist, length, nearest_on};
use super::{FloorRouter, LoadOracle, ZoneError, entry};

/// The blend's lengths tried (in tool radii), shortest first; the last
/// try is a whole turn. The steeper the blend, the higher it loads the
/// tool: a 10 mm tool at the default load holds its load on a straight
/// side from about 16 mm on.
const BLENDS_PER_R: [f64; 4] = [4.0, 6.0, 10.0, 16.0];
/// Two rings nearer than this (mm) ride the same wall.
const SAME: f64 = 1e-6;
/// The walk is never turned back onto the last ring: the new ring's
/// start moves on by [`SEG`] until it is ahead, at most this many times.
const AHEAD_TRIES: usize = 16;
/// How much of the last ring a blend is read with (mm), for the turn where it leaves it.
const LEAVE: f64 = 2.0;

/// A straight running this far (mm) over standing material crosses it.
const OVER_STANDING: f64 = 0.01;
/// A closed ring reached by a link is approached from inside the free
/// centres: this many starts tried, stepping this far (mm), this often.
const APPROACH_STARTS: usize = 16;
const APPROACH_STEP: f64 = 0.25;
const APPROACH_STEPS: usize = 40;

/// The walk from `here` on `prev` onto the closed `ring`, over a blend
/// `blend` long, then the rest of the ring and the blend's stretch again.
fn turn(prev: &Ring, ring: &Ring, here: Point2, blend: f64) -> Vec<Point2> {
    let (l, lp) = (ring.len(), prev.len());
    let at = prev.param(here);
    let mut s0 = ring.param(here);
    for _ in 0..AHEAD_TRIES {
        let ahead = (prev.param(ring.at(s0)) - at).rem_euclid(lp);
        if ahead < 0.5 * lp || lp - ahead < 1e-6 {
            break;
        }
        s0 += SEG;
    }
    let blend = blend.min(l);
    let mut out = vec![here];
    let mut s = 0.0;
    let part = densify(&ring.sub(s0, s0 + blend), SEG);
    for (k, &q) in part.iter().enumerate() {
        if k > 0 {
            s += dist(part[k - 1], q);
        }
        let o = prev.at(prev.param(q));
        if dist(o, q) <= SAME {
            out.push(q);
        } else if k > 0 {
            // Off the last ring at once (a point on it would read as a
            // crossing by a rounding), onto the new one tangent to it.
            let t = (s / blend).clamp(0.0, 1.0);
            let f = t * (2.0 - t);
            out.push(Point2::new(o.x + (q.x - o.x) * f, o.y + (q.y - o.y) * f));
        }
    }
    if blend < l {
        out.extend(ring.sub(s0 + blend, s0 + l));
    }
    out.extend(ring.sub(s0, s0 + blend));
    out.dedup_by(|a, b| dist(*a, *b) <= 1e-9);
    densify(&out, SEG)
}

/// The walk `pts` with the stretch of `prev` the tool rides up to `here`
/// before it: where the walk leaves that ring is a turn too.
fn behind(prev: &Ring, here: Point2, pts: &[Point2]) -> Vec<Point2> {
    let s = prev.param(here);
    let mut out = prev.sub(s - LEAVE, s);
    out.extend(pts.iter().copied());
    out
}

/// The distance of `p` from the closed polygon `pts`.
fn off(pts: &[Point2], p: Point2) -> f64 {
    Ring::new(pts).map_or(f64::INFINITY, |r| dist(r.at(r.param(p)), p))
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The walk that runs on from `here` on the last ring `prev` onto
    /// `ring`: by the shortest blend that keeps to the legal centres and
    /// holds the load on `stock`; by the legal one that loads it least
    /// where none does (the caller then takes a shallower pass); `None`
    /// where no blend is legal.
    pub(super) fn run_on(&self, stock: &O, prev: &Ring, ring: &Ring, here: Point2) -> Result<Option<Vec<Point2>>, ZoneError> {
        let mut best: Option<(f64, Vec<Point2>)> = None;
        let tries = BLENDS_PER_R.iter().map(|b| b * self.ask.r).filter(|b| *b < 0.5 * ring.len()).chain([ring.len()]);
        for blend in tries {
            let pts = turn(prev, ring, here, blend);
            // A blend holds the minimum cutting radius when one is asked,
            // read with the last ring it leaves: its first turn is off that.
            if !entry::within(&self.map.legal, &pts)? || !self.turn_holds(&behind(prev, here, &pts)) {
                continue;
            }
            let worst = stock.clone().walk(&pts).iter().fold(0.0f64, |w, m| w.max(m.0));
            if worst <= self.ask.limit {
                return Ok(Some(pts));
            }
            if best.as_ref().is_none_or(|b| worst < b.0) {
                best = Some((worst, pts));
            }
        }
        Ok(best.map(|b| b.1))
    }

    /// The level's first walk: the descent in the air nearest the pass and
    /// the straight lead-in onto its first point, then `pts`. Where a whole
    /// ring so entered is over the load (the lead-in meets the material on
    /// a side), the lead-in ends in the air beside the material (`near`:
    /// it grown past the rim) and a blend runs on from there.
    pub(super) fn first(&self, stock: &O, st: &Stretch, near: Option<&Region>, pts: Vec<Point2>) -> Result<(Point2, Vec<Point2>), ZoneError> {
        let worst = |pts: &[Point2]| stock.clone().walk(pts).iter().fold(0.0f64, |w, m| w.max(m.0));
        let straight = self.led(pts);
        let (Some(ring), Some(near)) = (&st.ring, near) else { return straight };
        if straight.as_ref().is_ok_and(|s| worst(&s.1) <= self.ask.limit) {
            return straight;
        }
        let to = ring.at(0.0);
        let Some(h) = nearest_on(near, to) else { return straight };
        // The air's edge that `h` is on, turned the way of the ring.
        let Some(edge) = near.loops().iter().min_by(|a, b| off(a.points(), h).total_cmp(&off(b.points(), h))) else { return straight };
        let mut way = edge.points().to_vec();
        let (a, b) = (ring.at(0.0), ring.at(SEG));
        if let Some(air) = Ring::new(&way) {
            let s = air.param(a);
            let (c, d) = (air.at(s), air.at(s + SEG));
            if (b.x - a.x) * (d.x - c.x) + (b.y - a.y) * (d.y - c.y) < 0.0 {
                way.reverse();
            }
        }
        let Some(air) = Ring::new(&way) else { return straight };
        for blend in BLENDS_PER_R.iter().map(|b| b * self.ask.r).filter(|b| *b < 0.5 * ring.len()) {
            let blended = turn(&air, ring, h, blend);
            if !self.turn_holds(&blended) {
                continue;
            }
            let Ok(led) = self.led(blended) else { continue };
            if entry::within(&self.map.legal, &led.1)? && worst(&led.1) <= self.ask.limit {
                return Ok(led);
            }
        }
        straight
    }

    /// The descent nearest `pts`' first point, and the straight lead-in
    /// from it, then `pts`.
    fn led(&self, mut pts: Vec<Point2>) -> Result<(Point2, Vec<Point2>), ZoneError> {
        let spot = self.descend(&mut pts)?;
        Ok((spot, pts))
    }

    /// The walk of stretch `st` from `here`: an open one as it is, a
    /// closed ring from its point nearest the tool,
    /// entered from an approach point inside the free centres whose rim
    /// is clear of the material (`near`: the material grown past the rim);
    /// `None` where no approach is (a free pocket enclosed by material).
    pub(super) fn walk_of(&self, st: &Stretch, here: Option<Point2>, near: Option<&Region>) -> Result<Option<Vec<Point2>>, ZoneError> {
        let Some(ring) = &st.ring else { return Ok(Some(st.pts.clone())) };
        let Some(h) = here else { return Ok(Some(densify(&ring.sub(0.0, ring.len()), SEG))) };
        let Some(near) = near else { return Ok(None) };
        if let Some(rho) = self.ask.tune.min_radius {
            return Ok(self.approach_round(ring, h, near, rho)?.map(|w| densify(&w, SEG)));
        }
        let s0 = ring.param(h);
        let n = APPROACH_STARTS;
        for k in 0..n {
            // Starts tried from the nearest the tool, both ways round.
            let off = k.div_ceil(2) as f64 * ring.len() / n as f64 * if k % 2 == 0 { 1.0 } else { -1.0 };
            let s = s0 + off;
            let (p, a, b) = (ring.at(s), ring.at(s - 0.05), ring.at(s + 0.05));
            let t = dist(a, b);
            if t <= 1e-9 {
                continue;
            }
            // Free on the left of the ring.
            let nrm = Point2::new(-(b.y - a.y) / t, (b.x - a.x) / t);
            for j in 1..=APPROACH_STEPS {
                let q = Point2::new(p.x + nrm.x * APPROACH_STEP * j as f64, p.y + nrm.y * APPROACH_STEP * j as f64);
                if !self.map.legal.contains(q) || self.holds.contains(q) || !entry::inside(&self.map.legal, q, p)? {
                    break;
                }
                if !near.contains(q) {
                    let mut pts = vec![q];
                    pts.extend(ring.sub(s, s + ring.len()));
                    return Ok(Some(densify(&pts, SEG)));
                }
            }
        }
        // Else from anywhere in the free centres clear of the material:
        // the shortest straight approach (a ring in a narrow lane, whose
        // normals meet its far side first).
        let mut clear = self.inner.difference(&near.offset(APPROACH_STEP)?)?;
        if !self.holds.is_empty() {
            clear = clear.difference(&self.holds)?;
        }
        if let Some((q, s)) = entry::approach(ring, &clear, &self.map.legal)? {
            let mut pts = vec![q];
            pts.extend(ring.sub(s, s + ring.len()));
            return Ok(Some(densify(&pts, SEG)));
        }
        // Enclosed by material: not reached yet.
        Ok(None)
    }

    /// Is the stretch starting at `p` on another front than the tool at
    /// `h`: the straight between them leaves the legal centres or runs
    /// over standing material? Its floor link would be routed round
    /// (bug 3, #6102).
    pub(super) fn far(&self, h: Point2, p: Point2) -> Result<bool, ZoneError> {
        let chord = [h, p];
        if !entry::within(&self.map.legal, &chord)? {
            return Ok(true);
        }
        let over = self.standing.clip_polyline(&chord, true)?;
        Ok(over.iter().any(|s| length(s) > OVER_STANDING))
    }
}
