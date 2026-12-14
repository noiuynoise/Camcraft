//! The minimum cutting radius in a zone's passes (`zones`, 2D Adaptive
//! plan A8): the free centres with no edge tighter than it, and the way
//! onto a pass as a straight and one tangent arc of that radius, where a
//! pass without the setting is joined straight on. Every way is tried on
//! the stock like the pass itself (`clear`).
//! Provenance: `machining2d::min_turn`, its sources there; ours.

use crate::geo2d::{Point2, Region};
use crate::machining2d::min_turn::{arc_onto, fine, heading, opened, tight, ways};

use super::clear::Shop;
use super::path::Ring;
use super::{FloorRouter, LoadOracle, ZoneError, entry, refuse};

/// The opened centres are grown this many arc tolerances before they are
/// cut back: so that a pass rides a wall's own edge.
const SNAPS: f64 = 4.0;
/// The turns (degrees) an approach takes onto a ring, and the straight
/// before it, in steps of this (mm), at most this many.
const TURNS: [f64; 3] = [90.0, 60.0, 35.0];
const RUN: f64 = 0.5;
const RUNS: usize = 24;
/// The starts tried round a ring.
const STARTS: usize = 32;
/// The descents tried behind and beside a pass's start, in radii.
const SPOTS: [(f64, f64); 8] = [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0), (0.0, 2.0), (2.0, 2.0), (4.0, 2.0), (0.0, 4.0), (4.0, 4.0)];

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The free centres of a pass: the legal centres less the standing
    /// material grown by `grow`, less the spots held, opened by a fillet
    /// of at least `rho`. The grown material is opened first where it
    /// turns tighter itself.
    pub(super) fn free_round(&self, grow: f64, fil: f64, rho: f64) -> Result<Region, ZoneError> {
        let mut off = self.grown(grow, |g, by| Ok(g.offset_round(by, fine(rho))?))?;
        if grow < rho {
            off = opened(&off, rho)?;
        }
        let mut free = self.inner.difference(&off)?;
        if !self.holds.is_empty() {
            free = free.difference(&self.holds)?;
        }
        let fil = fil.max(rho);
        let tol = fine(rho);
        let opening = |free: &Region| -> Result<Region, ZoneError> { Ok(free.offset_round(-fil, tol)?.offset_round(fil + SNAPS * tol, tol)?.intersect(free)?) };
        free = opening(&free)?;
        let strips = self.trails(&free, fil)?;
        if !strips.is_empty() {
            free = opening(&free.difference(&strips)?)?;
        }
        Ok(free)
    }

    /// Does the polyline `w` keep to the legal centres and off the spots
    /// held?
    fn clear_way(&self, w: &[Point2]) -> Result<bool, ZoneError> {
        if !entry::within(&self.map.legal, w)? {
            return Ok(false);
        }
        Ok(self.holds.is_empty() || self.holds.clip_polyline(w, true)?.iter().all(|s| super::path::length(s) <= 1e-6))
    }

    /// The closed `ring` entered by an arc of radius `rho` from the free
    /// side, from a point whose rim is clear of the material (`near`: the
    /// material grown past the rim), nearest `h` first; `None` where no
    /// such arc is.
    pub(super) fn approach_round(&self, ring: &Ring, h: Point2, near: &Region, rho: f64) -> Result<Option<Vec<Point2>>, ZoneError> {
        let s0 = ring.param(h);
        for k in 0..STARTS {
            let off = k.div_ceil(2) as f64 * ring.len() / STARTS as f64 * if k % 2 == 0 { 1.0 } else { -1.0 };
            let walk = ring.sub(s0 + off, s0 + off + ring.len());
            let (Some(&p), Some(u)) = (walk.first(), heading(&walk)) else { continue };
            for deg in TURNS {
                // The free centres lie on the left of a climb ring, on the
                // right of a conventional one.
                let arc = arc_onto(p, u, rho, deg.to_radians(), self.ask.climb);
                let (Some(&q), Some(t)) = (arc.first(), heading(&arc)) else { continue };
                for j in 0..=RUNS {
                    let e = RUN * j as f64;
                    let from = Point2::new(q.x - e * t.x, q.y - e * t.y);
                    if near.contains(from) {
                        continue;
                    }
                    let mut w = vec![from];
                    w.extend(arc.iter().copied());
                    if !self.clear_way(&w)? {
                        break;
                    }
                    w.extend(walk.iter().skip(1).copied());
                    return Ok(Some(w));
                }
            }
        }
        Ok(None)
    }

    /// The level's descent, in the air nearest the pass `pts`, its
    /// straight lead-in put before the pass.
    pub(super) fn descend(&self, pts: &mut Vec<Point2>) -> Result<Point2, ZoneError> {
        if let Some(rho) = self.ask.tune.min_radius {
            return self.descend_round(pts, rho);
        }
        let Some((spot, start)) = entry::descent(&self.room, self.ask, pts[0]) else {
            return refuse("has no room for the descent in the air near its first pass");
        };
        if !entry::inside(&self.map.legal, start, pts[0])? {
            return refuse(format!("cannot lead in straight from the descent at ({:.2}, {:.2})", spot.x, spot.y));
        }
        pts.insert(0, start);
        Ok(spot)
    }

    /// The level's descent before the pass `pts`, and the way from it onto
    /// the pass by one arc of radius `rho`: put before the pass.
    fn descend_round(&self, pts: &mut Vec<Point2>, rho: f64) -> Result<Point2, ZoneError> {
        let (Some(&p), Some(u)) = (pts.first(), heading(pts)) else { return refuse("has an empty first pass") };
        for (back, side) in SPOTS {
            for s in [1.0, -1.0] {
                let to = Point2::new(p.x - rho * (back * u.x + s * side * u.y), p.y - rho * (back * u.y - s * side * u.x));
                let Some((spot, start)) = entry::descent(&self.room, self.ask, to) else { continue };
                for mut w in ways(start, p, u, rho) {
                    if self.clear_way(&w)? {
                        w.extend(pts.iter().skip(1).copied());
                        *pts = w;
                        return Ok(spot);
                    }
                }
            }
        }
        refuse(format!("has no way from a descent in the air onto its first pass at ({:.2}, {:.2}) by an arc of the {rho:.3} mm minimum cutting radius", p.x, p.y))
    }

    /// Does a turn from ring to ring hold the radius asked?
    pub(super) fn turn_holds(&self, turn: &[Point2]) -> bool {
        self.ask.tune.min_radius.is_none_or(|rho| tight(turn, rho).is_none())
    }
}
