//! How a pass on trial is reached (`clear`): the walk of a closed ring
//! from the last one or from an approach in the free centres, and whether
//! a stretch stands on another front than the tool. Our own design, on the
//! offsets of `clear` (Held 1991).

use super::*;

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The walk of stretch `st` from `here` (the last ring `prev` when the
    /// tool is on it): a closed ring from its point nearest the tool,
    /// morphed out of the last ring where the walk runs on from it, else
    /// entered from an approach point inside the free centres whose rim
    /// is clear of the material (`near`: the material grown past the rim);
    /// `None` where no approach is (a free pocket enclosed by material).
    pub(super) fn walk_of(&self, st: &Stretch, here: Option<Point2>, prev: Option<&Ring>, near: Option<&Region>) -> Result<Option<(Vec<Point2>, bool)>, ZoneError> {
        let Some(ring) = &st.ring else { return Ok(Some((st.pts.clone(), false))) };
        let Some(h) = here else { return Ok(Some((densify(&ring.sub(0.0, ring.len()), SEG), false))) };
        if let Some(p) = prev {
            // The turn blends two rings point by point: where both ride a
            // wall's arc at different places its chords cut the arc, so a
            // turn that leaves the legal centres is not taken (the ring is
            // approached and linked instead).
            let turn = densify(&morph(p, ring, h), SEG);
            if entry::within(&self.map.legal, &turn)? {
                return Ok(Some((turn, true)));
            }
        }
        let Some(near) = near else { return Ok(None) };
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
                    return Ok(Some((densify(&pts, SEG), false)));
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
            return Ok(Some((densify(&pts, SEG), false)));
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
