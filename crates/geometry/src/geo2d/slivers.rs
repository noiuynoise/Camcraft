//! Sliver removal (#2766, #6102): a boolean of two regions that share a
//! wall can leave loops of near-zero area where the two tessellations
//! disagree by a grid unit, and lobes of near-zero area pinched into one
//! loop at its own vertices (a needle on a curved, tessellated wall).
//! Such a loop or lobe bounds nothing a cutter can reach, and a
//! clockwise loop that stands outside every boundary is a hole with no
//! parent. Provenance: our own clean-up rule over the `clipper2-rust`
//! boolean output (its even-odd fill rule splits a pinched loop into its
//! lobes); no vendor material consulted.

use clipper2_rust::{FillRule, union_subjects_64};

use super::{GeoError, Loop, Region};

/// Even-odd splits of one loop before the lobe pass gives up: one split
/// can leave a lobe that splits again (three rounds were seen on a real
/// shelf outline).
const LOBE_ROUNDS: usize = 16;

/// The most a cleaned region may stand past the original (mm^2): one
/// cell of the 1 nm grid. A clean-up may only shrink a region.
const GROW_TOL: f64 = 1e-12;

impl Region {
    /// This region without the loops whose absolute area is below
    /// `min_area` (mm^2). The other loops are kept as they are: same
    /// points, same order, same orientation. A `min_area` that is not a
    /// positive finite number removes nothing.
    #[must_use]
    pub fn without_slivers(&self, min_area: f64) -> Region {
        if !(min_area.is_finite() && min_area > 0.0) {
            return self.clone();
        }
        Region { loops: self.loops.iter().filter(|l| l.area().abs() >= min_area).cloned().collect() }
    }

    /// This region without its counterclockwise (material) loops whose
    /// area is below `min_area` (mm^2). Holes are kept, so the region
    /// only shrinks; where dropping a loop would grow it (a hole left
    /// with no parent), the region is returned as it is.
    pub fn without_outer_slivers(&self, min_area: f64) -> Result<Region, GeoError> {
        if !(min_area.is_finite() && min_area > 0.0) {
            return Ok(self.clone());
        }
        let loops: Vec<Loop> = self.loops.iter().filter(|l| !(l.is_ccw() && l.area() < min_area)).cloned().collect();
        if loops.len() == self.loops.len() {
            return Ok(self.clone());
        }
        self.shrunk_or_self(Region { loops })
    }

    /// This region with the lobes below `min_area` (mm^2) cut off each
    /// counterclockwise loop that is pinched at its own vertices, so the
    /// loop no longer reads as one that crosses itself.
    ///
    /// Only a counterclockwise loop is touched; a hole is kept as it is.
    /// A loop that is simple is kept byte for byte. A pinched loop is
    /// split by the even-odd rule, its counterclockwise lobes below
    /// `min_area` are dropped, and the rest must be exactly one
    /// counterclockwise loop; the split repeats until the loop is simple,
    /// at most [`LOBE_ROUNDS`] times. Where any loop does not end as one
    /// simple loop (two real lobes, a hole lobe, the round cap), or where
    /// the result would stand past the original, the whole region is
    /// returned as it is, so the refusal of the crossing loop stands.
    /// A `min_area` that is not a positive finite number removes nothing.
    pub fn without_pinched_slivers(&self, min_area: f64) -> Result<Region, GeoError> {
        if !(min_area.is_finite() && min_area > 0.0) {
            return Ok(self.clone());
        }
        let mut changed = false;
        let mut loops = Vec::with_capacity(self.loops.len());
        for l in &self.loops {
            if !l.is_ccw() {
                loops.push(l.clone());
                continue;
            }
            match one_lobe(l, min_area)? {
                Lobe::Simple => loops.push(l.clone()),
                Lobe::Cleaned(c) => {
                    changed = true;
                    loops.push(c);
                }
                Lobe::Refused => return Ok(self.clone()),
            }
        }
        if !changed {
            return Ok(self.clone());
        }
        self.shrunk_or_self(Region { loops })
    }

    /// `candidate` where it stands nowhere past `self` (by more than
    /// [`GROW_TOL`]) and has no more counterclockwise loops; else `self`.
    ///
    /// The growth is measured with `Region::difference` (non-zero fill),
    /// while the lobe split reads even-odd like `Region::new`. On a pinched
    /// loop the two rules can disagree about a clockwise needle lobe, so
    /// this guard may under-report growth there. That is acceptable: every
    /// candidate is an even-odd sub-piece of `self` (loops dropped, never
    /// added or moved), so it cannot stand outside `self` under either
    /// rule. This check is a second guard, not the safety argument.
    fn shrunk_or_self(&self, candidate: Region) -> Result<Region, GeoError> {
        let grown = candidate.difference(self)?.loops.iter().map(|l| l.area().abs()).sum::<f64>();
        let outers = |r: &Region| r.loops.iter().filter(|l| l.is_ccw()).count();
        if grown <= GROW_TOL && outers(&candidate) <= outers(self) {
            Ok(candidate)
        } else {
            Ok(self.clone())
        }
    }
}

/// What the lobe pass makes of one counterclockwise loop.
#[derive(Debug)]
enum Lobe {
    /// The loop is simple already: keep it as it is.
    Simple,
    /// The loop less its sliver lobes, now simple.
    Cleaned(Loop),
    /// The loop does not end as one simple loop: keep the original.
    Refused,
}

fn one_lobe(l: &Loop, min_area: f64) -> Result<Lobe, GeoError> {
    let mut cur: Option<Loop> = None;
    for _ in 0..LOBE_ROUNDS {
        let at = cur.as_ref().unwrap_or(l);
        let mut dec = union_subjects_64(&vec![at.to_path64()?], FillRule::EvenOdd);
        if dec.len() == 1 {
            return Ok(match cur {
                None => Lobe::Simple,
                Some(c) => Lobe::Cleaned(c),
            });
        }
        // An empty split (all area lost on the grid) leaves no loop to
        // keep: the whole-loop law (`without_slivers`) owns that case.
        if dec.is_empty() {
            return Ok(Lobe::Refused);
        }
        dec.retain(|p| {
            let q = Loop::from_path64(p);
            !(q.is_ccw() && q.area() < min_area)
        });
        let [one] = dec.as_slice() else { return Ok(Lobe::Refused) };
        let q = Loop::from_path64(one);
        if !q.is_ccw() || q.pts.len() < 3 {
            return Ok(Lobe::Refused);
        }
        cur = Some(q);
    }
    Ok(Lobe::Refused)
}

#[cfg(test)]
#[path = "slivers_tests.rs"]
mod tests;
