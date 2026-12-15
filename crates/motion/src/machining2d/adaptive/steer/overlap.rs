//! The overlap: the width of standing stock that the leading half of the
//! cutter meets, measured across the direction of travel, over the tool
//! diameter. The definition is the user's ("the stepover is measured as the
//! overlap on the endmill perpendicular to the direction of cut"); the
//! reading on a grid is ours. Where the stock starts at the cutter's side
//! it equals the radial depth of cut of a straight wall, the relation
//! handbooks give for peripheral milling (`crate::load`).

use crate::geo2d::Point2;

use super::grid::Grid;

/// The centre reading's rim is read this far (in cells) outside the
/// cutter: a cell there has its centre outside the disc, so what stood
/// beside the cutter before the step is still seen however short the step
/// is. The fine replays read so (the gate-3 audit's measure).
#[cfg(test)]
const RIM_CELLS: f64 = 0.75;
/// The safe reading's places along the rim are at most this far apart (in
/// cells): a cell the rim crosses for a cell or more is met; one whose
/// corner it clips for less may be passed, at most one sample at the end of
/// a run (`overlap_tests` reads none under the exact width).
const RIM_GAP: f64 = 1.0;

/// The leading half of the cutter, sampled evenly across the travel.
pub(in crate::machining2d) struct Cutter {
    pub r: f64,
    /// (ahead, left) of each place, from the right side to the left.
    rim: Vec<(f64, f64)>,
    /// The safe reading: sample `k` is the places `ends[k]..=ends[k + 1]`
    /// (empty: the centre reading, one place a sample).
    ends: Vec<u32>,
}

impl Cutter {
    /// The cutter of radius `r` on a grid of cell `h`, read on the safe
    /// layer: two samples a cell across the travel, each the arc of the rim
    /// itself (radius `r`) over its width, so stock anywhere on the leading
    /// half is met by the sample it lies across from.
    pub fn new(r: f64, h: f64) -> Cutter {
        let n = (4.0 * r / h).ceil().max(8.0) as usize;
        let gap = RIM_GAP * h;
        let at = |l: f64| ((r * r - l * l).max(0.0).sqrt(), l);
        let mut rim = vec![at(-r)];
        let mut ends = vec![0u32];
        for k in 0..n {
            let (l0, l1) = (r * (2.0 * k as f64 / n as f64 - 1.0), r * (2.0 * (k + 1) as f64 / n as f64 - 1.0));
            let (t0, t1) = ((l0 / r).clamp(-1.0, 1.0).asin(), (l1 / r).clamp(-1.0, 1.0).asin());
            // A hair under a whole gap is one gap: float noise adds no place.
            let m = ((r * (t1 - t0) / gap - 1e-6).ceil().max(1.0)) as usize;
            for j in 1..=m {
                rim.push(at(r * (t0 + (t1 - t0) * j as f64 / m as f64).sin()));
            }
            ends.push((rim.len() - 1) as u32);
        }
        Cutter { r, rim, ends }
    }

    /// The cutter read on the centre layer, `RIM_CELLS` outside the disc:
    /// the reading before the safe layer, kept for the fine replays.
    #[cfg(test)]
    pub fn centre(r: f64, h: f64) -> Cutter {
        let n = (4.0 * r / h).ceil().max(8.0) as usize;
        let rad = r + RIM_CELLS * h;
        let rim = (0..n)
            .map(|k| {
                let y = r * (2.0 * (k as f64 + 0.5) / n as f64 - 1.0);
                ((rad * rad - y * y).max(0.0).sqrt(), y)
            })
            .collect();
        Cutter { r, rim, ends: Vec::new() }
    }

    fn samples(&self) -> usize {
        if self.ends.is_empty() { self.rim.len() } else { self.ends.len() - 1 }
    }

    /// The overlap (of D) of the cutter at `c` heading along the unit `u`
    /// on the stock `g`. Read only.
    pub fn overlap(&self, g: &Grid, c: Point2, u: Point2) -> f64 {
        self.upto(g, c, u, f64::INFINITY)
    }

    /// [`Self::overlap`], given up once it is over `most` (what is told
    /// then is only over it too).
    pub fn upto(&self, g: &Grid, c: Point2, u: Point2, most: f64) -> f64 {
        let n = self.samples() as f64;
        // The most places that may be met: `hit as f64 > most * n` is the
        // same test as `hit > over` (a NaN `most` never gives up).
        let m = most * n;
        let over = if m < 0.0 { 0 } else if m < usize::MAX as f64 { m.floor() as usize } else { usize::MAX };
        let hit = g.count_upto(&self.rim, &self.ends, c, u, over);
        hit as f64 / n
    }
}
