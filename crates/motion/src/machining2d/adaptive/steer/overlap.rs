//! The overlap: the width of standing stock that the leading half of the
//! cutter meets, measured across the direction of travel, over the tool
//! diameter. The definition is the user's ("the stepover is measured as the
//! overlap on the endmill perpendicular to the direction of cut"); the
//! reading on a grid is ours. Where the stock starts at the cutter's side
//! it equals the radial depth of cut of a straight wall, the relation
//! handbooks give for peripheral milling (`crate::load`).

use crate::geo2d::Point2;

use super::grid::Grid;

/// The rim is read this far (in cells) outside the cutter: a cell there has
/// its centre outside the disc, so what stood beside the cutter before the
/// step is still seen however short the step is.
const RIM_CELLS: f64 = 0.75;

/// The leading half of the cutter, sampled evenly across the travel.
pub(super) struct Cutter {
    pub r: f64,
    /// (ahead, left) of each sample, from the right side to the left.
    rim: Vec<(f64, f64)>,
}

impl Cutter {
    /// The cutter of radius `r` on a grid of cell `h`: two samples a cell.
    pub fn new(r: f64, h: f64) -> Cutter {
        let n = (4.0 * r / h).ceil().max(8.0) as usize;
        let rad = r + RIM_CELLS * h;
        let rim = (0..n)
            .map(|k| {
                let y = r * (2.0 * (k as f64 + 0.5) / n as f64 - 1.0);
                ((rad * rad - y * y).max(0.0).sqrt(), y)
            })
            .collect();
        Cutter { r, rim }
    }

    /// The overlap (of D) of the cutter at `c` heading along the unit `u`
    /// on the stock `g`. Read only.
    pub fn overlap(&self, g: &Grid, c: Point2, u: Point2) -> f64 {
        self.upto(g, c, u, f64::INFINITY)
    }

    /// [`Self::overlap`], given up once it is over `most` (what is told
    /// then is only over it too).
    pub fn upto(&self, g: &Grid, c: Point2, u: Point2, most: f64) -> f64 {
        let n = self.rim.len() as f64;
        // The most places that may be met: `hit as f64 > most * n` is the
        // same test as `hit > over` (a NaN `most` never gives up).
        let m = most * n;
        let over = if m < 0.0 { 0 } else if m < usize::MAX as f64 { m.floor() as usize } else { usize::MAX };
        let hit = g.count_upto(&self.rim, c, u, over);
        hit as f64 / n
    }
}
