//! The seam between the steered planner and its model of the standing
//! stock: every read and every cut the planner, its links, its leads and
//! the adapter's replay make goes through [`Stock`], so a second model (the
//! exact arc front of the stock model design, phase 3) can stand beside the
//! bit grid. The bit grid ([`super::grid::Grid`]) is the one model today.
//! The interface follows the stock benchmark's (`load`, `cut`, `mark`,
//! `undo`, `keep`, `clear`, `area`, `bytes`); ours.
//!
//! Some reads are still told in the grid's own terms (`cell`, `standing`,
//! `standing_safe`, `squares`, `square`): the planner's arithmetic on them is
//! kept as it was, so a plan is the same to the last bit. They are
//! grid-shaped and due to be replaced (the design's phase 4 moves their uses
//! onto `area` and `depth`): add no new caller of them. A tolerance taken
//! from the model's resolution goes through `margin` or `pitch`, never
//! `cell`.

use crate::geo2d::Point2;

use super::overlap::Cutter;

/// Squares of the standing stock (see [`Stock::squares`]).
pub(in crate::machining2d) struct Squares {
    /// The lower corner of square (0, 0).
    pub o: Point2,
    /// The side of a square (mm).
    pub side: f64,
    /// Squares across and up.
    pub sx: usize,
    pub sy: usize,
    /// The stock standing in each square, row after row, in [`Stock::standing`]'s units.
    pub counts: Vec<u32>,
    /// What a square full of stock counts.
    pub full: u32,
}

/// A model of the standing stock: the stock less every capsule cut so far.
pub(in crate::machining2d) trait Stock {
    /// Grid-shaped, due to be replaced: add no new caller. The model's
    /// resolution (mm), the unit of [`Self::standing`] and the cell the
    /// cutter's read is sized by.
    fn cell(&self) -> f64;

    /// The room (mm) taken off a radius where a disc or capsule is proved
    /// clear of stock: what the model may leave standing at a cut's very
    /// edge, which a disc that only grazes it must not meet.
    fn margin(&self) -> f64;

    /// The most (mm) two load reads along a move may be apart and still
    /// see all the stock it meets.
    fn pitch(&self) -> f64;

    /// Does stock stand at `p`?
    fn at(&self, p: Point2) -> bool;

    /// The overlap (of D) of `cutter` at `c` heading along the unit `u`,
    /// given up once it is over `most` (what is told then is only over it
    /// too). Read only.
    fn load_upto(&self, cutter: &Cutter, c: Point2, u: Point2, most: f64) -> f64;

    /// The study's trace (phase 3): the load at `c` along `u` on the grid and
    /// on the arc front beside it (NaN where there is none). Read only.
    fn loads_both(&self, cutter: &Cutter, c: Point2, u: Point2) -> (f64, f64) {
        (self.load_upto(cutter, c, u, f64::INFINITY), f64::NAN)
    }

    /// Cut the capsule of radius `rad` about `a -> b`; the area (mm2) of
    /// stock it cleared.
    fn cut(&mut self, a: Point2, b: Point2, rad: f64) -> f64;

    /// Is the capsule of radius `rad` about `a -> b` clear of stock?
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool;

    /// A place to take cuts back to.
    fn mark(&self) -> usize;

    /// Take back every cut since `mark`.
    fn undo(&mut self, mark: usize);

    /// Keep every cut so far for good.
    fn keep(&mut self);

    /// Grid-shaped, due to be replaced: add no new caller. The stock
    /// standing, in units of `cell()` squared (exact: compared
    /// and subtracted as counts).
    fn standing(&self) -> usize;

    /// Grid-shaped, due to be replaced: add no new caller. The stock that
    /// may stand (any stock at all, films thinner than the
    /// resolution too), in the units of [`Self::standing`]; at least it.
    fn standing_safe(&self) -> usize;

    /// Grid-shaped, due to be replaced: add no new caller. The side (mm) of
    /// the squares [`Self::squares`] tells for `side`: a
    /// whole number of cells, as near `side` as may be.
    fn square(&self, side: f64) -> f64;

    /// Grid-shaped, due to be replaced: add no new caller. The stock
    /// standing per square of [`Self::square`]`(side)`, with `pad`
    /// squares more round the stock.
    fn squares(&self, side: f64, pad: usize) -> Squares;

    /// The area (mm2) of stock standing.
    fn area(&self) -> f64 {
        let h = self.cell();
        self.standing() as f64 * h * h
    }

    /// The bytes the model holds now.
    fn bytes(&self) -> usize;
}
