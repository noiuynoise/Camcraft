//! The seam between the steered planner and its model of the standing
//! stock: every read and every cut the planner, its links, its leads and
//! the adapter's replay make goes through [`Stock`], so a second model (the
//! exact arc front of the stock model design, phase 3) can stand beside the
//! bit grid. The bit grid ([`super::grid::Grid`]) is the one model today.
//! The interface follows the stock benchmark's (`load`, `cut`, `mark`,
//! `undo`, `keep`, `clear`, `area`, `bytes`); ours.
//!
//! Some reads are still told in the grid's own terms (`cell`, `standing`,
//! `squares`): the planner's arithmetic on them is kept as it was, so a plan
//! is the same to the last bit. A model with no cells answers them by a
//! nominal cell; the design's phase 4 moves those uses onto `area` and
//! `depth`.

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
    /// The model's resolution (mm): reads may be off by up to it, and the
    /// planner keeps that much more room where it proves a disc clear.
    fn cell(&self) -> f64;

    /// Does stock stand at `p`?
    fn at(&self, p: Point2) -> bool;

    /// The overlap (of D) of `cutter` at `c` heading along the unit `u`,
    /// given up once it is over `most` (what is told then is only over it
    /// too). Read only.
    fn load_upto(&self, cutter: &Cutter, c: Point2, u: Point2, most: f64) -> f64;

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

    /// The stock standing, in units of `cell()` squared (exact: compared
    /// and subtracted as counts).
    fn standing(&self) -> usize;

    /// The stock that may stand (any stock at all, films thinner than the
    /// resolution too), in the units of [`Self::standing`]; at least it.
    fn standing_safe(&self) -> usize;

    /// The side (mm) of the squares [`Self::squares`] tells for `side`: a
    /// whole number of cells, as near `side` as may be.
    fn square(&self, side: f64) -> f64;

    /// The stock standing per square of [`Self::square`]`(side)`, with `pad`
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
