//! The shipped model, verbatim: grid.rs and overlap.rs of the steered planner
//! (commit 1428be4a), wrapped in the bench's `Stock` interface.
#![allow(dead_code, clippy::all)]
pub mod grid;
pub mod overlap;

use crate::geo::{Point2, Region};
use crate::Stock;

pub struct Dense {
    g: grid::Grid,
    c: overlap::Cutter,
    r: f64,
}

impl Dense {
    /// `cells_per_d`: 500 is what ships for a 0.02 mm tolerance and D = 10.
    pub fn new(stock: &Region, r: f64, cells_per_d: f64) -> Result<Dense, String> {
        let h = 2.0 * r / cells_per_d;
        let g = grid::Grid::new_upto(stock, h, 8e9)?;
        let c = overlap::Cutter::new(r, g.h);
        Ok(Dense { g, c, r })
    }
}

impl Stock for Dense {
    fn name(&self) -> String {
        format!("dense bit grid, cell {:.4} mm", self.g.h)
    }
    fn load(&self, c: Point2, u: Point2) -> f64 {
        self.c.overlap(&self.g, c, u)
    }
    fn cut(&mut self, a: Point2, b: Point2) {
        self.g.cut(a, b, self.r);
    }
    fn mark(&mut self) -> usize {
        self.g.mark()
    }
    fn undo(&mut self, m: usize) {
        self.g.undo(m);
    }
    fn keep(&mut self) {
        self.g.keep();
    }
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        self.g.clear(a, b, rad)
    }
    fn area(&self) -> f64 {
        self.g.standing() as f64 * self.g.h * self.g.h
    }
    fn bytes(&self) -> usize {
        self.g.bytes()
    }
}
