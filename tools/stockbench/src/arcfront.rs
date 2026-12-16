//! `arcfront` in stockbench: the planner's exact stock front (one shared source file, included below by path)
//! with the bench's `Stock` trait and a `Region` constructor. Design: "Exact arc stock model design" (Claude Doc).
use crate::geo::{Point2, Region};
use crate::Stock;

#[path = "../../../crates/motion/src/machining2d/adaptive/steer/arcfront.rs"]
mod core;
pub use self::core::*;

impl ArcFront {
    /// The front of a bench `Region` (see `ArcFront::new`).
    pub fn of(stock: &Region, r: f64, arg: f64) -> ArcFront {
        let loops: Vec<Vec<Point2>> = stock.loops().iter().map(|l| l.points().to_vec()).collect();
        ArcFront::new(&loops, r, arg)
    }
    /// Bench only: a failed invariant check (`check`) is a test failure.
    pub fn assert_sound(&self) {
        if let Some(e) = &self.fault {
            panic!("arcfront invariant: {e}");
        }
    }
}

impl Stock for ArcFront {
    fn name(&self) -> String {
        ArcFront::name(self)
    }
    fn load(&self, c: Point2, u: Point2) -> f64 {
        self.load_upto_r(c, u, self.r(), f64::INFINITY)
    }
    fn load_upto(&self, c: Point2, u: Point2, most: f64) -> f64 {
        self.load_upto_r(c, u, self.r(), most)
    }
    fn cut(&mut self, a: Point2, b: Point2) {
        self.cut_rad(a, b, self.r());
        self.assert_sound();
    }
    fn mark(&mut self) -> usize {
        ArcFront::mark(self)
    }
    fn undo(&mut self, mark: usize) {
        ArcFront::undo(self, mark)
    }
    fn keep(&mut self) {
        ArcFront::keep(self)
    }
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        ArcFront::clear(self, a, b, rad)
    }
    fn area(&self) -> f64 {
        ArcFront::area(self)
    }
    fn bytes(&self) -> usize {
        ArcFront::bytes(self)
    }
}
