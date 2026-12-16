//! The phase-3 experiment of the exact stock model design: the planner's
//! stock as the bit grid with the exact arc front (`arcfront`) beside it.
//! Every cut goes to both; with the switch on, the load reads come from the
//! front and everything else (points, clearance, counts, squares) still
//! from the grid, so a plan differs from today's only by its loads. With the
//! switch off (the default) the front is never built and every call is the
//! grid's own, so a plan is the same to the last bit. Ours.
//!
//! The switch is the environment variable `CAMCRAFT_STEER_ARCFRONT` (any
//! value but empty or `0`), read once per process: an experiment's knob,
//! due to become a setting or go once the comparison is in. With
//! `CAMCRAFT_STEER_ARCFRONT_CHECK` set as well, the front checks its
//! invariants after every cut and the plan notes the first failures.
//!
//! Study knobs (phase 3, why passes end), all off by default:
//! `CAMCRAFT_STEER_STATS` builds the front beside the grid even with the
//! switch off (cut only, never read for loads) so the counters can read it;
//! `CAMCRAFT_STEER_FRONT_STARTS` (experiment B) takes the stock a cut
//! clears, and so a step's fresh-stock test and a start's barren test, from
//! the front, and refuses a start the front reads no load ahead of.

use std::cell::RefCell;
use std::sync::OnceLock;

use crate::geo2d::{Point2, Region};

use super::arcfront::ArcFront;
use super::grid::Grid;
use super::overlap::Cutter;
use super::stock::{Squares, Stock};

/// Is the arc front switched on (see the module note)?
pub(in crate::machining2d) fn arcfront_on() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var("CAMCRAFT_STEER_ARCFRONT").is_ok_and(|v| !v.is_empty() && v != "0"))
}

/// Experiment B (see the module note).
pub(in crate::machining2d) fn front_starts() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("CAMCRAFT_STEER_FRONT_STARTS").is_some())
}

/// The grid, and with the switch on the arc front beside it.
pub(in crate::machining2d) struct Dual {
    pub grid: Grid,
    pub front: Option<ArcFront>,
    /// The loads are read on the front (else the front, if any, is only cut).
    pub loads_front: bool,
    /// The cleared stock is the front's (experiment B).
    pub cleared_front: bool,
    /// With the front on: the (grid, front) marks a mark names, by index.
    marks: RefCell<Vec<(usize, usize)>>,
    /// The front's failed invariant checks (the first few), and how many.
    pub faults: Vec<String>,
    pub fault_count: usize,
}

impl Dual {
    /// The grid alone, or with `front` the arc front of `stock` for a cutter
    /// of radius `r` beside it.
    pub fn new(grid: Grid, stock: &Region, r: f64, front: bool) -> Dual {
        let front = front.then(|| {
            let loops: Vec<Vec<Point2>> = stock.loops().iter().map(|l| l.points().to_vec()).collect();
            let mut f = ArcFront::new(&loops, r, 0.0);
            f.check = std::env::var_os("CAMCRAFT_STEER_ARCFRONT_CHECK").is_some();
            f
        });
        Dual { grid, front, loads_front: false, cleared_front: false, marks: RefCell::new(Vec::new()), faults: Vec::new(), fault_count: 0 }
    }
}

impl Stock for Dual {
    fn cell(&self) -> f64 {
        self.grid.cell()
    }
    fn margin(&self) -> f64 {
        self.grid.margin()
    }
    fn pitch(&self) -> f64 {
        self.grid.pitch()
    }
    #[inline]
    fn at(&self, p: Point2) -> bool {
        self.grid.at(p)
    }
    #[inline]
    fn load_upto(&self, cutter: &Cutter, c: Point2, u: Point2, most: f64) -> f64 {
        super::stats::with(|s| s.reads += 1);
        match &self.front {
            Some(f) if self.loads_front => f.load_upto_r(c, u, cutter.r, most),
            _ => self.grid.load_upto(cutter, c, u, most),
        }
    }
    fn cut(&mut self, a: Point2, b: Point2, rad: f64) -> f64 {
        let mut by_front = None;
        if let Some(f) = &mut self.front {
            by_front = Some(f.cut_rad(a, b, rad));
            if let Some(e) = f.fault.take() {
                self.fault_count += 1;
                if self.faults.len() < 3 {
                    self.faults.push(format!("cut ({:.6}, {:.6}) -> ({:.6}, {:.6}) r {rad}: {e}", a.x, a.y, b.x, b.y));
                }
            }
        }
        let by_grid = self.grid.cut(a, b, rad);
        match by_front {
            Some(c) if self.cleared_front => c,
            _ => by_grid,
        }
    }
    fn clear(&self, a: Point2, b: Point2, rad: f64) -> bool {
        self.grid.clear(a, b, rad)
    }
    fn mark(&self) -> usize {
        match &self.front {
            Some(f) => {
                let mut m = self.marks.borrow_mut();
                m.push((self.grid.mark(), f.mark()));
                m.len() - 1
            }
            None => self.grid.mark(),
        }
    }
    fn undo(&mut self, mark: usize) {
        match &mut self.front {
            Some(f) => {
                let m = self.marks.get_mut();
                if let Some(&(g, a)) = m.get(mark) {
                    self.grid.undo(g);
                    f.undo(a);
                    m.truncate(mark + 1);
                }
            }
            None => self.grid.undo(mark),
        }
    }
    fn keep(&mut self) {
        if let Some(f) = &mut self.front {
            f.keep();
            self.marks.get_mut().clear();
        }
        self.grid.keep();
    }
    fn standing(&self) -> usize {
        self.grid.standing()
    }
    fn standing_safe(&self) -> usize {
        self.grid.standing_safe()
    }
    fn square(&self, side: f64) -> f64 {
        self.grid.square(side)
    }
    fn squares(&self, side: f64, pad: usize) -> Squares {
        self.grid.squares(side, pad)
    }
    fn area(&self) -> f64 {
        self.grid.area()
    }
    fn bytes(&self) -> usize {
        self.grid.bytes() + self.front.as_ref().map_or(0, ArcFront::bytes)
    }
}
