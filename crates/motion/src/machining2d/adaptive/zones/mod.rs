//! The open-edge Adaptive plan of one cut level ("air zones", #5568,
//! #6102): the stock to remove is split into zones, each zone edge typed
//! wall, open or bridge; the zones are cleared from the air side inward,
//! one descent in the air per level, every pass offset from the material
//! still standing and held to the load on a stock the caller measures
//! (`LoadOracle`), every link run through cleared floor by a router the
//! caller proves (`FloorRouter`). Kernel-portable: this module imports
//! only `geo2d` and `std`, so it can move into the path kernel as it is.
//! Provenance: offset pocketing from the material (Held 1991, "On the
//! Computational Geometry of Pocket Machining"), morphological opening
//! for the corner fillets (Serra 1982), the load read on the in-process
//! stock (Stori & Wright 2000, J. Manuf. Systems 19(3)); our own design.

use crate::geo2d::{GeoError, Point2};

mod clear;
mod entry;
mod land;
mod map;
mod medial;
mod path;
mod plan;
mod post;
mod round;
mod troch;
mod turn;

pub use map::Map;
pub(crate) use map::WINDOW_PER_R;
#[cfg(test)]
pub use map::pieces;
pub use plan::plan;

/// Why a zone plan is not made: geometry that failed, or a plan that is
/// not proved (the caller keeps its fallback and says this).
#[derive(Clone, Debug, PartialEq)]
pub struct ZoneError(pub String);

impl std::fmt::Display for ZoneError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl From<GeoError> for ZoneError {
    fn from(e: GeoError) -> Self {
        ZoneError(format!("the zone geometry failed: {e}"))
    }
}

/// A refusal by name.
fn refuse<T>(why: impl Into<String>) -> Result<T, ZoneError> {
    Err(ZoneError(why.into()))
}

/// What one level is planned with.
#[derive(Clone, Copy, Debug)]
pub struct Ask {
    /// Tool radius (mm).
    pub r: f64,
    /// Stock left on the walls of the part (mm).
    pub leave: f64,
    /// The nominal radial depth of a pass (mm): the optimal load times D.
    pub step: f64,
    /// The load (ae/D) no cut may read over.
    pub limit: f64,
    /// The load (ae/D) under which a segment cuts nothing (a graze).
    pub bite: f64,
    /// The narrowest cut (mm) a spiral zone holds: narrower is a neck.
    pub min_cut: f64,
    /// The descent's helix radius (mm; 0 for a plunge).
    pub helix_r: f64,
    /// The gap (mm) between the descent's disc and the stock.
    pub gap: f64,
    /// Climb milling: the material on the right of the motion.
    pub climb: bool,
    /// Trochoidal loops (the Trochoidal method): every zone first takes a
    /// lane of loops along its medial line where it is a channel.
    pub loops: Option<Loops>,
    /// The operation's settings over every planner.
    pub tune: crate::adaptive_tune::AdaptiveTune,
}

/// The loops of a trochoidal lane.
#[derive(Clone, Copy, Debug)]
pub struct Loops {
    /// The loop band's width (mm); `None`: all the room along the lane.
    pub width: Option<f64>,
}

impl Ask {
    fn check(&self) -> Result<(), ZoneError> {
        let ok = |v: f64| v.is_finite() && v >= 0.0;
        if !(self.r.is_finite() && self.r > 0.0 && self.step > 0.0 && self.limit > 0.0 && ok(self.step) && ok(self.limit) && ok(self.bite) && self.bite < self.limit) {
            return refuse("the zone plan needs a finite tool radius, step and load above 0");
        }
        if !(ok(self.leave) && ok(self.min_cut) && ok(self.helix_r) && ok(self.gap)) {
            return refuse("the zone plan needs finite stock to leave, cut width, helix radius and gap");
        }
        if self.loops.and_then(|l| l.width).is_some_and(|w| !(w.is_finite() && w > 0.0)) {
            return refuse("the zone plan needs a finite loop width above 0");
        }
        Ok(())
    }
}

/// The stock the plan is measured on. Each pass is walked on a clone
/// first (the trial); the plan keeps it only where it holds the load.
pub trait LoadOracle: Clone {
    /// Walk the tool along `pts`, cutting; per segment, the worst load
    /// (ae/D) read before it cut, and where.
    fn walk(&mut self, pts: &[Point2]) -> Vec<(f64, Point2)>;
}

/// The links between passes, proved by the caller on its stock: through
/// cleared floor, else over the retract plane onto it.
pub trait FloorRouter<O> {
    /// What a link is, to the caller.
    type Link;

    /// The link from `from` (where the last pass ended, with the air
    /// `tail` after it) onto `pass`, landing along its air `lead` (which
    /// ends on `pass[0]`), on the stock as it stands; `None` where no
    /// link is proved.
    fn link(&mut self, stock: &O, from: Point2, tail: &[Point2], lead: &[Point2], pass: &[Point2]) -> Option<Self::Link>;

    /// The link over the retract plane onto `pass`, down along the end of
    /// `lead` or beside its start, asked only where no floor link lands;
    /// `None` where its descent is not proved clear, or never made.
    fn over(&mut self, _stock: &O, _from: Point2, _lead: &[Point2], _pass: &[Point2]) -> Option<Self::Link> {
        None
    }

    /// The descent of the level: links keep off its helix.
    fn entered(&mut self, spot: Point2, helix_r: f64);

    /// The runs of `walk` (first and last point index, at least one chord
    /// each) whose chords cross no walk kept so far, nor an earlier chord
    /// of `walk`, by the caller's crossing law; the caller may first
    /// make a kept vertex a rounding off a chord of `walk` its vertex.
    fn uncrossed(&self, walk: &mut Vec<Point2>) -> Vec<(usize, usize)>;

    /// Keep the posted `walk`: no later walk may cross it.
    fn keep(&mut self, walk: &[Point2]);

    /// Why the router's work budget is spent, if it is: the plan is then
    /// refused by name (the caller keeps its fallback), never left to run
    /// on. A router with no budget never spends it.
    fn spent(&self) -> Option<String> {
        None
    }
}

/// What a walk of a plan is: a spiral zone's pass, a trochoidal zone's
/// lane loops, or a clearing pass of a trochoidal zone (a neck's).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WalkKind {
    Spiral,
    Lane,
    Neck,
}

/// The plan of one level.
#[derive(Clone, Debug)]
pub struct Plan<L> {
    /// Cutter-centre walks at the floor, in order. The first starts where
    /// the descent ends: its helix's west point.
    pub walks: Vec<Vec<Point2>>,
    /// Per walk: how it is reached (`None` for the first: the descent).
    pub joins: Vec<Option<L>>,
    /// The descent: its centre, in the air.
    pub spot: Point2,
    /// The worst load read, and where.
    pub worst: (f64, Point2),
    pub notes: Vec<String>,
    /// Per walk: its kind.
    pub kinds: Vec<WalkKind>,
}
