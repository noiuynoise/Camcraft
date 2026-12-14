//! The corner passes (`zones`, plan DH): after the zones, the stock still
//! standing in a sharp inside corner is taken by extra passes, each a
//! turn through the corner on a smaller radius than the last, from the
//! one that leaves the stock standing down to the corner itself or to the
//! minimum cutting radius. A turn of radius `f1` inside stock left by one
//! of `f0` meets it, where it leaves the wall of a corner that turns by
//! `T`, over the arc `2 atan((f0 - f1) tan(T/2) / f0)`: however sharp the
//! corner, a small enough step holds any load, where one pass to the end
//! meets the whole turn at once. Each pass is tried on the stock, linked
//! and posted as every other pass of the plan (`clear`, `post`).
//! Provenance: elementary plane geometry on the corner loops of Choy &
//! Chan 2003, "A corner-looping based tool path for pocket milling",
//! Comput.-Aided Des. 35(2); our own design.

use crate::geo2d::{Point2, Region};

use super::clear::{FILLETS, NEAR, Shop};
use super::map::pieces;
use super::path::dist;
use super::{FloorRouter, LoadOracle, ZoneError};

/// Corner stock that a disc of this radius (mm per mm of tool radius) does
/// not fit in is done: thinner than two cells of the planner's stock.
const THIN_PER_R: f64 = 0.01;
/// A piece a disc of this many tool radii fits in is no corner's crescent.
const THICK_PER_R: f64 = 0.5;
/// The share of the last radius the next pass goes in by: the first tried,
/// the most, and the least (less is no progress).
const SHARE: f64 = 0.5;
const SHARE_MIN: f64 = 0.02;
/// The share is cut to this much of itself where the load does not hold,
/// and grown by its root where it does.
const CUT: f64 = 0.6;
/// The most passes one corner takes, and the most radii tried for it.
pub(super) const MAX_CORNER_PASSES: usize = 40;
const MAX_TRIES: usize = 120;
/// A pass that takes less (mm^2) was not posted, or cuts nothing.
const PROGRESS: f64 = 0.001;

/// How the passes into a corner ended.
enum End {
    Cleared,
    Load,
    Cap,
    Tries,
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// Take the stock that stands in the inside corners, nearest first.
    pub(super) fn corner_passes(&mut self) -> Result<(), ZoneError> {
        let mut todo = self.crescents()?;
        while !todo.is_empty() {
            let here = self.walks.last().and_then(|w| w.last()).copied().unwrap_or_default();
            let k = (0..todo.len()).min_by(|&a, &b| dist(here, todo[a].1).total_cmp(&dist(here, todo[b].1))).unwrap_or(0);
            let (piece, at) = todo.remove(k);
            let (n, end) = self.corner(&piece)?;
            let how = match end {
                End::Cleared => "cleared".to_owned(),
                End::Load => "a lighter pass does not hold the load".to_owned(),
                End::Cap => format!("stopped at the most passes a corner takes ({MAX_CORNER_PASSES})"),
                End::Tries => format!("stopped at the most radii tried in a corner ({MAX_TRIES})"),
            };
            let standing = piece.intersect(&self.standing)?.area();
            self.notes.push(format!("inside corner at ({:.2}, {:.2}): {n} light passes, {standing:.2} of {:.2} mm2 left standing, {how}", at.x, at.y, piece.area()));
        }
        Ok(())
    }

    /// The pieces of the standing stock that only a turn tighter than the
    /// widest fillet reaches, each with its place.
    fn crescents(&self) -> Result<Vec<(Region, Point2)>, ZoneError> {
        let r = self.ask.r;
        let mut out = Vec::new();
        let mut wide: Option<Region> = None;
        for p in pieces(&self.standing)? {
            if p.offset(-THIN_PER_R * r)?.is_empty() || !p.offset(-THICK_PER_R * r)?.is_empty() {
                continue;
            }
            let w = match wide.take() {
                Some(w) => w,
                None => {
                    let k = FILLETS[0] * r;
                    self.map.legal.offset(-k)?.offset(k + r)?
                }
            };
            let corner = p.intersect(&w)?.offset(-THIN_PER_R * r)?.is_empty();
            wide = Some(w);
            if let (true, Some((lo, hi))) = (corner, p.bounds()) {
                out.push((p, Point2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y))));
            }
        }
        Ok(out)
    }

    /// The passes into the corner that holds `piece`: how many, and why
    /// they end.
    fn corner(&mut self, piece: &Region) -> Result<(usize, End), ZoneError> {
        let r = self.ask.r;
        // The spots the zones held off are what is taken here.
        self.holds = Region::empty();
        let least = self.ask.tune.min_radius.unwrap_or(0.0);
        // The last radius that is walked, or takes nothing.
        let mut last = (FILLETS[0] * r).max(least);
        let (mut share, mut n) = (SHARE, 0usize);
        for _ in 0..MAX_TRIES {
            let m = piece.intersect(&self.standing)?;
            if m.offset(-THIN_PER_R * r)?.is_empty() || last <= least {
                return Ok((n, End::Cleared));
            }
            if n >= MAX_CORNER_PASSES {
                return Ok((n, End::Cap));
            }
            if share < SHARE_MIN {
                return Ok((n, End::Load));
            }
            let fil = (last * (1.0 - share)).max(least);
            let sts = self.stretches((&m.offset(r + NEAR)?, &m.offset(r)?), r, fil)?;
            let t = self.trial(&sts)?;
            if t.worst.0 > self.ask.limit {
                share *= CUT;
                continue;
            }
            last = fil;
            if t.walks.is_empty() {
                continue;
            }
            let before = m.area();
            self.commit(sts, t, "inside corner")?;
            if before - m.intersect(&self.standing)?.area() > PROGRESS {
                n += 1;
                share = (share / CUT.sqrt()).min(SHARE);
            }
        }
        Ok((n, End::Tries))
    }
}
