//! The rounds of a level with channels (`zones`, plan DK: "clear with
//! spiral first, then clear what cannot be cleared with spiral with
//! trochoidal, then repeat"): every zone with a side on cleared floor
//! takes the passes that fit; where none fits, each channel takes a lane
//! of loops from the front the passes left (`troch`), which ends as soon
//! as a pass fits in the zone ahead; and again, until neither takes
//! stock. Then the passes that do not fit (the crumbs of the corners)
//! and the light corner passes (`corner`). A pass at the front of a
//! channel of half-width `F` holds the step times `(F - r) / F` (plane
//! geometry of the engaged arc), and no turn wider than `F - r`: both
//! say where a pass fits. Our own design.

use crate::geo2d::Region;

use super::clear::{DONE_AREA, FILLETS, MAX_HOLDS, Shop, Stretch, Trial};
use super::plan::{OPEN_PER_R, cleared, open_len};
use super::{FloorRouter, LoadOracle, Loops, WalkKind, ZoneError, refuse};

/// Loops take what the passes cannot under the method Spiral too (plan
/// DK: one strategy). `false`: under the method Trochoidal only.
const LOOPS_UNDER_SPIRAL: bool = true;

/// A pass fits at the fillets of these first stages only ...
pub(super) const FIT_STAGES: usize = 3;
/// ... and this share of the step deep at least.
const FIT_SHARE: f64 = 1.0 / 3.0;

/// A lane's loops ask if a pass fits from this band on (tool radii each
/// side): the last fitting stage's fillet.
pub(super) const FIT_BAND_PER_R: f64 = 0.5;

/// The least stock (mm^2) a round takes to have made progress.
const PROGRESS: f64 = 0.05;

/// The loops of `loops` (the method Trochoidal's), or the strategy's own.
pub(super) fn loops(asked: Option<Loops>) -> Option<Loops> {
    asked.or(LOOPS_UNDER_SPIRAL.then_some(Loops { width: None }))
}

/// TEMPORARY measuring knob: BLEND_FIT="share,stages".
pub(super) fn fit_knob() -> (f64, usize) {
    let v = std::env::var("BLEND_FIT").unwrap_or_default();
    let mut it = v.split(',');
    (it.next().and_then(|x| x.parse().ok()).unwrap_or(FIT_SHARE), it.next().and_then(|x| x.parse().ok()).unwrap_or(FIT_STAGES))
}

impl<O: LoadOracle, F: FloorRouter<O>> Shop<'_, O, F> {
    /// The pass at fillet `fil` that fits, if one does: the deepest that
    /// holds the load, with no spot held for it.
    pub(super) fn fitting(&mut self, m: &Region, fil: f64) -> Option<(Vec<Stretch>, Trial)> {
        let least = fit_knob().0 * self.ask.step;
        let (depth, nholds) = (self.depth, self.nholds);
        // No hold to spend: `choose` refuses where it would hold a spot.
        // What refuses there, or fails, is met again by the zone's last
        // clearing, which names it.
        self.nholds = MAX_HOLDS;
        let got = self.choose(m, fil);
        self.nholds = nholds;
        match got {
            Ok(Some(x)) if self.depth >= least => Some(x),
            _ => {
                self.depth = depth.max(least);
                None
            }
        }
    }

    /// Does a pass fit in `z` as it stands, at least as long as the tool
    /// is wide?
    pub(super) fn fits(&mut self, z: &Region) -> Result<bool, ZoneError> {
        let (m, depth) = (z.intersect(&self.standing)?, self.depth);
        if m.area() < DONE_AREA {
            return Ok(false);
        }
        let mut fits = false;
        for f in &FILLETS[..fit_knob().1] {
            self.depth = self.ask.step;
            let got = self.fitting(&m, f * self.ask.r);
            if got.is_some_and(|(_, t)| t.walks.iter().map(|w| super::path::length(&w.pts)).sum::<f64>() >= 2.0 * self.ask.r) {
                fits = true;
                break;
            }
        }
        self.depth = depth;
        Ok(fits)
    }

    /// The open side (mm) of each zone of `ids` on cleared floor, the most
    /// open first.
    fn by_open(&self, zones: &[(bool, &Region)], ids: impl Iterator<Item = usize>) -> Result<Vec<(f64, usize)>, ZoneError> {
        let floor = cleared(self.map, &self.standing)?;
        let mut out = Vec::new();
        for i in ids {
            if zones[i].1.intersect(&self.standing)?.area() >= DONE_AREA {
                out.push((open_len(zones[i].1, &floor)?, i));
            }
        }
        out.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        Ok(out)
    }

    /// The rounds over the map's zones; each walk's kind goes to `kinds`.
    pub(super) fn rounds(&mut self, loops: Loops, kinds: &mut Vec<WalkKind>) -> Result<(), ZoneError> {
        let map = self.map;
        let zones = map.zones();
        let names: Vec<String> = zones.iter().enumerate().map(|(i, z)| format!("{} zone {}", if z.0 { "trochoidal" } else { "spiral" }, i + 1)).collect();
        let open_at_least = OPEN_PER_R * self.ask.r;
        let mut laned = vec![false; zones.len()];
        for _ in 0..2 * zones.len() + 2 {
            let before = self.standing.area();
            // Passes, wherever they go from cleared floor.
            let mut todo: Vec<usize> = (0..zones.len()).filter(|&i| !zones[i].0).collect();
            while let Some(&(open, i)) = self.by_open(&zones, todo.iter().copied())?.first() {
                if open <= open_at_least {
                    break;
                }
                todo.retain(|&k| k != i);
                self.clear(zones[i].1, &names[i], true)?;
                kinds.resize(self.walks.len(), WalkKind::Spiral);
            }
            // Loops, in the first channel that takes some.
            for (_, i) in self.by_open(&zones, (0..zones.len()).filter(|&i| zones[i].0 && !laned[i]))? {
                laned[i] = self.lanes(zones[i].1, loops, &names[i])?;
                kinds.resize(self.walks.len(), WalkKind::Lane);
                if laned[i] {
                    break;
                }
            }
            if before - self.standing.area() < PROGRESS {
                break;
            }
        }
        // What neither takes: the passes that do not fit.
        let mut todo: Vec<usize> = (0..zones.len()).collect();
        while let Some(&(open, i)) = self.by_open(&zones, todo.iter().copied())?.first() {
            todo.retain(|&k| k != i);
            let (troch, z) = zones[i];
            let whole = z.intersect(&self.standing)?.area() > z.area() - DONE_AREA;
            if whole && open <= open_at_least {
                if std::env::var("BLEND_DBG").is_ok() { for n in &self.notes { println!("LOOPN {n}"); } }
                if self.spot.is_none() {
                    return refuse(format!("has no zone open to the air ({} has {open:.1} mm of open side)", names[i]));
                }
                return refuse(format!("cannot reach {} from cleared space ({open:.1} mm of its side open)", names[i]));
            }
            self.clear(z, &names[i], false)?;
            kinds.resize(self.walks.len(), if troch { WalkKind::Neck } else { WalkKind::Spiral });
        }
        let mut seen: Vec<String> = Vec::new();
        self.notes.retain(|n| !seen.contains(n) && { seen.push(n.clone()); true });
        Ok(())
    }
}
