//! Counters of one steered plan, for the phase-3 study of why passes end
//! (stock model design): kept per thread, reset when a plan begins, read
//! into a plan note when `CAMCRAFT_STEER_STATS` is set. They count and
//! change nothing. Ours.

use std::cell::RefCell;

/// The counters (see the module note).
#[derive(Clone, Debug, Default)]
pub(in crate::machining2d) struct Stats {
    /// Passes steered, and how each ended: out of cut, full, wall, cap.
    pub passes: usize,
    pub ends: [usize; 4],
    /// Steps pushed, steps taken back, and the take-backs that got past and that did not.
    pub steps: usize,
    pub popped: usize,
    pub backs: usize,
    pub back_fails: usize,
    /// Load reads (each model read once a call).
    pub reads: usize,
    /// Walks of a smoothed path that read over the limit, and the loads they read (first few).
    pub walk_fails: usize,
    pub walk_fail_loads: Vec<f64>,
    /// Starts taken, barren starts (cleared under the minimum), starts refused on the front's load.
    pub starts: usize,
    pub barren: usize,
    pub front_refused: usize,
    /// At barren or refused starts (first few): the most load ahead read by the grid and by the
    /// front, the stock cleared by the grid and by the front (mm2), the raw pass's points, the
    /// pieces kept after the split and the walk, and how the raw pass ended (0 out of cut, 1 full,
    /// 2 wall, 3 cap).
    pub at_barren: Vec<[f64; 7]>,
    /// Barren starts by kind: the raw pass trimmed to its start (it never cut fresh stock over the
    /// bite), dropped after it (no piece walked), or walked and cleared under the minimum; and
    /// those where the grid and the front disagree on the minimum. Distinct barren start places
    /// (to 0.01 mm), and the barren starts with a bite ahead on the front.
    pub barren_kind: [usize; 3],
    pub disagree: usize,
    pub barren_places: Vec<(i64, i64)>,
    pub barren_bite_ahead: usize,
    /// The same reads ahead summed over all starts that cut (grid, front), to compare.
    pub kept_ahead: [f64; 2],
    /// Over the passes kept: the raw passes' points, the points of the pieces kept, and the passes
    /// split at a crossing of a kept walk (the head before it given to the link).
    pub kept_raw_pts: usize,
    pub kept_walk_pts: usize,
    pub kept_split: usize,
    pub kept: usize,
}

thread_local! {
    static STATS: RefCell<Stats> = RefCell::new(Stats::default());
}

/// Are the counters reported?
pub(in crate::machining2d) fn on() -> bool {
    std::env::var_os("CAMCRAFT_STEER_STATS").is_some()
}

/// Count into the counters.
pub(in crate::machining2d) fn with(f: impl FnOnce(&mut Stats)) {
    STATS.with(|s| f(&mut s.borrow_mut()));
}

/// Take the counters, leaving them at zero.
pub(in crate::machining2d) fn take() -> Stats {
    STATS.with(|s| std::mem::take(&mut *s.borrow_mut()))
}

impl Stats {
    /// One line for a plan note.
    pub fn line(&self) -> String {
        let fmt = |v: &[f64]| v.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(",");
        let bar: Vec<String> = self.at_barren.iter().map(|b| format!("[g{:.3} f{:.3} gc{:.2} fc{:.2} raw{} got{} end{}]", b[0], b[1], b[2], b[3], b[4], b[5], b[6])).collect();
        let k = self.kept.max(1) as f64;
        format!(
            "STATS kept raw pts {} walked pts {} split {} passes {} barren kinds air/dropped/small {:?} disagree {} distinct barren places {} barren with a bite ahead {} ends out/full/wall/cap {:?} steps {} popped {} backs {} back_fails {} reads {} reads/step {:.2} walk_fails {} at [{}] starts {} barren {} front_refused {} kept-start ahead g{:.3} f{:.3} barren-or-refused {}",
            self.kept_raw_pts, self.kept_walk_pts, self.kept_split, self.passes, self.barren_kind, self.disagree, self.barren_places.len(), self.barren_bite_ahead, self.ends, self.steps, self.popped, self.backs, self.back_fails, self.reads,
            self.reads as f64 / self.steps.max(1) as f64, self.walk_fails, fmt(&self.walk_fail_loads),
            self.starts, self.barren, self.front_refused, self.kept_ahead[0] / k, self.kept_ahead[1] / k, bar.join(" ")
        )
    }
}
