## #0 - Steered 2D Adaptive: the stock seam (exact arc stock model, phase 2)

**What was decided.** The steered planner reads and cuts its stock only
through a `Stock` trait (`crates/motion/src/machining2d/adaptive/steer/stock.rs`).
The bit grid is its one implementation. Every caller (`path`, `loops`,
`link`, `plan`, `overlap`, `vlead_map`, `adaptive_steered`) is generic
over the trait (`S: Stock` or `impl Stock`), so each build is the same
code as before: no dynamic dispatch on the load read.

**Why.** Phase 3 of the exact arc stock model design runs a second model
(the arc front) beside the grid. That needs one seam that every grid use
goes through.

**Measures in the grid's units, for now.** `standing`, `standing_safe` and
`squares` still count cells, and `cell()` is still the resolution the
planner keeps as room. The planner's arithmetic on them is unchanged, so
a plan is the same to the last bit. Telling them as `f64` areas instead
would round differently (`(n * h) * h` against `n_before * h * h - n_after * h * h`)
and could flip a threshold. Phase 4 of the design moves those uses onto
`area` and `depth`. The trait also has `area` and `bytes`, as in the
benchmark's interface.

Those cell-counting methods and `cell()` are marked in the trait as
grid-shaped and due to be replaced, and no new caller may use them.

**Tolerances from the resolution have names.** Where the planner used the
cell as a tolerance, it now asks the trait. The grid answers the cell for
both, so nothing changes:

- `margin()`, the room taken off a radius when a disc or capsule is proved
  clear: `link::link` (`r - margin.min(SIDE_FILM)`), `loops::run` (lane
  clearance and the way back, `r - margin`), `plan` trimmed heads
  (`r - margin`) and the head-air check (`r - margin.min(SIDE_FILM)`).
- `pitch()`, the most two load reads along a move may be apart:
  `vlead_map::Decider::chord_load_ok` (XY lead engagement stations). The
  replay grid is built at `Plan.cell`, so this equals the old `Decider.cell`.

`cell()` is left for the grid-only uses: `Cutter::new(r, cell)`, the cleared
area from cell counts (`plan`, `loops`), the film note, and `Plan.cell`
for the adapter's replay grid.

**Considered and dropped.** A `dyn Stock`: a virtual call on the hot load
read, for no gain while one model is built at a time. An associated
`Tally` type for exact measures: more surface than phase 2 needs.

**Cost to change later.** Low. The trait is crate-private
(`pub(in crate::machining2d)`), and the public `adaptive_op_steered` API is
untouched.
