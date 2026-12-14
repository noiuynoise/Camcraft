## Adaptive 2D steered adapter (seam-map step 4)

**Decided** (by the parent worker `wire-steered`, built here):

- `adaptive_op_steered(region, p, side, stock, centre_cut) -> Result<SteeredOut, GenError>` turns a steer `Plan` into moves through `pocket_over_planned`. `SteeredOut` is the path (`WithAir`) plus typed `SteerStop`s (cap of barren starts, closed lane); the stops are also kept in the path notes.
- **Load gate** is the steer `Plan::worst()` against `ask.limit`, not the old raster `worst`. A Steered op raises no raster `EngagementExceeded` advisory.
- **Entry**: the adapter plans on a copy of the params with `entry: Helix`, so walk 0 gets ONE straight descent in the air (`Descent { in_air: true }`) whatever the op's entry setting, for a centre-cutting tool and for one that is not. A note says so. The non-centre-cutting "ramp along the first cut" stand-in is never used; V2 and V3 both read 0 on the test fixture.
- **Refused by name** (`GenError::Invalid`, "adaptive (steered): ..."): a Helix or Plunge link after walk 0; a walk 0 that starts in material (closed pocket: not supported yet); no stock outline; a mapped link the emitter refuses; and the steer gates (min turn, crossing, load).
- `Caps.secs` is `f64::INFINITY`, so the result is deterministic.
- The mapper moved from `steer/mapped_tests.rs` into the adapter; `mapped_tests` calls it.

**Why**: the planner already proves loads and legal links; the adapter must not re-decide them, and must refuse visibly where the plan cannot be posted safely (Prime Directive).

**Known situation**: today the planner's walks on real shapes cross each other, so `first_crossing` refuses them. This is expected until the parallel crossing fix lands. The success path is tested with a hand-built crossing-free `Plan` through the private `post` step; `refuses_real_shapes_that_cross` pins the public refusal and is the test to turn into a success test then.

**Dropped**: copying `zone_ask`/`PLAN_TOL` (made `pub(crate)` instead); using the raster `worst` for the load gate.

**Cost to change**: the module is `#[cfg(test)]` with `steer`'s until seam-map step 3; un-gate both together.
