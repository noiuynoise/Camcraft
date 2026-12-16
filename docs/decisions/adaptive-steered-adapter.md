## Adaptive 2D steered adapter (seam-map step 4)

**Decided** (by the parent worker `wire-steered`, built here):

- `adaptive_op_steered(region, p, side, stock, centre_cut) -> Result<SteeredOut, GenError>` turns a steer `Plan` into moves through `pocket_over_planned`. `SteeredOut` is the path (`WithAir`) plus typed `SteerStop`s (cap of barren starts, closed lane); the stops are also kept in the path notes.
- **Load gate** is the steer `Plan::worst()` against `ask.limit`, not the old raster `worst`. A Steered op raises no raster `EngagementExceeded` advisory.
- **Entry**: the adapter plans on a copy of the params with `entry: Helix`, so walk 0 gets ONE straight descent in the air (`Descent { in_air: true }`) whatever the op's entry setting, for a centre-cutting tool and for one that is not. A note says so. The non-centre-cutting "ramp along the first cut" stand-in is never used; V2 and V3 both read 0 on the test fixture.
- **Refused by name** (`GenError::Invalid`, "adaptive (steered): ..."): a Helix or Plunge link after walk 0; a walk 0 that starts in material (closed pocket: not supported yet); no stock outline; a mapped link the emitter refuses; and the steer gates (min turn, crossing, load).
- `Caps.secs` is `f64::INFINITY`, so the result is deterministic.
- The mapper moved from `steer/mapped_tests.rs` into the adapter; `mapped_tests` calls it.

**Why**: the planner already proves loads and legal links; the adapter must not re-decide them, and must refuse visibly where the plan cannot be posted safely (Prime Directive).

**Added while building** (recorded here, not asked):

- **d0 proof on the replay grid**: an Over link's d0 drop and ramp are proved on the same grid the planner replays on (`ramp_in`, `cut_item`); a drop that the grid does not clear is refused by name. The grid samples cell centres, so a test fixture needs a fine cell (0.05 mm) for `clear` to mean anything.
- **Multi-leg links**: Floor links post every interior leg point as `Return.via` (lifted returns only); the Over d0 back-off comes from the LAST leg's heading.
- **Crossing fix (X must not move)**: each pass's head (start to X) rides at the end of `link.legs` (za = zb = 0). A Floor link's polyline is its floor legs; a Floor landing has no back-off; the Over d0 ramp ends exactly at X. The head is posted as the high return's `down`. High returns ignore `up` and `via`, so Over links post no interior points.
- **`Plan.stop` to `SteerStop`**: `Barren`, `Passes`, `Steps` (each with `rest_pct`) and `ClosedLane { share_pct }` (from the "LEFT BY THE MINIMUM RADIUS" note). `Caps` is `{passes, barren, steps}`.
- **Visibility beyond the first list** (approved by the parent: "go"): the `grid` module and `Grid`, `GOUGE_TOL`, `LINK_FIT`, `SIDE_FILM`, `Stop`, and the `lifts` re-export (no longer `#[cfg(test)]`). Visibility only.
- **Dead code**: `steer` and `adaptive_steered` carry `#[allow(dead_code)]` until the app calls the adapter (seam-map step 5).

**Known situation**: the success path is tested with a hand-built, crossing-free `Plan` through the private `post` step (fixtures from the real planner crossed before the crossing fix). `refuses_real_shapes_that_cross` pins the public path: refused by name, or judged without a blocking warning. It can become a success test once step 5 shows the real shapes post.

**Dropped**: copying `zone_ask`/`PLAN_TOL` (made `pub(crate)` instead); using the raster `worst` for the load gate.

**Cost to change**: remove the two `#[allow(dead_code)]` lines when the app calls `adaptive_op_steered`.
