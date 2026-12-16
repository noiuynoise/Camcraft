# Design: Steered 2D Adaptive as its own operation kind (manager note, deleted before report)

Base: 3f3fd7d1d. Branch: m/adaptive-contd/steered-op. Survey facts: report of steered-workaround-survey (summarised below).

## Names (decided)
- Domain: `OpParams::Adaptive2DSteered { .. }`, `OpType::Adaptive2DSteered`.
- Kind label "2D Adaptive Steered", caption "Steered". Next free `tag` in `KindInfo::ALL`.
- Project / MCP key (DTO variant): `#[serde(rename = "2d-adaptive-steered")]` (the user's name; MCP `kind_index` matches it).
- Icon: reuse the 2D Adaptive icon (no new asset).
- Not a planner-switch phase-1 kind (`planner_switch.rs` unchanged).
- Mode::Area, Section::Mill2D, tool_kinds FLAT_MILLS. Area (boundary) controls apply.

## Fields of the new kind (decided)
KEPT (Steered reads them): stock_to_leave, clearance_z, retract_z, top_z, bottom_z, plunge_feed,
climb, entry: SteeredEntry, helix_radius, links (shared Links), tune (AdaptiveTune: min_radius,
microlift, link_feed, vlead_in, vlead_out, xy_lead - all read), picks, loops.
FROM THE TOOL (user order 2026-12-16: no duplicate of what the tool holds; load is a length, not % of D):
- `load: Option<f64>`     mm, the optimal load as radial engagement. None = the tool's cutting-row stepover
                          (`camcraft_tools::cutting_rows::steps_in_tool(tool, material).1`).
- `stepdown: Option<f64>` mm. None = the tool's cutting-row stepdown (`steps_in_tool(..).0`).
- `feed: Option<f64>`     mm/min. None = the feed of the tool's row in force (`cutting_rows::row_in(tool, material)`,
                          whose Unknown row is the tool's own running feed).
  `Some(v)` is an explicit override (one tool roughs at several loads; a row's stepover is set for conventional
  pocketing). Material = the op's material in force (`crate::stock_material::in_force`, as the cutting-row seam).
  Resolution happens in ONE app function (`operation/steered_resolve.rs`: `resolve(params, tool, material) ->
  Result<SteeredResolved { load_mm, stepdown, feed }, String>`), called by generate and by every law reader.
  None with no tool value -> refused by name at generate ("... set the optimal load on the operation or give
  tool <name> a stepover in its cutting data"); a resolved value <= 0, non-finite, or a load ratio above
  MAX_OPTIMAL_LOAD -> refused by name, naming where the value came from (tool or op).
  The cutting-row seam (`cutting_rows::steps_mut`, `cutting::feed_mut`) never writes these Options (None for this
  kind): an override is the user's, and None already follows the tool.
  Laws never go silent on None: the verify plunge-depth law (`plunge_stepdown`, generate.rs ~4944) and the lead
  law read the resolved values. Display/estimate readers without a tool may show "from tool".
  Units: stored mm (project law: every stored number is mm); the UI shows/takes document units through the units
  lens; MCP stays in mm like every MCP dimension (skill text: "MCP dimensions remain in mm").
  Conversion mm -> ae/D: `SteeredParams::load_ratio()` in motion, the one place (planner and lead law).

CUT (absent from params, DTO, UI, MCP schema):
- method (Steered is the kind), troch (Trochoidal settings) - refused today
- rest (rest machining) - refused today
- corner_relief - refused today
- blend_turns, blend_radius (arc turns at corners) - refused / unread today
- pass_start - ignored today (the plan forces Outside, adaptive_steered.rs:210)
- stepover - read only by PocketParams::validate (>0); motion sets an internal positive value
- tilt (3+2) - no Steered test or proof under a tilted frame; fail closed. A retype/seed that carries a tilt
  into the new kind is refused by name, never dropped.
- entry Ramp / Arc - planned as a plunge, refused when they enter material: `SteeredEntry { Helix, Plunge }`.
Area-level (AreaControls, shared): Do not touch items, an open-edge band (open boundary), clearing around the part
(outside clearing stock): refused by name at the Apply door / create for this kind (one shared text), and
defensively at generate (a document written past the door), fail closed.
Links-level: `links.approach.predrilled` is not read (holes proved, never passed, no note: a silent gap today):
refused by name in `sane` for this kind and at generate. Other approach fields stay as they are (no output change).

## Motion API (W1)
New file `crates/motion/src/machining2d/adaptive_steered_params.rs`:
`pub enum SteeredEntry { Helix, Plunge }` (serde-free; Default Helix) and
`pub struct SteeredParams { tool_diameter, stock_to_leave, clearance_z, retract_z: Option<f64>, top_z, bottom_z,
stepdown, feed, plunge_feed, climb, entry: SteeredEntry, helix_radius, load (mm), links: Links }`, `load_ratio()` (the one mm -> ae/D conversion), and
`fn pocket_params(&self) -> PocketParams` - the ONE translation to the emitter's params: strategy Adaptive,
blend off, stepover = a positive internal value, entry mapped, ramp_feed and helix_cw as `prepared` sets them today.
`adaptive_op_steered(region, &SteeredParams, stock: &Region, centre_cut: bool) -> Result<SteeredOut, GenError>`:
no StartSide argument (the side is always Outside on `stock`, around_part false - its band is refused).
Removed: Ramp/Arc guards (`ramp_not_built`, the map_err at 138-145, the check at 164-168, helix_r 0 for Ramp/Arc).

## App (W2a/W2b)
- New generate arm for Adaptive2DSteered: lean (no rest / avoid / troch / relief / blend / pass-start / air_stock /
  predrilled branches). Footprint always read; no outline -> the existing named refusal. Keep: region_for_job,
  part_fold, min-radius refusal on the finished path, link feed, stop notes, carry_need, zone_verify_region.
  corner relief: call check_op_relief with CornerRelief::Off only if dropping it is not provably identity.
- Old Adaptive2D arm: all Steered branches gone; Spiral/Trochoidal output byte-identical.
- `vlead_refusal`: stays for Adaptive2D (tune is shared), reworded to name the new kind.
- Verify gating: `steered_lead_law`, the crossing exemption (DE) and the lead load law (DD2) match
  Adaptive2DSteered exactly (no wider, no narrower). Keep their pins.
- Digest: its own tag byte for the kind; Adaptive2D digests unchanged.
- Load of an old file with `"method": "steered"` on `adaptive2_d`: fails with a clean error that names the cause
  (Steered is now its own operation kind `2d-adaptive-steered`; recreate it). Never Spiral. No migration.
- `AdaptiveMethod::Steered`, `AdaptiveMethodDto::Steered`, `ALL_2D`'s Steered, sane.rs Pocket3D refusal,
  mcp edit.rs steered_edit_refusal, SteeredAsks/steered_refusal: removed.
- Seed: Carried heights/plunge/climb, load/stepdown/feed None (from the tool), entry Helix, helix_radius 1.0,
  Links::PLANAR, default tune.

## Checks
- Output identity: `crates/app/tests/zz_steered_baseline.rs` (TEMPORARY) dumps full moves + posted NC per shape
  into $BASE_OUT; baseline at /workspace/steered-baseline/full (and viewer JSON at /workspace/steered-baseline/viewer).
  `diff -r` against it must be empty, or each difference traced to a named removal.
- Port tests, never drop without naming the cut field it covered.
- Every cargo command: `/workspace/camcraft-git/.machines/ramdisk.sh run <cmd>` from the worktree; name-filtered
  app tests only (`-p camcraft-app --test <name>`); never a wide app build.
