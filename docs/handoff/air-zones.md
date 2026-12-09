# Handoff: 2D Adaptive open-edge entry from the air ("air zones")

For a fresh lead who runs one spiral worker and one trochoidal worker.
Facts are from branch `m/test/adaptive-air-zones` at `25b9b207c`. That is
our main, about 386 commits behind upstream `NeoTech/Camcraft` main. Line
numbers are for that commit. Re-check them on the branch you build on.

## 1. Goal and scope

- One PR covers both 2D Adaptive methods: the tool goes down in air
  outside the stock and walks into the material from the open side. It
  does not helix or plunge into material.
  - Trochoidal: `Refs NeoTech/Camcraft#6102` (slice A of #1587).
  - Spiral: `Refs NeoTech/Camcraft#5568` (its open-slot part).
- Stay clear of #3934 (P1, maintainer): the straight-line pattern of
  "Pass starts at" Outside. Do not change the Outside ring fallback and do
  not change its pins.
- Never gouge. Where the entry or a pass cannot be proved, the planner
  refuses with a named reason or falls back with a named note.
- Changes to the default output go behind an opt-in. Upstream treats
  `crates/motion` changes as safety floor.
- Decision file: `docs/decisions/6102-open-edge-air-entry.md` (format in
  `docs/decisions/README.md`).
- Process files are off limits (`AGENTS.md`, `docs/process/`, `.claude/`,
  `xtask/`, ...). Code rules: `docs/process/code.md` (provenance line for
  each module, no `unwrap`/`expect`/`panic` outside tests, files of at
  most about 400 lines). Gate: `cargo xtask gate quick`, and clippy with
  `-p` for each touched crate. Two workers build at once, so each uses
  `-j4` at most.
- Toolchain on this machine: `export PATH=/usr/local/cargo/bin:$PATH
  RUSTUP_HOME=/usr/local/rustup CARGO_HOME=/usr/local/cargo`. A cold
  `cargo test -p camcraft-motion --lib` build takes about 5 minutes.

## 2. Upstream context (public API, read 2026-12-09)

- #6102 ("2D Adaptive trochoidal: walk in from an open edge - no helix
  when the region is open to the air"; P3, effort:high). Its done-means:
  1. Entry from the air at cutting depth, with no helix and no plunge
     in material.
  2. The first loops stay inside the engagement limit.
  3. A closed region keeps its helix.
  4. The notes say which entry each level used.
  5. Golden CL for an open slot, plus the post's stock simulation.
- Maintainer decision on #1587 and #6102 (2026-12-07): "this slice is built
  in the new path kernel (#4023), not in the old planner".
  - https://github.com/NeoTech/Camcraft/issues/6102#issuecomment-7493324332
    (maintainer line on #6102)
  - https://github.com/NeoTech/Camcraft/issues/1587#issuecomment-7493406739
- Literature summary for slice A:
  https://github.com/NeoTech/Camcraft/issues/6102#issuecomment-7493654963
  - [Z23] Zhou et al. 2023, Appl. Sci. 13, 6550, doi:10.3390/app13116550.
    The slot test enters and leaves outside the stock, with 10 mm
    engage/retract for Rc = 5. The engagement is measured from P2 to P1.
  - [W19] Waszczuk et al. 2019, ASTRJ 13(3) 38-42,
    doi:10.12913/22998624/109789,
    https://www.astrj.com/pdf-109789-41174?filename=Influence-of-the-Trochoid.pdf
    A sharp turn at the end of a straight move marks the wall, so join
    the approach with a tangent arc.
  - The comment's proposed acceptance criteria (PROPOSED, not decided):
    - The descent is at least Rc plus the clearance outside the stock,
      read from the CL.
    - A second golden case has the edge at 30 degrees, and its first
      three loops stay within the limit.
    - The approach is tangent to the first loop (a corner of no more
      than about 5 degrees).
    - The notes give the peak engagement of the entry loops.
    - An open edge narrower than 2 Rc is not used, the reason is named,
      and the region takes the helix.
  - Pitfall from that comment: an edge can be "open" on the part but
    closed by the stock or a clamp. Decide from the stock and the
    fixtures, not from the part outline.
- #4895 (Path kernel: 2D Adaptive, wave 3) is open and `blocked` by
  #4878-#4881. Its rule: the default planner does not change, and the
  switch is a separate PR.
- PR #5332 (draft, `conflicts`) merges `side/path-kernel` to main: 136
  files, +10.7k lines. It carries the kernel's 2D Pocket behind
  `CAMCRAFT_PLANNER`.
- #5568 (benchmark): on an open-ended slot, Spiral falls back to Offset
  rings ("9 passes a level by retract hops"). Trochoidal reads 82 degrees
  and has no entry from the open side.

## 3. Code map (our main)

Spiral (old planner, `crates/motion/src/machining2d/`):
- App arm: `crates/app/src/operation/generate.rs:1209` (`OpParams::Adaptive2D`).
  - `StartSide` is built at `:1310-1316`. `stock` is passed only when
    `pass_start != Auto` and there is no rest pass.
  - Dispatch is at `:1337-1356`. Spiral without avoid goes to
    `pocket_started_on`.
- `pocket.rs:243` `pocket_started_on`. The centre area is the region
  eroded by `r + stock_to_leave`.
- `pocket_hsm_start.rs:35` `adaptive_passes_from` dispatches on
  `side.start`. Auto passes no stock, so it is the old plan byte for byte.
- `pocket_hsm.rs`:
  - `:61` `adaptive_ordered` (its `seat: Option<EntryRoom>` overrides the
    entry room)
  - `:139` `HOP_BUDGET = 8`, `:170` `HSM_REST_MAX`
  - `:217` `choose_entry`
  - `:246` `hsm_passes`; `:311` `None if air_only` refuses: "cannot
    start a piece of the area in the air past the stock edge"
  - `:339` `air_plan`
  - `:364-371` `AIR_ENTRY_GAP`, `in_air` (no caller yet)
  - The file is at 395 lines.
- `adaptive/air_rings.rs` (400 lines, at the cap):
  - `:74` `plan_from_air`
  - `:84` the air band is opened on the raster
  - `:101` the fronts are `stock.offset(r - k w)`
  - `:127` `if k == 1 { return Ok(None) }`
  - `:206` `if closed == 0 { return Ok(None) }`
  - `:314` `ramp_onto`, `:338` `leads`
- `adaptive/air_chain.rs`: `:22` `chains`, `:56` `link`, `:111` `onto`,
  `:134` `plunge_depth`.
- `adaptive/air_links.rs:39` `air_joins`.
- `adaptive/air_uncross.rs:21` `Kept`, `:94` `split`.
- `adaptive/mod.rs:209` `plan`, the growth planner. It cuts a bore of
  `spec.bore` at `spec.seed`, then runs star/morph or grow rings, each
  step read on the in-process raster.
- Tests: `pocket_hsm_start_tests.rs` (Outside/Inside/Auto pins on a
  band); `adaptive/air_rings_tests.rs`; `pocket_hsm_ring.rs:81,104`
  (ignored known-fails, #1950 hops).

Trochoidal (old planner):
- `adaptive_troch.rs:126/132` public entry points. `:140`
  `trochoidal_inside` builds the centre area, then
  `plan_all_lanes`.
- `:248-249` note: "the Entry setting is not read".
- `:274` `check_path` (the region law and the crossing law).
- `:299` `lane`, `:333` `cut_lane`.
- `adaptive_troch_lanes.rs:69` `plan_all_lanes`, `:134`
  `try_single_fast_path`.
- `trochoid_bore.rs:42` `helix_radius`, `:56` `start` (the lane's bore
  helix).
- Outside/Inside are refused for Trochoidal:
  `pocket_hsm_start.rs:71` `trochoidal_pass_start_refusal`, called from
  `crates/app/src/operation/types/sane.rs:162`. The Trochoidal arm gets
  no stock today.

Parameters, UI and MCP:
- `PassStart {Auto, Inside, Outside}` is in `machining2d/pass_start.rs:19-30`.
  It defaults to Auto (`crates/app/src/operation/kinds.rs:837,868,894`).
- UI: the combo is in `crates/ui/src/egui_app/pass_start_row.rs:58-65`,
  wired at `mill2d_pocket_page.rs:101`.
- MCP: `crates/app/src/mcp/edit.rs:71-80` accepts `pass_start` for
  Adaptive.
- The stock outline in the area frame:
  `crates/app/src/operation/pass_start_stock.rs` (`footprint`).

Path kernel (`crates/pathkernel`, 7.6k lines on our main):
- It has the stages region, guide, order, load (`load/trochoid.rs:187`
  `control`) and entry. `entry/air.rs:56` `enter` (air entry plus a
  tangent arc lead) and `:29` `arc_onto` are there. The law tests are in
  `tests/laws/` (`entry.rs`, `air_approach.rs`, `l5_entry.rs`, ...).
- No operation is planned by the kernel on our main:
  `crates/app/src/operation/planner_switch.rs` `check_engine` refuses
  every phase-1 kind under `CAMCRAFT_PLANNER=new`. 2D Adaptive in the
  kernel is #4895 (blocked).

## 4. Gap analysis

### Spiral

The probe is an open bay over a 70x70 stock (`square(35)`) with R = 5:
region x in [0,48], y in [-20,20], walls at x = 0 and y = +-20, open past
the stock edge at x = 35. It was a throwaway test in
`pocket_hsm_start_tests.rs`, now removed.

- Auto: a closed-pocket growth plan. Its first cut is at (22.0, -0.1),
  inside the stock, so the helix goes into material. Auto passes no
  stock, by design.
- Outside: `plan_from_air` returns `None` at `air_rings.rs:127`, because
  the first stock front is not one closed loop in the centre area. Then
  `pocket_hsm.rs:311` refuses, and the Offset rings fallback runs with
  the note "the outer edge ... is a wall in the stock ... full tool width
  along that wall".
- What works today: a stock island fully surrounded by air (the
  `band()` fixture) is cut from the air (#1950).
- Tried and dropped (reverted, no commit):
  1. Allow open first fronts of `stock.offset(r - k w)`. The C-shaped
     fronts follow stock edges that lie behind the part walls. Result:
     100 % of D at (5.9, 13.6), so it is refused.
  2. Fronts as offsets of the air zone (`reach - stock`), all open runs,
     with the first plunge proved in air. The fronts were right: straight
     lines across the bay. But every run starts at a wall, and each
     `leads` lead-in leaves a wedge that the next pass reads as overload.
     The runs end earlier and earlier, then a wall lap slots at 180
     degrees (11.0, 12.4), so it is refused. The air entry needed a
     0.005 mm step off the run start (the start was exactly r off the
     stock).
- Not tried yet (recommended next): air-seeded growth. Seat the HSM
  entry room in the air zone:
  1. `choose_entry` on `center - stock.offset(r + AIR_ENTRY_GAP)`, passed
     as `seat`.
  2. Plan the piece with `adaptive::plan(reach ∩ stock, comp, spec)`.
     The rings grow from the air seed through air and meet the stock
     edge at the load that the raster reads.
  3. Risk: the travel budget `NONCUT_PER_CUT` and the hop budget count
     air rings. Measure it.

### Trochoidal

- It always bores its own helix at the lane start
  (`trochoid_bore.rs`), and `Entry` is not read.
- No stock reaches the planner, and Outside is refused for it.
- Nothing detects an open edge.

## 5. Target options (UNDECIDED: the lead or user decides)

| Option | Trochoidal | Spiral | Cost | Risk |
|---|---|---|---|---|
| A. Old planner for both | lane start in the air zone, tangent arc onto the first loop, no bore | air-seeded growth under Outside | high: about 2 worker-sessions for each mode | #6102 goes against the maintainer's kernel decision and is likely refused upstream |
| B. Kernel for both | a stage piece on `entry/air.rs` and `load/trochoid.rs`, with law tests only | the same; 2D Adaptive in the kernel is #4895 | max: blocked by #4878-#4881 and #5332; nothing is visible to the user until #4895; we are 386 commits behind | rebase churn on `side/path-kernel` |
| C. Split (recommended) | kernel (B) for #6102, as a standalone stage with law tests, built on fresh upstream main or `side/path-kernel` | old planner (A) for #5568, behind Outside | high plus high | one PR with two targets; the user may want two PRs |

Recommendation: C. It respects the maintainer's line for #6102 and keeps
Spiral's default output unchanged. First `git fetch` upstream and
re-measure how much of the kernel and #4895 is on upstream main.

## 6. Design

Shared air-side detection (one module, both modes). Proposed for
`crates/motion/src/machining2d/air_side.rs`, or its kernel twin under
option B/C.

```rust
/// The air zone of one area: what the tool reaches in the declared
/// region outside the stock outline, and where its disc is fully clear.
pub(crate) struct AirSide { zone: Region, descend: Region }
/// None: no air side (a closed pocket) -> the caller keeps today's plan.
pub(crate) fn air_side(center: &Region, stock: &Region, r: f64, gap: f64)
    -> Result<Option<AirSide>, GenError>;
impl AirSide {
    /// A descent point whose disc (+ helix/arc room) is clear of the stock
    /// by `gap`, nearest `toward`; None -> named refusal / old entry.
    pub fn descent(&self, toward: Point2, room: f64) -> Option<Point2>;
    pub fn clear(&self, p: Point2) -> bool; // == pocket_hsm::in_air
    /// The open mouth is narrower than 2r: not an air side (named).
    pub fn too_narrow(&self) -> Option<String>;
}
```

- The zone is `center.offset(r) - stock`, and the descent area is
  `center - stock.offset(r + gap)`. Move `AIR_ENTRY_GAP` and `in_air`
  into this module.
- The stock is the judged stock outline (`pass_start_stock::footprint`),
  never the part outline.

Spiral (old planner, opt-in `Pass starts at = Outside`):
- Auto stays byte for byte.
- In `hsm_passes`, when `air_only` and `air_plan` gives `None`, and the
  piece has an `AirSide`, use the air-seeded growth (section 4). Otherwise
  keep today's named ring fallback.
- New code goes in a new module, because `pocket_hsm.rs` and
  `air_rings.rs` are at the cap.

Trochoidal (target per section 5):
- Where the lane start, or the lane end nearer the air, lies in the air
  zone, the tool descends at `AirSide::descent` at least Rc plus the gap
  off the stock. A tangent arc joins it to the first loop, with no bore.
- The first loops are read against the real stock edge ([Z23] with
  "previous contour" = the stock).
- A closed region keeps its helix. A note gives the entry of each level
  and the peak engagement of the entry loops.

Safety rules for both modes:
- The descent disc is clear of the stock by the gap, at every level.
- Every move below the retract plane stays in the centre area. The test
  samples arcs too.
- The crossing law, the load bound and the hop and travel budgets are
  unchanged.
- An entry that cannot be proved is a named fallback (helix or rings) or
  a named refusal, never a silent plunge.
- No `unwrap`, `expect` or `panic` outside tests.

## 7. Test plan

For each mode, in `crates/motion` next to the code:
1. Open bay (the fixture of section 4) with two levels:
   - The notes name the air entry, with no fallback text
     (`RINGS_FALLBACK` / "bore helix").
   - The XY of each descent move satisfies `in_air(stock, e, r)`.
   - The first planar feed alone is not enough: today's ring fallback
     already starts at (43, -15) in air.
2. Never in the part: each emitted move (lines, and arcs sampled) below
   the retract plane is in the centre area.
3. Closed pocket unchanged: `square(30)` in `square(35)` stock. The
   output under Auto and under Outside with the stock is `assert_eq!` to
   the output of the base commit (record it, or compare with the old
   entry point).
4. Narrow mouth (< 2r): a named fallback.

For Trochoidal also:
- the #6102 golden CL of an open slot
- an oblique edge at 30 degrees, whose first three loops stay within the
  limit

App-level pins go in `crates/app/tests/` suites only where an app API is
touched.

## 8. Proposed commit series

1. `air_side` module, with unit tests (no behaviour change).
2. Spiral: air-seeded growth under Outside, with pins 1-4 and the
   decision entry.
3. Trochoidal: air entry at the lane start, with pins 1-4, the golden CL
   and the decision entry.
4. Optional, separate: UI hint and MCP docs. No new parameter is needed
   for Spiral. Trochoidal needs a decision (open question 2).

## 9. Open questions

1. Target per mode (section 5): kernel or old planner. Do we build on
   fresh upstream main?
2. Trochoidal opt-in: #6102 says an open region "is entered from the air"
   (automatic). The lead's rule says opt-in when the default output
   changes. Options: allow Outside for Trochoidal (lift the refusal at
   `pocket_hsm_start.rs:71`), add a new flag, or make it automatic.
3. Does the Spiral air entry also apply under Auto later? It changes the
   default output and needs the maintainer.
4. Fixtures and clamps as closed edges (the literature pitfall): is the
   stock outline enough for this PR?
5. One PR or two (#6102 kernel, #5568 old planner)?
