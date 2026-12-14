# Seam map: wiring the steered planner into 2D Adaptive (read at 1ceb85d0a)

Question only: no code was changed. Every file:line below is at 1ceb85d0a (branch `m/adaptive-2/steer-seam-map`). That head is
dcd79dd90 (p3-film minus its WIP head) plus the steer module; outside `steer/` it changes only `adaptive/mod.rs`,
`raster.rs` and `air_zones_dump.rs`.

Prefixes: `gen` = `crates/app/src/operation/generate.rs`, `m2d/` = `crates/motion/src/machining2d/`, `ad/` = `m2d/adaptive/`,
`st/` = `ad/steer/`, `ver/` = `crates/sim/src/verify/`.

Source of each claim:
- Lines marked (L) come from a read-only lookup agent and were not re-read by me. I spot-checked these and they held:
  `pocket_emit.rs:87,112,116,119`, `levels.rs:284`, `air_entry.rs:296`.
- Every other line I read myself.

## 0. In short

The seam already exists. The zone plan from the air (`pocket_air_seat::seated`, `m2d/pocket_air_seat.rs:112-183`) builds a
`Planned` tuple. It gives that tuple to the shared ladder through `pocket_over_planned(.., Some((planned, open)))`
(`m2d/pocket_over.rs:49-62`; the Adaptive arm takes `pre` at `:106-126`). The steered plan should enter at that same door, as a
third producer of `Planned`. Doing so gives the steered plan these things unchanged:
- the levels;
- links, entries and feeds;
- MoveRole tagging;
- the arc fit;
- the verify laws.

Before wiring, three things have to be measured or changed:
1. **Crossing law (a).** The steered plans have never been checked against it.
2. **Loop way-back.** The steer `Walk` does not separate a loop's way-back from its cutting half, and the roles need that split.
3. **The gates in `seated()`.** They read the old raster load and a move budget. Gate 3 shows the steered plans reading
   0.171-0.217 on the raster. The raster limit is about 0.154, so `seated()` would refuse every steered plan.

## 1. Where the operation calls the planner (input and output types)

**App arm**

The app arm is `gen:1272-1512` (`OpParams::Adaptive2D`).

1. **Refusals.**
   - Rest: `gen:1295-1299`.
   - Trochoidal with corner relief: `:1300-1304`.
   - Trochoidal with a pass start: `:1305-1307`.
2. **Region at the floor.** `region_for_job` builds it (`gen:1308-1315`). A 2D Adaptive with loop sides gets its region earlier,
   in `collect_job`:
   - `loop_region::of_op` → `picked_region` (`crates/app/src/operation/job.rs:333-337`);
   - `loop_region.rs:54-60`.
3. **`PocketParams`**, the 2D and 3D settings in one struct (`gen:1321-1341`; definition `m2d/pocket.rs:36` (L)).
   - `lk.tune` is the AdaptiveTune: min radius, microlift and link feed (`gen:1320`).
   - Validation is at `:1341-1344`.
4. **Corner relief** (`gen:1345-1367`).
5. **Stock outline.** `pass_start_stock::footprint` is called at `gen:1385` (`side.stock`, Inside/Outside, no rest) and at
   `gen:1398` (`air_stock`). `air_stock` is set only under Auto, with no rest, no band, no open band and no avoid.
6. **Part fold.** A part past the stock joins the outline and leaves the region (`gen:1405-1421`).
7. **Dispatch** (`gen:1443-1472`):
   - `(rest, method, avoid)` → `rest_adaptive_previous`;
   - `adaptive_spiral_avoid_on`;
   - `adaptive_op_spiral` (`:1451`);
   - `adaptive_trochoidal_avoid`;
   - `adaptive_op_trochoidal` (`:1469`).
   Each returns `WithAir = (Toolpath, bool)` (`m2d/adaptive_auto_air.rs:51` (L)). These are finished moves, not a 2D plan.
8. **After the plan.**
   - `carry_need!` rerun (`gen:1474-1478`).
   - Min radius refused on the finished path (`gen:1481-1483`, `min_radius_refusal`).
   - Link feed applied (`gen:1485`, `AdaptiveTune::feed_links` at `crates/motion/src/adaptive_tune.rs:112-121`).
   - Notes.
   - Verify region `zone_verify_region(relieved_region, outline, air, r, leave)` (`gen:1506-1511`; function at
     `m2d/pocket_air_seat.rs:282`).

**Spiral chain down to the 2D plan**

- `adaptive_op_spiral` (`adaptive_auto_air.rs:69-99`) leads to either:
  - `plain` → `pocket_started_opened` → `pocket_over_opened(pre: None)`; or
  - from the air: `spiral_from_air` (`:110-147`) → `from_air` (`:154-163`: `hsm_judged`, else
    `air_seeded` → `seated`) → `pocket_over_planned(.., Some(pre))` (`:145`).

**The 2D plan type**

- `Walks = Vec<Vec<Point2>>` (`m2d/pocket_hsm.rs:112`): cutter-centre polylines, in cut order.
- `Planned = (Walks, Vec<String> notes, PocketStrategy, Option<EntryRoom>, Joins)` (`pocket_hsm.rs:116`).
- `Joins = Vec<Option<Return>>` (`:154`). `joins[i]` leads into `walks[i]`. `None` means "no proved link"; the ladder then uses
  `pass_link`.
- `EntryRoom { seed, clear, helix_r, tess, in_air }` (`:28`). It describes the first descent only.
- `Return { lift, high, up, via, down }` (`ad/lift_link.rs:50-63`).
- There are no Walk, Join or Seat structs and no roles in the plan. The plan sketch in `plan.txt` §3.2 was not built.

**Per level**

- One shared plan is walked at every level. `run_level_walks` loops over `zs` and walks the same `passes`
  (`m2d/levels.rs:352-367`). The doc at `levels.rs:284-286` says "the same region at every level".
- The levels come from `cut_levels_for` (`m2d/pocket_emit.rs:87`; `m2d/equal_steps.rs:42`).
- Only rest (`ad/rest/`) and "Do not touch" (`m2d/pocket_avoid.rs`) plan per level (L).

**The steered planner's own types**

- Entry point: `st/plan.rs:103`,
  `plan(area: &Region, stock: &Region, ask: &zones::Ask, load: f64, centre_cut: bool, caps: Caps) -> Result<Plan, String>`.
  It plans one 2D level (z = 0).
- `Plan { keep, reach, walks: Vec<Walk>, links: Vec<(usize, Link)>, notes, limit, bite, rest_pct, cell, left, closed_pct }`
  (`st/plan.rs:72-90`).
- `Walk { pts, loads, end, against, loops }` (`:58-69`).
- `Link { kind: Floor | Over | Helix | Plunge, legs: Vec<Leg{a,za,b,zb}>, by_part, by_stock }` (`st/link.rs:38-75`).
  - Leg heights use its own `CLEAR_Z = 15` (`st/link.rs:20`), not the operation's planes.
- `zones::Ask` (`ad/zones/mod.rs:58-82`) is the same struct the zone plan uses. `pocket_air_seat.rs:91-106` (`zone_ask`) already
  builds it from `PocketParams`.
- `Map::new(area, stock, ask)` (`ad/zones/map.rs:88`) computes `keep = stock − area` and `air = window − stock`.

## 2. How 2D plans become moves (today's "3D layer")

The 3D layer is `emit_pocket_passes` (`m2d/pocket_emit.rs:53`) together with these files:
- `levels.rs`
- `ladder_links.rs`
- `microlift.rs`
- `descent*.rs`
- `move_role.rs`

Trochoidal's bored lanes have a second emitter, `adaptive_troch.rs:228` `posted` (L). Its zone plans use the shared one.

**In `emit_pocket_passes`**
- Levels at `:87`.
- `Motion` built with `.with_microlift(joins)` (`:112`), `.with_floor_links(strategy == Adaptive)` (`:116`) and
  `.with_air_seat(room.filter(in_air))` (`:119`).
- Arc fit: `fit_proved` at tolerance `ARC_FIT_TOL * 0.25` = 2.5 µm (`:93`, `m2d/arc_proof.rs:83`) (L).
- Crossing give-back `post_crossing_free` (`m2d/arc_cross.rs:265`, called `:202`) (L).
- `run_level_walks` at `:140` / `:153`.

**In `walk_one_level` (`levels.rs:370-431`)**
- First pass of the path: `descend(m.entry, ..)` (`:396-398`).
- Same level with `m.micro[pi] = Some(ret)`: `microlift::link` (`:400-401`).
- Same level with a `None` join: `pass_link` (`:403`, `m2d/ladder_links.rs:173`). It proves a keep-down link, or lifts
  away and restarts at the pass start (L: `:200`, `:226`, `:246-254`).
- New level: `level_link` (`:406-410`).
- The walk itself is tagged `MoveRole::Cut` at `m.feed` (`:415-428`). The first `arc_radius` mm may be slowed
  (`push_settling`, `:437`).

**Microlift (`m2d/microlift.rs`)**
- `profile` (`:40-104`) turns a `Return` into (XY, height) points:
  - climb along `up`;
  - traverse `via` at `lift`;
  - ramp down `down` (`RUN_PER_RISE`).
- `high` = up to the hop plane, rapid across, rapid down to `down[0]` at `lift`, then feed down `down`.
- `link_at_retract` (`:157-215`):
  - Clamps the lift under an earlier plane.
  - Rejects a profile that crosses earlier moves (`try_prof` → `arc_cross::moves_cross_prior`).
  - When that happens, a low return gets only `MICROLIFT_REFUSAL` (a note that `approach::refusal` turns into an error).
  - A high return falls back to lift, rapid and Plunge, tagged `DESCENT` with in_air false.

**Lift heights**
- `AdaptiveTune::lift()`: default `DEFAULT_FLOOR_LIFT = 0.3` (`crates/motion/src/adaptive_tune.rs:13`).
- Rungs `lifts(l) = [l, 2l, 3l, 4l, 5l]` (`ad/lift_link.rs:32`) (L).
- Hop plane `retract.unwrap_or(clearance).min(clearance)` (`levels.rs:193`) (L).

**Entries**
- `descent.rs` `plan` (`:128`), `push` (`:308`) for helix, ramp, plunge, arc and the named stand-ins (L).
- The air seat's descent is tagged `Descent{in_air:true}` only at `m2d/air_entry.rs:296` and through `helix_role` /
  `plunge_role` on `Motion.air_seat` (`m2d/move_role.rs:31-41`, `SEAT_SLACK = 1e-5`).

**Feeds**
- Cut feed on walks.
- Plunge feed on plunges.
- `descent_feed` on ramps and helices (L).
- The link feed is applied once on the finished path: only non-rapid FloorLink and AwayLink moves whose feed equals the cut
  feed bit for bit (`adaptive_tune.rs:112-121`, `gen:1485`).

**Roles**
- `MoveRole { Cut, Lead, FloorLink, AwayLink, Descent { in_air } }` (`crates/cl/src/cl/role.rs:8-14`).
- They are stored as `Toolpath.roles: Vec<RoleSpan>`, not on `Move`, and saved through `crates/app/src/project/role_dto.rs`.
- They are set by `move_role::tagged` and its helpers (`m2d/move_role.rs:14-87`).

## 3. Verify and safety laws: what they read, where the post is blocked

All laws run in `ver/engine.rs:16-169` and are called from `gen:4820` (`verify_bodies_with_prior`). Adaptive2D verifies in
`Mode::Area` (`crates/app/src/operation/kinds.rs:2094`).

| Law | Code | Reads | Blocks? |
|---|---|---|---|
| (a) feed crossing | `ver/engine.rs:64-65` → `ver/crossing.rs:29-140` | Every `MoveKind::Feed` chord. **No role.** Planar pairs cross only at an equal z (`crosses`, `:82-105`). Arcs of one planar run are exempt if non-crossing circles (`crosses_moves`, `:110-123`) | yes (`Crossing`) |
| (b)/(b2) gouge | `engine.rs:75-80` → `ver/section.rs` tangency and solid | Every move against the verify region (`zone_verify_region`) and the model section. No role | yes |
| (d) rapids in stock | `engine.rs:137` | Rapids | yes |
| V1 feed link in stock | `ver/feed_link.rs:51-63`, engine `:145` | Non-rapid moves with role **FloorLink, AwayLink or Lead**. Swept disc against the in-process stock (`Rest`). Depth film `FEED_LINK_FILM = 0.02` (`:29`). Footprint shrunk by `gouge_tol + LINK_FIT` (`:37`, `:67-70`). An untagged move or a `Cut` move is never judged | yes (`FeedLinkInStock`) |
| V3 air descent hits stock | `ver/air_descent.rs:22-34`, engine `:149` | Non-rapid moves with role `Descent{in_air:true}` only, same march as V1 | yes (`AirDescentHitsStock`) |
| V2 centre-cut plunge | `ver/centre_cut.rs`, engine `:169` | Axial feed descents (no XY travel) of a tool stated not centre-cutting. **No role** | yes (`CenterCutPlunge`) |
| (d3) plunge depth | `engine.rs:161` | Feed descents | no (`PlungeTooDeep` advisory) |
| Engagement, left uncut, corner left, fallback | `ver/warning.rs` | Notes from the planner | no (advisory) |

**Which warnings block.** `Warning::blocks_post` (`ver/warning.rs:246-262`) lists the ones that do not block. Everything else
blocks, including `FeedLinkInStock`, `AirDescentHitsStock`, `CenterCutPlunge` and `Crossing`.

**Where the post stops.**
- Each op's cached warnings travel to the post as WARN records (`crates/app/src/posting.rs:1384`,
  `first_traverse_post_warnings`).
- The engine output with any warning returns `"post blocked - N warning(s)"` and no NC (`posting.rs:723-730`). The same check
  is in `posting_per_op.rs:257` and `posting_mounts.rs:355`.
- The program-level stock sim's own clause is in `crates/app/src/posting_sim.rs` (doc `:1-40`, check `:189`).

**Link proofs inside the planner.** These are construction, not verify:
- `ad/lift_link.rs` (`LinkLaw`);
- `ad/lift_swept.rs` and `ad/swept_proof.rs`, which prove with the same side film as V1 (`LINK_SIDE_FILM`,
  `ver/feed_link.rs:39`);
- `ad/lift_over.rs:23` `over()` builds `Return{high:true}`.
All of them read the old `Raster` and `LinkLaw`, which the steered planner does not have.

**Names in decisions.md that do not exist at this head.** `MoveRoleMissing`, `CutTooDeep`, `LeadOverLoad`, `StockLeftUncut`,
`LevelNotMeasured` and `AutoDescentPastStock` give 0 hits in `crates/`. They were planned, not built. The acceptance checker
(`crates/app/tests/acceptance/check.rs`, `cut.rs`, `tune.rs`) also reads roles.

## 4. How generation runs

**Threads.**
- The GUI runs a job on a worker thread (`crates/ui/src/gen_worker.rs:1-10`).
- MCP runs a background job (`crates/app/src/mcp/background.rs:1-17`).
- Both call `StagedGeneration::finish_watched` / `finish_cancellable`. These install the per-thread cancel flag and progress
  sink (`crates/app/src/commands/operation/generate.rs:167-186`; `crates/motion/src/cancel.rs`, `progress.rs`).

**Cancel.**
- `run_job` has two cancel points, before and after the rest sim (`crates/app/src/operation/generate/run_job.rs:17-21`).
- **`m2d/` has no `cancel::check` at all.** The only "cancel" text there is in docs and errors (`gen_error.rs:50`).
- A running 2D Adaptive plan cannot be stopped. A cancel only drops its result when it ends (`gen_worker.rs:151-162`).
- The overlay shows no percentage for a 2D job (`gen_worker.rs:127`).

**Time limits.**
- The app has no wall clock. The old planners bound themselves by counts:
  - `MOVE_BUDGET = 120_000` moves over all levels, `NONCUT_PER_CUT = 1.5` and `HOP_BUDGET = 8` (`m2d/pocket_hsm.rs:124-150`);
  - `ad/budget.rs` (`LEAST_WORK_MAX`, `WORK_MAX`, `GEOM_MAX`).
- The steered planner bounds itself by **wall clock**: `Caps { passes: 600, secs: 600.0, barren: 40 }`
  (`st/plan.rs:43-54`, `:189`). That makes the output depend on machine speed, so it is not deterministic (plan §3.6). It also
  reads `STEER_ASKED_ONLY` and `STEER_TRACE` env vars on its planning path (`st/plan.rs:203-206`, `:292`).

## 5. Method selection, file format, UI, MCP

**Enum.**
- `machining2d::AdaptiveMethod { #[default] Spiral, Trochoidal }` (`m2d/adaptive_method.rs:8-18`).
- `ALL` feeds the UI combo (`:22`).
- **It is shared with 3D Pocket's Adaptive strategy** (`gen:1687`, `crates/app/src/operation/params/mill3d.rs:87`).

**Field.** `OpParams::Adaptive2D.method` (`crates/app/src/operation/types/params.rs:278`, doc `:274-277`).

**File.**
- `AdaptiveMethodDto { #[default] Spiral, Trochoidal }`, `serde(rename_all = "snake_case")`
  (`crates/app/src/project/params.rs:2236-2245`).
- It is used by both 2D Adaptive (`:340`, `#[serde(default)]`) and Pocket (`:690`).
- Conversions are at `params_impl.rs:356, 636, 1872, 2158`.
- An absent key reads as `spiral`, so every older file keeps its path. No per-field version is needed.
- An old reader given `"steered"` fails to load the file. That is acceptable, but it must be said in the decision file.

**Stamp.**
- The digest writes the method only off the default: Trochoidal writes `0xA5` (`crates/app/src/operation/params.rs:301-318`).
- `write_tune` writes each tune field only when set (`params/digest.rs:17-26`).
- A new method must follow the same law: write a byte only for the new value. Then every Spiral and Trochoidal op keeps its
  digest and does not go Stale.

**UI.** `adaptive_method_row` (`crates/ui/src/egui_app/kind_editors.rs:253`) shows `AdaptiveMethod::ALL` (`:243-246`). The
Trochoidal rows are gated at `:60`, `:99`, `:116`.

**MCP.**
- `edit_operation` applies a JSON merge patch over the DTO (`crates/app/src/mcp/edit.rs:58-110`).
- A new DTO variant is accepted automatically.
- Refusals at edit time go beside the pass-start check (`edit.rs:75-79`).
- The skill text is `.claude/skills/camcraft-mcp/SKILL.md`. It is a process file, so a worker may not edit it. A change there
  needs the process route.

## 6. Pieces the plan says to reuse: on this branch or not

| Piece | On this head? | Where |
|---|---|---|
| Loop side per loop, flip, Outside to stock, `StockContour::StockOutline` | ON | `operation/types/loop_side.rs:15-78`, `loop_region.rs`, `job.rs:333-337`, `stock_contour.rs:28` |
| Picked stock contour (`StockContour::Picked`, prism as stock, `Warning::StockDeclared`, UI, MCP `stock_contour`) | **only `adaptive-2d/stock-contour`** (10 commits) | swap point `job.rs` `collect_job` (prism replaces `stock_facets`/`stock_aabb`); `stock_contour_{pick,close,prism,view}.rs`; `mcp/stock_contour_tool.rs`. `git merge-tree` with HEAD: **clean** |
| Min cutting radius (A8), link feed (A9), microlift height | ON | `AdaptiveTune` (`crates/motion/src/adaptive_tune.rs`), `gen:1320, 1342, 1481, 1485`, digest `params/digest.rs:17` |
| V1, V2 (centre cut, ramp angle), V3, MoveRole | ON | §3 |
| Crossings fix (old planner) | ON | `ad/air_uncross.rs`, `arc_cross.rs` |
| Proved links (`lift_swept`, `swept_proof`, `lift_over`) | ON | `ad/lift_swept.rs`, `ad/swept_proof.rs`, `ad/lift_over.rs:23` |
| DL "lift to clearance where blocked" | **only p3-film head e726772f8** (WIP, not compiled) | not needed: steer's `Over` link is DL |
| Arc lead-in and lead-out (DD/DE/DF/DG), `crossing_lead` (lead may cross an earlier pass), `lead_rise`, lead settings and UI | **only `adaptive-2d/arc-leads`** (8 commits, WIP head "NOT proven") | `ad/leads*.rs`, `m2d/pocket_leads.rs`, `m2d/lead_rise.rs`, `ver/crossing_lead.rs`. `git merge-tree` with HEAD: **7 conflicts**: `operation/params.rs`, acceptance `baseline.rs` and `lower.rs`, `ad/lift_link.rs`, `ad/zones/mod.rs`, `m2d/move_role.rs`, `ui/.../check_class.rs` |
| Ring-blend minimum radius fix | **only `adaptive-2d/merge-radius`** (1 commit, old planner `zones/turn.rs`) | `git merge-tree`: clean. Not needed by steer |

**Open fault still standing.** The README says the post-level stock sim reads the setup stock. stock-contour does not touch
`posting_sim.rs` or `stock_sim`; its only post-side change is `nc_sim/checks.rs`. So a picked contour that is smaller than the
setup stock is still unproved at the post.

## 7. The minimal adapter

**Where it goes.** A new `m2d/adaptive_steered.rs`:
`adaptive_op_steered(region, p, side, air_stock, centre_cut) -> Result<WithAir, GenError>`.

It has four steps.

**(1) Stock (app side, in the `gen` arm).** `pass_start_stock::footprint` and the part fold are app code, so the `gen` arm
computes the stock and passes it in. Use the footprint under every pass start (today `side.stock` and `air_stock` are `None` in
several cases), then fold the part as `gen:1405-1421` does. No outline means refuse by name.

Two cases need a decision or a named refusal, because `gen:1389-1399` withholds the air plan there on purpose:
- `open_band`: an open-edge band or blind slot;
- `around_band`.

**(2) Plan.**
- Build `ask = zone_ask(p, p.optimal_load * (1 + PLAN_TOL), helix_r, None)` (`pocket_air_seat.rs:92`, called the same way at
  `:86`).
- Call `steer::plan(region, stock, &ask, target, centre_cut, caps)`, with count caps and no seconds.
- `centre_cut` = `p.links.approach.center_cutting`, which `PocketParams` already carries (read at `ladder_links.rs:87`).

**(3) Map the plan to `Planned`.** This is the only new logic:

| Steer item | Planned / role | Note |
|---|---|---|
| `Walk.pts` (plain pass, `against` or not) | `walks[i]` → `Cut` | Conventional laps are Cut too. The climb flag only steers |
| `Link::Floor` | `Some(Return{ lift: rung, high:false, up:[], via:[], down:[b] })` → `FloorLink` | Lifted, so law (a) does not pair it with floor cuts: a different planar z (`crossing.rs:97-99`). It **does** pair it with any other link at the same lift. See the rung rule below. V1 judges it |
| `Link::Over` | `Some(Return{ lift, high:true, up:[], via:[], down:[d0, b] })` → `AwayLink` up/across, `FloorLink` ramp | `down` needs **2 or more points**. With one point, `try_prof` refuses the profile (`microlift.rs:138`, `high && prof.len() < 2`). The emitter then falls back to lift, rapid and a feed Plunge tagged `Descent{in_air:false}` at the start (`:206-212`). `d0` = start backed off along −heading by `3·lift`; the ramp disc is proved clear on the steer grid |
| First walk, from the air | `EntryRoom{ seed: walk0[0], helix_r: 0, in_air: true, tess, clear }` → `Descent{in_air:true}` (V3) | Steer starts sit 0.05-1.5 mm off the stock (`st/link.rs:27-28`), so no helix fits. Descend straight in the air (A14/F39) and say so in a note. `seated()` builds `tess` (a small triangle) and `clear` so that `dive_room` finds the seat (`pocket_air_seat.rs:123-124`, `:171`); the steer sibling must build them the same way. `air_seeded` refuses Ramp and Arc in the air (`:63-75`), and `seated()` moves the first point to the helix west point (`:129-132`); the steer path must not do either. **Not verified:** how `descend` → `descent::plan` (`ladder_links.rs:59-75`) emits an op whose `entry = Helix` at a seat with `helix_r = 0`. A worker must read `descent.rs:128` and pin it with a test |
| `Link::Helix` / `Plunge` on walk 0 (closed pocket) | `EntryRoom{ seed: disc centre, helix_r, in_air:false }` | Steer's pass starts tangent on the cleared disc, not at the helix west point that the ladder expects. Needs a short lead from the helix exit to the start, tagged Cut |
| `Link::Helix` / `Plunge` after walk 0 | none fits (`None` = `pass_link`, which restarts at the walk start, not at steer's disc) | First version: **refuse by name**. Steer gate 3 used them only in the `STEER_POCKET` case |
| Loop pass: cutting half + 1 mm taper | `Cut` | The lead ruling lets the taper finish the film. As a link, V1 would convict it (0.02 mm film) |
| Loop way-back after the taper | `Some(Return{ lift, high:false, via: way pts, down: [..] })` → `FloorLink`, one walk per loop | At the floor it is a planar Feed at the cut z. It will likely cross the next loop's cutting half (law (a)). Lifting it keeps it apart. V1 then needs "cuts nothing": `BACK_LOAD = 0.005·D` (0.05 mm at D = 10, `st/loops.rs:43`) is looser than V1's side film (≈0.0175 mm) |

**Rung rule: links against links.** Two lifted traverses at the same lift are a planar pair at one z, so law (a) pairs them.
In the emitter that is caught earlier: `try_prof` → `arc_cross::moves_cross_prior` (`arc_cross.rs:125-131`) rejects the
profile, and a low return then gets only `MICROLIFT_REFUSAL`, which refuses the whole op (`microlift.rs:195-202`). The old
planner avoids this by choosing a rung per link from `lifts(l)` (`ad/lift_link.rs:32`) against the earlier link legs
(`LinkLaw.links`, `:70`).

The adapter must do the same: a link that crosses an earlier link leg in XY gets the next rung, or `high`. Crossings must be
measured on the **mapped path**, with links at their heights, not on the 2D dump alone.

**What is missing in steer for this mapping.**
- `Loops` and `Walk` keep only `pts`/`loads` (`st/loops.rs:241-246`, `st/plan.rs:58-69`). The indices of half, taper and
  way-back are lost. Steer must record them.
- The floor-link test `grid.clear(a, b, r − grid.h)` (`st/link.rs:88`) is looser than V1's footprint
  `r − gouge_tol − LINK_FIT` ≈ `r − 0.0175` against a cell of 0.02. V1 may convict links that steer calls clear. Tighten
  steer to V1's figure, or prove with `lift_swept`.

**(4) Gates.** Use a steer-specific `seated()` sibling, not `seated()`. Keep these:
- `min_turn::too_tight`;
- `first_crossing` (`ad/guard.rs`);
- left uncut and corner notes (`zone_left`, `min_turn::corner_notes`);
- `over_budget`, with `moves` counted **after** the arc fit.

Replace the old-raster `worst` gate with steer's own `Plan::worst()` against `ask.limit`. That swap is a product decision: the
raster reads steered plans 0.171-0.217 against a limit of about 0.154 (`reports/gate3.md`). Record it in a decision file,
because the advisory `EngagementExceeded` may still read the raster. Then call
`pocket_over_planned(region, &open, p, notes, false, &[], &[], side, &seam, Some((planned, map.legal)))` and return `(path, true)`.
`gen:1510` then opens the verify region past the stock, as for zone plans.

**Opt-in.**
- Add `AdaptiveMethod::Steered`. `#[default]` stays `Spiral`.
- Add `AdaptiveMethodDto::Steered` (`steered`).
- Add the digest byte only for Steered.
- Add one dispatch arm `(None, Steered, None)` before the others at `gen:1445`.

Refuse by name, at edit (MCP `edit.rs`) and at generate:
- Steered with rest (today the `(Some(r), _, _)` arm at `gen:1446` would silently plan the old rest pass for any method);
- with "Do not touch";
- with corner relief;
- with blend turns;
- with the Trochoidal controls;
- in 3D Pocket, because the enum is shared. Either refuse it there or hide it with a 2D-only `ALL`.

With these refusals, old files have no `steered` key, take the same arms and the same digest, and give identical output.

## 8. Risks

**1. Grid growth.** `cell_for` = tol clamped to [D/1000, D/500] (`st/grid.rs:22-24`). Past `MAX_CELLS = 512e6` the cell grows
×1.25 with **no note and no limit** (`st/grid.rs:50-52`), and the gate-1 reading guarantee is lost. On the reach bounds the
limit is hit at about:

| Tool | Cell | Reach bounds at the limit |
|---|---|---|
| D = 10 or 20 | 0.02 | 452 × 452 mm |
| D = 6 | 0.012 | 271 × 271 mm |
| D = 3 | 0.006 | 136 × 136 mm |

Recommend refusing by name, or warning visibly, instead of growing silently.

**2. Memory.**
- Grid bits: up to 64 MB.
- Undo log: 16 B per changed word, cleared on `keep()`.
- `Fence` (0.25 mm squares, `st/fence.rs:10-45`): capped at 64e6 squares (refused past about 2000 × 2000 mm of legal
  centres). It is built **twice** (`hard` and `inset`, `st/plan.rs:112-114`), each with `f32` near and a `bool` on-map: up to
  about 640 MB at the cap, about 13 MB each at 452 mm.
- With a min radius set, `Map::new` runs a second time for the closed share (`st/plan.rs:395-399`).

**3. Time per level.** Gate 3 took 2.8-9.0 s per plan (`reports/gate3.md`). The plan is shared over levels, so it runs once
per op, not once per level, unless a later per-level form (rest, drafted walls) is wanted. Two costs are not measured:
- `link::start` rebuilds square counts over the whole grid at each start (`st/link.rs:242-250`);
- `grid.standing()` is O(words) and runs per pass (`st/plan.rs:118`, `:260`, `:291`).
Profile on a 400 mm stock before release. The `carry_need!` rerun (`gen:1474-1478`) can run the planner twice per op. There is no cancel point: add `crate::cancel::check()?` per pass to the steer loop
(today there is none in all of `m2d/`).

**4. Many levels.** `MOVE_BUDGET = 120_000` counts moves × levels (`pocket_hsm.rs:137-149`). Steer walks are 0.2 mm steps
(loops 0.1 mm). ACC-2 (3577 mm cut) is about 18k points a level, so the budget allows about 6 levels unless it is counted
after the arc fit.

**5. Crossings (a).** Never measured on a steered plan. Floor links at the floor, laps against the asked direction and loop
way-backs are all planar feeds at the cut z.

**6. Determinism.** The wall-clock cap and the env vars on the planning path (§4).

**7. Clean build.** The steer module has never been built outside `cfg(test)`, never had clippy, and has never run in a debug
build (`steer-state.md`). `mod steer` must become non-test, with its `eprintln!` traces removed.

**8. Picked contour at post.** The open fault in §6 remains.

## Old map (`adaptive-rework-3d-map.md`, head 6905393b2) against this head

| Old reference | Now |
|---|---|
| `gen:1249-1470` Adaptive2D arm | `gen:1272-1512` |
| footprint calls `gen:1353`, `gen:1366` | `gen:1385`, `gen:1398` |
| `zone_verify_region` call `gen:1464-1468` | `gen:1506-1511` |
| `Planned` `pocket_hsm.rs:111`, `Joins` `:149` | `:116`, `:154` |
| `Return` `lift_link.rs:47-58` | `:50-63` |
| `seated` `pocket_air_seat.rs:111-158` | `:112-183` |
| `zone_verify_region` `pocket_air_seat.rs:267-274` | `:282` |
| ladder `levels.rs:353-430` | `:352-431` |
| `blocks_post` `ver/warning.rs:226-241` | `:246-262` |
| crossing law `ver/engine.rs:64` | `:64-65` (unchanged) |
| Risk 1 "no law reads a feed link" | **closed**: V1 `ver/feed_link.rs` |
| Risk 2 "plunge into solid advisory" | **closed** for a non-centre-cutting tool: V2 `ver/centre_cut.rs` (`CenterCutPlunge` blocks) |
| "no MoveRole" | `crates/cl/src/cl/role.rs:8` |
| V3 proposed | **built**: `ver/air_descent.rs` |

## Integration steps, in order (each one a task for one worker)

1. **Measure crossings and V1 on the mapped path.** Write a test-only mapper (steer `Plan` → `Planned` → `pocket_over_planned`).
   Post ACC-2, S, T and Q with no minimum radius and with 2 mm, and run `verify`. Count `Crossing`, `FeedLinkInStock` and
   `AirDescentHitsStock`. This step changes no product path.
2. **Split loops in steer.** Record each loop's cutting half, its 1 mm taper and its way-back as index spans in `Loops` and
   `Walk`. Tighten the way-back's "cuts nothing" test, and the floor-link test (`st/link.rs:88`), to V1's side film.
3. **Make steer deterministic and cancellable.** Remove the wall-clock cap and the env reads from the plan path, use count caps,
   add `crate::cancel::check()?` per pass, and refuse by name (no silent growth) past `MAX_CELLS`. Make it build outside
   `cfg(test)` with clippy clean.
4. **Build the adapter in motion** (`m2d/adaptive_steered.rs`):
   - map links to `Return`, with the rung rule and `down` of 2 or more points;
   - build the air seat `EntryRoom`;
   - add the steer `seated()` sibling with its gates (steer load gate, move budget after the arc fit);
   - refuse helix or plunge starts after walk 0 by name;
   - write unit tests on fixtures.
5. **Add the opt-in method.** `AdaptiveMethod::Steered` and the DTO `steered`, the digest byte only for Steered, and the 2D-only
   `ALL` or a refusal in 3D Pocket. Add the round-trip test (an old file reads Spiral) and digest tests (Spiral and Trochoidal
   unchanged).
6. **Add the app dispatch arm** at `gen:1445`: stock from the footprint and the fold, and refusals by name for rest, avoid,
   corner relief, blend turns, `open_band` and `around_band`. Add an app test that ACC-2 and S post with no blocking warning,
   and a byte-identity test on the old methods.
7. **Add UI and MCP.** The method row lists Steered, and the Trochoidal rows stay hidden. MCP edit-time refusals go beside the
   pass-start check. The camcraft-mcp skill text needs the process route.
8. **Merge `adaptive-2d/stock-contour`** (`git merge-tree` is clean). Check that its prism feeds the steer stock. Settle the
   README open fault: the post-level stock sim reads the setup stock.
9. **Decide on and implement the walk-0 helix in a closed pocket.** Steer's tangent start against the ladder's west point,
   with a lead from the helix exit tagged Cut.
10. **Arc leads from `adaptive-2d/arc-leads`** (7 conflicts) last, after the user reviews the wired method in a preview build.

Notes:
- The raster load gate refuses every steered plan (0.17-0.22 against 0.154). Choosing steer's own overlap as the gate is a
  decision to record.
- Not verified: how `descend` treats an air seat with `helix_r = 0` under `entry = Helix`. Lines marked (L) were not re-read.
