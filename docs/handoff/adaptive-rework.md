# Handoff: 2D Adaptive rework (2D layer bugs, 3D layer simplification, stock contours, arc lead-ins)

Moved from machine test2 on 2026-12-13. Repo: noiuynoise/Camcraft (a fork of NeoTech/Camcraft). Read AGENTS.md first: Prime Directive (never crash, never gouge; refuse visibly) and the Clean-Room Protocol.

## Branches

| Branch | Head | State |
|---|---|---|
| `m/test2/air-entry-mgr` | `6905393b2` | **PR #4** (noiuynoise/Camcraft, into `main`). Open-edge air entry for 2D Adaptive. Reviewed and fully gated (quick gate 410/410 from a clean target). **Frozen; the merge is on hold for the user.** Don't push to it. |
| `m/test2/adaptive-2d-fixes` | this commit | Integration branch for the 2D bug fixes, from `6905393b2`. Has the plot fixtures, known-bug pins, the plot tool and this doc. Open its PR with `stackOn: 4` once the bugs are fixed and gated. |
| `m/test2/sliver-fix` | `2c9af773e` | WIP, hard-stopped, **unbuilt and untested**. Fix for "loop crosses itself" (below). Based on `6905393b2`; merge `m/test2/adaptive-2d-fixes` into it before continuing. |

Arc lead-ins go on a third branch stacked on the 2D-fixes PR.

## Tools

- Plot sheet: `tools/zone-plots/run.sh <outdir>` (env `CARGO_TARGET_DIR`, `PY`, `ONLY=A,B,...`). It dumps every fixture's zone plan (the ignored test `dump_sheet_plans` in `crates/motion/src/machining2d/adaptive/air_zones_dump.rs`) and renders `sheet1..N.png`. `scan.py` lists suspects.
- One-page HTML: `python3 tools/zone-plots/make_html.py <after-dir> --before <before-dir> --notes <md> --title ... -o sheet.html`. **The user wants this HTML (before/after) at the end of every 2D-planner change.**
- Fixtures: `adaptive/air_zones_fixtures.rs` (A-U, the load-0.5 "5" variants, the Trochoidal "t" variants). Known-bug pins: `adaptive/air_zones_pins.rs`. Each is `#[ignore = "known 2D bug, see NOTES"]` and asserts the good outcome; a fix un-ignores its pins.
- Baseline findings: `tools/zone-plots/NOTES.md`.

## Rules learned here (the hard way)

- **Never share a cargo target dir between worktrees.** Cargo marked another tree's artifacts Fresh and gave false test results. That voided gates. One private `CARGO_TARGET_DIR` per worktree; delete it when done.
- Disk: keep >= 30 GB free (`df -h /workspace`); a debug target is about 40-90 GB. A bisect that builds every app test filled the disk once.
- The full quick gate takes 2.5-3 h cold: `CARGO_INCREMENTAL=0 cargo xtask gate quick --base origin/main`. Run it detached (`setsid nohup ...`) so a shell time limit can't kill it, with nothing else building.
- The user's private project `test_mill.camproj` is never committed, attached or quoted. Reproduce with it locally only; pin with synthetic shapes.
- Every fix: no loosened check, pinned, refusals stay visible, and the plot sheet re-rendered.

## User requirements (2026-12-13)

1. **Split 2D Adaptive into two layers.**
   - **2D layer:** generates the XY cutting paths per level from three regions: stock contours, stock to keep (geometry) and air.
   - **3D layer:** adds Z: levels, linking heights, link strategy and entry. It must stay **simple and deterministic**: the same parameters give the same output, with no gouge-avoiding path modification. Detected gouges are raised to the user. Under the Prime Directive that means a detected gouge or collision **blocks the post** with a visible diagnostic, never a pass-through warning, and the path is never silently altered.
2. **Selections.** The op takes both **stock contours** and **geometry** from user selections. Today the UI has only Geometry and Boundary, and the stock outline is inferred from the Setup stock (`crates/ui/src/egui_app/geo_page.rs:139`). A stock contour is one of (behaviour like a common CAM product; clean-room, behaviour only):
   - an **area** (a closed region or face);
   - the **stock outline** (the Setup stock silhouette; the default);
   - an **open line/chain with a chosen stock side**. Each end is extended **along its tangent to the nearest stock edge** to close it.

   Still open (ask the user): whether several contours combine (intersection?), and how the side is chosen (a flip toggle or a click in the viewport). Proposed: refuse by name when an extension hits no stock edge or crosses itself or the part.
3. **Fix the 2D-layer bugs** below. **Then arc lead-ins:** today the lead-in moves linearly into the cut; the user wants an arc lead-in.
4. Open question for the user (don't decide it): should reachable stock under the 2% rest gate be left uncut without a named warning? Example: fixture S, a 2x18 mm strip, 1.01%.

## 2D-layer bugs (from the plot sheet at 6905393b2; tool D10, default load 0.146)

Safety holds on every fixture: no path within R of keep, none off the legal centres, no crossings, no hops. The bugs are quality and coverage:

1. **Trochoidal lanes never cut a channel** (`adaptive/zones/troch.rs`).
   - Qt/Q5t/P5t: the lane takes no loops ("71% of D at a 0.06 mm advance").
   - Mt/E5t: 2-3 loops sit in the air past the stock, then end at "posted pass crosses".
   - Mt leaves more than spiral M (19.6% vs 10.0%).
   - Expected: the lane starts at the stock edge and advances into the channel at <= Max engagement.
2. **"runs no floor link reaches are left standing"** refuses H, I, L, T, U, M, Q (10-94% left). H plans at load 0.5. Likely tied to the router (item 3).
3. **Floor-link router is slow and hits its miss cap** (`adaptive/air_zones.rs` Links, `lift_link.rs`, route A*).
   - J, K, O hit the cap. R/Rt (a plain 40 mm slot open on 2 sides) refuses only after ~1371 s in debug.
   - Each miss is a long A* to a route the string-pull / return legality then rejects, plus a clearance map rebuilt per link.
   - Ideas: reuse or update the clearance map, test the short return before A*, bound the A* corridor. Also find why adjacent passes in a plain slot miss at all.
   - Current budget: refuse at 256 misses, or from 64 on at >= 12 misses per landed link.
4. **"loop crosses itself"** (N; also the user's shelf). Clipper booleans on tessellated curved walls leave nm needles and pinched CCW lobes. The re-check `Region::new` (`geo2d.rs:252`) splits them under even-odd. Sources: `minus_standing` (`crates/app/src/operation/area.rs`) and the zone `rest = reach - (reach ∩ wide.offset(r))` (`zones/map.rs`). `without_slivers` (#2766) drops whole loops only.
   - Fix (WIP on `m/test2/sliver-fix`): `Region::without_pinched_slivers(min)`. It works on CCW loops, iterates to stable under a round cap, and drops lobes under min. It keeps the result only if one CCW piece is left per original piece (else the refusal stands), and only ever shrinks the region.
   - Synthetic pin: stock rect(0,0,100,60); keep = a 72-gon r7.5 at (35,30) ∪ rect(35,22.5,80,37.5); area = stock - keep; D10. It fails "crosses itself" today; with the fix it plans from the air with ~0% left.
   - On the user's part the fix then hits the rest gate (48.8% left: the walled shelf can't be reached from the air). That's a separate coverage problem.
5. **"cannot reach spiral zone 3"** refuses E and P at the default load (E5/P5 plan at load 0.5).
6. **Reachable stock left uncut**: a ~10 mm² crescent at the slot back corners (A, B, D), and the S boss-wall strip (1.01%, under the 2% gate).
7. **Wasted motion**:
   - passes that cut nothing (S x4, H5, E5t);
   - neck zones cleared by stacks of short cross-passes, one floor link per 6-8 mm (Q5t: 287 passes);
   - rings round G and S arc round each stock corner through the air.
8. **Untraced**: link legs read up to 0.043 ae/D on the planner raster (C, S, H5, E5, P5), but exact geometry finds <= 0.31 mm².

Work was stopped before any of items 1, 2, 3 and 5-8 had a fix; only debug probes existed, and they were discarded.

## 3D-layer map (read-only analysis at 6905393b2)

Full map: `docs/handoff/adaptive-rework-3d-map.md` (file:line for every stage and check). In short:

- **No 2D/3D boundary today.** `Planned` (pocket_hsm.rs:111) carries Joins with lift heights (lift_link.rs:47-58). Z and link reasons reshape or reject 2D plans:
  - HOP_BUDGET (pocket_hsm.rs:128-145);
  - any hop rejects the zone plan (pocket_air_seat.rs:136);
  - ramp/arc entry rejects it (:67-75);
  - Plunge is forced (:219);
  - the first point is overwritten (:124);
  - unlinked runs are dropped (zones/post.rs:72-75).
- **The posting layer has its own fallbacks:** keep-down→lift (ladder_links.rs:181-211), helix→ramp→plunge (descent.rs:139-236), arcs→chords. Trochoidal has a second emitter (adaptive_troch.rs:228-329).
- **One stock-outline producer:** every Adaptive reader takes it from `pass_start_stock::footprint` (pass_start_stock.rs:39), called at generate.rs:1353 and :1366. A selected stock contour replaces it there. Corner relief reads `stock_region` directly (gen:370/1321). Risk: a contour smaller than the real stock reads metal as air; refuse unless the contour covers the setup stock on each open side.
- **Proposed split:**
  - (A) **Report and block:** verify laws (b)/section_gouged, (a) crossing (drop the lift-raise repair), (c..d2). Two new blocking laws are needed: a **feed link through standing stock** (no law catches it today), and a **plunge into solid with a non-centre-cutting tool** (advisory today).
  - (B) **Stay as 2D construction:** erosion to legal centres, the part fold, load control, the 2D uncross, floor route vs Away, the entry seat (refuse if no room).
  - (C) **Remove:** hop budgets, entry gating and forced Plunge, the first-point overwrite, stand-in descents, keep-down→lift, lift raise, dropped runs, the Trochoidal second emitter.
  - (D) **Strategy fallbacks** (Offset rings etc.) are 2D and named. Keep them, or make them refusals: the user's choice.
- The 3D layer then maps 2D walks + joins + entry seats + heights to moves by a table, with no checks; verify blocks gouges.

## Other facts from this machine

- On the user's part: the outside ring (bottom face, bottom of model) plans from the air and cuts clean. Spiral Auto on the shelf is **refused on main too** ("cuts past the finish surface", Offset-rings fallback): a pre-existing bug, not from PR #4.
- The Spiral air descent follows Entry=Helix even in clear air (`pocket_air_seat.rs:65-67`). The user asked why it doesn't go straight down. A change was started (a straight plunge where the disc clears the stock and the folded part by AIR_GAP at every Z, else keep the helix) and then dropped when the scope changed. It belongs in the 3D-layer work.
- Two ignored `pocket_hsm_ring` tests fail identically on main (#1950).
