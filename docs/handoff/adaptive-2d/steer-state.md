# Steered 2D Adaptive prototype: state on 2026-12-14
Branch m/adaptive-2/steer-gate3-table (steer work merged from steer-low-links and steer-speed). Gate 3 table: reports/gate3.md.
The planner builds outside cfg(test) (`mod steer` in adaptive/mod.rs, `#[allow(dead_code)]` until its adapter lands); the `*_tests` modules stay cfg(test). It is deterministic (no clock, no env read, no stderr print outside tests), cancellable (`crate::cancel::check()` once per pass and before the loops) and refuses past a cell cap by name. The steer tests pass in release (`cargo test --release --locked -p camcraft-motion --lib -- adaptive::steer`); `cargo clippy --locked -p camcraft-motion --lib` shows no warning in steer/ or adaptive/mod.rs. The debug build compiles and `adaptive::steer::overlap_tests` pass in debug (370 s; the second test is slow there). Not run: the rest of the crate's tests. Clippy `--tests` still warns in mapped_tests.rs (3, not touched here).
## Modules, crates/motion/src/machining2d/adaptive/steer/ (lines)
- grid.rs 623: stock as two bits a cell, undo log, capsule cut, early-exit overlap count. The centre layer (a cell stands while its centre is uncut) is read by starts, fronts, links and rest. The safe layer (any stock may stand in the cell) is read by the load: see "Sub-cell slivers". Cell = cut tolerance held in D/1000..D/500; cap 512 M cells, past which `Grid::new_upto` refuses by name (size and cell in the text); the cell never grows.
- overlap.rs 95: width of stock met by the leading half, across the travel, over D (the user's measure). It is read on the safe layer at the rim itself: each of the 2-a-cell samples across the travel covers its arc, read at places at most a cell apart. `Cutter::centre` is the old reading (centre layer, rim 0.75 cell out), kept for the fine replays.
- fence.rs 133: fast "is this centre legal" on the exact region, plus a capped distance transform.
- path.rs 422: one pass. Each step (STEP 0.2 mm) is the most turn toward the stock that holds the target and leaves a legal way on; turns away only as much as the limit needs; steps back and turns away earlier (turn_earlier); walk() re-checks a smoothed path. Smoothing keeps the minimum cutting radius: rounds that read under it are dropped (a3d4cbed9).
- front.rs 155: front of the standing stock = iso-line r+0.75 mm off it, traced the way a climb pass travels. A start is at the front's beginning: off the wall (sliver), at a kink >45 deg (corner), or on a closed front the sharpest convex corner nearest the tool. A start may slide up to 2r along the front (ceb9fbb4b).
- link.rs 464: start() picks fronts by distance to the tool (front length capped at 60, +30 if the link goes over the plane); the old nearest-square finder is the fallback ("Near" in the notes). Link kinds: Floor (straight, swept disc meets no standing stock, centre legal), Over (up to clearance, over, down), Helix, Plunge. Helix/plunge only when no legal centre stands clear of the stock; helix radius under the minimum radius is refused; plunge is refused by name for a non-centre-cutting tool and for a centre-cutting one.
- loops.rs 420: trochoid loops down a lane narrower than the tool, after 3 short passes. Each loop cuts its half toward the stock as a steered pass held at the target and comes back on Dubins arcs; read on the exact legal edge (4189f6189, e7b89e56d).
- plan.rs 410: the whole plan: start, pass, cut into the grid, link, until no reachable stock is left or a cap is hit (the stop is in the notes). Bans end where a kept pass comes within r+2 mm. A lap against the asked direction is allowed; the table counts the share cut against (dead43637). A minimum radius that closes the stock is named first in the notes.
- Tests: fine_tests 113 (the 8 plans replayed at 0.0025 mm under the limit; re-read worst = planner worst), overlap_tests 175 (gate 1), front_tests 108 (gate 2), plan_tests 300 (plans, dump `dump_steered_plans`), radius_tests 44 (no turn under the minimum radius on ACC-2, S, T, Q at 2 mm, and Q at 1.5 mm), gate3_tests 237 (reading of a dumped plan for the gate 3 table, on the plan's reach; T's hole survives the dump).
- Outside steer/: `mod steer` in mod.rs, capsule_row visible in raster.rs, new keys in the stats of air_zones_dump.rs dump_sheet_plans.
- Not done: helix/plunge starts are only exercised by the pocket case (STEER_POCKET=1).
## Gate 1: passed (facts)
Since the safe layer, reading error, % of D, over 16 placements of the cells:
- Under the exact width: 0.00 for every state and every cell (0.08 to 0.01 mm), slivers of 0.01 to 0.3 mm and films square across the way included. The test holds that.
- Over: 0.02 mm +0.00..+0.52, 0.01 mm +0.00..+0.27, 0.08 mm +0.00..+1.92 (non-film states; the most in a tight bore, concave R8). Films square across the way read up to +4.2 at 0.02 mm (the film is read as whole cells).
- Margin full step to limit: 0.73. The test holds the over side at 0.75 margin (was 0.5 margin) and the under side at 0 (was a third of the margin).
- Before the safe layer: 0.02 mm -0.14..+0.32, 0.01 mm -0.08..+0.17, 0.08 mm -0.60..+1.24, and a film thinner than a cell could stand unseen.
Old oracle differs for head-on contact: 0.3 mm film square across = 19.9 by our measure, 7.5 by the oracle.
## Sub-cell slivers (fixed 2026-12-14, m/adaptive-2/steer-subcell-fix)
- The fault (gate-3 audit): the grid held a cell while its centre was uncut, so stock thinner than a cell could stand unseen. On Q at no radius a sliver about 0.18 mm across, a few um to 0.015 mm thick, stood at the stock end (x 60). The planner read 0.144 there; a 0.0025 mm replay read 0.1557, over the limit 0.1538 (1.2 % of D under).
- The fix: a second bit layer, the safe layer, read only by the load.
  - A cell is set where any stock touches it (an outer rasterisation of the stock's edges).
  - It is cleared only where one cut capsule holds the whole cell. The capsule is convex, so that is its four corners.
  - On the reach's own edge a cell holds only its clip of the stock. It is cleared where the capsule comes within EDGE_TOL (5 um) of every corner of that clip. The steering keeps INSET (3 um) inside the legal centres, so a film that thin stands along the part by design.
- The overlap is read on it at the rim itself (radius r, not r + 0.75 cell). Each of the 2-a-cell samples across the travel is met where any place on its arc stands; the places are at most a cell apart.
- So the reading errs only high, with two stated exceptions:
  - a film under 5 um on the reach's edge;
  - a cell whose corner the rim clips for less than a cell, at most one sample (0.1 % of D) at the end of a run.
  - Gate 1 reads 0.00 under on every state.
- Starts, fronts, links and rest keep the centre layer. A wall cell the cutter never covers whole would otherwise stand for ever, and starts, rest and the barren cap would chase it.
- Why not SPARE: the under-read had no bound a SPARE could cover (1.2 % of D on Q, the sliver's width across); raising it costs load everywhere.
- Cost: plan time 1.25 to 2.1 times (gate3.md, "The safe layer, before and after"). Gate 1 over side at 0.02 mm rises from +0.32 to +0.52 % of D. As the planner reads high, its plans cut lighter at their worst: the fine replay's worst fell from about 0.1525 to 0.1511.
- Pins: `fine_tests` (the 8 plans replayed at 0.0025 mm read under the limit, worst 0.1515; the gate-3 re-read on the plan's reach equals the planner's worst to 0.001), `overlap_tests` (no reading under the exact width).
- `zones::pieces` dropped a hole whose vertex lies on its shell (T's diamond at (35, 0)): it now takes each hole out of the smallest shell that holds it, by a boolean. `Region::new` alone reads such a hole as a second shell, so the gate-3 `region_of` subtracts holes too. Pin: `gate3_tests::t_round_trips_with_its_hole_and_is_cleared` (4100 mm2, re-read left 0.04 %, no island).
## Gate 2: load and width good, the leftover clause NOT met at 90 deg (facts, cell 0.02, limit 15.38)
wall | turn mm | least share of a pass at 0.9 target or more | worst load | left above the cut line, pass 1 -> 12, mm2
90 | 0.5 / 2 | 91 / 89 % | 15.20 / 15.20 | 4.3 -> 38.1 / 5.9 -> 40.2 (pass 45: 83.5 / 82.8, still growing, slower)
45 | 0.5 / 2 | 82 / 84 % | 15.20 / 15.20 | 0.7 -> 3.9 / 0.9 -> 2.9
10 | 0.5 / 2 | 68 / 73 % | 14.80 / 14.80 | 0.1 -> 2.0 / 0.1 -> 0.7
By eye: passes stay evenly spaced, no crowding in the middle. At the 90 deg wall the front bends up into a growing fillet.
Why (my derivation, not proven by a run): a concave front raises the overlap, so under a hard limit the front may bend only slowly. Predicted end state: fillet about 18 mm high, 51 mm long, 191 mm2. Only 45 passes were run, so "bounded" is a GUESS.
Starts in gate 2 are set by the test, not planned. turn_earlier was never triggered: untested. Passes 2 and 3 at 90 deg fail the smoothed re-check and keep the raw path.
## Failed and fixed
- 15.6 to 16.3 % near the wall: load was read only at the step's end on the arc heading. Now also on the chord heading and at the step's start.
- Passes stopped dead at a wall: the sampled way out missed by a hair. Steering now keeps 0.003 mm inside the legal edge.
- Steering to the target while turning away makes the fillet worse; turning away may now use the limit less 0.25 % of D.
## Min radius
The 3-point turning radius of the 2 mm plans was 1.985 mm (path::smoothed pulled an arc of radius 2 in about 0.25 % a pass). Fixed in a3d4cbed9: the 2 mm plans now read 2.000 mm; radius_tests holds it.
## Speed
Whole plans now take 2.8 to 9.0 s of release time for ACC-2, S, T, Q (gate3.md, last column), from 12 passes of 80 mm in 4.5 s at the first measure.
Caps count work, not time (`Caps` in plan.rs): `passes` 600, `barren` 40 starts in a row, `steps` 20_000 laps of the planning loop. There is no `secs` and no `Instant`. A spent cap is a note and is also kept typed in `Plan.stop` (`Stop::Passes|Barren|Steps`). The Fence refuses past 64 M fence cells. Same input, same plan (test `a_plan_is_the_same_twice`); the 8 gate-3 plans (ACC-2, S, T, Q at r0 and r2) dump identically before and after this change (timing fields apart).
## Run
cargo test --release --locked -p camcraft-motion --lib -- adaptive::steer --nocapture
Dumps: STEER_DUMP_DIR=<dir> STEER_TAG=<tag> [STEER_MIN_RADIUS=2] <test binary> dump_steered_plans --ignored; old planner: SHEET_ONLY=ACC-2,S,T,Q [SHEET_MIN_RADIUS=2] SHEET_JSON=<file> <test binary> dump_sheet_plans --ignored. Re-read: G3_READ=<json,json> <test binary> reread_dumped_plans --ignored. Exact commands in reports/gate3.md.
Dump flags: STEER_POCKET=1 adds a closed pocket, STEER_HELIX=3 sets the helix radius (2, the default, cannot turn out of the pocket at 2 mm). STEER_ASKED_ONLY is read in tests only. STEER_TRACE, STEER_FRONTS and STEER_SECS are gone.
Known: most links go over the plane on ACC-2, S and T because stock stands in the straight; each new lap of a wedge or of T's C returns to its upstream end across the stock.
Q at 2 mm minimum radius: the radius closes the stock; about 91 % is left (gate3.md). Q at 0 and 1.5 mm is cut by trochoid loops.

## Papers
Read (first part, by text extraction): Uddin, Ibaraki et al. 2005, LEM21, "Constant Engagement Tool Path Generation..."; background only.
Search summary only, do not cite as read: Dumitrache & Borangiu 2012 (image-based). Springer s00170-019-03834-8 and -020-05452-1 were not reachable.
US patents "Engagement milling" (7451013, 7577490, 7831332, 8000834) came up in the search; only titles and a search summary seen, not opened.
