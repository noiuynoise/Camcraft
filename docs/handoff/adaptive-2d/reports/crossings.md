# crossings: hand-over (branch adaptive-2d/crossings)
Head 68bba701d, tree clean. Commits on 25037d7b3: bfd9efa43 (fix), 68bba701d (app pin). bfd9efa43 alone does not compile adaptive_acceptance (import comes in 68bba701d).
Logs and scripts: S=<scratch>/crossings

## Cause (proved on traces, plot in the sheet)
Both are in the link code, under 1 nm wide. The arc fit is not involved, law (a) is right. Roles: Cut/Cut (ACC-2 x2 places, ACC-3b/3 x1) and FloorLink/FloorLink (ACC-2 Trochoidal). No Lead, so exemption DE covers none; crossing.rs untouched.
1. microlift::profile put a link's landing on the 1e-6 mm lattice, up to 0.5 nm beside the planned (off-lattice) pass start. The first cut chord then crossed an earlier pass on the same wall; the plan had read a touch.
2. LinkLaw::find read a link against earlier links only, never against itself: up the tail, back, down a lead on the same wall crosses itself.

## Changed
- motion microlift.rs: the link ends exactly on the planned point (`land`). Shared: closed-pocket Adaptive and 3D Adaptive links move too, under 1 nm.
- adaptive/lift_link.rs: `crosses_itself` in `find` and `legal`. adaptive/air_zones.rs `Links::link`: the lead ends on pass[0]. pocket_air_seat.rs: first point as posted.
- Pins: adaptive/posted_link_tests.rs (2), landing check in unsafe_plan, app `a_plan_round_an_outline_posts_no_crossing` (heavy), a no-Crossing assert over all roads in `baseline`.
- zones/post.rs, clear.rs, turn.rs, troch.rs: not touched. Decision: docs/decisions/crossings-adaptive-posted-links.md. Sheet: sheets/crossings.html.

## Results on 68bba701d ($S/final.log, release; commands in $S/final.sh)
- clippy -p camcraft-motion -p camcraft-app --all-targets -D warnings: green.
- adaptive_acceptance (baseline table, the new pin, checker tests): green. 0 Crossing on every road; no baseline row moved. FeedLinkInStock on WholePart/Spiral went 54 -> 56 (ACC-2) and 36 -> 38 (ACC-3b/3), on ACC-2 Trochoidal 38 -> 36; not traced.
- 33 zone fixtures before/after: 31 differ only by link ends under 1 nm (or not at all). S: 2 links of another form, same length. T: one link lands a chord earlier (0.6 mm). Rest and worst load of S and T equal.
- Selection's hexagon (trial merge of 8daf54e9a + its 5 uncommitted files, undone): loop-side tests ok; the two HELD post tests still fail: 0 Crossing, only FeedLinkInStock named in the log ($S/t5.log, t6.log).

## Known failures on 68bba701d
- camcraft-motion, whole crate, 5: holes circular_flat_links..., the_issue_job_verifies_without_crossings; machining3d pocket3d_troch x3. All 5 are YES in base-failures.md.
- camcraft-app, 28 chosen binaries, 19: adaptive_pinch 1, adaptive_trochoid 8, adaptive_zero_margin_island 3, open_band 4, pocket3d_trochoid 3. All 19 also fail on narrow-band's final.log, some with other text. The base app list is not measured yet. 14 (trochoid 8, island 3, pocket3d 3) name FeedLinkInStock; adaptive_pinch and 3 open_band tests print only a finding count, kind not read.
- Unsorted: open_band `an_adaptive_band_at_outside_ends_with_the_route_budget_named` wants a refusal, the plan is now made (263 passes, 5 runs unlinked, 0.14% left). Mine or base: NOT known. narrow-band.md calls it "caused here" for its own branch.

## Left, in order
1. Yaw (OPEN, may still hold the post). A Z-rotated WCS turns the finished path in floats (wcs_yaw.rs exit_path) BEFORE verify. Passes that ride one wall are exactly collinear only unrotated. Offline on the fixed traces ($S/rot.py, $S/trace3): ACC-4 gives 30 Cut/Cut crossings at 17 deg and 42 at 30 deg; ACC-2, ACC-3b/3, ACC-2t gain none. Not confirmed in the app. rot.py's height test is too wide, so its FloorLink/FloorLink hits at 0 deg are false; the Cut/Cut ones are planar and not affected.
   App run going: $S/yaw.log (`YAW` rows: fixture, degrees, findings, pairs with roles), started by `sim cargo test --release --locked -p camcraft-app --test zz_yaw -- --ignored --nocapture trace`. Probe source: $S/zz_yaw.rs (removed from the tree; copy to crates/app/tests/ to rerun, never commit).
   If confirmed: one remedy to weigh is to judge law (a) on the path before exit_path (a rotation changes no crossing). That is app/verifier code: ask the orchestrator first.
2. Sort the open_band test above: run `--test open_band` with crates/motion/src from 25037d7b3, or read the base app list when it is there.
3. Red state of the two motion pins was not run against the old code. The old crossings are in $S/t1.log and t2.log. To show it: snap in `land`, drop `crosses_itself` from `find`, run posted_link_tests.
4. Independent review of the branch.
Not run: the other app test binaries (operations, project_roundtrip, wcs_rotation_*, setup_align_*...).

## Traps
- Putting whole walks on the lattice was tried and dropped ($S/t2.log): wall rides then cross by rounding, the plan drops chords, ACC-3b/2 leaves 6.4% and falls back to rings.
- Do not widen CROSSING_TOUCH: it would hide true crossings.
- The comment on `on_lattice` in zones/troch.rs ("a link lands on its lattice point") is out of date; its owner should fix it.
- 0 Crossing in unrotated fixtures says nothing about a rotated WCS.
- One `sim` run at a time per worktree (lock). The scratchpad is lost at a reboot: copy what you need.
