# troch-lanes (bug 1) - handover, UNFINISHED
Branch adaptive-2d/troch-lanes, head 57b6ce631 (WIP: not compiled, not tested). Last tested head: bea8407f5 (ad849a78d adds plot captions only).
S=<scratch>/troch-lanes (lost on reboot)

## Changed and why (details: docs/decisions/6102-troch-lanes.md)
- zones/troch.rs, troch/shape.rs: loops placed and posted one by one, each at its own advance (one bad loop used to shrink all to "takes no loops"); no loop in the air; a note on every early return; max 4000 loops a lane.
- zones/plan.rs (small): a neck's lane goes before all passes, from the air. zones/clear.rs: fillet no wider than the lane's slot; part moved to clear/approach.rs.
- zones/post.rs: runs split off by a crossing that read no stock are not posted (Spiral too: S, Q lost their empty passes).
- A band open to the air along its side takes no lane (so Mt plans as M; its former 309-loop lane is gone).
- New tests air_zones_lanes_tests.rs. Un-ignored pins: Qt Rt E5t P5t Q5t S. Mt Et Pt stay ignored with their reason.
- 57b6ce631 (WIP): to_mouth() ends a lane where its channel's walls fall back.

## Measured on bea8407f5 (release, % left, passes, before -> after)
Qt 94.17, 28 -> 0.00, 2 | Q5t 0.00, 291 -> 0.00, 3 | P5t 0.00, 104 -> 0.00, 51 | E5t 0.23, 82 -> 0.23, 41 | Rt 0.00, 109 -> 0.02, 1 | Mt 19.63 -> 10.02 (= M).
Et was refused, now plans but leaves 70.93% (the rest gate refuses it; cause not traced). Pt still refused, by name (156 link misses).
The other 24 fixtures: the same figures as before, except S and Q (fewer passes). No fixture plans slower except small noise; unsafe_plan passed on all planned fixtures.
Sheet: ~/.local/share/camcraft-adaptive/sheets/troch-lanes.html (bea8407f5, I looked at pages 5, 6 and zoom 2). Table: $S/notes.txt.

## Tests on bea8407f5 (full camcraft-motion, debug, $S/final.log): 6 failed
- 5 fail on base 1722dc1c1 too ($S/base6.log): 2 in holes, 3 in machining3d pocket3d_troch. See reports/base-failures.md.
- 1 is mine: a_narrow_mouth_is_opened_by_loops_then_the_bay (passes on base).
- Clippy -p camcraft-motion --all-targets -D warnings: stops in crates/cl/src/cl/role.rs:36 (in the base). With --no-deps: passes on ad849a78d.

## a_narrow_mouth_is_opened_by_loops_then_the_bay
- Reads 95.5 deg; the test allows 90 + 5. Move 855, (23.615,0.979)->(22.965,0.979): the straight wall run into the lane's LAST loop.
- The bay starts at x=24, so this loop is 1 mm past the neck. My reading (not proved): the front half of the tool is buried and its rim grazes uncut bay stock where the neck had its wall.
- 57b6ce631 is the fix to try: stop the lane at the mouth. Do not widen ENGAGE_TOL. If it still fails, look at a smaller last advance.

## Left, in order
1. Base app run (for crossings and narrow-band). Log $S/baseapp.log, script $S/qapp.sh, run from the clean clone $S/base/troch-lanes (detached at 1722dc1c1):
   `sim cargo test --locked --no-fail-fast -p camcraft-app --test adaptive_pinch --test adaptive_trochoid --test adaptive_zero_margin_island --test blind_slot --test carried_stock_entry --test open_band --test operations --test pocket3d_trochoid --test predrilled_entry --test thread_mill_rim`
   It was running at handover. Add per test yes/no + first panic line to reports/base-failures.md.
2. Queued run of the WIP code (plus the trace print): log $S/tr2.log. Read it: the mouth test, zones::troch, air_zones_lanes, air_zones_pins.
3. All 33 fixtures again: `bash $S/runall.sh m1 ""` (prints the table against target/zp/before). E5t, P5t, Et, Pt can move. Update the figures in the decision file and the sheet; add the mouth rule to the decision file and a test for it.
4. Full camcraft-motion tests and clippy --no-deps on the final clean head. The same app binaries on this branch, compared with base: app tests were NEVER run on this branch.
5. Independent review.

## Traps
- sim snapshots the worktree when it is called, then may wait for the lock or a slot (log shows only its first line). It force-updates refs/wt/<name>.
- Exit 98 = RAM disk over 80%: $S/retry.sh <log> <cmd> tries each minute. "[sim] exit=0" on bash -c runs is not the test status.
- $S/trace.patch prints the moves over 91 deg in the mouth test (debug only, never commit).
- Plot sheets say "debug build" beside the plan time; my runs were release.
- Rt is now one lane: air is 1.27 x its cut (budget 1.5 x).
