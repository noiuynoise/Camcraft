# acc-fixtures handover (2D Adaptive acceptance net)

Head: 39c6f4ed3 on adaptive-2d/acc-fixtures (worktree ~/git/Camcraft2/.claude/worktrees/acc-fixtures). WIP, NOT green yet.
Last green head: 03c4bf7a3 (before the review). On it: 23 checker tests pass, clippy --no-deps clean, baseline table matched
except 6 ACC-6c rows, which were then corrected and not rerun.
Findings 1-4 are written but not proven. Keep every pin ignored until the reviewer has rerun the mutants.

## Findings (files in crates/app/tests/acceptance/)
1 depth: cut.rs (deep/deepest), shown by Load in check.rs: stock over stepdown+0.01 that reaches in > 0.1 mm fails.
2 roles: check.rs links(): an untagged feed fails; leads.rs idle(): air stretch > D/2 with a corner, in a "cut", is a link.
3 pocket descents: cut.rs entry(): slope <= 1/pi, all within 2 x helix_radius of its start; bore exemption only at that Z.
4 pins: themes in adaptive_acceptance.rs now all hold PartClear/AreaLeft/Load/DescentInAir/Post; whole_pins.rs = all asks, all checks.
5 overload: cut.rs joins stretches over gaps < 2.5 mm; check.rs caps the total at 0.5% of cut (min 2.5 mm); both sides add up.
6 post: post.rs, one to one, rapids, arc sense and centre; run.rs reads G2/G3 I J. NEVER RUN on a real program.
7 MinRadius: shape.rs, circle over 0.25 mm up to the asked radius on each side, 0.02 mm chord allowance, 5% slack.
8 wall skin: stock.rs reach() grown by half a cell.
9 feeds: check.rs feeds(): descents at plunge_feed (upright arcs at the cut feed), lifts at plunge, cut or link feed.
10 fixtures: fixture.rs acc2s (leave 0.3), acc3c (2 mm all round), acc7 (curved wall and contour); NOT in the TODAY table yet.
11 direction (Fixture.climb), slanted moves in PartClear, rapid down to the cut height: check.rs, cut.rs.
Lead rule: leads.rs: sweep 85-95 deg, no cut running up to the arc, link-to-arc tangent; lead_law.rs: no wall excuse (DG).
Tests: one hand-built path per slipped mutant in review_tests.rs; real paths in mutants.rs.

## Runs
r13 (tests before the last edits): 27 passed, 5 failed; all 5 edited since: 3 expectations, 1 test path, 1 check dropped (last trap).
r14, started on the last edits, content equal to this head. Log: <scratch>/r14.log
  cargo test --locked -p camcraft-app --test adaptive_acceptance && ACC_DUMP=ACC-6c cargo test --release --locked -p camcraft-app --test adaptive_acceptance -- --include-ignored --nocapture real_paths baseline::
  FINISHED: debug 31 passed, 1 failed; so the release half (mutants, baseline) did NOT run. No run is going. The failure:
  thread 'acceptance::review_tests::a_reversed_lap_a_dive_by_rapid_and_a_slanted_rapid_are_read_right' (3088608) panicked at crates/app/tests/acceptance/lead_tests.rs:17:5: PartClear wants 'move 1': Pass("nearest centre 4.998 mm off the part (5.000 asked), move 5 at X15.00 Y10.00")
Start a run: <scratch>/go.sh <log> '<cmd>' (sim, retried on exit 98).

## Expected failures when the release half runs
- baseline: asserts rows == TODAY; acc2s, acc3c, acc7 have no rows, and the new checks will move others. Not a product change.
- the_product_has_no_field_for_these_yet: should hold; acc7 and acc3 fail first on NO_LOOP_SIDE.
- Post on ACC-6c may fail on how the real program writes rapids and arcs: read the DUMP lines, then fit nc_moves/nc_fault.

## Left, in order
1. Read r14; fix the debug tests; then mutants.rs (MUTANT| rows, SLIPS = not caught) on ACC-2 and ACC-5/5 levels.
2. Judge each new failure on today's roads: real fault or checker false alarm. Unproven limits: idle() SHARP 1.0 mm,
   AGAINST 5%, OVER 0.5%, STEEPEST, plunge feed only. Do not loosen one without a measured reason.
3. Report 1-4 to the coordinator once green; then 5-11. Commits asked one per finding; today all are in two wip commits.
4. Regenerate TODAY in baseline.rs from the ACC| rows, rerun until it passes; remove ACC_DUMP from run.rs.
5. Pin ignore texts: the P3 suffix was added by script, also on ACC-6c, whose plain pins passed on 03c4bf7a3; correct them.
6. docs/decisions/acc-adaptive-acceptance.md: add the review rules; "least turn" and "corners over 30 deg" lines are old.
7. ~/.local/share/camcraft-adaptive/acc-baseline.md is still the old table (1d612e76f); <scratch>/md.py makes it (set the log name).
8. Final clean head: clippy -D warnings (not run since 03c4bf7a3), debug tests, release --include-ignored. Files < 400 lines.

## Reviewer rerun
hook.patch and review.rs target the old internals. Changed: Probe has no method (it is on Fixture); nc_fault is in post.rs and
takes (f, path, nc); NcMove has arc; Fixture has climb, leave, rough, method; cut::Use is by shape, with no Lead.
The hand lap is conventional (climb: false), so "lap reversed" is the climb one. mutants.rs edits the path after the verifier,
so it skips Post; the hook patch still covers the verifier.

## Traps
- For arc-leads (P2): map the typed straight-lead warning in run.rs named(); map rise/lead_out/min_radius/link_feed in lower().
  TODAY rows and the_product_has_no_field... go red by design when a feature lands.
- The rough body of ACC-6 needs SetStockSourceOnly, or it counts as part (false Gouge). ACC-6 open still holds on V1.
- "Arc starts with the cutter in stock" cannot be seen at the arc: what came there cut it. DescentInAir/LinkClear own it.

## Update (head 8a1277ff7)
Done: test fixed (Z12 start); Feeds allows ramps (slope<=1/pi) at cut feed; mutants.rs judges unharmed real paths with KNOWN=[LinkClear,Feeds] (verdict must differ); ACC-5 load x1.15 dropped (limit 15.8% > peak 14.3%); TODAY regenerated (94 rows); ACC_DUMP removed.
Result: debug 32 pass; release mutants:: baseline:: pass; no SLIPS. clippy clean. Pins stay ignored (87 fail by design with --include-ignored).
Real faults: LinkClear (laps in cleared stock called cuts, 37 mm on ACC-2), Feeds (floor hops and 23.6 deg fallback ramps at cut feed 1200, 300 asked).
Not done: items 5-7 of "Left" (pin ignore texts, decision doc, acc-baseline.md).
