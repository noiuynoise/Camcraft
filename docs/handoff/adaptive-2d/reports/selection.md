# selection (S1: A1, A2, A3, DC) - handover

Head: e3e2f5bcd on adaptive-2d/selection, tree clean, nothing pushed. It contains adaptive-2d/integration 25037d7b3.
State: code complete. NOT verified as a whole: no finished final-head run exists yet. Not independently reviewed.

## Done
- A1 each pick of a 2D Adaptive has a side (Inside default), mixed sides in one op; file v98 only when used; MCP `side`, `loop_sides`, `stock_contour`.
- A2/A3 an Outside loop clears out to the setup stock and plans from the air; parts of the setup are kept and are in the stamp. Contradictions refused by name.
- DC `SetupStockAssumed`, advisory; choosing "Setup stock outline" silences it. P5 adds values to the `stock_contour` list, no format change.
- UI: Inside/Outside button per pick (flips the whole loop, one undo step), Stock contour row, side arrows in the viewport.
- Harness: `lower()` passes sides. 16 pins PASS UNDER THE OLD CHECKER only, so ignored again: acc2, acc3b_2mm, acc3b_3mm, acc4, each
  _clears, _holds_the_load, _enters_in_air, _links_run_clear. 5 `pin` baseline rows updated; the workaround rows did not move.
- Decision file: docs/decisions/adaptive-loop-side.md

## Evidence so far (log folder: <scratch>/selection/)
- r6.log, r7.log (snapshots before the commit split): all loop-side tests green: app lib 6, mcp 3, project_roundtrip 7, operations 7, ui 3.
- acc1.log: `cargo test --release --locked -p camcraft-app --test adaptive_acceptance --no-fail-fast -- --include-ignored --nocapture`.
- final1.log, 049b53f81: clippy --all-targets -D warnings clean; then stopped by the coordinator: 523 passed, 1 failed (params line law, fixed in 71d05be9d).
  example_catalog, sim and ui suites did not run there.
- After 049b53f81: 71d05be9d and 65ad2e07e move functions to new files, f48768d2c ignores pins, e3e2f5bcd adds a missing import.
  71d05be9d to 65ad2e07e do NOT compile (E0599, `Hasher` not in scope in params/digest_loops.rs). e3e2f5bcd should fix it but is NOT compiled yet.

## Final run: must be started again, on e3e2f5bcd
- final2.log (on 65ad2e07e, task b338tix2f) is void: camcraft-app did not compile. Only its sim part can count. Let it end or stop it, then rerun.
- Command form: `sim bash -c 'cargo clippy ...; cargo test --locked -p camcraft-app --no-fail-fast --lib --test <t> ...; ...'`, SIM_LOG set.
- Order: clippy lib+bins, app `--lib` and about 80 named `--test`, all of sim, ui `--lib` and 5 named tests, folder size, clippy --all-targets.
- App targets: example_catalog example_catalog_adaptive example_catalog_edge_work operations project_roundtrip mcp mcp_pick mcp_doc_drift mcp_enum_patch
  golden_cl per_op_files warned_moves adaptive_acceptance adaptive_move_roles offset_pass_start cut_recipe contour_dxf_sketch area_chains area_controls
  area_open setup_stock_source stock_stamp pocket_pass_start conformance generate_staged refusal_location, plus every file of
  `grep -ln 'Adaptive2D\|selection_account\|set_operation_geometry\|SetOperationGeometry' crates/app/tests/*.rs`
- UI tests: --lib --test operations --test boundary --test boundary_picks --test contour_dxf_sketch --test edge_loop_pick
- The run is good only if the log ends with `== end r=0` and its first line names e3e2f5bcd. Count FAILED lines, not the exit code alone.

## Left, in order
1. Run the final run above. For each failure, compare with reports/base-failures.md; its app part was not measured yet, so do not assume "base".
2. Old output unchanged: only the example_catalog* and golden_cl results prove it. Not shown yet.
3. Independent review of the branch.
4. After checker findings 1-4 are merged: run the 16 pins again, then un-ignore what passes.
5. At integration (coordinator): SetupStockAssumed index 33 -> 42 in ui issues_card/check_class.rs, and its fold key 236 in ui warning_fold.rs.
6. The camcraft-mcp skill needs `side` on 2D Adaptive picks, `loop_sides`, `stock_contour`, `setup_stock_assumed` (process file, not edited).

## Known failures (ignored pins in crates/app/tests/operations/adaptive_loop_side.rs)
- No solid part cut round from the air posts today. Square: 1 FeedLinkInStock (move 15752). Hexagon: 4 Crossing + 30 FeedLinkInStock.
  The old whole-part route on the hexagon has the same kinds (4 + 28 at two levels). Owners: crossings, p3-verify.
- Ring, bore Inside + rim Outside: "no plan from the air: the plan left 9.2% of the reachable stock" (the bore's share), then
  "a trochoid needs one connected area (2 pieces) - Offset rings cut this pocket instead". The region is exact, so P4b. The rings leave 7.8 mm2, all in the
  4 stock corners that the note names.

## Traps
- `plate` with a bore gives each rim edge twice under one chain id: dedupe picks. One pick with both sides is now refused by the command.
- `posting::verification_gate` is empty even when warnings hold the post: test with `posting::post_setup_unwritten`.
- A face normal's sense is not stated: pick test faces by height.
- A polygon rim is several open runs; all need one side. `operation::loop_mates` gives them.
- All app test binaries together take 73 GB: name targets. The loop-side operations tests take about 220 s in debug.
- crates/app/src/operation/params/digest.rs is at exactly 400 lines, and a test holds that limit.
