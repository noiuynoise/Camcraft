# p3-verify: NOT finished

Branch `adaptive-2d/p3-verify`, head `470de1300`, tree clean. Only `43633331b` (V3) is tested. `fdb55de8f` and `470de1300` are wip: never compiled in this form.

## Done and tested: V3 (43633331b)
reach_laws 182 passed; adaptive_air_verify 7 passed, 1 ignored; adaptive_move_roles 1 passed; motion lib `move_role air_entry pocket_air descent` 28 passed (release). No clippy.

## Written, not tested in this form (wip)
- Parts 2-3 (F27-F30, D10): posted_level, cut_notes, warnings, UI lines. An EARLIER version compiled (cargo check sim/app/ui --lib) and passed 6 motion + 2 sim unit tests. Since then posted_level was rewritten to read every level that differs. UI and app tests never run.
- V1 film: zone links proved on the exact swept stock; shared LINK_SIDE_FILM 0.0175 mm.
- V1 leads (DD1, DD2): `lead_entry`, `VerifyContext::lead_load`, `LeadOverLoad`.
- DD6: tests only for V1, V2, V3; no law change.
- Roles: `MoveRoleMissing` (blocks, where roles are owed = 2D Adaptive), `fixture_route::splice` keeps roles, `CutTooDeep` (advisory).

## V1 film
Cause: the planner proves links on 0.083 mm cells with a 0.05 mm graze, and never checks the climb. The stock is real.
Before the fix, V1 findings: ACC-2 112, ACC-3b/2 60, ACC-3b/3 64, ACC-4 100, ACC-5 156 (motion only, 4 levels of 2.5 mm); C 40, H5 52, N 48, R 36, Rt 20. Worst film seen 0.141 mm (hex@0.30). A, B: 0.
AFTER: no numbers yet.
Log: `~/.local/share/camcraft-adaptive/p3-scratch/films-before.log` (D, Et, Pt, Q5t missing: run stopped; an earlier trace had 0 V1 blocks on them).

## Open, in order
1. Get the batch green (command in the hand-back). Expect compile or test failures.
2. `trace_films` after the fix; check that no plan is now refused or leaves runs standing.
3. Clamp role loss: seen in the code, NOT reproduced. Test in `app/tests/fixture_route.rs`; probe `p3-scratch/clamp.rs` (goes beside review.rs in the acceptance harness; run on 43633331b and on the head).
4. Reviewer's mutants (stripped, relabelled, one role, dropped levels): not run.
5. Example catalog and all zone fixtures for new blocks: not run. UI/app suites, clippy: not run.
6. `zone_laws_tests.rs` is still a trace: turn it into real tests.
7. p3-v3-air-descent.md points to a measured note on the #1950 air plan that is not written.
8. Squash the wip commits into the three planned ones.
Crossings: not traced here (other worker).
