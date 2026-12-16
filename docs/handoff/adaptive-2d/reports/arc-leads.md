# arc-leads (P2, A6, A7, DD to DG): HAND-OVER 2, 2026-12-14
Branch adaptive-2d/arc-leads (local), worktree ~/git/Camcraft2/.claude/worktrees/arc-leads. Base 921e0ad53 + 2 commits. No run left over.
USER, final: leads may NOT cross a later pass. The crossing rule (verifier and planner) was not changed.

## Commits
1. "the vertical arc of a lead-out keeps the cutting feed": role Descent{in_air} (Z_ARC in move_role.rs) instead of AwayLink/FloorLink. So the link feed leaves it alone, and V3 reads it. Its test and four other pocket_leads tests passed, in a run of the whole tree (commits 1 and 2 together), not of this commit alone.
2. WIP, NOT proven:
   - leads_fit.rs Floor: raster + Swept + paths. Vertical arcs are read on exact areas (Floor::clear). Shop.swept was EMPTY before, so p3-film's LinkLaw::exact would have refused every led link: keep this when merging. Use Swept::link_clear there instead of Floor::clear.
   - place(): the cut-back is now the least that fits (halving to 0.1 um), is also tried for Cross misses, and tries the curve's tangent (curve_end) after the last chord.
   - tests: kink read by role; verifier findings counted per kind and role, on the area plus the air past the stock (the old context gave false Gouge findings).
   - app/tests/adaptive_lead_settings.rs: warning over MCP, file round trip, no keys without leads. NEVER RUN.
Compile check of both crates' tests: see the last line of this file.

## Causes
- 71.6 deg kink (FACT): not a vertical arc. It is the plain 3:1 ramp (FloorLink) that stands in where no return with the vertical arc fits; C, r_in 3. The old test took any sloped neighbour for an arc. Notes name all of them: 26 on two levels, 13 a level. Why none fits (FACT, 435 of 450 tries): the arc's run is legal and clear, but the return crosses an earlier return at every lift.
- FeedLinkInStock on A (FACT): all findings are level Lead arcs that cut (30 climb, 0 conventional). V1 of this tree forbids a cutting lead; p3-verify (fdb55de8f, lead_load) allows it within the load. This branch alone would hold the post. No link, vertical arc or Gouge finding is new in the 9 of 12 cases read; C/conventional/skin and both F/conventional not read. C has FloorLinks in stock also WITHOUT leads (20, with leads 8): p3-film's subject.
- Wall misses without R (FACT): the 0.1 mm cut-back step left a film 17 to 29 um thick at the wall, over the 10 um that covered() allows. Halving is meant to fix it: not measured.
- Wall misses with R = 2, still there (FACT, g1.log):
  - E5 walk 3, H5 walk 19, A walk 63, C walk 42: the arc fits after the cut-back, but the piece cut off leaves stock nothing else cuts (half width between 5 and 8.4 um, limit 5 um; H5 up to 18 um).
  - A walk 58 and C walk 39 (the same corner): the pass ends exactly on the wall; nothing fits in 2 mm. GUESS: at the end the arc's hull (SAG 2 um) pokes out of the wall, further back it crosses a later pass.
  - Q walk 18 lead-in: its first chord is 1 um long (60.200145 to 60.200146), so its direction is rounding noise (FACT: the chord; GUESS: the cause).
- So DG does not hold yet: 7 wall misses at R 2 on the six shapes run (A, C, S, Q, E5, H5).
- Cross misses with R = 2 on A, C, S, Q, E5, H5: 0 left in that run (13 before on 7 shapes). S 3, 5, 7, 9, 11, 12 and Q 16, H5 7 now fit by the cut-back, with no exemption. T, ACC-3b/2, E not run. This run had no check of the load or of stock left.
- Split corner sweep (0.040 mm gap, 2.3 deg): NOT looked for; no file or line.
- "Own walk at the join" false alarm (E 7, Q 18, H5 7): not confirmed. own.1.crosses_any in Shop::crossing is the place.

## Did not work / traps
- SLOW: the six-shape probe took 1967 s; pocket_leads tests were stopped after 23 min (427 s for the whole filter before). GUESS: exact areas in the halving and per return, plus my prints. Measure first.
- Trimming further back never helped A 58, C 39.

## Next three steps
1. Rebase the two commits on the merged base; replace Floor::clear by the exact link proof; time it; run pocket_leads tests and adaptive_lead_settings.
2. Wall misses: ignore chords under 0.01 mm for a direction; drop the hull's 2 um where the arc only touches the wall; then E5 3, H5 19, A 63, C 42 (leftover film). Then the fit at R 1 and 2 on all shapes, with load and stock left.
3. Vertical arcs lost to crossing returns (C): try another lift order or route. Find the split sweep. Then: returns over the plane (at 921e0ad53, R 2: H 6, H5 3, else 0; no time or law check yet), the sheet, clippy, guide. Q 16 proposal: keep the cut-back, no planner change.

Diagnosis versions of the files: <scratchpad>/arc-leads/diag2; logs f1.log, g1.log; run.sh, tab.py, roads.py, sheet.py beside them.
Compile check (h1.log, head 345526ff4, motion and app with --tests): [sim] exit=0 time=100s, errors: 0.
