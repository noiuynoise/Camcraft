# steer-crossings: report (branch m/adaptive-2/steer-no-crossing)

Head: see the last commit that touches this file. Code is in `steer/` only. Merged in: m/adaptive-2/wire-steered (loop spans).

## Cause
Three ways made the steered cut walks cross (verify law (a)):
1. A start stands about 0.75 mm behind the last track (front iso r+0.75). On its way in, a pass crosses that track and often grazes film left along it.
2. Edge riding. Two walks follow one legal edge within microns of each other, and smoothing weaves them across each other.
3. Loops. Loop k+1 starts on loop k's edge run, so consecutive trochoid arcs meet there, before the bite (chords 0-1, load 0.006-0.03).

## Fix
- `barrier.rs` (new): the kept cut spans and the pass's own earlier chords, read with `guard::crosses` (the same predicate as the verifier). Steering (`path.rs`) turns away from them once the pass cuts, which is after `ON_RUN` = 5 fresh biting steps.
- Passes (`plan.rs`):
  - The cut begins at **X**, where the last crossing chord meets the track it crosses, 1e-7 mm past it. X is on the planned chord, not on the posted (arc-fitted) one. The posted crossing pairs are 0 in all 16 cases, but the margin is now 1e-7 mm where a15ef89e1 had a whole chord. Re-check this if the way links are posted changes.
  - The head (start to X) is carried by the link as extra floor legs. Its ramp lands at X, on the crossed track's centre in cleared floor.
  - The head must be clear the way a floor link is (r - film), and must not cross itself. Otherwise the start is barren.
  - A point just after X that would read under the minimum radius is dropped.
  - Smoothing keeps the most rounds that cross nothing.
- Loops: a pre-bite crossing of at most 2 chords (0.4 mm) moves into the lifted back span. A larger one refuses the loops of that lane. Only cut spans are re-walked and kept as barrier.
- Pin: `cross_tests::steered_walks_never_cross` plans ACC-2, S, T and Q at r0 and r2 and asserts that `guard::crossing_pairs` is empty. It passes.

## Before / now (release; left %, passes, worst load, cut / link mm, plan s)
| plan | before | now |
|---|---|---|
| ACC-2 r0 | .038, 16, .153, 3624/375, 15.6 | .041, 20, .153, 3618/478, 15.5 |
| S r0 | .003, 8, .153, 2627/88, 7.5 | .005, 10, .153, 2627/387, 8.3 |
| T r0 | .036, 18, .153, 2932/43, 10.2 | .051, 22, .153, 2922/636, 18.7 |
| Q r0 | .047, 20, .151, 1492/151, 18.9 | .053, 16, .152, 1439/234, 21.2 |
| ACC-2 r2 | .050, 18, .153, 3618/379, 13.4 | .045, 24, .153, 3619/623, 13.6 |
| S r2 | .003, 12, .152, 2630/187, 8.5 | .005, 12, .152, 2632/198, 8.5 |
| T r2 | .039, 18, .153, 2926/84, 9.8 | .054, 29, .153, 2930/702, 13.4 |
| Q r2 | 91.42, 24, .151, 167/518, 3.5 | 91.45, 23, .151, 159/471, 3.1 |

Over links (r0/r2): before ACC-2 4/5, S 1/2, T 0/0, Q 0/2; now ACC-2 5/7, S 5/2, T 9/7, Q 1/1. Link mm grew most on T (43 -> 636 at r0) and S r0 (88 -> 387).

## mapped_counts (MAPPED_ENTRY=helix, 16 cases)
| | before | now |
|---|---|---|
| Crossing | ACC-2 187/163, S 92/57, T 217/220, Q 4155/1442 (L1, r0/r2) | 0 in all 16 |
| FeedLinkInStock (V1) | 0 | 0 in all 16 |

The previous head a15ef89e1 cut from after the crossing chord. It left T r0 at 12.8 % (the head self-cross ban) and V1 at 1 on ACC-2 r2 and S r0, where the ramp landed in the cut start. Starting the cut at X fixes both.

## Tests (`cargo test --release --locked -p camcraft-motion --lib -- adaptive::steer`)
13 passed, 2 failed. The cross pin, fine_tests, radius_tests and the other gate3 tests pass.
- `plan_tests::laps_of_a_c_turn_back_at_the_floor`: asserts at most 3 over links on T r0, and it gets 9. Ending a pass early plus a link (the brief's preference) adds over links.
- `gate3_tests::t_round_trips_with_its_hole_and_is_cleared`: T r0 left 0.051 % (< 0.1, passes), but 1 island of 0.53 mm2 where 0 is asserted. The same island (0.5288 mm2) is on both X builds, with and without the radius trim, so it comes from the X-split. a15ef89e1 failed this test on left % instead. Not traced further.

Both are decisions for the parent: loosen neither test here.
