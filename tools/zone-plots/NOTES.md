> Written at 6905393b2 from the scratch run in `/tmp/plots2d`; the paths below that name `/tmp/plots2d` or `scratch.patch` are that run's. The fixtures and dump are now in `adaptive/air_zones_fixtures.rs`, `air_zones_dump.rs` (`dump_sheet_plans`) and `air_zones_pins.rs`.

# 2D Adaptive zone plan: 2D layer (XY cutting paths), head 6905393b2

All fixtures are synthetic; the user's part is not used. Nothing is committed, and the worktree is clean
(see "How it was made").

## Files

| File | What |
|---|---|
| `sheet1.png` .. `sheet6.png` | 33 panels, 6 per page, 3000 x 2300 px. Under each panel: notes, stats and refusals |
| `sheet_zoom1.png` | 6 zoom crops: G corner, S boss wall, C links, H5 links, E5 neck, A slot corner |
| `sheet_zoom2.png` | 6 zoom crops: the lanes of E5t and Mt, the Q5t mouth, the P5t neck, and S and A again with the uncut cells enlarged |
| `sheet.json` | the merged dump |
| `scan.txt` | the automatic suspect scan (`scan.py`) |
| `render_sheet.py`, `scan.py`, `merge.py` | renderer (matplotlib), scanner (shapely), merge |
| `scratch.patch` | the scratch Rust used for the dump; it is no longer in the tree |

## Legend

- Stock contour: grey dashed.
- Stock to keep (the part): light grey with a dark outline.
- Stock to remove: tan.
- Air: white.
- Unreachable: pink, cross-hatched.
- Cells left uncut by the replay: green.
- Zone outlines:
  - Spiral zones: brown dashed (mostly hidden under the tan).
  - Trochoidal zones: pink tint.
- Edges:
  - Wall: thick purple.
  - Open: thick green, dashed.
  - Bridge: black, dotted.
- Passes:
  - Spiral or clearing pass: blue.
  - Clearing pass inside a trochoidal (neck) zone: orange.
  - Trochoidal lane loop: magenta.
  - Each pass is solid where it cuts (load above the 0.005 ae/D bite) and dotted, in the same hue, where it cuts nothing.
- Floor links: thin green, dashed (XY only; their Z belongs to the 3D layer). A red leg is a link leg whose
  raster reading is above the bite (see suspect 6: almost all of them are not real).
- Air descent: a star, with the helix circle and the tool disc to scale.
- Max load: a black X.

## Setup

- Tool D 10. Default load `DEFAULT_OPTIMAL_LOAD` = 0.146.
- E5, H5 and P5 run at load 0.5, and E5t, P5t and Q5t also run at 0.5.
- Spiral method (`loops: None`) unless the id ends in `t`. The `t` ids use the Trochoidal method
  (`loops: Some(width: None)`). Only the Trochoidal method makes lane loops (`zones/troch.rs:119`).
- Each panel calls `air_zones()` directly. The panel also shows what the caller `pocket_air_seat.rs:127-144`
  would do with the result: it refuses a crossing, a hop, a load over the limit, or more than 2% left. The
  travel-budget gate is not evaluated.
- Walk kind comes from a scratch tag around `shop.lanes` and `shop.clear` in `zones/plan.rs`.
- Link legs were replayed on a copy of the plan's raster stock, before each pass:
  - Self-check: the replayed cut and air lengths equal `z.travel` (C: 912.71 mm and 912.71 mm).
  - Cross-check: shapely, on the leg disc ∩ (remove − unreach − earlier passes grown by R).

## Fixtures

| id | shape | result |
|---|---|---|
| A-G | the prototype's fixtures, at the default load (the tests pin them at 0.5) | A-D and G plan and pass. E is refused: "cannot reach spiral zone 3", the pinned refusal at the default load. F is refused: "no room for a descent" |
| H | L part against two stock edges | plans, leaves 75.5%: the caller refuses |
| I | T part from the +Y edge | 55.4%: refused |
| J | two islands, 6 mm gap | refused by the router-miss cap (256 misses) |
| K | two islands, 14 mm gap | refused by the router-miss cap (257 misses) |
| L | part overhanging +X | 67.9%: refused |
| M | ring, 4 mm at +X and 13 mm elsewhere | 10.0%: refused |
| N | 72-gon D-bar, the loopdiag pin | refused: "the zone geometry failed: invalid geometry: loop crosses itself" (reproduces DIAGNOSIS.md section 4) |
| O | round boss, 96-gon r 15 | refused by the router-miss cap (121 misses, 9 landed) |
| P | channel 30 / 14 / 30 wide, open at -X | refused: "cannot reach spiral zone 3 (0.0 mm open)" |
| Q | 14 wide channel, 120 mm long, open at both ends | 94.2%: refused |
| R | 40 wide slot open at +Y and -Y | refused by the router-miss cap (257 misses, 40 landed) **after 1371 s** (suspect 15) |
| S | concave (U) stock round a boss | plans, passes the caller gates (1.01% left) |
| T | diamond touching the +X edge at a point | 50.9%: refused |
| U | 96-gon D-bar, open all round | 10.3%: refused |
| E5 | E at load 0.5 | passes |
| H5 | H at load 0.5 | passes, 0% left |
| P5 | P at load 0.5 | passes |
| Et, Pt | E and P, Trochoidal method | refused like E and P |
| Qt | Q, Trochoidal method | 94.2%: refused. Dumped by an earlier scratch binary, so it has no neck tint and no travel self-check: "neck passes 0" there, against Q's 2 |
| Mt | M, Trochoidal method | 19.6%: refused (worse than M's 10.0%) |
| Rt | R, Trochoidal method | router-miss cap after 1335 s |
| Jt | J, Trochoidal method | router-miss cap |
| E5t | E5, Trochoidal method | passes |
| P5t | P5, Trochoidal method | passes |
| Q5t | Q at 0.5, Trochoidal method | passes, 0% left, 291 passes |

## Suspects (one line each, with the panel id; nothing fixed)

### A. Mostly in plans that pass every caller gate (these would ship)

A panel marked (refused) is listed only for the same pattern; its plan is refused anyway.


1. **S**: a strip about 2 x 18 mm along the boss's -X wall (x -17..-15, y -18..0) is left uncut. The plan
   notes "11 runs no floor link reaches are left standing", but the total is 1.01%, under the 2% gate.
   See the zoom crop.
2. **S**: 4 passes cut nothing at all: walks 3, 4, 6 and 7, of 2.0, 13.5, 7.2 and 16.1 mm, for example
   (-27.0, 18.9) to (-16.6, 13.4). They are loops through cleared air. Walk 2 also has a 43 mm run that cuts
   nothing, ending at (-9.9, 24.0).
3. **H5**: walk 27 (2.9 mm at y -10.0, x -6.4..-3.5) cuts nothing. **E5t**: walk 3, the lane's first
   "loop" (9.4 mm at x 41..42), is entirely in the air past the stock. **Q/Qt** (refused): walk 14 is a 0.2
   mm pass that cuts nothing.
4. **A, B, D** (and C): reachable crescents are left uncut at the back corners of the slot, between the
   unreachable fillet and the passes' rounded corners: about 10 mm² in each fixture (0.73% for A and B,
   1.84% for D). The passes start their corner arc about 2 mm before the reach corner (zoom A).
5. **G, S, U (refused), M (refused)** (ring passes round an open stock outline): every ring turns each stock corner on an arc
   that cuts nothing. The cut runs stop on the corner diagonal, so a tan wedge with no cutting line shows at
   each corner (zoom G). This is probably harmless, since the corner was taken by the neighbouring runs, but
   it is an odd transition: the air share is 15% in G and 22% in S, and much of it is in these arcs.
6. **C, S, H5, E5, P5, M (refused), E5t, P5t**: some link legs read above the bite on the plan's own raster
   stock, and exact geometry disagrees. **The cause is untraced.** The legs sit at z 0.3-0.6 over the floor.

   | panel | raster (planner's stock model) | shapely (leg disc ∩ remove − unreach − earlier passes grown by R) |
   |---|---|---|
   | C | 11 of 40 links, 126 mm of legs, max ae/D 0.022 (a 10.5 mm leg at (38.1, 13.9) to (34.2, 23.6)) | 3 links, 0.31 mm² in total |
   | S | 3 links, 15 mm, max 0.043 | 1 link, 0.14 mm² |
   | H5 | 4 links, 29 mm, max 0.022 | 1 link, 0.15 mm² |
   | E5 / E5t | 3 links, 6.2 mm, max 0.030 (across the neck mouth at x 24.8) | none (< 0.05 mm² each) |
   | P5 / P5t | 2 links, 8.1 mm, max 0.030 | none |
   | M | 1 link, 1.1 mm, max 0.027 | none |

   A reading of 0.022 ae/D over 10 mm is about 2 mm² of engagement, far above what shapely finds.
   - The raster replay is faithful to the plan: its cut and air lengths equal `z.travel`.
   - So either the raster sees material that the exact discs do not (a rim or cell effect along the
     standing front), or the shapely model misses residue. Nothing I ran decides which.
7. **Q/Qt** (refused): one link leg of 0.18 mm at (60.2, 0.3) to (60.1, 0.1), z 0.4 to 0.6, reads 13.4% of D, and
   shapely confirms 0.07 mm². It is a tiny real nick at the channel mouth (this plan is refused for 94% left
   anyway).
8. **Q5t, E5, P5, E5t, P5t (neck zones)**: the "trochoidal" zone is cleared by stacks of short separate
   cross-passes, each with its own floor link, not by lane loops:
   - Q5t: 287 neck passes with a median length of 7.6 mm, 1239 mm of links against 1638 mm cut.
   - E5: 32 passes, median 5.5 mm.

   It is legal and passes the gates, but there is one link per 6-8 mm of cut.

### B. The trochoidal lane (Trochoidal method)

9. **Qt, Q5t, P5t**: the lane never starts: "a lane of 122.8 mm takes no loops: they read 70.4-71.7% of D
   at (59.7, 1.98) [P5t (-8.4, -1.98)] at a 0.06-0.07 mm advance". The first loop reads about 71% of D even
   at an almost zero advance, at the band edge (y ±1.98). *Hypothesis, not traced:* the loop itself, not its
   advance, engages uncut material, because the lane start is not in cleared space or the loop's back arc
   runs into the standing channel.
10. **Mt, E5t**: the lanes stop after 2-3 loops ("the lane ends at loop 3/4: a posted pass crosses").
    Across all 9 Trochoidal panels the sheet shows only 2 lane walks.
    - In `sheet_zoom2.png` both lanes' loops lie in the air past the stock edge (E5t x 40-42, Mt x 39.5-41).
      They cut almost nothing (dotted), and the lane ends before it reaches material.
    - So no fixture shows a trochoidal lane actually cutting a channel.
    - **Mt leaves more than M** (19.6% vs 10.0%).

### C. Plans the planner or the caller refuses (safe; the feature does not engage)

11. **H, I, L, T, U, M, Q** (and Mt, Qt): the same failure each time. The spiral rings cut in from the open
    stock edge, and once the front meets the part the rest splits into runs that no floor link reaches.
    The plan notes "5 runs no floor link reaches are left standing" (1 for Q) and leaves 10-94%. The caller's
    rest gate refuses each one visibly.
    - **H** plans with 0% left at load 0.5 (H5), but leaves 75.5% at the default load.
    - **G** works (small boss, wide ring). **U** (the same open-all-round layout with a D-bar) leaves 10.3%.
12. **J, K, O, Jt** (and R, Rt, suspect 15): refused by the router-miss cap ("found no route through the cleared floor 256/257/121
    times"). Debug-build planning time before the refusal: J 264 s, K 247 s, O 134 s.
13. **N**: "the zone geometry failed: invalid geometry: loop crosses itself", from `Map::new`. This is the
    loopdiag pin.
14. **E, P, Et, Pt** (default load): "cannot reach spiral zone 3 from cleared space". The neck zone (12 or
    14 wide) is cleared, but the bay behind it shows 1.3 mm (E) and 0.0 mm (P) of open side. At load 0.5
    both plan (E5, P5). E is the known pinned refusal.
15. **R, Rt** (a plain 40 wide slot through the stock, open at +Y and -Y, the simplest open pocket): the
    plan is refused by the router-miss cap ("found no route through the cleared floor 257 times (40
    landed)"), but only after **1371 s (R) and 1335 s (Rt)** in the debug build. That is 5x J's time. The
    cap exists to stop such long plans (#6102), yet the plan still runs about 23 minutes before it refuses.
    No release-build timing was taken. Also suspicious: a straight through-slot, open on two sides,
    cannot be linked at all.

### D. Not suspects (checked)

- No pass or link comes closer than R to the keep. The minimum keep distance is 5.002 everywhere, and
  shapely finds 0 mm of path within R of the keep.
- No walk leaves the legal centres (off-legal 0).
- No crossings and no hops in any plan.
- The max load stays at or under the limit (0.154 at the default load, 0.525 at load 0.5).
- G pass 0 and U pass 0 have a 33 mm run that cuts nothing: the lead-in from the air descent.
- M has two such runs:
  - pass 0: 22 mm, its lead-in;
  - pass 1: 47 mm, ending at (36.0, -22.3), in the air just outside the +X stock edge, where the 4 mm ring
    is too narrow for the tool. That is air travel at feed, not a cut problem.

## How it was made

- `crates/motion/src/machining2d/adaptive/zz_sheet_scratch.rs`, an `#[ignore]` test, with these scratch
  edits:
  - its `mod` line in `adaptive/mod.rs`;
  - a `__TAG` note in `zones/plan.rs` (the notes are filtered out of the panels).
- Each fixture ran in its own process (`SHEET_ONLY`, `SHEET_JSON`), in the debug test binary.
- `scratch.patch` holds all three.
- After the run they were reverted and deleted, and `git status` is clean.
