# 2D Adaptive: handoff (2026-12-14)

Start here. This replaces `docs/handoff/adaptive-rework.md` for the 2D work.

## In one paragraph
The old zone planner draws each pass as a copy of the stock edge and thins the WHOLE pass when one spot overloads, so passes
close up near the part. The user rejected that and gave a new concept: steer the cutter step by step on a stock grid, with a
separate link planner. Work on everything else stopped. A prototype of the new planner is on `adaptive-2d/steer`: measuring
the overlap works, and single passes into a wall look right (see "Prototype"). Links, whole shapes and the comparison with
the old planner are not built yet.

## The new concept (user, verbatim, approved)
> new planner concept: the stock is laid out on a grid (decided by cut tolerance parameter). There are 2 components to this
> algorithm: the link planner and the path planner. The path planner takes the stock and cutter at a point in time and finds
> the direction the cutter should move in to cut with a stepover up to the cut maximum. the stepover is measured as the overlap
> on the endmill perpendicular to the direction of cut. The endmill them moves one step and the planner repeats. The planner
> also must respect keep zones, but may move out into air zones. When the planner eventually runs out of cut, it falls back to
> the link planner to decide where the next cut should start and the linking strategy (linear XY moves only for the first
> prototype. If the path is obstructed make it a safe Z move) The link planner finds corner and sliver features where the cut
> should start, and if it cannot find those external features it should fall back into a helix or plunge depending on the
> operation parameters

Approved with: "yes, build the prototype with the minimum radius included" and "build in this repo on a branch".

Design choices by the orchestrator, told to the user: turn toward the stock until the overlap reaches the target (solve for
the heading, never scan for the most overlap); never over the maximum, never under the minimum radius, else back up and end
the pass; the grid holds stock only and the part stays exact geometry; smooth the path and check it again; arc leads later.

## What the user wants (binding; details in `decisions.md`)
- Full width in the middle of a pass, narrower only at its start and end. Not necessarily uniform, always under the maximum.
- Spiral passes first, loops only where those cannot clear, then repeat.
- A link goes straight and low where that is clear. Where stock is in the way: lift to clearance, straight over, down. Going
  round at low height is only an option.
- Pick inside or outside loops and flip each. Outside clears to the stock, with entry through air.
- Rest machining from a stock contour the user SELECTS. It is trusted, not checked against simulation.
- A minimum cutting radius is never broken; leftover stock is then expected and named.
- Arc lead-in and lead-out in two parts: the Z arc ends clear of stock, then an XY arc engages. Leads may cross earlier
  passes, never later ones.
- The user is the human tester. They judge toolpaths by eye, so show before and after in a viewer.

## Branches
Everything below sits on `main` 43f308eac. Nothing is independently reviewed. Nothing is ready to cut with.

| Branch | State |
|---|---|
| `adaptive-2d/steer` | RESUME HERE. New planner prototype, module `crates/motion/src/machining2d/adaptive/steer/`, plus this folder. From dcd79dd90 |
| `adaptive-2d/p3-film` | Old planner with all finished pieces merged: base fixes, crossings, loop selection and flip, narrow bands, trochoidal lanes, minimum radius and link feed, acceptance fixtures, descent law V3, proved links. Head e726772f8 is WIP (lift to clearance when blocked): NOT compiled, NOT tested. Last built head: dcd79dd90 |
| `adaptive-2d/merge-radius` | One commit not in p3-film: first turn of a ring blend holds the minimum radius. Acceptance triage unfinished |
| `adaptive-2d/stock-contour` | Picking a stock contour: model, UI, MCP, file format, safety tests. Needed by the new planner too. Last test run was cut off |
| `adaptive-2d/arc-leads` | Arc lead-in and lead-out, unfinished: 7 wall misses at 2 mm. Use for its lessons and settings code |
| `adaptive-2d/blend` | WIP. Passes, then loops, repeat, on the old planner. Likely replaced by steer |
| `adaptive-2d/corner-pass` | WIP. Light passes into sharp corners, old planner. Likely replaced by steer |
| `adaptive-2d/varstep` | WIP, failed. Easing overloaded spots on the old planner: passes came out wavy. Do not continue |
| `adaptive-2d/p3-verify` | Older form of the link proof; 4 commits not in p3-film. For reference |

All other `adaptive-2d/*` branches are fully contained in p3-film.

## Prototype: where it stands
Read `steer-state.md` (written by the agent that built it) for the module list and commands.
- Gate 1, overlap measure: PASSED. A grid of 0.01 to 0.02 mm for a 10 mm tool reads within -0.14 to +0.32 % of the diameter.
  0.08 mm is too coarse: full step is 14.64 %, the limit 15.38 %.
- The user's overlap is stricter than the old load reading for stock met head-on (0.3 mm film: 19.9 % against 7.5 %). The old
  reading is up to 0.4 % high on its own grid.
- Gate 2, 12 passes into a wall at 90, 45 and 10 degrees (turn radius 0.5 and 2 mm): PARTLY met. Plot `tools/steer/g2_fronts.png`.
  Worst overlap 15.2 % (limit 15.38), even spacing, full width in the middle. NOT met: at the 90 degree wall the front bends up into
  a fillet of leftover stock that grows, 38 to 40 mm2 after 12 passes and about 83 mm2 after 45, more slowly each time. The builder's
  formula says it levels off near 191 mm2 (18 mm high); no run shows that yet. An earlier plot that went over the limit was fixed.
- Speed: about 1 ms a step, 4.5 s for 12 passes of 80 mm. Too slow for whole plans; profile it.
- Gate 3 not started: link planner, then ACC-2 (seven-sided part), S (U-shaped stock), T (diamond) and a channel (Q), at no
  minimum radius and 2 mm, against the old planner at dcd79dd90.

## Next steps
1. The fillet at square walls: see on the real shapes whether later passes from another side eat it. If not, add lighter corner
   passes (DH in `decisions.md`). Accepting leftover stock there is the user's decision.
2. Build the link planner as the concept says. Reuse the lift-over link of `lift_over.rs`.
3. Gate 3 on the four shapes. Columns: stock left, worst load by both readings, cut / air / link length, links by kind,
   passes, islands left, share of cut under half load, smallest turn, plan time. Then show the user old and new side by side.
4. Only after the user approves it: wire it into the operation, with stock contour picking, loop selection, feeds and safety laws
   from p3-film, then arc leads.
5. Then combined tests, a preview build for on-screen checks, independent reviews, and a release build for the hand test.

## Old planner: what the comparison should show
Extra cut length against area / full step: G +21 %, ACC-4 +34 %, ACC-2 +39 %, ACC-3b/3 +88 %, R +95 %, Z +103 %, S +128 %, AL +194 %.
With a 2 mm minimum radius some shapes stopped early (S 83 % left, T 95 %, P family 42 %, AN 58 %) and plans took up to 22 minutes.

## Open faults and questions
- Minimum radius plans: 19 of the 2 mm exports held near-zero-length cutting chords reading over the limit (up to 25.6 %), and
  two small 1 mm plans read 15.7 % and 16.4 %. Not explained.
- Posting: the post-level stock simulation still reads the setup stock, not a picked contour (`SetupStockAssumed`). That can only
  over-block (a false RapidInStock), never pass an unsafe rapid. `steered_picked_contour` posts a Steered ACC-2 with a contour 5 mm
  inside the setup stock without a block. A rest-machining case from a picked contour is not tested. See `docs/decisions/steered-app-arm.md`.
- Patents titled "Engagement milling" (US 7451013, 7577490, 7831332, 8000834) came up in a search and were not opened. The user was
  told to have them checked before a release.
- `varstep` cites two papers its author did not read. Do not copy that provenance line.
- Not answered by the user: finer load cells for corner passes; whether the stock contour row shows when all loops are Inside;
  which machine control they run (decides true arcs in other planes).

## Rules that bind every agent here
- `AGENTS.md`: clean room (papers and handbooks only, no other CAM project's source), never crash, never gouge.
- The user's own part is never read, quoted or committed. Synthetic shapes only.
- Nothing is pushed or merged to `main`, and PR #4's branch (`m/test2/air-entry-mgr`) stays frozen: both are the user's.
  Nothing goes to NeoTech.
- Use the cheapest model that can do the task, targeted tests, few agents. Escalate a conflict between requirements at once.
- A toolpath is shown to the user early, good or bad.

## Build and test
`cargo test --locked -p camcraft-motion --lib -- steer` (use `--release` for planner tests). The old setup compiled on a separate
server with Rust 1.100.1; that helper is not included. The motion crate tests need no window.

## In this folder
- `decisions.md`: every user decision, dated. `plan.txt`: the approved plan; section 0 overrides sections 1 to 6, and the new
  concept (DM in `decisions.md`) overrides its planner parts.
- `reports/`: one per branch. Some are older than the branch head; this README wins.
- `acceptance-review.md`: holes found in the acceptance checks.
- `tools/viewer/`: `dump.patch` + `run.sh` export toolpaths as JSON, `conv.py` + `index.html` make the viewer page. Paths in
  `conv.py` need editing. The export data was lost in a reboot and must be made again.
- `tools/steer/`: plots and plot scripts for gates 1 and 2.
