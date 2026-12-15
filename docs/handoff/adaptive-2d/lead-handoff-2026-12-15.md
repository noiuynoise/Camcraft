# Lead handoff, 2026-12-15 (container rebuild: more RAM, builds in a RAM disk)

Read this first after the rebuild, then `README.md`, `steer-state.md` and
`decisions.md` in this folder.

## Goal

The steered 2D Adaptive planner (`crates/motion/src/machining2d/adaptive/steer/`)
is wired into the app as `AdaptiveMethod::Steered` (opt-in; the old
Spiral/Trochoidal output stays byte-identical). The remaining work is
entries/leads from the op parameters, then a full check, then PR #7.

## State at the stop

All agents are hard-stopped, and no cargo processes are left. Every local
`m/adaptive-2/*` branch is pushed to origin, and every worktree was clean.

| Branch | Head | State |
|---|---|---|
| `m/adaptive-2/wire-steered` | f8b115643 | = draft PR #7 into main (github noiuynoise/Camcraft#7). The app arm, the verify laws, the MCP edit. Its checks passed at this head (see below) |
| `m/adaptive-2/steered-entries` | ca9ae6db9 | Integration branch for entries. The vlead op field is merged. Design notes are in `.notes/design-entries.md` |
| `m/adaptive-2/steer-helix-2` | 968e43587 | Helix entries from the op params, refusals by name. 45 motion steered tests and the helix app tests green (manager). Final gate killed, unrun. **Fully contained in vlead-arcs** |
| `m/adaptive-2/vlead-arcs` | eb456e414 | Air entries as a rapid to the arc height, then a vertical arc to the cutting Z (user decision). ACC-2/S at 3 levels green, byte identity green before the last merge. The move budget is judged on the plan without vertical leads. Last manager message before the stop: 31 motion steered + vertical-lead tests pass, clippy clean on motion and app. The full final check is still unrun |
| `m/adaptive-2/steer-helix-start` | 530baa9b2 | Old WIP, superseded by helix-2. Do not continue |
| `m/adaptive-2/steer` | f0925b9cd + this doc | Handoff docs and `decisions.md` |

PRs: #7 draft open. #8 (run-tests skill) and #9 (sccache wrapper on bash) are
merged to main.

Worktrees under `/workspace/worktrees/` (lead-verify, steer-helix-2,
vlead-arcs, steered-entries, steer-helix-start) are disposable. Re-create
them from the branches.

## Checks known so far

- wire-steered at f8b115643 passed: steered_method 5, mcp_steered_edit 3,
  steered_app_arm 8, steered_picked_contour 1, adaptive byte identity 1, app
  lib steered 3, sim lib 397. Clippy is clean on motion/app/sim/ui. NOT run:
  ui lib tests, the full motion `--lib`, a mapped_counts re-run, a fresh
  viewer dump.
- 5 shared acceptance tests are red on base be245522f as well (not ours):
  min_radius_catches_a_tight_arc_and_a_sharp_corner,
  the_links_run_at_the_link_feed_and_nothing_else_moves,
  a_convex_part_is_rolled_round_at_the_tool_radius,
  the_corner_stock_a_radius_leaves_is_a_fault_only_without_the_radius,
  the_sharp_corner_of_acc4_is_turned_at_the_minimum_and_its_rest_is_named.

## Next steps (in order)

1. Merge `m/adaptive-2/vlead-arcs` (helix-2 is already in it) into
   `m/adaptive-2/steered-entries`.
2. Run the final checks of vlead-arcs on steered-entries (skill `run-tests`):
   motion `adaptive::steer adaptive_steered`, the vlead and helix app tests,
   adaptive byte identity, clippy on motion/app.
3. Catalog viewer (one minimax worker): all STEER_ALL shapes through the app
   path, r0 and r2, refusals shown, pages split under 25 MB (the attach
   limit), built with `tools/viewer/build.py`, and copied to `/tmp/share/`
   for attach.
4. One full check (gate quick `--base`, clippy on the touched crates, the
   pinning heavy tests).
5. Merge steered-entries into `m/adaptive-2/wire-steered` and update draft
   PR #7.
6. Later: arc leads in XY (step 10), after the user's hand test.
   Independent review of PR #7.

Open items: E r0 leaves 90% (warned). Q r2 goes from 1.6% to 2.5%
(unconfirmed). The post stock sim reads the setup stock (it can only
over-block). r2 plans have about 3x the moves (MOVE_BUDGET 120k risk). The
camcraft-mcp SKILL.md text needs the process route.

## Agent topology (user rules)

- The lead creates managers (Opus) only.
- **Every new worker uses `profile: "minimax"`** (user, 2026-12-15). This
  covers the lead's own workers and every manager's workers. Write it into
  each manager brief. Suggested with the rebuild: set
  `defaultProfiles.worker: minimax` in `.machines/project.yaml`.
- Smart-workers are the exception: they keep their own profile, are for
  investigation only (no edits), and at most 2 are live.
- Use the minimum model and effort for each task.
- Nothing goes to main, NeoTech or PR #4's branch. The lead never merges. The
  user's own part is never read. Synthetic shapes only.

## Why we stopped: I/O pressure

The container cgroup cap (~100 GB) counts the page cache. Several worktrees,
each with its own `target/` and ~45 parallel linkers, pushed it to ~97%
iowait (io.pressure full 95%) with ~1% CPU user.

## Build in a RAM disk: plan for the new container

1. Raise `resources.memoryMb` in `.machines/project.yaml` (it is now 32768).
   The cap must cover the tmpfs plus the linkers: about 25-35 GB of target
   per worktree with debug + test binaries, plus ~2 GB per parallel linker.
2. Mount a tmpfs, e.g. `/ramdisk` (`mount -t tmpfs -o size=<N>G tmpfs
   /ramdisk`, or a `--tmpfs` in the container config). tmpfs pages count
   against the same cgroup memory, so size it below the cap with room for
   the linkers.
3. One target dir per worktree on the RAM disk:
   `CARGO_TARGET_DIR=/ramdisk/target-<worktree>`. Set it in
   `worktreeSetupCommand` or in each worker brief. Keep them private (no
   sharing between worktrees, as in the `run-tests` skill).
4. Keep the link limit: `CARGO_BUILD_JOBS=8`, `CAMCRAFT_GATE_JOBS=8`, and one
   link-heavy build at a time per machine until it is measured on the new box.
5. sccache: the fix in main (#9) makes `.machines/rustc-sccache` a bash
   script. The installed `/usr/local/bin/rustc-sccache` changes only when the
   image is rebuilt. Until then use a bash copy (as `/tmp/rustc-sccache-bash`
   was), or `CARGO_TARGET_DIR` tests that need `CARGO_BIN_EXE_camcraft-motion`
   fail.
6. A RAM disk is lost on restart: it is a cache only. Commit and push before
   any stop.

## Data that does not survive the rebuild

`/tmp/share` (attachable HTML/PNG) and the `/tmp/pw` screenshot helper are
lost. `/workspace/viewer-data/` (old/safe/all-steer/all-old r0/r2 dumps,
app-f8/app-r0, audit/, notes/) survives only if `/workspace` is kept. All of
it can be regenerated with `tools/viewer/build.py` and the dump tests.
