# Handoff: 2D Adaptive open-edge entry from the air (zone plan)

Branch: `m/test/air-handoff` (this file). Written 2026-12-11 by the machine
lead, for a move to a larger machine. Delete `docs/handoff/` before the PR:
it must not ship.

## Goal (from the user)

One PR into `main` of github.com/noiuynoise/Camcraft (opened with the hub's
`create_pr`, base `main`; never against NeoTech/Camcraft, the user does
that). 2D Adaptive, Spiral and Trochoidal, enters an area that is open to
the stock edge from the air and peels the material inward, never cutting
air beyond lead-ins and links. Upstream refs: NeoTech/Camcraft#6102
(trochoidal, slice A of #1587) and #5568 (open-slot benchmark). Stay clear
of #3934 (the maintainer's P1 on Outside).

User decisions, in order:
1. Algorithm = the user's own design, prototyped in
   `docs/handoff/air-algo/spiral_air.py` (plots: `algo.png`, `zones*.png`).
   Map of keep / remove / air; remove zones with each edge typed wall,
   open or bridge; zones split spiral or trochoidal by width (1.5 D);
   entry by lead-in from air or cleared space, helix fallback; clearing on
   a grid with the load held by shrinking the step.
2. Code lives in today's 2D Adaptive (`crates/motion/.../machining2d/`),
   built to move to the path kernel (`crates/pathkernel`) later. This goes
   against the maintainer's "build it in the path kernel" line on
   NeoTech/Camcraft#1587; the PR text must say so plainly.
3. **Auto defaults to Outside where possible, else today's Auto.** An area
   that ends on or past the stock edge gets the zone plan when every check
   passes; otherwise today's Auto plan byte for byte, with one named note.
   Closed pockets unchanged. This is a default-output change: commit
   `5abfd7e74` is `feat(motion)!` with a BREAKING CHANGE footer.
4. One PR for both methods.

## State of the branch

`origin/main` (8d4376e0c, the fork main, contains NeoTech main) is merged
in; the diff against it is ours only (about 45 files). Key commits:
- `c22fdf18d` shared air-side detection (`pathkernel/src/region_air.rs`).
- `d325fa77d`..`8668702de` zone planner (Spiral + Trochoidal under
  Outside), old troch-air entry removed.
- `5abfd7e74` Auto change (breaking).
- `446b21d21` merge of origin/main (one conflict in pocket.rs resolved:
  upstream moved `pocket_started_on` into `pocket_seat` and added
  `LevelSeam`; zone callers pass `LevelSeam::default()`).
- `290bffdd3` decision record updated.
- `a74464b7e` **WIP, UNVERIFIED** (see Blocker).

Decision record: `docs/decisions/6102-open-edge-air-entry.md` (keep, ships).
PR body draft (stale in places, pre-Auto): `docs/handoff/air-pr-body-draft.md`.

## Verified so far

- Quick gate on `3b5891d97` (Outside only, before the Auto change and the
  origin/main merge): green, 217 steps, 0 failed (206 in the run, which hit
  the 2 h limit, then the 11 ui/site steps separately).
- Clippy `-D warnings` on motion, pathkernel, app after the merge: clean.
- Auto unchanged outside open-edge areas, by code argument (checked by the
  lead): the zone plan replaces the old Spiral plan only when that plan was
  refused with `NO_AIR_START`, which only Outside produced before
  `5abfd7e74`; Trochoidal zones only under Outside with no keep-out.
  After `5abfd7e74` Auto also reaches it for open-edge areas, by design.
- Fixtures (R5 / Ø10 tool): zone plan at the default load 0.146 on the
  slot, corner notch C, 30° slot D; E (narrow mouth): Spiral keeps the
  named Offset-rings fallback, Trochoidal plans it.

## Blocker: catalog `2d/adaptive-pocket` verify hold

`cargo xtask catalog --case 2d/adaptive-pocket --check` failed at
`290bffdd3`: about 1796 "move N cuts past the finish surface". The quick
gate does not run the catalog; run it for every 2D Adaptive case.

Cause (found by the worker, not yet independently confirmed): 2D Adaptive
verifies in Area mode (`sim` verify `section.rs`, `region_gouged`); every
edge of the picked region is a wall at r - tol, including the open edge at
X30 that lies on the stock edge. A plan entered from the air must cross it.
The real-part check (`section_gouged`, from the model section) did not
flag. The worker measured moves >= 3.502 mm off the part (r + leave =
3.5). Explicit Outside has the same hold.

Agreed fix constraints (lead): give the verifier correct input only, never
loosen, skip or special-case a check; the extra area comes from region +
stock outline, outside the stock only; every edge inside the stock stays a
wall; `section_gouged` untouched; pins that a wall move still gouges; no
golden re-bless until verify passes on its own.

WIP `a74464b7e` implements a variant: `pocket_air_seat::swept_air` (the
zone plan's open centre grown by r + leave, minus stock) joined to the
region for law (b) in `app/src/operation/generate.rs`, a new test
`app/tests/adaptive_air_verify.rs`, and it regenerated the catalog case.
**Unknown: whether it builds, whether tests pass, and whether the catalog
NC was regenerated after verify passed on its own.** Also review:
- The swept air is derived from the plan's open centre area, i.e. from
  the planner, which the agreed constraint wanted to avoid (region + stock
  outline only). Decide if that is acceptable or rebuild it from inputs.
- `adaptive-pocket.camproj` shrank from 4.8 MB to 194 KB. The README says
  the mesh is embedded; check it still is and the case still opens.

## Next steps

1. Fresh worktree from `m/test/air-handoff`; `git fetch origin`, merge
   `origin/main` if newer (no rebase, no force-push, never push `main`).
2. Build; run the WIP's tests. Independently measure the posted G-code of
   the catalog case against model sections at every level (arcs sampled),
   by someone other than the zone-plan author.
3. Settle the verify-input fix under the constraints above; then
   `cargo xtask catalog --check` for every 2D Adaptive case; re-bless only
   cases that verify on their own and are truly open to the stock edge.
4. Auto blast-radius diff: plan every 2D Adaptive example/golden under Auto
   at origin/main and at head; differences only on open-edge areas.
5. Fresh `cargo xtask gate quick --base origin/main`, clippy on touched
   crates (motion, pathkernel, app, ui, sim if touched).
6. Remove `docs/handoff/`, finish the PR body (breaking change, sim
   touched if so, logic in old planner vs #1587, not-verified list), open
   with `create_pr` base `main`, attach before/after plots.

## Not verified (carry into the PR)

Fixtures and clamps (stock outline only); a part reaching out of the
stock (#4241); stock simulation of the post; stock to leave > 0 beyond the
pins; "Do not touch" with Outside; heavy and light lanes on the merged
head; multi-level plans beyond the pins.

## Machine notes

This machine ran at 8 GB / 4 CPUs (the 32 GB / 16 CPU config in
`.machines/project.yaml` needs a recreated machine): 58 OOM events, sccache
crashes; use `-j4` or `CAMCRAFT_NO_SCCACHE=1` if that recurs. The quick
gate took over 2 h here.
