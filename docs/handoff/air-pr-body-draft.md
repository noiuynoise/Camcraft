Title: feat(motion): 2D Adaptive under Pass starts at = Outside clears an open-edge area by zones, entered from the air

## What changed

Under "Pass starts at" **Outside**, a 2D Adaptive area that runs past the stock outline, or ends on it, is now planned by **zones**:

- The level is split into stock to keep (the tool never enters it), stock to remove, and air. Every edge of each zone to remove is typed wall, open or bridge.
- The tool goes down **once per level, in the air**, and leads in from the open side.
- Each pass runs a set distance from the material still standing. It is walked on the planner's own stock grid first, and its depth shrinks until the load holds. Where no depth holds, it leaves the corner material instead of overloading.
- Every other pass is reached by a floor link (microlift return), so there are no retract hops. Cutting moves stay on the material instead of sweeping the air.
- **Spiral** (NeoTech/Camcraft#5568): zone passes only.
- **Trochoidal** (NeoTech/Camcraft#6102): first a lane of trochoidal loops along each channel with an open end, then zone passes for the rest. A stated Max engagement is checked on the whole path.
- **Auto is byte-for-byte unchanged**, and a closed pocket keeps today's entry under every setting. Pins compare against the plain path planned in the same run, not against stored digests.
- When the zone plan fails a gate, the operation keeps today's path and adds a named note (Offset rings for Spiral, bores for Trochoidal). Gates: load, rest, crossing, non-cut budget, hops, an unreachable zone. There is never a silent plunge.

This replaces the branch's first attempt: the air-seeded growth and the first Trochoidal air entry, whose loops ran through the air. Both are removed: `grow_from_air`, `plan_open_air`, `adaptive_troch_air*`, and the kernel's `region_air_grow`, `entry/air_open` and `load/trochoid_open`.

**Where the logic lives.** The planner is in the **old planner for now**: `crates/motion/src/machining2d/adaptive/zones/`. This is against the #1587 line ("build in the path kernel, do not extend the old planner"), and it is on purpose: the user asked for the code in the current 2D Adaptive code now, portable to the path kernel later.

The submodule is built to move to `crates/pathkernel` unchanged:
- It imports only `geo2d` and std, and has its own error type.
- It asks its caller for the load (trait `LoadOracle`) and for floor links and the crossing law (trait `FloorRouter`).
- The adapter is `adaptive/air_zones.rs`: the planner's raster and contact law, `LinkLaw`/`route` and `air_uncross`. The hook is `pocket_air_seat.rs`.

Moving to the kernel (#4895) means moving `zones/` and implementing the two traits on the kernel's stock and link law. The air-side reading stays in the kernel (`region_air`). The record is `docs/decisions/6102-open-edge-air-entry.md`.

**Safety.**
- Every descent disc clears the stock by `AIR_GAP` (5 µm) at every level.
- Every walk and link leg is in the legal centres: keep, grown by r + leave.
- The Spiral zone plan is held to the pocket's own gates before it is used:
  - worst load on a fresh raster ≤ load × (1 + PLAN_TOL);
  - rest ≤ HSM_REST_MAX of the reachable stock;
  - `first_crossing` none;
  - `over_budget` none;
  - hops 0.
- The crossing law, the load bound, `HOP_BUDGET`, `NONCUT_PER_CUT` and the #3934 Outside ring fallback are unchanged.

## Readings (head <sha>; tool Ø10; Spiral)

| Boundary | Load 0.5: worst / left / non-cut÷cut | Default load 0.146: worst / left / non-cut÷cut |
|---|---|---|
| A slot ending on the stock edge | 0.491 / 0 % / 1.16 | 0.151 / 0.73 % / 1.02 |
| B open bay past the edge | 0.491 / 0 % / 1.16 | 0.151 / 0.73 % / 1.02 |
| C corner notch | 0.522 / 0 % / 1.24 | 0.151 / 0.82 % / 1.45 |
| D slot, stock edge at 30° | 0.522 / 0 % / 0.97 | 0.154 / 1.84 % / 0.97 |
| E narrow mouth to a bay | 0.522 / 0.23 % / 1.17 | falls back to rings by name |
| G around a boss | 0.509 / 0 % / 0.12 | 0.154 / 0 % / 0.24 |
| F closed pocket | today's path | today's path |

Gates are 0.525 / 0.154 (load), 2 % (left) and 1.5 (non-cut). On every planned case: one descent in the air, 0 hops, 0 crossings.

Trochoidal (Max engagement 90°):
- slot: one lane of 24 loops with no links, then passes;
- narrow mouth: 5 loops into the neck, then passes;
- 30° edge: passes only.

All read at most 95° on the measuring stock. Drawings are on the machine, at load 0.5 and at the default load.

**E (narrow mouth) at the default load:** Spiral falls back to Offset rings with a named note (pinned). With a 10 mm tool in the 12-wide neck, every pass reads over 0.154 at the mouth, so the bay can't be reached from cleared floor. Trochoidal plans E (loops into the neck, then passes).

**Auto unchanged (by construction, against upstream/main c56296935):**
- **Spiral.** The zone plan is reached only from `pocket_air_seat::instead` (`pocket_over.rs:96`). That returns the old plan untouched unless it was refused with `NO_AIR_START` (`pocket_air_seat.rs:162-166`). `NO_AIR_START` is produced only when `air_only` is set (`pocket_hsm.rs:311`), and `air_only` is `start == PassStart::Outside` (`pocket_hsm.rs:62`). When nothing replaces the plan, `open` stays `None` and the centre area and holes are as before (`pocket_over.rs:111`). Otherwise `pocket_over.rs` is a move out of `pocket.rs`, plus that branch.
- **Trochoidal.** Auto now calls `adaptive_trochoidal_on` (`generate.rs:1356`). It runs the zone plan only under `side.start == Outside` with no keep-out (`adaptive_troch.rs:201`). Otherwise it runs today's `plan_all_lanes` and posting unchanged (`adaptive_troch.rs:209`), with no extra notes. The other changes are a refactor of the same code: the posting split into `posted`, and the test-only `lane`/`cut_lane` moved to `adaptive_troch_lane.rs`. `layouts[0]` became `layouts.first()`, which only matters when there are no layouts.
- **Shared code.** `raster.rs` gains `close` (used only by the zone adapter) and a test-only helper. `BITE_LOAD`, `hsm_passes` and `HsmPlanned` changed visibility only. The lanes, `trochoid_level` and `trochoid_slot` are as on upstream/main.
- **Pins.** The pins plan the closed pocket and the open bay under Auto, and compare them with the plain path in the same run.

## Pinning tests

- motion `adaptive/air_zones_tests.rs`: fixtures A–G at load 0.5. C and D are also pinned at the default load, and E's default-load refusal. Each checks the gates above, that no move is in keep, the air share, and a run no link reaches leaving its material for later passes.
- motion `adaptive_troch_zones_tests.rs`:
  - the slot, 30° edge and narrow mouth: air-only descent, no move in the part, no crossing, Max engagement held;
  - a closed pocket keeps its bores;
  - Return = Retract keeps the bores by name.
- motion `pocket_air_seat_tests.rs`: slot, bay and plunge from the air; ramp and narrow mouth fall back by name; closed pocket and Auto equal the plain path.
- `zones/troch_tests.rs`, `pocket_hsm_start_tests`, app `adaptive_pass_start`, ui `pass_start`.
- Gate: `cargo xtask gate quick --base upstream/main` <result> at <sha>. Clippy `-D warnings` on motion, pathkernel and app: <clippy result>.

## Not exercised

- Fixtures and clamps: the stock outline is the only judge of "open".
- A part that reaches out of the stock (#4241).
- The stock simulation of the post.
- Stock to leave above 0.
- "Do not touch" together with Outside (notes only).
- Spiral on the narrow mouth at the default load: it falls back by name; the fix is trochoidal loops in a Spiral neck.
- The heavy and light `#[ignore]` lanes on the merged head (the quick gate skips them).
- UI screenshots of the Pass-start row: the change is one refusal string and one condition, pinned by the `pass_start` test. It needs screenshots or the maintainer's waiver.

Changelog: 2D Adaptive (Spiral and Trochoidal) under "Pass starts at" Outside clears an area open to the stock edge by zones: one descent in the air, load-held passes on the material, floor links between them. Trochoidal now accepts Outside.

Agent: <agent id> · <account>

Refs NeoTech/Camcraft#6102
Refs NeoTech/Camcraft#5568

🤖 Generated with [Claude Code](https://claude.com/claude-code)
