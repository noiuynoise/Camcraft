# Gate 3: steered 2D Adaptive against the old planner

Shapes ACC-2, S, T, Q (synthetic), minimum radius none and 2 mm, old and
steered planner: 16 rows. First built on branch `m/adaptive-2/steer-gate3-table`;
rebuilt on `m/adaptive-2/steer-subcell-fix` (2026-12-14):
- The steer rows are re-planned with the safe grid layer (steer-state.md, "Sub-cell slivers").
- The old T rows are re-dumped, as the dump had dropped T's diamond hole (`zones::pieces`, fixed).
- The other old rows are the same plans as before.
- Every row is re-read with the new reading.

No steered case was refused. Dumps: `/workspace/viewer-data/safe-r0`, `safe-r2` (steer), `safe-old-r0`, `safe-old-r2` (old, T voided), `safe-old-t-r0`, `safe-old-t-r2` (old T).

Columns:
- **left %**: stock left on the remove region after replaying the walks (includes stock the planner could not reach; not the planner's own `rest_pct`).
- **worst load**: `overlap / raster`. *overlap* = the user's overlap measure (`Cutter::overlap`, fraction of D), read on the safe layer: never under the exact width, over it by up to 0.5 % of D. A steered plan is read on a grid of its own reach (the planner's cells), an old plan on a grid of the remove. *raster* = the old raster reading (`Raster::walk_marks` via `load_at_rim`). Target 0.1464, limit about 0.1538.
- **cut / air / link**: length in mm. **links**: floor / over.
- **<20 mm**: passes shorter than 20 mm. **islands**: islands of stock left.
- **<0.5 / >=0.9**: share of cut length (%) under half the target load / at 0.9 target or more, by the overlap measure.
- **min r**: smallest turn radius of the dumped polyline (mm). **s**: plan time.

| shape | radius | planner | left % | worst load (overlap / raster) | cut / air / link mm | links floor / over | passes | <20 mm | islands | cut <0.5 % | cut >=0.9 % | min r mm | plan s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ACC-2 | none | old | 0.03 | 0.356 / 0.154 | 4812 / 791 / 1384 | 49 / 0 | 50 | 17 | 0 | 38.7 | 50.4 | 0.102 | 30.6 |
| ACC-2 | none | steer | 0.04 | 0.153 / 0.164 | 3624 / 78 / 375 | 11 / 4 | 16 | 4 | 0 | 3.6 | 94.9 | 0.500 | 15.8 |
| S | none | old | 0.00 | 0.280 / 0.154 | 5749 / 1724 / 912 | 27 / 0 | 28 | 0 | 0 | 52.8 | 0.2 | 0.092 | 21.7 |
| S | none | steer | 0.00 | 0.153 / 0.174 | 2627 / 52 / 88 | 6 / 1 | 8 | 2 | 0 | 2.7 | 95.8 | 0.500 | 7.6 |
| T | none | old | 0.04 | 0.200 / 0.154 | 6111 / 1140 / 115 | 6 / 36 | 43 | 1 | 0 | 38.9 | 0.1 | 0.000 | 48.7 |
| T | none | steer | 0.04 | 0.153 / 0.174 | 2932 / 100 / 43 | 17 / 0 | 18 | 0 | 0 | 3.2 | 95.9 | 0.500 | 10.2 |
| Q | none | old | 94.10 | 0.144 / 0.154 | 195 / 53 / 484 | 26 / 0 | 27 | 26 | 1 | 69.7 | 0.7 | 0.056 | 9.2 |
| Q | none | steer | 0.05 | 0.151 / 0.221 | 1492 / 1548 / 151 | 19 / 0 | 20 | 19 | 0 | 11.7 | 73.7 | 0.500 | 19.1 |
| ACC-2 | 2 mm | old | 0.04 | 0.182 / 0.154 | 4495 / 683 / 1128 | 49 / 0 | 50 | 16 | 0 | 23.9 | 53.6 | 0.000 | 192.9 |
| ACC-2 | 2 mm | steer | 0.05 | 0.153 / 0.167 | 3618 / 88 / 379 | 12 / 5 | 18 | 7 | 1 | 3.6 | 94.7 | 2.000 | 13.5 |
| S | 2 mm | old | 83.08 | 0.123 / 0.131 | 865 / 159 / 16 | 7 / 0 | 8 | 5 | 1 | 27.9 | 0.0 | 0.738 | 12.7 |
| S | 2 mm | steer | 0.00 | 0.152 / 0.167 | 2630 / 50 / 187 | 9 / 2 | 12 | 4 | 0 | 2.7 | 95.1 | 2.000 | 8.6 |
| T | 2 mm | old | 95.18 | 0.183 / 0.128 | 279 / 47 / 12 | 5 / 0 | 6 | 5 | 1 | 55.0 | 0.2 | 0.018 | 11.1 |
| T | 2 mm | steer | 0.04 | 0.153 / 0.167 | 2926 / 100 / 84 | 17 / 0 | 18 | 0 | 0 | 2.9 | 95.5 | 2.000 | 9.9 |
| Q | 2 mm | old | 91.35 | 0.160 / 0.147 | 258 / 52 / 322 | 36 / 1 | 38 | 37 | 1 | 58.3 | 0.0 | 0.001 | 176.0 |
| Q | 2 mm | steer | 91.42 | 0.151 / 0.188 | 167 / 118 / 518 | 21 / 2 | 24 | 24 | 1 | 33.5 | 34.0 | 2.000 | 3.5 |

## Commands

Build once, then use the test binary (`CARGO_TARGET_DIR` set to a private dir):

```
CARGO_TARGET_DIR=$PWD/target-g3 cargo test --release --locked -p camcraft-motion --lib -- adaptive::steer
BIN=$(find target-g3 -name 'camcraft_motion-*' -type f -perm -u+x)
```

- Steered plans (both radii in one run; writes `safe-r0/` and `safe-r2/`; each case has the planner's `reach`):
  `STEER_DUMP_DIR=<out> STEER_TAG=safe STEER_ONLY=ACC-2,S,T,Q $BIN dump_steered_plans --ignored --nocapture`
- Old plans, one run for each radius:
  `SHEET_ONLY=ACC-2,S,T,Q [SHEET_MIN_RADIUS=2] SHEET_JSON=<out>/g3-old-r{0,2}/sheet.json $BIN dump_sheet_plans --ignored --nocapture`
- Re-read of every dump with the same two load readings (writes `<file>.reading.json`):
  `G3_READ=<comma list of the dump json files> $BIN reread_dumped_plans --ignored --nocapture`
- The table joins each dump's stats with its `.reading.json`; the re-read supplies left %, worst load, shares, islands and min r for both planners.
- Left % and islands are read on the remove. The overlap is read on the case's `reach` where the dump has one (steered), else on the remove (old). On the reach the re-read equals the planner's own worst to 0.001 (`fine_tests`).
- Fine replay at 0.0025 mm: `$BIN adaptive::steer::fine_tests --nocapture`.

## Reading caveats

- The old planner caps its own raster worst at the limit (0.154). Its overlap reading is much higher at r0: 0.356 ACC-2, 0.280 S, 0.200 T. The steered plans read 0.151 to 0.153, under the limit 0.1538.
- The steered raster reading (0.164 to 0.221) is above the old raster cap while the overlap reading is within the limit. The gate-3 audit found the cause: the raster reads its contact arc on a rim 0.125 mm outside the cutter, which meets stock the cutter edge does not touch yet. It is a reading effect, not a cut over the limit.
- Min turn radius of the old plans comes from dense, jagged dumped polylines (0.000 to 0.74 mm): a point-polyline reading, not a planned radius. The steered figures are the planned radius (0.5 mm none, 2.0 mm at 2 mm).
- The old planner's own load shares (`share_*_old` in its stats) differ from the table; the table uses the overlap reading for both planners.
- T, fixed: the old table showed 16.35 % left and 1 island for T in both planners. That was the dump: `zones::pieces` dropped the diamond hole, which touches the stock edge, so the part was counted as stock. With the hole kept, T leaves 0.04 % and no island in both planners at no radius. The old planner at 2 mm leaves 95.18 % (it stops early).
- ACC-2 at 2 mm (steer): one island of 0.52 mm2, just over the 0.5 mm2 floor. Left % is unchanged (0.05).
- Q at 2 mm: the minimum radius closes the stock; about 91 % is left in both planners. This case is effectively unfinished. Q old at no radius leaves 94 %.
- The old planner at 2 mm leaves 83 % (S) and 95 % (T): it stops early.
- Plan times are from dumps that ran 8 plans in parallel: indicative only. Old plan times at 2 mm (ACC-2 192.9 s, Q 176.0 s) ran in parallel with other jobs.

## The safe layer, before and after (steered plans)

The steered plans were re-planned on the old grid (head 1cd4aa282, "before") and with the safe layer ("after"). Each was replayed on a 0.0025 mm grid with the gate-3 audit's measure (centre cells, rim 0.75 cell out). Times are from 8 plans run in parallel.

| shape | radius | fine worst before / after | at (after) | planner worst before / after | rest % before / after | passes before / after | plan s before / after |
|---|---|---|---|---|---|---|---|
| ACC-2 | none | 0.1525 / 0.1512 | (-33.105, 16.405) | 0.1520 / 0.1530 | 0.022 / 0.015 | 16 / 16 | 8.8 / 15.6 |
| S | none | 0.1527 / 0.1511 | (7.386, 16.606) | 0.1520 / 0.1530 | 0.007 / 0.003 | 9 / 8 | 3.6 / 7.5 |
| T | none | 0.1525 / 0.1510 | (37.589, -7.530) | 0.1530 / 0.1530 | 0.019 / 0.002 | 19 / 18 | 6.7 / 10.2 |
| Q | none | 0.1556 / 0.1515 | (-42.873, -0.849) | 0.1510 / 0.1510 | 0.089 / 0.084 | 17 / 20 | 9.0 / 19.0 |
| ACC-2 | 2 mm | 0.1525 / 0.1511 | (-33.957, 15.506) | 0.1520 / 0.1530 | 0.028 / 0.027 | 19 / 18 | 7.8 / 13.6 |
| S | 2 mm | 0.1527 / 0.1511 | (7.618, 18.174) | 0.1530 / 0.1520 | 0.009 / 0.003 | 10 / 12 | 4.4 / 8.6 |
| T | 2 mm | 0.1527 / 0.1512 | (33.700, -15.872) | 0.1530 / 0.1530 | 0.011 / 0.006 | 19 / 18 | 6.3 / 9.8 |
| Q | 2 mm | 0.1522 / 0.1514 | (63.854, 3.760) | 0.1510 / 0.1510 | 1.397 / 1.226 | 25 / 24 | 2.8 / 3.5 |

- Before, Q at no radius read 0.1556 at (54.997, -0.003), over the limit 0.1538. A sliver about 0.18 mm across and thinner than the 0.02 mm cell stood at the stock end, and the planner's grid read it as air. After, every plan reads under the limit on the fine replay; the worst is 0.1515.
- The planner's own worst is now the safe reading (0.151 to 0.153). It reads over the fine replay, never under.
- Plan time rises 1.25 to 2.1 times. The safe layer is cut with each step, and the rim is read at 1.2 times as many places. Rest is lower or equal; passes change by -1 to +3.
