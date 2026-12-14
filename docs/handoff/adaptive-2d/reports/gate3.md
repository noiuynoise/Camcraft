# Gate 3: steered 2D Adaptive against the old planner

Shapes ACC-2, S, T, Q (synthetic), minimum radius none and 2 mm, old and
steered planner: 16 rows. Branch `m/adaptive-2/steer-gate3-table`.
No steered case was refused.

Columns:
- **left %**: stock left on the remove region after replaying the walks (includes stock the planner could not reach; not the planner's own `rest_pct`).
- **worst load**: `overlap / raster`. *overlap* = the user's overlap measure (`Cutter::overlap`, fraction of D). *raster* = the old raster reading (`Raster::walk_marks` via `load_at_rim`). Target 0.1464, limit about 0.1538.
- **cut / air / link**: length in mm. **links**: floor / over.
- **<20 mm**: passes shorter than 20 mm. **islands**: islands of stock left.
- **<0.5 / >=0.9**: share of cut length (%) under half the target load / at 0.9 target or more, by the overlap measure.
- **min r**: smallest turn radius of the dumped polyline (mm). **s**: plan time.

| shape | radius | planner | left % | worst load (overlap / raster) | cut / air / link mm | links floor / over | passes | <20 mm | islands | cut <0.5 % | cut >=0.9 % | min r mm | plan s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ACC-2 | none | old | 0.03 | 0.358 / 0.154 | 4812 / 791 / 1384 | 49 / 0 | 50 | 17 | 0 | 41.4 | 50.9 | 0.102 | 30.6 |
| ACC-2 | none | steer | 0.05 | 0.152 / 0.171 | 3577 / 80 / 339 | 12 / 3 | 16 | 4 | 0 | 3.4 | 95.1 | 0.500 | 8.8 |
| S | none | old | 0.00 | 0.280 / 0.154 | 5749 / 1724 / 912 | 27 / 0 | 28 | 0 | 0 | 75.8 | 0.1 | 0.092 | 21.7 |
| S | none | steer | 0.01 | 0.152 / 0.184 | 2593 / 51 / 108 | 7 / 1 | 9 | 2 | 0 | 2.5 | 95.3 | 0.500 | 3.6 |
| T | none | old | 16.35 | 0.202 / 0.154 | 6111 / 1140 / 115 | 6 / 36 | 43 | 1 | 1 | 85.2 | 0.1 | 0.000 | 48.4 |
| T | none | steer | 16.36 | 0.153 / 0.184 | 2885 / 111 / 60 | 18 / 0 | 19 | 1 | 1 | 2.8 | 96.5 | 0.500 | 6.6 |
| Q | none | old | 94.10 | 0.142 / 0.154 | 195 / 53 / 484 | 26 / 0 | 27 | 26 | 1 | 76.5 | 0.4 | 0.056 | 9.2 |
| Q | none | steer | 0.05 | 0.157 / 0.217 | 1440 / 1519 / 132 | 16 / 0 | 17 | 16 | 0 | 10.1 | 74.8 | 0.500 | 9.0 |
| ACC-2 | 2 mm | old | 0.04 | 0.179 / 0.154 | 4495 / 683 / 1128 | 49 / 0 | 50 | 16 | 0 | 33.5 | 54.2 | 0.000 | 192.9 |
| ACC-2 | 2 mm | steer | 0.05 | 0.152 / 0.171 | 3584 / 89 / 463 | 14 / 4 | 19 | 7 | 0 | 3.8 | 94.7 | 2.000 | 7.8 |
| S | 2 mm | old | 83.08 | 0.123 / 0.131 | 865 / 159 / 16 | 7 / 0 | 8 | 5 | 1 | 95.2 | 0.0 | 0.738 | 12.7 |
| S | 2 mm | steer | 0.01 | 0.153 / 0.174 | 2596 / 44 / 150 | 7 / 2 | 10 | 2 | 0 | 2.3 | 94.7 | 2.000 | 4.4 |
| T | 2 mm | old | 95.97 | 0.184 / 0.131 | 279 / 47 / 12 | 5 / 0 | 6 | 5 | 1 | 98.7 | 0.2 | 0.018 | 11.3 |
| T | 2 mm | steer | 16.35 | 0.153 / 0.177 | 2892 / 103 / 137 | 17 / 1 | 19 | 2 | 1 | 3.0 | 95.8 | 2.000 | 6.4 |
| Q | 2 mm | old | 91.35 | 0.159 / 0.147 | 258 / 52 / 322 | 36 / 1 | 38 | 37 | 1 | 63.8 | 0.0 | 0.001 | 176.0 |
| Q | 2 mm | steer | 91.43 | 0.153 / 0.181 | 170 / 131 / 563 | 21 / 3 | 25 | 25 | 1 | 36.2 | 30.5 | 2.000 | 2.8 |

## Commands

Build once, then use the test binary (`CARGO_TARGET_DIR` set to a private dir):

```
CARGO_TARGET_DIR=$PWD/target-g3 cargo test --release --locked -p camcraft-motion --lib -- adaptive::steer
BIN=$(find target-g3 -name 'camcraft_motion-*' -type f -perm -u+x)
```

- Steered plans (both radii in one run; writes `g3-steer-r0/` and `g3-steer-r2/`):
  `STEER_DUMP_DIR=<out> STEER_TAG=g3-steer STEER_ONLY=ACC-2,S,T,Q $BIN dump_steered_plans --ignored --nocapture`
- Old plans, one run for each radius:
  `SHEET_ONLY=ACC-2,S,T,Q [SHEET_MIN_RADIUS=2] SHEET_JSON=<out>/g3-old-r{0,2}/sheet.json $BIN dump_sheet_plans --ignored --nocapture`
- Re-read of every dump with the same two load readings (writes `<file>.reading.json`):
  `G3_READ=<comma list of the dump json files> $BIN reread_dumped_plans --ignored --nocapture`
- The table joins each dump's stats with its `.reading.json`; the re-read supplies left %, worst load, shares, islands and min r for both planners.

## Reading caveats

- The old planner caps its own raster worst at the limit (0.154); its overlap reading is much higher at r0 (0.358 ACC-2, 0.280 S, 0.202 T). The steered plan holds the overlap reading at about 0.152 to 0.157.
- The steered raster reading (0.171 to 0.217) is above the old raster cap while the overlap reading is within limit. This difference is not explained. The re-read walks the dumped polyline (points 0.2 mm apart), so kinks at wall starts and link joins may read high; it also ignores link cutting. No cause is claimed.
- Min turn radius of the old plans comes from dense, jagged dumped polylines (0.000 to 0.74 mm): a point-polyline reading, not a planned radius. The steered figures are the planned radius (0.5 mm none, 2.0 mm at 2 mm).
- The old planner's own load shares (`share_*_old` in its stats) differ from the table; the table uses the overlap reading for both planners.
- T leaves the same island (about 16.35 %, about 800 mm2) in both planners.
- Q at 2 mm: the minimum radius closes the stock; about 91 % is left in both planners. This case is effectively unfinished. Q old at no radius leaves 94 %.
- The old planner at 2 mm leaves 83 % (S) and 96 % (T): it stops early.
- Old plan times at 2 mm (ACC-2 192.9 s, Q 176.0 s) ran in parallel with other jobs: indicative only. Old dump totals: 111 s (r0), 394.5 s (r2).
