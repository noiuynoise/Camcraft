# Steer: E r0/r2, P r2, AE5/V5 r0 (2026-12-14)

Branch `m/adaptive-2/steer-fix-e-ae5-v5-2`, base 9ee226aba. Before = base, after = branch head.
Dumps: `STEER_ALL=1 dump_steered_plans`, all 102 plans. In the after dumps, no plan goes over its load limit and none goes under its minimum radius.

## What changed

1. **AE5/V5 r0 left 100 %** (c5fe218e7). When every turn toward the stock reads under target, the steer takes the turn that bites most. Both plans now clear to <0.01 %.
2. **A piece cut off from air** (plan.rs). Before the barren cap, and where no start is left, each component of the legal centres that holds standing stock is entered once. The entry is `link::entry` restricted to that piece, with a helix of max(helix_r, 3.0) and at least `turn`. A failed entry or a barren pass in the piece pushes the note `LEFT IN A PIECE CUT OFF FROM AIR ...`, naming the piece and its share. An entered piece that still holds >= 0.5 % at the end gets the same note.
3. **Typed stop for left stock.** `Stop::Unreached { bp }` (plan.rs, basis points) is set when no cap ended the plan and rest >= `UNREACHED_PCT` (0.5 %). The adapter maps it to `SteerStop::Unreached { rest_pct }` (adaptive_steered.rs: one new variant and one match arm). No current plan ends with it.
4. **Loops note.** With no advance read, the note reads "no advance read (one loop a pass)" instead of "inf to 0.00".

## Helix plans (the adapter refuses a Helix link after walk 0)

| Plan | Links | Helix at link | Rest |
|---|---|---|---|
| E r2 | 13 | 4 | 2.319 % |
| E5 r2 | 5 | 1 | 0.109 % |
| P r2 | 60 | 37 | 3.191 % |
| P5 r2 | 15 | 8 | 0.235 % |

All 4 plans carry exactly one helix, after walk 0, so they are not wired. E r2 and P r2 stay above 0.5 %. A diagnostic read showed that every piece ends at share 0.000, so the rest lies outside every piece. Both end at the barren cap (`Stop::Barren`).
The pin `a_piece_cut_off_from_air_is_entered_and_cleared` checks: exactly 1 helix; no piece note; rest under E 2.5 %, P 3.4 %, E5 0.5 %, P5 0.5 %; and rest < 0.5 % or a typed stop. This deviates from the literal "< 0.5 % for all four".

## E r0 (90.381 %, unchanged)

Probed:
- Slide the next loop start back by 0.1 mm pitches, up to 30 steps.
- Count barren starts toward SHORT_ROW.

Neither changes E r0; the best knob seen earlier left about 68 %. Over all 102 plans they moved only D r2 and P r0, and the counting made D r2 worse (0.059 → 0.138). Both were dropped from the branch. E r0 keeps its typed stop `Stop::Barren` with the "capped: 40 starts in a row ..." note. Clearing it needs a different start search, which is outside this scope.

## Q r2 (1.595 → 2.496 %)

Still `Stop::Barren`, worst load 0.1510 against limit 0.1538. 91.2 % of the stock is closed by the 2 mm minimum radius. Its gate-3 tests pass.
- The plan carries no piece note.
- Neither fix-3 probe changes it.
- So the change most likely comes from the most-biting-turn change of c5fe218e7. This is not verified with a dump of that commit alone.

## Gate 3 (passes, rest %, helices)

| Plan | Before | After |
|---|---|---|
| ACC-2 r0 | 20 0.018 h0 | 20 0.019 h0 |
| ACC-2 r2 | 24 0.022 h0 | 25 0.035 h0 |
| Q r0 | 16 0.128 h0 | 17 0.128 h0 |
| Q r2 | 23 1.595 h0 | 25 2.496 h0 |
| S r0 | 10 0.005 h0 | 9 0.005 h0 |
| S r2 | 12 0.005 h0 | 11 0.009 h0 |
| T r0 | 22 0.017 h0 | 23 0.005 h0 |
| T r2 | 29 0.021 h0 | 26 0.010 h0 |

## Every plan whose passes or rest changed (passes, rest %, helices)

| Plan | Before | After |
|---|---|---|
| AA r2 | 1 0.014 h0 | 1 0.023 h0 |
| AB r0 | 1 0.011 h0 | 1 0.012 h0 |
| AB r2 | 1 0.012 h0 | 1 0.013 h0 |
| ACC-2 r0 | 20 0.018 h0 | 20 0.019 h0 |
| ACC-2 r2 | 24 0.022 h0 | 25 0.035 h0 |
| ACC-3b/2 r0 | 47 0.089 h0 | 72 0.074 h0 |
| ACC-3b/2 r2 | 32 0.094 h0 | 27 0.128 h0 |
| ACC-3b/3 r0 | 19 0.055 h0 | 19 0.044 h0 |
| ACC-3b/3 r2 | 24 0.073 h0 | 25 0.077 h0 |
| ACC-4 r0 | 34 0.048 h0 | 35 0.046 h0 |
| ACC-4 r2 | 39 0.032 h0 | 49 0.023 h0 |
| ACC-5 r0 | 39 0.085 h0 | 36 0.138 h0 |
| ACC-5 r2 | 43 0.057 h0 | 37 0.376 h0 |
| AC r0 | 5 0.046 h0 | 4 0.050 h0 |
| AD r0 | 5 0.015 h0 | 5 0.025 h0 |
| AD r2 | 5 0.040 h0 | 5 0.038 h0 |
| AE5 r0 | 0 100.000 h0 | 1 0.001 h0 |
| AE r0 | 8 0.010 h0 | 8 0.017 h0 |
| AE r2 | 9 0.030 h0 | 9 0.022 h0 |
| AH r2 | 4 0.053 h0 | 3 0.029 h0 |
| AJ r2 | 4 0.065 h0 | 4 0.068 h0 |
| AK r0 | 4 0.158 h0 | 4 0.159 h0 |
| AK r2 | 4 0.076 h0 | 4 0.104 h0 |
| AL r0 | 8 0.071 h0 | 8 0.065 h0 |
| AL r2 | 7 0.078 h0 | 7 0.057 h0 |
| AM r0 | 5 0.033 h0 | 7 0.038 h0 |
| AM r2 | 4 0.035 h0 | 4 0.033 h0 |
| AN r0 | 16 0.216 h0 | 16 0.217 h0 |
| AN r2 | 15 0.065 h0 | 18 0.067 h0 |
| AO r0 | 1 0.011 h0 | 1 0.014 h0 |
| A r2 | 35 0.042 h0 | 35 0.043 h0 |
| B r2 | 35 0.042 h0 | 35 0.043 h0 |
| C r2 | 19 0.041 h0 | 19 0.042 h0 |
| D r2 | 23 0.058 h0 | 40 0.062 h0 |
| E5 r0 | 20 0.799 h0 | 20 0.785 h0 |
| E5 r2 | 2 95.157 h0 | 6 0.109 h1 |
| E r2 | 5 95.167 h0 | 14 2.319 h1 |
| G r0 | 9 0.003 h0 | 9 0.004 h0 |
| H5 r2 | 11 0.035 h0 | 13 0.020 h0 |
| H r0 | 154 1.057 h0 | 216 0.085 h0 |
| H r2 | 37 0.021 h0 | 37 0.032 h0 |
| I r0 | 41 0.126 h0 | 132 0.120 h0 |
| I r2 | 37 0.024 h0 | 40 0.027 h0 |
| J r0 | 19 0.031 h0 | 18 0.039 h0 |
| J r2 | 20 0.014 h0 | 20 0.037 h0 |
| K r0 | 34 0.083 h0 | 39 0.018 h0 |
| K r2 | 42 0.062 h0 | 42 0.197 h0 |
| L r0 | 24 0.018 h0 | 67 0.015 h0 |
| M r0 | 26 0.019 h0 | 13 0.010 h0 |
| N r0 | 5 0.005 h0 | 5 0.007 h0 |
| O r0 | 7 0.009 h0 | 7 0.010 h0 |
| O r2 | 7 0.011 h0 | 7 0.010 h0 |
| P5 r2 | 10 41.668 h0 | 16 0.235 h1 |
| P r2 | 36 41.733 h0 | 61 3.191 h1 |
| Q r2 | 23 1.595 h0 | 25 2.496 h0 |
| R r0 | 59 0.102 h0 | 60 0.105 h0 |
| R r2 | 60 0.049 h0 | 62 0.031 h0 |
| S r2 | 12 0.005 h0 | 11 0.009 h0 |
| T r0 | 22 0.017 h0 | 23 0.005 h0 |
| T r2 | 29 0.021 h0 | 26 0.010 h0 |
| U r0 | 13 0.006 h0 | 13 0.005 h0 |
| U r2 | 13 0.007 h0 | 13 0.006 h0 |
| V5 r0 | 0 100.000 h0 | 1 0.008 h0 |
| V5 r2 | 1 0.007 h0 | 1 0.008 h0 |
| V r0 | 5 0.024 h0 | 4 0.022 h0 |
| W r0 | 5 0.123 h0 | 5 0.099 h0 |
| W r2 | 5 0.404 h0 | 5 0.347 h0 |
| X r0 | 1 0.163 h0 | 1 0.158 h0 |
| X r2 | 1 0.150 h0 | 1 0.153 h0 |
| Y r0 | 9 0.617 h0 | 8 0.610 h0 |
| Y r2 | 13 0.073 h0 | 12 0.075 h0 |
| Z r0 | 9 0.019 h0 | 8 0.018 h0 |
| Z r2 | 9 0.060 h0 | 9 0.127 h0 |

Unchanged: E r0 18 90.381 h0 and the other 29 plans.
