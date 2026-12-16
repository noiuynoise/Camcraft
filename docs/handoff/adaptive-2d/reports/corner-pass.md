# corner-pass (DH): on HOLD, WIP commit
Branch adaptive-2d/corner-pass, base a6d993462. Code: zones/corner.rs (passes), min_turn.rs (kept note / CornerLeft), pocket_air_seat.rs, sim/verify/warning{,_text}.rs (CornerLeft arm only). Decision: docs/decisions/adaptive-2d-corner-pass.md.
Leftover within the tool's reach, 10 mm tool, limit 15.4% (pin measure; before -> after):
- Y, AN (90 deg, on the grid) 4.86/4.87 -> 0.82 mm2, 0.16 mm thick, 9 passes. Open pocket: 0.82 in each of 2 corners.
- 90 deg turned 45 deg to the grid ("faces 90"): -> 1.04 mm2, 10 passes: over the 1 mm2 floor, so warned. 120 deg: 0.67 -> 0.21, 2 passes. 60 deg ("faces 60"): 12.8 -> 2.3 mm2, 17 passes, warned.
- "notch 60/90" (skin all round, turned): a floor link is often not found; on the last settings 60 took 0 passes (12.5 stays). p3-film's land.rs is expected to fix this, NOT shown.
Load: planner reading <= 15.4% everywhere without a minimum radius. Exact-region reading of the corner passes: 2 to 11% (evidence for finer cells).
Cells D/240 and D/360 (first version, coarser arcs): 1.0-1.3 mm2 stays, so finer cells alone did not show a gain there; not measured with the present arcs.
Minimum radius: 1 and 2 mm on Y and on 90 deg need no corner passes; kept stock 2.319 (1 mm) and 5.101 mm2 (2 mm).
FOUND: plans with a minimum radius are slow with no corner pass in them: Y 88 s at 2 mm, 264 s at 1 mm. So ACC-4's 735 s is probably not the corner passes; ACC-4 itself not measured.
FOUND: faces 90 and 60 at a 1 mm radius read 15.7% / 16.4% on the fresh stock, over the 15.4% limit (the gate would refuse them). No corner pass in those plans.
Plan time, motion level (before -> after, noisy machine): Y 1.30 -> 0.87 s, AN 5.29 -> 3.26 s. ACC-2 and a large part: not measured.
Unchanged digests on the first version: every sheet fixture but A, B, C, D, E5, E5t, Y, AN (those have the crescent). Not re-run on the final settings.
Left: run the pins, the app test (turn.rs, ACC-4 thin), clippy; ACC-2 / ACC-4 / large part times; digests again; merge p3-film and re-run the notches.
