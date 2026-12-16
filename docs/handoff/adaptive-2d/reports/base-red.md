# base-red

Branch `adaptive-2d/base-red` from 1722dc1c1, head ee7d89e3d, 4 commits. Logs: `<scratch>/base-red/` (dump1.log: base; fix1.log: first fixes; final.log, clippy.log: final head).

| Group | Cause | Commit |
|---|---|---|
| hole rings (2) | (a) wrong role. Arc from the helix bore onto the first ring cuts 2 to 3 mm of standing stock, was `Lead`; its straight twin is `Cut` already | e5968bfaa |
| pocket3d_troch 3, pocket3d_trochoid 3, adaptive_trochoid 8, carried_stock_entry 1, predrilled adaptive 1 | (a) wrong role. Wall feed takes the 3 mm cusp between loops, was `Lead`; the engagement limit measures it with the arcs | cfb69a012 |
| thread_mill_rim 6, thread_bore_mouth 2 | (b) wrong stock. V2 read the raw block (8 to 10 mm) over a hole the Bore ahead had opened; re-read on the sure grid | 13c7aad18 |
| predrilled typed 1 | (c) real. D4 tool without centre teeth plunged beside a film 0.010 to 0.014 mm wide, 4 mm deep; now goes down where its whole disc is clear and feeds over | ee7d89e3d |
| blind_slot 1, open_band 3, zero_margin_island 3, pinch 1 | (c) real. Links shave thin full-depth films | left to p3-verify, below |
| open_band `outside_ends` 1 | not V1/V2, see the end | open |

Judgement to check: the hole-ring arc peaks at 180 degrees of engagement (full slot, 2 mm deep) where its ring reads 164.5. Circular limits neither. `Cut` is what it does; it is not a light move.

## For p3-verify: link films its proof does not cover yet (cause c, left to that branch)

All are `FloorLink` moves of a tool of radius 5 that shave real, full-depth stock sideways. "Width" is the smallest amount the
disc must be drawn in (tried: 0.0175, 0.03, 0.05, 0.08 mm) before the link reads clear; V1 itself already draws it in 0.01 mm.
p3-verify passes `stock: None` in `adaptive/lift.rs` and `adaptive/air_links.rs`, so the exact proof is off for these CLOSED plans:

| Test | Link | Stock it meets | Width |
|---|---|---|---|
| blind_slot `blind_slot_pocket_family_cuts_from_end_wall_to_stock_edge` | (2.650,-5.461,10.3) to (2.651,-2.277,10.3), then the ramp down to the floor | at (7.640,-4.930), 9.7 mm deep | 0.03 to 0.08 |
| open_band `two_open_slot_edges...`, `..._at_auto_keeps_the_auto_plan...` | (-2.774,27.250,15.3) to (-2.775,19.664,15.3) | at (-7.764,24.332), 4.7 mm deep | 0.05 to 0.08 |
| the same two | ramp down (2.648,-5.329,15.36) to (2.648,-4.737,15.0) | at (7.638,-5.132), 0.06 to 0.12 mm a step (its own trace) | mostly 0.0175 |
| open_band `the_extension_moves_the_open_ends...` | ramp down (2.648,-5.527,15.24) to (2.648,-4.737,15.0) | at (7.638,-5.329), 0.06 mm a step | mostly 0.0175, some to 0.08 |

Zone plan (the proof is on there, `stock: Some`), for a check after it compiles:
- adaptive_zero_margin_island, 3 tests: e.g. (-35.208,-19.458,10.3) to (-26.389,-19.934,10.3), 4.7 mm deep, width 0.0175 to 0.08.
- adaptive_pinch, 1 test, 5 findings: e.g. (-10.225,-12.375,5.3) to (-9.175,-12.475,5.3), 4.7 to 4.96 mm deep, width 0.0175 (4) and 0.03 (1).

A width of 0.0175 is the same number as p3-verify's `LINK_SIDE_FILM`. Those links sit on its limit, so they can pass or fail there by rounding.

Not a film: open_band `an_adaptive_band_at_outside_ends_with_the_route_budget_named` fails on the untouched base too. It expects the note
"found no route through the cleared floor"; the zone plan now lands its links and no such note is written. Neither V1 nor V2 is in it.
