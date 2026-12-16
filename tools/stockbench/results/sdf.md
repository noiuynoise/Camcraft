# RESULT: `sdf` (coarse signed-distance grid) and `sdfc` (the same + a "may stand" bit a cell)

Code: `src/sdf.rs` (both models), `src/bin/diag.rs` (worst stations), `src/bin/exact.rs` (brute-force exact loads
for a recorded plan), `cmp.py` (error statistics of an out/*.f64 against another). Full tables: `tables/`.
Harness, dense model and cases are untouched.

## The model
- A node every h = D/arg holds an f32 phi = signed distance to the stock boundary (> 0 in stock), clamped to +-3 cells.
  The boundary is the zero set of the bilinear interpolant.
- new: phi = signed distance to the polygons (band about the edges + a scanline for the sign).
- cut: phi = min(phi, dist(node, chord) - r) on the nodes within r + 3 cells; nodes deeper than 3 cells get the clamp without a sqrt.
- load: walk the leading half-rim at h/4 (longer steps where |phi| says the boundary is far), bisect each in/out
  change, sum r (sin t2 - sin t1) over the in-stock arcs.
- mark/undo/keep: a log of (node index u32, old f32), 8 bytes a changed node; undo pops it. Tested (`cargo test`).
- clear(a, b, rad): false if a node in or within one cell of the capsule has phi reaching into it. area(): whole
  cells + a 4 x 4 count of the interpolant in mixed cells.
- `sdfc`, the conservative variant: + 1 bit a cell, "stock may stand here", set where the cell meets the initial
  stock and cleared only when ONE capsule covers all four of its nodes (what the dense safe layer does). A rim point
  in a flagged cell reads as stock if the interpolant is > -0.15 h, or if the cell cannot locate a boundary: its four
  nodes are all outside (stock smaller than a cell) or its gradient is < 0.95 (two boundaries within a cell).
  The bit's changes go in the same undo log (16 bytes a changed word).

## Reference caveat (please read)
I computed exact loads for `s` and `q` by brute force (`exact.rs`: a rim point is stock iff inside the outline and
further than r from every chord cut before the read; 1500 rim points + bisection). Against it:
- dense D/2000 on `s`: mean +0.038, p99 +0.086, high-most +0.668, and ONE station (1395) reads 0.111 % of D LOW
  (I checked that station separately with 40000 rim points: exact 3.960, dense-2000 3.850). So "at most 0.03 % high"
  holds on walls but not near thin leftovers, and the D/2000 run is not strictly never-low. Possibly the designed
  3 um edge film rule in grid.rs; I did not investigate.
- dense D/500 on `s`: low-most -0.007, mean +0.150, p99 +0.329, high-most +2.860. On `q`: low-most -0.021,
  mean +0.276, p99 +1.437, high-most +3.504.
All "vs exact" numbers for the plans below use out/exact-s.f64 and out/exact-q.f64, not the dense references.

## Accuracy, plain `sdf` (% of D, negative = LOW)
| case | 50 cells/D | 100 | 200 |
|---|---|---|---|
| wall:1.464:0, low-most / high-most | -0.094 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 |
| wall:1.464:17 | -0.123 / 0.000 | -0.007 / 0.000 | 0.000 / 0.000 |
| wall:0.3:17 | -0.049 / 0.000 | -0.002 / 0.000 | 0.000 / 0.000 |
| wall:0.05:17 | -0.019 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 |
| film:0.3:17, low-most (p1) | -12.586 (-2.100) | -3.713 (-0.493) | -0.081 (-0.055) |
| film:0.05:0, low-most (p1) | -5.793 (-1.901) | -5.793 (-1.901) | -0.651 (-0.242) |
| film:0.05:0, area the field holds (true 1.8 mm2) | 0.000 | 0.000 | 1.123 |
| plan s vs exact: low-most / p1 / mean / high-most | -5.196 / -1.060 / -0.127 / +0.247 | -3.062 / -0.442 / -0.020 / +0.116 | -1.249 / -0.166 / -0.005 / +0.113 |
| plan s: stations LOW by > 0.1 % / > 0.5 % (of 26320) | 10474 / 1365 | 1321 / 36 | 511 / 4 |
| plan q vs exact: low-most / p1 / mean | -6.769 / -1.522 / -0.091 | -3.090 / -0.785 / -0.040 | -0.863 / -0.348 / -0.015 |
| plan q: stations LOW by > 0.1 % / > 0.5 % (of 29973) | 2965 / 2262 | 2360 / 699 | 1920 / 127 |

What happens:
- Smooth edges: as promised. A wall is located to < 0.001 mm at 100 cells/D (5 x coarser than dense, and without
  dense's +0.06..+0.30 % bias). At 50 it reads up to 0.12 % LOW.
- Films: a film thinner than a cell has no node in it (0.05 mm film at h = 0.2 and 0.1: the field holds NO stock,
  area 0, every read is 0, the whole film load is missed: -5.8 % at these stations). A film of 1.5 cells (0.3 mm at
  h = 0.2) is a string of beads: -12.6 %. Even at 3 cells thick (0.3 mm at h = 0.1) the head-on read is 3.7 % low,
  because the field shaves the film's faces a little and a tangent contact turns a small thickness error into a
  large width. It takes ~6 cells of thickness (0.3 mm at h = 0.05) to get under 0.1 %.
- Plan s: never high (the +0.1..0.25 is one station), low nearly everywhere a second boundary is within a cell or two
  of the rim. The worst stations (diag) are all in the last walks (stations 23386..26182 of 26320: the clean-up passes
  along the part walls at x = +-20, y = 5), i.e. on the thin leftovers, as guessed: -3.06, -1.99, -1.94, -1.71 % at
  100 cells/D on loads of 3..14 %. The broad shoulder (thousands of stations 0.05..0.5 % low) is ordinary passes
  where the rim crosses the cusp between two earlier passes: min() of two smooth fields has a kink there and the
  bilinear interpolant rounds the stock's tip off.
- So plain `sdf` breaks the planner's one rule exactly where the job ends up: NOT usable alone as the load oracle.

## Accuracy, `sdfc` (bit + gradient test + 0.15 h bias)
| case | 50 cells/D | 100 | 200 | dense 500 |
|---|---|---|---|---|
| wall:1.464:17, low-most / mean / high-most | +0.088 / +0.367 / +1.069 | +0.028 / +0.148 / +0.155 | +0.013 / +0.074 / +0.075 | +0.060 / +0.185 / +0.260 |
| wall:0.05:17 | +0.144 / +0.296 / +0.300 | +0.097 / +0.148 / +0.150 | +0.042 / +0.074 / +0.075 | +0.100 / +0.211 / +0.300 |
| film:0.3:17, low-most / p99 / high-most | 0.000 / +5.146 / +14.461 | 0.000 / +2.428 / +7.740 | 0.000 / +0.543 / +5.423 | 0.000 / +1.230 / +7.600 |
| film:0.05:0 | 0.000 / +5.743 / +20.358 | 0.000 / +1.857 / +12.143 | 0.000 / +0.973 / +8.594 | 0.000 / +1.299 / +9.000 |
| plan s vs exact: low-most / mean / p99 / high-most | 0.000 / +0.421 / +1.366 / +5.704 | 0.000 / +0.154 / +0.534 / +3.846 | 0.000 / +0.070 / +0.133 / +2.429 | -0.007 / +0.150 / +0.329 / +2.860 |
| plan s: stations HIGH by > 0.5 % / > 1 % | 6845 / 1198 | 343 / 38 | 14 / 2 | 42 / 10 |
| plan q vs exact: low-most / mean / p99 / high-most | 0.000 / +0.772 / +4.746 / +12.223 | 0.000 / +0.347 / +2.225 / +7.900 | 0.000 / +0.157 / +0.924 / +2.149 | -0.021 / +0.276 / +1.437 / +3.504 |
| plan q: stations HIGH by > 0.5 % / > 1 % | 16973 / 8218 | 7289 / 1703 | 1200 / 187 | 7453 / 1314 |

- It rescues the rule on everything measured: no station of s, q, the walls or the films reads low at 50, 100 or 200.
- This is MEASURED, not proven. With the bias at 0.05 h, `s` still read 0.174 % (50), 0.049 % (100), 0.031 % (200)
  low; halving the rim step and turning the skipping off did not change that (so it is interpolation error in cells
  the gradient test passes, not sampling), and 0.15 h removed it on these two plans. A different plan could need
  more. The bit itself is sound by construction (a cell is cleared only when one capsule holds its four corners, and
  a capsule is convex); the interpolant in "trusted" cells is the part with no proof.
- The price: wherever the field cannot be trusted the cell reads whole, so a film reads as whole COARSE cells. At
  100 cells/D films and plan q read about as high as dense 500 or worse (film 0.05: +12.1 vs +9.0; q p99 +2.2 vs
  +1.4); at 50 it is far worse (the planner would give up on films earlier and leave more slivers). At 200 it is
  better than dense 500 on every row.
- Known nuisance, not measured separately: a cell covered by two capsules together but by neither alone keeps its bit
  (phantom stock of up to a cell at cusps) until a later cut covers it. It only ever reads high.
- area() uses the field only, so stock the field cannot hold is not counted (film:0.05 reports 0 mm2 at 50 and 100).
- The other variant in the brief (two fields: distance to the cut boundary and to the outline, min at read time) was
  NOT tried. It would sharpen outline-vs-cut cusps only; cut-vs-cut cusps and films between passes, which dominate
  the errors above, would be unchanged.

## Speed and memory
Timings from run_all on a shared 4-core machine (load average ~4 during my runs, so +-30 %; dense was measured
elsewhere at 8-9 us/read, 35-50 us/cut). us/read, us/cut on plan s; rotated wall for comparison:
| | sdf 50 | sdf 100 | sdf 200 | sdfc 50 | sdfc 100 | sdfc 200 | dense 500 |
|---|---|---|---|---|---|---|---|
| read, plan s | 3.5-4.4 | 6.0-6.5 | 12.9-13.2 | 4.5-5.1 | 7.3-8.8 | 15.9-18.2 | 9.9 |
| cut, plan s | 19-25 | 37-41 | 89-92 | 23-26 | 39-51 | 106-117 | 50.6 |
| peak MB, plan s (grid + undo log of a 12k-station walk) | 22 | 47 | 103 | 24 | 52 | 117 | 134 |
| peak MB, plate:3:300 | 99 | 389 | 1544 | 102 | 402 | 1593 | 929 |
- Read and cut are both O(arg): the rim is pi/2 arg cells long; a cut touches the ring of ~6 cells about the capsule
  rim, ~pi arg 6 nodes. So at equal accuracy class (sdfc 200 vs dense 500) this mock-up is ~2 x SLOWER than dense on
  both; at 100 it is about level. Not tuned (no SIMD, f64 sqrt a node), maybe 2 x is available.
- Memory is 4 bytes a node over the bounding box = 32 bits per h^2, against dense's 3 bits per (D/500)^2: 10.7 x more
  per cell, so break-even is at 153 cells/D. 100 cells/D: 0.43 x dense; 200: 1.7 x dense. i16 nodes would halve it
  at no real loss (not done); i8 (h/32 steps) would quarter it but its rounding is the size of the 0.05-0.15 h
  effects above (not tried). Like dense it scales with the bounding box, not the stock: the "thin band hundreds of
  mm long" Z-level case is no better here without tiling.
- Undo log: 8 bytes a changed node, ~1.6 / 3.3 / 7.5 KB a 0.1 mm cut at 50 / 100 / 200 (dense: ~10 KB a cut on the
  same plan), because every node in the leading half-ring deepens a little on every step. keep() drops it. Fine.

## Awkward / broken
- Thin films and slivers (the end of every job): plain field loses them; sdfc reads them as whole coarse cells.
- Cusps between passes: plain field rounds the tips (low); sdfc reads the kink cells whole (high by up to ~a cell).
- Many small pieces: a piece under a cell is invisible to the field, held only by the bit.
- The never-low property of sdfc rests on a tuned bias (0.15 h) verified on two plans.
- Long jobs: no drift (min() of exact distances, no re-initialisation), memory constant apart from the log.

## Verdict
- Plain distance field as the planner's load oracle: NO. It is superb on smooth walls (exact at 100 cells/D) and
  wrong in the unsafe direction on films and cusps: up to 3-5 % of D low on real plans at 50-100 cells/D, still
  1.2 % low at 200, and a sub-cell film simply does not exist.
- With the may-stand bit: it is never low on everything measured, but then it is a coarse bit grid with a distance
  field for anti-aliasing the smooth parts. To match dense 500 on films and plan tails it needs ~200 cells/D, where it
  costs ~2 x the time and 1.7 x the memory of dense. At 100 cells/D it is level on time, 0.43 x on memory, better on
  walls and worse on films/slivers (which is where the planner gives up). It does not fix the 929 MB plate (389 MB at
  100, 1.5 GB at 200).
- Usable only as a cheap first estimate (sdf 50: 2-4 us/read, tiny) with something exact behind it, and for
  `clear()` / link checks against smooth walls. As a replacement for the dense grid: not worth it.
