# arcfront: the exact boundary of the stock, segments and arcs (phase 1)

Design: "Exact arc stock model design" (Claude Doc), phase 1. Code: `src/arcfront.rs`. Oracle: `src/eroded.rs`.
Checker: `src/bin/arcfrontcheck.rs`. Named tests: `tests/arcfront.rs`.

## What it is
- The stock's boundary held as a soup of oriented pieces (outline segments, capsule sides, capsule end-cap arcs),
  each knowing which side is stock. No loops, no neighbours. Pieces are immutable: a trim kills a piece and adds
  what survives, so the undo journal only records adds and kills (one u32 each).
- Index: a hash of buckets of side r/2 (`arg` sets the side as a fraction of r). Memory follows the front's length.
  Outline edges are split at build into pieces of at most 8 r.
- Every stock-or-air decision is `depth` (signed distance to the nearest piece) at an interval's MIDPOINT, never a
  crossing count. Curves are also split where they graze a piece (within 1e-6 mm) or meet one's end.
- `load`: the leading half-rim split where it meets the boundary of the stock ERODED by EPS_READ (each piece moved
  EPS_READ toward stock), intervals classified by depth > EPS_READ, summed as r (sin t1 - sin t0) / 2r. Midpoints
  are classified from the pieces already gathered for the rim.
- `cut`: old pieces trimmed where closer than r - EPS_CUT to the chord; candidates (two sides and the end cap, plus
  the start cap when not chained) kept where they are in old stock. All geometry runs on the old front, then kills
  and adds are applied. `clear` is exact (closed-form distances). `area` is kept by Green's theorem.

## The read's definition (advisor ruling, 2026-12-16)
The read is the load on the stock ERODED by EPS_READ = 1e-7 mm: a rim point counts only when it is deeper than that.
The doc's first bound ("low by about 1e-8 of D") assumed transversal crossings. Where the rim is nearly concentric
with a surviving cap, a film thinner than EPS_READ can run along a long stretch of rim. Plan Q has 100 such stations,
with films 0 to 8e-8 mm thick reading up to 4.09e-3 of D on the true measure. Reading them as air is right
(0.08 nm of metal). So the differential runs against the eroded oracle (capsules tested at r + EPS_READ, outline
inset by EPS_READ), and eroded vs true is reported apart. EPS_CUT, EPS_READ and EPS_LEN are as in the doc.

## run_all.sh arcfront 0 (run alone, 4 cores)
```
arcfront (exact segment/arc front, bucket 0.50 r) | case wall:1.464:0 | stations 1200 | build 0.000 s | load 2.40 us/read | cut 7.31 us/cut | total 0.01 s | peak 0.30 MB | area left 2282.880 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case wall:1.464:17 | stations 1200 | build 0.000 s | load 2.63 us/read | cut 8.28 us/cut | total 0.01 s | peak 0.30 MB | area left 2282.880 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case wall:0.3:17 | stations 1200 | build 0.000 s | load 2.93 us/read | cut 8.80 us/cut | total 0.01 s | peak 0.30 MB | area left 2376.000 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case wall:0.05:17 | stations 1200 | build 0.000 s | load 2.70 us/read | cut 8.29 us/cut | total 0.01 s | peak 0.30 MB | area left 2396.000 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case film:0.3:17 | stations 600 | build 0.000 s | load 2.86 us/read | cut 7.16 us/cut | total 0.01 s | peak 0.07 MB | area left 9.000 mm2
   vs exact: n 600  low-most -0.020  p1 -0.000  mean -0.000  p99 +0.000  high-most +0.000  rms 0.001  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case film:0.05:0 | stations 600 | build 0.000 s | load 1.91 us/read | cut 5.46 us/cut | total 0.00 s | peak 0.07 MB | area left 1.500 mm2
   vs exact: n 600  low-most -0.000  p1 -0.000  mean -0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case plate:3:300 | stations 3120 | build 0.000 s | load 2.37 us/read | cut 6.31 us/cut | total 0.03 s | peak 1.15 MB | area left 89868.240 mm2
   vs exact: n 2909  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case s | stations 26320 | build 0.000 s | load 4.56 us/read | cut 13.62 us/cut | total 0.48 s | peak 8.64 MB | area left 0.393 mm2
   vs out/dense-2000-s.f64: n 26320  low-most -0.668  p1 -0.086  mean -0.038  p99 -0.003  high-most +0.111  rms 0.043  (% of D; negative = read LOW)
arcfront (exact segment/arc front, bucket 0.50 r) | case q | stations 29973 | build 0.000 s | load 3.08 us/read | cut 12.00 us/cut | total 0.45 s | peak 5.68 MB | area left 0.833 mm2
   vs out/dense-500-q.f64: n 29973  low-most -3.504  p1 -1.438  mean -0.276  p99 +0.000  high-most +0.021  rms 0.442  (% of D; negative = read LOW)
```
(The `vs out/dense-*` lines compare with grid references, which read high by design. Accuracy is the differential
below.) Also: t 4.62 us/read, 13.04 us/cut, 1.86 MB; acc-2 4.24 us/read, 12.28 us/cut, 10.18 MB.
The dense grid on the same machine, plan s: 6.95 us/read, 35.94 us/cut, 134 MB.
`plate:1:500` (1 mm tool, 500 mm plate): 1.73 us/read, 4.99 us/cut, 2.31 MB, exact (the grid refuses it).

## Against the acceptance table
| Property | Target | arcfront | |
|---|---|---|---|
| Read error vs oracle, low | 1e-7 of D | 3.0e-13 (Q), 6.2e-14 (ACC-2), 5.7e-14 (S), 2.2e-14 (T); synthetic <= 2.1e-14 | met |
| Read error vs oracle, high | 1e-6 of D | 2.7e-13 (Q), 8.5e-14 (T), 3.3e-14 (S), 2.1e-14 (ACC-2); synthetic <= 1.4e-14 | met |
| Time per read, S and Q | 3 us | S 4.5, Q 3.1 | missed, 1.5x on S |
| Time per cut, S and Q | 10 us | S 13.4, Q 12.0 | missed, 1.3x |
| Undo of a whole pass | under 1 ms | about 0.8 us a step: 1 ms is about 1,300 steps; a 5,000-step pass about 4 ms; the 24,025-step walk of S 18 ms | missed, about 4x for 5,000 steps |
| Memory, plan S | 2 MB | peak 8.6 MB, mostly undo history (see below); live front about 1,300 to 3,700 pieces, about 0.3 MB | missed, 4.3x |
| 1 mm tool on 500 mm plate | under 5 MB | 2.31 MB | met |
| `clear` | exact | exact (closed form) | met |

Differential numbers are reads at every station, at 8 planner-shaped poses per station, at the start of each step
(the rim exactly on the last cap) and after undo, all compared with the eroded oracle.

## Tests
- `arcfrontcheck <case> planner fuzz inv`: passes on s, q, t, acc-2 and all 7 synthetic cases. That is 263k to 365k
  reads per plan, 170 to 250 random undos per plan, 4 to 8 whole walks undone and replayed, and invariants after
  every cut: incremental area equals the full Green's sum, no live piece inside the capsule just cut, no unpaired
  piece end near the cut.
- Eroded vs true oracle, at the stations: s 5 differ by more than 1e-7 of D (worst 2.6e-7), t 10 (2.6e-7), acc-2 5
  (3.6e-7), q 277 (worst 4.09e-3). The thickest true film read as air (sampled) is 8.2e-8 mm, under EPS_READ, as it
  must be.
- `cargo test --release --test arcfront`: chained tangency, sharp turns (a full circle of 0.2 mm chords at a 0.5 mm
  turning radius, r = 5), rim on an old boundary (reads exactly 0), re-walked path (0, 1e-8, 1e-7, 1, 2 and 5
  microns), zero-length chord, film ends (head-on and along, 0 and 17 deg), topology changes (split, removed island,
  hole in bulk), outline vertices (reflex and convex), 800 random capsules on an outline with a hole, and `clear`
  against brute force at three radii. All pass, in about 22 s.

## Memory and undo
- The slab keeps every piece killed since the last `keep()`, because undo may revive it, and the journal holds 4
  bytes per add or kill plus 24 bytes per cut. `replay` calls `keep()` only at walk starts. S has 9 walks, the
  longest 24,025 steps, so the peak is that history: about 70k pieces of 72 bytes. The live front is a few thousand
  pieces. In the planner, which keeps at each final pass, the peak follows the longest pass.
- Undo costs one bucket refile or unfile per journaled piece, about 0.8 us a step. Most of it is hash-map work.

## What was awkward
- The plain `arcs 0` oracle is ill-conditioned with the rim exactly on a cap (it reads up to 0.15 high there). The
  eroded oracle inflates capsules by EPS_READ, so those reads are robustly 0, and arcfront agrees.
- Near-coincident caps crossing (re-walks 2 to 5 microns off) left 2.5-micron gaps. An old piece is killed by its
  deep midpoint, while the candidate beside it was shallower than EPS_CUT. Fix: a candidate in old stock within
  EPS_CUT is kept unless a surviving old piece already runs there.
- The doc's corner rule ("the piece whose direction makes the larger angle with the direction to p") is applied as
  the largest dot product of the inward tangent with unit(p - q). That is the piece p stands squarely beside. The
  other reading picks a piece whose side test is ill-conditioned, and it failed on the first synthetic case.
- The end-pairing invariant is checked as "at least one other end within 1e-6", not "exactly one". A piece barely
  longer than EPS_LEN puts two ends within 1e-6 of a joint. Ends met by a piece dropped under EPS_LEN are exempt.

## Verdict so far
Exact reads (to 3e-13 of D against the eroded oracle) at 1.5x the grid's read speed and 2.7x its cut speed on this
machine. The live front is about 0.3 MB, against 134 MB for the grid, and the 1 mm tool on a 500 mm plate runs in
2.3 MB. Read and cut time miss the targets by 1.3 to 1.5x. Memory in this replay and undo per pass miss by about 4x,
and both come from the undo history.

## For the planner seam (steer/stock-seam's `Stock` trait)
| Trait item | ArcFront | Exact? |
|---|---|---|
| `load_upto(cutter, c, u, most)` | `load_upto_r(c, u, cutter_r, most)`; also `Stock::load_upto` here | yes, early exit tested |
| `cut(a, b, rad) -> cleared` | `cut_rad(a, b, rad)`: any radius (bores r + rh), returns the area delta | yes |
| `clear(a, b, rad)` | closed form, EPS_READ room | yes |
| `at(p)` | `depth(p) > EPS_READ`, the read's own erosion | yes, vs eroded oracle |
| `margin()` | `margin(r)`: the grid's cell formula, TOL 0.02 clamped to D/1000 ..= D/500 (a planner tolerance; advisor) | as the grid |
| `pitch()` | `PITCH = 0.02` mm, the grid's own D/500 at D = 10 | NO: an exact front reads films of any thickness, so no pitch guarantees discrete reads meet them all |
| `mark/undo/keep`, `area`, `bytes` | as in the benchmark | yes |
| `squares(side, pad)` | `square_areas(side, pad)`: exact area per square from the front, on demand | exact in mm2; the trait's u32 counts in cell units are grid-shaped |
| `cell`, `standing`, `standing_safe`, `square` | not provided | grid-shaped, phase 4 replaces their uses |

Tests: `cargo test --release --test arcfront_seam` (cuts of any radius incl. reads by another cutter radius, the
early exit, `at`, cleared area per cut, squares against a lattice and with the outline on the squares' edges, and
50 laps of a 2 to 5 micron re-walk: area constant to 1e-9 mm2 over 47 laps, piece count flat at 379).

Per-step cost in the planner's read pattern (`stepbench <model> 0 <case>`: 9 candidates a step, 3 reads each with
the early exit at 0.15 of D, then one cut; run alone):
```
arcfront s: 22.8 reads/step | reads 94.55 us/step (4.15 us/read) | cut 14.26 us | step 108.81 us
dense    s: 22.5 reads/step | reads 155.96 us/step (6.93 us/read) | cut 37.58 us | step 193.54 us
arcfront q: 24.8 reads/step | reads 61.93 us/step (2.49 us/read)  | cut 11.68 us | step 73.61 us
dense    q: 24.0 reads/step | reads 176.72 us/step (7.36 us/read) | cut 44.62 us | step 221.34 us
```
(The bench's dense model has no early exit, so its reads are full reads.)
