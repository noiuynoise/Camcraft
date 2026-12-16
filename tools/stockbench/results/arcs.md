# arcs: the stock as an exact union of capsules, no grid

## What it is
- Stock = initial region minus the union of the radius-r capsules of every cut chord. Nothing is rasterised.
- `load` is closed-form. Rim and capsules share the radius r, so one capsule covers exactly ONE arc of the rim
  (its ends: the rim's crossing with the chord's offset line if the foot is on the chord, else the end of an
  end-disc arc of half-angle acos(d/2r)). Arcs are clipped to the leading half, mapped to s = sin(theta) = l/r and
  subtracted from [-1, 1]; the rest is split at the rim's crossings with the region's edges, each piece kept if its
  midpoint is in the region.
- Chords are filed in a hash of cells of side r; a read visits the cells within 2r (about 25 to 36 cells).
- arg is bit flags: 1 = merge near-collinear consecutive chords (1 micron), 2 = drop buried chords, 4 = early out.
  **arg 0 is the exact model and the oracle.** Code: `src/arcs.rs`; checker: `src/bin/arcscheck.rs`;
  undo/clear check: `examples/dbg.rs`.

## run_all.sh arcs 0 (run alone, 4 cores)
```
arcs (exact capsule union) | case wall:1.464:0 | stations 1200 | build 0.000 s | load 6.15 us/read | cut 0.24 us/cut | total 0.01 s | peak 0.20 MB | area left 2282.235 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case wall:1.464:17 | stations 1200 | build 0.000 s | load 11.37 us/read | cut 0.40 us/cut | total 0.01 s | peak 0.20 MB | area left 2282.924 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case wall:0.3:17 | stations 1200 | build 0.000 s | load 12.19 us/read | cut 0.47 us/cut | total 0.02 s | peak 0.20 MB | area left 2376.047 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case wall:0.05:17 | stations 1200 | build 0.000 s | load 9.20 us/read | cut 0.39 us/cut | total 0.01 s | peak 0.20 MB | area left 2396.004 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case film:0.3:17 | stations 600 | build 0.000 s | load 9.45 us/read | cut 0.38 us/cut | total 0.01 s | peak 0.10 MB | area left 9.007 mm2
   vs exact: n 600  low-most -0.000  p1 -0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case film:0.05:0 | stations 600 | build 0.000 s | load 7.57 us/read | cut 0.33 us/cut | total 0.00 s | peak 0.10 MB | area left 1.485 mm2
   vs exact: n 600  low-most -0.000  p1 -0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case plate:3:300 | stations 3120 | build 0.000 s | load 2.27 us/read | cut 0.21 us/cut | total 0.01 s | peak 0.41 MB | area left 89775.000 mm2
   vs exact: n 2909  low-most +0.000  p1 +0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
arcs (exact capsule union) | case s | stations 26320 | build 0.000 s | load 83.83 us/read | cut 0.42 us/cut | total 2.22 s | peak 3.27 MB | area left 0.000 mm2
   vs /home/user/stockbench/out/dense-2000-s.f64: n 26320  low-most -0.668  p1 -0.086  mean -0.038  p99 -0.003  high-most +0.111  rms 0.043  (% of D; negative = read LOW)
arcs (exact capsule union) | case q | stations 29973 | build 0.000 s | load 303.77 us/read | cut 0.56 us/cut | total 9.12 s | peak 3.31 MB | area left 1.270 mm2
   vs /home/user/stockbench/out/dense-500-q.f64: n 29973  low-most -3.504  p1 -1.438  mean -0.276  p99 +0.000  high-most +0.021  rms 0.441  (% of D; negative = read LOW)
```
Oracle files: `out/arcs-0-s.f64`, `out/arcs-0-q.f64` (and one per synthetic case).

## Accuracy
- Walls and plate: max |load - exact| is 3e-17 to 5e-16 of D. film:0.05:0: 1.2e-15.
- film:0.3:17: 1.7e-8 of D at ONE station (252), where the far face of the film is exactly tangent to the rim. The
  case rotates its stations by 17 deg, a 1e-15 mm rounding of position becomes sqrt(2r * 1e-15) = 1e-7 mm of l at a
  tangency. This is the case's edge effect, not the model; all other stations are at 1e-15.
- A real bug found and fixed on the same case: at the station where the NEAR face is tangent, the midpoint test of
  the single interval [-1, 1] fell on the tangent point itself and rounding called the whole rim "in stock"
  (load 1.0 instead of 0). Fix: a rim that misses an edge by less than 1e-9 still splits the interval there.
- Independent check (`arcscheck`): against a brute-force measure (20000 samples of l, every chord tested, no
  buckets, no arcs) at 689 stations of `s`, including every station that differs from the reference by more than
  0.08 % of D: max difference 4.9e-5 of D, which is the sampling resolution (5e-5). The brute force shares the
  definition of the stock (capsule union) but none of the arc code.
- `s` vs dense D/2000: arcs reads below it nearly everywhere as expected (mean -0.038, p1 -0.086, p99 -0.003 % of D)
  BUT two things do not fit the README's "at most ~0.03 % high": the dense-2000 reference is up to 0.668 % of D
  above the exact value (stations 1222, 24501-2, 4414), and arcs is ABOVE it at a few stations, by up to +0.111 %
  (station 1395: arcs 0.039612, brute force 0.039600, dense-2000 0.03850). The brute force sides with arcs both
  times. I read the +0.11 as the dense measure's own quantisation (about 1000 samples across the travel = 0.1 % of
  D a sample), i.e. the dense reference can read LOW by one sample. I did not dig into the dense code to confirm.
- `q` vs dense D/500: the dense grid is up to 3.5 % of D high (p1 1.44 %).

## Cost growth: the open question (numbers, each run alone)
| arg | what | s: us/read | s: chords seen/read | q: us/read | q: chords seen/read | error vs arg 0 (% of D) |
|---|---|---|---|---|---|---|
| 0 | as is | 83.8 | 1250 | 303.8 | 2156 | 0 |
| 4 | early out when the half-rim is fully covered | 85.1 | 1250 | 207.0 | - | 0 (identical loads) |
| 1 | merge collinear, 1 micron | 17.3 | 234 | 177.2 | 1617 | s: -0.030 .. +0.028, q: -0.003 .. +0.045 |
| 2 | drop buried chords | 27.2 | - | 38.5 | - | s: 0 .. +0.310 (phantom stock), q: 0 |
| 3 | merge + drop | 7.6 | 140 | 18.2 | 314 | s: -0.030 .. +1.048, q: -0.003 .. +0.045 |
(dense baseline: 8-10 us/read, 35-54 us/cut. The us/read of args 2, 3 exclude the sweeps, which are booked to cut:
arg 2 costs 90-94 us/cut, arg 3 9-20 us/cut. Earlier runs of args 2/3 with another process on the machine gave
6.9-11 us (s) and 14-23 us (q): treat those two rows as +-30 %.)

- **Unpruned, read time is not usable**: about 65-140 ns a chord, 1250 to 2150 old chords within 2r, so 84 us (s) and
  304 us (q) a read, 9x and 34x the dense grid, and it is proportional to how many passes overlap within 2r (stepover
  and path shape), not to job size: the buckets do bound it. Synthetic single-pass cases read in 2-12 us.
- Early out (2) is exact but only helps reads that end at zero load: nothing on `s`, -32 % on `q`.
- Merging (1): 26329 chords become 5671 on `s` (4.8x faster), 29990 become 16237 on `q` (curved passes: 1.7x). Error:
  the cut region moves by at most 1 micron (Hausdorff), either way, but the LOAD error is larger where the rim
  grazes the frontier: measured -0.030 % of D low (3 micron of l) worst on `s`. Merged chords are capped at 8r long.
- Dropping buried chords (3), as implemented: every 256 cuts and at `keep`, a chord is dropped when its capsule's
  outline (two half-circles by the same arc code, two sides by segment/capsule clipping) and its axis lie in other
  capsules or outside the region. Drops are logged, so they are undoable. Live chords at the end: 1212 of 26329
  (`s`), 1801 of 29990 (`q`). **This test is not sufficient and I measured the consequence**: with passes ~2r apart,
  a strip between outline and axis can be covered by nobody else, and dropping the chord resurrects it as phantom
  stock: `s` ends with 3.8 mm2 (arg 2) / 6.9 mm2 (arg 3) of stock that was cut, and reads up to +0.31 % / +1.05 %
  of D high at a few stations (p99 unchanged). Never low. `q` is unaffected. The exact criterion is "outline covered
  AND no exposed piece of any OTHER capsule's outline inside this capsule"; that is quadratic in the neighbours as
  a local test and I did not implement it. So arg 2/3 are evidence of the achievable speed, not a correct model.

## undo, keep, clear, area
- `mark` = length of an op log (Push / Extend(old end) / Drop(id)); `undo` pops it: truncates the chord list and
  removes ids from the buckets, un-extends merged chords, re-files dropped chords. Checked on `s` (examples/dbg.rs):
  undo of 3000 cuts takes 0.18 ms (arg 0), 0.47 ms (arg 1), 0.64 ms (arg 3); reads afterwards are bit-identical to
  a model that never made the cuts, for args 0, 1, 3. The log is 24 bytes a cut; `keep` clears it.
- `clear(a, b, rad)` is SAMPLED: lattice points of the capsule at a pitch of D/100 (at most rad/4), each point tested
  exactly (in region and farther than r from every chord). Stock thinner than the pitch can be missed; it never
  reports stock that is not there. An exact version would generalise the arc code to a rim of radius != r (still
  one arc per capsule) plus the two straight sides, plus an interior check. Only smoke-tested (one free, one blocked).
- `area()` is APPROXIMATE: a 400 x 400 point lattice over the bounding box (reads 0.000 on `s` where dense reads
  0.185: slivers thinner than the lattice are not seen). Do not use it for comparison.

## Memory and scaling
- 64 bytes a chord + 4-byte bucket entries + stamps: 3.3 MB for 26-30k chords; plate 3 mm / 300 mm: 0.41 MB vs
  929 MB dense. Independent of D and of stock size; linear in path length (arg 0), so a long job (10^6 chords) is
  ~120 MB unless chords are dropped. Dropped chords leave tombstones in this mock-up (not compacted).
- Read time does not depend on stock size. It scales with the chords within 2r: (passes within 2r) x (4r / chord
  length), so it grows with D at fixed stepover-in-mm and chord pitch, and with small stepovers.
- The region is brute force in this mock-up: every read tests all polygon edges for crossings and runs
  point-in-polygon per remaining piece (fine at 80 edges, not at 10^4; needs its own buckets).

## What breaks or is awkward
- Thin films and cusps are where it is best: exact, no cell-size effect (films read 1e-15, dense +7.6 / +9 %).
- Tangencies (rim grazing a face or a capsule) are ill-conditioned by nature: 1e-15 in position is 1e-8 of D in load.
- Closed/open: a point exactly r from a chord counts as cut; a cutter re-reading exactly on an old chord end is
  decided by rounding.
- Many small pieces: no cost. Long jobs: memory and the per-read chord count need a correct "drop buried".
- Interior mutability (stamps) makes `load` non-thread-safe as written.

## Verdict
As an oracle: yes, use arg 0. It is exact to float precision, validated three ways, and it already shows that the
dense D/2000 reference is not within 0.03 % of D everywhere (up to 0.67 % high, 0.11 % low).
As the production stock: not as is. Reads are 9-34x slower than the dense grid on the recorded plans. Merging is
cheap and bounded but only wins on straight passes. Dropping buried chords brings reads to dense-grid speed
(7-18 us) at 1/50 of the memory, but my drop test is unsound (phantom stock, reads high) and its sweeps cost 9-90 us
a cut. A production version needs the frontier itself as the data structure (the boundary of the union as a chain
of arcs and segments, updated per cut, which makes "buried" exact and free), an exact `clear`, and bucketed region
edges. That is a different, larger piece of work than this model.

Timebox: slightly over (about 35 minutes, 10 of them a brute-force checker run).
