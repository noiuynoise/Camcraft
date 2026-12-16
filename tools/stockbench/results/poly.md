# poly: the stock as boundary polygons, updated by polygon booleans (clipper2-rust 1.2.0)

Files: `src/poly.rs` (the model), `src/bin/polytest.rs` (extra checks quoted below), one line in `make`,
`clipper2-rust = "=1.2.0"` in Cargo.toml. `./run_all.sh poly 0` runs. Table: `out/poly-0.table.txt`.

## What the model is

- stock = committed polygons (Clipper paths with holes, integer coordinates, 1 unit = 1 nm) MINUS the exact
  capsules of a short list of pending chords.
- `cut` appends the chord. When 48 are pending, the oldest 24 are committed: Clipper inflates their open polyline
  by r (round joins and ends, arc tolerance = `arg` microns, default 1) and subtracts it in ONE boolean from the
  paths whose box it meets; then the edge index is rebuilt in full. `keep()` commits everything.
- `load` is ANALYTIC (no sampling): the leading half-rim is split wherever it crosses a committed edge (found
  through the index) or the boundary of a pending capsule; each piece is classified by one exact point test at
  its middle (in the polygons and not within r of a pending chord); in-stock lateral widths are summed.
- edge index: sparse bucket grid, cell r/8, only occupied cells stored (by row, sorted); each cell knows whether
  its lower-left corner is in stock, so point-in-stock costs one cell's edges.
- `clear`: capsule against edges through the index (segment-segment distance) + one point test. With cuts
  pending it first settles a private copy (a boolean + index build per call: slow, see below).
- `area`: polygon area. `mark/undo/keep`: see "Undo".
- The swept polygon is INSCRIBED in the true capsule (vertices on the arc), so tessellation only ever leaves
  stock standing (errs high).

## run_all (machine shared with other runs: load average ~2 on 4 cores, timings +-20 %)

```
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case wall:1.464:0 | stations 1200 | build 0.000 s | load 1.38 us/read | cut 2.08 us/cut | total 0.00 s | peak 0.01 MB | area left 2282.880 mm2
   vs exact: n 499  low-most +0.000  p1 +0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case wall:1.464:17 | stations 1200 | build 0.000 s | load 2.97 us/read | cut 17.24 us/cut | total 0.02 s | peak 0.09 MB | area left 2282.880 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case wall:0.3:17 | stations 1200 | build 0.000 s | load 2.20 us/read | cut 14.34 us/cut | total 0.02 s | peak 0.09 MB | area left 2376.000 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case wall:0.05:17 | stations 1200 | build 0.000 s | load 1.97 us/read | cut 12.63 us/cut | total 0.02 s | peak 0.09 MB | area left 2396.000 mm2
   vs exact: n 499  low-most -0.000  p1 -0.000  mean -0.000  p99 -0.000  high-most -0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case film:0.3:17 | stations 600 | build 0.000 s | load 1.69 us/read | cut 8.63 us/cut | total 0.01 s | peak 0.01 MB | area left 9.000 mm2
   vs exact: n 600  low-most -0.000  p1 -0.000  mean -0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case film:0.05:0 | stations 600 | build 0.000 s | load 1.27 us/read | cut 1.04 us/cut | total 0.00 s | peak 0.00 MB | area left 1.500 mm2
   vs exact: n 600  low-most -0.000  p1 -0.000  mean -0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case plate:3:300 | stations 3120 | build 0.000 s | load 1.21 us/read | cut 9.38 us/cut | total 0.03 s | peak 0.14 MB | area left 89868.240 mm2
   vs exact: n 2909  low-most +0.000  p1 +0.000  mean +0.000  p99 +0.000  high-most +0.000  rms 0.000  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case s | stations 26320 | build 0.000 s | load 2.28 us/read | cut 33.23 us/cut | total 0.93 s | peak 0.22 MB | area left 0.397 mm2
   vs /home/user/stockbench/out/dense-2000-s.f64: n 26320  low-most -0.668  p1 -0.086  mean -0.038  p99 -0.003  high-most +0.111  rms 0.043  (% of D; negative = read LOW)
poly front (clipper2), arc tol 1.00 um, commit 24 of 48 pending | case q | stations 29973 | build 0.000 s | load 3.85 us/read | cut 159.53 us/cut | total 4.90 s | peak 0.18 MB | area left 0.888 mm2
   vs /home/user/stockbench/out/dense-500-q.f64: n 29973  low-most -3.484  p1 -1.384  mean -0.267  p99 +0.000  high-most +0.024  rms 0.429  (% of D; negative = read LOW)
```

The two "read LOW" lines on s and q are NOT this model reading low: they are the dense references reading high
(next section).

## Accuracy

- Walls and films (exact answers): error 0.000 % of D everywhere, both directions, including the 0.05 mm band and
  the 0.3 / 0.05 mm films met head-on (dense: +7.6 % and +9.0 %).
- Case s against an exact reference. `POLY_EXACT=1` never commits: every cut stays an exact capsule and the read
  is exact analytic geometry (slow: minutes). I checked it by brute force (200 001 rim points against the outline
  and every chord, `polytest check`) at the 9 stations where it disagrees most with dense-2000: brute force
  agrees with it to 1e-5 of D each time. Against that reference the default model reads
  `low-most -0.000  p1 -0.000  mean +0.000  p99 +0.004  high-most +0.082  rms 0.001` (% of D).
  So: never low at the printed precision; high by at most 0.08 % of D, from the 1 um arc tessellation.
- HARNESS NOTE: the dense D/2000 reference is not within 0.03 % of D. Against the exact reference it reads
  `low-most -0.111  mean +0.038  p99 +0.086  high-most +0.668`. Station 1222: dense-2000 0.12000, exact 0.11332,
  brute force 0.11331. Station 1395: dense-2000 0.03850, exact and brute force 0.03961 (dense-2000 LOW by 0.11 % of D).
  Use `out/poly-exact-s.f64` as the reference for s if the other models are compared at this level.
- Arc tolerance (arg, microns), case s vs exact: 0.25 -> high-most +0.024; 1 -> +0.082; 4 -> +0.274;
  16 -> +1.022 % of D; low-most -0.000 at all four. Time and vertex count hardly move (peak vertices 4276 / 4174 /
  4126 / 4110): the front's vertices come from the chords (one per 0.1 mm station), not from the arcs.
- Integer scaling (1 nm): no measurable effect on reads (films of 1 um and 10 nm between two passes are kept;
  the 10 nm one at 17 deg reads +0.013 % of D high because it became 11 nm). I did not find a low read from it.
- UNSAFE-LOOKING BUT HIGH: a pose whose rim lies exactly ON an already committed swept boundary. The inscribed
  polygon leaves a film up to 1 um thick under the true arc, and the rim reads it. `polytest revisit`: at the end
  point of a committed pass (true load 0) the model reads 99.99 % of D; at earlier points of the pass up to 0.27 %.
  While the cut is still pending (the last 24 to 47 cuts) the read is exact (0). A planner that starts a move from
  an old end point would see a full-width cut that is not there. Cure tested: `POLY_BIAS` adds microns to the swept
  radius. With 1.2 um (circumscribed) the revisit reads are all 0, and case s then reads LOW:
  `low-most -0.115  p1 -0.017  mean -0.010  high-most +0.000` (2 um: low-most -0.182). So the choice is between a
  phantom film on re-visited boundaries and reading low by about 0.1 % of D. Default left at 0 (never low).
- q: NOT verified. The table compares to dense-500, which reads films high, so the -3.48 % there says nothing
  either way. The exact run on q (`POLY_EXACT=1`) was stopped after 9 minutes without finishing (its read is
  O(all chords)); the claim "never low" rests on s, the walls and the films only.

## Thin films, slivers, cusps

- `polytest film`: two passes leaving a film w thick between them, 60 mm long, at 0 and 17 deg.
  w = 0.3, 0.05, 0.001, 0.00001 mm: film area kept to 7e-5 mm2 (about 1 nm of thickness), head-on read within
  0.0007 % of D (0.013 % for the 10 nm film), `clear` correctly refuses a link along or across it.
  A film is an ordinary polygon here; nothing is lost and nothing is fattened. The planner will therefore SEE 1 um
  films and slivers the dense grid rounds away or fattens; whether it should chase them is a planner decision
  (area left on s: 0.397 mm2 here against 0.185 mm2 in dense; I did not establish which is right).
- `polytest cusps`: a 200 x 200 plate plunged on a square lattice. Pitch 0.9 D: 484 islands, 34 848 vertices,
  2.07 MB, 89 us/cut, 1.4 us/read. Pitch 0.7075 D: 784 islands down to 5e-5 mm2, all kept, 0.19 MB.
  No failures; no islands dropped. Cost: the full index rebuild (1.2 ms per commit at 35 k vertices).
- Robustness: no panic, no wrong topology found in s, q, t, acc-2, walls, films, cusps. Not proven: the corner
  walk of the point test at exact float coincidences with a cell line (not hit); self-touching outlines (a path
  touching itself at a vertex) were not tested on purpose; the even-odd reads do not depend on how Clipper splits them.

## Time

- read: 1.2 to 3.9 us (dense 8 to 11). Grows with the pending list: N = 4 / 12 / 24 / 48 / 96 -> 1.36 / 1.61 /
  2.17 / 3.78 / 4.62 us on s.
- cut, amortised: s 33 us, t 28 us, acc-2 33 us (dense about 50); same sweep of N on s -> 173 / 61 / 31 / 19 /
  12 us. One commit on s = inflate 0.14 ms + difference 0.4 ms + index rebuild 0.15 ms, with a front of 2 700
  vertices on average. Cost per commit is proportional to the WHOLE front the cut touches (one path in a pocket),
  not to the 24 chords.
- q is the bad case: 160 to 185 us/cut, 3 to 5 times dense. 390 of 1239 commits take 5 to 27 ms. Cause found:
  the stock is a 120 x 14 mm band along x with scalloped long sides; Clipper sweeps in y and its cost grows with
  the number of edges alive on a scanline. A no-op union of that subject alone takes 3.5 to 9 ms (2 000 to 3 000
  vertices). Handing Clipper the same job with x and y swapped (`POLY_SWAP=1`): 0.8 ms per boolean, 41 us/cut;
  s is unchanged by the swap. Long bands along x are exactly the 3D-roughing case, so this matters.
  A production version needs a local boolean (clip a window of the front, splice it back) or a sweep axis chosen
  per job; neither is in the mock-up.
- plate:1:500: 47 us/cut, almost all of it index rebuild (1.1 ms per commit: the four long edges are registered in
  32 000 cells of r/8). The index must be patched, not rebuilt, for small tools on large stock.
- `clear` with cuts pending costs an inflate + difference + index build per call, i.e. about one commit (0.7 ms
  on s by that sum; not timed separately). After `keep()` it is an index query. `clear` was only checked for
  correctness on the film test.

## Memory

- 16 bytes a vertex + index (32 bytes an edge, 16 a cell, 4 an entry). Peak on s 0.22 MB (dense 134 MB), q 0.18 MB,
  plate:3:300 0.14 MB (dense 929 MB), plate:1:500 0.65 MB. Scales with front length / chord length, not with area
  or D. Peak vertices: s 4 174, q 3 109, t 3 627, acc-2 4 058; many-island case 34 848.
- The front does not grow without bound in these plans (old front is cut away), but nothing simplifies it: a
  rotated straight wall keeps one vertex per 0.1 mm station (wall:1.464:17: 1 545 vertices against 56 unrotated),
  because nm-rounded chord ends are not collinear. A collinear merge with a tolerance would fix this; it moves the
  boundary by that tolerance in either direction.

## Undo

- `mark()` = number of cuts so far. `undo` inside the pending list (always at least the last 24 cuts) truncates
  it: 0.05 us, and the re-read load is bit-identical (3 760 of 3 760 on s).
- Past a commit: while a mark is live the model keeps ONE copy of the polygons from just before the first commit
  after the mark, plus the chord log (32 bytes a cut). Undo restores the copy, re-commits the chords that stay
  cut in one boolean, rebuilds the index: 4.1 ms each on s (8 such undos, passes of 400 and 3 000 stations, to
  the pass start and to its middle). Final area equals the run without undos. Peak bytes with marks live: 1.19 MB.
- `keep()` drops the copy and the log and commits everything.

## Verdict against the dense grid

For: reads 3 to 6 times faster and exact (0.00 % on walls and films, at most +0.08 % on a real plan, never low);
thin films and bands kept as they are; memory 3 orders of magnitude smaller and independent of area and D; the
3 mm tool on the 300 mm plate is 0.14 MB.
Against: cut cost is not local. It is fine on compact pockets (about 30 us, better than dense) and bad on long
bands along x with this Clipper port (160+ us, single commits up to 27 ms), and it needs engineering (local
boolean, index patching, front simplification) before it is predictable. The phantom 1 um film on re-visited
boundaries forces a choice between a false full-width read and reading 0.1 % of D low. Undo past a commit costs
milliseconds. As a mock-up it shows the read side is clearly better and the update side is where the risk is.
Not done: collinear chord merging, index patching, local booleans; `clear` with pending cuts is the slow path.
