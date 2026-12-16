# sparse: the shipped bit grid on two levels

## What it is
`src/sparse.rs` (about 700 lines + a test). The dense grid's cells, layers and rules, unchanged; only the storage differs.
- Coarse level: one `u32` per block of 64 x 64 cells: EMPTY, FULL (all cells set on both layers, no edge cell inside)
  or the index of a slot (64 words centre layer + 64 words safe layer + a row-occupancy word + a live-bit count; 1040 B).
  Slots 0 and 1 are constant all-clear / all-set, so a read looks up any state the same way.
- The build rasterises with dense's own crossings and spans but writes only non-uniform blocks; the edge cells and
  their corner points (the safe layer's edge rule) are kept per block (bitmap + rank) instead of a HashMap.
- Cut: dense's row arithmetic (`Capsule::at`, copied), but per block row it first takes the capsule's x extent in the
  band and ORs the row-occupancy words of the blocks there: rows with nothing standing are never visited.
- Read: dense's rim places and samples (`Cutter::new`, copied). A place in an EMPTY/FULL block (or off the grid) also
  says how many following places must still be in that block (places are <= 1 cell apart), and those are not computed.
- Undo: a log of (slot, word, old word) and (block, old state). `arg` = cells per D (500), as dense.

## Answers: identical
All nine .f64 files of run_all are byte-identical (`cmp`) to dense at D/500, and `area` is the same to the bit.
A test (`cargo test --release`) replays s, q, a wall and a film on both models with steps tried and undone, whole
passes undone and re-cut, `keep`, and `clear` at three radii: every load, `clear` and area equal dense's.
So accuracy is dense's exactly: never low, +0.06..+0.30 % of D on walls, films read up to +7.6 / +9.0 % high.

## run_all.sh sparse 500 (run alone; `out/sparse-500.table.txt`)
| case | build s | read us | cut us | peak MB | dense: read / cut / peak (same session or baseline table) |
|---|---|---|---|---|---|
| wall:1.464:0  | 0.006 | 2.19 | 10.64 | 3.08  | 11.4 / 10.2 / 5.0 |
| wall:1.464:17 | 0.007 | 6.03 | 21.71 | 5.59  | 8.1-8.3 / 36-49 / 9.2 |
| wall:0.3:17   | 0.007 | 5.83 | 9.96  | 2.34  | 8.2 / 35 / 6.2 |
| wall:0.05:17  | 0.005 | 3.98 | 5.30  | 1.84  | 9.5 / 37 / 5.7 |
| film:0.3:17   | 0.003 | 2.79 | 3.04  | 0.58  | 9.1 / 42 / 1.0 |
| film:0.05:0   | 0.002 | 0.28 | 1.04  | 0.40  | 11.1 / 42 / 0.4 |
| plate:3:300   | 0.127 | 2.34 | 12.12 | 39.45 | 11.0 / 11.5 / 929 (build 1.1-1.4 s) |
| s             | 0.014 | 7.54 | 31.52 | 134.06 | 9.9-10.4 / 51-59 / 134.4 |
| q             | 0.006 | 9.63 | 28.40 | 66.11 | 8.8-12.1 / 54-62 / 66.7 |
Timings on this machine move by 10-30 % run to run (dense's q read measured 8.8 and 12.1 us); short cases more.
Not run: acc-2, t (not in run_all).

## Memory (the headline needs a caveat)
Peak bytes are dominated by things that are NOT the grid:
- s (134 MB) and q (66 MB): 99 % is the undo log (16 B a changed word, capacity doubling; the bench only `keep`s at
  a new walk). Dense has exactly the same log. The structure itself is 6.3 MB on s (slots 4.3, corner points 1.7)
  and 2.2 MB on q; dense's grid is about 4.6 MB + corners on s. On small stock there is nothing to win.
- plate:3:300, 39.45 MB = undo log 16.8 (one walk, never kept) + corner points of the 200 k edge cells 15.2
  + slots 4.3 + edge bitmaps 2.7 + block states 2.4. So 24x smaller than dense, but not "a few MB": the bitmaps and
  states are 9.4 MB; the rest is the edge rule's corner points (about 76 B an edge cell, which dense holds too) and the log.
- Scaling: states 4 B x area / (64 cell)^2; slots 1040 B x (outline + cut front + cusp lines) / (64 cell), i.e.
  about 16 B per cell of boundary length; corner points about 76 B per cell of the ORIGINAL outline, never freed here.
  Slots of blocks emptied since the last `keep` are held until `keep` (an undo may need them): on s 2240 slots were
  live at once on a 3025-block stock. Finished blocks do go back to the pool at `keep`.

## Speed
- Reads: 2.2-9.6 us against 8-12. Big gain where the rim is mostly in air, off the grid or deep in stock (plate, films,
  axis-aligned wall: 250-340 of 1217 places computed). On the recorded plans only about 40-60 % of places are skipped
  (462 / 511 of 1217 computed on s / q) and the gain is 0-25 %: the engaged part of the rim lies in mixed blocks by
  construction, and my per-place code there is heavier than dense's tight loop. A third level (8 x 8 tiles) or a smaller
  B would be the next step; I did not try it.
- Cuts: 28-32 us against 51-62 on s / q (rows visited per cut: 254 / 214 of ~1000), 3-22 us against 35-49 on walls and
  films. No gain on plate:3:300 / wall:0 (dense is already 10-12 us there). The rest of the cost is per visited row
  (2-3 `Capsule::at` + a call per non-empty block and layer).
- Build: plate:3:300 0.13 s (dense 1.1-1.4 s). It is O(rows x outline edges + boundary), not O(area).

## The 512 M cell cap
Can go. plate:1:500 (D = 1 mm on 500 x 500 mm, 6.25e10 cells; dense refused, it would need 23 GB): build 0.52 s,
read 2.4 us, cut 15 us, peak 198 MB (states 61, corner points 68, slots 34, log 34, edge bitmaps 11). The new limits:
block ids are u32 (4e9 blocks = 1.7e13 cells), states cost 4 B a block (1 B would do: 2 bits + a side table), and the
real bound is outline length: about 0.1 KB per outline cell. A stock with a very long ragged outline (many small pieces,
an STL-derived silhouette with thousands of short edges) pays that; the build's row pass is rows x edges like dense's.

## Undo
`mark` = log length; `undo` pops: a word entry restores the word and the slot's counts; a FULL->slot entry returns the
slot to the pool; a slot->EMPTY entry re-attaches the slot (kept aside until `keep`). `keep` clears the log and pools
emptied slots. Cost: 16 B a changed word as dense, + 1 entry per block state change. Tested against dense (above).

## Awkward / not done
- Thin films, cusps between passes: same behaviour as dense (same bits). Cusps and scallops keep blocks mixed, so a
  nearly finished pocket is mostly mixed or empty blocks, never FULL: the structure degrades to "dense in 1 KB tiles".
- Many small pieces: each costs slots along its outline plus its corner points; fine, nothing special.
- Long jobs: no growth beyond the log; corner points and edge bitmaps of emptied blocks are not released (easy to add).
- B is fixed at 64 (one word a block row); the brief's "try B = 64" is all I tried.
- `Capsule`, `crossings`, `seg_dist`, the rim construction and the edge-cell collection are COPIES of private dense
  code. Bit-identity depends on them staying in step; in the planner this should be one shared module, not a copy.
- The read's skip relies on consecutive rim places being <= RIM_GAP cells apart (true of `Cutter::new`; margin 1 cell
  + 0.1 %). The give-up threshold (`upto(most)`) of the planner's read is not implemented (the bench never uses it).
- Bench counters (`SPARSE_STATS=1` prints the breakdown on drop) are in the struct; harmless, remove for real use.

## Verdict
Identical answers were cheap to get (it worked first run, because the bit decisions are copied, only skipped where
the coarse level already knows them), so there is no accuracy risk in swapping it in. It removes the cell cap and the
O(area) build, roughly halves cut time, and helps reads a little on real plans. It does not reduce memory on ordinary
jobs (the undo log dominates both models) and on huge plates the edge-rule corner points and the log, not the bitmaps,
become the bulk. Cost: about 2x the code of grid.rs's core and bookkeeping (live counts, row masks, pooled slots)
that must stay consistent under undo. Worth it if the 3D rougher's large thin-band jobs matter; for D >= 6 mm on
stock under ~150 mm the dense grid is simpler and nearly as good.
