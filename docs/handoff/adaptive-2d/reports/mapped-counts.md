# Seam-map step 1: verify counts of the steered plans on the mapped path

Test only: no product path changed. Branch `m/adaptive-2/steer-measure-mapped`.

- **Test:** `crates/motion/src/machining2d/adaptive/steer/mapped_tests.rs`, registered by one `#[cfg(test)] mod mapped_tests;`
  line in `steer/mod.rs`.
- **Mapper:** `mapped(plan, open, lift, rule) -> (Planned, Vec<Via>)` is one function, so step 4 can lift it into
  `m2d/adaptive_steered.rs`.
- **Verify reached from motion:** `camcraft-motion` already depends on `camcraft-sim`. The test calls `crate::verify::verify`
  as `zone_laws_tests.rs` does: `Mode::Area`, `gouge_tol` 0.01, `zone_verify_region(area, stock, air = true, r 5, 0)`.

## How the steer plan is mapped (seam map §7)

| Steer item | Mapped to |
|---|---|
| `Walk.pts` (pass, conventional lap, loop walk) | one `Cut` walk. A loop walk is mapped whole as `Cut`; the way-back is not split (that is step 2) |
| `Link::Floor` | `Return{lift: rung, high:false, up:[], via:[], down:[b]}` → `FloorLink` (see the rung rule below) |
| `Link::Over`, and a floor link with no free rung | `Return{lift: l, high:true, down:[d0, b]}`. `d0` is `b` backed off along the start's heading by `3·l` (l = 0.3) |
| Walk 0, from the air | `EntryRoom{seed: walk0[0], helix_r: 0, in_air: true, tess: triangle_about(seed, 0.01), clear: boundary_dist(open, seed)}`. The first point is not moved. `open` is `Map::new(area, stock, ask).legal` |
| `Helix` / `Plunge` link, a link onto walk 0, a walk with no link | refused by name (none occurred) |

**Rung rule.** A floor link takes the first rung of `lifts(0.3)` = [0.3, 0.6, 0.9, 1.2, 1.5] that is free; with no free rung it
goes high. Two readings of "crosses an earlier link leg in XY" were measured:
- **`Rule::Chord`:** a rung is free when the link's straight XY run properly crosses no earlier low link's run on that rung.
- **`Rule::Tail`, the default and the result below:** the same, and also the link's descending run must properly cross no
  earlier link's descending run on any rung. The descending run is the last `rung·RUN_PER_RISE` of its straight run, as
  `microlift::profile` posts it; for a high link it is `d0→b`.
- **Why the tail check is needed.** Two ramps to the floor share a depth band, so law (a) pairs them whatever their rungs.
- **Why `high` does not refuse.** In `link_at_retract`, a high profile the emitter rejects falls back to a lift, a rapid and a
  plunge; a low one refuses the whole op.

**The rest of the setup.**
- **Post call:** `pocket_over_planned(area, &open, p, [], false, [], [], Outside+stock, LevelSeam::default(),
  Some((planned, open)))`.
- **Parameters:** as `zone_laws_tests`: D 10, top 10, bottom 0, clearance 25, `Links::PLANAR`, centre-cutting tool (the same
  value in the steer plan, the approach and verify), `p.links.tune.min_radius` = the case's radius.
- **Levels:** one level is stepdown 10. Three levels is stepdown 10/3; `cut_levels_for` gives 3.
- **Steer inputs:** `plan_tests::shapes()` / `ask(rho)` and `Caps::default()`, as in `dump_steered_plans`.

## The air seat with `helix_r = 0` (pinned with asserts: `mapped_air_seat_descent`, S at no radius)

| Entry | Centre cutting | What the ladder posts at the seed | V3 sees it |
|---|---|---|---|
| Helix | yes or no | rapid to 12, then a column of **vertical Feed moves** at the seed (10 × 1.2 mm at one level; 0.444 mm steps at three), all `Descent{in_air:true}`. The helix arm collapses to its pitch steps | yes |
| Plunge | yes | rapid to 12 (**untagged**, role `None`), then one `Plunge` 12 → floor, `Descent{in_air:true}` | yes |
| Plunge | no | stands in as a **ramp along the first cut** (`Descent{in_air:false}`, note "ramp along the first cut instead") | **no**: V3 never judges it |

- The counts below are for Helix with a centre-cutting tool. Plunge with a centre-cutting tool gave the same counts (that run
  used the chord rule).
- Every seat passes `in_air(stock, seed, r)` (the gate in `seated()`).

## Counts (`Rule::Tail`, entry Helix, centre cutting): all 16 cases post

- **Whole-plan columns.** Links and 2D pairs are for the whole plan.
- **2D pairs** = `guard::crossing_pairs` on the steer walks before posting.
- **judged** = non-rapid `FloorLink`, `AwayLink` and `Lead` moves, which V1 reads. V3 read 10 air-descent moves at one level and
  28 at three.

| shape | radius | levels | Crossing | V1 FeedLinkInStock | V3 AirDescentHitsStock | other blocking | judged | walks | floor links by rung / high by ramp / over | 2D pairs |
|---|---|---|---|---|---|---|---|---|---|---|
| ACC-2 | none | 1 | 187 | 0 | 0 | 0 | 33 | 16 | [10,1,0,0,0] / 0 / 4 | 21 |
| ACC-2 | none | 3 | 561 | 0 | 0 | 0 | 99 | 16 | same | 21 |
| ACC-2 | 2 mm | 1 | 163 | 0 | 0 | 0 | 37 | 18 | [10,0,0,0,0] / 2 / 5 | 21 |
| ACC-2 | 2 mm | 3 | 489 | 0 | 0 | 0 | 111 | 18 | same | 21 |
| S | none | 1 | 92 | 0 | 0 | 0 | 18 | 8 | [6,0,0,0,0] / 0 / 1 | 10 |
| S | none | 3 | 276 | 0 | 0 | 0 | 54 | 8 | same | 10 |
| S | 2 mm | 1 | 57 | 0 | 0 | 0 | 29 | 12 | [9,0,0,0,0] / 0 / 2 | 13 |
| S | 2 mm | 3 | 171 | 0 | 0 | 0 | 87 | 12 | same | 13 |
| T | none | 1 | 217 | 0 | 0 | 0 | 44 | 18 | [15,2,0,0,0] / 0 / 0 | 28 |
| T | none | 3 | 651 | 0 | 0 | 0 | 132 | 18 | same | 28 |
| T | 2 mm | 1 | 220 | 0 | 0 | 0 | 51 | 18 | [13,4,0,0,0] / 0 / 0 | 27 |
| T | 2 mm | 3 | 660 | 0 | 0 | 0 | 153 | 18 | same | 27 |
| Q | none | 1 | 4155 | 0 | 0 | 0 | 47 | 20 (loop walk 13: 227 loops) | [8,2,4,0,0] / 5 / 0 | 93 |
| Q | none | 3 | 12465 | 0 | 0 | 0 | 141 | 20 | same | 93 |
| Q | 2 mm | 1 | 1442 | 0 | 0 | 0 | 43 | 24 | [4,2,2,2,0] / 11 / 2 | 125 |
| Q | 2 mm | 3 | 4326 | 0 | 0 | 0 | 129 | 24 | same | 125 |

- No `MICROLIFT_REFUSAL` and no fallback plunge (`Plunge` tagged `Descent{in_air:false}`) in any case.
- The mapper refused nothing.

## Causes

**1. Crossing (law a): only cut against cut, from the steer walks themselves.**
- In every case, the set of walk pairs that the posted crossings name equals `guard::crossing_pairs` of the 2D steer walks
  exactly. The mapping adds no pair.
- No crossing involves a link, a descent or a level change (the "crossings with a non-cut move" check reads 0).
- The count is ×3 at three levels: the same pairs at each level.

By item:
- **pass × conventional lap and lap × lap.** ACC-2, S and T have these. The examples are about 0.2 mm chords running nearly
  along one another: S (9.5, 5.01), S r2 (8.0, 5.01), T (37.0, −5.0), ACC-2 (−12.1, −32.0).
- **pass × pass.** A later pass runs back over an earlier one along the same line: Q at x = −65.01 (all 1442 of Q r2),
  ACC-2 (−34.5, 4.9).
- **Self-crossing in walk 0.** ACC-2 r0, T r0 and T r2 have one: walk 0 crosses itself, for example T (38.7, 3.4).
- **Loop way-back (Q r0, walk 13, 227 loops).** These are 3170 of Q r0's 4155 at one level: the loop walk crosses itself, for
  example (−57.7, −2.0). This is the predicted case: each loop's Dubins way-back is a planar feed at the cut z, crossing the
  next loop's cutting half. The loop walk also crosses passes and laps (96 more).
- **Floor links, over links, link ramps and the entry:** no crossing.

**2. With `Rule::Chord` the emitter refuses 6 of 16 cases (kept on record: `MAPPED_RULE=chord`).**
- The six are ACC-2 at 2 mm and Q at both radii, each at 1 and 3 levels. Each refuses with `MICROLIFT_REFUSAL` ("a crossing
  microlift has no proved rapid landing"): `microlift::try_prof` → `arc_cross::moves_cross_prior` rejects a low profile.
- In each, the refused link's descending run crosses the descending run of the link onto the walk just before it:

  | Plan | Refused link onto | Rung | Lift | Run crosses the link onto |
  |---|---|---|---|---|
  | ACC-2 r2 | walk 9 | 1 | 0.6 | walk 8 |
  | Q r0 | walk 3 | 2 | 0.9 | walk 2 |
  | Q r2 | walk 4 | 3 | 1.2 | walk 3 |

- Counted on the walks before the refusal, those prefixes read V1 0 and V3 0.
- **`Rule::Tail` cures all six.** It sends 2 links of ACC-2 r2, 5 of Q r0 and 11 of Q r2 high; no high profile was rejected.

**3. V1 and V3: 0 in every case, on 18-153 judged link moves and 10 or 28 air-descent moves per case.**
- **The zeros are real verdicts.** `MAPPED_RULE=overlow` maps every over link as a low floor link, so links run straight
  through standing stock. V1 fired: ACC-2 r0, 6 at one level and 18 at three, the worst 9.7 mm deep on the link onto walk 4;
  ACC-2 r2, 6 and 18. Gouge fired too, on links whose straight line leaves the legal centres.
- The over links' `d0` was not proved on the steer grid. V1 judged its ramp and found nothing.

**4. Other blocking: 0.** This covers gouge, rapids in stock, centre cut and shank. Advisory warnings: 0.

## What this means for steps 2-4

- **Law (a) is a steer planner problem, not an adapter problem.** The walks must not cross in 2D (`guard::first_crossing`),
  most of all where a pass or a lap runs back along an earlier track, and in loop walks. Steer never checks it today. An
  adapter gate `first_crossing` (seam map §7 (4)) would refuse all 8 plans.
- **Step 2 (loops).** Splitting the way-back and lifting it (§7) is needed: in Q r0 it is 76 % of the crossings.
- **Step 4 (rungs).** The rung rule must include the descending runs (`Rule::Tail`), or the emitter refuses ACC-2 r2 and Q.
- **Step 4 (entry).** With `helix_r = 0`, entry Helix posts a column of vertical feeds and is judged by V3. A non-centre-cutting
  Plunge is not judged by V3 at all. Step 4 should post a single in-air plunge whatever the entry, or refuse. Separately, the
  in-air plunge's rapid to 12 carries no role.

## Run

```
CARGO_TARGET_DIR=$PWD/target cargo test --release --locked -p camcraft-motion --lib --no-run
BIN=$(ls -t target/release/build/camcraft-motion/*/out/camcraft_motion-* | head -1)
MAPPED_ENTRY=helix $BIN mapped_counts --ignored --nocapture     # all 16 cases, about 20 s
$BIN mapped_air_seat_descent --ignored --nocapture              # the seat pin (asserts)
```

- `MAPPED_ONLY=S,T` narrows the shapes.
- `MAPPED_ENTRY=plunge` sets the entry; `MAPPED_CC=0` gives a tool that is not centre-cutting.
- `MAPPED_RULE=chord` and `MAPPED_RULE=overlow` select the other rules.
- Counts were the same over repeated runs.
- Not run: clippy and the crate's other tests. The new file adds no compiler warning.

## Step 2 (loops): cut / taper / way-back as spans, way-back posted as a lifted link

What changed (steer only; walks, passes and loads of the 8 dumped plans are byte-for-byte the same):
- `Loops.spans` and `Walk.spans`: per loop `(cut_end, back_end)` as point indices. Cut = the steered half plus the 1 mm taper
  (the way-back's leading chords with a load over `BACK_LOAD`, at most `TAPER`). Back = the rest of the Dubins way-back.
- Floor-link clear test (`link.rs`) and the way-back side test (`loops.rs`, past the taper) use V1's side film:
  footprint `r - SIDE_FILM`, `SIDE_FILM = GOUGE_TOL (0.01) + LINK_FIT (0.0075)`, named constants in `link.rs`.
  The taper itself may touch the film (it finishes it), so the whole-way test stays at `r - h`.
  A way-back that fails the tighter test takes the existing fallback (the loop run ends); nothing is cut silently.
- Mapper (`mapped_tests.rs`): a loop walk becomes one `Cut` walk per loop cutting span, joined by
  `Return { high: false, lift: Rule::Tail rung, via: way-back points, down }`, i.e. a floor link.

Crossings (law a), entry Helix, rule Tail, 16 cases. V1 `FeedLinkInStock` 0, V3 `AirDescentHitsStock` 0, other blocking 0 in all.
Only Q r0 changed:

| shape | radius | levels | crossings before | crossings after |
|---|---|---|---|---|
| Q | none | 1 | 4155 | **1029** |
| Q | none | 3 | 12465 | **3087** |
| ACC-2, S, T, Q r2 (all) | both | 1 / 3 | unchanged (187/561, 163/489, 92/276, 57/171, 217/651, 220/660, 1442/4326) | same |

Q r0 L1 after: 246 walks (loop walk at [13], 227 loops); floor links by rung [5,2,4,0,0]; way-backs by rung [180,19,11,11,2],
3 of them high; 6 `Plunge` tagged `Descent{in_air:false}` (as before). "Crossings with a non-cut move": 0.
- **Gone: the loop way-back.** It was 3170 of the 4155. The loop's way-back is no longer a cut: no crossing involves it.
- **Left, 1029:** pass × pass 886 (not from loops: pre-existing), conventional lap × pass 3, **loop × loop 94**, loop × pass 41,
  loop × conventional lap 5. Before, the loop × pass/lap count was 96 and loop × loop 0 of cuts (all were way-back).
  The 140 left with loops are cut against cut. For loop × loop the first example is loop 0 and loop 2 of walk 13 at (−57.74, −1.99):
  both cutting spans start at the same point, so the loops there stack at the lane's start. That is a property of the loop
  placement, not of the way-back. Not changed here (outside the brief).
- So "Q r0's loop crossings must go" is met for the way-back (all 3170), not for the cutting spans (140 left).

Plan checks (dumped steered plans, 8 of them; before = the build at HEAD, after = this change, both re-read on the 0.0025 grid):
- left %, worst overlap, cut length, islands: identical for all 8. Passes, links, rest, worst load and cut/air/link mm: identical.
  Plan s: ACC-2 15.6 → 15.8 / 13.4 → 13.5, Q 18.9 → 20.8 / 3.5 → 3.5, S 7.5 → 7.6 / 8.5 → 8.5, T 10.2 → 10.2 / 9.8 → 9.9
  (parallel run, indicative). The 8 shapes do not take the loop path; it is reached by `a_channel_is_looped_and_its_closing_by_the_radius_named`
  and by Q's narrow lane in the mapper.
- `cargo test --release --locked -p camcraft-motion --lib -- adaptive::steer`: 14 passed, 4 ignored (mapped_counts, mapped_air_seat_descent,
  dump_steered_plans, reread_dumped_plans, run by hand: ok).
