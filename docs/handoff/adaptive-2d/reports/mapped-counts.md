# Seam-map step 1: verify counts of the steered plans on the mapped path

Test only: no product path changed. Branch `m/adaptive-2/steer-measure-mapped`.

- **Test:** `crates/motion/src/machining2d/adaptive/steer/mapped_tests.rs`, registered by one `#[cfg(test)] mod mapped_tests;`
  line in `steer/mod.rs`.
- **Mapper:** `mapped(plan, open, lift) -> (Planned, Vec<Via>)` is one function, so step 4 can lift it into
  `m2d/adaptive_steered.rs`.
- **Verify reached from motion:** `camcraft-motion` already depends on `camcraft-sim`. The test calls `crate::verify::verify`
  as `zone_laws_tests.rs` does: `Mode::Area`, `gouge_tol` 0.01, `zone_verify_region(area, stock, air = true, r 5, 0)`.

## How the steer plan is mapped (seam map §7)

| Steer item | Mapped to |
|---|---|
| `Walk.pts` (pass, conventional lap, loop walk) | one `Cut` walk. A loop walk is mapped whole as `Cut`; the way-back is not split (that is step 2) |
| `Link::Floor` | `Return{lift: rung, high:false, up:[], via:[], down:[b]}` → `FloorLink` (see the rung rule below) |
| `Link::Over`, and a floor link that crosses on every rung | `Return{lift: l, high:true, down:[d0, b]}`. `d0` is `b` backed off along the start's heading by `3·l` (l = 0.3) |
| Walk 0, from the air | `EntryRoom{seed: walk0[0], helix_r: 0, in_air: true, tess: triangle_about(seed, 0.01), clear: boundary_dist(open, seed)}`. The first point is not moved. `open` is `Map::new(area, stock, ask).legal` |
| `Helix` / `Plunge` link, a link onto walk 0, a walk with no link | refused by name (none occurred) |

- **Rung rule.** A floor link takes the first rung of `lifts(0.3)` = [0.3, 0.6, 0.9, 1.2, 1.5] on which its straight XY run
  properly crosses no earlier low link's run. If no rung is free, the link goes high.
- **Post call.** `pocket_over_planned(area, &open, p, [], false, [], [], Outside+stock, LevelSeam::default(),
  Some((planned, open)))`.
- **Parameters.** As `zone_laws_tests`: D 10, top 10, bottom 0, clearance 25, `Links::PLANAR`, centre-cutting tool (the same
  value in the steer plan, the approach and verify), `p.links.tune.min_radius` = the case's radius.
- **Levels.** One level is stepdown 10. Three levels is stepdown 10/3; `cut_levels_for` gives 3.
- **Steer inputs.** `plan_tests::shapes()` / `ask(rho)` and `Caps::default()`, as in `dump_steered_plans`.

## The air seat with `helix_r = 0` (pinned: `mapped_air_seat_descent`, S at no radius)

| Entry | Centre cutting | What the ladder posts at the seed | V3 sees it |
|---|---|---|---|
| Helix | yes or no | rapid to 12, then a column of **vertical Feed moves** at the seed (10 × 1.2 mm at one level; 0.444 mm steps at three), all `Descent{in_air:true}`. The helix arm collapses to its pitch steps | yes |
| Plunge | yes | rapid to 12 (**untagged**, role `None`), then one `Plunge` 12 → floor, `Descent{in_air:true}` | yes |
| Plunge | no | stands in as a **ramp along the first cut** (`Descent{in_air:false}`, note "ramp along the first cut instead") | **no**: V3 never judges it |

- The counts below are for Helix with a centre-cutting tool. Plunge with a centre-cutting tool gives identical counts.
- Every seat passes `in_air(stock, seed, r)` (the gate in `seated()`).

## Counts (blocking warnings; entry Helix, centre cutting)

- **Whole-plan columns.** "links floor by rung / high / over" and "2D pairs" are for the whole plan.
- **Refused posts.** A refused case is counted on the walks before its refused link ("prefix"), so its V1/V3 counts cover only
  that prefix.
- **2D pairs** = `guard::crossing_pairs` on the steer walks before posting.

| shape | radius | levels | posted | Crossing | V1 FeedLinkInStock | V3 AirDescentHitsStock | other blocking | walks | links floor by rung / high / over | 2D pairs |
|---|---|---|---|---|---|---|---|---|---|---|
| ACC-2 | none | 1 | yes | 187 | 0 | 0 | 0 | 16 | [10,1,0,0,0] / 0 / 4 | 21 |
| ACC-2 | none | 3 | yes | 561 | 0 | 0 | 0 | 16 | same | 21 |
| ACC-2 | 2 mm | 1 | **refused**, prefix 9/18 | 65 | 0 | 0 | 0 | 18 | [10,2,0,0,0] / 0 / 5 | 21 |
| ACC-2 | 2 mm | 3 | **refused**, prefix 9/18 | 195 | 0 | 0 | 0 | 18 | same | 21 |
| S | none | 1 | yes | 92 | 0 | 0 | 0 | 8 | [6,0,0,0,0] / 0 / 1 | 10 |
| S | none | 3 | yes | 276 | 0 | 0 | 0 | 8 | same | 10 |
| S | 2 mm | 1 | yes | 57 | 0 | 0 | 0 | 12 | [9,0,0,0,0] / 0 / 2 | 13 |
| S | 2 mm | 3 | yes | 171 | 0 | 0 | 0 | 12 | same | 13 |
| T | none | 1 | yes | 217 | 0 | 0 | 0 | 18 | [15,2,0,0,0] / 0 / 0 | 28 |
| T | none | 3 | yes | 651 | 0 | 0 | 0 | 18 | same | 28 |
| T | 2 mm | 1 | yes | 220 | 0 | 0 | 0 | 18 | [13,4,0,0,0] / 0 / 0 | 27 |
| T | 2 mm | 3 | yes | 660 | 0 | 0 | 0 | 18 | same | 27 |
| Q | none | 1 | **refused**, prefix 3/20 | 31 | 0 | 0 | 0 | 20 | [8,3,3,3,1] / 1 / 0 | 93 |
| Q | none | 3 | **refused**, prefix 3/20 | 93 | 0 | 0 | 0 | 20 | same | 93 |
| Q | 2 mm | 1 | **refused**, prefix 4/24 | 64 | 0 | 0 | 0 | 24 | [4,2,2,3,3] / 7 / 0 | 125 |
| Q | 2 mm | 3 | **refused**, prefix 4/24 | 192 | 0 | 0 | 0 | 24 | same | 125 |

No case was refused by the mapper.

## Causes

**1. Crossing (law a): only cut against cut, from the steer walks themselves.**
- In every posted case, the set of walk pairs that the posted crossings name equals `guard::crossing_pairs` of the 2D steer
  walks exactly. The mapping adds no pair.
- No crossing involves a link, a descent or a level change.
- The count is ×3 at three levels: the same pairs at each level.

By item:
- **pass × conventional lap and lap × lap.** Each shape has these. The examples are about 0.2 mm chords running nearly along
  one another: S (9.5, 5.01), S r2 (8.0, 5.01), T (37.0, −5.0), ACC-2 (−12.1, −32.0).
- **pass × pass.** A later pass runs back over an earlier one along the same line: Q at x = −65.01, ACC-2 (−34.5, 4.9).
- **Self-crossing in walk 0.** ACC-2 r0, T r0 and T r2 have one: walk 0 crosses itself, for example T (38.7, 3.4).
- **Not measured.** Floor links, over links, the entry and loop way-backs gave no crossing in any case that posted. Q r0's one
  loop walk (walk 13) is past its refused prefix.

**2. The refused posts: a low link's descending tail crosses the tail of the link before it.**
- The emitter refuses the whole op with `MICROLIFT_REFUSAL` ("a crossing microlift has no proved rapid landing").
  `microlift::try_prof` → `arc_cross::moves_cross_prior` rejects a low profile.
- In all three plans, the refused link's last `lift·RUN_PER_RISE` run (a ramp from its rung down to the floor) properly crosses
  the ramp of the link onto the walk just before it:

  | Plan | Refused link onto | Rung | Lift | Tail crosses the link onto |
  |---|---|---|---|---|
  | ACC-2 r2 | walk 9 | 1 | 0.6 | walk 8 |
  | Q r0 | walk 3 | 2 | 0.9 | walk 2 |
  | Q r2 | walk 4 | 3 | 1.2 | walk 3 |

- **Why the rung rule cannot cure it.** Two ramps from different rungs down to the floor share a depth band, so law (a) pairs
  them whatever their rungs.
- **Why `high` cannot cure it.** `high` still ends in a feed ramp (`down` needs two points).
- **Where it happens.** Short walks between consecutive links, as in Q's slivers and lanes. The rung rule alone already pushed
  Q r2 to 7 links that cross on every rung.

**3. V1 and V3: 0 in every case and every prefix.** That covers every over link, high link and floor link that posted (each at
its rung), and every air seat. The over links' `d0` was not proved on the steer grid; V1 judged its ramp and found
nothing.

**4. Other blocking: 0.** This covers gouge, rapids in stock, centre cut and shank. Advisory warnings: 0.

## What this means for steps 2-4

- **Law (a) is a steer planner problem, not an adapter problem.** The walks must not cross in 2D (`guard::first_crossing`),
  most of all where a pass or a lap runs back along an earlier track. Steer never checks it today. An adapter gate
  `first_crossing` (seam map §7 (4)) would refuse all 8 plans.
- **The rung rule is not enough on its own.** The adapter must also keep link ramps apart in XY. For example, it could shorten
  or turn the ramp, or choose `via` points. Or steer must not place consecutive links so that they cross. That choice is open.
- **The entry choice matters.** With `helix_r = 0`, entry Helix posts a column of vertical feeds and is judged by V3. A
  non-centre-cutting Plunge is not judged by V3 at all. Step 4 should post a single in-air plunge whatever the entry, or refuse.
  Separately, the in-air plunge's rapid to 12 carries no role.
- **Loop way-back (step 2): unmeasured.** No loop walk was posted.

## Run

```
CARGO_TARGET_DIR=$PWD/target cargo test --release --locked -p camcraft-motion --lib --no-run
BIN=$(ls -t target/release/build/camcraft-motion/*/out/camcraft_motion-* | head -1)
MAPPED_ENTRY=helix $BIN mapped_counts --ignored --nocapture     # all 16 cases, about 22 s
$BIN mapped_air_seat_descent --ignored --nocapture              # the seat pin
```

- `MAPPED_ONLY=S,T` narrows the shapes.
- `MAPPED_ENTRY=plunge` sets the entry; `MAPPED_CC=0` gives a tool that is not centre-cutting.
- Counts were the same in three runs.
- Not run: clippy and the crate's other tests. The new file adds no compiler warning.
