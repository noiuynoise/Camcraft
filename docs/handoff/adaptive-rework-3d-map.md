# 2D Adaptive: today's 2D/3D layering, mapped (head 6905393b2, PR #4 branch)

Path prefixes: `gen` = `crates/app/src/operation/generate.rs`,
`m2d/` = `crates/motion/src/machining2d/`, `ad/` = `m2d/adaptive/`,
`zn/` = `ad/zones/`, `ver/` = `crates/sim/src/verify/`.
Tags: **2D** = XY walks only. **3D** = Z, entries, links. **MIX** = both in one function, or 2D content changed because of a 3D/link reason.

The main finding: no layer boundary exists. The nearest thing to one is the tuple
`Planned = (Walks, notes, PocketStrategy, Option<EntryRoom>, Joins)` (`m2d/pocket_hsm.rs:111`).
`Joins = Vec<Option<Return>>` (`:149`), and a `Return` holds a lift height and a
`high` (over the retract plane) flag (`ad/lift_link.rs:47-58`). So the 2D planner already
chooses link types and heights, and an `EntryRoom` holds the helix radius it chose.
The planner then refuses 2D plans for link reasons (hops, budgets that include
lift travel and `levels`). The posting layer then makes more fallback decisions of its own.

---

## 1. Pipeline of one 2D Adaptive op

| # | Stage | file:line | Layer |
|---|---|---|---|
| 1 | `run_job_arms` → `OpParams::Adaptive2D` arm | `gen:92`, `gen:1249-1470` | — |
| 2 | Up-front refusals: rest, Trochoidal+relief, Trochoidal+Inside | `gen:1271-1283`, `m2d/pocket_hsm_start.rs:95` | — |
| 3 | Region at the floor (`region_for_job`) | `gen:1284-1291` | 2D |
| 4 | `PocketParams`: the 2D and 3D fields in one struct (clearance/retract/top/bottom/stepdown/entry/helix + load/stepover) | `gen:1292-1312` | MIX |
| 5 | Corner relief zones | `gen:1313-1335` | 2D |
| 6 | Pass start: `StartSide{start, stock outline, around_part}`; Auto's `air_stock` (only off a band, with no rest and no avoid) | `gen:1350-1367` | 2D |
| 7 | Part fold: a part past the stock is taken out of the region and joins the outline | `gen:1373-1389`, `m2d/part_fold.rs:36` | 2D |
| 8 | Predrilled holes proved | `gen:1402-1408` | 3D input |
| 9 | Planner dispatch (rest / spiral+avoid / spiral / troch+avoid / troch) | `gen:1411-1440` | — |
| 10 | Rerun with a carried material top if a dive goes into stock (`carry_need!`) | `gen:533-543`, `gen:1442-1446` | 3D causes a 2D rerun |
| 11 | **Spiral, Auto**: `adaptive_op_spiral`: is there an air side? → `spiral_from_air`, else the plain plan | `m2d/adaptive_auto_air.rs:69-99` | MIX |
| 11a | `spiral_from_air`: `hsm_judged(air_only)` (#1950), else `air_seeded` (zones); narrow → `narrow_seeded` | `adaptive_auto_air.rs:110-163` | MIX |
| 12 | **Spiral, Inside/Outside/plain**: `pocket_started_opened` → `seated_opened`; an empty centre → `narrow_from_air` | `m2d/pocket_seat.rs:45-99` | 2D (+refusal) |
| 13 | `pocket_over_opened`: strategy resolve, `ring_side::resolve`, the plan or `pre`, helix pitch cap, AirRoom, arc refusal, then emit | `m2d/pocket_over.rs:68-198` | MIX |
| 13a | `adaptive_predrilled::passes_from`: seat on a hole, else `adaptive_passes_from` | `m2d/adaptive_predrilled.rs:87-123` | MIX (the seat is a 3D entry choice) |
| 13b | `adaptive_passes_from`: Auto / Outside / Inside dispatch | `m2d/pocket_hsm_start.rs:36-66` | 2D |
| 13c | `adaptive_ordered`: HSM → trochoid → Offset rings | `m2d/pocket_hsm.rs:61-92` | 2D (its gates are MIX) |
| 13d | `hsm_judged`: rest / crossing / budget gate (the budget reads `cut_levels_for`) | `m2d/pocket_hsm_start.rs:71-87` | MIX |
| 13e | `hsm_passes`: entry seat (`choose_entry`), pieces, `air_plan` (#1950) or `plan` | `m2d/pocket_hsm.rs:206-320` | MIX |
| 13f | `pocket_air_seat::instead`: Outside refused `NO_AIR_START` → zone plan | `m2d/pocket_air_seat.rs:165-179` | 2D |
| 14 | HSM core `ad::plan_within`: star/morph, grow rings, or fronts (core spiral + rounds) | `ad/mod.rs:221-296` | 2D |
| 14a | Growth budget (`budget`) | `ad/budget.rs:59-78`, `ad/mod.rs:284-288` | 2D |
| 14b | **Microlift** `lift_returns` → `lift` → `schedule`: split the spiral into biting pieces, reorder them, pick a return per piece (straight / ride / high / late / routed / hop) | `ad/mod.rs:299`, `ad/lift.rs:177-318` | **MIX** (picks link types and lift heights inside 2D) |
| 14c | `LinkLaw` (legal/find/high/late), `LIFTS` heights | `ad/lift_link.rs:31,64-254` | 3D (decided on a 2D stock) |
| 14d | `route.rs` A* over the free map; `lift_swept` exact-stock proof; `lift_coarse` long chords | `ad/route.rs:28,95`, `ad/lift_swept.rs:53-105`, `ad/lift_coarse.rs:41,76` | 3D link / 2D chord |
| 15 | #1950 air rings: `plan_from_air`, fronts from the stock outline, `air_uncross`, `air_chain`, `air_links::air_joins` | `ad/air_rings.rs:74-235`, `ad/air_chain.rs:53-73`, `ad/air_links.rs:37-85` | MIX |
| 16 | Zone plan adapter `air_zones_with`: Map, Raster, `Links` as the FloorRouter, `zones::plan`, replay on fresh stock | `ad/air_zones.rs:215-264` | MIX |
| 16a | `zn/map.rs` (keep/remove/air/legal, zones; window `WINDOW_PER_R`) | `zn/map.rs:16,72-115` | 2D |
| 16b | `zn/plan.rs` zone order, the one descent, `unlinked` note | `zn/plan.rs:31-89` | MIX (the descent spot is chosen here) |
| 16c | `zn/entry.rs` descent spot in the air + straight lead-in | `zn/entry.rs:14-21` | 3D (XY of the entry) |
| 16d | `zn/clear.rs` passes: depth shrink, hold-off, fillet stages, pass cap, rate | `zn/clear.rs:320-400` | 2D |
| 16e | `zn/clear/rate.rs` projected passes / trim | `zn/clear/rate.rs:11,28` | 2D |
| 16e' | `zn/path.rs` ring by arc length; `morph` turn joining two rings as one spiral | `zn/path.rs:123-217` | 2D |
| 16' | Kernel air gate: `air_side_of` → pathkernel `region_air` (`NO_AIR_ROOM`) | `m2d/kernel_air.rs:22`, `crates/pathkernel/src/region_air.rs:32` | 2D |
| 16f | `zn/post.rs` commit: uncross runs, link or **drop the run**, landing tries | `zn/post.rs:34-125` | **MIX** |
| 16g | `zn/troch.rs` lanes (Trochoidal method on zones) | `zn/troch.rs:42,245` | 2D |
| 17 | `pocket_air_seat::seated`: descent seat, first point overwritten to the helix west point, crossing, budget, hops, load, rest, left-uncut | `m2d/pocket_air_seat.rs:111-158` | **MIX** |
| 18 | **Trochoidal**: `trochoidal_planned`: Outside/Auto zones from the air, else `plan_all_lanes` + `posted` | `m2d/adaptive_troch.rs:169-223` | MIX |
| 18a | `posted`: its **own emitter** (levels, rapids to hop, plunge height, `emit_level`, cleanup) + engagement re-measure | `m2d/adaptive_troch.rs:228-329` | 3D (a second 3D layer) |
| 18b | `check_path`: finite, `confined`, `crossed_pairs` | `m2d/adaptive_troch.rs:332-352` | verify inside the planner |
| 19 | **Levels**: `cut_levels_for` | `m2d/equal_steps.rs:42`, `m2d/pocket_emit.rs:87` | 3D |
| 20 | `emit_pocket_passes`: reseat_first, predrilled reseat, offset picks, arc fit (`fit_proved`), `Motion`, blend, relief spurs, crossing hold, `approach::refusal` | `m2d/pocket_emit.rs:53-227` | MIX (it fits and edits the XY) |
| 21 | Ladder `run_level_walks` → `walk_one_level`: first descent / microlift `link` / `pass_link` / `level_link` | `m2d/levels.rs:353-430` | 3D |
| 21a | `pass_link`: keep-down proof → lift; centre-cut / predrilled / solid restart | `m2d/ladder_links.rs:166-260` | 3D |
| 21b | Descents: `plan_core` helix/ramp/plunge with named stand-ins; `helix_cross_fallback` | `m2d/descent.rs:139-236`, `m2d/descent_dive.rs:184` | 3D |
| 21c | Microlift posting | `m2d/microlift.rs:104` | 3D |
| 21d | Helix pitch cap | `m2d/adaptive_helix_pitch.rs:48`, `m2d/pocket_over.rs:137-144` | 3D |
| 22 | Verify region: `zone_verify_region` (the window outside the stock is read as open) | `gen:1464-1468`, `m2d/pocket_air_seat.rs:267-274` | 2D |
| 23 | Sim verify `verify_bodies_with_prior` + acquittals | `gen:4775-4800`, `ver/engine.rs:16+` | check |
| 24 | Advisory warnings from notes: StrategyFallback, AreaLeftUncut, EngagementExceeded, entry stand-ins | `gen:5052-5068` | report |
| 25 | `blocks_post` decides which warnings hold the post | `ver/warning.rs:226-241` | gate |

---

## 2. Places that check, then change the path or switch plans (instead of reporting)

Action: **M** = modify the path, **F** = fall back to another plan, **R** = refuse (error), **W** = note/warning only.

### Plan-level fallbacks
| Site | Checks | On failure | Layer |
|---|---|---|---|
| `adaptive_auto_air.rs:80-98` | Auto with an air side: kernel `air_side_of` + `spiral_from_air` gates | F → the plain Auto plan (growth from inside) + note `AUTO_AIR_NOT_USED` | MIX |
| `adaptive_auto_air.rs:94` | Plain plan is narrower than the tool | R (the air reason appended) | 2D |
| `adaptive_auto_air.rs:179-191` / `adaptive_troch.rs:205-220` | Troch Outside/Auto zone plan | F → bored lanes + note | MIX |
| `pocket_hsm.rs:61-92` | `hsm_judged` fails | F → trochoid (Auto only) → **Offset rings** (`RINGS_FALLBACK`), note + advisory `StrategyFallback` | MIX |
| `pocket_hsm_start.rs:57` | Outside with no stock outline | F → rings | 2D |
| `pocket_hsm_start.rs:59-61` | Inside with holes | F → rings | 2D |
| `pocket_air_seat.rs:165-179` | Outside refused `NO_AIR_START` | F → zone plan; if not proved, the rings stand + note | 2D |
| `pocket_seat.rs:70-83` (`narrow_from_air`) | Eroded centre empty | F → zone plan from the air, else R `NARROWER_THAN_TOOL` | 2D |
| `adaptive_predrilled.rs:87-123` | Hole seat proved? | F → the asked entry + note | 3D |
| `ad/mod.rs:274-295` | Grow fails (`MARGIN_SCALES`) | F → core spiral + open rounds (fronts) | 2D |
| `ad/lift.rs:302-310` | Microlift plan reads worse or leaves more | F → the spiral posted whole (wall riding) + note | MIX |
| `ad/lift.rs:296-299` | hops > `HOP_CAP` | lifted plan kept so the budget refuses it → rings | 3D→2D |
| `gen:1442-1446` | `carry_need!`: a dive into stock above the top | rerun the planner with `material_top` | 3D |
| `gen:1365`, `adaptive_auto_air.rs:57`, `gen:1453-1455` (`open_band_auto.rs:8`) | **Band rules**: an open-edge band, a band round a part (`around_band`), an avoid spec or a rest pass means Auto gets no `air_stock` | F → the plain Auto plan, note `ADAPTIVE_AUTO_IN_BAND` | 2D |
| `open_band.rs:1-25,260,350` | Open-edge band selection law (two level walls facing each other) | R by name | 2D |
| `pocket_over.rs:98-101` → `ring_side.rs:50` | Auto round a part picks Inside or Outside of one ring set | choice (not a fallback) | 2D |
| `level_rings.rs:52,87-97` | Inside/Outside ring order leaves area unswept > `LEFT_TOL` | F → Auto-order rings + `fallback_note` (counted by `pass_start.rs:187`) | 2D |

### Gates that refuse the HSM/zone plan (each refusal leads to a fallback above unless it says R)
| Site | Checks | On failure | Layer |
|---|---|---|---|
| `pocket_hsm_start.rs:76-86` | Rest > `HSM_REST_MAX` (2%, `pocket_hsm.rs:159`); self-crossing (`guard::first_crossing`, `ad/guard.rs:82`); budget | refuse → rings | 2D + budget |
| `pocket_hsm.rs:132-145` `over_budget` | Non-cut > 1.5× cut (`NONCUT_PER_CUT`, includes lift travel); **hops > 8** (`HOP_BUDGET`); **moves×levels > 120 000** (`MOVE_BUDGET`) | refuse → rings | **MIX** (link counts and level count judge a 2D plan) |
| `pocket_hsm.rs:299-303,306-308` | #1950 air plan over the load; Outside piece with no air start; `pl.refused` (budget) | refuse → rings / zones | 2D |
| `pocket_hsm.rs:254-256` | No entry room in the centre | R | 3D reason |
| `pocket_hsm.rs:281-284` | Second piece with no dive room | **piece left uncut**, note only | 3D reason drops 2D |
| `pocket_hsm.rs:216-226` | Helix radius does not fit | **M**: helix narrowed + note | 3D |
| `ad/mod.rs:34-38,124,243,323-333` | Load past bound: `OVERLOAD_CAP`=2× load | **M**: overload cut up to the cap and named; past it the stock is left (→ rest gate) | 2D |
| `ad/budget.rs:59,63,73` | `LEAST_WORK_MAX`, `WORK_MAX`, `GEOM_MAX` | refuse → rings (never hang) | 2D |
| `pocket_air_seat.rs:67-75` | Entry is not Helix/Plunge | zone plan refused ("only a helix or plunge descends there") | **3D decides 2D** |
| `pocket_air_seat.rs:79-84`, `kernel_air.rs:22` | Kernel air side with room `reach` | no air side → old plan; kernel error → named fallback | 2D |
| `pocket_air_seat.rs:118-123` | Descent seat: `dive_room`, `in_air`, inside open, room ≥ helix | refuse `NO_AIR_ROOM` | 3D |
| `pocket_air_seat.rs:124-126` | — | **M**: first walk point overwritten to the helix west point | 3D edits 2D |
| `pocket_air_seat.rs:127-129` | Crossing | refuse | 2D |
| `pocket_air_seat.rs:130-133` | `over_budget` | refuse | MIX |
| `pocket_air_seat.rs:136-138` | **any** retract hop (`z.hops()>0`, `ad/air_zones.rs:188-191`) | refuse | **3D decides 2D** |
| `pocket_air_seat.rs:139-144` | Load > limit; rest > 2% | refuse | 2D |
| `pocket_air_seat.rs:215-216` | Troch return = Retract | refuse zone plan | 3D |
| `pocket_air_seat.rs:219,229-234` | — | **M**: entry forced to Plunge, Return settings ignored, + notes | 3D overrides user |
| `pocket_air_seat.rs:239-247` | Custom troch engagement, re-measured on the posted path | refuse zone plan → bores | 2D (on 3D output) |
| `adaptive_troch_check.rs:31-34,123`, `adaptive_troch.rs:286-294` | Troch clean-up peel over the engagement limit | **M**: peel step stepped down; still over → note → advisory `EngagementExceeded` | 2D |
| `adaptive_troch.rs:315-327` | Custom engagement on the bored lanes | R | 2D |
| `adaptive_troch.rs:332-352` | Finite / confined to centre / crossed pairs | R | check |

### Path modification inside the 2D planners
| Site | Checks | Action | Layer |
|---|---|---|---|
| `zn/clear.rs:378-398` (`choose`) | Trial pass load > limit | **M**: depth × `SHRINK`; at min depth, **hold the tool off the spot** (crumb left); R after `MAX_HOLDS`=120 | 2D (this is the adaptive algorithm) |
| `zn/clear.rs:331-362` | Pass cap `MAX_PASSES`=400; projected passes > `OVER_CAP`×cap for `RATE_PASSES` | stop the zone / R | 2D |
| `zn/clear.rs:292-295` | Descent room near the first pass / straight lead-in | R | 3D |
| `zn/plan.rs:54-84` | Air room; a zone open to air; zone reachable | R | MIX |
| `zn/post.rs:65` → `ad/air_zones.rs:144-147` → `ad/air_uncross.rs:28,100,158` | **Crossing law**: kept vertices within `SNAP`=1e-5 **snapped in**; crossing chords **dropped**, the walk split into runs | **M** | 2D |
| `zn/post.rs:72-75` | A run that no floor link reaches | **M: run dropped** (left standing), counted `unlinked`, note `zn/plan.rs:85-87` | **3D decides 2D** |
| `zn/post.rs:22,104-109` | Link lands on the start or one of the first `LAND_TRIES`=6 chords | **M: leading chords cut off** | 3D decides 2D |
| `zn/post.rs:43-45`, `ad/air_zones.rs:29-38,132-137` | Router budget `ROUTE_MISSES_MAX`=256 / per-link 12 / early 64 | R zone plan (→ fallback) | 3D |
| `zn/troch.rs:42,245-247` | `MAX_LOOPS`; a loop that crosses a posted walk | lane ends | 2D |
| `ad/air_rings.rs:23,96-98` | `MAX_FRONTS`; crossing chords dropped (`air_uncross`) | M | 2D |
| `ad/air_chain.rs:53-73` | In-plane chain link leaves the centre / crosses / overloads | → hop | 3D |
| `ad/air_links.rs:37-47,81-85` | LinkLaw return legal, lead crosses | → retract hop | 3D |
| `ad/lift.rs:177-275` | Per piece: straight return, ride, `high`, `late`, routed, else hop with `landing`+`extend` (**M**: piece extended back to a landing) | link choice + M | 3D |
| `ad/lift_link.rs:31,183` | Return crosses an earlier return | **M**: lift raised (1–5× MICROLIFT) | 3D |
| `ad/lift_coarse.rs:41,76` | Long chords change the stock | keep short chords | 2D |
| `zone_left.rs:76` | Pieces with no legal centre | W (advisory `AreaLeftUncut`) | 2D |
| `part_fold.rs:36`, `gen:1373-1389` | Part past the stock | **M** region and outline | 2D |

### Posting layer (3D) fallbacks
| Site | Checks | Action |
|---|---|---|
| `pocket_emit.rs:75-79` | Arc XY entry | M: first ring reseated |
| `pocket_emit.rs:81-86` | Predrilled | M: plan reseated on a hole |
| `pocket_emit.rs:96-104` → `arc_proof.rs:83` | Arc fit proof (area, kink) | arc → biarc → chords |
| `pocket_emit.rs:166-205` → `arc_cross.rs:265` | Arcs cross (law (a)) | M: arcs given back to chords, repost (several rounds) |
| `pocket_emit.rs:150` | Relief spur reachable | M inject / W miss |
| `pocket_over.rs:137-144` → `adaptive_helix_pitch.rs:48` | Helix lap over `OVERLOAD_CAP` | M pitch lowered; R if too many turns |
| `pocket_over.rs:165` | Outside Arc with no air room | R |
| `ladder_links.rs:181-211` | Keep-down link proved (`link_proof` `:306`, `through_cut` `:293`) | F → lift to retract/clearance, tallied |
| `ladder_links.rs:225-228,230-240` | Predrilled-only into solid; non-centre-cutting into solid | R (via note → `approach::refusal`) / F helix-or-ramp restart |
| `descent.rs:139-170,180,192-236` | Helix fits? ramp length? centre-cutting? | F helix→ramp→plunge, `Descent::Named` stand-in note → advisory `EntryStandIn`/`StandInDive` |
| `descent_dive.rs:184` | Helix would cross | F |
| `pocket_emit.rs:220-225` | `approach::refusal` (unsafe entry/return notes); non-finite | R |
| `adaptive_troch.rs:233-258` | (own emitter) | rapids to `hop`, feeds down from material + `DEFAULT_PLUNGE_HEIGHT` (`:252`) |

---

## 3. Gouge checks: planner vs verify

**In the planner** (these prevent a gouge by changing the plan; the user gets no report):
- Legal centre areas: `non_sliver_center(r+leave)` (`pocket_seat.rs:69`, `adaptive_troch.rs:190`); the zone map's legal centres stay r+leave off the keep (`zn/map.rs:72`); part fold (`part_fold.rs:36`).
- Arc proof in the centre area (`arc_proof.rs:83`); blends with `Legal{region}` (`pocket_emit.rs:121-127`).
- Link legality: `LinkLaw::legal` (disc over no stock and no wall, inside the centre; `ad/lift_link.rs:135-160`); exact swept proof (`ad/lift_swept.rs:105`); routed free map (`ad/route.rs:28,95`); the band of walls widened by the route margin (`ad/air_zones.rs:231`).
- Descent: `dive_room` / `in_air` (`pocket_air_seat.rs:118-123`, `pocket_hsm.rs:221,250-256`); `plunge_law::into_solid`/`disc_into_solid` (`ladder_links.rs:225,233`); keep-down `link_proof` + `chord_hits_plan` (`ladder_links.rs:306`).
- Trochoidal `confined` to the centre → R (`adaptive_troch.rs:356-368`). This one refuses, it does not modify.
- The crossing law is not a gouge check, but it is applied as a modification (snap/drop/arc give-up) in `air_uncross`, `zn/post`, `arc_cross`, and as refusal in `guard`.

**In sim verify (report only; they block the post):**
- (a) Crossing: `ver/engine.rs:64` → `crossing::crossings`. Blocks.
- (b) Tangency gouge: `ver/section.rs:77-151`. "Cannot prove the slice" → Gouge (`:100-102`); centre inside the section (`:113-115`); `region_gouged` against the verify region's edges (`:134-137`); **`section_gouged`** against the model section above the move (`:138`); the whole-move `wall_gouge` (`:144-146`) runs in Boundary mode only, so **not** for this op: Adaptive2D verifies in `Mode::Area` (`crates/app/src/operation/kinds.rs:2092`; `section::judged` true, `ver/section.rs:52-57`), where `segments` reads every chord of a move along its whole length (`:60-61`). Ramps and helices are read on the deepest level's section (conservative; `:62-70`). Blocks.
- (b2) Solid law with the real tip: `ver/section.rs:303`. Blocks.
- (c) Shank/holder reach, (c4) kerf; (c2) bands vs fixtures; (d) rapids in stock `ver/engine.rs:135`; (d2) rapids vs fixtures. Block.
- (d3) Plunge depth `ver/engine.rs:151`, **advisory**. `PlungeIntoStock`, `StandInDive`, `EntryStandIn`, `EngagementExceeded`, `AreaLeftUncut`, `StrategyFallback` are also **advisory** (`ver/warning.rs:226-241`).
- App-side extras: `contain_into` for kept/neighbour parts, `verify_avoid`, prior re-reads and acquittals (`gen:4775-4800`, `gen:5040-5068`).
- The verify region for a zone plan is widened past the stock by `zone_verify_region` (`pocket_air_seat.rs:267-274`). It is built from the inputs (region + window − outline), not from the plan.

---

## 4. Proposed simple 3D layer

### Interface (deterministic)
```
Plan2D (per level, or one shared by all levels):
  walks: Vec<Walk>               // XY cutter-centre polylines/arcs, in cut order
  joins: Vec<Join>               // per walk after the first:
     Join::Floor(Vec<Point2>)    //   an XY route the 2D layer proved over cleared floor (or empty = straight)
     Join::Away                  //   no floor route: the 3D link type decides (retract/clearance)
  entry_xy: Vec<EntryXY>         // per descent: the seat point (+ helix room it guarantees)
Params3D: levels (top, bottom, stepdown, equal steps), clearance/retract/feed heights,
          entry = Plunge | Ramp(angle, max_len) | Helix(r, pitch),
          floor link = Microlift(h) | KeepDown, away link = Retract | Clearance,
          feeds.
→ Toolpath (G-code moves). No geometric test; no fallback; no plan change.
Gouges, crossings, and plunges into solid are reported by verify; a blocking warning holds the post.
```
Rules in the 3D layer are tables, not checks. Per level, per walk: if it is the first walk, descend by `entry` at its seat. If it has a `Floor` join, apply the floor link (microlift: feed up h, traverse the route, feed down along the lead). If it has an `Away` join, apply the away link and descend by `entry` at the walk start. The same inputs always give the same moves.

### Delete from the 2D planners, or move into 3D as a plain rule
- Link choice and heights in 2D: `ad/lift.rs:177-275` (schedule: high/late/hop/landing/extend), `ad/lift_link.rs` (`Return.lift/high`, `LIFTS`, `high()`, `late()`), `ad/air_links.rs`, the hop branch of `ad/air_chain.rs`. The 2D layer keeps only "a floor route exists: these XY points" (the route and swept proofs are XY questions on the 2D stock, so `route.rs`/`lift_swept.rs` stay 2D and answer `Floor(route)` or `Away`).
- 2D gates that judge link counts and Z: `HOP_BUDGET` and `levels` in `over_budget` (`pocket_hsm.rs:128-145`), `z.hops()>0` (`pocket_air_seat.rs:136-138`), `HOP_CAP` (`ad/lift.rs:127,183,296`). `MOVE_BUDGET` stays as a never-hang refusal, but counted on the 2D walks.
- Entry-type gating in 2D: `pocket_air_seat.rs:65-75` (ramp/arc refused), `:219,229-234` (forced Plunge), `:215-216` (Retract refused); helix narrowing `pocket_hsm.rs:216-226`; first-point overwrite `pocket_air_seat.rs:124-126` (the 3D layer starts the helix at the seat).
- "No link → drop the run / cut the lead" in `zn/post.rs:72-75,101-109`: become `Join::Away`; the run is kept.
- Posting fallbacks: `ladder_links.rs:181-211` keep-down → lift (use the 2D join instead); `descent.rs:139-236` helix→ramp→plunge stand-ins (emit the asked entry); `adaptive_helix_pitch` (refuse up front at validation, or emit as asked); `pocket_emit.rs:75-86` reseats (this is 2D work: seat choice); `carry_need!` rerun (`gen:1442-1446`) becomes a level parameter.
- The Trochoidal second emitter `adaptive_troch.rs:228-329` is replaced by the same 3D layer (its lanes become walks, and each bore helix is an entry).
- Plan fallbacks are user-visible strategy switches: Offset rings (`pocket_hsm.rs:61-92`), Auto → plain (`adaptive_auto_air.rs:90-98`), microlift → whole spiral (`ad/lift.rs:302-310`). These are 2D; whether they stay is a separate question from the 3D split. The "never silent" rule allows them (each one is named, plus `StrategyFallback`), and they are not path modification inside 3D.

### Keep in 2D (the adaptive algorithm itself)
The load control (`zn/clear.rs` depth shrink and hold-off; the HSM bound), the crossing law on XY (`air_uncross`, `guard`), the arc fit with its proofs (could move to 2D output, before 3D), the budgets that bound time, `left_uncut` as a W.

### What the 2D layer must then guarantee
1. Every cutting centre point lies in the legal area (region eroded by r+leave, or the open zone area for an air plan), arcs included. Verify (b) only reads the verify region, and for zone plans that region is widened past the stock (`zone_verify_region`).
2. The walks do not cross at one depth (law (a) blocks), and no `Floor` route crosses a walk or another route **in XY**. A simple 3D layer with one microlift height can no longer raise a crossing return (`LIFTS`); verify (a) would block it.
3. Each `Floor` route's swept disc lies over floor that is cleared by the time it runs (today `LinkLaw`/`lift_swept`). Verify does not check this (see risk 1).
4. Each seat has room for the asked helix or ramp, or the 2D layer refuses by name. A descent in the air must be in the air (today `in_air`/`dive_room`).
5. The 2D order is consistent with the entries: a walk reached `Away` starts where the asked entry is allowed (the solid-start rule for a non-centre-cutting tool).

### Risks under the Prime Directive
1. **A feed through standing stock is not a gouge.** I checked every law that `ver/engine.rs` runs, (a) through (f2) (`:64-165`). (b)/(b2) read part walls and the model section; (c)/(c4) read the shank and holder bands; (d) reads rapids only (`:135`); (d3) reads feed **descents** only and is advisory (`:151`); (e)/(f) are cycle reach and finish envelope. No law reads a horizontal feed link through rest stock: a feed is cutting by definition. A microlift or keep-down traverse at floor+h over uncut stock (an overload, or a broken tool) is caught by no blocking law today. The planner's `LinkLaw` is the only guard. Either the 2D layer keeps proving `Floor` routes (guarantee 3), or a new blocking verify law ("feed link through rest stock") is needed before the planner checks go.
2. **Plunges into solid are advisory.** `PlungeIntoStock`, `StandInDive` and `PlungeTooDeep` do not block (`ver/warning.rs:233,236-237`). They are visible but do not hold the post. Today a non-centre-cutting tool into solid is stopped by the ladder (`ladder_links.rs:225-240`: a helix/ramp restart, or a note) and by `approach::refusal` (`pocket_emit.rs:220-222`, `crates/motion/src/approach.rs:255`, `CENTER_CUT_REFUSAL`), which turns the note into a refusal. If the descent fallbacks (`descent.rs:139-236`) are removed, that refusal must survive in the simple 3D layer as a plain rule ("entry = Plunge and the tool is not centre-cutting and the walk start is not cleared → refuse"), or those warnings must block for a non-centre-cutting tool. Otherwise the only signal left is advisory.
3. **Helix/ramp out of room.** Verify (b) reads ramp and helix moves conservatively on the deepest section (`ver/section.rs:62-70`), so a wall gouge is caught and blocks. An entry in the air past the stock is checked against fixtures only when fixtures are modelled (`AUTO_FROM_AIR`, `adaptive_auto_air.rs:37`).
4. **Crossings.** Law (a) blocks, so a crossing becomes a visible error (allowed), not a gouge. But the ops that the lift raise or the arc give-up (`arc_cross.rs:265`) fixed today will fail. Keep the arc give-up in 2D output, or accept more refusals.
5. **Loss of fallbacks means more refusals.** Areas that today post Offset rings or the whole spiral will error out. A visible refusal is permitted; a hang is not, so keep the budgets (`ad/budget.rs`, `zn/clear.rs` caps, router budget, `MOVE_BUDGET`) as refusals.
6. **The verify region trusts its inputs.** `zone_verify_region` opens a window outside the stock; if the outline is wrong (clamps, a part past the stock without the fold), verify reads the air as free. Keep `part_fold` and the input-only construction.
7. **Quality is not safety.** Load overrun (`EngagementExceeded`) and left-uncut are advisory. A simpler 3D layer does not change them. But a ramp lap and helix pitch over the load cap (`adaptive_helix_pitch`) become unchecked unless the pitch is validated up front.

---

## 5. Where the stock outline is read today (one place to swap in a selected stock contour)

The outline is not a user selection. The Geometry page shows "Whole stock contour (default)" (`crates/ui/src/egui_app/geo_page.rs:139`), and the outline is derived from the Setup stock solid.

| # | Reader | file:line | What it does with the outline |
|---|---|---|---|
| S0 | `stock_region_gen` = the judged stock sliced (`judged_stock` + `slice::project`) | `gen:370-372` (`gen:432`) | The **root** for untilted ops |
| S1 | `pass_start_stock::footprint` = the judged stock's silhouette in the op frame (sliced + down-face shadow, #5821; tilted: the projected local facets) | `app/src/operation/pass_start_stock.rs:39-59` | **The single producer** of the outline the Adaptive plans read |
| S2 | `side.stock` (Inside/Outside, no rest) | `gen:1350-1356` | Feeds `StartSide` |
| S3 | `air_stock` (Auto; no rest, band or avoid) | `gen:1365-1367` | Feeds `adaptive_op_spiral` / `_trochoidal` |
| S4 | Part fold: the outline joined with the part outside it | `gen:1373-1389`, `m2d/part_fold.rs:36,54` | Replaces S2/S3 and the region |
| S5 | Corner relief reads `stock_region` | `gen:1321`, `app/src/operation/corner_relief.rs:234,263` | Relief validity |
| S6 | Verify region: `zone_verify_region(outline)`, the outline from the fold or S2/S3 | `gen:1464-1468`, `m2d/pocket_air_seat.rs:267-274` | Opens the air past the outline to law (b) |
| S7 | Motion consumers of `side.stock` | `kernel_air.rs:26`; `pocket_air_seat.rs:85,189,214`; `adaptive_auto_air.rs:55-57,113`; `pocket_hsm_start.rs:45`; `ring_side.rs:51,58,77`; `level_rings.rs:181,221`; `ring_links.rs:93`; `air_entry.rs:80` | Air side, zone map keep/air, descent `in_air`, ring order, ring links, air room |
| S8 | Verify's own stock: `stock_facets` / `stock_top_z` (the 3D solid, not the outline) for (d) rapids in stock, (d3), (d4) | `gen:~4735-4800`, `ver/engine.rs:135-160` | Independent of the outline |

**The swap point.** Replace S1's result (the two calls at `gen:1353` and `gen:1366`) with the selected contour when one is given. S2 to S7 all derive from it. S5 reads `stock_region` (S0) directly, so it must be routed through the same value.

**The risk this creates.** A selected contour that is *smaller* than the real stock makes real metal read as air. The descent in the air and the walks past the edge would then cut real stock. S8 (verify) still reads the real 3D stock, but only rapids-in-stock blocks; a feed or plunge into it is advisory or not read (see §4, risks 1 and 2). So the op must check the selection against the setup stock: the contour must contain the stock's footprint (S1) on every open side it plans from, else refuse by name. The alternative is a new blocking verify law for "descent/feed in declared air that hits real stock". A *larger* contour is safe: less air, and more walls kept.

---

## 6. Under the Prime Directive: what reports and blocks, and what stays a path change

Lead's rule: a detected gouge or collision **blocks the post** with a visible diagnostic; never a pass-through warning, never a silent path change. Below, "construction" means the algorithm builds the path from its inputs. Nothing finished is detected as bad and then patched.

### A. Become (or stay) "report and block" in sim verify, with planner repair removed
| Check | Today | Becomes |
|---|---|---|
| Wall/part gouge: law (b) region + `section_gouged` (`ver/section.rs:100-139`), (b2) solid (`:303`) | blocks | stays blocking; it is the gouge gate for the 3D layer |
| Feed crossing: law (a) (`ver/engine.rs:64`) | blocks; also *repaired* by the lift raise (`ad/lift_link.rs:31,183`) and by arc give-up (`arc_cross.rs:265`) | blocking only; remove the lift-raise repair from 3D |
| Rapids in stock (d), shank/holder (c, c4), fixtures (c2, d2), avoid, `contain_into` parts | block | unchanged |
| **Feed link through standing stock** (microlift / keep-down traverse) | not read by verify; prevented in the planner (`LinkLaw`, `lift_swept`, `ladder_links.rs:181-211` keep-down proof → lift) | **new blocking law needed** (feed link vs. rest stock at link height). The 3D keep-down→lift fallback is removed |
| **Plunge into solid with a non-centre-cutting tool** | `PlungeIntoStock`/`StandInDive`/`PlungeTooDeep` advisory (`ver/warning.rs:233,236-237`); repaired by stand-ins (`descent.rs:139-236`, `ladder_links.rs:230-240`) | **blocking** for a non-centre-cutting tool (a collision); advisory for a centre-cutting tool (a load risk). Stand-in entries are removed |
| Helix/ramp out of room → wall gouge | prevented by helix narrowing (`pocket_hsm.rs:216-226`), `helix_cross_fallback` (`descent_dive.rs:184`) | the asked entry is emitted as asked; law (b) blocks the gouge (ramps and helices are read conservatively, `ver/section.rs:62-70`) |
| Helix lap over the load cap | pitch silently lowered (named) (`adaptive_helix_pitch.rs:48`) | refused at validation (a parameter error), never changed |
| Descent in the air lands on stock | prevented (`in_air`, `dive_room`, `pocket_air_seat.rs:118-123`) | the seat stays a 2D construction (below); backstop: make (d3) block when the descent was declared "in air" |
| Selected stock contour smaller than the real stock (§5) | n/a | refuse at the op, or a blocking verify law |

### B. Stay as path changes, and why they are allowed
| Change | file:line | Why it is not "silent alteration of a detected fault" |
|---|---|---|
| Legal centre areas: erode by r+leave; zone-map legal centres; part fold | `pocket_seat.rs:69`, `zn/map.rs:72`, `part_fold.rs:36` | Construction: the path is *built* inside the legal area; nothing is detected and moved. Verify (b) still convicts any escape |
| Load control: depth shrink, hold-off, overload cap | `zn/clear.rs:378-398`, `ad/mod.rs:243,323-333` | It is the adaptive algorithm's definition (constant engagement), not gouge repair. The crumbs left and the overload are named (`AreaLeftUncut`, worst-load note) |
| Crossing law on 2D walks: snap within 1e-5 mm, drop crossing chords and split the walk | `ad/air_uncross.rs:28,100,158`, `zn/post.rs:65` | 2D construction of walks that obey law (a). It is not a gouge fix. It cuts *less*, never more, and what is left is measured by the rest/left-uncut readings |
| Arcs given back to their chords | `arc_cross.rs:265`, `arc_proof.rs:83` | The chords are the plan itself; the arc is only an encoding. It goes back to the exact plan, and the tally is noted (`pocket_emit.rs:217-219`). It belongs at the end of the 2D layer |
| Floor route found or not (`Join::Floor(route)` vs `Join::Away`) | `ad/lift_link.rs:161`, `ad/route.rs:95`, `ad/lift_swept.rs:105` | Stays in 2D as construction: it chooses which input the 3D table gets, and the 3D layer applies the user's away-link to `Away`. The XY walks are unchanged. The "run dropped when no link" behaviour (`zn/post.rs:72-75`) and the lead cut (`:104-109`) are **removed**: such a run becomes `Away` |
| Entry seat (XY of each descent, with room for the asked helix/ramp, or refuse) | `pocket_hsm.rs:206-228` (without the narrowing), `zn/entry.rs` | 2D construction of where to go down. No room → **refuse by name**, never narrow |

### C. Removed outright (path changes or plan switches made for 3D reasons)
Hop budget and hop refusal (`pocket_hsm.rs:128,141-142`; `pocket_air_seat.rs:136-138`; `ad/lift.rs:127,183,296`); the level count in `over_budget` (`pocket_hsm.rs:133`); entry-type gating and forced Plunge (`pocket_air_seat.rs:65-75,215-219,229-234`); first-point overwrite (`:124-126`); stand-in descents (`descent.rs:139-236`); keep-down→lift (`ladder_links.rs:181-211`); lift-height raise (`lift_link.rs:31`); the Trochoidal second emitter (`adaptive_troch.rs:228-329`) → the shared 3D layer.

### D. Strategy fallbacks (2D, outside the 3D split)
Offset rings, Auto→plain, ring order→Auto, microlift→whole spiral (§2 "Plan-level fallbacks"). They are not gouge repairs. Each is named and raises `StrategyFallback`, so they meet "never silent" as they are. Recommended: keep them, because they are a different question from the 3D layer. Turning them into refusals is a product choice for the user ("elevate errors").
