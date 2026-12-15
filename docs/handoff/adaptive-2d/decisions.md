# Ledger: 2D Adaptive run (orchestrator)

**Resuming? Read HANDOFF.md first.**

Base branch `adaptive-2d/base` (local, Camcraft2) = fork PR #4 head + p1-2d-bugs + p3-verify (1a4ae69c9) + fork main.
Integration happens on `adaptive-2d/integration`. Nothing is pushed to GitHub; PR #4's branch and main are untouched.

## Settled (recommended options; U1-U6, DA-DC are the user's)
- D1 union. D2 Left/Right toggle first. D3 AreaLeftUncut above 1 mm2 or 0.1%. D4 fallbacks kept, named. D5 cap 2.0, advisory, visible.
  D6 BREAKING per change with evidence. D7 refuse by name. D8 refuse. D9 2D layer. D10 advisory Warning. D11 replaced by DA.
- A3: a loop with side Outside plans from the air in phase S1 (lifts `around_band` for it). A selected stock contour is NOT a rest pass and
  never turns the air plan off (S2 = P5). The gate stays for rest against previous operations (F21) and Do-not-touch, because there the
  in-process stock is not a 2D outline the air plan can read; those keep their named note.
- A5: with a selected contour, V1, V3, (d), (d2 vs stock) read the declared contour extruded over the stock's Z range as stock. Part, shank/holder,
  fixtures, avoid and kept parts laws are unchanged. A visible non-blocking note says the stock is declared by the user.
- A12: lobe pass `minus_standing` stays held; ACC-5 decides. If ACC-5 shows "loop crosses itself", it is landed with that as its red case.
- A14: the helix pitch refusal at validation applies only to a seat in material. A seat in the air plunges straight (F39) and is exempt.
- A15: walled shelf not reachable from the air -> P4b (a zone with no air reach gets an Away seat with its own material entry).
  "cuts past the finish surface" on Spiral Auto -> traced with ACC-5 before P4b, fixed in P1 step 6 or P4b by cause.

## Phases
| Phase | Branch | State |
|---|---|---|
| P1 steps 0-2 (net, bugs 4, 3) | in base | done by earlier agents |
| P3 V1, V2 | in base | done by earlier agents |

## Wave 1 (dispatched 2026-12-13)
| Stream | Branch adaptive-2d/... | Agent id |
|---|---|---|
| A10 acceptance net | acc-fixtures | ae86400b5f3fefe03 |
| S1 loop side A1-A3, DC | selection | a2eb7cebeaebfbb2a |
| A4 narrow band | narrow-band | ac153ae0468c9c05f |
| P3 V3, F27-F30, D10, A11/bug 8 | p3-verify | a3e28b7a12fd6339d |
| P1 bug 1 lanes | troch-lanes | aa4a8f5818d11cca5 |

Next: integrate + independent review -> P2 (arc leads in/out, DB, A6) + A8 min radius + A9 link feed -> P5 (DA) -> hand-test build for the user
-> P1 steps 6-7 -> P4a/b/c -> P6. Every branch gets a review by an agent that did not write it, then a quick gate on integration.
Build box: the build server, env ~/git/Camcraft2/.build/env (own Rust 1.100.1, CARGO_HOME outside the checkout, sccache), tree ~/git/Camcraft2.
- USER RULE 2026-12-13 (replaces an earlier /home-only one): RAM disk is fine; on disk modify nothing but ~/git/Camcraft2. Env, toolchain, helper: ~/git/Camcraft2/.build.
  Targets, sccache, CARGO_HOME, TMPDIR: /dev/shm/camcraft2. Leftovers NOT yet removed (ask the user): ~/.cache/camcraft2, /var/tmp/camcraft2, pip files in ~/.cache/pip.
- Base 1722dc1c1 builds clean (`cargo build --locked --workspace --tests`, 41 min). Its 71 GB target was deleted by the command the user rejected (it ran anyway).
- S1 data model: 2dad9eb48 on selection (tests not yet green).
- Old folders ~/.cache/camcraft2 and /var/tmp/camcraft2 deleted with the user's OK.
- A10 harness: df6498a7f on acc-fixtures (checker 13/14 green before a wording fix, not rebuilt). Selection worker merges it after its own green run.
- 21:20 local: V3 committed (43633331b). Baseline written (acc-baseline.md): V1 film + Crossings hold ACC-2/3b/4, both traced by the p3 worker. ACC-5's main cause is the move cap (162540 > 120000, 20 levels); "loop crosses itself" and "cuts past the finish surface" NOT reproduced, so A12/A15 have no red case yet.
- Thin bands: 19 of 21 pins pass (dirty snapshot on ace1b2f07); open: triangle, 5 mm band on an L.
- Selection: Outside loop plans from the air; held by Crossings. Ring (Inside+Outside): 9.2% left -> falls back; contradiction "two sides on one loop" NOT refused (worker's test caught it).
- A10 done: 6b71b2999 merged into adaptive-2d/integration (tests only). Checker review running.
- USER DECISION DD (2026-12-13), replaces the strict lead rule: "I use 2D adaptive for floor finishing sometimes. This sounds like the lead in needs to be 2 parts: a Z lead in
  then an XY lead in. The Z lead in should finish before re-engaging the cut and the XY lead should begin engagement". Read as:
  DD1 Z part: the whole descent / landing ramp reaches the cutting Z while the tool is clear of all stock to cut (in air or over cleared floor). Any stock contact there blocks (V1/V3).
  DD2 XY part: at the cutting Z, a tangent arc that MAY cut; its engagement grows from zero and never exceeds the target load; it ends tangent on the pass. Cut feed. Min radius applies.
  DD3 applies after every descent and after every lifted link. Stay-down links (DB) have no Z part, only the XY arcs.
  DD4 lead-out is the mirror (our reading, the user spoke of lead-in): the XY arc leaves the cut until clear, only then Z rises.
  DD5 floor finishing is a real use: one level, a thin skin of floor stock. The Z part must not land on uncut floor skin.
  DD6 USER (2026-12-13): "I think the Z part should be an arc". The Z part ends in a vertical arc of radius Rz, in the vertical plane that holds the XY arc's start tangent.
      It runs out horizontal at the cutting Z exactly at the XY arc's start A, moving along that tangent: no stop, no kink between Z part and XY part. Lead-out: the mirror.
      - Above the arc the tool comes straight down (level start, seat in air). On a link lifted by h < Rz only the last part of the arc is used (height h), so it starts at a slope.
      - Room: the 2D layer proves the run-in (the straight XY stretch behind A that the arc covers, at most Rz long) clear of all stock and legal. No fit -> refused by name (D7), not shrunk.
      - Setting: "vertical lead radius", separate for in and out, its own field; old files keep today's output. Orchestrator's default when leads are on: 10% of D (changeable).
      - Posting: G2/G3 exist only in XY/XZ/YZ planes, so an oblique vertical arc is posted as short lines within the operation's chord tolerance; never as a wrong-plane arc.
      - Feed: the vertical arc runs at the cut feed; the straight drop above it at the plunge feed, the link route at the link feed.
      - MoveRole: Descent (level start) or FloorLink (link), so V1/V3 hold it clear of stock. Arc spans count as the Z part, not as the XY Lead.
  A descent in material (closed pocket, helix/ramp) keeps A6: no air to land in, no arc owed, not a refusal.
  (b) Trochoidal is judged against its own Max engagement, Spiral against the target load. (c) `ACC:` ignores stay while phases land; every one must be gone or turned
  into the known-fail marker (needs a GitHub issue) before a PR, because the heavy lane would be red.
- Wave 2: arc-leads (P2 + A6/A7/DB), radius-feeds (A8, A9/F34/F33), crossings (trace + fix Crossing), review (A10 checker). All from integration.
- V1 film: fixture C has up to 0.128 mm real standing stock under 40 blocked links, above the planner's own GRAZE 0.05 mm (lift_link.rs). Planner defect first; V1 tolerance only for a derived residue.
- Crossings: 0 in 51 motion-only plans (Links::PLANAR), so compare motion-only vs generate on ACC-2.

## TODO (user asked to keep; not scheduled)
- T1 (user, 2026-12-13: "keep this as a TODO but it should be possible to post an arc on a different plane"): post the vertical lead arc as a true arc instead of short lines.
  Axis-aligned planes: G18/G19 with G2/G3. Oblique vertical planes depend on the control: 3D circular interpolation through a mid point (Fanuc-type G02.4/G03.4, Siemens CIP)
  or a rotated plane. To check per post from public control manuals; the short-line output stays as the fallback. Needs: arc kept as an arc (centre, plane normal) up to the post,
  a per-post capability flag, verifier and simulation reading it.

- USER DECISION DE (2026-12-13, question dialog): a lead arc MAY cross an EARLIER pass at the same depth ("Yes, leads only"). This loosens law (a) for role Lead against an earlier move at
  that Z only. Gouge, load and stock laws still apply to the lead. Cut/Cut, Cut/FloorLink, and Lead against a LATER walk still block. Why: 5% -> 98% of XY lead-ins fit (1449 walks).
  Needs a decision file in docs/decisions.
- USER DECISION DF (same dialog), replaces D7 for leads: a lead that does not fit becomes STRAIGHT for that one lead, with a visible warning that gives the count and the places ("Straight, with warning").
  Never a smaller arc, never a refusal of the operation. Our reading: each part falls back alone (XY arc misfit -> straight XY lead; vertical arc misfit -> plain descent/landing), and the
  safety of DD1 stays: the Z part is clear of stock in every case.

- USER DECISION DG (2026-12-13): "for the leads do some research on what other software does. In general if there is a minimum cutting radius if the lead is slightly smaller than it it should
  guarantee that the lead always fits". Read as a design guarantee, not a hope:
  - The area of legal centres is opened by a disc of the minimum radius Rmin (A8). Then each boundary point has a disc of radius Rmin inside the area, tangent there, so a lead arc of radius
    r <= Rmin (less a margin for tolerances) that is tangent to the wall at that point stays inside. Claim holds against WALLS only when the pass starts/ends tangent to the wall (or clear of it), not heading into it.
  - So the 2D layer must make pass starts and ends meet that condition. Load, stock under the Z arc, and later walks are separate conditions: each needs its own argument or a measurement.
  - REVERSED: the earlier orchestrator rule "lead radius under the minimum radius is refused". A lead radius slightly under Rmin is the normal, recommended setting (default when both are on: 0.9 Rmin).
    The minimum radius binds cutting passes; a lead has its own radius.
  - DF (straight + warning) stays as the safety net; with r < Rmin its count must be 0 on the acceptance fixtures, or each case explained.
  - Research on other CAM products: agent "lead research", output ~/.local/share/camcraft-adaptive/leads-research.md.
- Lead research done (leads-research.md). No product documents the user's guarantee; the geometry is sound (disc of Rmin tangent at P). Defaults settled: with Rmin set, XY lead r = 0.9 Rmin,
  vertical Rz = 0.5 Rmin (guaranteed run-in at r = 0.9 Rmin, 90 deg sweep, is 0.536 Rmin; checked). Without Rmin: r = Rz = 10% D, each lead tested. Rz = 0 allowed (no vertical arc).
  Straight fallback must be tested too (it can hit a concave wall where the arc fits). Not adopted: trying the other side / moving the start (would extend DF; ask the user only if misfits stay common).
- arc-leads: DG hypothesis confirmed (A, C, S): lead-outs hit the wall because pass ends slant 5-17 deg into it. Approved: trim the pass end (<= 2 mm, only with leads on, no stock left, load re-measured).
- 22:08: crossings fixed (bfd9efa43, 68bba701d), troch-lanes (bea8407f5), narrow-band (efb207af8), link feed (a92af51a9): committed, NOT reviewed/merged.
- Checker review (aeab04fbbb8193c1b): NOT yet fit as sole judge. Slips: dropped levels, stripped/renamed link roles, Descent label in closed pockets, short-piece overload, asks tested only one by one.
  Report acc-review.md. Author fixes 1-4 first; GATE: no acceptance pin is un-ignored before 1-4 are merged; reviewer re-runs the mutants. V1 role trust also goes to the p3 worker (product fix).

- WARNING INDEX (ui check_class.rs; four branches all used 33). Settled: p3-verify keeps 33-39 (AirDescentHitsStock 33, StockLeftUncut 34, LevelNotMeasured 35, AutoDescentPastStock 36, LeadOverLoad 37,
  MoveRoleMissing 38, CutTooDeep 39); CornerLeft (radius-feeds) 40; LeadStraight (arc-leads) 41; SetupStockAssumed (selection) 42; next free 43.
- Merge order amended: arc-leads merges radius-feeds 206b6fa33 by hand on its own branch. Lead fit on 21 fixtures, 669 passes, trim on: r=1 647/644, r=1.8 638/629, r=3 638/613 (in/out); wall misses nearly gone; the rest is mostly "no link reaches the lead".
- 23:35 RULINGS (orchestrator): (1) no proved low link -> return over the retract plane; stock is never left and a plan never falls back for lack of a low link. (2) the lead-out's vertical arc runs at the cut feed (DD6), not the link feed: fix in arc-leads. (3) feeds that descend on fallback ramps run at the plunge feed, not the cut feed (acc finding: 23.6 deg ramp at 1200, 300 asked).
  ASKED THE USER: sharp inside corner crescent (4.86 mm2) against the load limit; steepest feed for a tool that is not centre-cutting (now 45 deg); go-ahead for the merge of radius-feeds + test of integration 01a7793d0.
- 23:40 USER DECISIONS (dialog):
  DH: inside corners on thin stock: "this should be another pass that is below the load limit". The planner adds one or more lighter passes into the corner until only the tool radius remains; never over the load limit, never left with just a note (a warning only if a pass truly cannot fit).
  DI: steepest feed into stock for a tool that is not centre-cutting = the ramp angle set on the tool or operation; none set -> fixed 20 deg. (V2 rule; replaces 45 deg.)
  GO: undo the half merge of radius-feeds, give it to a sonnet agent on its own branch, test the combined code.
- acc-fixtures DONE at 8a1277ff7: all mutants caught on ACC-2 and ACC-5, clippy and debug tests green. "Caught" = the verdict text differs from the unharmed path (weak): the reviewer must re-run its own mutants (GATE still closed). Real product faults it found: (a) floor hops descend 0.3 mm diagonally at 1200 (plunge feed 300); (b) fallback ramps 23.6 deg at 1200; (c) laps through cleared stock labelled Cut (37 mm on ACC-2, 569 mm on Outside/Outside); (d) Post: a rapid Z25 to Z12 mismatch, not examined.
- 23:45 USER, addition to DH: the corner passes also never turn tighter than the minimum cutting radius. When that is set, stock left in the corner is EXPECTED: not a fault, no warning for that part. So: target = all a tool of radius r can reach while its centre path keeps radius >= Rmin (the opened legal centres); Rmin unset -> all the tool can reach. My reading: only stock that the Rmin-legal path could still reach but no pass under the load limit fits gets the warning; the Rmin leftover is at most a plain note. Acceptance AreaLeft must measure against the Rmin-opened area, not the tool-reachable one. A later rest operation from a selected stock contour clears the corners.
- 23:58 USER DECISION DE2 (dialog "Yes, leads only"): a lead arc may cross a LATER pass at the same depth too, clear of the part and within the load limit; every other crossing stays blocked.
- 00:02 DE2 ON HOLD: the user wants an artifact with examples of a lead crossing a later pass before it stands.
- DE2 FINAL (user, 2026-12-13, "kep them blocked and continue development"): leads may NOT cross a LATER pass. Replaces the earlier "Yes, leads only". Fix the planner instead (split sweeps, join test, pass end at a wall). DE (crossing an EARLIER pass is allowed) is unchanged.
- DJ (user, 2026-12-14), verbatim: "the planner should do the opposite - shrink the cut at the start and end and allow the full width cut in the middle. The cut does not have to be uniform engagement, just under the maximum". So: depth of cut varies along a pass, reduced only near the spots that need it; constant engagement is NOT a goal; the maximum load is the only bound and is not raised.
- DK (user, 2026-12-14), verbatim: "The passes I see with trochoidal don't seem to be working well. the transition strategy should be refined". Measured causes: neck lane runs through the open bay before it (P5t), one fixed loop width per lane, no widening at the exit (Et: bay never started, 72% left), loops off entirely under a minimum radius (D-shaped loop with sharp turns), loops only under method Trochoidal. Build after DJ (same machinery). Open question to user: blend under Spiral too?
- DK strategy (user, 2026-12-14), verbatim: "the strategy should be to clear with spiral first, then clear what cannot be cleared with spiral with tochoidal, then repeat". Given as the answer to "should Spiral switch to loops automatically, or only the Trochoidal method?"; orchestrator's reading (told to the user, not contradicted yet): one strategy, so loops come in automatically where passes cannot go, also under Spiral. Replaces the split by width (MIN_CUT_PER_D) and "neck lane first".
- Blend rulings (orchestrator, 2026-12-14): under a minimum radius a loop's way back is a microlift link, not a floor move (no self-crossing allowed); without one the floor return stays. Rt pin re-aimed to DK (passes only, same bounds). OPEN for the user: a 14 mm channel with a 10 mm tool leaves 1.994 mm of half-width (0.006 margin), so a 2.000 mm minimum radius refuses loops there.
- DH result (corner-pass, 2026-12-14): crescent Y/AN 4.86 -> 0.8-1.05 mm2 (0.16-0.20 mm thick) at 90 deg; 60 deg 12.5 -> 2.2-2.8; 120 deg cleared. Limit: the load gate's coarse reading (rim +0.125 mm, 0.083 mm cells) over-reads below ~0.45 mm turn radius (exact reading 2-10%). Ruling: keep the gate, warn over 1 mm2. ASKED the user: finer reading for corner passes only, same limit, in planner and acceptance check?

**DL (user, 2026-12-14):** "the linking strategy should have the option for a clearance Z link that does not have to navigate around the geometry. For the most part that should be used instead of Z down links" + "^^ when there is stock in the way". Reading: straight low link where it is clear; otherwise lift to clearance, straight over, down. Default. Routing round at low height only as a chosen option.

**DM (user, 2026-12-14, new planner concept, UNDER REVIEW, nothing built yet), verbatim:** "new planner concept: the stock is laid out on a grid (decided by cut tolerance parameter). There are 2 components to this algorithm: the link planner and the path planner. The path planner takes the stock and cutter at a point in time and finds the direction the cutter should move in to cut with a stepover up to the cut maximum. the stepover is measured as the overlap on the endmill perpendicular to the direction of cut. The endmill them moves one step and the planner repeats. The planner also must respect keep zones, but may move out into air zones. When the planner eventually runs out of cut, it falls back to the link planner to decide where the next cut should start and the linking strategy (linear XY moves only for the first prototype. If the path is obstructed make it a safe Z move) The link planner finds corner and sliver features where the cut should start, and if it cannot find those external features it should fall back into a helix or plunge depending on the operation parameters"

**DM approved (user, 2026-12-14):** "yes, build the prototype with the minimum radius included" + "build in this repo on a branch". Branch adaptive-2d/steer in ~/git/Camcraft (worktree .claude/worktrees/steer), base dcd79dd90. All other branches stay stopped. Prototype is for viewing only, not for cutting.

## Steer prototype, 2026-12-14 (lead of machine adaptive-2)
- USER: "This looks good.. implement the rest of the plan to build this toolpath into the application" = approval of README "Next steps" 4 (wire steer into the operation), given after the viewer of ACC-2, S, T, Q against the old planner.
- UNCONFIRMED (asked four times, no answer; recommended option taken, the user may overrule):
  - U-conv: conventional laps allowed where a climb lap has no straight floor link (T 35 %, ACC-2 3 %). Climb-only stays a parameter.
  - U-plunge: a straight plunge start is refused by name, also with a centre-cutting tool.
  - U-helix-load: the helix descent is exempt from the radial load limit, named in the notes; the first pass starts tangent on the cleared disc.
  - U-helix-r: default helix radius 3 mm when a minimum radius is set.
- Lead ruling: the loop way-back may finish the cut's film over its first 1 mm, never over the load limit (Q: 3.4 mm total, max 0.018 D).
- Lead ruling: sub-cell slivers. A conservative second grid layer is used: any stock touching a cell counts, and a cell is cleared only when fully covered. Load reading errs high only.
- Lead ruling (seam map, 2026-12-14): for method Steered the load gate is the user's overlap measure (steer/overlap.rs, safe layer), not the old raster reading. The raster's rim sits 0.125 mm outside the cutter and reads steer plans at 0.17-0.22 where the exact check (shapely, steer-lobe-check) finds at most 0.1526. The old methods keep their gate.
- Lead ruling: Steered is opt-in (AdaptiveMethod::Steered); the old planner stays the default and old files give byte-identical output.
- USER (2026-12-15), verbatim: "The decision for ramp vs straight plunge and ramp angle should be made based on operation parameters, not assumed by the generation code". Replaces U-plunge (a plunge is posted when the operation asks for one; V2 still blocks a non-centre-cutting axial feed), U-helix-r (no 3 mm default in the generator) and the fixed 20 deg of DI as a generator default. The entry kind, angle and helix radius come from the op/tool parameters; when one is missing or does not fit, refuse by name. Never substitute silently.
- USER (2026-12-15), verbatim: "make linking moves outside the stock linear rapids not helix". Reading: for Steered, a descent or link whose tool column is clear of stock and part (in air beside the stock) is posted as straight linear rapids (G0), never a helix or ramp. The op's entry kind (helix/ramp/plunge) applies only where the tool enters material. The existing laws (V1, V3, RapidInStock) still prove the column is clear.
- USER (2026-12-15), refining the line above, verbatim: "this should be rapid to arc height then arc in to Z final". Reading: in air, a rapid goes down to the arc start height, then a vertical arc (the Z part of DD6) ends horizontal at the cutting Z, tangent to the pass start. Lead-out is the mirror: arc up to the arc height, then rapid. The arc radius comes from the operation (DD6 "vertical lead radius"), not from a generator default. Arc at cut feed, role Descent; its run-in is proven clear of stock (DD1). Where it does not fit: a straight descent with a visible warning (DF).
