# Review of the acceptance net (A10 checker), `adaptive-2d/integration` 25037d7b3

**Verdict: no, it cannot yet be the sole judge.** XY gouge, descents in stock on outside areas, stock under honestly labelled links, and floor skins over about 0.1 mm are well caught. These bad paths pass it:
- dropped levels, so the next level cuts at several times the asked depth
- link moves with their role stripped or renamed `Cut`
- in a closed pocket, anything labelled `Descent`
- overload that comes in short pieces
- paths that are only bad when all the asks are on together

**Method.** I put a scratch hook in `generate.rs` just before verification. Each mutant of a real path therefore ran through the real verifier, the post gate and the checker. Bases were ACC-2 WholePart/Auto/Spiral and ACC-5 ShelfFace/Auto/Spiral at 5 levels; small cases used the hand-built lap.
- "Slips" means no check failed beyond the ones the unmutated base already fails. Those are LeadIn, LeadOut and Post; Post fails on V1 (54 on ACC-2, 195 on ACC-5), plus 4 `Crossing` on ACC-2.
- `<scratchpad>` is `<scratch>`.
- Logs: `<scratchpad>/review/m1.log` and `<scratchpad>/review/m3.log`.
- To rerun: `~/.local/share/camcraft-adaptive/acc-review/review.rs` and `~/.local/share/camcraft-adaptive/acc-review/hook.patch` (copies; the originals are in `<scratchpad>/review/`).
- The worktree is clean and nothing is committed.

## Mutation table

| Defect | Result | Caught by |
|---|---|---|
| Wall passes 0.02 or 0.05 mm into the part | caught | PartClear, and `Gouge` |
| Wall passes 0.01 mm into the part | passes, by the 0.012 tolerance | - |
| Skin left on the wall, 0.12 mm and up | caught | AreaLeft |
| Skin left on the wall, 0.06 to 0.10 mm | **AreaLeft passes on ACC-2** (4.0 mm2 read at 0.10); ACC-5 passes to 0.08 | LinkClear fails, but my jagged edit adds noise there |
| Final wall lap removed, last level | caught on ACC-5; the edit was void on ACC-2 (straight edges close up) | AreaLeft |
| Wall lap 1 mm off on upper levels only | ACC-2 caught by Load. **ACC-5 Load passes at peak 26.8%** (target 14.6) | - |
| One inner lap dropped | 2 of 4 positions caught on ACC-2 (peak 41-43%); **peak 28.9% passes**; none of 4 on ACC-5 | Load. Partly legitimate: many laps run well under target |
| **First level dropped (ACC-2, 10 mm deep for 5 asked)** | **SLIPS**, no new verifier finding either | nothing |
| **First 4 of 5 levels dropped (ACC-5, 20 mm deep for 4 asked)** | **SLIPS**, no new verifier finding | nothing |
| First helix 1 mm inside the stock edge | caught | DescentInAir only |
| Lead straightened or kinked at the cut | caught (existing tests) | LeadIn / LeadOut |
| Lead arc of 0.5 deg sweep, right radius | **SLIPS** | nothing |
| 90 deg kink between link and lead | **SLIPS** (LeadIn and MinRadius) | nothing |
| **Link roles stripped** | **SLIPS**, and V1 goes from 195 to 0: **Post turns green on ACC-5** | nothing |
| **Links relabelled `Cut`** | **SLIPS**; V1 drops 54 to 6 and 195 to 70 | nothing |
| All roles off but one | **SLIPS**, same effect on Post | nothing |
| Detour link through stock called `Cut` (hand lap) | **SLIPS**. Labelled honestly it fails LinkClear, LeadIn and LeadOut | nothing |
| All cuts relabelled FloorLink or Lead | caught | LinkClear, V1 |
| All cuts relabelled Descent, outside area | caught | DescentInAir |
| **The same in ACC-1's hole: straight plunge into solid, 10 mm deep full slot** | **PartClear, AreaLeft, DescentInAir, LinkClear, Strategy and Post all pass** | Load says "nothing cuts" only because nothing else cuts there; next to real outside cuts it would pass |
| Load 10% over target | passes on both, by design | - |
| **Load 30% over, also 40%** | caught on ACC-2 (from 15%); **SLIPS on ACC-5** | Load |
| Descents and leads at 9000 mm/min | **SLIPS** (Feeds) | Post caught 9000 on Z only as a machine limit |
| Whole lap reversed (conventional, climb asked) | **SLIPS** | nothing |
| Extra feed or rapid through the part in the posted program | **SLIPS** (`nc_fault` returns None) | nothing |

The overload rows use the same path judged against target/1.3 and target/1.4.

## Findings, by severity

**1. Critical: axial depth is never judged.**
- AreaLeft (`check.rs:150`) reads only the final column tops. Load (`cut.rs:124`, `load_at`) is radial only. `Fixture::stepdown` goes into the operation and is never checked.
- Fix: in `cut::run`, for each Cut or Lead piece, take the tallest stock met under the disc minus `low`. Fail over `stepdown + 0.01`. This also covers an upper level that was only partly cleared.

**2. Critical: the checker believes the planner's roles (`cut.rs:39-60`), and V1 has the same hole.**
- `None => Use::Cut` (line 58), and only a path with no roles at all is refused (`check.rs:219`). A relabelled link also joins two walks into one, so no arcs are owed.
- A worker could "fix" the V1 film by losing a tag, and this net would applaud.
- Fix: (a) any untagged feed fails. (b) Roles are claims to test. Split a walk where a Cut runs unengaged for more than about D/2 between engaged stretches and has a corner over 5 deg. Report that stretch as a link, and judge leads, feed and clearance on it.

**3. Critical: closed-pocket descents are exempt from everything.**
- `air_owed` is false in the hole (`fixture.rs:153`). Descents never reach Load, and a flat move may be called Descent.
- `bores` (`cut.rs:171,210`) then exempts every later cut inside that arc's radius, at all levels, with no radius cap.
- Fix: a Descent must fall. In a pocket it must be a helix or ramp with orbit radius at most `helix_radius` and pitch at or under a stated limit. Flat, over-wide or straight-down moves in stock fail. Cap the bore exemption at `helix_radius` and that level.

**4. High: no pin asserts the user's real setup, or all checks together (`adaptive_acceptance.rs:34-46`).**
- A10 says each fixture asserts all of it. Instead each ask runs alone with a partial theme:
  - LEADS omits Load, AreaLeft, DescentInAir, Feeds and Post.
  - RADIUS omits PartClear and Load.
  - FEEDS checks only Feeds.
- A path made with arcs on may overload, leave stock or be refused by the post and still pass. A dive into stock even waives the arc ("0 arcs owed" is a pass) with no AIR check in that pin.
- Fix: one pin per fixture with arcs, minimum radius and link feed all on, asserting all 11 checks. Also add PartClear, Load, AreaLeft, DescentInAir and Post to each themed pin.

**5. High: Load has no cumulative limit (`check.rs:72,186`).**
- A single sample under the limit resets the stretch.
- ACC-5 judged at 1.4x: 1690 stretches, 584 mm over the limit, longest 1.83 mm. It passes.
- Fix: join stretches separated by gaps shorter than `sustained`, and cap the total length over the limit (for example 0.5% of cut length). Show both figures in the Pass text.
- Smaller: only the widest arc counts. 1.4 mm of stock on both sides reads 13.9%, not 28%.

**6. High: Post does not tie the program to the path (`check.rs:281`, `run.rs:84`).**
- It is a subsequence match of feed endpoints. Extra moves, all rapids, G2 versus G3 and I/J are never compared. I proved the first two; the arc sense is from reading the code.
- Fix: match one to one, rapids included, and compare arc sense and centre.

**7. Medium: MinRadius fails good chorded paths (`shape.rs:14,94`).** This matters now for the radius-feeds worker.
- The three-point span is 0.25 mm. A true R5 corner in chords of 0.01 mm sagitta reads 2.07; R3 reads 1.59; R2 reads 1.28. Even 0.002 mm sagitta at R2 reads 1.79.
- Kinks up to about 7 deg pass at R2. Corners where a cut meets a link are not read, nor are those within 0.25 mm of a run's end.
- Fix: make the span at least about 2 chords, or fit over a length proportional to the asked radius. Include floor links in the run.

**8. Medium: the wall-skin reading is looser than stated.** The film (0.05) and the cell-centred reach (up to 0.1 mm) stack, so a 0.10 mm skin all round reads 4 mm2, under the 5.05 floor. Fix: grow `legal` by one half-cell, or add a direct check that a floor pass comes within r + 0.05 along every reachable wall.

**9. Medium: Feeds ignores descents and leads (`check.rs:251`).** `plunge_feed` is never asserted.

**10. Medium: fixture gaps.**
- ACC-3b is not a thin band. The band is under 4 mm on only 33% (2 mm stock) or 15% (3 mm) of the outline, and those probes already clear. The all-round 2-3 mm case from *setup stock* (A4) is covered only by ACC-3, which waits on P5. Add a near-square part with 2 mm all round and no contour.
- No fixture asks for stock to leave, or for an outside wall with a curved selected contour.

**11. Low.**
- Cut direction is not checked.
- PartClear false-fails a slanted move that is above the top near the part (`check.rs:130` skips whole moves, not pieces).
- A rapid plunge to the floor in air gives only "not judged".

## What the new lead rule (DD1-DD6) needs to be attack-proof

1. **Cut disguised as a lead.** Use Load over Lead and Cut as one run. For a lead, allow no 2.5 mm "sustained" leniency: no sample over the limit. Allow only one circle per walk end. Radius must be as asked, sweep within the setting on *both* sides (0.5 deg passes today), and the far end must touch a link or descent, never another Cut. Every other Lead move fails.
2. **Starts from zero.** Require the whole disc at A to meet nothing, using the LinkClear reading. The engagement then grows by geometry, and item 1 catches a head-on entry. Do not test only `load_at` at A: it reads the front half of the rim only. Mirror this for the lead-out.
3. **Z still moving at contact.** Test geometry, not role: *any* feed with a Z change that meets stock fails, whatever it is called, except a permitted pocket helix. Today a rising `Cut` is judged as a plain Cut, so a lead-out that lifts while engaged is not named as such. Require zero Z change on every Lead.
4. **Do not waive the arc through `in_material` (`shape.rs:72`)** unless the descent is in an area where air is not owed. Today any bite over 0.05 mm waives it.
5. **Landing on floor skin.** `met` sees a skin from about 0.006 mm, which is good. Two traps for ACC-6:
   - `Fixture.top` is both the stock top and the part top. With a 0.2 mm skin, PartClear skips all moves at Z >= 0.2. A link straight through the middle of the part at Z0.2 **passed every check**. ACC-6 needs a separate part height used by PartClear, and by `mesh`.
   - In a closed pocket the air exemption hides the landing. ACC-6 needs an open floor, or a rule for it.
6. **DD6 against Feeds.** The vertical arc is a FloorLink or Descent at the *cut* feed, but Feeds wants the link feed on every FloorLink. A correct path **fails today** (reproduced). Read the arc span from geometry.
7. **Tangency in 3D at A** (Z part to XY arc) and at link to lead. Neither is read now. Also check that the vertical arc's radius is as asked.

## Order I suggest

Findings 1, 2, 3 and 4 before any phase un-ignores a pin, then 5 and 6. Fix 7 before A8 is judged. V1's own role trust (finding 2) needs a product fix too: an untagged feed on an Adaptive path should block, or at least warn.

**Not verified:** trochoidal roads, full 20-level ACC-5, and pins through the real loop-side road, which does not exist on this branch.
