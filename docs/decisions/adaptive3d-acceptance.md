## 3D Adaptive - acceptance, tuning and the catalog case (phase 4)

**Decided.** Phase 4 of the 3D adaptive roughing design adds:

- `crates/app/tests/adaptive3d_acceptance.rs` with the module
  `crates/app/tests/acceptance3d/`: five fixtures (3D-1 ramp, 3D-2 dome,
  3D-3 mushroom, 3D-4 closed cavity, 3D-5 block) driven end to end through
  the app (import, stock, tool, operation, generate, post), and an
  independent checker that judges each posted path on its own 0.25 mm grid.
- The checker's own tests (`acceptance3d/check_tests.rs`): a hand-built
  good path passes, and a planted defect is found for each check.
- The catalog case `examples/catalog/3d/adaptive-rough` (3D Adaptive rough
  of a dome, then 3D Finish Parallel with a ball mill).
- A tuning section in the guide, after the 3D Adaptive section.
- The pictures: the leftover-stock heat map of every fixture and the fine
  stepdown comparison on the dome (`tools/adaptive3d-plots/render_phase4.py`).
- A motion fix found by the acceptance run (below).

**The checker is independent of the product.** It does not call the
product's keep-out, schedule or stock code. Part columns are ray hits of
the mesh per cell; the stock is lowered by a flat disc along every feed
and plunge. Its checks:

- *PartClear* and *Overhang*: no cutting position (radius less 0.01 mm)
  sits in or under the part.
- *LinkClear*: no rapid passes through standing stock.
- *DescentInAir*: a descent to a fine level does not enter stock.
- *Order*: levels come slab by slab, coarse then fines upward, by the
  checker's own schedule, and every coarse level is cut.
- *Stair*: the stock left over the ideal reach of the cutter (a grey
  opening of the part's top by the disc, raised by the axial allowance and
  held off by the radial one) is at most one step plus two cells.

**Choices taken while building, with the reason.**

- *The ideal reach is held 2 cells (0.5 mm) further off a wall*
  (`WALL_TOL`). The planner leaves its rest film on a wall, and a cell
  centre 0.12 mm off a vertical wall then reads as a 20 mm stair. Two cells
  cover the film and the grid's half cell, and a real stair is still found
  (the stair self-test leaves a 4 mm strip).
- *Every fixture cuts at most 15 mm deep* (the flute of `EM-0600-4FL`). Its
  8 mm shank is wider than its 6 mm flutes, so beside a wall taller than
  the flutes the shank rubs the wall and the verifier blocks the post. The
  mushroom's Bottom Z is 8 (the stem still stands 6 mm under the cap), the
  block's and the ramp's 6. This is product behaviour, not a test
  artefact: the guide's tuning section says to keep the coarse depth
  inside the flute.
- *The helix radius is 2 mm in the fixtures* (`HELIX_R`). With the 1 mm
  default, the closed cavity's first coarse level is refused: the lap after
  the helix cannot turn out under the load cap. The guide says to use about
  two thirds of the tool radius in closed pockets. The default is not
  changed here (it is shared with the 2D Adaptive).

**Fix found by the acceptance run: fine replans crossed earlier walks.**
The phase 2 retry plans a fine level that stopped short again on what it
left. The planner starts the replan afresh and does not know the first
plan's walks, so on 3D-4 its runs crossed them in XY at the shared depth
(2,844 crossing pairs), which the program verifier refuses (law (a)). The
new `adaptive3d/untangle.rs` cuts each replan run from after its last
crossing with a walk already kept at the level, and enters the piece by a
plunge from the slab top: the crossing point lies on a kept walk, whose
column was swept. A run whose last crossing is off the plane, or that has
no cut after it, is dropped. A path note counts both. Tests in
`untangle_tests.rs`. On 3D-4 four runs were trimmed and six dropped, and
no crossing is left.

**Results** (release, this box, 4 cores): 3D-1, 3D-2, 3D-3 and 3D-5 hold
every check, post with no blocking warning and write their program. 3D-4
holds every check but the stair. Tallest stair over the ideal reach:
3D-1 2.12 mm, 3D-2 2.29, 3D-3 2.35 (bound 3.0 each), 3D-5 0; 3D-4 2.5
(bound 1.75). Generation 40 to 119 s.

**Known gap: the stair on 3D-4.** A thin fine band along the foot of the
cavity wall stops short in the steered planner (no start left) and 2.5 mm
stands at one spot against a 1.75 mm bound. The pin
`acc3d_4_cavity_holds_the_stair` is ignored as a known gap;
`acc3d_4_cavity_helixes_in_and_fines_enter_from_air` checks everything
else. The planned fix is the exact arc stock model in the steered planner
(its own design); the 2D planner is not tuned for thin bands in this work.

**Constants, as tuned.** `MIN_FINE_GAP` (0.1 of the fine step),
`BAND_FLOOR_MM2` (1 mm²) and `CARRY_WIDTH_PER_D` (0.1 of D) stay as they
are: no fixture gave a reason to move them. The fine stepdown comparison on
the dome is the basis of the guide's advice: the tallest stair was 7.0,
4.5, 2.29 and 1.09 mm with the fine levels off and at 5, 2.5 and 1.25 mm,
for 16.6, 17.3, 17.4 and 18.1 minutes of cut time at the programmed feeds
(generation 88 to 98 s here). Fine levels are cheap because they cut only
the band beside the slope.
