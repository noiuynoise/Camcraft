## #steered-smoothing-fit - The steered plan posts through a line-or-arc smoothing fit

**Decided.** The Steered 2D Adaptive op (and 3D Adaptive, which runs it per
level) posts its cutting walks through `machining2d::smooth::fit_smooth`
in place of the arcs-only `fit_proved`. At each vertex the fit takes the
longer of one straight line or one arc that stays inside the budget, so a
straight run is one move and a curve is few arcs. The budget is the one
the Adaptive fit already had (`SMOOTH_TOL` = `ARC_FIT_TOL * 0.25`, 2.5 um),
with the same vertex share (`ARC_FIT_VERTEX_SHARE`). Floor link profiles
drop the vertices of their straight runs by the same budget
(`smooth::thin_profile`). Every other plan (the older Adaptive methods, the
rings, the 3-D ladder) posts as before: the fit runs only where
`AdaptiveTune::smoothing` is set, and only the steered adapter sets it.

**Why (measured, build-20, the sheet fixtures, 10 mm tool, one level).**
The steer planner walks in 0.2 mm steps. The arcs-only fit left every
straight run point for point (one pass of fixture G opens with 270
collinear chords) and the kink law refused most single arcs on the easing
curve of each pass, so the biarc refit halved them into sub-millimetre
arcs (median 0.5 mm long at a 100 mm radius). A user hit the 120 000 move
budget on one 2D level (121 234 moves).

| fixture | moves before | moves after | verifier |
|---|---|---|---|
| G | 7977 | 1874 | no warning |
| M | 6122 | 1240 | no warning |
| N | 10444 | 1858 | no warning |
| K | 11164 | 4966 | no warning |
| H | 9040 | 6707 | no warning |

**The proofs.** Each piece is held to the laws the arc fit had: inside the
cutter-centre area (`chord_clears` for a line, the arc's bracket for an
arc), and the crossing law after posting (`arc_cross`; a merged line is
keyed like a fitted arc and handed back to its chords where it crosses
another feed). A line also never merges over a backstep.

**The junction law replaces the kink law here, and is looser.** The kink
law allows a fitted arc no more turn against its neighbour than the plan's
own chords made at that vertex. On a gentle curve the plan turns a
hundredth of a degree per vertex, and no line or single arc meets that.
The junction law allows the plan's own turn at the vertex, or, where the
plan turned less, the turn that changes the cut width by at most
`JUNCTION_WIDTH_ERR` (1 %) of the optimal load.

**The limit is a cut width error, not an angle** (maintainer, 2026-12-16).
A tool of radius `r` cutting `w` wide leaves the stock at a point
`l = sqrt(w (2r - w))` ahead of its centre line. A turn of `t` at one point
swings that point sideways, and the width the tool cuts right after the
turn is `w cos t + l sin t`, at most `w + l t`. So the law holds
`l t <= JUNCTION_WIDTH_ERR * load` (`smooth::junction_turn`). The same
angle is a different error on each job: the first cut of this law, a flat
0.5 degree, was 2.6 % of the load for a 10 mm tool at 1 mm load and 7.2 %
at the sheet fixtures' 0.146 mm load, over the 5 % band the planner holds
the load in (`PLAN_TOL`). At 1 % the turn is 0.19 degree for 10 mm at 1 mm
load and 0.07 degree at 0.146 mm.

Total moves on the sheet fixtures (10 mm tool, 0.146 mm load) by the limit:

| limit (of load) | G | M | N | K | H |
|---|---|---|---|---|---|
| 0.5 % | 2296 | 1422 | 2517 | 5280 | 6779 |
| **1 %** | 1874 | 1240 | 1858 | 4966 | 6707 |
| 2 % | 1695 | 1176 | 1651 | 4817 | 6639 |
| 5 % | 1538 | 1242 | not run | 4646 | 6545 |
| flat 0.5 degree (7.2 %) | 1626 | 1233 | 1463 | 4667 | 6556 |

1 % is a fifth of the planner's band and costs G 15 % more moves than the
flat angle did; G still posts 4.3 times fewer moves than before the fit.
The position error is a separate, smaller term: the posted path stands
within the smoothing tolerance of every plan vertex, so the width moves by
at most twice that tolerance (5 um at the default) from position alone.

**Dropped.**
- Loosening the budget of the old fit: it raised the count (G: 7977 at
  2.5 um, 8862 at 20 um), since more windows read as straight and straight
  runs stayed chords.
- A wider vertex share for lines (the whole budget): G 1670 to 1640, not
  worth a second number.
- Smoothing in the planner (longer steps on straights, arcs out of the
  steering): the load reading and every gate are tuned to the 0.2 mm step.
- Changing `fit_arcs` itself: the rings, finishing and sheet work share it
  and its goldens.

**Cost to change.** `JUNCTION_WIDTH_ERR`, `SMOOTH_TOL` and the back-off counts
are constants in `smooth.rs`. Setting `tune.smoothing` to `None` in
`adaptive_steered::prepared` restores the old output byte for byte.

**The out-of-cut budget measures an arc by its length.** `travel()` in
`adaptive_steered.rs` read every move by its chord. With the long arcs of
the smoothing fit that counted the cut short (a half turn at two thirds),
and fixture E5 went over `NONCUT_PER_CUT` on the same plan (185 mm out of
cut for 122 mm "in cut"). An arc now counts its own length
(`ArcMove::length`). The limit and `over_budget` are unchanged.

**Known red on the base.** `adaptive3d::heavy::wedge_passes_do_not_stop_short`
fails on `andrew-main` without this change (the same passes stop short by
the same shares), so it is no evidence for or against this change.

## #steered-smoothing-tolerance - The smoothing budget is an op setting, held to the stock to leave

**Decided.** Steered 2D Adaptive carries `AdaptiveTune::smoothing` (project
key `path_smoothing_tolerance`, the page's "Path smoothing tolerance"):
unset is the fit's own 2.5 um, and every earlier file reads the same and
keeps its digest. A value is refused outside 0.001 to 0.05 mm, and a value
over 2.5 um is refused unless the op leaves four times it as stock
(`AdaptiveTune::smoothing_refusal`), by name, when the op is checked.

**Why.** The fit budget is a quarter of the chord tolerance because the
plan is itself a tessellation; a smoothed walk may stand its whole budget
nearer the wall. With stock to leave the roughing error is spent out of
that stock, and the same quarter keeps it there. With none, the budget
stays what the fit always had.

**Measured (fixture G, 1626 moves at 2.5 um).** 1377 at 5 um, 1344 at
10 um, 1395 at 20 um: the curves of a steered pass ease continuously, so a
wider budget buys little past 5 um. The setting is for a control that
needs the last tenth, not a second big lever.

**Dropped.** Tying the lead fans' sagitta (`vlead::FAN_SAGITTA`, already
2.5 um, about 12 chords for a 1 mm lead) to the setting, and posting the XY
lead as one G2/G3: the leads are proved on their chords on the replayed
grid, and both change what that proof reads.
