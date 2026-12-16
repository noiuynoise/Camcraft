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
| G | 7977 | 1626 | no warning |
| M | 6122 | 1233 | no warning |
| N | 10444 | 1463 | no warning |
| K | 11164 | 4667 | no warning |
| H | 9040 | 6556 | no warning |

**The proofs.** Each piece is held to the laws the arc fit had: inside the
cutter-centre area (`chord_clears` for a line, the arc's bracket for an
arc), and the crossing law after posting (`arc_cross`; a merged line is
keyed like a fitted arc and handed back to its chords where it crosses
another feed). A line also never merges over a backstep.

**The junction law replaces the kink law here, and is looser.** The kink
law allows a fitted arc no more turn against its neighbour than the plan's
own chords made at that vertex. On a gentle curve the plan turns a
hundredth of a degree per vertex, and no line or single arc meets that.
The junction law allows the plan's own turn at the vertex or
`JUNCTION_TURN` (0.5 degree), whichever is larger. Measured on G: 4714
moves with no floor, 1670 at 0.5 degree, 1639 at 1 degree, 1619 at 2
degrees. Half a degree is a tenth of the 5 degree in-cut law, and far under
the 2.3 degree turn the plan's own chords make at every vertex of a 5 mm
radius. The posted position still stands within the budget of every plan
vertex, so the load the planner read is unchanged.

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

**Cost to change.** `JUNCTION_TURN`, `SMOOTH_TOL` and the back-off counts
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
