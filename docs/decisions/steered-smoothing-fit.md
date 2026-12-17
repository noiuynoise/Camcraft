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
| G | 7977 | 1597 | no warning |
| M | 6122 | 1207 | no warning |
| N | 10444 | 1435 | no warning |
| K | 11164 | 4616 | no warning |
| H | 9040 | 6459 | no warning |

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
plan turned less, a turn sized from the op's smoothing tolerance.

**The smoothing tolerance is a cut width error, in mm** (maintainer,
2026-12-16: ground the rule in a maximum cut width error, not an angle;
make it the smoothing tolerance, typically 2 to 5 thou; smoothing is
optional). `tune.smoothing` is the most the smoothing may change the width
of cut. Default `SMOOTH_WIDTH_ERR` 0.05 mm (about 2 thou), range 0.001 to
`SMOOTH_WIDTH_ERR_MAX` 0.25 mm. `smooth::budget` splits it in two:

- Position: the posted walk stands within a quarter of the tolerance of
  every plan vertex, but no more than a quarter of the stock the op leaves
  and never under 2.5 um (`SMOOTH_TOL`, the arc fit's own budget). So
  beside a wall cut to size the walk is as near the wall as before. This
  pass and the one before it each stand off by that much: twice it comes
  off the tolerance.
- Junction: a tool of radius `r` cutting `w` wide leaves the stock at a
  point `l = sqrt(w (2r - w))` ahead of its centre line. A turn of `t` at
  one point swings that point sideways, and the width the tool cuts right
  after the turn is `w cos t + l sin t`, at most `w + l t`. The law holds
  `l t` to what the position left of the tolerance, and never past the
  5 degree in-cut law.

The same angle is a different error on each job: the first cut of this
law, a flat 0.5 degree, was 0.026 mm for a 10 mm tool at 1 mm load and
0.010 mm at the sheet fixtures' 0.146 mm load. At the default tolerance a
10 mm tool at 1 mm load may turn 0.86 degree at a junction.

`tune.smoothing_off` posts the steered walk without this fit, as the arc
fit leaves it: the same moves as before the fit existed (measured below).

Total moves on the sheet fixtures (10 mm tool, 0.146 mm load):

| smoothing | G | M | N | K | H |
|---|---|---|---|---|---|
| off | 7977 | 6122 | 10444 | 11164 | 9040 |
| **0.05 mm (default)** | 1597 | 1207 | 1435 | 4616 | 6459 |
| 0.127 mm (5 thou) | 1600 | 1205 | 1425 | 4607 | 6453 |

On these light cuts the count has levelled off by 0.05 mm; what is left
is links and leads. Earlier readings of the junction part alone, as a
share of the load: 0.5 % G 2296, 1 % G 1874, 2 % G 1695.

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

**Cost to change.** `SMOOTH_WIDTH_ERR`, `POSITION_SHARE`, `SMOOTH_TOL` and the back-off counts
are constants in `smooth.rs`. `tune.smoothing_off` restores the old moves.

**The out-of-cut budget measures an arc by its length.** `travel()` in
`adaptive_steered.rs` read every move by its chord. With the long arcs of
the smoothing fit that counted the cut short (a half turn at two thirds),
and fixture E5 went over `NONCUT_PER_CUT` on the same plan (185 mm out of
cut for 122 mm "in cut"). An arc now counts its own length
(`ArcMove::length`). The limit and `over_budget` are unchanged.

**Links thin their level runs only.** A link's profile drops the vertices
of a straight run at one height. A run that climbs or descends keeps every
step: the crossing law reads two feeds by the depths they share, and a
descent merged into one move shared depths with a later link's landing
beside it, which its short steps did not (3D Adaptive fixture 3D-1 refused
a level with "a crossing microlift has no proved rapid landing").

**Known red on the base.** `adaptive3d::heavy::wedge_passes_do_not_stop_short`
fails on `andrew-main` without this change (the same passes stop short by
the same shares), so it is no evidence for or against this change.

## #steered-smoothing-tolerance - Smoothing is an op setting: on or off, and a tolerance

**Decided** (maintainer, 2026-12-16). Steered 2D Adaptive and 3D Adaptive
(which runs the steered plan per level, and shares the page rows) carry two
settings:

- `AdaptiveTune::smoothing_off` (project key `path_smoothing`, written only
  as `false`; the page's "Path smoothing" tick). Unset smooths, so every
  earlier file reads the same and keeps its digest.
- `AdaptiveTune::smoothing` (project key `path_smoothing_tolerance`, the
  page's "Path smoothing tolerance"): the most the smoothing may change the
  width of cut, in mm. Unset is 0.05 mm. A value outside 0.001 to 0.25 mm
  is refused by name when the op is checked.

The names say "path smoothing" because the post already has a "smoothing"
option (#616, the control's own smoothing words).

**No stock-to-leave refusal.** The first cut of this setting was a position
budget and was refused unless the op left four times it as stock. The
tolerance is now a cut width error, and `smooth::budget` itself holds the
position part to a quarter of the stock the op leaves (2.5 um at a wall cut
to size), so any value in range is safe at any stock to leave and nothing
is refused for it.

**Dropped.** Tying the lead fans' sagitta (`vlead::FAN_SAGITTA`, already
2.5 um, about 12 chords for a 1 mm lead) to the setting, and posting the XY
lead as one G2/G3: the leads are proved on their chords on the replayed
grid, and both change what that proof reads.
