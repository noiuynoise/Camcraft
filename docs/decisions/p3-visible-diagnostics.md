## #p3-f27 - What the posted 2D Adaptive path did is said, not only noted

Decided: after the verdicts, the posted path is read back on a fresh stock
(`motion::machining2d::posted_level`): the first level, and each other one that
does not walk as it does: its worst tool load with
the place (`EngagementExceeded`, for Spiral too), and the reachable stock it
leaves over 1 mm2 and 0.1 % (`StockLeftUncut`). Each reading has a budget in
counts; over it `LevelNotMeasured` names which reading was not made. Auto going
down past the stock raises `AutoDescentPastStock`. All are advisory. A planner
note that changes the cut is a line of the operation page
(`cut_notes::changes_the_cut`): shown unless listed as a plain reading, or a
typed warning already says it.

Why: the planner's own readings were notes the page filtered out, and the 2 %
gate only chose a fallback, so 1.8 % could be left in silence.

Dropped:
- Reading every level always: levels that walk the same passes read the same.
- A clock as the budget: the result would depend on the machine.
- Reusing `AreaLeftUncut`: it names pieces the tool cannot reach.

Cost to change later: low. Two modules and four variants.
