## #adaptive-stock-contour - A picked stock contour is the stock of a 2D Adaptive, trusted

**Decided:**

- `stock_contour` of a 2D Adaptive may hold, beside `stock_outline`, picked
  contours (`picked`: one or more picks and a stock side). A contour is a
  closed loop (a model edge loop, a face's boundary, a closed DXF chain or
  layer), or an open chain with a stock side. Several contours are a union.
  The list is edited in the Geometry page (Selected contours, Pick stock
  contour, a Remove button, a stock-side button on an open chain) and by MCP
  `edit_operation` `params.stock_contour` (`{"model","id","side"}`, or
  `{"picks":[{"model","id"}],"side"}` for the runs of one contour).
- An open chain is closed by running each end on along its end tangent (the
  last segment of the polyline) to the first edge of the setup stock outline,
  then taking the outline between the two hits on the side the user named
  (left or right of the chain's direction). Edge runs that meet end to end
  are joined into one chain first.
- A contour that cannot work is refused by name when the plan is made: an end
  that never meets the stock outline, ends on two different outlines, a loop
  or an extended chain that crosses itself, no area, a lost pick (the model
  or drawing changed or is gone), a point, and no stock to close against.
  A lost pick is never replaced by the setup stock.
- **The stock in XY is what the user picked, for the planner and for every
  check that reads stock on this operation** (V1 feed link in stock, V2, V3
  air descent, rapids in stock, the air proof, the pass start). One place
  makes it so: `operation::job` replaces the stock facets and the stock box's
  XY with a prism of the declared region over the setup stock's height. The
  region of an Outside loop reads the same contour (`stock_contour::outline`).
- **No coverage refusal (plan DA).** The software cannot know that the part is
  cut from the stock the setup was made with, so metal that stands outside the
  picked contour is not looked for. A wrong contour is the user's
  responsibility. The operation shows the non-blocking advisory
  `StockDeclared` (the post is not held).
- What still blocks, unchanged and reading the real part and setup: part
  gouge (b, b2), shank and holder, fixtures, avoid and kept parts, the
  machine's own limits.
- The setup stock's height stands (the top and bottom of the prism); the
  prior-stock reading that lowers the first level from earlier operations
  (`analytic_stock`) is off for a declared contour, so the top is the full
  setup top. The stock comes from the selection, not from a simulation.
- File version 98, written only when a picked contour exists (the DTO is the
  word `stock_outline` or `{"picked": {"picks": [...], "side": "left"}}`). An
  operation with no picked contour keeps its file text, its stamp and its
  path. A picked contour stamps the pose and geometry of every picked model
  or drawing, so a changed model reads Stale.
- A pick that an edit adds must name a feature that exists
  (`check_pickable`, at the command); a pick already held stays editable so an
  older document opens.

**Why:** the user's rest machining: a part roughed to about 2 mm oversize,
the outline of that roughing picked, and the tool takes only the band, from
the air. A simulation of the earlier operation is not the source, because the
software cannot know what is on the machine.

**Dropped:** a coverage test against the in-process stock (plan P5's exit
test, DA overrides it); a contour check against the part for an extension that
crosses it (the part-gouge law blocks the path in that case); keeping the
prior-stock top (a box-shaped grid that the declared prism does not match).

**Cost to change later:** the prism lives in one place (`job.rs`,
`stock_contour_prism`), so a coverage law or another stock source replaces one
call.
