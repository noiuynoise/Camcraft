## #adaptive-loop-side - Each picked loop of a 2D Adaptive has a side; the stock contour defaults to the setup stock

**Decided:**

- A pick of a 2D Adaptive is Inside (the default, no row in the file) or
  Outside. The side is of the pick, so a flip in the page is a command of its
  own (one undo step), and the open runs that close one loop flip together.
- The area of an Outside loop is the stock contour less all that the loop
  encloses. Mixed sides make one region: loops are laid from the largest to
  the smallest, and the innermost loop round a point decides. The parts of the
  setup standing in the area are taken out at each plane, as in each pocket.
- Contradictions are refused by name: one loop with both sides, loops of
  different sides that cross, an Outside loop inside a loop that keeps its
  inside, a drawn Inside loop beside an Outside loop with nothing round it
  (both its sides would be cleared), a loop that crosses itself, an open run,
  and Containment On or Outside (or an open boundary) together with an
  Outside loop.
- `stock_contour` is a list, empty for "not chosen". Its one value now is
  `stock_outline`. Empty with an Outside loop uses the setup stock outline and
  raises the non-blocking warning `SetupStockAssumed`; the explicit choice
  cuts the same path without it.
- The setup stock is read as declared, not as earlier operations left it.
- File version 98, written only when a row or a stock contour exists. An
  operation without them keeps its file text, its stamp and its path.
- An operation with an Outside loop stamps every part of the setup, because
  its area runs round all of them.

**Why:** the legacy Containment Outside makes a band round the boundary and
turns the plan from the air off. A side says the machined area itself, so the
planner sees a region that is open to the air and nothing else changes.

**Dropped:** a side for the whole operation (no mixed sides); a new meaning of
Containment Outside (old files would cut differently); a silent stock default;
naming the future contour kinds in the enum now (a value that nothing
machines).

**Cost to change later:** low for the other stock contours: they are new
values of the list. Medium for the refusal of nested Outside loops: the area
law is one function (`loop_paint::paint`).
