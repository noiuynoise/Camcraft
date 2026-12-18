## #6102 - Trochoidal lanes of the zone plan cut their channel (bug 1)

Decided, for 2D Adaptive (Trochoidal) from the air (`adaptive/zones/troch`):

- A lane's loops are placed and posted one by one, each at the largest
  advance that holds the load on the stock the loops before it left. One bad
  loop no longer shrinks every loop's advance until "takes no loops".
- A neck's lane goes before all the zones' passes where its line runs on
  straight to the air, through the bay before it if one is there. Passes
  posted first stand across the mouth, 5 mm into the channel, and no loop can
  start behind them without crossing them (the crossing law).
- A loop that cuts nothing is not walked. A lane open at both ends runs out of
  the far one, so no pass is needed there.
- A zone a lane ran through starts with a fillet no wider than the slot it
  left. A wider one closes the slot: its passes run across the lane.
- A band with the air along more than half of one side is no channel and takes
  no loops, said in a note: its passes cut in from the open side. (The ring Mt
  left 19.6% with its lane, 10.0% without, as M.)
- A run a crossing cut off that reads no stock is not posted, for Spiral too:
  its air joins the link. This removes passes that cut nothing from S and Q.
- Every early return of a lane leaves a note.

Why: no fixture's lane cut a channel. Measured on the plot sheet's fixtures
(D10, % of the reachable stock left, passes): Qt 94.17%, 28 -> 0.00%, 2; Q5t
0.00%, 291 -> 0.00%, 3; P5t 0.00%, 104 -> 0.00%, 51; E5t 0.23%, 82 -> 0.23%,
41; Rt 0.00%, 109 -> 0.02%, 1.

Considered and dropped:
- Loops clipped to the part of their arc ahead of the posted passes: they
  start a hair ahead of a posted pass, where the stock reads material, and the
  link law refuses the landing.
- One advance for the whole lane from a better start: the steady advance is
  not the one the mouth allows.

Known cost: a wide slot is now cut by loops alone (Rt), which cut nothing on
more than half their length: their way back. It stays under the travel budget
(1.27 x the cut, the budget is 1.5 x), and trades 108 links for it.

Cost to change later: low. The lane is one module; the order is one loop in
`plan.rs`, the fillet rule one call in `clear.rs`.
