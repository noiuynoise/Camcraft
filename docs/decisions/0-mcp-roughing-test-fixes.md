## #0 - MCP: kind names, loop sides on a whole model, partial stock render

Three MCP interface issues from an end-to-end roughing test driven through
`camcraft-cli mcp`.

**Kind names.** `add_operation` matched a kind only by its exact label or
file key, and the keys do not share one grammar (`adaptive2_d` beside
`steered_adaptive2d`). It now matches again with case, spaces, `_` and `-`
ignored, when exactly one kind answers to the name; two answers refuse and
list the keys. `get_job` says each op's `kind_key` beside its label.
*Dropped:* renaming a key. The keys are the saved file's tags, and a rename
is a project version step for every older reader.

**Loop sides on a whole model.** `add_operation` took `loop_sides` on the
stock or a whole model, and the operation was then refused at generate,
because a loop side row must name a pick of the operation (`loop_rows`).
This held for 2D Adaptive and Steered 2D Adaptive alike. Now the rows'
loops become the operation's picks, as `set_operation_geometry` with a side
on each pick makes them. *Dropped:* refusing at add. The rows say which
loops the user means, so taking them as picks is what was asked.

**Partial stock render.** `render_stock` refused whenever one op of the
program never generated, failed or went stale, so progress could not be
seen without deleting ops. It now leaves each op that a post gate refuses
out of the picture, names it in `skipped` with the gate's reason, and says
`partial: true` and `clean: false`, with a note that this is no verdict of
the program (later ops cut a stock the skipped op did not cut). The post
and the Deviate verdict still refuse the program
(`posting::program_ops`); only `render_stock` reads
`posting::program_ops_skipping_unready`. *Dropped:* stopping at the first
unready op as the playback does: one failed early op would hide every
later op that did generate.

**Cost to change later.** Small: each is local to the MCP layer, plus one
gate list function in `posting.rs` that shares the per-op gates
(`op_gate`) with `program_ops`.
