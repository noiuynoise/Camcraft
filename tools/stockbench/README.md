# stockbench

A scratch benchmark for a design review of the "Steered 2D Adaptive" CAM planner: which data structure should
hold the in-process stock, and how should the cutter load be read from it?

Read `src/lib.rs` first (the `Stock` trait, THE MEASURE in its header, the cases, `replay`). The shipped model is
`src/dense/` (verbatim planner code: a 2-bit-per-cell grid, cell = D/500, load = share of ~1000 samples across the
travel whose arc of the leading half-rim touches a set cell). It is the baseline every other model is compared to.

How the planner uses the stock (so you know what matters):
- per 0.2 mm step it tries ~9 candidate poses, ~26 `load` reads a step, then one `cut`; reads are point queries
  at arbitrary poses near the last cut, not only along the final path;
- it takes cuts back (`mark`/`undo`) when a step or a whole pass fails, then `keep()` when a pass is final;
- links and lead-ins ask `clear(a, b, rad)`: is a capsule free of stock;
- it must never read LOW by more than a hair (reading low = overloading the tool); reading a little high is safe but
  makes the planner cut lighter and, on thin films, give up (it then leaves slivers);
- stock outlines are polygons with holes; a 3D roughing operation will call the planner once per Z level, on thin
  bands of stock (0.3 to 3 mm wide, hundreds of mm long) as well as bulk;
- tools from 1 to 25 mm diameter, stock up to ~500 x 500 mm.

Baseline (dense, D = 10 mm, cell 0.02 mm), measured here:
- read 8-9 us, cut 35-50 us; reads err high by +0.06 to +0.30 % of D on a wall, never low; a film met head-on reads
  up to +7.6 % (0.3 mm film) and +9.0 % (0.05 mm film) of D high (the film is read as whole cells);
- memory is 3 bits a cell over the bounding box: 929 MB for a 3 mm tool on a 300 x 300 mm plate (the shipped
  planner refuses past 512 M cells, so this job is refused today); the undo log adds 16 bytes a changed word;
- coarser cells are not an option: at D/250 reads err up to +3.8 % of D and plans get slower (more failed passes).
The full baseline table is `out/dense-500.table.txt`.

Commands (your copy is /home/user/sb/<k>/stockbench):
  cargo build --release 2>&1 | grep -E "^(warning: unused|error)" -A12
  ./target/release/bench <model> <arg> <case> [ref.f64]
  ./run_all.sh <model> <arg>        # the standard table; run it alone (no build at the same time) for timings
Cases: s, q, acc-2, t (recorded plans; s-af, q-af, t-af, acc-2-af are the planner's switch-on plans of phase 3, stock = its reach, ~26k stations each; the reference loads for s are the dense grid at D/2000,
which reads at most ~0.03 % of D high), wall:<ae>:<deg>, film:<t>:<deg>, plate:<D>:<W> (exact answers).

Your job: add ONE model as `src/<name>.rs` (+ a line in `make` in lib.rs), make `./run_all.sh <name> <arg>` run,
and write RESULT.md. Rules:
- stay inside /home/user/sb/<k>/; no network except cargo crates; no subagents; do not edit src/dense or the cases;
  if you think the harness or the measure is wrong, say so in RESULT.md instead of changing it;
- external crates are fine if they build offline or from crates.io (clipper2-rust 1.2.0 is in the local cargo cache);
- it is a mock-up for a design review: clear code over tuned code, but the numbers must be real. Implement
  `mark`/`undo`/`keep` and `clear` honestly (or say plainly they are not done), since the planner needs them;
- write RESULT.md EARLY and update it as you go (you may be stopped at any time): what the model is in 5-10 lines,
  the output of run_all.sh, memory and time scaling in D and stock size as you understand them, accuracy (worst LOW
  read especially, and on films), how undo works and what it costs, what breaks or is awkward (thin films, sharp
  cusps between passes, many small pieces, long jobs), and your honest verdict against the dense grid.
- timebox: about 30 minutes. Return a short summary with the run_all table as your final message.

## In the Camcraft repository (tools/stockbench)
Not a member of the Camcraft workspace (its own `[workspace]` table): build it here with `cargo build --release`.
`run_all.sh` reads reference loads from `out/` (`bench dense 2000 s` and `bench dense 500 q` write them).

Added for the exact arc stock model (phase 1), see `results/arcfront.md`:
- `arcfront`: the exact segment/arc front (`src/arcfront.rs`), `./run_all.sh arcfront 0`.
- `eroded`: its oracle, the capsule union eroded by EPS_READ (`src/eroded.rs`).
- `arcfrontcheck <case> [planner] [fuzz] [inv]`: the differential replay against `eroded`.
- `cargo test --release --test arcfront`: the named degenerate cases, random capsules, `clear`.
