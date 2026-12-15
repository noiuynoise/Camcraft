---
name: run-tests
description: Pick and run the CamCraft tests for a change - while you work, the smallest set of tests that checks the thing you are changing; when you are done, one full check that nothing else broke. Covers name filters, release vs debug, the slow acceptance suite, a private target dir per worktree, and reading a red result. Use before any cargo test or gate run, by any agent (worker, manager, reviewer, lead).
---

# run-tests - the smallest set while you work, one full check at the end

The mechanics of the gate tiers are in the `gate` skill. The rules are in
AGENTS.md and `docs/process/testing.md`; if this skill disagrees with them,
they are correct. This skill is about choosing what to run.

## 1. While you work: the minimum set

Run only the tests that check the thing you are changing. Every extra
binary costs a build and minutes, and on a shared machine it slows every
other agent.

- **One test by name** first: `cargo test -p <crate> --test <binary> -- <name> --exact`,
  or for a unit test `cargo test -p <crate> --lib -- <module path>`. The gate form is
  `cargo xtask gate test <name> [--crate c] [--binary b] [--exact]`.
- **Filter by name, always.** A test binary can pull in a slow shared module. Example:
  the app test binaries that include `mod acceptance` run a ~15 minute suite when
  started without a filter. `cargo test -p camcraft-app --test <binary> -- <name>`
  runs only the named test.
- **Build only what you run.** `-p <crate>` and `--test <binary>` (or `--lib`), never
  a bare `cargo test` at the workspace root while you iterate.
- **Release only where needed.** Planner and toolpath tests that are slow in debug
  (`--release` named in the test or its module doc) run in release. Everything else
  runs in debug: a release build of the app crate is far slower to compile.
- **Write the pinning test first** for a bug fix (`repro-first` skill), and run that one
  test red, then green.
- **A red test you did not touch:** before you work on it, check whether it is red on
  your base too (run the same named test at the base commit). Report a test that is red
  on the base as such. Do not fix or loosen it inside your task.

## 2. When you are done: one full check

Before you report done, push, or ask for review, run one wider check once,
to show nothing else broke:

- `cargo xtask gate quick --base <your base branch>`: every test binary the
  diff reaches (`gate` skill).
- Plus clippy on the crates you touched: `cargo clippy -p <crate> --tests -- -D warnings`
  (the gate's clippy step, if your tier runs it, counts).
- Plus any heavy (`--ignored`, release) test that pins the behaviour you
  changed, by name.

Run it once, at the head you report. If you commit after it, run the red
steps again with `--failed gate-logs/<run>`, not the whole check.
Record the command and the pass/fail line in your report or PR evidence.
Never claim a check you did not run at that head.

## 3. Build hygiene on a shared machine

- **One private target dir per worktree** (`CARGO_TARGET_DIR` inside the
  worktree). Never share one between worktrees: cargo can mark another
  tree's artifacts Fresh and give false results. The compile cache
  (sccache) is safe to share.
- One heavy build at a time per agent. Run a long run detached and logged
  (`setsid nohup ... > log 2>&1 &`) so a shell time limit cannot kill it.
- Keep disk free (a debug target is tens of GB). Delete your target dir
  when your worktree goes.

## 4. Reading a result

- Quote the `test result:` line and the names of failed tests, not the log.
- A failure is a finding: fix the cause, never loosen a check, a tolerance
  or a limit to make it pass (AGENTS.md Prime Directive).
