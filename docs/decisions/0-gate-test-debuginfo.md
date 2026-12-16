## #0 - Test builds carry no debug info

**Decided:** `[profile.test]` in the workspace `Cargo.toml` sets `debug = false` and
`strip = "debuginfo"`. Every `cargo test` build (quick and batch gates, `cargo test` by hand)
uses it; `cargo build` / `cargo run` keep the dev profile's line tables.

**Why:** a quick gate on the 3D Adaptive stack built about 550 `camcraft-app` test binaries,
each a full static link of app. The target dir reached 111 GB, linking ran on GNU ld (BFD), and
with three gates on one machine the disk sat at 81% iowait with about 2% user CPU. Line tables
of every workspace crate and the standard library's debug info were linked into every binary.

**What changes for a person:** an assert or panic still prints its file:line (the panic
location). A backtrace shows function names without file:line. `--config
profile.test.debug=true` restores line tables for one run.

**Considered and dropped:**
- Setting `CARGO_PROFILE_TEST_DEBUG` in the environment: the gate strips `CARGO_PROFILE_*`
  (#3150), so it must live in the manifest.
- A separate `gate` profile: every cargo call and artifact path in xtask would change.

**Cost to change later:** two lines; the first build after any change rebuilds every unit once.
