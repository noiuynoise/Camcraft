# Tests that fail on the base commit 1722dc1c1

Measured by the troch-lanes worker on the build server, debug build, clean checkout of 1722dc1c1. "Message" is the first line of the panic (cut at 200 characters).

## camcraft-motion

Command: `cargo test --locked --no-fail-fast -p camcraft-motion --lib --test holes --test machining3d -- a_narrow_mouth_is_opened circular_ring_links::circular_flat circular_helix_rings::the_issue_job pocket3d_troch` (only these tests ran; the rest of camcraft-motion was not run on the base).

| Test | Fails on base | Message |
|---|---|---|
| `circular_ring_links::circular_flat_links_are_tangent_arcs_with_no_corners_or_reversals` | YES | `crates/motion/tests/holes/circular_ring_links.rs:547`: Outside/climb=false/Helix: verify warnings |
| `circular_helix_rings::the_issue_job_verifies_without_crossings` | YES | `crates/motion/tests/holes/circular_helix_rings.rs:160`: climb false: [FeedLinkInStock { at: 6, mm: 2.0 }, FeedLinkInStock { at: 23, mm: 2.0 }, FeedLinkInStock { at: 40, mm: 2.0 }, FeedLinkInStock { at: 57, mm: 2.0 }, FeedLinkInStock { at: 74, mm: 2.0 }, Fe |
| `pocket3d_troch::a_level_the_method_cannot_cut_is_cut_by_the_spiral_plan_and_said` | YES | `crates/motion/tests/machining3d/pocket3d_troch.rs:204`: the path verifies clean against the part: [FeedLinkInStock { at: 27, mm: 3.0 }, FeedLinkInStock { at: 34, mm: 3.0 }, FeedLinkInStock { at: 41, mm: 3.0 }, FeedLinkInStock { at: 48, mm: 3.0 }, FeedLinkI |
| `pocket3d_troch::a_fallback_level_under_a_fallback_level_still_enters_from_the_stock_top` | YES | `crates/motion/tests/machining3d/pocket3d_troch.rs:239`: notes ["3D Adaptive (Trochoidal): the loops enter by their own bore helix and link over the retract plane - the Entry, level link and pass link settings are not read on a trochoidal level", "3D Adapti |
| `pocket3d_troch::each_level_is_cleared_by_loops_inside_its_own_level_area` | YES | `crates/motion/tests/machining3d/pocket3d_troch.rs:147`: the path verifies clean against the part: [FeedLinkInStock { at: 27, mm: 3.0 }, FeedLinkInStock { at: 34, mm: 3.0 }, FeedLinkInStock { at: 41, mm: 3.0 }, FeedLinkInStock { at: 48, mm: 3.0 }, FeedLinkI |
| `machining2d::adaptive_troch::zones_tests::a_narrow_mouth_is_opened_by_loops_then_the_bay` | no (passes) | |
| `pocket3d_troch::a_strategy_that_is_not_adaptive_reads_no_method` | no (passes) | |
| `pocket3d_troch::no_rapid_ends_under_the_top_the_run_proved_cleared` | no (passes) | |

## camcraft-app

Not measured yet. Run started 2026-12-13 about 22:40; log: <scratch>/troch-lanes/baseapp.log (ends with "[sim] exit="). Command: see reports/troch-lanes.md.
