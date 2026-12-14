//! The pins of ACC-6, floor finishing (decision DD5): one level, a thin skin
//! over the whole floor, open round a boss and closed in a pocket. The way
//! down never lands on the skin where there is air or cut floor to land on.
//! Provenance: our own acceptance laws; no vendor material consulted.

use super::fixture::{acc6, acc6c};
use super::report::holds;
use crate::{AIR, BOTH, CLEARS, FAST, FEEDS, LEADS, LINKS, LOAD, POSTS, RADIUS};

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_clears() {
    holds(&acc6(), CLEARS);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_holds_the_load() {
    holds(&acc6(), LOAD);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_enters_in_air() {
    holds(&acc6(), AIR);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_links_run_clear() {
    holds(&acc6(), LINKS);
}

#[test]
#[ignore = "ACC: P2 (A6, A7, DB, DD: arc leads) and A8 (minimum cutting radius), then P3 (A11: a film under a link holds the post)"]
fn acc6_leads_are_arcs() {
    holds(&acc6().asking(BOTH), LEADS);
}

#[test]
#[ignore = "ACC: P2 (arc leads) and A8 (F18, minimum cutting radius), then P3 (A11: a film under a link holds the post)"]
fn acc6_keeps_the_min_radius() {
    holds(&acc6().asking(BOTH), RADIUS);
}

#[test]
#[ignore = "ACC: A9 (F34, link feed), then P3 (A11: a film under a link holds the post)"]
fn acc6_links_at_the_link_feed() {
    holds(&acc6().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc6_posts() {
    holds(&acc6(), POSTS);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_clears() {
    holds(&acc6c(), CLEARS);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_holds_the_load() {
    holds(&acc6c(), LOAD);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_enters_in_air() {
    holds(&acc6c(), AIR);
}

#[test]
#[ignore = "ACC: P4b, then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_links_run_clear() {
    holds(&acc6c(), LINKS);
}

#[test]
#[ignore = "ACC: P2 (A6, A7, DB, DD: arc leads) and A8 (minimum cutting radius), then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_leads_are_arcs() {
    holds(&acc6c().asking(BOTH), LEADS);
}

#[test]
#[ignore = "ACC: P2 (arc leads) and A8 (F18, minimum cutting radius), then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_keeps_the_min_radius() {
    holds(&acc6c().asking(BOTH), RADIUS);
}

#[test]
#[ignore = "ACC: A9 (F34, link feed), then P3 (A11: a film under a link holds the post)"]
fn acc6_closed_links_at_the_link_feed() {
    holds(&acc6c().asking(FAST), FEEDS);
}

#[test]
#[ignore = "ACC: P3 (A11: a film under a link holds the post)"]
fn acc6_closed_posts() {
    holds(&acc6c(), POSTS);
}
