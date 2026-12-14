//! The pins of the whole: one for each fixture with everything asked at
//! once (arcs flat and upright, least turn, link feed), held to every check;
//! and the fixtures that have no themed pins, with nothing asked.
//! Provenance: our own acceptance laws; no vendor material consulted.

use super::check::{CHECKS, Check};
use super::fixture::{acc1, acc2, acc2s, acc3, acc3b2, acc3b3, acc3c, acc4, acc5, acc6, acc6c, acc7};
use super::report::holds;
use crate::{ALL, LINKS};

const EVERY: &[Check] = &CHECKS;

#[test]
#[ignore = "ACC: S1 (a side per loop), P4b, P2, A8, A9, P3"]
fn acc1_holds_everything_asked_at_once() {
    holds(&acc1().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P2, A8, A9, P3"]
fn acc2_holds_everything_asked_at_once() {
    holds(&acc2().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P2, A8, A9, P3"]
fn acc2s_holds_everything_asked_at_once() {
    holds(&acc2s().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P5 (DA), A4, P2, A8, A9, P3"]
fn acc3_holds_everything_asked_at_once() {
    holds(&acc3().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), A4, P2, A8, A9, P3"]
fn acc3b_2mm_holds_everything_asked_at_once() {
    holds(&acc3b2().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), A4, P2, A8, A9, P3"]
fn acc3b_3mm_holds_everything_asked_at_once() {
    holds(&acc3b3().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), A4, P2, A8, A9, P3"]
fn acc3c_holds_everything_asked_at_once() {
    holds(&acc3c().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P2, A8, A9, P3"]
fn acc4_holds_everything_asked_at_once() {
    holds(&acc4().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: P4b, P2, A8, A9, P3"]
fn acc5_holds_everything_asked_at_once() {
    holds(&acc5().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: P2, A8, A9, P3"]
fn acc6_holds_everything_asked_at_once() {
    holds(&acc6().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: P2, A8, A9"]
fn acc6_closed_holds_everything_asked_at_once() {
    holds(&acc6c().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P5 (DA), A4, P2, A8, A9, P3"]
fn acc7_holds_everything_asked_at_once() {
    holds(&acc7().asking(ALL), EVERY);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P3"]
fn acc2s_cuts_clean_with_nothing_asked() {
    holds(&acc2s(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), A4, P3"]
fn acc3c_cuts_clean_with_nothing_asked() {
    holds(&acc3c(), LINKS);
}

#[test]
#[ignore = "ACC: S1 (a side per loop), P5 (DA), A4, P3"]
fn acc7_cuts_clean_with_nothing_asked() {
    holds(&acc7(), LINKS);
}
