//! Pins on the plot fixtures (`air_zones_fixtures`, #6102): the GOOD
//! outcome of each. A fixture the zone plan handles today has a plain
//! test; one it refuses or plans badly has an ignored test that fails
//! until the bug is fixed (see `tools/zone-plots/README.md`). Ours.

use super::air_zones;
use super::air_zones::AirZones;
use super::air_zones_fixtures::{Fixture, sheet_fixtures, walk_kinds};
use super::air_zones_tests::{ask_at, unsafe_plan};
use super::zones::{Ask, Loops};
use crate::machining2d::pocket_hsm::HSM_REST_MAX;

#[path = "air_zones_band_pins.rs"]
mod bands;

/// Why the zone plan of fixture `id` is not good, or `None`: it must plan
/// (not be refused), hold the load and the rest gate, cut something in
/// every pass, and, with the Trochoidal method (`t`), take lane loops
/// that cut inside the stock.
fn flaw(id: &str) -> Option<String> {
    let (f, a) = fixture(id);
    match air_zones(&f.area, &f.stock, &a) {
        Ok(z) => flaw_of(&f, &a, &z),
        Err(e) => Some(format!("refused: {e}")),
    }
}

fn fixture(id: &str) -> (Fixture, Ask) {
    let Some(f) = sheet_fixtures().into_iter().find(|f| f.id == id) else { panic!("no fixture {id}") };
    let a = Ask { loops: f.troch().then_some(Loops { width: None }), ..ask_at(f.load) };
    (f, a)
}

/// [`flaw`] on the plan `z` of `f` for `a`.
fn flaw_of(f: &Fixture, a: &Ask, z: &AirZones) -> Option<String> {
    if z.worst.0 > a.limit {
        return Some(format!("load {:.3} at {:?}", z.worst.0, z.worst.1));
    }
    if z.rest > HSM_REST_MAX {
        return Some(format!("rest {:.2}%", z.rest * 100.0));
    }
    if let Some(why) = unsafe_plan(&f.stock, z, a) {
        return Some(format!("unsafe: {why}"));
    }
    let kinds = walk_kinds(z);
    let cuts = |k: usize| z.marks.get(k).is_some_and(|m| m.iter().any(|&x| x > super::BITE_LOAD));
    if let Some(k) = (0..z.walks.len()).find(|&k| !cuts(k)) {
        return Some(format!("pass {k} cuts nothing ({} points)", z.walks[k].len()));
    }
    if f.troch() {
        let lane: Vec<usize> = (0..z.walks.len()).filter(|&k| kinds[k] == "troch").collect();
        if lane.is_empty() {
            return Some(format!("the lane takes no loops: {:?}", z.notes));
        }
        if let Some(&k) = lane.iter().find(|&&k| !z.walks[k].iter().any(|&p| f.stock.contains(p))) {
            return Some(format!("lane loop {k} lies outside the stock"));
        }
    }
    None
}

fn good(id: &str) {
    if let Some(why) = flaw(id) {
        panic!("{id}: {why}");
    }
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn h_l_part_against_two_stock_edges() {
    good("H");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn i_t_part_from_the_plus_y_stock_edge() {
    good("I");
}

#[test]
#[ignore = "bug 2: plans, but 5 runs no floor link reaches leave 4.5% standing"]
fn j_two_islands_6_mm_gap() {
    good("J");
}

#[test]
#[ignore = "refused: cannot reach trochoidal zone 2 from cleared space (cause not traced)"]
fn k_two_islands_14_mm_gap() {
    good("K");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn l_part_overhanging_the_plus_x_stock_edge() {
    good("L");
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn m_ring_4_mm_at_plus_x() {
    good("M");
}

/// Bug 4, "loop crosses itself": fixed by the outer-sliver drop on the
/// zone map's `rest` (#6102).
#[test]
fn n_d_ended_bar_72_gon_loopdiag() {
    good("N");
}

#[test]
#[ignore = "bug 2: plans, but 5 runs no floor link reaches leave 9% standing"]
fn o_round_boss_96_gon_off_centre() {
    good("O");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn p_channel_30_14_30_open_at_minus_x() {
    good("P");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn q_long_14_wide_channel_open_at_both_ends() {
    good("Q");
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn r_40_wide_slot_open_at_plus_y_and_minus_y() {
    good("R");
}

/// Its passes that cut nothing were runs a crossing cut off in the air.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn s_concave_stock_round_a_boss() {
    good("S");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn t_diamond_touching_the_plus_x_edge() {
    good("T");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn u_d_ended_bar_96_gon_open_all_round() {
    good("U");
}

#[test]
fn e5_narrow_mouth_at_load_half() {
    good("E5");
}

#[test]
#[ignore = "known 2D bug, see NOTES"]
fn h5_l_part_at_load_half() {
    good("H5");
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn p5_channel_at_load_half() {
    good("P5");
}

#[test]
#[ignore = "the lane cuts the 12 wide neck; the bay behind it takes one pass and leaves 71% (cause not traced)"]
fn et_narrow_mouth_trochoidal() {
    good("Et");
}

#[test]
#[ignore = "bug 2: the lane cuts the neck; the links of the 30 wide bay's passes find no route (156 misses, 12 landed), refused by name"]
fn pt_channel_trochoidal() {
    good("Pt");
}

#[test]
fn qt_long_channel_trochoidal() {
    good("Qt");
}

#[test]
#[ignore = "bug 2: no channel, so it plans as M: 5 runs no floor link reaches leave 10%; also wants lane loops, which a band open to the air takes none of"]
fn mt_ring_trochoidal() {
    good("Mt");
}

#[test]
fn rt_slot_trochoidal() {
    good("Rt");
}

#[test]
#[ignore = "bug 2: plans, but 5 runs no floor link reaches leave 4.5% standing"]
fn jt_two_islands_trochoidal() {
    good("Jt");
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn e5t_narrow_mouth_trochoidal_at_load_half() {
    good("E5t");
}

#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn p5t_channel_trochoidal_at_load_half() {
    good("P5t");
}

#[test]
fn q5t_long_channel_trochoidal_at_load_half() {
    good("Q5t");
}
