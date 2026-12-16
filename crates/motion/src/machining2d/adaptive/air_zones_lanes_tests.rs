//! The trochoidal lanes of the zone plan (`zones/troch`, #6102, bug 1) on
//! the long channel and the narrow mouth: a lane cuts its channel in one
//! walk under the load, walks no loop in the air, and says why where it
//! takes none. Ours.

use super::BITE_LOAD;
use super::air_zones::{AirZones, air_zones};
use super::air_zones_fixtures::{sheet_fixtures, walk_kinds};
use super::air_zones_tests::{ask_at, unsafe_plan};
use super::zones::{Ask, Loops};
use crate::machining2d::pocket_hsm::{HSM_REST_MAX, over_budget};

/// The plan of fixture `id` with loops `width` wide, held to the pocket's
/// gates (load, rest, safety, travel, no hop).
fn laned(id: &str, width: Option<f64>) -> AirZones {
    let Some(f) = sheet_fixtures().into_iter().find(|f| f.id == id) else { panic!("no fixture {id}") };
    let a = Ask { loops: Some(Loops { width }), ..ask_at(f.load) };
    let z = air_zones(&f.area, &f.stock, &a).unwrap_or_else(|e| panic!("{id}: {e}"));
    assert!(z.worst.0 <= a.limit, "{id}: load {:.3} at {:?}", z.worst.0, z.worst.1);
    assert!(z.rest <= HSM_REST_MAX, "{id}: rest {:.4}", z.rest);
    assert_eq!(unsafe_plan(&f.stock, &z, &a), None, "{id}");
    assert_eq!(over_budget(&z.travel, 1), None, "{id}: {:?}", z.travel);
    assert_eq!(z.hops(), 0, "{id}");
    z
}

/// The longest stretch (mm) of the lane walk `k` that cuts nothing, after
/// its first cut.
fn longest_air(z: &AirZones, k: usize) -> f64 {
    let (mut most, mut run, mut cut) = (0.0f64, 0.0f64, false);
    for (w, &m) in z.walks[k].windows(2).zip(&z.marks[k]) {
        if m > BITE_LOAD {
            (run, cut) = (0.0, true);
        } else if cut {
            run += (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
            most = most.max(run);
        }
    }
    most
}

/// The 14 wide, 120 mm long channel at load 0.5 took 287 short passes
/// across it, each with its own floor link: its lane clears it in one
/// walk, each loop back over at most its own band (no loop in the air).
#[test]
fn a_lane_clears_the_long_channel_in_one_walk_with_no_loop_in_the_air() {
    let z = laned("Q5t", None);
    let lanes = walk_kinds(&z).iter().filter(|k| **k == "troch").count();
    assert_eq!(lanes, 1, "{:?}", z.notes);
    assert!(z.walks.len() <= 6, "{} walks: {:?}", z.walks.len(), z.notes);
    // A whole front arc and its way back at radius 2 is under 10 mm.
    assert!(longest_air(&z, 0) < 10.0, "{:.1} mm of air in the lane", longest_air(&z, 0));
}

/// A loop band narrower than the channel (the loop width asked): the lane
/// cuts its slot, the passes after it the rest, under the same gates.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_loop_width_under_the_channels_leaves_the_walls_to_the_passes() {
    let z = laned("Q5t", Some(2.0));
    let reach = z.walks[0].iter().filter(|p| p.x.abs() < 60.0).map(|p| p.y.abs()).fold(0.0, f64::max);
    assert!((0.9..=1.0 + 1e-6).contains(&reach), "the loops reach {reach:.3} mm off the line");
}

/// A piece of a zone that gets no loops says why, by name.
#[test]
#[ignore = "heavy lane (release): a planner run over 60 s in debug - run with --release -- --ignored"]
fn a_piece_that_takes_no_lane_says_why() {
    let z = laned("E5t", None);
    for why in ["is no channel: it takes no lane", "is shorter than 1 x the tool radius: it takes no loops"] {
        assert!(z.notes.iter().any(|n| n.contains(why)), "{why}: {:?}", z.notes);
    }
}

/// A ring open to the air along its outer side is no channel: its passes
/// cut it from there (its lane left more standing than no lane), and the
/// plan says so.
#[test]
#[ignore = "slow in debug (the ring's links); run in release"]
fn a_band_open_along_its_side_takes_no_loops() {
    let Some(f) = sheet_fixtures().into_iter().find(|f| f.id == "Mt") else { panic!("no Mt") };
    let plan = |loops| air_zones(&f.area, &f.stock, &Ask { loops, ..ask_at(f.load) }).unwrap_or_else(|e| panic!("{e}"));
    let (t, plain) = (plan(Some(Loops { width: None })), plan(None));
    assert!(t.notes.iter().any(|n| n.contains("open to the air along its side is no channel")), "{:?}", t.notes);
    assert!(t.rest <= plain.rest, "Mt leaves {:.4}, M {:.4}", t.rest, plain.rest);
}
