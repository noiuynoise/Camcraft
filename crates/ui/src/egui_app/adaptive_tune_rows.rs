//! 2D Adaptive's rows over every planner of the kind (2D Adaptive plan
//! A8, A9): the minimum cutting radius, the microlift height of the
//! Spiral's links (the Trochoidal loops have their own Return) and the link
//! feed; and Steered 2D Adaptive's, which add its lead radii. Provenance: our own page law; no vendor material.

use super::fields::*;
use camcraft_app::links::AdaptiveTune;
use camcraft_app::machining2d::{AdaptiveMethod, AdaptiveTrochParams, DEFAULT_MICROLIFT};

/// What only the 2D Adaptive draft lends the shared pane: the method, the
/// Trochoidal settings and the settings over both.
pub(super) type AdaptiveDraft<'a> = (&'a mut AdaptiveMethod, &'a mut AdaptiveTrochParams, &'a mut AdaptiveTune);

/// The radius a new minimum starts at (mm): small enough for the common
/// end mills.
const RADIUS_SEED: f64 = 0.5;

/// The tolerance a new smoothing setting starts at (mm): the default.
const SMOOTHING_SEED: f64 = camcraft_app::machining2d::SMOOTH_WIDTH_ERR;

/// The Passes rows of 2D Adaptive.
pub(super) fn passes_rows(ui: &mut Ui, u: Unit, method: AdaptiveMethod, t: &mut AdaptiveTune) {
    min_radius_row(ui, u, t);
    if method == AdaptiveMethod::Spiral {
        microlift_row(ui, u, t);
    }
}

fn min_radius_row(ui: &mut Ui, u: Unit, t: &mut AdaptiveTune) {
    auto_opt(ui, "Minimum cutting radius", "Planner default", &mut t.min_radius, "each planner's own corners", RADIUS_SEED, |ui, v| num(ui, u, v));
    hint(ui, "no cut turns tighter than this, inside corners included; corners and necks it leaves are listed for a rest pass");
}

fn microlift_row(ui: &mut Ui, u: Unit, t: &mut AdaptiveTune) {
    auto_opt(ui, "Microlift height", "Default lift", &mut t.microlift, "the 0.3 mm lift", DEFAULT_MICROLIFT, |ui, v| num(ui, u, v));
    hint(ui, "lift of the links over the cleared floor; links that cross step up to five times it");
}

/// The Passes rows of Steered 2D Adaptive: the minimum cutting radius, the
/// links' microlift, and the vertical and XY lead radii.
pub(super) fn steered_passes_rows(ui: &mut Ui, u: Unit, t: &mut AdaptiveTune) {
    min_radius_row(ui, u, t);
    microlift_row(ui, u, t);
    auto_opt(ui, "Vertical lead-in radius", "Default radius", &mut t.vlead_in, "0.1 D (or half the minimum radius)", 0.0, |ui, v| num(ui, u, v));
    auto_opt(ui, "Vertical lead-out radius", "Default radius", &mut t.vlead_out, "0.1 D (or half the minimum radius)", 0.0, |ui, v| num(ui, u, v));
    hint(ui, "radius of the vertical arc into and out of the cut; 0 is a straight descent");
    auto_opt(ui, "XY lead radius", "Default radius", &mut t.xy_lead, "0.1 D (or 0.9 of the minimum radius)", 0.0, |ui, v| num(ui, u, v));
    hint(ui, "radius of the quarter-circle lead into and out of a cut in the plane; 0 is no XY arcs");
    let mut smooth = !t.smoothing_off;
    check_row(ui, "Path smoothing", &mut smooth);
    t.smoothing_off = !smooth;
    hint(ui, "posts the cutting passes as long lines and arcs: far fewer moves; off posts the planner's own short steps");
    if smooth {
        auto_opt(ui, "Path smoothing tolerance", "Default tolerance", &mut t.smoothing, "0.05 mm (2 thou)", SMOOTHING_SEED, |ui, v| num(ui, u, v));
        hint(ui, "the most the smoothing may change the width of cut; 2 to 5 thou (0.05 to 0.13 mm) is typical");
    }
}

/// The Feeds row: the links' own feed.
pub(super) fn link_feed_row(ui: &mut Ui, u: Unit, feed: f64, t: &mut AdaptiveTune) {
    auto_opt(ui, "Link feed", "Cutting feed", &mut t.link_feed, "the cutting feed", feed, |ui, v| num_feed(ui, u, v));
    hint(ui, "links between passes that cut nothing; cuts and lead-ins keep the cutting feed");
}
