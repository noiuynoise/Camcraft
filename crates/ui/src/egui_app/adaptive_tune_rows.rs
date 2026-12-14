//! 2D Adaptive's rows over every planner of the kind (2D Adaptive plan
//! A8, A9): the minimum cutting radius, the microlift height of the
//! Spiral's links (the Trochoidal loops have their own Return) and the link
//! feed. Provenance: our own page law; no vendor material.

use super::fields::*;
use camcraft_app::links::AdaptiveTune;
use camcraft_app::machining2d::{AdaptiveMethod, AdaptiveTrochParams, DEFAULT_MICROLIFT};

/// What only the 2D Adaptive draft lends the shared pane: the method, the
/// Trochoidal settings and the settings over both.
pub(super) type AdaptiveDraft<'a> = (&'a mut AdaptiveMethod, &'a mut AdaptiveTrochParams, &'a mut AdaptiveTune);

/// The radius a new minimum starts at (mm): small enough for the common
/// end mills.
const RADIUS_SEED: f64 = 0.5;

/// The Passes rows.
pub(super) fn passes_rows(ui: &mut Ui, u: Unit, method: AdaptiveMethod, t: &mut AdaptiveTune) {
    auto_opt(ui, "Minimum cutting radius", "None", &mut t.min_radius, "each planner's own corners", RADIUS_SEED, |ui, v| num(ui, u, v));
    hint(ui, "no cut turns tighter than this, inside corners included; corners and necks it leaves are listed for a rest pass");
    if method == AdaptiveMethod::Spiral {
        auto_opt(ui, "Microlift height", "Auto", &mut t.microlift, "the 0.3 mm lift", DEFAULT_MICROLIFT, |ui, v| num(ui, u, v));
        hint(ui, "lift of the links over the cleared floor; links that cross step up to five times it");
    }
}

/// The Feeds row: the links' own feed.
pub(super) fn link_feed_row(ui: &mut Ui, u: Unit, feed: f64, t: &mut AdaptiveTune) {
    auto_opt(ui, "Link feed", "Cutting feed", &mut t.link_feed, "the cutting feed", feed, |ui, v| num_feed(ui, u, v));
    hint(ui, "links between passes that cut nothing; cuts and lead-ins keep the cutting feed");
}
