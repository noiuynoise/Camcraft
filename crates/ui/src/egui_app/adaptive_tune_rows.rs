//! 2D Adaptive's rows over every planner of the kind (2D Adaptive plan
//! A9): the microlift height of the Spiral's links (the Trochoidal loops
//! have their own Return) and the link feed. Provenance: our own page
//! law; no vendor material.

use super::fields::*;
use camcraft_app::links::AdaptiveTune;
use camcraft_app::machining2d::{AdaptiveMethod, AdaptiveTrochParams, DEFAULT_MICROLIFT};

/// What only the 2D Adaptive draft lends the shared pane: the method, the
/// Trochoidal settings and the settings over both.
pub(super) type AdaptiveDraft<'a> = (&'a mut AdaptiveMethod, &'a mut AdaptiveTrochParams, &'a mut AdaptiveTune);

/// The Passes rows.
pub(super) fn passes_rows(ui: &mut Ui, u: Unit, method: AdaptiveMethod, t: &mut AdaptiveTune) {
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
