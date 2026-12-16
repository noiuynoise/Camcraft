//! Display fold of verifier warnings (#261, #6030).
//! Provenance: our own grouping of the verify findings for the operation pane.

use camcraft_app::verify::Warning;

/// [`fold_warnings`] with each line's first located move (#261): the
/// move a click on the line frames and the viewport marks. `None` for a
/// group whose first warning locates nothing (`RestUnjudged`).
pub fn fold_warnings_located(warnings: &[Warning]) -> Vec<(String, Option<usize>)> {
    fn key(w: &Warning) -> (u8, bool) {
        match w {
            Warning::Crossing { .. } => (0, false),
            Warning::Gouge { .. } => (1, false),
            Warning::StockChamferGouge { .. } | Warning::StockDeburrGouge { .. } => (1, true),
            Warning::ShankHit { part, .. } => (2, *part),
            Warning::RapidInStock { .. } => (3, false),
            Warning::RapidInPart { .. } => (3, true),
            // #2901: the first traverse under a top - its own fix (raise
            // the clearance height), clear of the avoid range (216..=220).
            Warning::FirstTraverseLow { .. } => (221, false),
            // #3081: a down-pointing tool axis under the table top - the
            // opposite fix (lower the clearance plane), so its own line.
            Warning::FirstTraverseUnderTable { .. } => (224, false),
            Warning::NonFinite { .. } => (4, false),
            Warning::Envelope { .. } => (5, false),
            // Fixture hits group by the part that hit (M3.2 stage B): a
            // shank against a vise reads differently from a rapid into
            // the table, and the fixes differ too.
            Warning::FixtureHit { fixture_part, .. } => (6 + *fixture_part as u8, false),
            Warning::AvoidHit { part, .. } => (216 + *part as u8, false),
            // Sweep hits (M5.1 stage G) split stock from part like the
            // shank law's two flavors; the key space starts clear of
            // the fixture range's worst case.
            Warning::SweepHit { part, .. } => (200 + *part as u8, false),
            // The envelope's unjudged hidden half (M13.1) reads apart from
            // its measured numbers: "not judged" is not a deviation.
            Warning::RestUnjudged { .. } => (210, false),
            // The scallop reading (M13.9): a quality note, its own line.
            Warning::Scallop { .. } => (211, false),
            // A probe's deep search limit (#570): advisory, its own line.
            Warning::ProbeSearch { .. } => (214, false),
            // A sinker finish out of order (#543): advisory, its own line.
            Warning::SinkerFinishOrder { .. } => (215, false),
            // An undercut cutter's Z move under material (#1444): its own line,
            // clear of the avoid range (216..=220) and of 221.
            Warning::UndercutLift { .. } => (222, false),
            // A hole wider than its drill (#2496): advisory, its own line,
            // clear of the avoid range (216..=220) and of 221 (#3040).
            Warning::DrillUndersize { .. } => (223, false),
            // Adaptive's fallback to Offset rings (#3035): advisory, its
            // own line, clear of the keys above (224 is the table's).
            Warning::StrategyFallback { .. } => (225, false),
            // #3525: a cut deeper than the flute length - the cause of
            // the shank findings after it, its own line (advisory).
            Warning::FluteShort { .. } => (226, false),
            // #3679: a feed plunge deeper than one stepdown below the
            // uncut floor - a tool-load note, its own line (advisory).
            Warning::PlungeTooDeep { .. } => (227, false),
            // #3748: a selected entry that is not the recommended Arc on
            // a start-side pass - advisory, its own line.
            Warning::EntryNotRecommended { .. } => (227, false),
            // #3884: the stand-in entries and a selected Plunge into
            // uncut stock of a start-side pass - advisory, own lines.
            Warning::EntryStandIn { .. } => (228, false),
            Warning::PlungeIntoStock { .. } => (229, false),
            // #3849: trochoidal clean-up engagement above limit - advisory.
            Warning::EngagementExceeded { .. } => (230, false),
            // #5681: a plunge of a tool that is not centre-cutting into stock - holds the post.
            Warning::CenterCutPlunge { .. } => (231, false),
            // #5730: a stand-in axial dive on a planar ladder - advisory, its own line.
            Warning::StandInDive { .. } => (232, false),
            // #6030: the station budget stopped before this rapid was
            // judged. It holds the post, and it is not a stock hit.
            Warning::RapidNotJudged { .. } => (233, false),
            // V1: a feed link through standing stock - holds the post.
            Warning::FeedLinkInStock { .. } => (235, false),
            // V3: an in-air descent that meets stock - holds the post.
            Warning::AirDescentHitsStock { .. } => (243, false),
            // #6102: a piece a zone plan left uncut - advisory; each piece
            // is its own line (never folded: each names its own piece).
            Warning::AreaLeftUncut { .. } => (234, false),
            // The setup stock assumed for an Outside loop - advisory.
            Warning::SetupStockAssumed { .. } => (236, false),
            // The stock declared by a picked contour - advisory.
            Warning::StockDeclared { .. } => (237, false),
            // Plan A8: a corner a minimum radius left - advisory, own line.
            Warning::CornerLeft { .. } => (240, false),
            // The Steered plan's stop and its closed lane - advisory, own line.
            Warning::SteeredStopped { .. } => (241, false),
            Warning::SteeredLaneClosed { .. } => (242, false),
            Warning::SteeredLeadStraight { .. } => (243, false),
            // The Steered plan's lead past the load law - blocking, one per move.
            Warning::LeadOverLoad { .. } => (244, false),
            // 3D Adaptive: a level held off stock left above - advisory, own line.
            Warning::Adaptive3DCarriedDown { .. } => (245, false),
            // A lathe holder's rub (#369) splits part from stock too.
            Warning::HolderHit { part, .. } => (212 + *part as u8, false),
        }
    }
    fn last_move(w: &Warning) -> usize {
        match w {
            Warning::Crossing { moves } => moves[1],
            Warning::Gouge { at }
            | Warning::StockChamferGouge { at }
            | Warning::StockDeburrGouge { at }
            | Warning::ShankHit { at, .. }
            | Warning::HolderHit { at, .. }
            | Warning::SweepHit { at, .. }
            | Warning::RapidInStock { at }
            | Warning::FeedLinkInStock { at, .. }
            | Warning::LeadOverLoad { at, .. }
            | Warning::AirDescentHitsStock { at, .. }
            | Warning::RapidNotJudged { at }
            | Warning::CenterCutPlunge { at }
            | Warning::RapidInPart { at }
            | Warning::UndercutLift { at }
            | Warning::FirstTraverseLow { at, .. }
            | Warning::FirstTraverseUnderTable { at, .. }
            | Warning::FixtureHit { at, .. }
            | Warning::AvoidHit { at, .. }
            | Warning::NonFinite { at }
            | Warning::Envelope { at, .. }
            | Warning::RestUnjudged { at, .. }
            | Warning::Scallop { at, .. }
            | Warning::ProbeSearch { at, .. }
            | Warning::SinkerFinishOrder { at, .. }
            | Warning::DrillUndersize { at, .. }
            | Warning::StrategyFallback { at, .. }
            | Warning::FluteShort { at, .. }
            | Warning::PlungeTooDeep { at, .. }
            | Warning::EntryNotRecommended { at, .. }
            | Warning::EntryStandIn { at, .. }
            | Warning::PlungeIntoStock { at }
            | Warning::StandInDive { at, .. }
            | Warning::EngagementExceeded { at, .. }
            | Warning::SetupStockAssumed { at }
            | Warning::StockDeclared { at }
            | Warning::CornerLeft { at, .. }
            | Warning::SteeredStopped { at, .. }
            | Warning::SteeredLaneClosed { at, .. }
            | Warning::SteeredLeadStraight { at, .. }
            | Warning::Adaptive3DCarriedDown { at, .. }
            | Warning::AreaLeftUncut { at, .. } => *at,
        }
    }
    let mut lines: Vec<(String, Option<usize>)> = Vec::new();
    let mut groups: Vec<((u8, bool), usize, usize)> = Vec::new();
    for w in warnings {
        let own_line = matches!(w, Warning::AreaLeftUncut { .. } | Warning::CornerLeft { .. } | Warning::SteeredStopped { .. } | Warning::SteeredLaneClosed { .. } | Warning::SteeredLeadStraight { .. } | Warning::Adaptive3DCarriedDown { .. });
        match groups.iter_mut().find(|g| g.0 == key(w) && !own_line) {
            Some(g) => {
                g.1 += 1;
                g.2 = last_move(w);
            }
            None => {
                groups.push((key(w), 1, last_move(w)));
                lines.push((format!("warning: {w}"), camcraft_app::warned_moves::first_move(w)));
            }
        }
    }
    for ((line, _), (_, count, last)) in lines.iter_mut().zip(&groups) {
        let extra = count - 1;
        if extra > 0 {
            let noun = if extra == 1 { "move" } else { "moves" };
            line.push_str(&format!(" - repeated on {extra} more {noun} (to {last})"));
        }
    }
    lines
}

