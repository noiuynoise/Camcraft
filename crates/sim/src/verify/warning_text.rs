//! Wording of a [`super::warning::Warning`]. Provenance: our own names for the verify laws.

use super::types::{FallbackCause, FixturePart};
use super::warning::{EnvelopeUnjudgedWhy, Warning};

impl core::fmt::Display for Warning {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Warning::Crossing { moves } => write!(
                f,
                "feed moves {} and {} cross in XY at shared depth",
                moves[0], moves[1]
            ),
            Warning::Gouge { at } => {
                write!(f, "move {at} cuts past the finish surface")
            }
            Warning::StockChamferGouge { at } => {
                write!(
                    f,
                    "move {at} cuts past the finish surface (stock-source chamfer breaks into a part; chamfer with the part as source)"
                )
            }
            Warning::StockDeburrGouge { at } => {
                write!(f, "move {at} cuts past the finish surface (stock-source deburr breaks into a part; use the part as source)")
            }
            Warning::HolderHit { at, part, short_mm } => write!(
                f,
                "holder body at move {at} rubs the {} - {short_mm:.3} mm short of clearance",
                if *part { "part" } else { "uncut stock" }
            ),
            Warning::ShankHit { at, part } => write!(
                f,
                "shank/holder at move {at} collides with the {}",
                if *part { "part or an island" } else { "uncut stock" }
            ),
            Warning::ShankEnclosure { at, part, over_mm } => write!(
                f,
                "shank/holder at move {at} may meet the {} - an enclosure reading, up to {over_mm:.3} mm past the cylinder",
                if *part { "part or an island" } else { "uncut stock" }
            ),
            Warning::SweepHit { at, part } => write!(
                f,
                "shank swept through the {} mid-turn at move {at}",
                if *part { "part or an island" } else { "uncut stock" }
            ),
            Warning::RapidInStock { at } => {
                write!(f, "rapid move {at} travels through stock (below the clearance plane, or at it below the stock top)")
            }
            Warning::RapidNotJudged { at } => {
                write!(f, "rapid move {at} was not judged (station budget spent)")
            }
            Warning::RapidInPart { at } => {
                write!(f, "tool meets the part on rapid move {at}")
            }
            Warning::FirstTraverseLow { at, height_mm, top_mm, fixture, tilted: false } => write!(
                f,
                "the first rapid (move {at}) comes from an unknown X/Y at the clearance height Z{height_mm:.3}, under the {} \
                 top at Z{top_mm:.3} - raise the clearance height above Z{top_mm:.3}",
                if *fixture { "fixture" } else { "stock" }
            ),
            // #2991: a 3+2 plane measures its heights along the tilted
            // tool axis, so a Z value would not be one the user can find.
            // The raise is the same in each frame.
            Warning::FirstTraverseLow { at, height_mm, top_mm, fixture, tilted: true } => write!(
                f,
                "the first rapid (move {at}) comes from an unknown position at the clearance height {height_mm:.3} \
                 mm, under the {} top at {top_mm:.3} mm (both measured along the tilted tool axis) - raise the clearance height by at least {:.3} mm",
                if *fixture { "fixture" } else { "stock" },
                top_mm - height_mm
            ),
            // #3148: the axis is always tilted here, so the heights are
            // the user's values along it, never a Z value.
            Warning::FirstTraverseUnderTable { at, height_mm, limit_mm } => write!(
                f,
                "the first rapid (move {at}) runs from the tool-change height along a tool axis that points down toward the \
                 machine table; to the clearance plane at {height_mm:.3} mm it can go under the table top - lower the \
                 clearance plane to {limit_mm:.3} mm or under it (both measured along the tilted tool axis)"
            ),
            Warning::FixtureHit { at, fixture_part } => write!(
                f,
                "{} at move {at} strikes a fixture",
                match fixture_part {
                    FixturePart::Shank => "shank",
                    FixturePart::Holder => "holder",
                    FixturePart::Spindle => "spindle housing",
                    FixturePart::Rapid => "rapid",
                    FixturePart::Flute => "flute",
                }
            ),
            Warning::NonFinite { at } => write!(f, "move {at} has a non-finite coordinate or tool axis"),
            Warning::Envelope {
                at,
                gouge_mm,
                rest_mm,
            } => write!(
                f,
                "finish envelope near move {at}: {gouge_mm:.4} mm gouge, {rest_mm:.4} mm rest"
            ),
            Warning::EnvelopeUnjudged { at, why } => write!(
                f,
                "finish envelope NOT JUDGED from move {at}: {} - gouge and rest are unknown",
                match why {
                    EnvelopeUnjudgedWhy::NoModel => "no model to measure against",
                    EnvelopeUnjudgedWhy::NoTolerance => "the operation states no finish tolerance",
                    EnvelopeUnjudgedWhy::ScanRefused => "the envelope scan refused (a model too dense for its budget, or a non-finite input)",
                    EnvelopeUnjudgedWhy::Unjudgeable => "a move or cutter shape that the law cannot measure (an arc, a tilted move)",
                }
            ),
            Warning::RestUnjudged { at, cells: 0, claims: 0 } => write!(f, "flat or bull-nose rest unmeasured from move {at}"),
            Warning::RestUnjudged { at, cells, claims } => write!(
                f,
                "finish envelope from move {at}: hidden rest NOT JUDGED - the scan's budget ran out ({cells} cells, {claims} plane claims); material under an overhang may stand unreported"
            ),
            Warning::RestUnformed { at, mm } => write!(
                f,
                "{mm:.3} mm left near move {at} where the flat or bull-nose cannot form the model (a corner tighter than the cutter)"
            ),
            Warning::Scallop { at, mm, gate_mm } => write!(
                f,
                "scallop {mm:.3} mm over the {gate_mm:.3} mm tolerance at move {at} (surface quality - the post is not held)"
            ),
            Warning::ProbeSearch { at, mm, limit_mm } => write!(
                f,
                "probe distance {mm:.3} mm at move {at}: the search may run that far past the expected contact, beyond the {limit_mm:.3} mm a stylus is trusted to overtravel (the post is not held)"
            ),
            Warning::SinkerFinishOrder { at, finish_mm, rough_mm } => write!(
                f,
                "sinker finish at move {at}: its electrode's undersize {finish_mm:.3} mm per side is not smaller than the rough's {rough_mm:.3} mm - the finish electrode is no larger than the rough and takes nothing off its walls (the post is not held)"
            ),
            Warning::UndercutLift { at } => write!(
                f,
                "move {at} moves the undercut cutter in Z with material in or over its head (it must enter and leave sideways, clear of the stock)"
            ),
            Warning::AvoidHit { at, item, part, short_mm } => write!(
                f,
                "{} at move {at} violates protected 'Do not touch' item #{item} ({short_mm:.3} mm short of clearance)",
                match part {
                    FixturePart::Shank => "shank",
                    FixturePart::Holder => "holder",
                    FixturePart::Spindle => "spindle housing",
                    FixturePart::Rapid => "rapid",
                    FixturePart::Flute => "flute",
                }
            ),
            Warning::DrillUndersize { at, hole_mm, drill_mm } => write!(
                f,
                "undersize hole at move {at}: the hole is {hole_mm:.3} mm, and the {drill_mm:.3} mm drill makes it {drill_mm:.3} mm - use a {hole_mm:.3} mm drill, or follow with a Bore or a reamer (the post is not held: a pilot drill is a valid plan)"
            ),
            Warning::StrategyFallback { at, areas, cause: FallbackCause::Adaptive } => write!(
                f,
                "Adaptive fell back to Offset rings on {areas} area{} from move {at}: the notes name each one and why (the post is not held: the rings are verified)",
                if *areas == 1 { "" } else { "s" }
            ),
            Warning::StrategyFallback { at, areas, cause: FallbackCause::PassStart } => write!(
                f,
                "Pass starts at: the selected start side would leave material uncut in {areas} area{}, so the Auto order was used there instead, from move {at}: the notes name each one (the post is not held: the cut is verified)",
                if *areas == 1 { "" } else { "s" }
            ),
            Warning::FluteShort { at, flute_mm, depth_mm } => write!(
                f,
                "the tool's flute length is {flute_mm:.3} mm, but the cut goes {depth_mm:.3} mm below the stock top from move {at}: \
                 above the flutes, the shank or the holder goes into the cut; the findings after this one name the moves where \
                 it meets material - use a tool with a longer flute, or cut less deep (this finding alone does not hold the post)"
            ),
            Warning::SetupStockAssumed { at } => write!(
                f,
                "a loop is set to Outside and no stock contour is chosen: the setup stock outline is assumed, from move {at} - \
                 set Stock contour to \"Setup stock outline\" if that is the stock on the machine (the post is not held)"
            ),
            Warning::StockDeclared { at } => write!(
                f,
                "the stock is declared by the user (a picked stock contour), from move {at}: the planner and the stock checks read that contour, \
                 not the setup stock, so the contour must match the metal on the machine - the part, holder and fixture checks still apply (the post is not held)"
            ),
            Warning::PlungeTooDeep { at, mm, limit_mm } => write!(
                f,
                "feed plunge at move {at} reaches {mm:.3} mm below the floor that no level above cut, deeper than one \
                 stepdown ({limit_mm:.3} mm) - cut the levels above first, or plunge in pecks of one stepdown (the post is \
                 not held: the risk is the tool load)"
            ),
            Warning::FeedLinkInStock { at, mm } => write!(
                f,
                "the feed link at move {at} runs through standing stock ({mm:.3} mm deep): the post is refused - \
                 lift the link clear of the stock, or cut that stock first"
            ),
            Warning::LeadOverLoad { at, pct, limit_pct } => write!(
                f,
                "the lead at move {at} meets {pct:.1}% of the tool diameter in stock, over the {limit_pct:.1}% load of the operation: \
                 the post is refused - a larger lead radius or a lower load keeps the lead within the load"
            ),
            Warning::AirDescentHitsStock { at, mm } => write!(
                f,
                "the descent at move {at} was planned in free air but meets standing stock ({mm:.3} mm deep): the post \
                 is refused - start the descent where the stock is already cut, or cut that stock first"
            ),
            Warning::EntryNotRecommended { at, entry, inside } => write!(
                f,
                "{}, from move {at} (the post is not held: the cut is verified)",
                super::entry_advice(*entry, *inside)
            ),
            Warning::EntryStandIn { at, entries } => f.write_str(&super::entry_advice::stand_in(*at, *entries)),
            Warning::StandInDive { at, dives } => f.write_str(&super::entry_advice::stand_in_dive(*at, *dives)),
            Warning::CenterCutPlunge { at } => write!(
                f,
                "move {at}: a tool that is not centre-cutting plunges into stock that the cuts before it left standing - \
                 use a ramp or helix entry, or a centre-cutting tool"
            ),
            Warning::PlungeIntoStock { at } => write!(
                f,
                "Pass starts at: the selected Plunge entry plunges into uncut stock where a pass starts in material, \
                 from move {at}: Arc is recommended, because it enters from the air outside the stock where it fits \
                 (the post is not held: the cut is verified)"
            ),
            Warning::EngagementExceeded { at, measured_deg, limit_deg } => write!(
                f,
                "clean-up engagement measured {measured_deg:.1} deg from move {at}, above the {limit_deg:.1} deg limit - \
                 reduce optimal load or increase the engagement limit (the post is not held: the risk is the tool load)"
            ),
            Warning::CornerLeft { at, x_mm, y_mm, z_mm, area_mm2, share_pct, radius_mm } => write!(
                f,
                "corner or neck stock left: {area_mm2:.2} mm2 ({share_pct:.2}% of the stock) at ({x_mm:.3}, {y_mm:.3}) at Z{z_mm:.3} stands behind the {radius_mm:.3} mm minimum cutting radius, \
                 for a rest pass (the first cut is move {at}; this finding does not hold the post)"
            ),
            Warning::Adaptive3DCarriedDown { at, left_z_mm, x_mm, y_mm, hit_z_mm } => write!(
                f,
                "3D Adaptive: the level at Z{left_z_mm:.3} stopped short and left stock standing at ({x_mm:.3}, {y_mm:.3}); \
                 the level at Z{hit_z_mm:.3} would have cut into it, so it was held off that column (the first cut is move {at}) - \
                 the uncut column shows in the stock simulation (this finding does not hold the post)"
            ),
            Warning::SteeredStopped { at, rest_pct } => write!(
                f,
                "the steered adaptive plan stopped (barren starts, its pass or step cap, or stock no start reaches) with {rest_pct:.2}% of the stock still standing \
                 (the first cut is move {at}) - clear the rest with a rest pass or another method (this finding does not hold the post)"
            ),
            Warning::SteeredLaneClosed { at, share_pct } => write!(
                f,
                "the minimum cutting radius closes the steered adaptive lane to {share_pct:.2}% of the stock in the area, \
                 so the plan does not reach it (the first cut is move {at}) - a smaller radius or a rest pass reaches it (this finding does not hold the post)"
            ),
            Warning::SteeredLeadStraight { at, count } => write!(
                f,
                "{count} lead(s) of the steered adaptive plan did not fit and were posted without their arc (a straight descent, or no XY arc) \
                 (the first cut is move {at}) - a smaller vertical or XY lead radius may fit (this finding does not hold the post)"
            ),
            Warning::AreaLeftUncut { at, x_mm, y_mm, z_mm, width_mm, tool_mm, leave_mm } => {
                let needs = tool_mm + 2.0 * leave_mm.max(0.0);
                let width = width_mm.map_or_else(|| "of a width not measured".to_owned(), |w| format!("{w:.3} mm wide"));
                let why = match width_mm {
                    Some(w) if *w >= needs => "wide enough for the tool".to_owned(),
                    _ if *leave_mm > 0.0 => format!("narrower than the {needs:.3} mm the {tool_mm:.3} mm tool needs with {leave_mm:.3} mm left on each wall"),
                    _ => format!("narrower than the {tool_mm:.3} mm tool"),
                };
                write!(
                    f,
                    "left uncut: the piece at ({x_mm:.3}, {y_mm:.3}) at Z{z_mm:.3} is {width}, {why}; no legal cutter position of the zone plan reaches it, so the operation is incomplete there \
                     (the first cut is move {at}; this finding does not hold the post)"
                )
            }
            Warning::RestMaterialLeft { at, area_mm2 } => write!(
                f,
                "rest Adaptive leaves {area_mm2:.2} mm2 of rest material near move {at} where no pass holds the optimal \
                 load: a finishing pass takes it (the post is not held)"
            ),
            Warning::Collisions { at, count, part, stock, fixture } => {
                let met: Vec<&str> =
                    [(*part, "the part"), (*stock, "uncut stock"), (*fixture, "a fixture")].into_iter().filter_map(|(on, what)| on.then_some(what)).collect();
                let met = match met.as_slice() {
                    [] => "material".to_owned(),
                    [one] => (*one).to_owned(),
                    [head @ .., last] => format!("{} or {last}", head.join(", ")),
                };
                let moves = if *count == 1 { "move" } else { "moves" };
                write!(
                    f,
                    "simulated collision check: {count} {moves} where the tool assembly meets {met}, first at move {at} - \
                     shown once for the operation; it does not hold the post"
                )
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Warning;

    /// #6102: a piece left uncut names its place, Z, width and the tool,
    /// says no legal cutter position of the zone plan reaches it, so the operation is incomplete there, and does not hold the post.
    #[test]
    fn a_piece_left_uncut_names_its_width_and_the_tool_and_is_advisory() {
        let w = Warning::AreaLeftUncut { at: 4, x_mm: 20.0, y_mm: 25.4, z_mm: 0.0, width_mm: Some(5.105), tool_mm: 10.0, leave_mm: 0.0 };
        let t = w.to_string();
        assert!(t.contains("the piece at (20.000, 25.400) at Z0.000 is 5.105 mm wide, narrower than the 10.000 mm tool; no legal cutter position of the zone plan reaches it, so the operation is incomplete there"), "{t}");
        assert!(!w.blocks_post());
        let leave = Warning::AreaLeftUncut { at: 4, x_mm: 0.0, y_mm: 0.0, z_mm: -2.0, width_mm: Some(4.76), tool_mm: 10.0, leave_mm: 0.5 }.to_string();
        assert!(leave.contains("is 4.760 mm wide, narrower than the 11.000 mm the 10.000 mm tool needs with 0.500 mm left on each wall"), "{leave}");
        let wide = Warning::AreaLeftUncut { at: 0, x_mm: 0.0, y_mm: 0.0, z_mm: 0.0, width_mm: Some(30.0), tool_mm: 10.0, leave_mm: 0.0 }.to_string();
        assert!(wide.contains("30.000 mm wide, wide enough for the tool; no legal cutter position of the zone plan reaches it, so the operation is incomplete there"), "{wide}");
    }
}
