//! Wording of a [`super::warning::Warning`]. Provenance: our own names for the verify laws.

use super::types::{FallbackCause, FixturePart};
use super::warning::Warning;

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
            Warning::RestUnjudged { at, cells: 0, claims: 0 } => write!(f, "bull-nose rest unmeasured from move {at}"),
            Warning::RestUnjudged { at, cells, claims } => write!(
                f,
                "finish envelope from move {at}: hidden rest NOT JUDGED - the scan's budget ran out ({cells} cells, {claims} plane claims); material under an overhang may stand unreported"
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
            Warning::MoveRoleMissing { at, count } => write!(
                f,
                "{count} feed moves, the first at move {at}, do not say what they are for, so their links and descents cannot be checked: this is a fault in CamCraft, not in your settings"
            ),
            Warning::CutTooDeep { at, depth_mm, limit_mm } => write!(
                f,
                "move {at} cuts {depth_mm:.3} mm deep at once, more than the {limit_mm:.3} mm of a planned level - check the stepdown and the simulation (this finding does not hold the post)"
            ),
            Warning::LeadOverLoad { at, load, limit } => write!(
                f,
                "lead move {at} cuts {:.1}% of the tool diameter, above the {:.1}% allowed: it does not ease into the cut",
                load * 100.0,
                limit * 100.0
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
            Warning::EngagementExceeded { at, measured_deg, limit_deg, place: Some(p) } => write!(
                f,
                "the posted level cuts {:.1}% of the tool diameter ({measured_deg:.1} deg) at ({:.3}, {:.3}), move {at}, above the {:.1}% \
                 ({limit_deg:.1} deg) asked - reduce the optimal load or the feed (the post is not held: the risk is the tool load)",
                p.load * 100.0, p.x_mm, p.y_mm, p.limit * 100.0
            ),
            Warning::StockLeftUncut { at, x_mm, y_mm, z_mm, area_mm2, share, tool_mm } => write!(
                f,
                "left uncut: {area_mm2:.2} mm2 ({:.2}%) of the stock that the {tool_mm:.3} mm tool can reach stays on each level, the largest \
                 piece near ({x_mm:.3}, {y_mm:.3}) at Z{z_mm:.3} - cut it with a finishing or rest operation (the first cut is move {at}; \
                 this finding does not hold the post)",
                share * 100.0
            ),
            Warning::LevelNotMeasured { load, work, most, .. } => {
                let what = if *load { "tool load" } else { "stock left uncut" };
                let why = if *most == 0 { "its geometry could not be read back".to_owned() } else { format!("it takes {work} steps, over the {most} allowed") };
                write!(f, "the {what} of the posted level was not measured: {why} - check the simulation (this finding does not hold the post)")
            }
            Warning::AutoDescentPastStock { at } => write!(
                f,
                "Pass starts at Auto goes down in the air past the open edge of the stock, from move {at}: clamps and fixtures there are not \
                 modelled, so check that the air is clear, or choose Inside (this finding does not hold the post)"
            ),
            Warning::EngagementExceeded { at, measured_deg, limit_deg, place: None } => write!(
                f,
                "clean-up engagement measured {measured_deg:.1} deg from move {at}, above the {limit_deg:.1} deg limit - \
                 reduce optimal load or increase the engagement limit (the post is not held: the risk is the tool load)"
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
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::LoadPlace;
    use super::Warning;

    /// 2D Adaptive plan F27-F29, D10: each reading names its place and its
    /// figures, does not hold the post, and an older file's engagement
    /// finding (no place) still reads.
    #[test]
    fn the_posted_level_readings_are_advisory_and_name_their_figures() {
        let place = Some(LoadPlace { x_mm: 1.0, y_mm: -2.5, load: 0.231, limit: 0.146 });
        let over = Warning::EngagementExceeded { at: 7, measured_deg: 57.4, limit_deg: 45.0, place };
        let left = Warning::StockLeftUncut { at: 2, x_mm: -16.0, y_mm: -9.0, z_mm: 7.5, area_mm2: 36.0, share: 0.0101, tool_mm: 10.0 };
        let unread = Warning::LevelNotMeasured { at: 2, load: true, work: 200_001, most: 150_000 };
        let air = Warning::AutoDescentPastStock { at: 1 };
        for (w, said) in [
            (over, &["23.1% of the tool diameter", "(1.000, -2.500)", "14.6%"][..]),
            (left, &["36.00 mm2 (1.01%)", "(-16.000, -9.000) at Z7.500"][..]),
            (unread, &["tool load", "was not measured", "200001", "150000"][..]),
            (Warning::LevelNotMeasured { at: 0, load: false, work: 0, most: 0 }, &["stock left", "was not measured", "geometry"][..]),
            (air, &["past the open edge of the stock", "not modelled"][..]),
        ] {
            let t = w.to_string();
            assert!(said.iter().all(|s| t.contains(s)), "{t}");
            assert!(!w.blocks_post(), "{t}");
            let back = serde_json::to_string(&w).and_then(|j| serde_json::from_str::<Warning>(&j));
            assert_eq!(back.ok(), Some(w));
        }
        let old = serde_json::from_str::<Warning>(r#"{"engagement_exceeded":{"at":4,"measured_deg":102.5,"limit_deg":90.0}}"#);
        assert_eq!(old.ok(), Some(Warning::EngagementExceeded { at: 4, measured_deg: 102.5, limit_deg: 90.0, place: None }));
    }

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
