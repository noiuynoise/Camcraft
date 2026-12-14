//! Which notes of the 2D Adaptive planner change the cut (2D Adaptive plan
//! F30): the operation page shows each of them as a line. A note is shown
//! unless it is listed here as a plain reading of the plan, or a typed
//! warning of the operation says the same - so a new note is visible until
//! someone decides otherwise. Provenance: our own design.

/// The first words of the notes this module judges: the planner's own, and
/// the entry laws'.
const PLANNER: [&str; 4] = ["adaptive: ", "2D Adaptive", "rest Adaptive", "entry: "];

/// Words of a note that only reads the plan back: the cut is as asked.
const READINGS: [&str; 13] = [
    " floor links between them",
    "one descent in the air at",
    "the zone plan enters from the air at",
    "the zone plan reads at most",
    "the air plan reads at most",
    "stock ring cut from the air in",
    "adaptive: trochoidal loops - ",
    "a trochoidal lane of ",
    " loops of radius ",
    " loops a level, radius ",
    "clean-up pass(es) emitted",
    "rest Adaptive is planned on",
    "rest Adaptive from Z",
];

/// Words of a note that a typed warning of the operation repeats:
/// `StrategyFallback`, `AreaLeftUncut`, `AutoDescentPastStock`,
/// `EngagementExceeded`, `EntryStandIn`, `PlungeIntoStock`, `StandInDive`.
const WARNED: [&str; 7] = [
    super::RINGS_FALLBACK,
    super::LEFT_UNCUT,
    super::AUTO_FROM_AIR,
    super::CLEANUP_ENGAGEMENT_NOTE_PREFIX,
    super::ENTRY_STAND_IN_NOTE,
    super::PLUNGE_INTO_STOCK_NOTE,
    super::STAND_IN_DIVE_NOTE,
];

/// Does `note` say something of a 2D Adaptive cut that the user did not ask
/// for, and that no typed warning says?
#[must_use]
pub fn changes_the_cut(note: &str) -> bool {
    PLANNER.iter().any(|p| note.starts_with(p)) && !READINGS.iter().chain(&WARNED).any(|w| note.contains(w))
}

#[cfg(test)]
mod tests {
    use super::changes_the_cut;

    #[test]
    fn a_planner_note_is_shown_unless_it_is_a_reading_or_warned() {
        for shown in [
            "entry: a helix of radius 2.000 does not fit the area - radius 1.200, the widest it holds with room to spiral out, used",
            "adaptive: the helix pitch is lowered from 4.000 mm to 0.908 mm",
            "adaptive: 5 runs no floor link reaches are left standing",
            "adaptive: wall corners rounded to keep the load - up to 0.40 mm corner rest (worst at (1.00, 2.00)) left for the finishing pass",
            "2D Adaptive (Trochoidal): trochoidal zone 1: a lane of 20.0 mm takes no loops: posted passes cross them",
            "adaptive: a note nobody has classified",
        ] {
            assert!(changes_the_cut(shown), "{shown}");
        }
        for quiet in [
            "adaptive: spiral zone 1: 12 passes, 3 floor links between them".to_owned(),
            "adaptive: the zone plan reads at most 15.1% of D at (1.00, 2.00), leaves 0.10% of the reachable stock, and cuts nothing on 5% of its walks".to_owned(),
            format!("adaptive: {}", crate::machining2d::AUTO_FROM_AIR),
            crate::machining2d::ENTRY_STAND_IN_NOTE.to_owned(),
            "arc output: of 12 fitted arcs, 1 could not be proved".to_owned(),
        ] {
            assert!(!changes_the_cut(&quiet), "{quiet}");
        }
    }
}
