//! The status line of a generated path, counted from its moves.

use crate::geometry::units::Unit;

use super::super::moves::MoveKind;
use super::Toolpath;

impl Toolpath {
    /// The status line after a successful generate, counted from the
    /// moves themselves: plunge count with the plunge feed the path
    /// actually carries, the number of distinct cut levels (feeds at
    /// that height, whatever lifted the tool there), arc moves, and the
    /// verify warnings. Nothing a generator merely intended - only what
    /// the path shows.
    #[must_use]
    pub fn status_summary(&self, name: &str, warnings: usize, unit: Unit) -> String {
        self.status_summary_with(name, &format!("{warnings} warning(s)"), unit)
    }

    /// [`Self::status_summary`] with the warning part given as text, so a
    /// caller that knows more than the count (#5488: how many stop the
    /// post) builds it from its own fields, not by editing this line.
    #[must_use]
    pub fn status_summary_with(&self, name: &str, warnings_text: &str, unit: Unit) -> String {
        let n = self.moves.len();
        let p = self.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count();
        let a = self.arc_count();
        // A level is a plane the path CUTS along: planar feeds. A feed
        // that only changes Z - a lift, a ramp or arc entry's chords -
        // is travel between levels, not one more of them (an arc entry
        // posts a dozen chord heights per level). A path with no planar
        // feed at all (a drill's pecks) keeps the old count of every
        // feed height, so those lines read as before.
        let mut levels: Vec<f64> = Vec::new();
        for m in &self.moves {
            if m.kind == MoveKind::Feed && m.from.z == m.to.z && !levels.contains(&m.to.z) {
                levels.push(m.to.z);
            }
        }
        if levels.is_empty() {
            for m in &self.moves {
                if m.kind == MoveKind::Feed && !levels.contains(&m.to.z) {
                    levels.push(m.to.z);
                }
            }
        }
        let feed = self
            .moves
            .iter()
            .find(|m| m.kind == MoveKind::Plunge)
            .and_then(|m| m.feed)
            .map_or(String::new(), |f| format!(" @ {}", crate::geometry::units::feed(f, unit)));
        // The generator's substitutions ride the same line (M8.1): the
        // status that shows a clean move count also states what the
        // entry family could not do and where it dived instead.
        let notes = if self.notes.is_empty() {
            String::new()
        } else {
            format!(" - {}", self.notes.join(" - "))
        };
        format!(
            "generated {name}: {n} moves ({p} plunge(s){feed}, {} level(s), {a} arc(s)), {warnings_text}{notes}",
            levels.len()
        )
    }
}
