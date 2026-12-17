//! The pieces of an area that a 2D Adaptive zone plan from the air leaves
//! uncut (#6102): each connected piece on the stock that no cutter
//! position of the plan reaches (a through hole narrower than the tool,
//! a closed piece with no open edge) is named in a note, and read back
//! from the notes for the operation's warning (`Warning::AreaLeftUncut`).
//! Provenance: our own design (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::geo2d::{GeoError, Point2, Region};

use super::face::GenError;
use super::pocket::PocketParams;

/// The words, after the planner's name, of the note of each piece of the
/// area a zone plan leaves uncut.
pub const LEFT_UNCUT: &str = "left uncut - the zone plan has no legal cutter position that reaches the piece at";

/// The words after the piece's figures: what the check proved.
const INCOMPLETE: &str = "no legal cutter position of the zone plan reaches it, so the operation is incomplete there";

/// The least overlap (mm2) of a piece with the cutter's reach that reads
/// as a cut.
const TOUCH_AREA: f64 = 1e-6;

/// One piece a zone plan left uncut, as its note names it (mm): the
/// centre of its bounds, the floor level, its width (twice its largest
/// inscribed radius; `None` where it could not be measured), the tool's
/// diameter and the stock left on each wall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeftPiece {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub width: Option<f64>,
    pub tool: f64,
    pub leave: f64,
}

impl LeftPiece {
    /// The note of this piece, after the planner's name.
    fn note(&self) -> String {
        let width = self.width.map_or_else(|| "of a width not measured".to_owned(), |w| format!("{w:.3} mm wide"));
        let needs = self.tool + 2.0 * self.leave;
        let why = match self.width {
            Some(w) if w >= needs => "wide enough for the tool, but has no open edge the plan reaches".to_owned(),
            _ if self.leave > 0.0 => format!("narrower than the {needs:.3} mm the tool needs with {:.3} mm left on each wall", self.leave),
            _ => "narrower than the tool".to_owned(),
        };
        format!(
            "{LEFT_UNCUT} ({:.3}, {:.3}) at Z{:.3}: it is {width}, the tool is {:.3} mm, {:.3} mm left on each wall: {why}; {INCOMPLETE}",
            self.x, self.y, self.z, self.tool, self.leave
        )
    }

    /// The piece a note names, where it is such a note.
    fn read(note: &str) -> Option<LeftPiece> {
        let (_, rest) = note.split_once(LEFT_UNCUT)?;
        let rest = rest.strip_prefix(" (")?;
        let (x, rest) = rest.split_once(", ")?;
        let (y, rest) = rest.split_once(") at Z")?;
        let (z, rest) = rest.split_once(": it is ")?;
        let (w, rest) = rest.split_once(", the tool is ")?;
        let width = match w.strip_suffix(" mm wide") {
            Some(w) => Some(w.parse().ok()?),
            None => None,
        };
        let (tool, rest) = rest.split_once(" mm, ")?;
        let (leave, _) = rest.split_once(" mm left on each wall")?;
        Some(LeftPiece { x: x.parse().ok()?, y: y.parse().ok()?, z: z.parse().ok()?, width, tool: tool.parse().ok()?, leave: leave.parse().ok()? })
    }
}

/// The connected pieces of `reg`, each outer loop with its holes. A
/// boolean's output loop may touch itself at a vertex (a sliver pinched
/// off a tessellated wall); `zones::pieces` reads such a loop by its
/// even-odd fill, where `Region::new` would refuse it as crossing itself.
fn pieces(reg: &Region, what: &str) -> Result<Vec<Region>, GenError> {
    super::adaptive::zones::pieces(reg).map_err(|e| GenError::Invalid(format!("measuring {what}: {e}")))
}

/// The notes of each connected piece of `region` on `stock` that no
/// cutter position of the zone plan's legal centres `open` touches.
/// Corner residue of a piece that is cut is not a piece left: only a
/// piece the cutter's disc never reaches is named.
pub(super) fn left_uncut(region: &Region, stock: &Region, open: &Region, p: &PocketParams) -> Result<Vec<String>, GenError> {
    let geo = |e: GeoError| GenError::Invalid(format!("measuring the pieces left uncut: {e}"));
    let reach = open.offset(0.5 * p.tool_diameter).map_err(geo)?;
    let mut said = Vec::new();
    for piece in pieces(&region.intersect(stock).map_err(geo)?, "the pieces left uncut")? {
        if piece.intersect(&reach).map_err(geo)?.area().abs() > TOUCH_AREA {
            continue;
        }
        let Some((lo, hi)) = piece.bounds() else { continue };
        let c = Point2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y));
        let half = 0.5 * (hi.x - lo.x).max(hi.y - lo.y);
        let width = super::pocket_seat::widest_piece(&piece, half + 1.0);
        let left = LeftPiece { x: c.x, y: c.y, z: p.bottom_z, width, tool: p.tool_diameter, leave: p.stock_to_leave.max(0.0) };
        said.push(left.note());
    }
    Ok(said)
}

/// The least of what a cut piece keeps that is said: this area (mm2), or
/// this share of the stock to remove.
const CORNER_AREA: f64 = 1.0;
const CORNER_SHARE: f64 = 0.001;
/// The film (mm) the plan's offset margin leaves on a wall: no stock left.
const FILM: f64 = 0.02;

/// The words, after the planner's name, of the note of what a zone plan
/// keeps in the pieces it cuts.
pub(super) const CORNERS_LEFT: &str = "left in inside corners";

/// The note of the stock the plan's `walks` leave in the pieces of
/// `region` on `stock` that its legal centres `open` reach: the inside
/// corners the tool's radius (or its load) keeps it out of. `None` where
/// that is under the floor. The stock to leave is not counted.
pub(super) fn corners_left(region: &Region, stock: &Region, open: &Region, walks: &[Vec<Point2>], p: &PocketParams) -> Result<Option<String>, GenError> {
    let geo = |e: GeoError| GenError::Invalid(format!("measuring the corners left: {e}"));
    let r = 0.5 * p.tool_diameter;
    let walls = stock.difference(region).and_then(|k| k.offset(p.stock_to_leave.max(0.0) + FILM)).map_err(geo)?;
    let want = region.intersect(stock).and_then(|w| w.difference(&walls)).map_err(geo)?;
    let (reach, swept) = (open.offset(r).map_err(geo)?, Region::sweep(walks, r + FILM).map_err(geo)?);
    let (mut total, mut places, mut most) = (0.0, 0usize, (0.0, Point2::default()));
    for piece in pieces(&want, "the corners left")? {
        if piece.intersect(&reach).map_err(geo)?.area().abs() <= TOUCH_AREA {
            continue;
        }
        for left in pieces(&piece.difference(&swept).map_err(geo)?, "the corners left")? {
            let (a, Some((lo, hi))) = (left.area().abs(), left.bounds()) else { continue };
            total += a;
            places += usize::from(a >= CORNER_AREA);
            if a > most.0 {
                most = (a, Point2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y)));
            }
        }
    }
    Ok((total > CORNER_AREA || total > CORNER_SHARE * want.area().abs()).then(|| {
        format!(
            "{CORNERS_LEFT} - {total:.2} mm2 of stock stands where the {:.3} mm tool's radius or its load does not let it cut ({places} places over {CORNER_AREA:.0} mm2), the most, {:.2} mm2, at ({:.3}, {:.3})",
            p.tool_diameter, most.0, most.1.x, most.1.y
        )
    }))
}

/// The pieces the notes say a zone plan left uncut (the op raises one
/// warning for each, not only the notes).
#[must_use]
pub fn left_uncut_pieces(notes: &[String]) -> Vec<LeftPiece> {
    notes.iter().filter_map(|n| LeftPiece::read(n)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_note_reads_back_as_its_piece() {
        for piece in [
            LeftPiece { x: 20.0, y: 25.4, z: 0.0, width: Some(5.105), tool: 10.0, leave: 0.0 },
            LeftPiece { x: -1.5, y: 3.25, z: -12.5, width: Some(4.76), tool: 10.0, leave: 0.5 },
            LeftPiece { x: 1.0, y: 2.0, z: 3.0, width: None, tool: 6.0, leave: 0.0 },
            LeftPiece { x: 1.0, y: 2.0, z: 3.0, width: Some(30.0), tool: 6.0, leave: 0.0 },
        ] {
            let note = format!("adaptive: {}", piece.note());
            assert_eq!(left_uncut_pieces(std::slice::from_ref(&note)), vec![piece], "{note}");
            assert!(note.contains("no legal cutter position of the zone plan reaches it, so the operation is incomplete there"), "{note}");
        }
        assert!(left_uncut_pieces(&["adaptive: something else".to_owned()]).is_empty());
    }
}
