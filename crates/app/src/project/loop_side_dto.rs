//! The file mirror of a 2D Adaptive's loop sides and stock contour. Both
//! keys are absent at their default, so a file without them keeps its
//! bytes and its version; a file with one says v98.
//! Provenance: our own file format (`project/mod.rs`); the names are ours.

use super::*;

use super::area::{geo_sel_dto, geo_sel_of};
use crate::operation::{AdaptiveLoops, LoopSide, LoopSideRow, StockContour};

/// v98, conditional: a 2D Adaptive states the machined side of a picked
/// loop (`loop_sides`) or a stock contour (`stock_contour`). Older readers
/// ignore the keys and would clear the inside of a loop that the user set
/// to Outside, so they must refuse the file by its version. Files without
/// the keys keep the version they had. A v98 file has the current
/// PROJECT_VERSION shape plus the keys, and may also hold the records of
/// each earlier conditional step (`apply.rs`).
pub const LOOP_SIDE_PROJECT_VERSION: u32 = 98;
const _: () = assert!(
    LOOP_SIDE_PROJECT_VERSION > WCS_FROM_PIVOT_PROJECT_VERSION,
    "the loop side step must stand above every other conditional step"
);
// v98 is not the next ladder number. If PROJECT_VERSION moves, a v98 file
// (the v88 shape plus the keys) would read as the new version and skip its
// migrations. Stop the build so that a person maps v98 again.
const _: () = assert!(
    PROJECT_VERSION == 88,
    "v98 reads as the v88 shape: map the loop side step again when PROJECT_VERSION moves"
);

#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum LoopSideDto {
    Inside,
    Outside,
}

#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct LoopSideRowDto {
    pub pick: GeoSelDto,
    pub side: LoopSideDto,
}

/// One declared stock outline. A word now; a shape with data (an area, a
/// chain with its side) is a tagged object beside it.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum StockContourDto {
    StockOutline,
}

pub(super) fn loop_sides_dto(l: &AdaptiveLoops) -> Vec<LoopSideRowDto> {
    l.sides
        .iter()
        .map(|r| LoopSideRowDto {
            pick: geo_sel_dto(&r.pick),
            side: match r.side {
                LoopSide::Inside => LoopSideDto::Inside,
                LoopSide::Outside => LoopSideDto::Outside,
            },
        })
        .collect()
}

pub(super) fn stock_contour_dto(l: &AdaptiveLoops) -> Vec<StockContourDto> {
    l.stock_contour
        .iter()
        .map(|c| match c {
            StockContour::StockOutline => StockContourDto::StockOutline,
        })
        .collect()
}

pub(super) fn loops_of(sides: &[LoopSideRowDto], stock_contour: &[StockContourDto]) -> AdaptiveLoops {
    AdaptiveLoops {
        sides: sides
            .iter()
            .map(|r| LoopSideRow {
                pick: geo_sel_of(&r.pick),
                side: match r.side {
                    LoopSideDto::Inside => LoopSide::Inside,
                    LoopSideDto::Outside => LoopSide::Outside,
                },
            })
            .collect(),
        stock_contour: stock_contour
            .iter()
            .map(|c| match c {
                StockContourDto::StockOutline => StockContour::StockOutline,
            })
            .collect(),
    }
}

/// Some 2D Adaptive of the document states a loop side or a stock contour.
pub(super) fn holds_loop_sides(entities: &[EntityDto]) -> bool {
    entities.iter().filter_map(|entity| entity.operation.as_ref()).any(|op| {
        matches!(&op.params, ParamsDto::Adaptive2D { loop_sides, stock_contour, .. }
            if !loop_sides.is_empty() || !stock_contour.is_empty())
    })
}
