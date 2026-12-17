//! The area law of a 2D Adaptive whose loops have mixed sides, on plain
//! regions: the innermost loop round a point says if the point is cleared.
//! Loops are laid down from the largest to the smallest over the stock
//! contour - an Inside loop clears what it encloses, an Outside loop keeps
//! it - so an island loop inside a pocket loop, and a bore inside a part
//! outline, read the same way. A contradiction is refused by name.
//!
//! Provenance: our own design (`docs/decisions/adaptive-loop-side.md`); the
//! painter's order over nested polygons is computational geometry textbook
//! material. No vendor material consulted.

use crate::geo2d::{Point2, Region};
use crate::machining2d::GenError;

use super::LoopSide;

/// Shared area at or below this (mm^2) is a touch, not an overlap.
pub(super) const TOUCH_AREA: f64 = 1e-4;
/// Relative slack when a shared area equals the smaller loop's area.
const NEST_AREA_REL: f64 = 1e-6;

/// One picked boundary as the area it encloses.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Piece {
    pub(super) label: String,
    pub(super) side: LoopSide,
    pub(super) area: Region,
    /// The drawing this loop is from. A drawing has no part under it, so a
    /// loop directly inside another is an island there; on a model the
    /// part itself says what stands.
    pub(super) drawing: Option<String>,
    /// The height of the picks that make this loop (their highest Z, in
    /// the setup), where the viewport stands its side arrows; `None` where
    /// it is not read (a drawing's loops stand on the region plane).
    pub(super) z: Option<f64>,
}

/// What the loops clear, before the part standing in it is taken out.
#[derive(Debug)]
pub(super) struct Painted {
    /// From the Outside loops out to the stock contour; `None` where each
    /// Outside loop stands inside an Inside loop, so no stock is read.
    pub(super) around: Option<Region>,
    /// Inside the Inside loops; empty with none.
    pub(super) enclosed: Region,
    /// Does each piece, in pick order, clear what it encloses?
    pub(super) clears: Vec<bool>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Meet {
    Apart,
    Same,
    /// The smaller loop lies in the larger one.
    Within,
    Across,
}

fn meet(big: &Piece, small: &Piece) -> Result<Meet, GenError> {
    let boxes = |a: &Piece, b: &Piece| -> Option<bool> {
        let (a, b): ((Point2, Point2), (Point2, Point2)) = (a.area.bounds()?, b.area.bounds()?);
        Some(a.0.x <= b.1.x && b.0.x <= a.1.x && a.0.y <= b.1.y && b.0.y <= a.1.y)
    };
    if boxes(big, small) != Some(true) {
        return Ok(Meet::Apart);
    }
    let shared = big.area.intersect(&small.area)?.area();
    if shared <= TOUCH_AREA {
        return Ok(Meet::Apart);
    }
    let (b, s) = (big.area.area(), small.area.area());
    let slack = TOUCH_AREA + NEST_AREA_REL * s;
    Ok(if s - shared > slack {
        Meet::Across
    } else if b - s <= slack {
        Meet::Same
    } else {
        Meet::Within
    })
}

fn refuse(why: String) -> GenError {
    GenError::Invalid(format!("the sides of the picked loops contradict each other: {why}"))
}

/// Lay the loops down. `stock` is asked only when some Outside loop has no
/// Inside loop round it.
pub(super) fn paint(pieces: &[Piece], stock: impl Fn() -> Result<Region, GenError>) -> Result<Painted, GenError> {
    // Largest first; equal areas keep the pick order.
    let mut order: Vec<usize> = (0..pieces.len()).collect();
    order.sort_by(|&a, &b| pieces[b].area.area().total_cmp(&pieces[a].area.area()).then(a.cmp(&b)));
    // Per laid loop: does it clear?
    let mut laid: Vec<(&Piece, bool)> = Vec::with_capacity(order.len());
    let mut open_outside = false;
    let mut lone_drawing: Option<&Piece> = None;
    for p in order.iter().map(|&i| &pieces[i]) {
        let mut parent: Option<(&Piece, bool)> = None;
        for &(q, clears) in &laid {
            match meet(q, p)? {
                Meet::Apart => {}
                Meet::Same if q.side == p.side => {}
                Meet::Same => {
                    return Err(refuse(format!(
                        "{} and {} are the same loop, one set to Inside and one to Outside - keep one of them",
                        q.label, p.label
                    )));
                }
                Meet::Within => parent = Some((q, clears)),
                Meet::Across if q.side == p.side && p.drawing.is_none() => {}
                Meet::Across => {
                    return Err(refuse(format!(
                        "{} ({}) and {} ({}) cross each other - pick loops that are separate or nested",
                        q.label,
                        q.side.word(),
                        p.label,
                        p.side.word()
                    )));
                }
            }
        }
        let clears = match p.side {
            LoopSide::Outside => {
                match parent {
                    Some((q, false)) => {
                        return Err(refuse(format!(
                            "{} is set to Outside, but it lies inside {}, which keeps all that it encloses - set one of them to Inside, or take it out of the picks",
                            p.label, q.label
                        )));
                    }
                    Some((_, true)) => {}
                    None => open_outside = true,
                }
                false
            }
            LoopSide::Inside => match parent {
                // A drawn loop directly inside a cleared one is its island.
                Some((q, true)) if p.drawing.is_some() && q.side == LoopSide::Inside && q.drawing == p.drawing => false,
                Some(_) => true,
                None => {
                    if p.drawing.is_some() {
                        lone_drawing = Some(p);
                    }
                    true
                }
            },
        };
        laid.push((p, clears));
    }
    if open_outside && let Some(p) = lone_drawing {
        return Err(refuse(format!(
            "{} is set to Inside and no Outside loop is round it, so the stock is cleared on both sides of it - take it out of the picks, or set it to Outside to keep what it encloses",
            p.label
        )));
    }
    let mut around = open_outside.then(stock).transpose()?;
    let mut enclosed = Region::empty();
    let mut fills = vec![false; pieces.len()];
    for (&i, &(_, clears)) in order.iter().zip(&laid) {
        fills[i] = clears;
    }
    for (p, clears) in laid {
        if clears {
            enclosed = enclosed.union(&p.area)?;
        } else {
            enclosed = enclosed.difference(&p.area)?;
            around = around.map(|a| a.difference(&p.area)).transpose()?;
        }
    }
    Ok(Painted { around, enclosed, clears: fills })
}

#[cfg(test)]
mod law {
    use super::*;
    use crate::geo2d::Loop;

    fn square(x: f64, h: f64) -> Region {
        let p = |a: f64, b: f64| Point2::new(x + a, b);
        Region::new(vec![Loop::new(vec![p(-h, -h), p(h, -h), p(h, h), p(-h, h)]).expect("loop")]).expect("region")
    }

    fn piece(label: &str, side: LoopSide, x: f64, h: f64) -> Piece {
        Piece { label: label.into(), side, area: square(x, h), drawing: None, z: None }
    }

    fn drawn(label: &str, side: LoopSide, x: f64, h: f64) -> Piece {
        Piece { drawing: Some("d".into()), ..piece(label, side, x, h) }
    }

    fn stock() -> Result<Region, GenError> {
        Ok(square(0.0, 30.0))
    }

    fn why(pieces: &[Piece]) -> String {
        paint(pieces, stock).expect_err("a contradiction").to_string()
    }

    use LoopSide::{Inside, Outside};

    #[test]
    fn an_outside_loop_clears_from_it_to_the_stock() {
        let r = paint(&[piece("a", Outside, 0.0, 10.0)], stock).expect("paint");
        assert!((r.around.expect("stock").area() - (3600.0 - 400.0)).abs() < 1e-6);
        assert!(r.enclosed.is_empty());
    }

    #[test]
    fn a_ring_clears_its_bore_and_its_outside_in_any_pick_order() {
        let (bore, rim) = (piece("bore", Inside, 0.0, 5.0), piece("rim", Outside, 0.0, 10.0));
        for pieces in [[bore.clone(), rim.clone()], [rim, bore]] {
            let r = paint(&pieces, stock).expect("paint");
            assert!((r.around.expect("stock").area() - 3200.0).abs() < 1e-6);
            assert!((r.enclosed.area() - 100.0).abs() < 1e-6);
        }
    }

    #[test]
    fn an_outside_loop_in_an_inside_loop_is_an_island_and_reads_no_stock() {
        let none = || Err(GenError::Invalid("the stock was read".into()));
        let r = paint(&[piece("boss", Outside, 0.0, 5.0), piece("pocket", Inside, 0.0, 10.0)], none).expect("paint");
        assert!(r.around.is_none());
        assert!((r.enclosed.area() - 300.0).abs() < 1e-6);
    }

    #[test]
    fn a_drawing_keeps_its_nesting_parity() {
        let set = [drawn("a", Outside, 0.0, 20.0), drawn("b", Inside, 0.0, 15.0), drawn("c", Inside, 0.0, 10.0), drawn("d", Inside, 0.0, 5.0)];
        let r = paint(&set, stock).expect("paint");
        assert!((r.enclosed.area() - (900.0 - 400.0 + 100.0)).abs() < 1e-6);
        // On a model the part says what stands, so nothing is an island.
        let set = set.map(|p| Piece { drawing: None, ..p });
        assert!((paint(&set, stock).expect("paint").enclosed.area() - 900.0).abs() < 1e-6);
    }

    #[test]
    fn contradictions_are_refused_by_name() {
        assert!(why(&[piece("a", Outside, 0.0, 5.0), piece("b", Inside, 0.0, 5.0)]).contains("the same loop"));
        assert!(why(&[piece("a", Outside, 0.0, 5.0), piece("b", Inside, 5.0, 5.0)]).contains("cross each other"));
        let nested = why(&[piece("a", Outside, 0.0, 5.0), piece("b", Outside, 0.0, 10.0)]);
        assert!(nested.contains("a is set to Outside, but it lies inside b"), "{nested}");
        assert!(why(&[drawn("a", Outside, -15.0, 5.0), drawn("b", Inside, 15.0, 5.0)]).contains("both sides"));
        // Two keeps that cross are one larger keep, and a loop picked
        // two times on one side is one loop.
        assert!(paint(&[piece("a", Outside, 0.0, 5.0), piece("b", Outside, 5.0, 5.0)], stock).is_ok());
        assert!(paint(&[piece("a", Outside, 0.0, 5.0), piece("b", Outside, 0.0, 5.0)], stock).is_ok());
    }
}
