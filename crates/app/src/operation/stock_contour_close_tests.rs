//! Closing a picked open chain along its end tangents to the stock outline.
//! Provenance: our own fixtures (a square stock, hand-computed areas).

use super::*;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]).expect("loop")
}

fn stock() -> Region {
    Region::new(vec![square(0.0, 0.0, 10.0, 10.0)]).expect("stock")
}

fn area(chain: &[Point2], side: StockSide) -> f64 {
    close("chain", chain, side, &stock()).expect("closes").area()
}

fn why(chain: &[Point2], stock: &Region) -> String {
    match close("chain", chain, StockSide::Left, stock) {
        Err(GenError::Invalid(m)) => m,
        other => panic!("expected a refusal, got {other:?}"),
    }
}

#[test]
fn a_straight_chain_splits_the_stock_and_the_side_picks_the_half() {
    let up = [p(5.0, 2.0), p(5.0, 8.0)];
    assert!((area(&up, StockSide::Left) - 50.0).abs() < 1e-9);
    assert!((area(&up, StockSide::Right) - 50.0).abs() < 1e-9);
    let left = close("c", &up, StockSide::Left, &stock()).expect("closes");
    assert!(left.contains(p(2.0, 5.0)) && !left.contains(p(8.0, 5.0)), "left of an upward chain is the low-x half");
    let right = close("c", &up, StockSide::Right, &stock()).expect("closes");
    assert!(right.contains(p(8.0, 5.0)) && !right.contains(p(2.0, 5.0)));
    // The other way round, the sides swap.
    let down = [p(5.0, 8.0), p(5.0, 2.0)];
    assert!(close("c", &down, StockSide::Left, &stock()).expect("closes").contains(p(8.0, 5.0)));
}

#[test]
fn a_bent_chain_runs_on_along_each_end_tangent() {
    let bent = [p(2.0, 5.0), p(5.0, 5.0), p(5.0, 8.0)];
    assert!((area(&bent, StockSide::Left) - 25.0).abs() < 1e-9, "the upper left quarter");
    assert!((area(&bent, StockSide::Right) - 75.0).abs() < 1e-9);
}

#[test]
fn an_end_on_the_outline_closes_without_a_stub() {
    let across = [p(0.0, 4.0), p(10.0, 4.0)];
    assert!((area(&across, StockSide::Left) - 60.0).abs() < 1e-9);
}

#[test]
fn a_chain_that_cannot_reach_the_stock_is_refused_by_name() {
    let out = [p(20.0, 5.0), p(25.0, 5.0)];
    assert!(why(&out, &stock()).contains("never meets the stock outline"));
}

#[test]
fn ends_on_two_outlines_are_refused() {
    let holed = Region::new(vec![square(0.0, 0.0, 20.0, 20.0), square(8.0, 8.0, 12.0, 12.0)]).expect("stock");
    assert!(why(&[p(3.0, 10.0), p(7.0, 10.0)], &holed).contains("different outlines"));
}

#[test]
fn a_chain_that_crosses_itself_is_refused() {
    let knot = [p(2.0, 2.0), p(8.0, 2.0), p(8.0, 6.0), p(5.0, 6.0), p(5.0, 0.5)];
    assert!(why(&knot, &stock()).contains("crosses itself"));
}

#[test]
fn degenerate_chains_are_refused() {
    assert!(why(&[p(5.0, 5.0)], &stock()).contains("no direction"));
    assert!(why(&[p(5.0, 5.0), p(5.0, 5.0)], &stock()).contains("no direction"));
    assert!(why(&[p(5.0, 5.0), p(f64::NAN, 1.0)], &stock()).contains("not a number"));
}

#[test]
fn runs_that_meet_end_to_end_join_into_one_chain() {
    let joined = join("c", vec![vec![p(0.0, 0.0), p(1.0, 0.0)], vec![p(2.0, 1.0), p(1.0, 0.0)], vec![p(2.0, 1.0), p(3.0, 1.0)]]).expect("joins");
    assert_eq!(joined, vec![p(0.0, 0.0), p(1.0, 0.0), p(2.0, 1.0), p(3.0, 1.0)]);
    assert!(join("c", vec![vec![p(0.0, 0.0), p(1.0, 0.0)], vec![p(5.0, 5.0), p(6.0, 5.0)]]).is_err());
}
