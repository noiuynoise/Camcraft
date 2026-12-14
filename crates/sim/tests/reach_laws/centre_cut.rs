//! Law (d5), V2: an axial feed plunge into standing stock by a tool that
//! states it is not centre-cutting convicts everywhere, not only in the
//! thin-stock zone, and holds the post. A centre-cutting tool, a context
//! that does not state the tool, a column an earlier cut cleared and a
//! ramped descent stay clean.
//!
//! Provenance: our own fixture; no vendor material.
//!
//! Gate map: covers camcraft_sim::verify (centre_cut, engine, types).

use camcraft_sim::cl::{Move, MoveKind, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::Point3;
use camcraft_sim::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

fn rect(h: f64) -> Region {
    let l = Loop::new(vec![Point2::new(-h, -h), Point2::new(h, -h), Point2::new(h, h), Point2::new(-h, h)]);
    match l.and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("rect: {e:?}"),
    }
}

fn at(kind: MoveKind, a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move {
        rotary: None,
        kind,
        from: Point3::new(a.0, a.1, a.2),
        to: Point3::new(b.0, b.1, b.2),
        feed: if kind == MoveKind::Rapid { None } else { Some(300.0) },
        arc: None,
        axis: None,
    }
}

/// The CenterCutPlunge findings of `moves` over a 30 x 30 block topped at
/// Z 26, a flat D10 tool, with the tool's centre-cutting state `cc`.
fn judged(moves: Vec<Move>, cc: Option<bool>) -> Vec<Warning> {
    let p = Toolpath { roles: Vec::new(), moves, cycles: Vec::new(), notes: Vec::new(), comps: Vec::new(), threads: Vec::new(), probes: Vec::new(), breaks: Vec::new(), plasma: None };
    let (region, stock) = (rect(40.0), rect(15.0));
    let tool = ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 30.0, shank_radius: 5.0, shank_len: 20.0, holder_radius: 5.0, holder_len: 1.0 };
    let cx = VerifyContext {
        region: &region,
        stock: Some(&stock),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 26.0,
        clearance_z: 46.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        center_cutting: cc,
        ..Default::default()
    };
    verify(&p, &cx).into_iter().filter(|w| matches!(w, Warning::CenterCutPlunge { .. })).collect()
}

fn plunge() -> Vec<Move> {
    vec![
        at(MoveKind::Rapid, (0.0, 0.0, 46.0), (0.0, 0.0, 28.0)),
        at(MoveKind::Plunge, (0.0, 0.0, 28.0), (0.0, 0.0, 20.0)),
    ]
}

#[test]
fn a_non_centre_cutting_plunge_into_untouched_stock_holds_the_post() {
    let w = judged(plunge(), Some(false));
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(matches!(w[0], Warning::CenterCutPlunge { at: 1 }));
    assert!(w[0].blocks_post());
}

#[test]
fn a_centre_cutting_plunge_is_clean() {
    assert!(judged(plunge(), Some(true)).is_empty());
}

#[test]
fn an_unstated_tool_stands_the_law_down() {
    assert!(judged(plunge(), None).is_empty());
}

#[test]
fn a_plunge_into_a_column_an_earlier_cut_cleared_is_clean() {
    let moves = vec![
        at(MoveKind::Rapid, (-25.0, 0.0, 46.0), (-25.0, 0.0, 20.0)),
        at(MoveKind::Feed, (-25.0, 0.0, 20.0), (25.0, 0.0, 20.0)),
        at(MoveKind::Rapid, (25.0, 0.0, 20.0), (25.0, 0.0, 46.0)),
        at(MoveKind::Rapid, (25.0, 0.0, 46.0), (0.0, 0.0, 46.0)),
        at(MoveKind::Rapid, (0.0, 0.0, 46.0), (0.0, 0.0, 25.0)),
        at(MoveKind::Plunge, (0.0, 0.0, 25.0), (0.0, 0.0, 20.0)),
    ];
    assert!(judged(moves, Some(false)).is_empty());
}

#[test]
fn a_ramped_descent_is_not_this_laws() {
    let moves = vec![
        at(MoveKind::Rapid, (-8.0, 0.0, 46.0), (-8.0, 0.0, 28.0)),
        at(MoveKind::Feed, (-8.0, 0.0, 28.0), (8.0, 0.0, 20.0)),
    ];
    assert!(judged(moves, Some(false)).is_empty());
}

/// A stem straight down at `x`, then a vertical arc of radius 1 posted as
/// short sloped lines, level at Z 10 and running to -X (decision DD6).
fn stem_and_arc(x: f64) -> Vec<Move> {
    let p = |k: usize| {
        let a = std::f64::consts::FRAC_PI_2 * k as f64 / 12.0;
        (x + a.cos(), 0.0, 11.0 - a.sin())
    };
    std::iter::once(at(MoveKind::Feed, (x + 1.0, 0.0, 30.0), p(0))).chain((0..12).map(|k| at(MoveKind::Feed, p(k), p(k + 1)))).collect()
}

/// In the air neither the stem nor the arc is a plunge into solid; over the
/// block the stem is one, and the sloped lines are not named as plunges.
#[test]
fn a_vertical_arc_is_a_plunge_only_where_its_stem_meets_stock() {
    assert!(judged(stem_and_arc(25.0), Some(false)).is_empty());
    let w = judged(stem_and_arc(0.0), Some(false));
    assert!(matches!(w[..], [Warning::CenterCutPlunge { at: 0 }]), "{w:?}");
}

/// A descent from `(0, 0, 28)` to Z 20 that travels `run` mm on the way, in
/// `n` equal lines.
fn sloped(run: f64, n: usize) -> Vec<Move> {
    let p = |k: usize| (run * k as f64 / n as f64, 0.0, 28.0 - 8.0 * k as f64 / n as f64);
    (0..n).map(|k| at(MoveKind::Feed, p(k), p(k + 1))).collect()
}

/// A hair off vertical is still a plunge, in one line or in a thousand, each
/// under the graze; at a ramp's slope it is none.
#[test]
fn a_steep_descent_into_solid_is_a_plunge_whatever_its_lines() {
    for (run, n) in [(1e-4, 1), (0.5, 1), (2.0, 1000), (7.0, 40)] {
        let w = judged(sloped(run, n), Some(false));
        assert!(w.len() == 1 && w[0].blocks_post(), "{run} mm in {n}: {w:?}");
        assert!(judged(sloped(run, n), Some(true)).is_empty(), "a centre-cutting tool may");
    }
    for (run, n) in [(9.0, 1), (9.0, 40), (30.0, 40)] {
        assert!(judged(sloped(run, n), Some(false)).is_empty(), "{run} mm in {n}");
    }
}

/// The default helix, one turn for each helix diameter of drop, is a ramp.
#[test]
fn a_helix_at_the_default_pitch_is_no_plunge() {
    let mut z = 28.0;
    let moves = (0..8)
        .map(|k| {
            let x = if k % 2 == 0 { 1.0 } else { -1.0 };
            let mut m = at(MoveKind::Feed, (x, 0.0, z), (-x, 0.0, z - 1.0));
            m.arc = Some(camcraft_sim::cl::ArcMove { center: Point2::new(0.0, 0.0), ccw: true, plane: camcraft_sim::cl::ArcPlane::Xy });
            z -= 1.0;
            m
        })
        .collect();
    assert!(judged(moves, Some(false)).is_empty());
}
