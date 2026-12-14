//! Pins of "Pass starts at" Auto on the margin round a part narrower than
//! the tool, and on the user case of #6102 (the ring round an island). Ours.

use super::*;


/// The margin round a part (#6102): a 95.25 x 63.5 stock about a
/// 88.9 x 50.8 part, so a ring 3.175 mm wide in X and 6.35 mm in Y, open
/// to the air on all four sides, and a 4 mm through hole in the part (a
/// closed piece of the area the tool cannot enter). Every piece of it
/// inside the stock is narrower than the 10 mm tool.
fn margin() -> (Region, Region, Region) {
    let stock = rect(-3.175, -6.35, 92.075, 57.15);
    let part = rect(0.0, 0.0, 88.9, 50.8);
    let hole = rect(40.0, 20.0, 44.0, 24.0);
    let Ok(area) = stock.difference(&part).and_then(|a| a.union(&hole)) else { panic!("area") };
    (area, stock, part)
}

/// The margin planned under `start` (the outline as `generate` hands it:
/// `side.stock` under Outside, `air_stock` under Auto), at Z0 from a top
/// at Z10, by 5 mm.
fn margin_plan(start: PassStart, p: &PocketParams) -> Result<WithAir, GenError> {
    let (area, stock, _) = margin();
    let (side, air) = match start {
        PassStart::Auto => (side(PassStart::Auto), Some(&stock)),
        _ => (StartSide { start, stock: Some(stock.clone()), around_part: false }, None),
    };
    adaptive_op_spiral(&area, p, &[], &CornerRelief::default(), &side, air)
}

/// Pins 1 and 2: the margin, narrower than the tool inside the stock, is
/// planned from the air under Outside and under Auto, with no stock and
/// with 0.5 mm to leave: every cutting move keeps r + leave off the part
/// (measured on the part's own polygon, not on the planner's areas), and
/// the plan is flagged as from the air for the verdicts.
#[test]
fn the_margin_round_a_part_narrower_than_the_tool_is_planned_from_the_air() {
    let (_, _, part) = margin();
    for (start, leave) in [(PassStart::Outside, 0.0), (PassStart::Auto, 0.0), (PassStart::Outside, 0.5), (PassStart::Auto, 0.5)] {
        let p = PocketParams { stock_to_leave: leave, ..params() };
        let (t, air) = match margin_plan(start, &p) {
            Ok(planned) => planned,
            Err(e) => panic!("{start:?} at {leave}: {e}"),
        };
        assert!(air, "{start:?} at {leave}: a zone plan from the air, notes {:?}", t.notes);
        assert!(t.moves.iter().any(|m| m.kind != crate::cl::MoveKind::Rapid && m.to.z < p.top_z), "{start:?} at {leave}: no cut");
        let (d, at) = clearance(&t, &part, p.top_z);
        assert!(d >= 0.5 * p.tool_diameter + p.stock_to_leave - OFFSET_CHORD, "{start:?} at {leave}: move {at} stands {d:.6} mm off the part");
        if start == PassStart::Auto {
            assert!(t.notes.first().is_some_and(|n| n.contains(AUTO_FROM_AIR)), "{:?}", t.notes);
            assert!(t.notes.iter().any(|n| n.starts_with(AUTO_AIR_SEEDED)), "{:?}", t.notes);
        } else {
            assert!(t.notes.iter().any(|n| n.starts_with(AIR_SEEDED)), "{:?}", t.notes);
        }
    }
}

/// Pin 3: a closed pocket narrower than the tool (8 mm in a 70 mm stock)
/// is still refused, under Auto, Outside and Inside, by a message that
/// names the level and the widest piece against the tool.
#[test]
fn a_closed_pocket_narrower_than_the_tool_is_refused_with_its_width() {
    let (stock, area) = (stock(), rect(-4.0, -4.0, 4.0, 4.0));
    let outside = StartSide { start: PassStart::Outside, stock: Some(stock.clone()), around_part: false };
    for (s, air) in [(side(PassStart::Auto), Some(&stock)), (outside, None), (side(PassStart::Inside), Some(&stock))] {
        let e = match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &s, air) {
            Ok((t, _)) => panic!("{s:?}: planned {} moves", t.moves.len()),
            Err(e) => e.to_string(),
        };
        assert!(e.contains("pocket is narrower than the tool: the widest piece at Z0.000 is 8.000 mm, narrower than the 10.000 mm tool"), "{s:?}: {e}");
    }
    // With stock to leave, the width the tool needs: a 10.5 mm pocket.
    let (wide, p) = (rect(-5.25, -5.25, 5.25, 5.25), PocketParams { stock_to_leave: 0.5, ..params() });
    let e = match adaptive_op_spiral(&wide, &p, &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) {
        Ok((t, _)) => panic!("planned {} moves", t.moves.len()),
        Err(e) => e.to_string(),
    };
    assert!(e.contains("the widest piece at Z0.000 is 10.500 mm, narrower than the 11.000 mm the 10.000 mm tool needs with 0.500 mm left on each wall"), "{e}");
}

/// The refusal of a margin under Inside (no plan from the air) names the
/// widest piece: the 6.35 mm of its Y sides.
#[test]
fn the_margin_under_inside_is_refused_with_its_widest_piece() {
    let e = match margin_plan(PassStart::Inside, &params()) {
        Ok((t, _)) => panic!("planned {} moves", t.moves.len()),
        Err(e) => e.to_string(),
    };
    assert!(e.contains("the widest piece at Z0.000 is 6.350 mm, narrower than the 10.000 mm tool"), "{e}");
}

/// Pin 4: with the air of the margin's plan read
/// (`zone_verify_region`), the part's walls (inside the stock, beside the
/// open edge) stay walls: a cutter 0.1 mm past one is not inside the
/// region the verdicts read, while the air past the stock edge is.
#[test]
fn a_wall_beside_the_open_edge_stays_a_wall_in_the_verified_region() {
    let (area, stock, _) = margin();
    let r = 5.0;
    let Ok(verified) = crate::machining2d::zone_verify_region(area, Some(&stock), true, r, 0.0) else { panic!("verify region") };
    // The cutter's disc must lie in the verified region (law (b) at the
    // gouge tolerance): its centre at least r from its boundary.
    let room = |c: Point2| if verified.contains(c) { crate::machining2d::adaptive::boundary_dist(&verified, c) } else { -1.0 };
    let tol = 0.01;
    // 0.1 mm past the part's walls: -Y side, +Y side, -X end, +X end,
    // each beside the stock edge 3.175 or 6.35 mm away.
    for (what, c) in [
        ("wall y=0", Point2::new(44.0, -r + 0.1)),
        ("wall y=50.8", Point2::new(44.0, 50.8 + r - 0.1)),
        ("wall x=0", Point2::new(-r + 0.1, 25.0)),
        ("wall x=88.9", Point2::new(88.9 + r - 0.1, 25.0)),
    ] {
        assert!(room(c) < r - tol, "{what}: a cutter 0.1 mm past the wall reads clear ({:.4})", room(c));
    }
    // The same cutters a hair outside r of the wall stand clear in the air.
    for (what, c) in [("wall y=0", Point2::new(44.0, -r - 0.01)), ("wall x=0", Point2::new(-r - 0.01, 25.0))] {
        assert!(room(c) >= r - tol, "{what}: a legal cutter reads as a gouge ({:.4})", room(c));
    }
}


/// A round through hole of `d` mm about (`x`, `y`): 64 chords about the
/// circle, so its inscribed circle is the hole's own.
fn circle(x: f64, y: f64, d: f64) -> Region {
    let rc = 0.5 * d / (std::f64::consts::PI / 64.0).cos();
    let pts: Vec<(f64, f64)> = (0..64)
        .map(|k| {
            let a = f64::from(k) * std::f64::consts::TAU / 64.0;
            (x + rc * a.cos(), y + rc * a.sin())
        })
        .collect();
    poly(&pts)
}

/// The three through holes of the user case (#6102), each (x, y, d).
const THROATS: [(f64, f64, f64); 3] = [(20.0, 25.4, 5.105), (40.0, 25.4, 5.105), (60.0, 25.4, 4.76)];

/// The user case (#6102), synthetic: the 88.9 x 50.8 part, its stock
/// grown 3.175 mm in X and 6.35 mm in Y, cut at Z0 (the part's bottom).
/// The area there is the stock less the part's silhouette (the margin
/// ring, open to the air on all four sides) and the part's three through
/// holes as closed pieces, each narrower than the 10 mm tool. The area,
/// the stock, and the material the cutter must keep off (the stock less
/// the area: the part with its throat walls).
fn user_case() -> (Region, Region, Region) {
    let stock = rect(-3.175, -6.35, 92.075, 57.15);
    let Ok(mut area) = stock.difference(&rect(0.0, 0.0, 88.9, 50.8)) else { panic!("ring") };
    for (x, y, d) in THROATS {
        let Ok(a) = area.union(&circle(x, y, d)) else { panic!("throat") };
        area = a;
    }
    let Ok(keep) = stock.difference(&area) else { panic!("part") };
    (area, stock, keep)
}

/// The user case planned under `start`, at `leave`.
fn user_plan(start: PassStart, leave: f64) -> (Toolpath, bool) {
    let (area, stock, _) = user_case();
    let (side, air) = match start {
        PassStart::Auto => (side(PassStart::Auto), Some(&stock)),
        _ => (StartSide { start, stock: Some(stock.clone()), around_part: false }, None),
    };
    let p = PocketParams { stock_to_leave: leave, ..params() };
    match adaptive_op_spiral(&area, &p, &[], &CornerRelief::default(), &side, air) {
        Ok(planned) => planned,
        Err(e) => panic!("{start:?} at {leave}: {e}"),
    }
}

/// The user case (#6102) under Outside and under Auto: the ring is
/// planned from the air, and the three throats, which no cutter position
/// reaches, are each named as left uncut, with the floor level, the
/// throat's width and the tool's; nothing else is named. No cutting move
/// comes nearer than r + leave to the part polygon or a throat wall.
#[test]
fn the_user_case_plans_the_ring_and_names_each_throat_left_uncut() {
    let (_, _, keep) = user_case();
    for (start, leave) in [(PassStart::Outside, 0.0), (PassStart::Auto, 0.0), (PassStart::Outside, 0.5)] {
        let (t, air) = user_plan(start, leave);
        assert!(air, "{start:?} at {leave}: a zone plan from the air, notes {:?}", t.notes);
        assert!(t.moves.iter().any(|m| m.kind != crate::cl::MoveKind::Rapid && m.to.z < params().top_z), "{start:?}: no cut");
        let left = crate::machining2d::left_uncut_pieces(&t.notes);
        assert_eq!(left.len(), 3, "{start:?} at {leave}: {:?}", t.notes);
        assert_eq!(t.notes.iter().filter(|n| n.contains(crate::machining2d::LEFT_UNCUT)).count(), 3, "{:?}", t.notes);
        let narrower = if leave > 0.0 { "narrower than the 11.000 mm the tool needs with 0.500 mm left on each wall" } else { "narrower than the tool" };
        assert!(t.notes.iter().filter(|n| n.contains(crate::machining2d::LEFT_UNCUT)).all(|n| n.contains(narrower) && n.contains("no legal cutter position of the zone plan reaches it, so the operation is incomplete there")), "{:?}", t.notes);
        for ((x, y, d), piece) in THROATS.iter().zip(&left) {
            assert!((piece.x - x).abs() < 1e-3 && (piece.y - y).abs() < 1e-3 && piece.z == 0.0, "{start:?}: {piece:?}");
            let Some(w) = piece.width else { panic!("{piece:?}: no width") };
            assert!((w - d).abs() < 2e-3, "{piece:?}: width against {d}");
            assert!(piece.tool == 10.0 && piece.leave == leave, "{piece:?}");
        }
        let p = PocketParams { stock_to_leave: leave, ..params() };
        let (dist, at) = clearance(&t, &keep, p.top_z);
        assert!(dist >= 0.5 * p.tool_diameter + leave - OFFSET_CHORD, "{start:?} at {leave}: move {at} stands {dist:.6} mm off the part");
    }
}

/// The margin's 4 mm hole (a closed piece no cutter reaches) is named
/// once; an area whose every piece is cut (the open fixtures) names none.
#[test]
fn only_a_piece_no_cutter_reaches_is_named_left_uncut() {
    let Ok((t, _)) = margin_plan(PassStart::Outside, &params()) else { panic!("margin") };
    let left = crate::machining2d::left_uncut_pieces(&t.notes);
    assert_eq!(left.len(), 1, "{:?}", t.notes);
    let piece = left[0];
    assert!(piece.x == 42.0 && piece.y == 22.0 && piece.z == 0.0 && piece.tool == 10.0, "{piece:?}");
    assert!(piece.width.is_some_and(|w| (w - 4.0).abs() < 1e-3), "{piece:?}");
    for tag in ['A', 'C', 'G'] {
        let (region, stock) = fixture(tag);
        let t = outside(&region, &stock);
        assert!(crate::machining2d::left_uncut_pieces(&t.notes).is_empty(), "{tag}: {:?}", t.notes);
    }
}

/// A bar standing in a stock, its -X end a tessellated half round (a
/// 72-gon of R 7.5 united with a rectangle): the zone map's `rest`
/// (`reach` less the spiral reach) holds nm lobes pinched into a loop
/// on the curved wall. Before the lobe pass that loop read as one that
/// crosses itself, and the zone plan fell back (#6102).
fn d_bar() -> (Region, Region) {
    let pts = (0..72)
        .map(|k| {
            let a = f64::from(k) * std::f64::consts::TAU / 72.0;
            crate::geo2d::Point2::new(35.0 + 7.5 * a.cos(), 30.0 + 7.5 * a.sin())
        })
        .collect();
    let stock = rect(0.0, 0.0, 100.0, 60.0);
    let Ok(ngon) = crate::geo2d::Loop::new(pts).and_then(|l| Region::new(vec![l])) else { panic!("72-gon") };
    let Ok(area) = ngon.union(&rect(35.0, 22.5, 80.0, 37.5)).and_then(|keep| stock.difference(&keep)) else { panic!("area") };
    (area, stock)
}

/// The D bar plans from the air under Outside and Auto, leaves none of
/// the reachable stock, and no note names a loop that crosses itself.
#[test]
fn a_tessellated_round_end_plans_from_the_air_with_no_crossing_loop() {
    let (area, stock) = d_bar();
    for start in [PassStart::Outside, PassStart::Auto] {
        let (side, air) = match start {
            PassStart::Auto => (side(PassStart::Auto), Some(&stock)),
            _ => (StartSide { start, stock: Some(stock.clone()), around_part: false }, None),
        };
        let (t, from_air) = match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &side, air) {
            Ok(planned) => planned,
            Err(e) => panic!("{start:?}: {e}"),
        };
        assert!(t.notes.iter().all(|n| !n.contains("crosses itself")), "{start:?}: {:?}", t.notes);
        assert!(from_air, "{start:?}: a zone plan from the air, notes {:?}", t.notes);
        assert!(t.notes.iter().any(|n| n.contains("leaves 0.00% of the reachable stock")), "{start:?}: {:?}", t.notes);
    }
}

/// Plan A4: an even margin of 0.5 to 9 mm round a part, narrower than the
/// 10 mm tool, is planned from the air under Auto as an operation.
#[test]
fn an_even_margin_narrower_than_the_tool_is_planned_from_the_air() {
    let part = rect(-20.0, -15.0, 20.0, 15.0);
    let mut bad = Vec::new();
    for w in [0.5, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0, 4.0, 6.0, 9.0] {
        let stock = rect(-20.0 - w, -15.0 - w, 20.0 + w, 15.0 + w);
        let Ok(area) = stock.difference(&part) else { panic!("area") };
        match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) {
            Ok((t, air)) => {
                let (d, at) = clearance(&t, &part, params().top_z);
                if !air || d < 0.5 * params().tool_diameter - OFFSET_CHORD {
                    bad.push(format!("{w}: air {air}, move {at} stands {d:.6} mm off the part, {:?}", t.notes));
                }
            }
            Err(e) => bad.push(format!("{w}: {e}")),
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The stock (mm2) of `area` no move of `t` at its floor sweeps, but the
/// film of the offsets' arc margin.
fn uncut(t: &Toolpath, area: &Region, stock: &Region) -> Region {
    let p = params();
    let floor: Vec<Vec<Point2>> =
        t.moves.iter().filter(|m| m.kind != crate::cl::MoveKind::Rapid && m.from.z.max(m.to.z) < p.bottom_z + 1e-6).flat_map(|m| m.chords(1e-3)).map(|(a, b)| vec![a, b]).collect();
    let swept = Region::sweep(&floor, 0.5 * p.tool_diameter + 0.02);
    match swept.and_then(|s| area.intersect(stock)?.difference(&s)) {
        Ok(left) => left,
        Err(e) => panic!("{e}"),
    }
}

/// Plan A4: bands on one, two and three sides, and an uneven one, 2 mm at
/// -X and 12 mm at +X, as operations: planned from the air, the cutter off
/// the part, at most 1 mm2 left.
#[test]
fn a_band_on_some_sides_or_of_uneven_width_is_planned_from_the_air() {
    let part = rect(-20.0, -15.0, 20.0, 15.0);
    let mut bad = Vec::new();
    for w in [[0.0, 0.0, 2.0, 0.0], [0.0, 0.0, 2.0, 2.0], [0.0, 2.0, 0.0, 2.0], [2.0, 2.0, 2.0, 0.0], [2.0, 2.0, 12.0, 2.0]] {
        let stock = rect(-20.0 - w[0], -15.0 - w[1], 20.0 + w[2], 15.0 + w[3]);
        let Ok(area) = stock.difference(&part) else { panic!("area") };
        match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) {
            Ok((t, air)) => {
                let ((d, at), left) = (clearance(&t, &part, params().top_z), uncut(&t, &area, &stock).area());
                println!("{w:?}: air {air} {d:.4} off the part, {left:.3} mm2 left, {:?}", t.notes);
                if !air || d < 0.5 * params().tool_diameter - OFFSET_CHORD || left > 1.0 {
                    bad.push(format!("{w:?}: air {air}, move {at} stands {d:.6} mm off the part, {left:.3} mm2 left, {:?}", t.notes));
                }
            }
            Err(e) => bad.push(format!("{w:?}: {e}")),
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Plan A4, decision DH: a 2 mm band along an L keeps a thin rest in its
/// sharp inside corner: under the floor of a warning, named in a note with
/// its area, place and thickness.
#[test]
fn the_inside_corner_of_a_band_is_named_where_it_keeps_stock() {
    let (Ok(part), Ok(stock)) = (
        rect(-25.0, -25.0, -5.0, 25.0).union(&rect(-25.0, -25.0, 25.0, -5.0)),
        rect(-27.0, -27.0, -3.0, 27.0).union(&rect(-27.0, -27.0, 27.0, -3.0)),
    ) else {
        panic!("L")
    };
    let Ok(area) = stock.difference(&part) else { panic!("area") };
    let (t, air) = match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) {
        Ok(planned) => planned,
        Err(e) => panic!("{e}"),
    };
    assert!(air, "{:?}", t.notes);
    let said: Vec<&String> = t.notes.iter().filter(|n| n.contains("left in inside corners")).collect();
    assert!(said.len() == 1 && said[0].contains("(1 places over 1 mm2)"), "{:?}", t.notes);
    let left = uncut(&t, &area, &stock);
    let Ok(far) = left.difference(&rect(-5.0, -5.0, 5.0, 5.0)) else { panic!("far") };
    let thin: Vec<&String> = t.notes.iter().filter(|n| n.contains("inside corner at (") && n.contains("mm thick")).collect();
    assert_eq!(thin.len(), 1, "{:?}", t.notes);
    let Ok(swept) = left.intersect(&rect(-5.0, -5.0, 5.0, 5.0)) else { panic!("corner") };
    // 5.37 mm2 is the tool radius's own, the rest the load's.
    assert!(swept.area() <= 5.37 + 1.0, "{:.3} mm2 left in the corner", swept.area());
    assert!(crate::machining2d::corners_left(&t.notes).is_empty(), "under the floor: {:?}", t.notes);
    println!("{:?}: {:.3} mm2 left, {:.3} off the corner", said, left.area(), far.area());
    assert!(far.area() <= 1.0, "{:.3} mm2 left off the corner", far.area());
}

/// Decision DH: a 60 degree notch keeps more than the floor within the
/// tool's reach, where no pass holds the load: one `CornerLeft`, with the
/// place, the area and the reason.
#[test]
fn a_corner_no_light_pass_clears_is_a_warning() {
    let k = 30f64.to_radians().tan();
    let tip = [(0.0, 0.0), (60.0, -60.0 * k), (60.0, 60.0 * k)].map(|(x, y)| Point2::new(x, y)).to_vec();
    let block = rect(-10.0, -20.0, 18.0, 20.0);
    let Ok(part) = crate::geo2d::Loop::new(tip).and_then(|l| Region::new(vec![l])).and_then(|t| block.difference(&t)) else { panic!("part") };
    let Ok(stock) = part.offset(2.0).and_then(|s| s.intersect(&block)) else { panic!("stock") };
    let Ok(area) = stock.difference(&part) else { panic!("area") };
    let (t, air) = match adaptive_op_spiral(&area, &params(), &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock)) {
        Ok(planned) => planned,
        Err(e) => panic!("{e}"),
    };
    assert!(air, "{:?}", t.notes);
    let said = crate::machining2d::corners_left(&t.notes);
    assert!(said.iter().all(|c| c.radius == 0.0 && c.area > 1.0 && c.area < 3.0 && c.x > 5.0 && c.x < 10.0 && c.y.abs() < 0.5), "{said:?}");
    assert!(!said.is_empty() && t.notes.iter().any(|n| n.contains("within the tool's reach is left at") && n.contains("does not hold the load")), "{:?}", t.notes);
}

/// Plan A4 with stock to leave: the cutter keeps its radius and the leave
/// off the part; a band no wider than the leave has nothing to cut, and is
/// refused by name, never planned into the leave.
#[test]
fn a_band_with_stock_to_leave_keeps_the_leave_on_the_part() {
    let part = rect(-20.0, -15.0, 20.0, 15.0);
    let plan = |w: f64| {
        let stock = rect(-20.0 - w, -15.0 - w, 20.0 + w, 15.0 + w);
        let Ok(area) = stock.difference(&part) else { panic!("area") };
        let p = PocketParams { stock_to_leave: 0.5, ..params() };
        adaptive_op_spiral(&area, &p, &[], &CornerRelief::default(), &side(PassStart::Auto), Some(&stock))
    };
    for w in [1.0, 2.0, 3.0] {
        let (t, air) = match plan(w) {
            Ok(planned) => planned,
            Err(e) => panic!("{w}: {e}"),
        };
        let (d, at) = clearance(&t, &part, params().top_z);
        println!("{w}: {d:.4} off the part");
        assert!(air && (5.5 - OFFSET_CHORD..=5.52).contains(&d), "{w}: air {air}, move {at} stands {d:.6} mm off the part, {:?}", t.notes);
    }
    for w in [0.3, 0.5] {
        match plan(w) {
            Ok((t, _)) => panic!("{w}: planned {} moves into the leave, {:?}", t.moves.len(), t.notes),
            Err(e) => println!("{w}: {e}"),
        }
    }
}
