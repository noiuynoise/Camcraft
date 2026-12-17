//! The link fallbacks of the planar pocket family, counted: how each
//! pass of a 2D Adaptive plan is reached (a microlift return, a ride on
//! at the floor, a return over the retract plane, or the ladder's
//! retract hop - a retract, a rapid and a plunge-feed descent), the hops
//! by cause, and whether the plan was handed to the Offset rings; with
//! the keep-down pass links of the Offset rings on the same areas. Each
//! path is read on the dexel stock (`quality`) and by the verifier, so a
//! change that trades hops for a gouge, a rapid into stock or a longer
//! path shows in the same table.
//!
//! Gate map: covers camcraft_motion::machining2d (adaptive::lift,
//! adaptive::lift_link, adaptive::lift_why, pocket_hsm, ladder_links),
//! camcraft_motion::quality, camcraft_motion::verify. Heavy lane
//! (`--ignored`, release): `LINK_TABLE=<file>` writes the table.
//! Provenance: our own measurement; the fixtures are ours (a room and
//! neck plate, islands, separate pockets), no vendor material consulted.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geo2d::Region;
use camcraft_motion::links::{Link, Links};
use camcraft_motion::machining2d::{PocketStrategy, pocket};
use camcraft_motion::quality::{QualitySpec, measure, stock_for};
use camcraft_motion::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

use super::adaptive_hsm::{disc, params, poly, rect, region, verified, warn_kinds};

const D: f64 = 10.0;

/// The areas: islands, narrow necks, several regions, and the plain
/// shapes of the M11.4 C report.
fn fixtures() -> Vec<(&'static str, Region)> {
    let rooms = |neck: f64| {
        let h = neck * 0.5;
        poly(&[(0.0, 0.0), (40.0, 0.0), (40.0, 20.0 - h), (60.0, 20.0 - h), (60.0, 0.0), (100.0, 0.0), (100.0, 40.0), (60.0, 40.0), (60.0, 20.0 + h), (40.0, 20.0 + h), (40.0, 40.0), (0.0, 40.0)])
    };
    vec![
        ("rectangle 60x40", region(vec![rect(0.0, 0.0, 60.0, 40.0)])),
        ("rectangle 40x30", region(vec![rect(0.0, 0.0, 40.0, 30.0)])),
        ("L 60x60-30x30", region(vec![poly(&[(0.0, 0.0), (60.0, 0.0), (60.0, 30.0), (30.0, 30.0), (30.0, 60.0), (0.0, 60.0)])])),
        ("slot 14x60", region(vec![rect(0.0, 0.0, 60.0, 14.0)])),
        ("channel 22x60", region(vec![rect(0.0, 0.0, 60.0, 22.0)])),
        ("island 60x40, 12x12", region(vec![rect(0.0, 0.0, 60.0, 40.0), rect(24.0, 14.0, 36.0, 26.0)])),
        ("round island R30/R8", region(vec![disc(0.0, 0.0, 30.0), disc(0.0, 0.0, 8.0)])),
        ("two islands 100x50", region(vec![rect(0.0, 0.0, 100.0, 50.0), rect(22.0, 18.0, 34.0, 32.0), disc(70.0, 25.0, 7.0)])),
        ("rooms, neck 16", region(vec![rooms(16.0)])),
        ("rooms, neck 12", region(vec![rooms(12.0)])),
        ("rooms, neck 9 (pinched)", region(vec![rooms(9.0)])),
        ("T 80x30 + 24x40", region(vec![poly(&[(28.0, 0.0), (52.0, 0.0), (52.0, 40.0), (80.0, 40.0), (80.0, 70.0), (0.0, 70.0), (0.0, 40.0), (28.0, 40.0)])])),
        ("two pockets 60x40", region(vec![rect(0.0, 0.0, 60.0, 40.0), rect(70.0, 0.0, 130.0, 40.0)])),
        ("comb 3 fingers", region(vec![poly(&[(0.0, 0.0), (90.0, 0.0), (90.0, 25.0), (76.0, 25.0), (76.0, 60.0), (58.0, 60.0), (58.0, 25.0), (48.0, 25.0), (48.0, 60.0), (30.0, 60.0), (30.0, 25.0), (20.0, 25.0), (20.0, 60.0), (2.0, 60.0), (2.0, 25.0), (0.0, 25.0)])])),
    ]
}

/// One row of the table.
#[derive(Default)]
struct Row {
    name: String,
    /// Planner counts off the plan's notes: microlift returns (those over
    /// the retract plane included), of them over the retract plane, rides
    /// on at the floor, retract hops.
    returns: usize,
    highs: usize,
    rides: usize,
    hops: usize,
    /// Hops by cause (`lift_why`), and the keep-down lifts by reason.
    whys: Vec<(String, usize)>,
    rings: Option<String>,
    /// Off the posted path: rapid climbs, descents that bit stock, and
    /// plunges (a vertical feed down after a rapid traverse).
    retracts: usize,
    descents: usize,
    plunges: usize,
    cut: f64,
    air: f64,
    lift: f64,
    rapid: f64,
    time_s: f64,
    warns: String,
    secs: f64,
}

fn num_before(note: &str, tail: &str) -> usize {
    note.find(tail)
        .and_then(|i| note[..i].trim_end().rsplit([' ', ';', ',']).next())
        .and_then(|w| w.parse().ok())
        .unwrap_or(0)
}

fn add_whys(whys: &mut Vec<(String, usize)>, list: &str) {
    for part in list.split("; ") {
        let Some((n, why)) = part.split_once(" x ") else { continue };
        let n: usize = n.trim().parse().unwrap_or(0);
        match whys.iter_mut().find(|w| w.0 == why) {
            Some(w) => w.1 += n,
            None => whys.push((why.to_owned(), n)),
        }
    }
}

/// A vertical feed down that follows a rapid: the plunge of a retract hop
/// (the level's own entry is one too: helix entries are not counted).
fn plunges(path: &Toolpath) -> usize {
    let mut n = 0;
    let mut after_rapid = false;
    let mut in_plunge = false;
    for m in &path.moves {
        let vertical = (m.to.x - m.from.x).hypot(m.to.y - m.from.y) < 1e-9 && m.to.z < m.from.z - 1e-9;
        match m.kind {
            MoveKind::Rapid => (after_rapid, in_plunge) = (true, false),
            _ if vertical && after_rapid => {
                if !in_plunge {
                    n += 1;
                }
                in_plunge = true;
            }
            _ => (after_rapid, in_plunge) = (false, false),
        }
    }
    n
}

fn row(name: &str, reg: &Region, strategy: PocketStrategy, links: Links, (levels, stepdown): (u32, f64)) -> Row {
    let mut p = params(strategy);
    p.links = links;
    p.stepdown = stepdown;
    p.bottom_z = -stepdown * f64::from(levels);
    let t0 = std::time::Instant::now();
    let path = match pocket(reg, &p) {
        Ok(path) => path,
        Err(e) => panic!("{name} / {strategy:?}: {e}"),
    };
    let secs = t0.elapsed().as_secs_f64();
    let mut spec = QualitySpec::new(D);
    // The debug lane's measuring grid (twice the plan's cell);
    // `LINK_CELLS=120` measures on the plan's own grid, as the heavy lane
    // of `adaptive_hsm` does (slower).
    spec.cell = D / std::env::var("LINK_CELLS").ok().and_then(|v| v.parse::<f64>().ok()).filter(|c| *c >= 10.0).unwrap_or(60.0);
    let Ok(mut dex) = stock_for(reg, 0.0, p.bottom_z, 1.0, &spec) else { panic!("stock") };
    let Ok(q) = measure(&path, &mut dex, &spec) else { panic!("measure") };
    let mut r = Row { name: format!("{name} / {strategy:?} {levels} x {stepdown} mm"), secs, ..Row::default() };
    for n in &path.notes {
        if n.contains("microlift returns") {
            r.returns += num_before(n, " microlift returns");
            r.highs += num_before(n, " over the retract plane,");
            r.rides += num_before(n, " rides on at the floor");
            r.hops += num_before(n, " retract hops");
        }
        if let Some(list) = n.strip_prefix("adaptive: retract hops by cause - ") {
            add_whys(&mut r.whys, list);
        }
        if n.contains(" - Offset rings cut ") || n.contains("trochoidal loops cut") {
            r.rings = Some(n.clone());
            if let Some(list) = n.split_once("[hops: ").and_then(|(_, t)| t.split_once(']')) {
                add_whys(&mut r.whys, list.0);
            }
        }
        if let Some(rest) = n.strip_prefix("link: the tool lifted to the ") {
            let times = num_before(rest, " time(s)");
            let why = rest.split_once(" link - ").map_or("?", |(_, t)| t.split(';').next().unwrap_or("?"));
            add_whys(&mut r.whys, &format!("{times} x keep-down: {why}"));
        }
    }
    (r.retracts, r.descents, r.plunges) = (q.retracts, q.descents, plunges(&path));
    (r.cut, r.air, r.lift, r.rapid, r.time_s) = (q.cut_len, q.air_len, q.lift_len, q.rapid_len, q.air_time_s + q.cut_len / p.feed * 60.0);
    // The solid law needs the part's mesh; where the fixture's cap does
    // not triangulate, the area law alone judges the path (said).
    // (The fixture's solid has its floor at the first level only.)
    let solid = if levels == 1 && stepdown == 5.0 { std::panic::catch_unwind(|| verified(&path, reg, D)) } else { Err(Box::new(()) as Box<dyn std::any::Any + Send>) };
    let (w, tag) = match solid {
        Ok(w) => (w, ""),
        Err(_) => (area_verified(&path, reg), " (area law only)"),
    };
    r.warns = if w.is_empty() { format!("0{tag}") } else { format!("{} {}{tag}", w.len(), warn_kinds(&w)) };
    assert!(path.is_chained() && path.all_finite(), "{name}: path not chained / finite");
    r
}

/// The verifier's area law with no part solid.
fn area_verified(path: &Toolpath, reg: &Region) -> Vec<Warning> {
    let tool = ToolGeom { radius: D * 0.5, nose_radius: 0.0, flute_len: 30.0, shank_radius: D * 0.5, shank_len: 40.0, holder_radius: 20.0, holder_len: 60.0 };
    let cx = VerifyContext {
        region: reg,
        stock: None,
        model: None,
        tool: &tool,
        cutter: None,
        mode: Mode::Area,
        stock_top_z: 0.0,
        clearance_z: 5.0,
        stock_to_leave: 0.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        finish_tol: None,
        fixtures: &[],
        spindle: None,
        ..Default::default()
    };
    verify(path, &cx)
}

fn table(rows: &[Row]) -> String {
    let mut s = String::from("| case | returns | of them high | rides | HOPS | rings fallback | retracts | descents in stock | plunges | cut mm | air mm | lift mm | rapid mm | time s | verify | gen s |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    let mut causes: Vec<(String, usize)> = Vec::new();
    let (mut hops, mut links, mut fell) = (0, 0, 0);
    for r in rows {
        s += &format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} | {} | {:.0} | {:.0} | {:.0} | {:.0} | {:.0} | {} | {:.1} |\n",
            r.name, r.returns, r.highs, r.rides, r.hops, if r.rings.is_some() { "YES" } else { "-" }, r.retracts, r.descents, r.plunges, r.cut, r.air, r.lift, r.rapid, r.time_s, r.warns, r.secs
        );
        hops += r.hops;
        links += r.returns + r.rides + r.hops;
        fell += usize::from(r.rings.is_some());
        for (w, n) in &r.whys {
            match causes.iter_mut().find(|c| c.0 == *w) {
                Some(c) => c.1 += n,
                None => causes.push((w.clone(), *n)),
            }
        }
    }
    s += &format!("\nTOTAL planner links {links}: {hops} retract hops; {fell} plan(s) handed to another strategy\n\nFallbacks by cause:\n");
    causes.sort_by_key(|c| std::cmp::Reverse(c.1));
    for (w, n) in &causes {
        s += &format!("- {n} x {w}\n");
    }
    s += "\nFallback notes:\n";
    for r in rows.iter().filter(|r| r.rings.is_some()) {
        s += &format!("- {}: {}\n", r.name, r.rings.as_deref().unwrap_or(""));
    }
    s
}

/// The measurement: every fixture as 2D Adaptive (one level; two levels,
/// deep and shallow, on the T and an island case) and as Offset rings
/// with keep-down pass links. Prints the table; `LINK_TABLE=<file>`
/// writes it, `LINK_ONLY=<part of a name>` runs those fixtures only.
/// Asserted: the verifier is silent on every Adaptive path, no path is
/// unchained, and - `LINK_RATCHET` unset or `1` - the T and the comb
/// keep their HSM plan with no more retract hops than round 7 left them
/// (they were handed to the Offset rings at nine hops a level before).
#[test]
#[ignore = "heavy lane: the link fallback table over fourteen areas (release)"]
fn link_fallback_table() {
    let only = std::env::var("LINK_ONLY").ok();
    let keep = Links { pass: Link::KeepDown, ..Links::PLANAR };
    let mut rows = Vec::new();
    for (name, reg) in fixtures() {
        if only.as_deref().is_some_and(|o| !name.contains(o)) {
            continue;
        }
        rows.push(row(name, &reg, PocketStrategy::Adaptive, Links::PLANAR, (1, 5.0)));
        eprintln!("{}: {:.1} s", name, rows.last().map_or(0.0, |r| r.secs));
        // Two levels, deep and shallow: the lift planes past the fifth
        // are taken under a 5 mm drop and not under a 2 mm one.
        if name.starts_with("T ") || name.starts_with("two islands") {
            rows.push(row(name, &reg, PocketStrategy::Adaptive, Links::PLANAR, (2, 5.0)));
            rows.push(row(name, &reg, PocketStrategy::Adaptive, Links::PLANAR, (2, 2.0)));
        }
        rows.push(row(name, &reg, PocketStrategy::OffsetRings, keep, (1, 5.0)));
    }
    let t = table(&rows);
    println!("{t}");
    if let Ok(file) = std::env::var("LINK_TABLE") {
        std::fs::write(&file, &t).unwrap_or_else(|e| panic!("{file}: {e}"));
    }
    if std::env::var("LINK_RATCHET").map_or(true, |v| v == "1") {
        for (case, most) in [("T 80x30 + 24x40 / Adaptive 1 x 5", 3), ("T 80x30 + 24x40 / Adaptive 2 x 5", 3), ("comb 3 fingers / Adaptive 1 x 5", 2)] {
            for r in rows.iter().filter(|r| r.name.starts_with(case)) {
                assert!(r.rings.is_none() && r.hops <= most, "{}: {} retract hops (at most {most}), fallback {:?}", r.name, r.hops, r.rings);
            }
        }
    }
    let bad: Vec<&Row> = rows.iter().filter(|r| r.name.contains("Adaptive") && !r.warns.starts_with("0")).collect();
    assert!(bad.is_empty(), "verifier warnings: {:?}", bad.iter().map(|r| (&r.name, &r.warns)).collect::<Vec<_>>());
}
