//! Pins of the open-edge entry of 2D Adaptive's trochoidal method (#6102;
//! Gate map: covers motion::machining2d::adaptive_troch_air,
//! adaptive_troch, adaptive_troch_lanes, trochoid_level): under Outside a
//! lane at an open edge goes down in the air - read on the old planner's
//! own air law (`pocket_hsm::in_air`) - and walks in by a tangent arc and
//! entry loops, with no bore; no move stands in the part; a closed pocket
//! keeps its bore and its path; a narrow mouth keeps the bore by name.

use super::super::adaptive_troch::{AdaptiveTrochParams, adaptive_trochoidal_on, adaptive_trochoidal_with};
use super::super::pass_start::{PassStart, StartSide};
use super::super::pocket::{PocketParams, PocketStrategy};
use super::super::pocket_hsm::in_air;
use crate::cl::{MoveKind, Toolpath};
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2, Region};
use crate::links::Links;

pub(super) fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

/// The 70 x 70 stock about the origin.
pub(super) fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

pub(super) fn params(d: f64, bottom: f64) -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: d,
        stepover: 1.0,
        stock_to_leave: 0.0,
        clearance_z: 10.0,
        top_z: 0.0,
        bottom_z: bottom,
        stepdown: 3.0,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        retract_z: Some(2.0),
        entry: Entry3D::Helix,
        helix_radius: 1.0,
        optimal_load: crate::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: Links::PLANAR,
    }
}

pub(super) fn outside() -> StartSide {
    StartSide { start: PassStart::Outside, stock: Some(stock()), around_part: false }
}

pub(super) fn cut(region: &Region, p: &PocketParams, side: &StartSide) -> Toolpath {
    match adaptive_trochoidal_on(region, p, &AdaptiveTrochParams::default(), side) {
        Ok(t) => t,
        Err(e) => panic!("refused: {e}"),
    }
}

/// The level entries: each feed straight down right after a rapid (the
/// tool put above a level), as (x, y, z at its foot).
pub(super) fn descents(t: &Toolpath) -> Vec<(Point2, f64)> {
    t.moves
        .windows(2)
        .filter(|w| w[0].kind == MoveKind::Rapid && w[1].kind == MoveKind::Feed)
        .filter(|w| w[1].from.x == w[1].to.x && w[1].from.y == w[1].to.y && w[1].to.z < w[1].from.z)
        .map(|w| (Point2::new(w[1].to.x, w[1].to.y), w[1].to.z))
        .collect()
}

/// The descents that put a lane on a level: on each level the first
/// descents, before the first clean-up (a clean-up pass goes down in the
/// column its lanes cleared). `lanes` lanes a level.
pub(super) fn lane_descents(t: &Toolpath, lanes: usize) -> Vec<(Point2, f64)> {
    let all = descents(t);
    let mut out = Vec::new();
    let mut zs: Vec<f64> = all.iter().map(|d| d.1).collect();
    zs.dedup();
    for z in zs {
        out.extend(all.iter().filter(|d| d.1 == z).take(lanes).copied());
    }
    out
}

/// True when a cutting arc of the path changes its height (a helix).
pub(super) fn has_helix(t: &Toolpath) -> bool {
    t.moves.iter().any(|m| m.kind != MoveKind::Rapid && m.arc.is_some() && (m.from.z - m.to.z).abs() > 1e-9)
}

/// The first sample of a move below the retract plane whose tool disc
/// stands in the part (the stock less the pocket area), lines and arcs
/// sampled.
pub(super) fn in_part(t: &Toolpath, region: &Region, r: f64, retract: f64) -> Option<(f64, f64, f64)> {
    let Ok(part) = stock().difference(region) else { panic!("part") };
    // 10 um short: the planners' confinement tolerance and the chords
    // of the offsets that make their areas.
    let Ok(grown) = part.offset(r - 0.01) else { panic!("grown") };
    for m in t.moves.iter() {
        for (a, b) in m.segments3(0.01) {
            for q in [a, b] {
                if q.z < retract - 1e-9 && grown.contains(Point2::new(q.x, q.y)) {
                    return Some((q.x, q.y, q.z));
                }
            }
        }
    }
    None
}

/// The checks every air-entered path keeps: a descent at each level, each
/// one in air on the old planner's law, no helix, nothing in the part,
/// and the notes name the air entry and no bore.
fn air_entered(region: &Region, p: &PocketParams, t: &Toolpath, lanes: usize, levels: usize) {
    let r = 0.5 * p.tool_diameter;
    let ds = lane_descents(t, lanes);
    assert_eq!(ds.len(), lanes * levels, "descents: {ds:?}");
    for (e, z) in &ds {
        assert!(in_air(&stock(), *e, r), "descent at {e:?} (Z {z}) is not in air");
    }
    assert!(!has_helix(t), "a bore helix is posted");
    assert_eq!(in_part(t, region, r, p.retract_z.unwrap_or(p.clearance_z)), None, "a move stands in the part");
    assert!(t.notes.iter().any(|n| n.contains("from the air at")), "{:?}", t.notes);
    assert!(t.notes.iter().any(|n| n.contains("peak engagement")), "{:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.contains("bore helix")), "{:?}", t.notes);
}

/// Pin 2: a slot that ends exactly on the stock edge, two levels.
#[test]
fn a_slot_that_ends_on_the_stock_edge_is_entered_from_the_air() {
    let region = rect(0.0, -8.0, 35.0, 8.0);
    let p = params(10.0, -6.0);
    let t = cut(&region, &p, &outside());
    air_entered(&region, &p, &t, 1, 2);
    assert!(crate::verify::crossed_pairs(&t, super::super::ARC_FIT_TOL).is_empty(), "no feed crosses another");
}

/// Pin 4: a closed pocket keeps its bore and its path, move for move,
/// under Outside; only the note that names why is added.
#[test]
fn a_closed_pocket_keeps_its_bore_and_its_path() {
    let region = rect(0.0, -8.0, 30.0, 8.0);
    let p = params(10.0, -3.0);
    let Ok(base) = adaptive_trochoidal_with(&region, &p, &AdaptiveTrochParams::default()) else { panic!("base") };
    let auto = cut(&region, &p, &StartSide::from(PassStart::Auto));
    let out = cut(&region, &p, &outside());
    assert_eq!(auto.moves, base.moves);
    assert_eq!(auto.notes, base.notes);
    assert_eq!(out.moves, base.moves);
    assert!(has_helix(&out));
    let added: Vec<&String> = out.notes.iter().filter(|n| !base.notes.contains(n)).collect();
    assert_eq!(added.len(), 1, "{added:?}");
    assert!(added[0].contains("no open edge past the stock outline") && added[0].contains("bore helix"), "{added:?}");
}

/// Pin 1: the open bay of the handoff probe (area x in [0, 48], y in
/// [-20, 20], walls at x = 0 and y = +-20, open past the stock edge at
/// x = 35), two levels: each lane that the open edge reaches goes down in
/// the air.
#[test]
fn the_open_bay_is_entered_from_the_air_on_each_level() {
    let region = rect(0.0, -20.0, 48.0, 20.0);
    let p = params(10.0, -6.0);
    let t = cut(&region, &p, &outside());
    let r = 0.5 * p.tool_diameter;
    // Three lanes along x, each from its end at the open edge.
    air_entered(&region, &p, &t, 3, 2);
    assert_eq!(in_part(&t, &region, r, 2.0), None, "a move stands in the part");
    assert!(crate::verify::crossed_pairs(&t, super::super::ARC_FIT_TOL).is_empty(), "no feed crosses another");
}

/// Pin 5: a pocket whose open edge is narrower than the loops' band
/// keeps today's bore helix - the base commit's path (c22fdf18d, read
/// there), move for move - and the note names the narrow mouth.
#[test]
fn a_narrow_mouth_keeps_the_bore_by_name() {
    // A 24 x 24 bay behind a 12 mm mouth (2 mm of cutter-centre room for a
    // 10 mm tool) that runs past the stock edge at x = 35.
    let Ok(region) = rect(0.0, -12.0, 24.0, 12.0).union(&rect(23.0, -6.0, 45.0, 6.0)) else { panic!("union") };
    let p = params(10.0, -3.0);
    let t = cut(&region, &p, &outside());
    assert!(t.notes.iter().any(|n| n.contains(camcraft_pathkernel::region_air::NARROW_MOUTH)), "{:?}", t.notes);
    assert!(has_helix(&t), "the bore stays");
    assert_eq!((t.moves.len(), fnv(&format!("{:?}", t.moves))), (2628, 0x2c6c_9e79_6977_eb08), "today's path");
}

/// Pin 7: an open edge oblique to the lane - the stock's side at 30 deg
/// across a slot - is entered from the air, and the entry loops and the
/// first loops after them stay within the engagement limit, measured by
/// the planner's own yardstick on the real stock (the slot less the air).
#[test]
fn an_oblique_edge_keeps_the_first_loops_within_the_limit() {
    let k = 30f64.to_radians().tan();
    let Ok(l) = Loop::new(vec![
        Point2::new(-35.0, -35.0),
        Point2::new(35.0 - 35.0 * k, -35.0),
        Point2::new(35.0 + 35.0 * k, 35.0),
        Point2::new(-35.0, 35.0),
    ]) else {
        panic!("loop")
    };
    let Ok(oblique) = Region::new(vec![l]) else { panic!("stock") };
    // The slot runs just past the edge (x = 35 + y tan 30 deg): its lane
    // starts inside the stock, so the entry loops cross the edge.
    let region = rect(0.0, -8.0, 42.0, 8.0);
    let p = params(10.0, -3.0);
    let side = StartSide { start: PassStart::Outside, stock: Some(oblique.clone()), around_part: false };
    let t = cut(&region, &p, &side);
    let ds = lane_descents(&t, 1);
    assert!(ds.len() == 1 && in_air(&oblique, ds[0].0, 5.0), "{ds:?} {:?}", t.notes);
    assert!(!has_helix(&t) && t.notes.iter().any(|n| n.contains("peak engagement")), "{:?}", t.notes);
    // The lane alone - up to the first rapid after its descent (the
    // clean-up follows) - on the real stock: the slot inside the stock.
    let Some(start) = t.moves.iter().position(|m| m.kind == MoveKind::Feed) else { panic!("feeds") };
    let end = t.moves.iter().skip(start).position(|m| m.kind == MoveKind::Rapid).map_or(t.moves.len(), |i| start + i);
    let lane = Toolpath::new(t.moves[..end].to_vec());
    let Ok(real) = region.intersect(&oblique) else { panic!("real") };
    let spec = crate::quality::QualitySpec::new(10.0);
    let Ok(mut dex) = crate::quality::stock_for(&real, 0.0, -3.0, 10.0, &spec) else { panic!("dex") };
    let Ok(q) = crate::quality::measure(&lane, &mut dex, &spec) else { panic!("measure") };
    assert!(q.max_deg <= super::super::trochoid_slot::DEFAULT_MAX_ENGAGEMENT, "{:.1} deg at {:?}", q.max_deg, q.max_at);
    assert!(t.notes.iter().any(|n| n.contains("entry loop(s) over") && !n.contains("over 0.000 mm")), "{:?}", t.notes);
}

/// Pin 6: the golden CL of an open slot's entry, one level: the
/// descent in the air, the tangent arc onto the first entry loop and that
/// loop, as the planner posts them (on the path's lattice).
#[test]
fn the_open_slot_entry_is_the_golden_cl() {
    let region = rect(0.0, -8.0, 35.0, 8.0);
    let t = cut(&region, &params(10.0, -3.0), &outside());
    let cl: Vec<String> = t
        .moves
        .iter()
        .take(8)
        .map(|m| {
            let arc = m.arc.as_ref().map_or(String::new(), |a| format!(" c({:.4}, {:.4}) {}", a.center.x, a.center.y, if a.ccw { "G3" } else { "G2" }));
            format!("{:?} ({:.4}, {:.4}, {:.4}){arc}", m.kind, m.to.x, m.to.y, m.to.z)
        })
        .collect();
    assert_eq!(cl, GOLDEN, "{cl:#?}");
    // The whole path, read on its digest.
    assert_eq!((t.moves.len(), fnv(&format!("{:?}", t.moves))), (231, 0xa3ed_7b3a_189f_bb80), "the whole open-slot path");
}

/// The golden entry (D 10, Z -3, climb, microlift return): down at
/// x = 35 + r + rho + gap, the quarter arc of the band's radius onto the
/// fillet of the first loop, its front arc, then the lifted retrace.
const GOLDEN: [&str; 8] = [
    "Rapid (46.0612, 0.0000, 2.0000)",
    "Feed (46.0612, 0.0000, -3.0000)",
    "Feed (43.0712, 2.9900, -3.0000) c(43.0712, 0.0000) G3",
    "Feed (42.0568, 2.7749, -3.0000) c(43.0712, 0.4900) G3",
    "Feed (42.7616, -2.9900, -3.0000) c(43.2888, 0.0000) G3",
    "Feed (42.7616, -2.9900, -2.7000)",
    "Feed (42.0568, 2.7749, -2.7000) c(43.2888, 0.0000) G2",
    "Feed (43.0712, 2.9900, -2.7000) c(43.0712, 0.4900) G2",
];

/// FNV-1a of a text: the digest of a path's moves or notes.
fn fnv(s: &str) -> u64 {
    s.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

/// The path of `region` to `bottom` under Auto is the base commit's
/// (c22fdf18d, before #6102; the digests were read there with the same
/// fixtures): its move count and the digests of its moves and notes.
fn base_under_auto(region: &Region, bottom: f64, n: usize, moves: u64, notes: u64) {
    let t = cut(region, &params(10.0, bottom), &StartSide::from(PassStart::Auto));
    assert_eq!((t.moves.len(), fnv(&format!("{:?}", t.moves)), fnv(&format!("{:?}", t.notes))), (n, moves, notes));
}

/// Pin 4 against the base commit: under Auto the paths of a closed
/// pocket and an open slot are that commit's move for move, and a closed
/// pocket under Outside keeps the same moves.
#[test]
fn auto_and_a_closed_pocket_under_outside_post_the_base_path_byte_for_byte() {
    let cases = [
        ("closed", rect(0.0, -8.0, 30.0, 8.0), -3.0, 165, 0xc87e_bef3_0290_bf15_u64, 0x1107_4636_c5d0_db7c_u64),
        ("slot", rect(0.0, -8.0, 35.0, 8.0), -6.0, 374, 0x85ab_045d_506f_1bb1, 0xc846_37c0_5361_8e68),
    ];
    for (name, region, bottom, n, moves, notes) in cases {
        let t = cut(&region, &params(10.0, bottom), &StartSide::from(PassStart::Auto));
        assert_eq!((t.moves.len(), fnv(&format!("{:?}", t.moves)), fnv(&format!("{:?}", t.notes))), (n, moves, notes), "{name}");
        if name == "closed" {
            let out = cut(&region, &params(10.0, bottom), &outside());
            assert_eq!((out.moves.len(), fnv(&format!("{:?}", out.moves))), (n, moves), "closed under Outside");
        }
    }
}

/// The open bay under Auto, two levels, is the base commit's path.
#[test]
#[ignore = "heavy lane: motion heavy: lib (about 40 s in debug for the two-level bay, #6102)"]
fn auto_posts_the_base_path_on_the_open_bay() {
    base_under_auto(&rect(0.0, -20.0, 48.0, 20.0), -6.0, 1482, 0xf13a_0576_1472_fb32, 0x4384_c635_dd3d_0ee5);
}

/// The open bay under Auto to one level in place of two.
#[test]
#[ignore = "light lane: the one-level open bay (release); the full test is auto_posts_the_base_path_on_the_open_bay"]
fn auto_posts_the_base_path_on_the_open_bay_light() {
    base_under_auto(&rect(0.0, -20.0, 48.0, 20.0), -3.0, 735, 0xa52e_252f_d503_c485, 0x4384_c635_dd3d_0ee5);
}
