//! Pins of the air-seeded entry (#6102, #5568). Ours.

use super::*;
use crate::cl::Toolpath;
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2};
use crate::load::DEFAULT_OPTIMAL_LOAD;
use crate::machining2d::{CornerRelief, PassStart, StartSide, pocket_started_on};

const R: f64 = 5.0;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let Ok(l) = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]) else { panic!("loop") };
    let Ok(r) = Region::new(vec![l]) else { panic!("region") };
    r
}

fn params(entry: Entry3D, top: f64, bottom: f64) -> PocketParams {
    PocketParams {
        blend_radius: None,
        tool_diameter: 2.0 * R,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: 40.0,
        retract_z: None,
        top_z: top,
        bottom_z: bottom,
        stepdown: 5.0,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry,
        helix_radius: 2.0,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        links: crate::links::Links::PLANAR,
    }
}

fn stock() -> Region {
    rect(-35.0, -35.0, 35.0, 35.0)
}

fn cut(region: &Region, start: PassStart, stock: Option<&Region>, p: &PocketParams) -> Result<Toolpath, GenError> {
    let side = StartSide { start, stock: stock.cloned(), around_part: false };
    pocket_started_on(region, p, &[], &CornerRelief::default(), &side)
}

/// FNV-1a of the moves and notes: the golden of a path.
fn print(t: &Toolpath) -> u64 {
    let s = format!("{:?}{:?}", t.moves, t.notes);
    s.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

#[test]
fn record_goldens() {
    let p = params(Entry3D::Helix, 10.0, 0.0);
    let closed = rect(-30.0, -30.0, 30.0, 30.0);
    let bay = rect(0.0, -20.0, 48.0, 20.0);
    for (name, t) in [
        ("closed auto", cut(&closed, PassStart::Auto, None, &p)),
        ("closed outside", cut(&closed, PassStart::Outside, Some(&stock()), &p)),
        ("bay auto", cut(&bay, PassStart::Auto, None, &p)),
        ("bay auto stock", cut(&bay, PassStart::Auto, Some(&stock()), &p)),
        ("bay outside", cut(&bay, PassStart::Outside, Some(&stock()), &p)),
    ] {
        match t {
            Ok(t) => println!("GOLDEN {name} {:#x} moves {} notes {:?}", print(&t), t.moves.len(), t.notes),
            Err(e) => println!("GOLDEN {name} ERR {e}"),
        }
    }
}

#[test]
fn probe() {
    for (name, area) in [("bay", rect(0.0, -20.0, 48.0, 20.0)), ("slot", rect(0.0, -20.0, 35.0, 20.0))] {
        for (entry, k) in [(Entry3D::Helix, (0.6, 0.25)), (Entry3D::Helix, (0.8, 0.25)), (Entry3D::Helix, (1.0, 0.25)), (Entry3D::Helix, (0.8, 0.5)), (Entry3D::Plunge, (0.8, 0.25)), (Entry3D::Plunge, (1.0, 0.5))] {
            let p = params(entry, 10.0, 0.0);
            let center = area.offset(-R).expect("center");
            let side = StartSide { start: PassStart::Outside, stock: Some(stock()), around_part: false };
            match air_seeded_with(&area, &center, &p, &side, k) {
                Ok(Some(Ok((pl, open)))) => println!("PROBE {name} {entry:?} {k:?} OK seed {:?} passes {} notes {:?}", seed_of(&pl), pl.0.len(), pl.1.iter().filter(|n| n.contains("worst") || n.contains("hops") || n.contains("no step")).collect::<Vec<_>>()),
                Ok(Some(Err(why))) => println!("PROBE {name} {entry:?} {k:?} REFUSED {why}"),
                Ok(None) => println!("PROBE {name} {entry:?} {k:?} NONE"),
                Err(e) => println!("PROBE {name} {entry:?} {k:?} ERR {e}"),
            }
        }
    }
}
