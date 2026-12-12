//! The part a 2D Adaptive plan from the air must keep off past the stock
//! outline (#6102 review): the shadow of every part the operation keeps
//! (its own part, the setup's parts in a stock source, its neighbours),
//! standing above the operation's floor, in the area's frame. The tool
//! descends through every Z above the floor, so the whole shadow from the
//! floor up is read, by the open-edge law's own reading (`open_edge::standing`).
//! `machining2d::part_air` folds the piece of it outside the stock into
//! the outline the air plans read.
//! Provenance: our own design (`docs/decisions/6102-open-edge-air-entry.md`).

use crate::cl::TiltedFrame;
use crate::geo2d::Region;
use crate::geometry::Triangle;

use super::GenError;

/// The kept parts' shadow above `floor`: `own` (the operation's part,
/// already in the area's frame), `kept` and `neighbours` (world frame,
/// brought into `frame`). Empty with no part; a failed slice is the
/// operation's error, never "no part".
pub(super) fn shadow(own: Option<&[Triangle]>, kept: &[Triangle], neighbours: &[Triangle], frame: Option<&TiltedFrame>, floor: f64) -> Result<Region, GenError> {
    let mut all = Region::empty();
    if let Some(own) = own.filter(|f| !f.is_empty()) {
        all = super::open_edge::standing(own, &[floor])?;
    }
    for world in [kept, neighbours] {
        if world.is_empty() {
            continue;
        }
        let local;
        let facets = match frame {
            Some(f) => {
                local = f.local_facets(world);
                &local[..]
            }
            None => world,
        };
        all = all.union(&super::open_edge::standing(facets, &[floor])?)?;
    }
    Ok(all)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::accessory::mesh::cuboid;
    use crate::geometry::Point3;

    fn area_near(r: &Region, want: f64) -> bool {
        (r.area().abs() - want).abs() < 1e-3
    }

    /// The operation's own part and a neighbour part both stand in the
    /// shadow from the floor up; a body wholly below the floor does not.
    #[test]
    fn the_shadow_holds_the_part_and_its_neighbours_above_the_floor() {
        let own = cuboid(Point3::new(32.0, -25.0, 0.0), Point3::new(45.0, -2.0, 10.0));
        let neighbour = cuboid(Point3::new(50.0, 0.0, 0.0), Point3::new(60.0, 10.0, 10.0));
        let low = cuboid(Point3::new(-60.0, -10.0, 0.0), Point3::new(-50.0, 10.0, 5.0));
        let s = shadow(Some(&own), &low, &neighbour, None, 6.5).expect("slices");
        assert!(area_near(&s, 13.0 * 23.0 + 100.0), "{}", s.area());
        assert!(s.contains(crate::geo2d::Point2::new(55.0, 5.0)), "the neighbour part");
        assert!(s.contains(crate::geo2d::Point2::new(40.0, -10.0)), "the part itself");
        let only_neighbour = shadow(None, &[], &neighbour, None, 6.5).expect("slices");
        assert!(area_near(&only_neighbour, 100.0));
        assert!(shadow(None, &low, &[], None, 6.5).expect("slices").is_empty(), "below the floor");
        assert!(shadow(None, &[], &[], None, 6.5).expect("no part").is_empty());
    }
}
