//! The arc leads of a 2D Adaptive operation: the asked settings
//! (`Approach::arc_xy`, `Approach::arc_out`) put on the finished plan of a
//! level (`adaptive::leads`), and posted around its walks. Every road of
//! the Spiral and the Trochoidal zone plan passes here
//! (`docs/decisions/adaptive-arc-leads.md`).
//!
//! What does not fit stays as planned and is named, by its place
//! (decision DF): [`STRAIGHT`] for a horizontal arc, [`PLAIN`] for a
//! vertical one; the operation warns with the counts.
//! Provenance: our own design.

use crate::cl::{MoveKind, MoveRole, PathBuilder, lattice};
use crate::geo2d::{Point2, Region};
use crate::geometry::Point3;

use super::adaptive::{End, Ended, LeadArc, LeadAsk, LeadMiss, LeadSpec, Led, NoFit, Return, lead_plan};
use super::descent_dive::feed_down_over;
use super::face::GenError;
use super::lead_rise::Rise;
use super::levels::Motion;
use super::pocket::PocketParams;
use super::pocket_hsm::{EntryRoom, PLAN_TOL, in_air};

/// The horizontal and the vertical radius of a lead by default, per tool
/// diameter.
pub const LEAD_PER_D: f64 = 0.1;

/// The first words of the note of the horizontal arcs left out.
pub const STRAIGHT: &str = "2D Adaptive leads: no room for the horizontal arc";

/// The same of the vertical arcs.
pub const PLAIN: &str = "2D Adaptive leads: no room for the vertical arc";

/// The same where the plan is one that takes no arc leads.
pub const NONE_TAKEN: &str = "2D Adaptive leads: no arc leads";

/// The most places a note lists.
const PLACES: usize = 12;

/// The leads `p` asks of a 2D Adaptive plan, `None` where it asks none.
pub(super) fn asked(p: &PocketParams) -> Option<LeadAsk> {
    let (a, d) = (&p.links.approach, p.tool_diameter);
    let spec = |radius: f64, sweep: f64, rise: Option<f64>| LeadSpec {
        arc: Some(LeadArc { radius: if radius > 0.0 { radius } else { LEAD_PER_D * d }, sweep: if sweep > 0.0 { sweep.min(90.0) } else { 90.0 }.to_radians() }),
        rise: rise.unwrap_or(LEAD_PER_D * d),
    };
    let ask = LeadAsk {
        on: a.arc_xy.then(|| spec(a.arc_radius, a.arc_sweep, a.arc_rise)),
        off: a.arc_out.then(|| spec(a.arc_out_radius, a.arc_out_sweep, a.arc_out_rise)),
    };
    (ask.on.is_some() || ask.off.is_some()).then_some(ask)
}

/// The note of a fallback plan of `n` passes that takes no arc leads.
pub(super) fn none_taken(plan: &str, n: usize) -> String {
    format!("{NONE_TAKEN} at {n} leads a level - the {plan} take none: each pass starts and ends straight")
}

/// A plan's walks, returns and leads.
pub(super) type LedPlan = (Vec<Vec<Point2>>, Vec<Option<Return>>, Vec<Ended>);

/// The plan `walks`, `joins` of the legal centres `center` with the leads
/// `ask`, entered by `room` (`None`: the ladder's own entry) on `stock`
/// (`None`: material everywhere).
pub(super) fn put(b: &mut PathBuilder, (walks, joins): (Vec<Vec<Point2>>, Vec<Option<Return>>), ask: &LeadAsk, p: &PocketParams, center: &Region, room: Option<&EntryRoom>, stock: Option<&Region>) -> Result<LedPlan, GenError> {
    let r = 0.5 * p.tool_diameter;
    let stock = stock.filter(|s| !s.is_empty());
    let start = walks.first().and_then(|w| w.first()).copied();
    let air = stock.zip(start).is_some_and(|(s, at)| in_air(s, at, r) && room.is_none_or(|e| in_air(s, e.seed, r + e.helix_r)));
    let orbit = match (air, room) {
        (true, _) => None,
        (false, Some(e)) => Some((e.seed, e.helix_r)),
        (false, None) => Some((start.unwrap_or_default(), 0.0)),
    };
    // Every height of the level's descent in the air stands in no stock.
    let column = |a: Point2, b: Point2| stock.is_some_and(|s| column_in_air(s, a, b, r));
    let led = lead_plan(&walks, &joins, center, stock, (r, deg_bound(p)), p.climb, orbit, &column, ask)?;
    say(b, &led.missed);
    let Led { walks, joins, ends, .. } = led;
    Ok((walks, joins, ends))
}

/// The load a lead may read (ae/D): the plan's own bound.
fn deg_bound(p: &PocketParams) -> f64 {
    p.optimal_load * (1.0 + PLAN_TOL)
}

/// Is the tool's disc of radius `r` in the air outside `stock` at `a`, at
/// `b` and between them?
fn column_in_air(stock: &Region, a: Point2, b: Point2, r: f64) -> bool {
    in_air(stock, a, r)
        && in_air(stock, b, r)
        && Region::sweep(&[vec![a, b]], r).and_then(|s| s.intersect(stock)).is_ok_and(|s| s.is_empty())
}

/// Name the parts of the leads that did not fit: how many, and where.
fn say(b: &mut PathBuilder, missed: &[NoFit]) {
    let (rises, arcs): (Vec<&NoFit>, Vec<&NoFit>) = missed.iter().partition(|m| m.why == LeadMiss::Rise);
    for (head, tail, of) in [(STRAIGHT, "a straight lead instead", arcs), (PLAIN, "a plain descent or lift there", rises)] {
        if of.is_empty() {
            continue;
        }
        let place = |m: &&NoFit| format!("{} ({:.1}, {:.1}) {}", if m.onto { "in" } else { "out" }, m.at.x, m.at.y, why(m.why));
        let mut places: Vec<String> = of.iter().take(PLACES).map(place).collect();
        if of.len() > PLACES {
            places.push(format!("and {} more", of.len() - PLACES));
        }
        b.note(format!("{head} at {} leads a level - {tail}: {}", of.len(), places.join("; ")));
    }
}

fn why(m: LeadMiss) -> &'static str {
    match m {
        LeadMiss::Shape => "the pass has no direction there",
        LeadMiss::Wall => "the arc runs into the part",
        LeadMiss::Cross => "the arc crosses a later pass",
        LeadMiss::Load => "the arc cuts over the load",
        LeadMiss::Landing => "the arc starts on stock",
        LeadMiss::Rise => "the room beside it holds stock or the part",
        LeadMiss::Link => "no link reaches it over the cleared floor",
    }
}

/// The counts the notes state: the leads without their horizontal arc, and
/// those without their vertical one.
#[must_use]
pub fn plain_leads(notes: &[String]) -> (usize, usize) {
    let of = |head: &str| {
        notes
            .iter()
            .filter_map(|n| n.strip_prefix(head)?.strip_prefix(" at ")?.split(' ').next()?.parse::<usize>().ok())
            .fold(0usize, usize::saturating_add)
    };
    (of(STRAIGHT).saturating_add(of(NONE_TAKEN)), of(PLAIN))
}

/// The entry of a level in the air onto the lead-in of its first pass: up
/// to the link's plane from the level before (`first`: the tool stands at
/// clearance), in rapid over the vertical arc, straight down at the plunge
/// feed, and out on the arc at the cutting feed. `false` where the pass has
/// no lead-in, so that the ladder's own entry stands.
pub(super) fn enter(b: &mut PathBuilder, lead: Option<&Ended>, (z, mat_top, lift_top): (f64, f64, f64), m: &Motion, first: bool) -> bool {
    let Some(on) = lead.map(|l| &l.on) else { return false };
    let at = match (&on.rise, &on.arc) {
        (Some(r), _) => r.at,
        (None, Some(a)) => a.free(true),
        (None, None) => return false,
    };
    if !first {
        let plane = if m.links.level == crate::links::Link::Clearance { m.clearance_z } else { m.hop_z };
        super::move_role::away_lift(b, plane, lift_top, m.hop_z, &m.links.approach);
    }
    let h = on.rise.map_or(0.0, |r| r.radius);
    let over = on.rise.map_or(at, |r| r.top(h));
    let over = Point2::new(lattice(over.x), lattice(over.y));
    let plane = b.at().z;
    super::move_role::rapid(b, Point3::new(over.x, over.y, plane));
    let stop = if h > 0.0 { lattice(z + h) } else { z };
    if stop < plane {
        feed_down_over(b, over, stop, mat_top, m, m.links.approach.plunge(m.plunge_feed), false);
    }
    for (p, dz) in on.rise.map_or_else(Vec::new, |r| r.points(h)).into_iter().skip(1) {
        let to = Point3::new(p.x, p.y, if dz > 0.0 { lattice(z + dz) } else { z });
        super::move_role::tagged(b, MoveRole::Descent { in_air: true }, |b| b.push(MoveKind::Feed, to, Some(m.feed)));
    }
    true
}

/// The lift off a level's last pass on its lead-out's vertical arc, before
/// the ladder's own lift.
pub(super) fn rise_off(b: &mut PathBuilder, r: &Rise, z: f64, m: &Motion) {
    for (p, dz) in r.points(r.radius).into_iter().skip(1) {
        super::move_role::tagged(b, MoveRole::AwayLink, |b| b.push(MoveKind::Feed, Point3::new(p.x, p.y, lattice(z + dz)), Some(m.feed)));
    }
}

/// The horizontal arc of `e` at the plane `z`: one true arc, at the lead's
/// feed.
pub(super) fn arc(b: &mut PathBuilder, e: &End, z: f64, feed: f64) {
    let Some((a, to)) = e.arc.as_ref().and_then(|a| a.fan.last().map(|t| (a, *t))) else { return };
    super::move_role::tagged(b, MoveRole::Lead, |b| b.push_arc(MoveKind::Feed, Point3::new(to.x, to.y, z), Some(feed), a.center, a.ccw));
}

#[cfg(test)]
#[path = "pocket_leads_tests.rs"]
mod tests;
