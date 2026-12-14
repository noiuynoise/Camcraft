//! The zone plan's order (`zones`): the zone with the longest side on
//! cleared space first (the air, or a zone cut before it), a neck before
//! a spiral zone on a tie; the first is entered by the level's one
//! descent in the air, every other by a floor link. Our own design.

use crate::geo2d::{Point2, Region};

use super::clear::Shop;
use super::path::length;
use super::{Ask, FloorRouter, LoadOracle, Map, Plan, WalkKind, ZoneError, entry, refuse};

/// A zone with less open side than this many tool radii is not entered
/// from it (the prototype's 0.6 of a diameter).
const OPEN_PER_R: f64 = 1.2;

/// How far (mm) the passes keep inside the legal centres' edge.
const INNER: f64 = 1e-3;

/// The length of `z`'s boundary inside `cleared`.
fn open_len(z: &Region, cleared: &Region) -> Result<f64, ZoneError> {
    let mut sum = 0.0;
    for l in z.loops() {
        let mut pts = l.points().to_vec();
        pts.extend(l.points().first().copied());
        sum += cleared.clip_polyline(&pts, true)?.iter().map(|s| length(s)).sum::<f64>();
    }
    Ok(sum)
}

/// Plan the level of `map` for `ask`, measured on `stock`, linked by
/// `router`; refused by name where it is not proved.
pub fn plan<O: LoadOracle, F: FloorRouter<O>>(map: &Map, ask: &Ask, stock: &mut O, router: &mut F) -> Result<Plan<F::Link>, ZoneError> {
    ask.check()?;
    let mut shop = Shop {
        map,
        ask,
        stock,
        router,
        standing: map.reach.clone(),
        room: entry::room(map, ask)?,
        inner: map.legal.offset(-INNER)?,
        holds: Region::empty(),
        nholds: 0,
        slots: Vec::new(),
        unlinked: 0,
        depth: ask.step,
        walks: Vec::new(),
        joins: Vec::new(),
        spot: None,
        tail: Vec::new(),
        prev: None,
        worst: (0.0, Point2::default()),
        notes: Vec::new(),
        short: Vec::new(),
    };
    if shop.room.is_empty() {
        return refuse("has no room for a descent in the air outside the stock");
    }
    let zones = map.zones();
    let mut kinds: Vec<WalkKind> = Vec::new();
    let (mut todo, mut n) = ((0..zones.len()).collect::<Vec<_>>(), 0usize);
    // A neck's lane first, where it runs in straight from the air: the
    // passes of the zone before it would stand across its mouth.
    let mut laned = vec![false; zones.len()];
    for (i, &(troch, z)) in zones.iter().enumerate() {
        if troch {
            laned[i] = shop.lanes(z, true, true, "trochoidal zone ahead of the passes")?;
        }
    }
    kinds.resize(shop.walks.len(), WalkKind::Lane);
    while !todo.is_empty() {
        let cleared = map.air.union(&map.reach.difference(&shop.standing)?)?.offset(0.05)?;
        let mut best: Option<(f64, bool, usize)> = None;
        for (k, &i) in todo.iter().enumerate() {
            let (troch, z) = zones[i];
            let o = open_len(z, &cleared)?;
            if best.is_none_or(|b| o > b.0 + 1e-9 || (o > b.0 - 1e-9 && troch && !b.1)) {
                best = Some((o, troch, k));
            }
        }
        let Some((open, troch, k)) = best else { break };
        let i = todo.remove(k);
        n += 1;
        let label = format!("{} zone {n}", if troch { "trochoidal" } else { "spiral" });
        if open <= OPEN_PER_R * ask.r {
            if shop.spot.is_none() {
                return refuse(format!("has no zone open to the air ({label} has {open:.1} mm of open side)"));
            }
            // v1: one descent a level; a zone no floor link reaches from
            // cleared space is not planned.
            return refuse(format!("cannot reach {label} from cleared space ({open:.1} mm of its side open)"));
        }
        if !laned[i] {
            shop.lanes(zones[i].1, troch, false, &label)?;
        }
        kinds.resize(shop.walks.len(), WalkKind::Lane);
        shop.clear(zones[i].1, &label)?;
        kinds.resize(shop.walks.len(), if troch { WalkKind::Neck } else { WalkKind::Spiral });
    }
    let Some(spot) = shop.spot else { return refuse("cut no pass") };
    shop.corner_passes()?;
    kinds.resize(shop.walks.len(), WalkKind::Corner);
    if shop.unlinked > 0 {
        shop.notes.push(format!("{} runs no floor link reaches are left standing", shop.unlinked));
    }
    let worst = shop.worst;
    Ok(Plan { walks: shop.walks, joins: shop.joins, spot, worst, notes: shop.notes, kinds, short: shop.short })
}
