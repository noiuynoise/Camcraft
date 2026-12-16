//! What today's product makes of the fixtures, by the pins' own road and by
//! today's nearest ones (`probes`): `baseline` prints every check of every
//! road as `ACC|` rows and pins which checks fail. A phase that moves a row
//! changes the pin and says why.
//! Provenance: our own test support; no vendor material consulted.

use std::sync::atomic::{AtomicUsize, Ordering};

use super::check::Check::{self, *};
use super::fixture::{Asks, Fixture, acc2, acc3b2, acc3b3, acc5, all};
use super::geom::{area, inside};
use super::lower::{self, NO_LEAD_OUT, NO_RISE, world_of};
use super::probes::{Area, Probe};
use super::report::{Judged, failing, judged, rows};
use super::run::{Outcome, run, run_by};
use super::fixture::AdaptiveMethod;
use camcraft_app::machining2d::PassStart;

/// A part as drawn is the solid the checker reads: closed, its volume the
/// polygons' own, and the area to clear inside the stock.
#[test]
fn each_fixture_is_the_solid_it_says() {
    for f in all() {
        let v: f64 = f
            .mesh()
            .facets
            .iter()
            .map(|t| (t.a.x * (t.b.y * t.c.z - t.b.z * t.c.y) - t.a.y * (t.b.x * t.c.z - t.b.z * t.c.x) + t.a.z * (t.b.x * t.c.y - t.b.y * t.c.x)) / 6.0)
            .sum();
        let wall = area(&f.part.wall) - f.part.hole.as_deref().map_or(0.0, area);
        let want = wall * (f.top - f.bottom) + f.part.base.as_deref().map_or(0.0, area) * f.bottom;
        assert!((v - want).abs() < 1e-6 * want, "{}: volume {v} for {want}", f.id);
        let outline = f.stock_outline();
        assert!(area(&outline) > 0.0 && f.part.wall.iter().all(|&p| inside(&outline, p) || f.part.base.is_some()), "{}: the part is in its stock", f.id);
        for (m, what) in std::iter::once((f.mesh(), "part")).chain(f.rough_mesh().map(|m| (m, "rough stock"))) {
            assert_eq!(open_edges(&m), 0, "{}: the {what} is closed", f.id);
        }
    }
}

/// Directed edges with no partner the other way.
fn open_edges(m: &camcraft_app::geometry::Mesh) -> usize {
    let key = |p: &camcraft_app::geometry::Point3| [p.x, p.y, p.z].map(|v| (v * 1e5).round() as i64);
    let mut n = std::collections::BTreeMap::new();
    for t in m.facets.iter() {
        for (a, b) in [(&t.a, &t.b), (&t.b, &t.c), (&t.c, &t.a)] {
            *n.entry((key(a), key(b))).or_insert(0i32) += 1;
            *n.entry((key(b), key(a))).or_insert(0i32) -= 1;
        }
    }
    n.values().filter(|v| **v > 0).count()
}

/// What `lower` cannot say yet, by name. The phase that adds the feature
/// deletes its row here and the ignores of the pins it turns green.
#[test]
fn the_product_has_no_field_for_these_yet() {
    let why = |f: &Fixture| lower::lower(&world_of(f).0, f).err();
    for f in all() {
        assert_eq!(why(&f), None, "{}: a selected stock contour has a field", f.id);
    }
    let f = acc5();
    assert_eq!(why(&Fixture { contour: Some(f.stock_outline()), ..f.clone() }), None, "a selected stock contour has a field");
    let ask = |asks| why(&f.clone().asking(asks));
    assert_eq!(ask(Asks { lead_in: Some(3.0), ..Asks::default() }), None, "the arc entry has a field");
    assert_eq!(ask(Asks { lead_out: Some(3.0), ..Asks::default() }), Some(NO_LEAD_OUT));
    assert_eq!(ask(Asks { rise_in: Some(1.0), ..Asks::default() }), Some(NO_RISE));
    assert_eq!(ask(Asks { rise_out: Some(1.0), ..Asks::default() }), Some(NO_RISE));
    assert_eq!(ask(Asks { min_radius: Some(2.0), ..Asks::default() }), None, "the minimum radius has a field");
    assert_eq!(ask(Asks { link_feed: Some(3000.0), ..Asks::default() }), None, "the link feed has a field");
}

/// The roads of the table: the pin's own (`None`), then today's.
fn jobs() -> Vec<(Fixture, String, Option<Probe>)> {
    use AdaptiveMethod::{Spiral, Trochoidal};
    use PassStart::{Auto, Outside};
    let mut out = Vec::new();
    let mut add = |f: &Fixture, area, start, method| out.push((Fixture { method, ..f.clone() }, format!("{area:?}/{start:?}/{method:?}"), Some(Probe { area, start })));
    let a5 = acc5();
    let ((x0, y0), (x1, y1)) = a5.stock;
    let five = Fixture { id: "ACC-5/5 levels", stepdown: 4.0, ..a5.clone() };
    let margin = Fixture { id: "ACC-5/stock +2", stock: ((x0 - 2.0, y0 - 2.0), (x1 + 2.0, y1 + 2.0)), stepdown: 4.0, ..a5.clone() };
    for f in all().iter().chain([&five, &margin]).filter(|f| f.contour.is_none()) {
        if f.part.shelf.is_some() {
            for start in [Auto, Outside] {
                add(f, Area::ShelfFace, start, Spiral);
                add(f, Area::ShelfFace, start, Trochoidal);
                add(f, Area::WholePart, start, Spiral);
            }
        } else {
            add(f, Area::WholePart, Auto, Spiral);
            add(f, Area::WholePart, Auto, Trochoidal);
            add(f, Area::Outside, Auto, Spiral);
            add(f, Area::Outside, Outside, Spiral);
            add(f, Area::PlusStock, Outside, Spiral);
            add(f, Area::StockLessPart, Outside, Spiral);
        }
    }
    let arcs = Asks { lead_in: Some(3.0), ..Asks::default() };
    for f in all() {
        out.push((f.clone(), "pin".into(), None));
        if f.part.shelf.is_some() {
            out.push((f.asking(arcs), "pin, lead-in asked".into(), None));
        } else if f.contour.is_none() {
            let p = Probe { area: Area::WholePart, start: Auto };
            out.push((f.asking(arcs), "WholePart/Auto/Spiral, lead-in asked".into(), Some(p)));
        }
    }
    out
}

/// The findings of law (a) on a made path, as text.
fn crossings(o: &Outcome) -> Vec<&str> {
    let Outcome::Made(m) = o else { return Vec::new() };
    m.warnings.iter().filter(|(w, _)| w.starts_with("Crossing")).map(|(w, _)| w.as_str()).collect()
}

/// The zone plans round a solid outline post no crossing (law (a)). ACC-2
/// and ACC-3b/3 did: a link landed under a nanometre beside its pass, or
/// went back over its own climb.
#[test]
#[ignore = "heavy lane (release): six generations, about half a minute"]
fn a_plan_round_an_outline_posts_no_crossing() {
    use AdaptiveMethod::{Spiral, Trochoidal};
    std::thread::scope(|s| {
        for f in [acc2(), acc3b2(), acc3b3()] {
            for method in [Spiral, Trochoidal] {
                let f = f.clone();
                s.spawn(move || {
                    let made = run_by(&Fixture { method, ..f.clone() }, |w, f| Probe { area: Area::WholePart, start: PassStart::Auto }.lower(w, f));
                    let Outcome::Made(m) = &made else { panic!("{} {method:?}: {made:?}", f.id) };
                    assert!(m.path.notes.iter().any(|n| n.contains("the zone plan enters from the air")), "{} {method:?}: {:?}", f.id, m.path.notes);
                    assert_eq!(crossings(&made), Vec::<&str>::new(), "{} {method:?}", f.id);
                });
            }
        }
    });
}

#[test]
#[ignore = "heavy lane (release): the ACC baseline table, about 70 generations"]
fn baseline() {
    let jobs = jobs();
    let next = AtomicUsize::new(0);
    let done: Vec<(usize, Judged)> = std::thread::scope(|s| {
        let work = || {
            let mut mine = Vec::new();
            while let Some((i, (f, road, probe))) = Some(next.fetch_add(1, Ordering::Relaxed)).and_then(|i| jobs.get(i).map(|j| (i, j))) {
                let t = std::time::Instant::now();
                let made = match probe {
                    Some(p) => run_by(f, |w, f| p.lower(w, f)),
                    None => run(f),
                };
                let j = judged(f, made);
                println!("{}ACC|{}|{road}|time||{:.1} s", rows(f, road, &j), f.id, t.elapsed().as_secs_f64());
                mine.push((i, j));
            }
            mine
        };
        let hands: Vec<_> = (0..10).map(|_| s.spawn(work)).collect();
        hands.into_iter().flat_map(|h| h.join().expect("a road panicked")).collect()
    });
    let state = |id: &str, road: &str| -> Option<Vec<Check>> {
        let (_, j) = done.iter().find(|(i, _)| jobs[*i].0.id == id && jobs[*i].1 == road).expect("a road of the table");
        matches!(j.outcome, Outcome::Made(_)).then(|| failing(j))
    };
    for (i, j) in &done {
        assert_eq!(crossings(&j.outcome), Vec::<&str>::new(), "{} {}", jobs[*i].0.id, jobs[*i].1);
    }
    assert_eq!(done.len(), TODAY.len(), "each road of the table has its row below");
    let mut moved = Vec::new();
    for (id, road, want) in TODAY {
        let got = state(id, road);
        if got.as_deref() != *want {
            moved.push(format!("{id} {road}: {got:?}, was {want:?}"));
        }
    }
    assert!(moved.is_empty(), "the baseline moved:\n{}", moved.join("\n"));
}

/// The checks that fail today, by road; `None`: the product refuses it.
#[rustfmt::skip]
const TODAY: &[(&str, &str, Option<&[Check]>)] = &[
    ("ACC-1", "Outside/Auto/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-1", "Outside/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-1", "PlusStock/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-1", "StockLessPart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-1", "WholePart/Auto/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-1", "WholePart/Auto/Spiral, lead-in asked", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, LeadIn, Feeds, Post])),
    ("ACC-1", "WholePart/Auto/Trochoidal", Some(&[AreaLeft, Load, DescentInAir, LinkClear, Post])),
    ("ACC-1", "pin", None),
    ("ACC-2", "Outside/Auto/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-2", "Outside/Outside/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-2", "PlusStock/Outside/Spiral", None),
    ("ACC-2", "StockLessPart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-2", "WholePart/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-2", "WholePart/Auto/Spiral, lead-in asked", Some(&[LinkClear, LeadIn, Feeds, Post])),
    ("ACC-2", "WholePart/Auto/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-2", "pin", None),
    ("ACC-2s", "Outside/Auto/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-2s", "Outside/Outside/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-2s", "PlusStock/Outside/Spiral", None),
    ("ACC-2s", "StockLessPart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-2s", "WholePart/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-2s", "WholePart/Auto/Spiral, lead-in asked", Some(&[LinkClear, LeadIn, Feeds, Post])),
    ("ACC-2s", "WholePart/Auto/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-2s", "pin", None),
    ("ACC-3", "pin", None),
    ("ACC-3b/2", "Outside/Auto/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-3b/2", "Outside/Outside/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-3b/2", "PlusStock/Outside/Spiral", None),
    ("ACC-3b/2", "StockLessPart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Post])),
    ("ACC-3b/2", "WholePart/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-3b/2", "WholePart/Auto/Spiral, lead-in asked", Some(&[LinkClear, LeadIn, Feeds, Post])),
    ("ACC-3b/2", "WholePart/Auto/Trochoidal", Some(&[Feeds, Post])),
    ("ACC-3b/2", "pin", None),
    ("ACC-3b/3", "Outside/Auto/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-3b/3", "Outside/Outside/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-3b/3", "PlusStock/Outside/Spiral", None),
    ("ACC-3b/3", "StockLessPart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-3b/3", "WholePart/Auto/Spiral", Some(&[Feeds, Post])),
    ("ACC-3b/3", "WholePart/Auto/Spiral, lead-in asked", Some(&[LinkClear, LeadIn, Feeds, Post])),
    ("ACC-3b/3", "WholePart/Auto/Trochoidal", Some(&[DescentInAir, Feeds, Post])),
    ("ACC-3b/3", "pin", None),
    ("ACC-3c", "Outside/Auto/Spiral", Some(&[Strategy, Load, DescentInAir, Post])),
    ("ACC-3c", "Outside/Outside/Spiral", Some(&[Strategy, Post])),
    ("ACC-3c", "PlusStock/Outside/Spiral", None),
    ("ACC-3c", "StockLessPart/Outside/Spiral", None),
    ("ACC-3c", "WholePart/Auto/Spiral", None),
    ("ACC-3c", "WholePart/Auto/Spiral, lead-in asked", None),
    ("ACC-3c", "WholePart/Auto/Trochoidal", None),
    ("ACC-3c", "pin", None),
    ("ACC-4", "Outside/Auto/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-4", "Outside/Outside/Spiral", Some(&[Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-4", "PlusStock/Outside/Spiral", None),
    ("ACC-4", "StockLessPart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-4", "WholePart/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-4", "WholePart/Auto/Spiral, lead-in asked", Some(&[LinkClear, LeadIn, Feeds, Post])),
    ("ACC-4", "WholePart/Auto/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-4", "pin", None),
    ("ACC-5", "ShelfFace/Auto/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, Feeds, Post])),
    ("ACC-5", "ShelfFace/Auto/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5", "ShelfFace/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-5", "ShelfFace/Outside/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5", "WholePart/Auto/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, Feeds, Post])),
    ("ACC-5", "WholePart/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-5", "pin", Some(&[AreaLeft, Strategy, Load, DescentInAir, Feeds, Post])),
    ("ACC-5", "pin, lead-in asked", Some(&[AreaLeft, Strategy, Load, DescentInAir, LeadIn, Feeds, Post])),
    ("ACC-5/5 levels", "ShelfFace/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5/5 levels", "ShelfFace/Auto/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5/5 levels", "ShelfFace/Outside/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5/5 levels", "ShelfFace/Outside/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5/5 levels", "WholePart/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5/5 levels", "WholePart/Outside/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-5/stock +2", "ShelfFace/Auto/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, Feeds, Post])),
    ("ACC-5/stock +2", "ShelfFace/Auto/Trochoidal", Some(&[AreaLeft, Load, DescentInAir, LinkClear, Post])),
    ("ACC-5/stock +2", "ShelfFace/Outside/Spiral", Some(&[AreaLeft, Strategy, Load, DescentInAir, LinkClear, Feeds, Post])),
    ("ACC-5/stock +2", "ShelfFace/Outside/Trochoidal", Some(&[AreaLeft, Load, DescentInAir, LinkClear, Post])),
    ("ACC-5/stock +2", "WholePart/Auto/Spiral", Some(&[Feeds, Post])),
    ("ACC-5/stock +2", "WholePart/Outside/Spiral", Some(&[Feeds, Post])),
    ("ACC-6", "ShelfFace/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "ShelfFace/Auto/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "ShelfFace/Outside/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "ShelfFace/Outside/Trochoidal", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "WholePart/Auto/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "WholePart/Outside/Spiral", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "pin", Some(&[LinkClear, Feeds, Post])),
    ("ACC-6", "pin, lead-in asked", Some(&[LinkClear, LeadIn, Feeds, Post])),
    ("ACC-6c", "ShelfFace/Auto/Spiral", Some(&[Post])),
    ("ACC-6c", "ShelfFace/Auto/Trochoidal", Some(&[Load, DescentInAir, LinkClear, Post])),
    ("ACC-6c", "ShelfFace/Outside/Spiral", Some(&[Strategy, Load, LinkClear, Feeds, Post])),
    ("ACC-6c", "ShelfFace/Outside/Trochoidal", Some(&[Load, DescentInAir, LinkClear, Post])),
    ("ACC-6c", "WholePart/Auto/Spiral", Some(&[Post])),
    ("ACC-6c", "WholePart/Outside/Spiral", Some(&[Strategy, Load, LinkClear, Feeds, Post])),
    ("ACC-6c", "pin", Some(&[Post])),
    ("ACC-6c", "pin, lead-in asked", Some(&[Load, DescentInAir, LinkClear, LeadIn, Post])),
    ("ACC-7", "pin", None),
];
