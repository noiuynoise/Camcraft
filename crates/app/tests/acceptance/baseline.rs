//! What today's product makes of the fixtures, by the pins' own road and by
//! today's nearest ones (`probes`): `baseline` prints every check of every
//! road as `ACC|` rows and pins which checks fail. A phase that moves a row
//! changes the pin and says why.
//! Provenance: our own test support; no vendor material consulted.

use std::sync::atomic::{AtomicUsize, Ordering};

use super::check::Check;
use super::fixture::{Asks, Fixture, acc5, all};
use super::geom::{area, inside};
use super::lower::{self, NO_CONTOUR, NO_LEAD_OUT, NO_LINK_FEED, NO_LOOP_SIDE, NO_MIN_RADIUS, world_of};
use super::probes::{Area, Probe};
use super::report::{Judged, failing, judged, rows};
use super::run::{Outcome, run, run_by};
use camcraft_app::machining2d::{AdaptiveMethod, PassStart};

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
    }
}

/// What `lower` cannot say yet, by name. The phase that adds the feature
/// deletes its row here and the ignores of the pins it turns green.
#[test]
fn the_product_has_no_field_for_these_yet() {
    let why = |f: &Fixture| lower::lower(&world_of(f).0, f).err();
    for f in all() {
        let shelf = f.part.shelf.is_some();
        assert_eq!(why(&f), (!shelf).then_some(NO_LOOP_SIDE), "{}", f.id);
    }
    let f = acc5();
    assert_eq!(why(&Fixture { contour: Some(f.stock_outline()), ..f.clone() }), Some(NO_CONTOUR));
    let ask = |asks| why(&f.clone().asking(asks));
    assert_eq!(ask(Asks { lead_in: Some(3.0), ..Asks::default() }), None, "the arc entry has a field");
    assert_eq!(ask(Asks { lead_out: Some(3.0), ..Asks::default() }), Some(NO_LEAD_OUT));
    assert_eq!(ask(Asks { min_radius: Some(2.0), ..Asks::default() }), Some(NO_MIN_RADIUS));
    assert_eq!(ask(Asks { link_feed: Some(3000.0), ..Asks::default() }), Some(NO_LINK_FEED));
}

/// The roads of the table: the pin's own (`None`), then today's.
fn jobs() -> Vec<(Fixture, String, Option<Probe>)> {
    use AdaptiveMethod::{Spiral, Trochoidal};
    use PassStart::{Auto, Outside};
    let mut out = Vec::new();
    let mut add = |f: &Fixture, area, start, method| out.push((f.clone(), format!("{area:?}/{start:?}/{method:?}"), Some(Probe { area, start, method })));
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
            let p = Probe { area: Area::WholePart, start: Auto, method: Spiral };
            out.push((f.asking(arcs), "WholePart/Auto/Spiral, lead-in asked".into(), Some(p)));
        }
    }
    out
}

#[test]
#[ignore = "heavy lane (release): the ACC baseline table, about 40 generations"]
fn baseline() {
    let jobs = jobs();
    let next = AtomicUsize::new(0);
    let done: Vec<(usize, Judged)> = std::thread::scope(|s| {
        let work = || {
            let mut mine = Vec::new();
            while let Some((i, (f, road, probe))) = Some(next.fetch_add(1, Ordering::Relaxed)).and_then(|i| jobs.get(i).map(|j| (i, j))) {
                let made = match probe {
                    Some(p) => run_by(f, |w, f| p.lower(w, f)),
                    None => run(f),
                };
                let j = judged(f, made);
                print!("{}", rows(f, road, &j));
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
const TODAY: &[(&str, &str, Option<&[Check]>)] = &[];
