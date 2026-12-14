//! The checker's own tests of the ways on and off a walk and the moves
//! between walks (DD1-DD6): a good path of each kind, and its defects.
//! Provenance: hand-built paths of our own.

use super::check::{Check, Verdict};
use super::check_tests::{AWAY, DOWN, FEED, LEAD_IN, LEAD_OUT, LINK, SIDE, Step, arc, fails, fixture, good, line, made, verdict};
use super::lead_law::judge;
use super::leads::{Plain, Read, Want};
use super::run::Named;
use super::fixture::{Asks, Fixture, Rough};
use camcraft_app::cl::MoveRole;

const IN_AIR: MoveRole = MoveRole::Descent { in_air: true };

pub fn says(f: &Fixture, s: &[Step], c: Check, words: &str) {
    let v = verdict(f, &made(s), c);
    assert!(matches!(&v, Verdict::Fail(w) if w.contains(words)), "{c:?} wants '{words}': {v:?}");
}

pub fn passes(f: &Fixture, s: &[Step], checks: &[Check]) {
    for &c in checks {
        let v = verdict(f, &made(s), c);
        assert!(matches!(v, Verdict::Pass(_)), "{c:?}: {v:?}");
    }
}

#[test]
fn links_catch_stock_under_a_floor_link_and_a_rapid_and_a_cut_called_a_lead() {
    for role in [MoveRole::FloorLink, MoveRole::AwayLink] {
        let mut s = good();
        (s[5].role, s[5].feed) = (Some(role), LINK);
        fails(&fixture(), &made(&s), Check::LinkClear, "meet stock", &[Check::LeadIn, Check::LeadOut]);
    }
    let mut s = good();
    s[5].role = Some(MoveRole::Lead);
    fails(&fixture(), &made(&s), Check::LinkClear, "1 cuts are called leads", &[]);
    let mut s = good();
    (s[5].rapid, s[5].role) = (true, None);
    fails(&fixture(), &made(&s), Check::LinkClear, "Rapid", &[Check::LeadIn, Check::LeadOut, Check::AreaLeft]);
    let mut m = made(&good());
    m.path.roles.clear();
    assert!(matches!(verdict(&fixture(), &m, Check::LinkClear), Verdict::NotJudged(_)), "no roles is no pass");
    assert!(matches!(verdict(&fixture(), &m, Check::LeadIn), Verdict::Pass(_)), "a lead is read by its shape");
}

#[test]
fn leads_catch_none_a_straight_one_a_kinked_one_and_a_wrong_radius() {
    let bad = |i: usize, s: Step, words: &str| {
        let mut p = good();
        p[i] = s;
        let (c, other) = if i == LEAD_IN { (Check::LeadIn, Check::LeadOut) } else { (Check::LeadOut, Check::LeadIn) };
        says(&fixture(), &p, c, words);
        passes(&fixture(), &p, &[other]);
    };
    let l = MoveRole::Lead;
    bad(LEAD_IN, line(MoveRole::FloorLink, 15.0, -20.0, 0.0, LINK), "no arc before");
    bad(LEAD_IN, line(l, 15.0, -20.0, 0.0, FEED), "no arc before");
    bad(LEAD_IN, arc(l, 15.0, -20.0, (18.0, -20.0), true), "off the cut's tangent");
    bad(LEAD_OUT, line(MoveRole::FloorLink, 23.0, -18.0, 0.0, LINK), "no arc before");
    bad(LEAD_OUT, line(l, 23.0, -18.0, 0.0, FEED), "no arc before");
    bad(LEAD_OUT, arc(l, 23.0, -18.0, (20.0, -18.0), true), "off the cut's tangent");
    let mut f = fixture();
    (f.asks.lead_in, f.asks.lead_out) = (Some(4.0), Some(2.0));
    fails(&f, &made(&good()), Check::LeadIn, "radius 3.000, 4.000 asked", &[Check::LeadOut]);
}

/// The lap whose arc lands beside the stock and runs into it.
fn biting() -> Vec<Step> {
    let mut s = good();
    (s[0].to, s[DOWN].to) = ((18.0, -11.0, 12.0), (18.0, -11.0, 0.0));
    s[LEAD_IN] = arc(MoveRole::Lead, 15.0, -8.0, (18.0, -8.0), false);
    s
}

/// DD2: the engagement may begin on the arc, from nothing, in the target;
/// and a cut is no lead for being called one.
#[test]
fn a_lead_may_bite_up_to_the_target_and_no_more() {
    // Into the stock's face the arc reads 27.6% at most.
    let roomy = Fixture { load: 0.28, ..fixture() };
    passes(&roomy, &biting(), &[Check::LeadIn, Check::LinkClear, Check::DescentInAir, Check::Load]);
    says(&fixture(), &biting(), Check::LeadIn, "27.6%, 22.0% allowed");
    let f = Fixture { load: 0.09, ..fixture() };
    says(&f, &biting(), Check::LeadIn, "10.4% allowed");
    // The whole first side as a straight "lead".
    let mut s = good();
    s[LEAD_IN] = line(MoveRole::Lead, 15.0, -20.0, 0.0, FEED);
    s[SIDE].role = Some(MoveRole::Lead);
    says(&fixture(), &s, Check::LeadIn, "no arc before");
    says(&fixture(), &s, Check::LinkClear, "called leads");
    // Called a cut, a good arc is a good lead.
    let mut s = biting();
    s[LEAD_IN].role = Some(MoveRole::Cut);
    passes(&roomy, &s, &[Check::LeadIn]);
}

/// DB: a stay-down link waives no arc; a walk after it starts clear.
#[test]
fn a_walk_after_a_floor_link_owes_its_arcs() {
    let mut s = good();
    s[SIDE] = line(MoveRole::Cut, 15.0, 8.0, 0.0, FEED);
    s.insert(SIDE + 1, line(MoveRole::FloorLink, 15.0, 9.0, 0.0, LINK));
    s.insert(SIDE + 2, line(MoveRole::Cut, 15.0, 10.0, 0.0, FEED));
    says(&fixture(), &s, Check::LeadIn, "1 of 2 flat leads are straight");
    says(&fixture(), &s, Check::LeadOut, "1 of 2 flat leads are straight");
    // Called a cut, a link in the air still parts two walks at its corner.
    let mut s = good();
    s.truncate(AWAY);
    let cut = |x, y| line(MoveRole::Cut, x, y, 0.0, FEED);
    s.extend([cut(23.0, -25.0), cut(15.0, -25.0), cut(15.0, -11.0)]);
    let v = verdict(&fixture(), &made(&s), Check::LeadIn);
    assert!(matches!(&v, Verdict::Pass(w) if w.starts_with("1 walks; 0 of 1 flat")), "what cuts nothing is no walk: {v:?}");
}

/// A6: the one way into a closed pocket's level is through its stock and
/// owes no arc; the next one at that level has cleared floor to land on.
#[test]
fn a_closed_pocket_allows_one_descent_in_stock_a_level() {
    let mut f = fixture();
    f.part.wall = super::geom::rect(-30.0, -30.0, 30.0, 30.0);
    f.part.hole = Some(super::geom::rect(-15.0, -15.0, 15.0, 15.0));
    f.stock = ((-30.0, -30.0), (30.0, 30.0));
    let step = |x, y, z, role| line(role, x, y, z, FEED);
    // Half a turn of a helix of radius 2 about X-7 Y0, 2 mm down: 1 in pi.
    let half = |k: u32| Step { to: (if k % 2 == 1 { -9.0 } else { -5.0 }, 0.0, 10.0 - 2.0 * f64::from(k)), ..arc(MoveRole::Descent { in_air: false }, 0.0, 0.0, (-7.0, 0.0), true) };
    let (down, cut) = (MoveRole::Descent { in_air: false }, MoveRole::Cut);
    let mut s = vec![Step { role: None, rapid: true, ..line(cut, -5.0, 0.0, 12.0, 0.0) }, step(-5.0, 0.0, 10.0, down), half(1), half(2), half(3), half(4), half(5), step(0.0, 0.0, 0.0, cut)];
    passes(&f, &s, &[Check::DescentInAir]);
    let v = verdict(&f, &made(&s), Check::LeadIn);
    assert!(matches!(&v, Verdict::Pass(w) if w.starts_with("1 walks; 0 of 0 flat")), "{v:?}");
    s.extend([step(0.0, 0.0, 12.0, MoveRole::AwayLink), step(5.0, 5.0, 12.0, MoveRole::AwayLink), step(5.0, 5.0, 0.0, down), step(6.0, 5.0, 0.0, cut)]);
    says(&f, &s, Check::DescentInAir, "1 of 8");
    says(&f, &s, Check::LeadIn, "1 of 1 flat leads are straight");
}

/// The short lines of an upright quarter arc of radius `r` from height `h`
/// down onto `a` along `t`, from the top on, without `a` itself.
fn upright(a: (f64, f64), t: (f64, f64), r: f64, h: f64) -> Vec<(f64, f64, f64)> {
    let full = (1.0 - h / r).acos();
    (1..=12)
        .rev()
        .map(|k| {
            let q = full * f64::from(k) / 12.0;
            let s = r * q.sin();
            (a.0 - s * t.0, a.1 - s * t.1, r * (1.0 - q.cos()))
        })
        .collect()
}

fn risen() -> Fixture {
    let mut f = fixture();
    (f.asks.rise_in, f.asks.rise_out) = (Some(1.0), Some(1.0));
    f
}

/// The good lap with the upright arcs of `down` and `up` at its ends.
fn round(down: &[(f64, f64, f64)], up: &[(f64, f64, f64)]) -> Vec<Step> {
    let lap = good();
    let top = down[0];
    let mut s = vec![Step { to: (top.0, top.1, 12.0), ..lap[0] }, line(IN_AIR, top.0, top.1, top.2, 300.0)];
    s.extend(down[1..].iter().map(|p| line(IN_AIR, p.0, p.1, p.2, FEED)));
    s.push(line(IN_AIR, 18.0, -23.0, 0.0, FEED));
    s.extend(&lap[LEAD_IN..=LEAD_OUT]);
    s.extend(up.iter().map(|p| line(MoveRole::AwayLink, p.0, p.1, p.2, FEED)));
    let last = up[up.len() - 1];
    s.push(line(MoveRole::AwayLink, last.0, last.1, 12.0, LINK));
    s
}

/// Onto the lap's arc, which starts at X18 Y-23 to -X; and off it, at X23
/// Y-18 to -Y (read backwards: to +Y).
fn arcs(r: f64) -> [Vec<(f64, f64, f64)>; 2] {
    let mut up = upright((23.0, -18.0), (0.0, 1.0), r, r);
    up.reverse();
    [upright((18.0, -23.0), (-1.0, 0.0), r, r), up]
}

#[test]
fn an_upright_arc_ends_the_z_part_and_starts_the_next() {
    let [down, up] = arcs(1.0);
    let all = [Check::LeadIn, Check::LeadOut, Check::DescentInAir, Check::LinkClear, Check::PartClear, Check::Feeds];
    passes(&risen(), &round(&down, &up), &all);
    // Not asked, it is not judged.
    passes(&fixture(), &good(), &[Check::LeadIn, Check::LeadOut]);
    // A link 0.3 up, under the radius, comes down the arc's last part.
    let low = upright((18.0, -23.0), (-1.0, 0.0), 1.0, 0.3);
    let mut s = round(&low, &up);
    (s[0].to, s[1]) = ((26.0, -23.0, 0.3), line(MoveRole::FloorLink, low[0].0, -23.0, 0.3, LINK));
    passes(&risen(), &s, &all);
    // The upright arc at the link feed.
    let mut s = round(&down, &up);
    s[5].feed = LINK;
    says(&risen(), &s, Check::Feeds, "upright arc move 5");
}

#[test]
fn an_upright_arc_is_not_a_plunge_a_ramp_a_kink_another_plane_or_a_dip() {
    let [down, up] = arcs(1.0);
    let onto = |d: &[(f64, f64, f64)], words: &str| says(&risen(), &round(d, &up), Check::LeadIn, words);
    let off = |u: &[(f64, f64, f64)], words: &str| says(&risen(), &round(&down, u), Check::LeadOut, words);
    onto(&[(18.0, -23.0, 1.0)], "kink of 90.0 deg");
    off(&[(23.0, -18.0, 1.0)], "kink of 90.0 deg");
    onto(&[(19.0, -23.0, 1.0)], "kink of 45.0 deg");
    off(&[(23.0, -22.0, 0.3)], "off an upright arc");
    onto(&[(22.0, -23.0, 0.3)], "off an upright arc");
    // The right arc, stopped short and joined by a steep line.
    let mut short = down.clone();
    short.retain(|p| p.2 > 0.1);
    short.iter_mut().for_each(|p| p.0 -= 0.4);
    onto(&short, "kink");
    let turned = upright((18.0, -23.0), (-0.8, 0.6), 1.0, 1.0);
    onto(&turned, "out of the plane");
    // The way round: the arc comes from in front of the lead.
    onto(&upright((18.0, -23.0), (1.0, 0.0), 1.0, 1.0), "kink");
    onto(&upright((18.0, -23.0), (-1.0, 0.0), 2.0, 2.0), "off an upright arc");
    let mut dip = down.clone();
    dip.push((18.1, -23.0, -0.1));
    onto(&dip, "under the walk's height");
    let mut dip = vec![(23.0, -18.1, -0.1)];
    dip.extend(&up);
    off(&dip, "under the walk's height");
    // Over the arc the tool comes straight down.
    let mut s = round(&down, &up);
    (s[0].to.0, s[0].to.2) = (21.0, 3.0);
    says(&risen(), &s, Check::LeadIn, "straight down");
    // A straight run between the two arcs.
    let far: Vec<_> = down.iter().map(|p| (p.0 + 2.0, p.1, p.2)).collect();
    let mut s = round(&far, &up);
    let k = s.iter().position(|q| q.to == (18.0, -23.0, 0.0)).expect("the arc's start");
    s.insert(k, line(IN_AIR, 20.0, -23.0, 0.0, FEED));
    says(&risen(), &s, Check::LeadIn, "runs up to the arc");
}

/// DD5: a 0.2 mm skin on the floor round the part.
#[test]
fn a_thin_floor_skin_is_stock_to_land_on_and_to_drag_over() {
    let f = Fixture { rough: Some(Rough { skin: 0.2, side: 0.0 }), asks: Asks { min_radius: None, ..fixture().asks }, ..fixture() };
    passes(&f, &good(), &[Check::PartClear, Check::AreaLeft, Check::Load, Check::DescentInAir, Check::LinkClear, Check::LeadIn, Check::LeadOut]);
    // Down on the skin beside the part.
    let mut s = good();
    (s[0].to, s[DOWN].to) = ((15.0, -5.0, 12.0), (15.0, -5.0, 0.0));
    s.remove(LEAD_IN);
    says(&f, &s, Check::DescentInAir, "0.20 mm of it");
    // A link over the next side's skin: lifted 0.1 it drags, 0.3 it is clear.
    for (lift, drags) in [(0.1, true), (0.3, false)] {
        let mut s = good();
        s.truncate(5);
        let link = |x, y, z| line(MoveRole::FloorLink, x, y, z, LINK);
        s.extend([link(10.0, 15.0, lift), link(-10.0, 15.0, lift)]);
        let v = verdict(&f, &made(&s), Check::LinkClear);
        assert_eq!(matches!(v, Verdict::Fail(_)), drags, "lift {lift}: {v:?}");
    }
    // The skin of a side never cut is an area left.
    let mut s = good();
    s.truncate(8);
    says(&f, &s, Check::AreaLeft, "reachable stock left");
}

/// DF: a straight lead passes when a warning names it, and only then; the
/// count must be the path's; and few enough of them.
#[test]
fn a_straight_lead_needs_its_warning_and_must_stay_rare() {
    let want = Want { radius: Some(1.8), rise: Some(1.0), limit: 0.2, none: 0.01, widest: 10.0 };
    // Along Y, X`k`, far over the 20 mm part or (`k` 0) up against it.
    let plain = |from: usize, n: usize| -> Vec<Plain> {
        let y = |k: usize| if k == 0 { -15.0 } else { 40.0 };
        (from..from + n).map(|k| Plain { at: k, run: vec![(k as f64, y(k)), (k as f64, y(k) + 5.0)], end: ((k as f64, y(k)), (0.0, if k == 0 { -1.0 } else { 1.0 })), why: "no arc".into() }).collect()
    };
    let name = |p: &[Plain], upright| -> Vec<Named> { p.iter().map(|p| Named { onto: true, upright, at: (p.run[0].0, p.run[0].1 + 2.0), why: "over the load".into() }).collect() };
    let read = |flat: &[Plain], up: &[Plain]| Read { walks: 20, owed: 20, owed_upright: 20, plain: flat.to_vec(), plain_upright: up.to_vec(), ..Read::default() };
    let f = fixture();
    let fails = |r: &Read, named: &[Named], words: &str| {
        let v = judge(&f, r, &want, named, true);
        assert!(matches!(&v, Verdict::Fail(w) if w.contains(words)), "wants '{words}': {v:?}");
    };
    let (one, two, three) = (plain(1, 1), plain(1, 2), plain(1, 3));
    let said = judge(&f, &read(&two, &[]), &want, &name(&two, false), true);
    assert!(matches!(&said, Verdict::Pass(w) if w.contains("2 of 20 flat leads are straight (10%)") && w.contains("clear of the walls, over the load")), "{said:?}");
    fails(&read(&two, &[]), &name(&one, false), "no warning names the one at move 2");
    fails(&read(&one, &[]), &name(&two, false), "the warnings name 2");
    fails(&read(&[], &one), &name(&one, false), "the warnings name 1");
    fails(&read(&[], &one), &[], "upright leads are straight (5%); no warning");
    fails(&read(&two, &[]), &name(&two, false).into_iter().map(|n| Named { onto: false, ..n }).collect::<Vec<_>>(), "no warning names");
    fails(&read(&three, &[]), &name(&three, false), "10% at most");
    // DG: no wall may stop a lead that the least turn leaves room for. Away
    // from the part's face at X0 Y-15 both arcs would start inside r.
    let wall = plain(0, 1);
    fails(&read(&wall, &[]), &name(&wall, false), "1 for a wall, where the least turn leaves room");
    fails(&read(&[], &wall), &name(&wall, true), "1 for a wall, where the least turn leaves room");
    // A wider lead than the least turn has no such promise.
    let wide = Want { radius: Some(1.9), rise: None, ..want };
    let v = judge(&f, &read(&wall, &[]), &wide, &name(&wall, false), true);
    assert!(matches!(&v, Verdict::Pass(w) if w.contains("a wall is in the arc's way")), "{v:?}");
    // The places are the path's own: a lap whose one lead-in is straight.
    let mut s = good();
    s[LEAD_IN] = line(MoveRole::Lead, 15.0, -20.0, 0.0, FEED);
    let mut m = made(&s);
    m.named = vec![Named { onto: true, upright: false, at: (16.5, -21.5), why: "a test".into() }];
    let v = verdict(&fixture(), &m, Check::LeadIn);
    assert!(matches!(&v, Verdict::Fail(w) if w.contains("all named; 10% at most")), "{v:?}");
    m.named[0].at = (0.0, 0.0);
    let v = verdict(&fixture(), &m, Check::LeadIn);
    assert!(matches!(&v, Verdict::Fail(w) if w.contains("no warning names")), "{v:?}");
}

/// DG: a lead arc may be tighter than the least turn, a pass may not,
/// whatever it is called and however like a lead it looks.
#[test]
fn the_least_turn_binds_the_passes_and_not_the_leads() {
    let ask = |turn, lead| Fixture { asks: Asks { min_radius: Some(turn), lead_in: lead, lead_out: lead, ..fixture().asks }, ..fixture() };
    passes(&ask(3.3, Some(3.0)), &good(), &[Check::MinRadius, Check::LeadIn, Check::LeadOut]);
    // No lead asked: the same arc is a turn like any other.
    says(&ask(3.3, None), &good(), Check::MinRadius, "3.300 asked");
    // A tight corner in the lap, of the lead's own radius, by any name.
    for role in [MoveRole::Cut, MoveRole::Lead] {
        let mut s = good();
        s[SIDE].to.1 = 12.0;
        s[SIDE + 1] = arc(role, 12.0, 15.0, (12.0, 12.0), true);
        says(&ask(3.3, Some(3.0)), &s, Check::MinRadius, "3.300 asked");
    }
    // A lap's end that turns on past a quarter is a pass, no lead.
    let mut s = good();
    s[LEAD_OUT] = arc(MoveRole::Lead, 20.0, -21.0, (20.0, -18.0), false);
    s[AWAY] = line(MoveRole::AwayLink, 15.0, -25.0, 0.0, LINK);
    says(&ask(3.3, Some(3.0)), &s, Check::MinRadius, "3.300 asked");
    says(&ask(3.3, Some(3.0)), &s, Check::LeadOut, "180.0 deg is a pass");
}
