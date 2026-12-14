//! The way on and off a walk (decision DD1-DD4, DD6), read off the moves
//! and the stock, never off what a move is called. A walk is a run of feed
//! at one height that cuts. Onto it: the Z part ends (clear of stock:
//! `cut`'s job) where a tangent arc starts; the engagement starts from
//! nothing, at the soonest on that arc, and stays in the target on it. Off
//! it: the same, read backwards. With a vertical radius asked, the Z part
//! ends in an upright arc that runs out along the tangent of the flat one.
//! Provenance: a tangent arc on and off the cut is handbook practice;
//! elementary plane geometry; the laws are the plan's.

use super::cut::{CutLog, Use, pieces};
use super::geom::P2;
use super::shape::sharpest;
use camcraft_app::cl::{MoveKind, Toolpath};

/// Two moves run into each other within this angle (degrees).
pub const TANGENT: f64 = 5.0;
/// Over this angle (degrees) a joint in the air ends one walk and starts
/// the next: a pass that runs off the stock and on again keeps its line.
const KINK: f64 = 30.0;
/// An arc that turns less (degrees) is a straight lead.
const LEAST_SWEEP: f64 = 85.0;
/// An arc that turns more (degrees) is a pass: a quarter turn is what a
/// lead is asked for, no more and, short of a warning, no less.
const MOST_SWEEP: f64 = 95.0;
/// How far (mm) the short lines of an upright arc may stand off it: the
/// 0.01 mm chord tolerance and the micron lattice of the posted words.
const CHORD: f64 = 0.012;

/// What a lead is held to.
#[derive(Clone, Copy, Debug)]
pub struct Want {
    pub radius: Option<f64>,
    /// The vertical radius.
    pub rise: Option<f64>,
    /// The most the arc may engage (ae/D), margin and all.
    pub limit: f64,
    /// An engagement under this is none: one cell of rim (ae/D).
    pub none: f64,
    /// With no radius asked, a wider arc is a pass.
    pub widest: f64,
}

/// A move as a lead is read: as it is, or run backwards.
#[derive(Clone, Debug)]
struct Leg {
    at: usize,
    pts: Vec<[f64; 3]>,
    /// The centre, the radius and the turn (degrees, left positive).
    arc: Option<(P2, f64, f64)>,
    /// The engagement at its start, and the most along it.
    first: f64,
    peak: f64,
    rapid: bool,
}

impl Leg {
    fn of(path: &Toolpath, log: &CutLog, at: usize, back: bool) -> Self {
        let m = &path.moves[at];
        let segs = m.segments3(0.0005);
        let mut pts: Vec<[f64; 3]> = vec![[m.from.x, m.from.y, m.from.z]];
        pts.extend(segs.iter().map(|(_, b)| [b.x, b.y, b.z]));
        let load = &log.loads[at];
        let mut first = load.first().copied().unwrap_or(0.0);
        let mut sign = 1.0;
        if back {
            pts.reverse();
            first = load.last().copied().unwrap_or(0.0);
            sign = -1.0;
        }
        let arc = m.arc.filter(|a| a.plane.is_xy()).map(|a| {
            let c = (a.center.x, a.center.y);
            let r = (m.from.x - c.0).hypot(m.from.y - c.1);
            let len: f64 = segs.iter().map(|(p, q)| (q.x - p.x).hypot(q.y - p.y)).sum();
            (c, r, sign * if a.ccw { 1.0 } else { -1.0 } * (len / r).to_degrees())
        });
        Leg { at, pts, arc, first, peak: load.iter().copied().fold(0.0, f64::max), rapid: m.kind == MoveKind::Rapid }
    }

    /// The direction at its start (`end` false) or its end.
    fn heading(&self, end: bool) -> Option<P2> {
        if let Some((c, _, turn)) = self.arc {
            let p = if end { self.pts[self.pts.len() - 1] } else { self.pts[0] };
            return unit(if turn > 0.0 { (c.1 - p[1], p[0] - c.0) } else { (p[1] - c.1, c.0 - p[0]) });
        }
        let (a, b) = (self.pts[0], self.pts[self.pts.len() - 1]);
        unit((b[0] - a[0], b[1] - a[1]))
    }
}

fn unit(d: P2) -> Option<P2> {
    let l = d.0.hypot(d.1);
    (l > 1e-9).then(|| (d.0 / l, d.1 / l))
}

/// The angle (degrees) between the end of `a` and the start of `b`.
fn joint(a: &Leg, b: &Leg) -> f64 {
    match (a.heading(true), b.heading(false)) {
        (Some(t), Some(u)) => (t.0 * u.0 + t.1 * u.1).clamp(-1.0, 1.0).acos().to_degrees(),
        _ => 180.0,
    }
}

/// A run of feed at one height that cuts, `first..=last`, and the moves in
/// the air before and after it, up to its neighbours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Walk {
    pub from: usize,
    pub first: usize,
    pub last: usize,
    pub to: usize,
}

/// The walks: the runs of [`Use::Cut`], parted at every other move and at
/// a kink in the air.
pub fn walks(path: &Toolpath, uses: &[Use], log: &CutLog, none: f64) -> Vec<Walk> {
    let mut parts: Vec<(usize, usize, bool)> = Vec::new();
    for i in (0..uses.len()).filter(|&i| uses[i] == Use::Cut) {
        let cuts = log.loads[i].iter().any(|&l| l > none);
        let on = parts.last().is_some_and(|w| w.1 + 1 == i) && {
            let (a, b) = (Leg::of(path, log, i - 1, false), Leg::of(path, log, i, false));
            let in_air = b.first <= none && log.loads[i - 1].last().is_none_or(|&l| l <= none);
            !(in_air && joint(&a, &b) > KINK)
        };
        match parts.last_mut() {
            Some(w) if on => (w.1, w.2) = (i, w.2 || cuts),
            _ => parts.push((i, i, cuts)),
        }
    }
    let free = |i: usize| uses.get(i) == Some(&Use::Cut) && log.loads[i].iter().all(|&l| l <= none);
    let cutting = parts.into_iter().filter(|w| w.2);
    cutting
        .map(|(first, last, _)| Walk {
            from: first - (0..first).rev().take_while(|&i| free(i)).count(),
            first,
            last,
            to: last + (last + 1..uses.len()).take_while(|&i| free(i)).count(),
        })
        .collect()
}

/// A turn tighter than this (mm) in the air is a link's corner, where no
/// radius is asked (unproven limit).
pub const SHARP: f64 = 1.0;

/// The links that are called cuts: each stretch of level feed over `least`
/// mm that cuts nothing and turns tighter than `sharp`; the move it ends
/// in, and its length.
pub fn idle(path: &Toolpath, uses: &[Use], log: &CutLog, none: f64, least: f64, sharp: f64) -> Vec<(usize, f64)> {
    let (mut out, mut run): (_, Vec<P2>) = (Vec::new(), Vec::new());
    let mut end = |run: &mut Vec<P2>, i: usize| {
        let len: f64 = run.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum();
        if len > least && sharpest(run, sharp).is_some() {
            out.push((i, len));
        }
        run.clear();
    };
    for (i, m) in path.moves.iter().enumerate() {
        if uses[i] != Use::Cut {
            end(&mut run, i);
            continue;
        }
        for (k, (a, b)) in pieces(m).into_iter().enumerate() {
            if log.loads[i].get(k).is_some_and(|&l| l > none) {
                end(&mut run, i);
                continue;
            }
            if run.is_empty() {
                run.push((a[0], a[1]));
            }
            run.push((b[0], b[1]));
        }
    }
    end(&mut run, path.moves.len());
    out
}

/// A lead that is not the arc asked for: a straight one, which a warning
/// must name (DF), or one that nothing excuses.
#[derive(Clone, Debug)]
enum No {
    Straight(String),
    Wrong(String),
}

/// A straight lead, flat or upright: the move at the walk's end, where it
/// runs, and what it is in place of the arc.
#[derive(Clone, Debug)]
pub struct Plain {
    pub at: usize,
    pub run: Vec<P2>,
    /// Where the arc asked for would end, and the heading there (read
    /// backwards for a lead off the walk).
    pub end: (P2, P2),
    pub why: String,
}

/// What the leads of a path come to.
#[derive(Clone, Debug, Default)]
pub struct Read {
    pub walks: usize,
    /// The flat arcs owed, and the upright ones: walks with a Z part.
    pub owed: usize,
    pub owed_upright: usize,
    /// The cutting move at the walk's end, and why its lead is wrong.
    pub bad: Vec<(usize, String)>,
    pub plain: Vec<Plain>,
    pub plain_upright: Vec<Plain>,
    /// The moves of the good flat arcs; those with what runs up to them; the
    /// moves of the upright ones.
    pub flat: Vec<usize>,
    pub arcs: Vec<usize>,
    pub upright: Vec<usize>,
}

/// The lead onto (`onto`) or off each walk. After a descent in material no
/// lead onto is owed (A6).
pub fn read(path: &Toolpath, uses: &[Use], log: &CutLog, onto: bool, want: &Want) -> Read {
    let mut out = Read::default();
    for w in walks(path, uses, log, want.none) {
        let (a, b) = if onto { (w.from, w.last) } else { (w.first, w.to) };
        out.walks += 1;
        if onto && after_entry(uses, log, a, want.none) {
            continue;
        }
        out.owed += 1;
        let mut legs: Vec<Leg> = (a..=b).map(|i| Leg::of(path, log, i, !onto)).collect();
        // The Z part, the move next to the walk first.
        let z = |i: &usize| matches!(uses[*i], Use::Descent | Use::Lift | Use::Rapid);
        let beside: Vec<Leg> = if onto {
            (0..a).rev().take_while(z).map(|i| Leg::of(path, log, i, false)).collect()
        } else {
            legs.reverse();
            (b + 1..uses.len()).take_while(z).map(|i| Leg::of(path, log, i, true)).collect()
        };
        let edge = if onto { w.first } else { w.last };
        let run = |l: &[Leg]| l.iter().flat_map(|l| &l.pts).map(|p| (p[0], p[1])).collect();
        let end = |l: &Leg| ((l.pts[0][0], l.pts[0][1]), l.heading(false).unwrap_or((1.0, 0.0)));
        let cut = legs.iter().position(|l| l.at == edge).unwrap_or(0);
        let mut gap = false;
        match flat(&legs, want) {
            Ok((from, to)) => {
                // A level link runs into the arc along its tangent.
                let next = if onto { a.checked_sub(1) } else { Some(b + 1) };
                if let Some(l) = next.filter(|&i| uses.get(i) == Some(&Use::Link)).map(|i| Leg::of(path, log, i, !onto)) {
                    let kink = joint(&l, &legs[0]);
                    let len = l.pts.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>();
                    if want.radius.is_some() && kink > TANGENT + (4.0 * CHORD / len.max(0.2)).to_degrees() {
                        out.bad.push((edge, format!("a link meets the arc with a kink of {kink:.1} deg")));
                    }
                }
                out.flat.extend(legs[from..=to].iter().map(|l| l.at));
                out.arcs.extend(legs[..=to].iter().map(|l| l.at));
                gap = from > 0;
            }
            Err(No::Wrong(why)) => out.bad.push((edge, why)),
            Err(No::Straight(why)) => {
                let c = legs.iter().position(|l| l.peak > want.none).unwrap_or(0);
                out.plain.push(Plain { at: edge, run: run(&legs[..=c]), end: end(&legs[cut]), why });
            }
        }
        let Some(r) = want.rise.filter(|_| !beside.is_empty()) else { continue };
        out.owed_upright += 1;
        match upright(&legs[0], &beside, r) {
            Ok(_) if gap => out.bad.push((edge, "a straight between the Z part and the arc".into())),
            Ok(up) => out.upright.extend(up),
            Err(No::Wrong(why)) => out.bad.push((edge, why)),
            Err(No::Straight(why)) => out.plain_upright.push(Plain { at: edge, run: run(&beside[..1]), end: end(&legs[0]), why }),
        }
    }
    out
}

/// Does the walk from move `a` come straight off the way into a closed
/// pocket (A6), the bore's own last orbit between them or not?
fn after_entry(uses: &[Use], log: &CutLog, a: usize, none: f64) -> bool {
    let orbit = (0..a).rev().take_while(|&i| uses[i] == Use::Cut && log.loads[i].iter().all(|&l| l <= none)).count();
    (0..a - orbit).rev().take_while(|&i| uses[i] == Use::Descent).any(|i| log.entries.contains(&i))
}

/// The flat arc of the walk `legs`, its first and last leg, or why there
/// is none that will do.
fn flat(legs: &[Leg], want: &Want) -> Result<(usize, usize), No> {
    if legs[0].first > want.none && legs[0].arc.is_some() {
        return Err(No::Wrong(format!("the walk starts {:.1}% engaged, not clear of the stock", 100.0 * legs[0].first)));
    }
    let Some(c) = legs.iter().position(|l| l.peak > want.none) else { return Err(No::Wrong("the walk cuts nothing".into())) };
    let mut why = None;
    let mut k = c + 1;
    while k > 0 {
        k -= 1;
        let Some((center, r, _)) = legs[k].arc else { continue };
        // One arc may be posted in pieces.
        let same = |l: &Leg| l.arc.is_some_and(|(o, _, _)| (o.0 - center.0).hypot(o.1 - center.1) < 0.002);
        let from = (0..k).rev().take_while(|&i| same(&legs[i])).last().unwrap_or(k);
        let to = (k + 1..legs.len()).take_while(|&i| same(&legs[i])).last().unwrap_or(k);
        let turn: f64 = legs[from..=to].iter().filter_map(|l| l.arc).map(|a| a.2).sum();
        let peak = legs[from..=to].iter().map(|l| l.peak).fold(0.0, f64::max);
        let kink = (from..to.max(c)).chain((to >= c && to + 1 < legs.len()).then_some(to)).map(|i| joint(&legs[i], &legs[i + 1])).fold(0.0, f64::max);
        let fault = match want.radius {
            Some(w) if (r - w).abs() > 0.01 => Some(No::Straight(format!("an arc of radius {r:.3}, {w:.3} asked"))),
            None if r > want.widest => Some(No::Straight(format!("a pass of radius {r:.3}, no lead arc"))),
            _ if to + 1 == legs.len() => Some(No::Wrong("an arc with no pass behind it".into())),
            _ if kink > TANGENT => Some(No::Wrong(format!("an arc {kink:.1} deg off the cut's tangent"))),
            _ if turn.abs() > MOST_SWEEP => Some(No::Wrong(format!("an arc of {:.1} deg is a pass, no lead", turn.abs()))),
            // (The whole disc is clear at the arc's start if what came there
            // met nothing: the checks of the Z parts and of the links.)
            _ if from > 0 && want.radius.is_some() => Some(No::Wrong("a cut runs up to the arc in the air".into())),
            _ if peak > want.limit => Some(No::Wrong(format!("the arc engages {:.1}%, {:.1}% allowed", 100.0 * peak, 100.0 * want.limit))),
            _ if turn.abs() < LEAST_SWEEP => Some(No::Straight(format!("an arc of {:.1} deg, 90 asked", turn.abs()))),
            _ => return Ok((from, to)),
        };
        why = why.or(fault);
        k = from;
    }
    Err(why.unwrap_or_else(|| No::Straight("no arc before the first contact".into())))
}

/// Does the Z part `beside` (the move next to the walk first) come down an
/// upright arc of radius `r` onto the start of `arc`? Its moves, or why
/// not. A walk reached at its own height has no Z part: nothing to judge.
fn upright(arc: &Leg, beside: &[Leg], r: f64) -> Result<Vec<usize>, No> {
    let a = arc.pts[0];
    along_arc(arc, beside, r).map_err(|why| {
        // Up to the radius, or the crest of the link, in one line?
        let l = &beside[0];
        let top = l.pts[0];
        let (up, under) = (top[2] - a[2], l.pts.iter().any(|p| p[2] < a[2] - CHORD));
        let crest = beside.get(1).is_none_or(|n| n.pts[0][2] <= top[2] + CHORD);
        if l.arc.is_none() && !under && up > CHORD && (up >= r - CHORD || crest) { No::Straight(format!("in one line, {why}")) } else { No::Wrong(why) }
    })
}

/// [`upright`]'s reading of the arc alone.
fn along_arc(arc: &Leg, beside: &[Leg], r: f64) -> Result<Vec<usize>, String> {
    let (a, Some(t)) = (arc.pts[0], arc.heading(false)) else { return Err("an arc with no direction".into()) };
    let (mut top, mut moves) = (0.0f64, Vec::new());
    for (n, l) in beside.iter().enumerate() {
        if l.rapid && top >= r - CHORD {
            return Ok(moves); // how the tool comes to the arc's top is free
        }
        // Backwards, away from the walk.
        for w in l.pts.windows(2).rev() {
            let (q, p) = (w[1], w[0]);
            let (hq, hp) = (q[2] - a[2], p[2] - a[2]);
            if hp.min(hq) < -CHORD {
                return Err(format!("the Z part goes {:.3} mm under the walk's height", -hp.min(hq)));
            }
            if hp < top - CHORD {
                return Ok(moves); // over the crest of a link: its other end
            }
            top = top.max(hp);
            if n == 0 && hq.abs() < 1e-6 && hp > 1e-6 {
                let run = (q[0] - p[0]) * t.0 + (q[1] - p[1]) * t.1;
                let slope = hp.atan2(run).to_degrees();
                let chord = (1.0 - CHORD / r).clamp(-1.0, 1.0).acos().to_degrees();
                if slope > chord + TANGENT {
                    return Err(format!("the Z part meets the arc with a kink of {slope:.1} deg"));
                }
            }
            if hq < r - CHORD && !moves.contains(&l.at) {
                moves.push(l.at);
            }
            if top <= CHORD {
                continue;
            }
            for k in 0..=8 {
                let s = f64::from(k) / 8.0;
                let [x, y, h] = [0, 1, 2].map(|i| q[i] + (p[i] - q[i]) * s - a[i]);
                let (behind, beside) = (-(x * t.0 + y * t.1), (x * t.1 - y * t.0).abs());
                if beside > CHORD {
                    return Err(format!("the Z part stands {beside:.3} mm out of the plane of the arc's tangent"));
                }
                if h < r {
                    let off = (behind.hypot(r - h) - r).abs().max(-behind);
                    if off > CHORD {
                        return Err(format!("the Z part is {off:.3} mm off an upright arc of radius {r:.3}, {h:.3} mm up"));
                    }
                } else if (behind - r).abs() > CHORD {
                    return Err(format!("the Z part does not come straight down over its arc ({:.3} mm off)", (behind - r).abs()));
                }
            }
        }
    }
    Ok(moves)
}
