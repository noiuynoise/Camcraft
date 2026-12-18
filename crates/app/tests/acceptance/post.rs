//! The verdict on the posted program: nothing holds the post, and the
//! program is the path, move for move.
//! Provenance: our own acceptance law; RS-274 arc words.

use super::check::{Verdict, place};
use super::fixture::Fixture;
use super::run::{Made, NcMove};
use camcraft_app::cl::{MoveKind, Toolpath};

pub fn judge(f: &Fixture, m: &Made) -> Verdict {
    let held: Vec<&String> = m.warnings.iter().filter(|(_, b)| *b).map(|(w, _)| w).collect();
    match (&m.post, held.first()) {
        (_, Some(w)) => Verdict::Fail(format!("{} warnings hold the post, the first: {w}", held.len())),
        (Err(why), None) => Verdict::Fail(format!("the post gate refuses: {}", why.lines().next().unwrap_or(""))),
        (Ok(nc), None) => match nc_fault(f, &m.path, nc) {
            Some(why) => Verdict::Fail(why),
            None => Verdict::Pass(format!("{} posted moves are the path's own", nc.len())),
        },
    }
}

/// How far (mm) a posted place may stand off the path's: the words' lattice.
const WORD: f64 = 0.002;

/// Where the posted program leaves the path. The two must match one to one,
/// rapids and arcs with their centre and sense too. Over the stock the
/// program may add rapids of its own before the path and after it.
pub fn nc_fault(f: &Fixture, path: &Toolpath, nc: &[NcMove]) -> Option<String> {
    let over = |n: &&NcMove| n.rapid && n.to[2] >= f.top;
    let lead = nc.iter().take_while(over).count();
    // Of the rapids over the stock, those that are not the path's own.
    let first = (0..=lead).find(|&k| nc.get(k).zip(path.moves.first()).is_some_and(|(n, m)| off(m, n).is_none())).unwrap_or(lead);
    for (i, m) in path.moves.iter().enumerate() {
        let Some(n) = nc.get(first + i) else { return Some(format!("path move {i} to {} Z{:.3} is not in the posted program", place((m.to.x, m.to.y)), m.to.z)) };
        if let Some(why) = off(m, n) {
            return Some(format!("path move {i} to {} Z{:.3} is posted as another move: {why} ({n:?})", place((m.to.x, m.to.y)), m.to.z));
        }
    }
    let rest = &nc[first + path.moves.len()..];
    rest.iter().find(|n| !over(n)).map(|n| format!("{} posted moves are not the path's, the first: {n:?}", rest.len()))
}

/// What sets the posted `n` apart from the path's `m`.
fn off(m: &camcraft_app::cl::Move, n: &NcMove) -> Option<&'static str> {
    let rapid = m.kind == MoveKind::Rapid;
    if n.rapid != rapid {
        return Some("rapid for feed, or feed for rapid");
    }
    if (n.to[0] - m.to.x).hypot(n.to[1] - m.to.y).max((n.to[2] - m.to.z).abs()) > WORD {
        return Some("another place");
    }
    if !rapid && m.feed.is_none_or(|v| (v - n.feed).abs() > 0.5) {
        return Some("another feed");
    }
    match (m.arc, n.arc) {
        (None, None) => None,
        (Some(a), Some((c, ccw))) if a.ccw == ccw && (a.center.x - c.0).hypot(a.center.y - c.1) <= 2.0 * WORD => None,
        (Some(_), Some(_)) => Some("another arc"),
        _ => Some("an arc for a line, or a line for an arc"),
    }
}
