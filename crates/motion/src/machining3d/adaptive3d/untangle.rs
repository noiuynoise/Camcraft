//! A fine level planned again (the stop-short retry) is kept clear of the
//! walks already cut at that level. The planner starts the replan afresh:
//! it does not know the first plan's walks, so a replan run can cross one
//! in XY at the shared depth, which the program verifier refuses (law (a),
//! Feed-Feed crossings). Each replan run (the moves between two rapids) is
//! cut from after its last crossing with any walk already kept at the
//! level, and the piece left is entered by a plunge from the slab top: the
//! crossing point lies on a kept walk, so the column over it was swept.
//! A run whose last crossing is not on the plane (a helix in) is dropped.
//!
//! Provenance: our own design (the 3D adaptive roughing design); the
//! steered planner trims its own passes the same way ("cut from after the
//! last crossing"). The crossing test is the textbook segment intersection
//! by orientation (O'Rourke, "Computational Geometry in C"), here read
//! inclusively so a touch counts too, bucketed in a uniform grid
//! (Franklin 1989). No vendor material consulted.

use std::collections::HashMap;

use crate::cl::{Move, MoveKind, RoleSpan, Toolpath};
use crate::geo2d::Point2;
use crate::geometry::Point3;

use super::join::append;
use super::stock::ON_PLANE_TOL;

/// Chord tolerance for arcs read as polylines (mm).
const CHORD_TOL: f64 = 0.002;

/// Grid cell of the crossing buckets (mm).
const CELL: f64 = 1.0;

/// A chord spanning more cells than this per axis is tested against every
/// chord rather than filed (a long link must not flood the grid).
const WIDE: i64 = 64;

/// What [`untangle`] did to a replan.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Untangled {
    /// Runs cut from after their last crossing.
    pub trimmed: usize,
    /// Runs dropped whole (no piece left on the plane).
    pub dropped: usize,
}

/// The feed chords that cut at `z`, bucketed for crossing tests.
struct Walks {
    cells: HashMap<(i64, i64), Vec<usize>>,
    wide: Vec<usize>,
    chords: Vec<(Point2, Point2)>,
}

fn cell_of(v: f64) -> i64 {
    (v / CELL).floor() as i64
}

fn orient(a: Point2, b: Point2, c: Point2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

fn on_box(a: Point2, b: Point2, p: Point2) -> bool {
    p.x >= a.x.min(b.x) && p.x <= a.x.max(b.x) && p.y >= a.y.min(b.y) && p.y <= a.y.max(b.y)
}

/// Do the segments meet, touches and collinear overlaps included?
fn meet(a0: Point2, a1: Point2, b0: Point2, b1: Point2) -> bool {
    let (o1, o2) = (orient(a0, a1, b0), orient(a0, a1, b1));
    let (o3, o4) = (orient(b0, b1, a0), orient(b0, b1, a1));
    if ((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0)) && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0)) {
        return true;
    }
    (o1 == 0.0 && on_box(a0, a1, b0)) || (o2 == 0.0 && on_box(a0, a1, b1)) || (o3 == 0.0 && on_box(b0, b1, a0)) || (o4 == 0.0 && on_box(b0, b1, a1))
}

/// Does move `m` cut at the plane `z` (a Feed or Plunge whose Z range
/// reaches it)?
fn at_plane(m: &Move, z: f64) -> bool {
    m.kind != MoveKind::Rapid && m.from.z.min(m.to.z) <= z + ON_PLANE_TOL && m.from.z.max(m.to.z) >= z - ON_PLANE_TOL
}

impl Walks {
    fn new() -> Self {
        Walks { cells: HashMap::new(), wide: Vec::new(), chords: Vec::new() }
    }

    fn span(a: Point2, b: Point2) -> (i64, i64, i64, i64) {
        (cell_of(a.x.min(b.x)), cell_of(a.y.min(b.y)), cell_of(a.x.max(b.x)), cell_of(a.y.max(b.y)))
    }

    fn add_move(&mut self, m: &Move, z: f64) {
        if !at_plane(m, z) {
            return;
        }
        for (a, b) in m.chords(CHORD_TOL) {
            let k = self.chords.len();
            self.chords.push((a, b));
            let (x0, y0, x1, y1) = Self::span(a, b);
            if x1 - x0 > WIDE || y1 - y0 > WIDE {
                self.wide.push(k);
                continue;
            }
            for ix in x0..=x1 {
                for iy in y0..=y1 {
                    self.cells.entry((ix, iy)).or_default().push(k);
                }
            }
        }
    }

    fn add(&mut self, path: &Toolpath, z: f64) {
        for m in &path.moves {
            self.add_move(m, z);
        }
    }

    fn crosses(&self, m: &Move, z: f64) -> bool {
        if !at_plane(m, z) {
            return false;
        }
        let hit = |k: &usize, a: Point2, b: Point2| {
            let (c, d) = self.chords[*k];
            meet(a, b, c, d)
        };
        for (a, b) in m.chords(CHORD_TOL) {
            if self.wide.iter().any(|k| hit(k, a, b)) {
                return true;
            }
            let (x0, y0, x1, y1) = Self::span(a, b);
            if x1 - x0 > WIDE || y1 - y0 > WIDE {
                if (0..self.chords.len()).any(|k| hit(&k, a, b)) {
                    return true;
                }
                continue;
            }
            for ix in x0..=x1 {
                for iy in y0..=y1 {
                    if self.cells.get(&(ix, iy)).is_some_and(|v| v.iter().any(|k| hit(k, a, b))) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// Moves `from..to` of `src` as a path of their own, entered by `lead`
/// (prepended), with the role spans clipped and shifted.
fn piece(src: &Toolpath, from: usize, to: usize, lead: Option<Move>) -> Toolpath {
    let shift = usize::from(lead.is_some());
    let mut moves: Vec<Move> = lead.into_iter().collect();
    moves.extend_from_slice(&src.moves[from..to]);
    let mut out = Toolpath::new(moves);
    if to > from {
        out.roles = src
            .roles
            .iter()
            .filter(|s| s.last >= from && s.first < to)
            .map(|s| RoleSpan { first: s.first.max(from) - from + shift, last: s.last.min(to - 1) - from + shift, role: s.role })
            .collect();
    }
    out
}

/// `more`, a replan of the level `z`, with every run cut clear of the
/// walks of `prior` already cut there (see the module doc). `slab_top` is
/// where a trimmed piece's plunge starts, `link_z` the plane its links
/// cross at, `plunge_feed` the plunge's feed.
pub fn untangle(prior: &Toolpath, more: Toolpath, z: f64, slab_top: f64, link_z: f64, plunge_feed: Option<f64>) -> (Toolpath, Untangled) {
    let mut walks = Walks::new();
    walks.add(prior, z);
    let n = more.moves.len();
    // The runs: the moves between rapids.
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut i = 0;
    while i < n {
        if more.moves[i].kind == MoveKind::Rapid {
            i += 1;
            continue;
        }
        let s = i;
        while i < n && more.moves[i].kind != MoveKind::Rapid {
            i += 1;
        }
        runs.push((s, i));
    }
    let last_cross = |walks: &Walks, (s, e): (usize, usize)| (s..e).rev().find(|&k| walks.crosses(&more.moves[k], z));
    if runs.iter().all(|r| last_cross(&walks, *r).is_none()) {
        return (more, Untangled::default());
    }
    // Index records other than roles cannot be cut through; a replan
    // carrying any is dropped whole (the adaptive planners emit none).
    if !(more.cycles.is_empty() && more.comps.is_empty() && more.threads.is_empty() && more.probes.is_empty()) {
        return (Toolpath::new(Vec::new()), Untangled { trimmed: 0, dropped: runs.len() });
    }
    let mut done = Untangled::default();
    let mut out = Toolpath::new(Vec::new());
    for (s, e) in runs {
        let kept = match last_cross(&walks, (s, e)) {
            None => piece(&more, s, e, None),
            Some(k) => {
                let at = more.moves[k].to;
                let on_plane = (at.z - z).abs() <= ON_PLANE_TOL;
                let cuts_after = more.moves[k + 1..e].iter().any(|m| m.kind == MoveKind::Feed && (m.from.z - z).abs() <= ON_PLANE_TOL && (m.to.z - z).abs() <= ON_PLANE_TOL && m.from != m.to);
                if !on_plane || !cuts_after {
                    done.dropped += 1;
                    continue;
                }
                done.trimmed += 1;
                let top = Point3::new(at.x, at.y, slab_top.max(at.z));
                let lead = (top != at).then(|| Move::new(MoveKind::Plunge, top, at, plunge_feed));
                piece(&more, k + 1, e, lead)
            }
        };
        walks.add(&kept, z);
        out = append(out, kept, link_z);
    }
    out.notes = more.notes;
    (out, done)
}
