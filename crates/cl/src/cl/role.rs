//! Per-move roles: which moves of a path are a cut, a lead, a floor or
//! away link, or a descent. Provenance: our own design notes, 2D
//! Adaptive plan 3.2. A role is stated by the emitter, never inferred.

/// What one move is FOR, so the verifier can tell a feed link from a
/// feed cut. `Descent.in_air` is true when the descent runs in free air.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveRole {
    Cut,
    Lead,
    FloorLink,
    AwayLink,
    Descent { in_air: bool },
}

/// `moves[first..=last]` (inclusive, like `CompSpan`) all have `role`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoleSpan {
    pub first: usize,
    pub last: usize,
    pub role: MoveRole,
}

/// The role of move `i` in `spans`, `None` when untagged.
pub fn role_in(spans: &[RoleSpan], i: usize) -> Option<MoveRole> {
    spans.iter().find(|s| s.first <= i && i <= s.last).map(|s| s.role)
}

/// Record moves `first..end` (end exclusive) as `role`, merging into
/// the previous span when it is adjacent and has the same role.
pub(super) fn record(spans: &mut Vec<RoleSpan>, first: usize, end: usize, role: MoveRole) {
    if end <= first {
        return;
    }
    let last = end - 1;
    if let Some(prev) = spans.last_mut()
        && prev.role == role
        && prev.last + 1 == first
    {
        prev.last = last;
        return;
    }
    spans.push(RoleSpan { first, last, role });
}

impl super::Toolpath {
    /// Re-index `roles` and `comps` after `moves` was rewritten so that old
    /// move `i` became the inclusive new range `ranges[i] = (a, b)`. Each
    /// span's `first` goes to `ranges[first].0` and its `last` to
    /// `ranges[last].1`, so the pieces of one move keep its role and comp
    /// span. The caller builds `ranges` in the loop that builds the new
    /// moves, so it covers the old length by construction; a span past the
    /// end of `ranges` is left as it is (debug-asserted, never a panic).
    pub fn remap_spans(&mut self, ranges: &[(usize, usize)]) {
        for s in &mut self.roles {
            debug_assert!(s.first < ranges.len() && s.last < ranges.len());
            if let (Some(a), Some(b)) = (ranges.get(s.first), ranges.get(s.last)) {
                s.first = a.0;
                s.last = b.1;
            }
        }
        for c in &mut self.comps {
            debug_assert!(c.first < ranges.len() && c.last < ranges.len());
            if let (Some(a), Some(b)) = (ranges.get(c.first), ranges.get(c.last)) {
                c.first = a.0;
                c.last = b.1;
            }
        }
    }
}
