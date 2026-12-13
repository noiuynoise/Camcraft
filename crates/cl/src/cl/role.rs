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
    if let Some(prev) = spans.last_mut() {
        if prev.role == role && prev.last + 1 == first {
            prev.last = last;
            return;
        }
    }
    spans.push(RoleSpan { first, last, role });
}
