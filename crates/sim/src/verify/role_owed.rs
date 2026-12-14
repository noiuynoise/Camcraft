//! The floor under laws V1 to V3: those laws judge a move by the role its
//! emitter STATED, so a lost role would silence them. Where the operation
//! owes its roles ([`VerifyContext::roles_owed`], every 2D Adaptive), a feed
//! move without one holds the post. It is a fault of the program that made
//! the path, never of the user's parameters. An operation that owes none is
//! not read. Provenance: our own design, 2D Adaptive plan 3.7.

use super::types::{VerifyContext, Warning};

use crate::cl::{MoveKind, Toolpath};

/// One finding: the first untagged feed, and how many there are.
pub(super) fn role_owed(path: &Toolpath, cx: &VerifyContext, warns: &mut Vec<Warning>) {
    if !cx.roles_owed {
        return;
    }
    let mut stated = vec![false; path.moves.len()];
    for s in &path.roles {
        for x in stated.iter_mut().take(s.last.saturating_add(1)).skip(s.first) {
            *x = true;
        }
    }
    let mut bare = path.moves.iter().zip(&stated).enumerate().filter(|(_, (m, stated))| m.kind != MoveKind::Rapid && !**stated).map(|(i, _)| i);
    if let Some(at) = bare.next() {
        warns.push(Warning::MoveRoleMissing { at, count: 1 + bare.count() });
    }
}
