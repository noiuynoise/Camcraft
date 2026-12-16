//! One operation's simulated collisions as one finding: every finding of
//! the collision laws (shank, holder, swing sweep, rapids, fixtures) is
//! folded into a single advisory [`Warning::Collisions`] that counts them
//! and names the first move. Provenance: our own reporting rule; no vendor
//! material.

use super::warning::Warning;

/// The move a collision finding is located at, and what it met as
/// `(part, stock, fixture)`. `None` for any other finding.
fn read(w: &Warning) -> Option<(usize, usize, (bool, bool, bool))> {
    Some(match *w {
        Warning::ShankHit { at, part } | Warning::ShankEnclosure { at, part, .. } | Warning::SweepHit { at, part } | Warning::HolderHit { at, part, .. } => {
            (at, 1, (part, !part, false))
        }
        Warning::RapidInStock { at } => (at, 1, (false, true, false)),
        Warning::RapidInPart { at } => (at, 1, (true, false, false)),
        Warning::FixtureHit { at, .. } => (at, 1, (false, false, true)),
        Warning::Collisions { at, count, part, stock, fixture } => (at, count, (part, stock, fixture)),
        _ => return None,
    })
}

/// `warns` with every collision finding folded into one
/// [`Warning::Collisions`], standing where the first of them stood; the
/// other findings keep their order. Unchanged when there is no collision.
#[must_use]
pub fn fold_collisions(warns: Vec<Warning>) -> Vec<Warning> {
    let mut first: Option<usize> = None;
    let (mut at, mut count) = (usize::MAX, 0usize);
    let (mut part, mut stock, mut fixture) = (false, false, false);
    for (i, w) in warns.iter().enumerate() {
        let Some((a, n, (p, s, f))) = read(w) else { continue };
        first.get_or_insert(i);
        at = at.min(a);
        count = count.saturating_add(n);
        part |= p;
        stock |= s;
        fixture |= f;
    }
    let Some(slot) = first else { return warns };
    let mut out = Vec::with_capacity(warns.len());
    for (i, w) in warns.into_iter().enumerate() {
        if i == slot {
            out.push(Warning::Collisions { at, count, part, stock, fixture });
        } else if read(&w).is_none() {
            out.push(w);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::fold_collisions;
    use crate::verify::Warning;
    use crate::verify::FixturePart;

    #[test]
    fn every_collision_folds_into_one_advisory_finding() {
        let warns = vec![
            Warning::FluteShort { at: 3, flute_mm: 12.7, depth_mm: 45.72 },
            Warning::ShankHit { at: 40, part: false },
            Warning::Gouge { at: 41 },
            Warning::RapidInPart { at: 12 },
            Warning::HolderHit { at: 90, part: false, short_mm: 1.0 },
            Warning::FixtureHit { at: 95, fixture_part: FixturePart::Holder },
        ];
        let out = fold_collisions(warns);
        assert_eq!(out.len(), 3, "{out:?}");
        assert!(matches!(out[0], Warning::FluteShort { .. }));
        assert_eq!(out[1], Warning::Collisions { at: 12, count: 4, part: true, stock: true, fixture: true });
        assert!(matches!(out[2], Warning::Gouge { at: 41 }));
        assert!(!out[1].blocks_post(), "a simulated collision never holds the post");
        assert!(out[2].blocks_post(), "a gouge still does");
        assert_eq!(
            out[1].to_string(),
            "simulated collision check: 4 moves where the tool assembly meets the part, uncut stock or a fixture, first at \
             move 12 - shown once for the operation; it does not hold the post"
        );
    }

    #[test]
    fn a_folded_list_folds_again_unchanged_and_no_collision_is_untouched() {
        let once = fold_collisions(vec![Warning::ShankHit { at: 7, part: false }, Warning::RapidInStock { at: 9 }]);
        assert_eq!(once, vec![Warning::Collisions { at: 7, count: 2, part: false, stock: true, fixture: false }]);
        assert_eq!(fold_collisions(once.clone()), once);
        let plain = vec![Warning::Gouge { at: 1 }, Warning::Scallop { at: 2, mm: 0.1, gate_mm: 0.05 }];
        assert_eq!(fold_collisions(plain.clone()), plain);
    }

    #[test]
    fn each_collision_kind_is_advisory() {
        for w in [
            Warning::ShankHit { at: 1, part: true },
            Warning::ShankEnclosure { at: 1, part: true, over_mm: 1.0 },
            Warning::SweepHit { at: 1, part: true },
            Warning::HolderHit { at: 1, part: true, short_mm: 1.0 },
            Warning::RapidInStock { at: 1 },
            Warning::RapidInPart { at: 1 },
            Warning::FixtureHit { at: 1, fixture_part: FixturePart::Holder },
        ] {
            assert!(w.is_collision() && !w.blocks_post(), "{w:?}");
        }
        assert!(Warning::RapidNotJudged { at: 1 }.blocks_post(), "an unjudged rapid is no collision and still holds");
    }
}
