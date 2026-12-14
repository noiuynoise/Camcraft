//! The digest bytes of the horizontal arc leads: each written only when
//! it is on or off its default, so every earlier approach keeps its
//! digest. Provenance: our own digest law.

use super::digest::w;
use crate::links::Approach;
use std::hash::Hasher;

pub(super) fn write(a: &Approach, h: &mut std::hash::DefaultHasher) {
    // M11.3: the horizontal arc entry.
    if a.arc_xy {
        h.write_u8(0xC4);
    }
    // 2D Adaptive's lead-out arc and vertical lead radii. Each radius and
    // sweep moves the path only where its lead is on.
    if a.arc_xy && let Some(v) = a.arc_rise {
        h.write(b"lead-in-rise");
        w(h, v);
    }
    if a.arc_out {
        h.write(b"lead-out-arc");
        w(h, a.arc_out_radius);
        w(h, a.arc_out_sweep);
        if let Some(v) = a.arc_out_rise {
            h.write(b"rise");
            w(h, v);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn of(a: Approach) -> u64 {
        let mut h = std::hash::DefaultHasher::new();
        write(&a, &mut h);
        h.finish()
    }

    #[test]
    fn each_lead_field_moves_the_digest_only_when_its_lead_is_on() {
        let d = Approach::DEFAULT;
        assert_eq!(of(d), std::hash::DefaultHasher::new().finish(), "defaults write no byte");
        assert_eq!(of(d), of(Approach { arc_out_radius: 3.0, arc_rise: Some(1.0), ..d }), "off: the numbers are not read");
        let on = Approach { arc_xy: true, arc_out: true, ..d };
        let all = [
            Approach { arc_out: true, ..d },
            on,
            Approach { arc_rise: Some(1.0), ..on },
            Approach { arc_rise: Some(0.0), ..on },
            Approach { arc_out_rise: Some(0.0), ..on },
            Approach { arc_out_radius: 1.0, ..on },
            Approach { arc_out_sweep: 1.0, ..on },
            Approach { arc_out_rise: Some(1.0), ..on },
        ];
        let mut seen: Vec<u64> = all.iter().map(|&a| of(a)).collect();
        seen.push(of(d));
        let n = seen.len();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), n, "two lead settings share a digest");
    }
}
