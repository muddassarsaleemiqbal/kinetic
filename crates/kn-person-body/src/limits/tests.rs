//! PER-01: every segment within the real-world ranges.

use kn_units::{Kilograms, Meters};

use super::{check, range, strength};
use crate::Build;
use crate::skeleton::{Joint, Layout};

/// Every link of the 5th, 50th and 95th percentile builds passes `kn-limits`' size, density and mass-ratio checks,
/// and the largest ratio across a joint stays far under the limit (§1.3: torso to upper arm, about 12).
#[test]
fn per01_limits() {
    for (h, m) in [(1.53, 52.0), (1.755, 80.0), (1.88, 102.0)] {
        let l = Layout::standing(Build::new(Meters::new(h), Kilograms::new(m)).unwrap());
        assert_eq!(check(&l), Ok(()));
        let worst = Joint::ALL
            .iter()
            .map(|j| {
                let a = l.segment(j.parent()).unwrap().mass.value();
                let b = l.segment(j.child()).unwrap().mass.value();
                a.max(b) / a.min(b)
            })
            .fold(0.0, f64::max);
        assert!(worst < 15.0, "{worst}");
    }
}

/// Ranges hold their low end below their high end; the hinges flex one way only.
#[test]
fn ranges_ordered() {
    for j in Joint::ALL {
        let r = range(j);
        for [lo, hi] in [r.flexion, r.abduction, r.twist] {
            assert!(lo <= hi);
        }
        assert!(strength(j).flexion.value() > 0.0);
    }
    assert_eq!(range(Joint::KneeLeft).flexion[0].value(), 0.0);
}
