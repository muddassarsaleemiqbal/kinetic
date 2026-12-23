//! Where a tree's main roots run: shallow, out from its stump on every side, thinner the further out.
//!
//! **How wide they are:** together as wide at the stump as the stem is, `Σ d² = D²` (the pipe model), eight of them (an estimate), tapering evenly to nothing. **How long:** 21
//! stem widths, so that their wood, `⅓ ¼ π D² · 21 D = 5.5 D³`, is all that a root system has: 137, 33.5 and 2.7 dm³ under maritime pines 28.5, 17.4 and 5.8 cm at breast height (F.
//! Danjon, J. S. Caplan, M. Fortin and C. Meredieu, "Descendant root volume varies as a function of root type", *Frontiers in Plant Science* 4:402, 2013) against 127, 29 and 1.1 here.
//! **How deep:** in the upper third of what the tree roots to, as theirs count shallow roots.

use kn_math::{DVec3, det};
use kn_units::Meters;

/// How many, how long over the stem's width, and the share of the rooted depth they keep to.
const COUNT: u32 = 8;
const LONG: f64 = 21.0;
const SHALLOW: [f64; 2] = [0.12, 0.33];

/// A main root: straight, from the stump to its tip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lateral {
    /// Its two ends, from the stump's middle on the ground.
    pub ends: [DVec3; 2],
    /// Its width at the stump; none at its tip.
    pub width: Meters,
}

/// The main roots of a tree `breast` wide at breast height that roots `deep`, laid out by `seed`.
#[must_use]
pub fn laterals(breast: Meters, deep: Meters, seed: u64) -> Vec<Lateral> {
    let count = f64::from(COUNT);
    let long = LONG * breast.value();
    let width = Meters::new(breast.value() / det::sqrt(count));
    let mut draw = seed;
    let mut next = || {
        // SplitMix64.
        draw = draw.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = draw;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        f64::from(u32::try_from((z ^ (z >> 31)) >> 32).unwrap_or(0)) / f64::from(u32::MAX)
    };
    let turn = next();
    (0..COUNT)
        .map(|n| {
            let angle = core::f64::consts::TAU * (f64::from(n) + turn + 0.5 * (next() - 0.5)) / count;
            let [near, far] = [next(), next()].map(|r| -deep.value() * (SHALLOW[0] + (SHALLOW[1] - SHALLOW[0]) * r));
            let way = DVec3::new(det::cos(angle), 0.0, det::sin(angle));
            Lateral { ends: [DVec3::Y * near, way * long + DVec3::Y * far], width }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Danjon's pines, within a sixth for the grown ones; and every root lies in the ground, out to 6 m for the widest.
    #[test]
    fn the_roots_are_as_much_wood_as_was_dug_up() {
        for (breast, dug) in [(0.285, 0.137), (0.174, 0.0335)] {
            let roots = laterals(Meters::new(breast), Meters::new(0.9), 7);
            let wood: f64 = roots
                .iter()
                .map(|r| core::f64::consts::PI / 12.0 * r.width.value().powi(2) * (r.ends[1] - r.ends[0]).length())
                .sum();
            assert!((wood / dug - 1.0).abs() < 0.17, "{wood} m³ of {dug}");
            assert!(roots.iter().flat_map(|r| r.ends).all(|p| p.y < -0.05 && p.y > -0.35));
        }
        assert_eq!(laterals(Meters::new(0.3), Meters::new(1.0), 1), laterals(Meters::new(0.3), Meters::new(1.0), 1));
    }
}
