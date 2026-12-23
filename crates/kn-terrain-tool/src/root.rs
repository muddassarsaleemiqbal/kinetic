//! What a tree's root holds a lip with that meets it (`terrain.md` §3.9).
//!
//! A root is thin and long: a lip that runs into it bows it out ahead, the soil it is drawn sideways through holds it back with `p` over its width, and rubs
//! along it with `τ` as it is drawn lengthways, until both arms pull at its strength `σ` (G. J. Meijer, A. G. Bengough, J. A. Knappett, K. W. Loades and
//! B. C. Nicoll, "In situ root identification through blade penetrometer testing – Part 2: Field testing", *Géotechnique*, the cable model; within a tenth of twice
//! its strength on the spruce roots they broke):
//!
//! `F = ¼ π d² σ · 4 √η / (1 + η)`, `η = (1 + √(1 + ζ)) / √ζ`, `ζ = σ p / (8 E τ)`,
//!
//! met `u = ¼ π d (σ / p) √ζ` after the lip first touched it. An arm that grows on, to its stump or out to its branches, holds; one that has been cut off has only what the
//! soil rubs along what is left of it with, and is drawn out.
//!
//! **Its wood** by width in mm, theirs too, of Sitka spruce up to 10 mm and pedunculate oak up to 9: `σ = 6.05 d^0.099` and `E = 108 d^0.060` MPa, `12.0 d^0.011` and
//! `230 d^0.114`. Held to thicker roots, which nobody has pulled so, this is an estimate; root wood of 20 to 39 MPa in compression (Stokes 1995) leaves room for it.

use kn_units::{Meters, Newtons, Pascals};

/// Its wood's strength and stiffness for its width in mm: a factor, MPa, and a power each.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RootWood {
    /// Pulled along.
    pub strength: [f64; 2],
    /// Pulled along.
    pub stiffness: [f64; 2],
}

impl RootWood {
    /// A conifer's: Sitka spruce's.
    pub const CONIFER: Self = Self { strength: [6.05, 0.099], stiffness: [108.0, 0.060_3] };
    /// A broadleaf's: pedunculate oak's.
    pub const BROADLEAF: Self = Self { strength: [12.0, 0.011_3], stiffness: [230.0, 0.114] };

    /// Its strength and stiffness where it is `width` across.
    #[must_use]
    pub fn at(&self, width: Meters) -> [Pascals; 2] {
        [self.strength, self.stiffness].map(|[a, b]| Pascals::new(1e6 * a * libm::pow(1e3 * width.value(), b)))
    }
}

/// A root where a lip has met it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snag {
    /// Its wood.
    pub wood: RootWood,
    /// How wide it is there.
    pub width: Meters,
    /// How far it goes on to either side before it has been cut off; none where it grows on.
    pub arms: [Option<Meters>; 2],
    /// What the soil holds it back with across its width, and what it rubs along it with.
    pub soil: [Pascals; 2],
}

/// What it holds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Holds {
    /// The most it holds the lip back with.
    pub most: Newtons,
    /// How far the lip has gone from its first touch when it does, and it parts.
    pub gives: Meters,
}

impl Snag {
    /// What it holds the lip with.
    #[must_use]
    pub fn holds(&self) -> Holds {
        let d = self.width.value().max(1e-6);
        let [strength, stiffness] = self.wood.at(self.width).map(Pascals::value);
        let [across, along] = self.soil.map(|p| p.value().max(1.0));
        let quarter = core::f64::consts::FRAC_PI_4;
        let whole = quarter * d * d * strength;
        let held = |arm: Option<Meters>| {
            arm.map_or(whole, |arm| (along * 4.0 * quarter * d * arm.value().max(0.0)).min(whole))
        };
        let pull = 0.5 * (held(self.arms[0]) + held(self.arms[1]));
        let stress = pull / (quarter * d * d);
        let zeta = (stress * across / (8.0 * stiffness * along)).max(1e-12);
        let eta = (1.0 + libm::sqrt(1.0 + zeta)) / libm::sqrt(zeta);
        Holds {
            most: Newtons::new(pull * 4.0 * libm::sqrt(eta) / (1.0 + eta)),
            gives: Meters::new((quarter * d * stress / across * libm::sqrt(zeta)).max(1e-3)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snag(width: f64, arm: Option<f64>) -> Snag {
        Snag {
            wood: RootWood::BROADLEAF,
            width: Meters::new(width),
            arms: [None, arm.map(Meters::new)],
            soil: [Pascals::new(3e5), Pascals::new(1.5e4)],
        }
    }

    /// By hand, 30 mm of oak in 300 kPa: 12.47 MPa and 339 MPa, 8.81 kN an arm, `ζ` 0.092, `η` 6.74, so 1.341 arms, 11.8 kN, 0.30 m on: thick roots bow a
    /// long way in soft soil. One cut off 0.2 m to a side holds less, and is drawn out sooner; a very bendy one holds two arms.
    #[test]
    fn a_root_holds_as_a_cable_does() {
        let whole = snag(0.03, None).holds();
        assert!((whole.most.value() - 11.8e3).abs() < 0.1e3, "{whole:?}");
        assert!((whole.gives.value() - 0.297).abs() < 0.005, "{whole:?}");
        let short = snag(0.03, Some(0.2)).holds();
        assert!(short.most < whole.most && short.gives < whole.gives, "{short:?}");
        let mut bendy = snag(0.03, None);
        bendy.wood.stiffness = [1e-4, 0.0];
        let two = 2.0 * 0.25 * core::f64::consts::PI * 0.03 * 0.03 * bendy.wood.at(bendy.width)[0].value();
        assert!((bendy.holds().most.value() / two - 1.0).abs() < 0.01);
    }
}
