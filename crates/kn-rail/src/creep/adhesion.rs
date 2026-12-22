//! The friction a rail head offers, and how it falls with sliding.

use kn_units::MetersPerSecond;
use libm::exp;

/// Polach's friction parameters for one surface (Polach 2005, eqs. 9–12).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Adhesion {
    /// `μ₀`, the friction coefficient at no slip velocity.
    pub friction: f64,
    /// `A = μ∞ / μ₀`, the share left at great slip velocity.
    pub floor: f64,
    /// `B` in s/m, how fast the friction falls towards its floor.
    pub fall: f64,
    /// `k_A`, the reduction of Kalker's stiffness in the area of adhesion.
    pub stick: f64,
    /// `k_S ≤ k_A`, the reduction in the area of slip.
    pub slip: f64,
}

impl Adhesion {
    /// The friction coefficient at slip velocity `w`, `μ₀ [(1 − A) e^(−B|w|) + A]`.
    #[must_use]
    pub fn at(&self, w: MetersPerSecond) -> f64 {
        self.friction * ((1.0 - self.floor) * exp(-self.fall * w.value().abs()) + self.floor)
    }
}

/// The state of a rail head (`rail.md` §3.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Railhead {
    /// Dry and clean.
    Dry,
    /// Wet with rain or dew.
    Wet,
    /// Crushed autumn leaves, the black film.
    Leaves,
    /// Wet or leaf-covered, freshly sanded.
    Sanded,
    /// A dry flange face.
    FlangeDry,
    /// A lubricated flange face.
    FlangeLubricated,
}

impl Railhead {
    /// The state's friction parameters.
    ///
    /// - Dry and wet are Polach's typical sets (Polach 2005, Table 2).
    /// - Leaves and sanded take their `A`, `B`, `k_A` and `k_S` from `rail.md` §3.1 (after Arias-Cuevas et al. 2010 and
    ///   Lewis et al. 2011), and their `μ₀` is identified so that the peak adhesion of a 100 kN wheel at 40 km/h on the
    ///   RL-01 contact is the published 0.05 and 0.25: identified once, as Polach identified his sets, and checked by
    ///   a test.
    /// - Flange faces take `μ₀` 0.35 dry and 0.12 lubricated with `rail.md` §3.1's shape, the friction Nadal's
    ///   criterion uses (Iwnicki 2006, ch. 10).
    #[must_use]
    pub fn adhesion(self) -> Adhesion {
        let (friction, floor, fall, stick, slip) = match self {
            Railhead::Dry => (0.55, 0.40, 0.60, 1.00, 0.40),
            Railhead::Wet => (0.30, 0.40, 0.20, 0.30, 0.10),
            Railhead::Leaves => (LEAVES, 0.50, 0.15, 0.20, 0.08),
            Railhead::Sanded => (SANDED, 0.45, 0.35, 0.60, 0.25),
            Railhead::FlangeDry => (0.35, 0.40, 0.50, 1.00, 0.40),
            Railhead::FlangeLubricated => (0.12, 0.40, 0.50, 1.00, 0.40),
        };
        Adhesion { friction, floor, fall, stick, slip }
    }
}

impl Adhesion {
    /// The friction of a dry head covered for a share `water` with water, over which a share `leaves` with crushed
    /// leaves, and of what is covered a share `sand` sanded: each parameter in proportion to what the contact, longer
    /// than a film's patches are fine, meets of each. Sand on dry rail changes nothing.
    #[must_use]
    pub fn over(water: f64, leaves: f64, sand: f64) -> Self {
        let share = |s: f64| if s.is_finite() { s.clamp(0.0, 1.0) } else { 0.0 };
        let (water, leaves, sand) = (share(water), share(leaves), share(sand));
        let bare = (1.0 - water) * (1.0 - leaves);
        Railhead::Sanded.adhesion().mixed(
            Railhead::Leaves.adhesion().mixed(Railhead::Wet.adhesion().mixed(Railhead::Dry.adhesion(), water), leaves),
            sand * (1.0 - bare),
        )
    }

    /// This flange face's friction with a share `grease` of it greased: that of a lubricated one there, its own on the rest.
    #[must_use]
    pub fn greased(self, grease: f64) -> Self {
        let share = if grease.is_finite() { grease.clamp(0.0, 1.0) } else { 0.0 };
        Railhead::FlangeLubricated.adhesion().mixed(self, share)
    }

    /// `share` of this surface and the rest of `other`.
    fn mixed(self, other: Self, share: f64) -> Self {
        let mix = |a: f64, b: f64| b * (1.0 - share) + a * share;
        Self {
            friction: mix(self.friction, other.friction),
            floor: mix(self.floor, other.floor),
            fall: mix(self.fall, other.fall),
            stick: mix(self.stick, other.stick),
            slip: mix(self.slip, other.slip),
        }
    }
}

/// `μ₀` on leaves, identified as [`Railhead::adhesion`] says.
pub(super) const LEAVES: f64 = 0.054_43;
/// `μ₀` freshly sanded.
pub(super) const SANDED: f64 = 0.296_97;
