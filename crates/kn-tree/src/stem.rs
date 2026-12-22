//! A tree's stem: round, tapering as `(1 − z/H)^0.7` (between a paraboloid's 0.5 and a cone's 1; it holds 0.45 to 0.47 of the
//! cylinder on its breast-height width, as forest trees' form factors have it), of green wood right through.
//!
//! A load across it bends it most where `M(z) / d(z)³` is most: at its foot for one that pushes low, and a fifth of the way up for
//! a gale on its crown, so gales leave tall stumps. A blow must bring the force that breaks it there and do the work the wood
//! takes to its greatest load (the *Wood Handbook*'s, J for each m³ of the beam).

use kn_math::det;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMetersPerRadian, Newtons};

use crate::Species;

/// The taper's power, and the height a stem's width is told at, m.
const TAPER: f64 = 0.7;
const BREAST: f64 = 1.3;
const PI: f64 = core::f64::consts::PI;

/// A stem.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stem {
    /// Whose it is.
    pub species: Species,
    /// Its width at its foot.
    pub foot: Meters,
    /// The tree's height.
    pub height: Meters,
}

/// A tree's weight and how it lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heft {
    /// Its stem's mass and its crown's.
    pub stem: Kilograms,
    /// The crown's.
    pub crown: Kilograms,
    /// How high its centre of mass stands over the ground.
    pub centre: Meters,
    /// Its inertia about a level axis through that centre.
    pub across: KilogramMetersSquared,
}

impl Stem {
    /// The stem of a tree `breast` wide at breast height and `height` tall; at least twice as tall as that height.
    #[must_use]
    pub fn new(species: Species, breast: Meters, height: Meters) -> Self {
        let tall = det::max(height.value(), 2.0 * BREAST);
        let foot = det::max(breast.value(), 0.01) / det::pow(1.0 - BREAST / tall, TAPER);
        Self { species, foot: Meters::new(foot), height: Meters::new(tall) }
    }

    /// Its width `up` over the ground.
    #[must_use]
    pub fn width(&self, up: Meters) -> Meters {
        let left = det::clamp(1.0 - up.value() / self.height.value(), 0.0, 1.0);
        Meters::new(self.foot.value() * det::pow(left, TAPER))
    }

    /// Its width at breast height.
    #[must_use]
    pub fn breast(&self) -> Meters {
        self.width(Meters::new(BREAST))
    }

    /// The stem's mass from `up` over the ground to its tip.
    #[must_use]
    pub fn above(&self, up: Meters) -> Kilograms {
        let left = det::max(self.height.value() - up.value(), 0.0);
        let wide = self.width(up).value();
        let solid = 0.25 * PI * wide * wide * left / (2.0 * TAPER + 1.0);
        Kilograms::new(solid * self.species.wood().density.value())
    }

    /// The mean height of the stem's own mass over its foot, m, and the mean of its square, m²: `H / (p + 2)` and
    /// `2 H² / ((p + 2) (p + 3))` for `p` twice the taper.
    #[must_use]
    pub fn moments(&self) -> (f64, f64) {
        let (p, tall) = (2.0 * TAPER, self.height.value());
        (tall / (p + 2.0), 2.0 * tall * tall / ((p + 2.0) * (p + 3.0)))
    }

    /// The tree's weight and how it lies, its crown a lump at its own middle.
    #[must_use]
    pub fn heft(&self) -> Heft {
        let (wood, tall) = (self.species.wood(), self.height.value());
        let stem = self.above(Meters::new(0.0)).value();
        let [ratio, share] = wood.crown;
        let (crown, middle) = (share * stem, tall * (1.0 - 0.5 * ratio));
        let (first, second) = self.moments();
        let whole = stem + crown;
        let centre = (stem * first + crown * middle) / whole;
        let about = stem * second + crown * middle * middle - whole * centre * centre;
        Heft {
            stem: Kilograms::new(stem),
            crown: Kilograms::new(crown),
            centre: Meters::new(centre),
            across: KilogramMetersSquared::new(about),
        }
    }

    /// Where a force across it `up` over the ground breaks it, and the force that does.
    #[must_use]
    pub fn breaks(&self, up: Meters) -> (Meters, Newtons) {
        let (tall, up) = (self.height.value(), det::clamp(up.value(), 0.01, 0.99 * self.height.value()));
        // `(h − z) / (H − z)^(3 p)` is most where `3 p (h − z) = H − z`.
        let steep = 3.0 * TAPER;
        let at = det::max((steep * up - tall) / (steep - 1.0), 0.0);
        let wide = self.width(Meters::new(at)).value();
        let holds = PI / 32.0 * wide * wide * wide * self.species.wood().strength.value();
        (Meters::new(at), Newtons::new(holds / (up - at)))
    }

    /// How stiffly it stands on firm roots, as a moment at its foot for each radian its axis leans up to where a force pushes it,
    /// `up` over the ground: `h² / δ` for the bow `δ = ∫ (h − z)² / (E I) dz` a unit force there gives it.
    #[must_use]
    pub fn stiffness(&self, up: Meters) -> NewtonMetersPerRadian {
        let (tall, wide) = (self.height.value(), self.foot.value());
        let up = det::clamp(up.value(), 0.01 * tall, 0.95 * tall);
        let foot = self.species.wood().stiffness.value() * PI / 64.0 * wide * wide * wide * wide;
        // With `s = 1 − z/H`, `h − z = H s − (H − h)` and `I ∝ s^(4 p)`.
        let (past, q) = (tall - up, 4.0 * TAPER);
        let whole = |s: f64| {
            let term = |k: f64, by: f64| by * det::pow(s, k - q) / (k - q);
            term(1.0, past * past) + term(2.0, -2.0 * past * tall) + term(3.0, tall * tall)
        };
        let bow = tall * (whole(1.0) - whole(past / tall)) / foot;
        NewtonMetersPerRadian::new(up * up / bow)
    }

    /// What a blow `up` over the ground meets: the most its stem pushes back with, and how far it gives before it breaks, so
    /// that the two together are the work its wood takes, that of the beam below the blow.
    #[must_use]
    pub fn blow(&self, up: Meters) -> (Newtons, Meters) {
        let (at, force) = self.breaks(up);
        let wide = self.width(at).value();
        let beam = 0.25 * PI * wide * wide * det::max(up.value() - at.value(), 0.0);
        (force, Meters::new(self.species.wood().work * beam / force.value()))
    }
}

#[cfg(test)]
mod tests;
