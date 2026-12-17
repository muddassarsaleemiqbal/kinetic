//! What one shoe can hold along the track (`tracks.md` §4.2).
//!
//! - **On soil** (deformable, snow over soil, submerged): the base's Mohr–Coulomb strength over its loaded area,
//!   `A (c + σ tan φ)` with `A = b p w` and `σ = N / A` (Coulomb 1776; Wong, *Theory of Ground Vehicles*, 4th ed.,
//!   2008, §2.5), plus the grousers' side walls, `2 h p w (c + K₀ σ tan φ)` with Jaky's `K₀ = 1 − sin φ`
//!   (`kn_terrain_contact::grouser_side_shear`; Wong 2008, eqs. 2.41–2.44).
//! - **On a rigid surface** (rock, paving, a deck): Coulomb friction `μ N`, the grousers adding nothing. The
//!   coefficient belongs to the shoe's material and the surface, so the part gives it; this crate holds no table of it.

use kn_terrain_contact::{ShearLocal, SurfaceClass, grouser_side_shear};
use kn_units::{Meters, Newtons, Pascals};

/// A shoe's plate: its width across the track, its pitch along it and its grousers' height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plate {
    /// The width `b`.
    pub width: Meters,
    /// The pitch `p`.
    pub pitch: Meters,
    /// The grousers' height `h_g` (zero for a flat road pad).
    pub grouser: Meters,
    /// Its Coulomb friction coefficient on a rigid surface.
    pub rigid_friction: f64,
}

impl Plate {
    /// The most the shoe holds along the track at contact fraction `weight` under normal load `normal`.
    #[must_use]
    pub fn strength(&self, soil: &ShearLocal, class: SurfaceClass, weight: f64, normal: Newtons) -> Newtons {
        let w = weight.clamp(0.0, 1.0);
        let n = normal.value().max(0.0);
        if class == SurfaceClass::Rigid {
            return Newtons::new(self.rigid_friction.max(0.0) * n);
        }
        let area = self.width.value() * self.pitch.value() * w;
        if area.is_nan() || area <= 0.0 {
            return Newtons::new(0.0);
        }
        let sigma = Pascals::new(n / area);
        let base = area * soil.cohesion.value() + n * libm::tan(soil.friction.value());
        let walls = grouser_side_shear(self.grouser, self.pitch * w, soil.cohesion, sigma, soil.friction);
        Newtons::new(base) + walls
    }
}
