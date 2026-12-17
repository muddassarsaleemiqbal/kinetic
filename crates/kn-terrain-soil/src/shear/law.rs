//! The two shear laws and the Mohr–Coulomb strength they climb to.

use kn_units::{Meters, Pascals, Radians};

/// The Mohr–Coulomb strength `τ_max = c + σ tan φ` under normal stress `σ` (Coulomb 1776; Wong, *Theory of Ground
/// Vehicles*, 4th ed., 2008, §2.5).
#[must_use]
pub fn strength(cohesion: Pascals, normal: Pascals, friction: Radians) -> Pascals {
    Pascals::new(cohesion.value() + normal.value().max(0.0) * libm::tan(friction.value()))
}

/// Janosi and Hanamoto's ductile law, for loose sand, moist loam, soft clay and fresh snow ("The analytical
/// determination of drawbar pull as a function of slip for tracked vehicles in deformable soils", *Proc. 1st Int.
/// Conf. Mechanics of Soil–Vehicle Systems*, Turin, 1961; Wong 2008, eq. 2.28):
///
/// ```text
/// τ(j) = τ_max (1 − exp(−j / K))
/// ```
///
/// `j` is the shear displacement and `K` the shear deformation modulus. Zero for `j ≤ 0` or `K ≤ 0`.
#[must_use]
pub fn ductile(strength: Pascals, j: Meters, k: Meters) -> Pascals {
    let (j, k) = (j.value(), k.value());
    if j <= 0.0 || k <= 0.0 {
        return Pascals::new(0.0);
    }
    Pascals::new(strength.value() * -libm::expm1(-j / k))
}

/// Wong and Preston-Thomas's law for a soil with a peak and a lower residual strength: undisturbed dense clay,
/// compacted loam, turf, crusted snow, peat mat ("On the characterization of the shear stress–displacement
/// relationship of terrain", *J. Terramechanics* 19(4), 1983; Wong 2008, §2.5):
///
/// ```text
/// τ(j) = τ_max K_r [1 + (1 / (K_r (1 − e⁻¹)) − 1) exp(1 − j / K_w)] (1 − exp(−j / K_w))
/// ```
///
/// with `K_r = τ_res / τ_max` and `K_w` the displacement at the peak. It passes `τ_max` at `j = K_w` and falls to
/// `K_r τ_max`. The law's own maximum is at `K_w` only for `K_r ≈ 0.661`: below that it peaks a little earlier and
/// higher (0.1 % at 0.6), above it a little later and higher (0.3 % at 0.75, 1.3 % at 0.85, 3.6 % at 0.95; measured
/// on the law, `docs/decisions.md` §129). At `K_r = 1` it is not Janosi–Hanamoto's law (it overshoots `τ_max` by
/// 5.4 % and comes back to it), so a residual ratio of 1 is taken as a ductile soil and handed to [`ductile`].
#[must_use]
pub fn brittle(strength: Pascals, j: Meters, k_w: Meters, residual: f64) -> Pascals {
    if residual >= 1.0 {
        return ductile(strength, j, k_w);
    }
    let (j, kw) = (j.value(), k_w.value());
    if j <= 0.0 || kw <= 0.0 || residual <= 0.0 {
        return Pascals::new(0.0);
    }
    let one_less = -libm::expm1(-1.0);
    let hump = 1.0 / (residual * one_less) - 1.0;
    let rise = -libm::expm1(-j / kw);
    Pascals::new(strength.value() * residual * (1.0 + hump * libm::exp(1.0 - j / kw)) * rise)
}
