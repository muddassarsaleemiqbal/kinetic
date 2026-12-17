//! Hegedus and Bekker's bulldozing resistance (Hegedus, "A preliminary analysis of the force system acting on a
//! rigid wheel", ATAC report RR-74, 1960; Bekker, *Off-the-Road Locomotion*, 1960; Wong, *Theory of Ground
//! Vehicles*, 4th ed., 2008, eqs. 2.57–2.60, as `terrain.md` §3.4 gives it):
//!
//! ```text
//! R_b = b (c z K_pc + ½ γ z² K_pγ)
//! K_pc = (N_c − tan φ) cos² φ,   K_pγ = (2 N_γ / tan φ + 1) cos² φ
//! ```
//!
//! with the bearing capacity factors of `kn-terrain-soil` (Vesić's closed forms; Wong reads Terzaghi's from his
//! chart, which has no closed form: `decisions.md` §131). The same wedge on a rut wall of height `z` along a
//! patch of length `l` resists sideways motion (pass `l` as the width).

use kn_terrain_soil::factors;
use kn_units::{Meters, Newtons, Pascals, PascalsPerMeter, Radians};

/// Below this friction angle the `N_γ / tan φ` term is taken at its limit, `2 (N_q + 1)` with `N_q = 1`.
const FLAT: f64 = 1e-9;

/// The passive coefficients `(K_pc, K_pγ)` at friction angle `friction`.
#[must_use]
pub fn passive_coefficients(friction: Radians) -> (f64, f64) {
    let phi = friction.value().max(0.0);
    let f = factors(Radians::new(phi));
    let t = libm::tan(phi);
    let cos2 = libm::cos(phi) * libm::cos(phi);
    // N_γ / tan φ = 2 (N_q + 1): exact, and finite at φ = 0.
    let gamma_over_tan = if t > FLAT { f.n_gamma / t } else { 2.0 * (f.n_q + 1.0) };
    ((f.n_c - t) * cos2, (2.0 * gamma_over_tan + 1.0) * cos2)
}

/// The bulldozing resistance of a face `width` wide pushing ground `ahead` high (zero where nothing stands ahead).
#[must_use]
pub fn bulldozing(
    width: Meters,
    ahead: Meters,
    cohesion: Pascals,
    friction: Radians,
    unit_weight: PascalsPerMeter,
) -> Newtons {
    let z = ahead.value();
    let b = width.value();
    if z.is_nan() || z <= 0.0 || b.is_nan() || b <= 0.0 {
        return Newtons::new(0.0);
    }
    let (kpc, kpg) = passive_coefficients(friction);
    Newtons::new(b * (cohesion.value() * z * kpc + 0.5 * unit_weight.value() * z * z * kpg))
}
