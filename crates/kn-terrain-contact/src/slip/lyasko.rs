//! Lyasko's slip-sinkage (Reece 1965; Lyasko, "Slip sinkage effect in soil–vehicle mechanics", *J. Terramechanics*
//! 47(1):21–31, 2010), as `terrain.md` §3.3 gives it:
//!
//! ```text
//! z_s = min(z_s_max, k_s z_0 |i| / (1 − min(|i|, 0.92))),   dz_s/dt ≤ α_exc |v_slip|
//! ```
//!
//! with `k_s` 0.25–0.55 for sand, loam and mud and 0.15–0.35 for snow, and `α_exc` 0.05–0.18; the middle of each
//! range is taken (as `decisions.md` §129 does for every ranged value). Gravel, peat, silt and crushed rock have no cited
//! `k_s` yet (#109).

use kn_terrain_soil::SoilKind;
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, Radians};

/// The slip at which the law's divisor stops shrinking: 0.92.
pub const SLIP_CAP: f64 = 0.92;

/// The excavation rate bound `α_exc`: the middle of 0.05–0.18.
pub const EXCAVATION_RATE: f64 = 0.115;

/// Lyasko's `k_s` for `kind`, where a range is cited: the middle of 0.25–0.55 for sand, loam and clay (mud),
/// of 0.15–0.35 for snow.
#[must_use]
pub const fn slip_sinkage_k(kind: SoilKind) -> Option<f64> {
    match kind {
        SoilKind::Sand | SoilKind::Loam | SoilKind::Clay => Some(0.40),
        SoilKind::Snow => Some(0.25),
        _ => None,
    }
}

/// The slip-sinkage `z_s` under a contact sunk `static_sinkage` at slip `slip`, at most `most`.
#[must_use]
pub fn slip_sinkage(static_sinkage: Meters, slip: f64, k: f64, most: Meters) -> Meters {
    let (z0, i) = (static_sinkage.value().max(0.0), slip.abs());
    if !i.is_finite() || !k.is_finite() || k <= 0.0 {
        return Meters::new(0.0);
    }
    let z = k * z0 * i / (1.0 - i.min(SLIP_CAP));
    Meters::new(z.min(most.value().max(0.0)))
}

/// The side shear of grousers `height` high along a contact `length` long, under normal pressure `normal`, on both
/// sides (`terrain.md` §5.3; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, eqs. 2.41–2.44):
/// `2 h l (c + K_0 σ tan φ)`, with Jaky's at-rest coefficient `K_0 = 1 − sin φ` (Jaky, "The coefficient of earth
/// pressure at rest", *J. Soc. Hung. Arch. Eng.*, 1944).
#[must_use]
pub fn grouser_side_shear(
    height: Meters,
    length: Meters,
    cohesion: Pascals,
    normal: Pascals,
    friction: Radians,
) -> Newtons {
    let (h, l) = (height.value().max(0.0), length.value().max(0.0));
    let phi = friction.value();
    let k0 = 1.0 - libm::sin(phi);
    Newtons::new(2.0 * h * l * (cohesion.value() + k0 * normal.value().max(0.0) * libm::tan(phi)))
}

/// The fastest the slip-sinkage may grow at slip speed `slip_speed`.
#[must_use]
pub fn excavation_limit(slip_speed: MetersPerSecond) -> MetersPerSecond {
    MetersPerSecond::new(EXCAVATION_RATE * slip_speed.value().abs())
}
