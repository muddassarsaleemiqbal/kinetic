//! Beverloo's law (Beverloo, Leniger & van de Velde, "The flow of granular solids through orifices", *Chem. Eng.
//! Sci.* 15:260–269, 1961): the mass flow of grains of diameter `d` through a circular opening of diameter `D`,
//!
//! ```text
//! W = C ρ_b √g (D − k d)^(5/2)
//! ```
//!
//! and, for a long slot of length `L` and width `B`, the form linear in the length (Choi, Kudrolli & Bazant,
//! "Velocity profile of granular flows inside silos and hoppers", *J. Phys.: Condens. Matter* 17, 2005, eq. 14):
//! `W = C_s ρ_b √g (L − k d)(B − k d)^(3/2)`, whose constant `C_s` is taken from the caller until a cited value is in
//! hand (issue #109).

use kn_units::{KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecondSquared, Pascals, Radians};

/// Beverloo's `C`: the middle of the 0.55–0.65 its authors found (as reported by Mankoc et al., "The flow rate of
/// granular materials through an orifice", *Granular Matter* 9, 2007).
pub const BEVERLOO_C: f64 = 0.60;

/// Beverloo's `k`: 1.4 (Beverloo et al. 1961, as Choi, Kudrolli & Bazant 2005 give it, eq. 13).
pub const BEVERLOO_K: f64 = 1.4;

/// The mass flow through a circular opening `opening` across, of grains `grain` across at bulk density `bulk`;
/// zero where the opening is no wider than `k d` (it arches).
#[must_use]
pub fn circular_discharge(
    bulk: KilogramsPerCubicMeter,
    gravity: MetersPerSecondSquared,
    opening: Meters,
    grain: Meters,
) -> KilogramsPerSecond {
    let free = opening.value() - BEVERLOO_K * grain.value();
    if (free.is_nan() || free <= 0.0) || (gravity.value().is_nan() || gravity.value() <= 0.0) {
        return KilogramsPerSecond::new(0.0);
    }
    KilogramsPerSecond::new(BEVERLOO_C * bulk.value() * libm::sqrt(gravity.value()) * libm::pow(free, 2.5))
}

/// The mass flow through a slot `length` by `width`, with the slot constant `constant`; zero where either side is no
/// wider than `k d`.
#[must_use]
pub fn slot_discharge(
    constant: f64,
    bulk: KilogramsPerCubicMeter,
    gravity: MetersPerSecondSquared,
    length: Meters,
    width: Meters,
    grain: Meters,
) -> KilogramsPerSecond {
    let kd = BEVERLOO_K * grain.value();
    let (l, b) = (length.value() - kd, width.value() - kd);
    if (l.is_nan() || l <= 0.0)
        || (b.is_nan() || b <= 0.0)
        || (gravity.value().is_nan() || gravity.value() <= 0.0)
        || (constant.is_nan() || constant <= 0.0)
    {
        return KilogramsPerSecond::new(0.0);
    }
    KilogramsPerSecond::new(constant * bulk.value() * libm::sqrt(gravity.value()) * l * libm::pow(b, 1.5))
}

/// The widest slot that bulk soil of cohesion `cohesion` and friction angle `friction` stands across as an arch, at bulk density `bulk`: its own weight is all that
/// loads an arch, `σ = ρ g B`, and it stands while that is under what the soil bears unconfined, `f_c = 2 c cos φ / (1 − sin φ)` (A. W. Jenike, *Storage and Flow of Solids*, University of Utah
/// Engineering Experiment Station Bulletin 123, 1964; its `H` is 1 for a long slot between steep walls). Nothing without cohesion arches but by the size of its grains ([`BEVERLOO_K`]).
#[must_use]
pub fn arch(
    cohesion: Pascals,
    friction: Radians,
    bulk: KilogramsPerCubicMeter,
    gravity: MetersPerSecondSquared,
) -> Meters {
    let (sin, cos) = (libm::sin(friction.value()), libm::cos(friction.value()));
    let bears = 2.0 * cohesion.value().max(0.0) * cos / (1.0 - sin);
    Meters::new(bears / (bulk.value() * gravity.value().max(1e-9)))
}
