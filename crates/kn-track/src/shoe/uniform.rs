//! Wong's closed forms for a track under uniform pressure (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 4):
//! the references TR-01 holds the shoe belt to.
//!
//! - **Sinkage** under a track `b` wide and `L` long carrying `W`: Bekker's `p = (k_c / b + k_φ) z^n` at
//!   `p = W / (b L)`, so `z₀ = (p / (k_c / b + k_φ))^(1/n)`.
//! - **Compaction resistance**, the work of making a rut `z₀` deep and `b` wide a metre of travel:
//!   `R_c = b (k_c / b + k_φ) z₀^(n+1) / (n + 1)`.
//! - **Thrust against slip** (Janosi & Hanamoto 1961), each point of the run sheared by `j = i x` at slip `i`:
//!   `F = (A c + W tan φ) [1 − K / (i L) (1 − e^(−i L / K))]`, `A = b L`.

use kn_terrain_soil::Bekker;
use kn_units::{Meters, Newtons, Pascals, Radians};

/// The sinkage of a track `width` by `length` carrying `load`, on soil of law `law` (no width correction: a track is
/// wider than Reece's reference plate).
#[must_use]
pub fn sinkage(law: &Bekker, width: Meters, length: Meters, load: Newtons) -> Meters {
    let area = width.value() * length.value();
    if area.is_nan() || area <= 0.0 {
        return Meters::new(0.0);
    }
    law.sinkage(width, Pascals::new(load.value().max(0.0) / area))
}

/// The compaction resistance of a track `width` wide sunk `sinkage` deep.
#[must_use]
pub fn compaction(law: &Bekker, width: Meters, sinkage: Meters) -> Newtons {
    let n = law.n;
    let z = sinkage.value().max(0.0);
    Newtons::new(width.value() * law.modulus(width) * libm::pow(z, n + 1.0) / (n + 1.0))
}

/// Janosi and Hanamoto's thrust of a run `width` by `length` carrying `load` at slip `slip` (0 to 1), on soil of
/// cohesion `cohesion`, friction `friction` and modulus `modulus`.
#[must_use]
pub fn thrust(
    (width, length): (Meters, Meters),
    load: Newtons,
    (cohesion, friction, modulus): (Pascals, Radians, Meters),
    slip: f64,
) -> Newtons {
    let most = width.value() * length.value() * cohesion.value() + load.value() * libm::tan(friction.value());
    let x = slip * length.value() / modulus.value();
    if x.is_nan() || x <= 0.0 {
        return Newtons::new(0.0);
    }
    Newtons::new(most * (1.0 - (1.0 - libm::exp(-x)) / x))
}
