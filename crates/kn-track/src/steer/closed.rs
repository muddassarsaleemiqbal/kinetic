//! The classical skid-steering closed forms under uniform pressure, the shoes sliding sideways at their full
//! strength (Steiling, dissertation, TU München, 1972; Kitano & Jyozaki, *J. Terramechanics* 13(4), 1976; Wong,
//! *Theory of Ground Vehicles*, 4th ed., 2008, §4.6):
//!
//! - **the turning resistance moment** of a track `L` long carrying `W` with a coefficient of lateral resistance
//!   `μ_t`, turning about its middle: `∫ |x| μ_t W / L dx = μ_t W L / 4`;
//! - **the thrusts** of the outer and inner tracks a tread `B` apart in a steady turn against a total longitudinal
//!   resistance `R` and turning moment `M`: `F_o, F_i = R / 2 ± M / B`;
//! - **the centre's shift** forward of the middle under a lateral load `F_c` (the centrifugal `m V ω`, or a side
//!   slope's pull): the shoes either side of the centre must differ by `F_c`, so it lies `s₀ = L F_c / (2 μ_t W)` from
//!   the middle.

use kn_units::{Meters, Newtons};

/// `μ_t W L / 4`, N·m.
#[must_use]
pub fn pivot_moment(lateral: f64, load: Newtons, length: Meters) -> f64 {
    lateral * load.value() * length.value() / 4.0
}

/// The outer and inner thrusts `R / 2 ± M / B`; both zero for no tread.
#[must_use]
pub fn thrusts(resistance: Newtons, moment: f64, tread: Meters) -> (Newtons, Newtons) {
    let b = tread.value();
    if b.is_nan() || b <= 0.0 {
        return (Newtons::new(0.0), Newtons::new(0.0));
    }
    let half = resistance.value() / 2.0;
    (Newtons::new(half + moment / b), Newtons::new(half - moment / b))
}

/// `L F_c / (2 μ_t W)`, no more than half the track; zero for no load or no lateral resistance.
#[must_use]
pub fn icr_shift(length: Meters, lateral_load: Newtons, lateral: f64, load: Newtons) -> Meters {
    let hold = lateral * load.value();
    if hold.is_nan() || hold <= 0.0 {
        return Meters::new(0.0);
    }
    let l = length.value();
    Meters::new((l * lateral_load.value() / (2.0 * hold)).clamp(-l / 2.0, l / 2.0))
}
