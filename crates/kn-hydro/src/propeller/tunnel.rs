//! A thruster in a tunnel across the hull, for turning and berthing. Its jet leaves square to the hull's side; with way on it is
//! bent aft along it, and draws the water between itself and the hull past fast, whose suction pulls back what the screw pushed.
//!
//! The side force left at a speed `u` is `exp(−c (u/u_j)²)` of what it is at rest, `u_j = √(T / ρ A)` the jet's speed by its own
//! thrust: `c` 7 for a thruster forward, whose suction has the whole hull aft of it to act on, and 3 for one aft (A. R. Palmer, G. E. Hearn
//! and P. Stevenson, "Experimental testing of an autonomous underwater vehicle with tunnel thrusters", SMP'09, 2009; the
//! same fall as Chislett and Björheden's of 1966). Half a bow thruster's push is gone when the hull does a third of its jet's speed.

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons};

/// How a thruster forward of amidships falls off, and one aft.
const FALL: [f64; 2] = [7.0, 3.0];

/// The jet's speed of a thruster of `diameter` giving `thrust` at rest in water of `density`.
#[must_use]
pub fn jet_speed(thrust: Newtons, diameter: Meters, density: KilogramsPerCubicMeter) -> MetersPerSecond {
    let through = density.value() * core::f64::consts::FRAC_PI_4 * diameter.value() * diameter.value();
    MetersPerSecond::new(if through > 0.0 { det::sqrt(thrust.value().abs() / through) } else { 0.0 })
}

/// The share of a thruster's push left with the hull making `way` along itself, its jet at `jet`, standing `forward` of amidships or aft.
#[must_use]
pub fn push_left(way: MetersPerSecond, jet: MetersPerSecond, forward: bool) -> f64 {
    let [bow, stern] = FALL;
    if jet.value() <= 0.0 {
        return 1.0;
    }
    let ratio = way.value() / jet.value();
    det::exp(-(if forward { bow } else { stern }) * ratio * ratio)
}
