//! Soft ground under a statistical vehicle (`lod-systems.md` §1's terrain row: one lumped sample a wheel): far away is simpler, never different, so a far truck in
//! a soaked field sinks, slows and sticks as a near one does.
//!
//! - Each wheel presses until the ground carries it: as a rigid wheel, `z = (3 W / (b (3 − n) k √D))^(2 / (2n + 1))`, or, where that ground would bear more than its tyre does, as a
//!   tyre gone flat on it, `z = (p / k)^(1/n)` (M. G. Bekker, *Introduction to Terrain-Vehicle Systems*, 1969; J. Y. Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4).
//! - Pressing its two ruts holds it back by `b k z^(n+1) / (n + 1)` each. The wheels behind run in them for next to nothing.
//! - Its driven wheels push with no more than the ground's strength under them, `A c + W tan φ`. What holds it back past that has it stuck, and it stands until it
//!   is brought near and pulled out.

use core::ops::Range;

use kn_units::{Meters, Pascals, Radians};

/// Two ruts.
const RUTS: f64 = 2.0;

/// The wheels a vehicle stands on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Treads {
    /// How many there are, and how many of them drive.
    pub wheels: [f64; 2],
    /// A tyre's tread's width, and its diameter.
    pub size: [Meters; 2],
    /// What a tyre presses flat ground with: its inflation and what its carcass adds.
    pub presses: Pascals,
}

/// A stretch of soft ground along a route.
#[derive(Clone, Debug, PartialEq)]
pub struct Soft {
    /// From where to where.
    pub along: Range<f64>,
    /// Bekker's sinkage: its exponent and its moduli `k_c`, N/m^(n+1), and `k_φ`, N/m^(n+2).
    pub sinkage: [f64; 3],
    /// Its cohesion.
    pub cohesion: Pascals,
    /// Its friction angle.
    pub friction: Radians,
}

/// What soft ground does to a vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gives {
    /// How deep its wheels stand in it.
    pub sinks: Meters,
    /// What it holds the vehicle back with, N, and the most its driven wheels push with, N.
    pub holds: f64,
    /// The most its driven wheels push with, N.
    pub pushes: f64,
}

impl Soft {
    /// What it does to a vehicle of `weight` N on `treads`.
    #[must_use]
    pub fn under(&self, treads: &Treads, weight: f64) -> Gives {
        let ([wheels, driven], [width, diameter]) = (treads.wheels, treads.size.map(Meters::value));
        let [n, k_c, k_phi] = self.sinkage;
        let k = (k_c / width + k_phi).max(1.0);
        let each = weight / wheels.max(1.0);
        let round = 3.0 * each / (width * (3.0 - n) * k * libm::sqrt(diameter));
        let rigid = libm::pow(round, 2.0 / (2.0 * n + 1.0));
        let flat = libm::pow(treads.presses.value() / k, 1.0 / n);
        // The ground under a tyre bears no more than the tyre presses with.
        let (deep, hub) = (rigid.min(flat), 0.5 * diameter);
        let sinks = deep.min(hub);
        let holds = RUTS * width * k * libm::pow(sinks, n + 1.0) / (n + 1.0);
        let long = libm::sqrt(diameter * sinks).max(each / (width * treads.presses.value()));
        let area = width * long.min(diameter);
        // Sunk to its hubs it lies on its belly, and its wheels turn in the mud.
        let grips = if deep < hub { driven } else { 0.0 };
        let pushes = grips * (area * self.cohesion.value() + each * libm::tan(self.friction.value()));
        Gives { sinks: Meters::new(sinks), holds, pushes }
    }
}
