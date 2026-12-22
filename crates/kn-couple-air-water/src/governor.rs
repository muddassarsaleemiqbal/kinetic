//! A constant-speed propeller's hub and governor (`air-water-aero.md` §4.7): flyweights on the engine move a valve that lets oil into the hub's cylinder or
//! out of it, the piston turns the blades, and the air's load on them settles the engine's speed.
//!
//! - **The valve** opens with how far the speed is from the one it is set to, all the way at [`BAND`], and passes `Q = C y √Δp` between the governor's pump
//!   and the cylinder or the cylinder and the sump. At the set speed it is shut, the oil is locked in, and the pitch holds whatever the blades ask.
//! - **The hub** turns the blades by a radian for each `V` of oil, so the cylinder's pressure is what holds the blades' own moments ([`kn_aero_rotor::Links`], the
//!   centrifugal flattening most of all) and its spring, over `V`.
//! - **Oil lost** leaves the blades to those: an ordinary hub's go fine, and the engine runs away at speed; a feathering hub's spring and counterweights take them to
//!   the feather, edge on to the air, which is why aeroplanes with two engines have them.

use kn_aero_rotor::Links;
use kn_math::det;
use kn_units::{CubicMeters, CubicMetersPerSecond, NewtonMeters, Pascals, Radians, RadiansPerSecond, Seconds};

/// How far off its speed the engine has it full open, rad/s: a hundred revolutions a minute, an estimate.
pub const BAND: f64 = 10.5;

/// A propeller's hub.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hub {
    /// The oil a radian of pitch takes.
    pub sweeps: CubicMeters,
    /// Its fine and its coarse stop.
    pub stops: [Radians; 2],
    /// The moment its spring and its counterweights turn the blades with at the governed speed: toward fine in an ordinary hub, toward coarse in one that feathers.
    pub spring: NewtonMeters,
    /// Whether oil drives it fine, and its spring to the feather, or oil coarse.
    pub feathers: bool,
}

impl Hub {
    /// A light single's two blades: 47 mL for each tenth of a radian (an 85 mm piston, 83 mm a radian), an estimate.
    pub const LIGHT: Self = Self {
        sweeps: CubicMeters::new(4.7e-4),
        stops: [Radians::new(0.05), Radians::new(0.90)],
        spring: NewtonMeters::new(50.0),
        feathers: false,
    };
}

/// A governor on its hub.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Governor {
    /// The hub.
    pub hub: Hub,
    /// The speed its lever asks for.
    pub set: RadiansPerSecond,
    /// What its valve passes wide open, m³/s for each root pascal across it.
    pub passes: f64,
    pitch: f64,
    pressure: f64,
    draws: f64,
}

impl Governor {
    /// The pressure a governor's own pump makes of the engine's oil, 275 psi.
    pub const PUMPED: Pascals = Pascals::new(1.9e6);
    /// What a light engine's passes: 8 L/min at a megapascal.
    pub const LIGHT: f64 = 1.3e-7;

    /// A light engine's on `hub`, set to `set`, the blades at `pitch`.
    #[must_use]
    pub const fn new(hub: Hub, set: RadiansPerSecond, pitch: Radians) -> Self {
        Self { hub, set, passes: Self::LIGHT, pitch: pitch.value(), pressure: 0.0, draws: 0.0 }
    }

    /// `dt` at the shaft's `rate`, the blades asking `links` of the hub and the pump giving `supply`, none with no oil. Gives the blades' pitch.
    pub fn step(&mut self, rate: RadiansPerSecond, links: &Links, supply: Pascals, dt: Seconds) -> Radians {
        let sweeps = self.hub.sweeps.value().max(1e-9);
        let [fine, coarse] = self.hub.stops.map(Radians::value);
        // What must push the blades coarse, and which way the oil does.
        let coarsens = links.collective.value();
        let (asks, way) = if self.hub.feathers {
            (self.hub.spring.value() - coarsens, -1.0)
        } else {
            (self.hub.spring.value() + coarsens, 1.0)
        };
        self.pressure = (asks / sweeps).max(0.0);
        // Too fast asks for more pitch: oil in where that drives it coarse, out where it drives it fine.
        let opens = way * det::clamp((rate.value() - self.set.value()) / BAND, -1.0, 1.0);
        let across = if opens > 0.0 { supply.value() - self.pressure } else { self.pressure };
        let flows = self.passes * opens * across.signum() * det::sqrt(across.abs());
        let was = self.pitch;
        // Blades that push the other way than their hub's oil does draw it in, and move only as the valve lets them.
        self.pitch = det::clamp(was + way * flows * dt.value() / sweeps, fine, coarse);
        self.draws = if opens > 0.0 { way * (self.pitch - was) * sweeps / dt.value().max(1e-9) } else { 0.0 };
        Radians::new(self.pitch)
    }

    /// The blades' pitch.
    #[must_use]
    pub const fn pitch(&self) -> Radians {
        Radians::new(self.pitch)
    }

    /// The cylinder's pressure over the last step, and the oil the pump sent it.
    #[must_use]
    pub const fn oil(&self) -> (Pascals, CubicMetersPerSecond) {
        (Pascals::new(self.pressure), CubicMetersPerSecond::new(self.draws))
    }
}

#[cfg(test)]
mod tests;
