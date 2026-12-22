//! A waterjet's pump, between the water at its intake and the nozzle behind it (`air-water-hydro.md` §5.3).
//!
//! - **The flow** is where the pump's head meets what the duct asks. The head follows the affinity laws from the design
//!   point (Karassik et al., *Pump Handbook*, 4th ed., 2008): `H / H_d = s ω̂² − (s − 1) q̂²`, `ω̂` and `q̂` the speed and flow over the
//!   design's and `s` the head at no flow. The duct asks for the jet's own head and its losses, less what the boat's way
//!   rams in: `(1 + ζ_n) v_j² / 2g − (1 − ζ_in) V² / 2g`, with the nozzle at the water's surface.
//! - **The torque** is the head's over an efficiency that falls either side of the design's flow as `η = η_d x (2 − x)`,
//!   `x = q̂ / ω̂`: `T = ρ g Q_d H / (ω_d η_d (2 − x))`, which stays finite down to no flow.
//! - **Cavitation:** a pump of suction specific speed `S` passes `Q` at `ω` only with
//!   `g NPSH ≥ (ω √Q / S)^{4/3}` of head above the vapour's at its eye. What the intake has is the air's and the
//!   water's pressure over it and the ram of the boat's way. Past that the flow is held at `(S / ω)² (g NPSH)^{3/2}`, and the
//!   head that flow asks for, not the pump's own, loads the shaft: revved harder it pushes less and runs away. A boat
//!   opened up from rest does this until its way feeds the pump.
//! - **Air:** an intake partly out of the water draws air for that share, and the mixture weighs as much less: thrust and
//!   torque fall together and the shaft races.

use kn_math::det;
use kn_units::{
    CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, Pascals, RadiansPerSecond,
};

#[cfg(test)]
mod tests;

/// Standard gravity, m/s².
const GRAVITY: f64 = 9.806_65;

/// A waterjet's pump, duct and nozzle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pump {
    /// The nozzle's diameter.
    pub nozzle: Meters,
    /// The design point's shaft speed.
    pub speed: RadiansPerSecond,
    /// Its flow.
    pub flow: CubicMetersPerSecond,
    /// Its head.
    pub head: Meters,
    /// Its efficiency.
    pub efficiency: f64,
    /// The head at no flow over the design's: 1.3 for a flat radial pump, 1.6 or so for a mixed-flow one.
    pub shut_off: f64,
    /// The suction specific speed `ω √Q / (g NPSH)^{3/4}` it stands before it cavitates: 3 to 4.
    pub suction: f64,
    /// The share of the ram the intake loses, and the nozzle's loss over the jet's head.
    pub losses: (f64, f64),
}

/// The water at a pump's intake.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Intake {
    /// The water's density.
    pub density: KilogramsPerCubicMeter,
    /// The air's pressure on the water and the water's vapour pressure.
    pub pressures: (Pascals, Pascals),
    /// The water over the intake; negative above the surface.
    pub depth: Meters,
    /// The share of the intake's mouth under water, 0 to 1.
    pub wet: f64,
    /// The boat's way through the water.
    pub way: MetersPerSecond,
}

/// What a pump does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Running {
    /// The volume it passes.
    pub flow: CubicMetersPerSecond,
    /// What its shaft takes.
    pub torque: NewtonMeters,
    /// The suction head it has over what it needs at the flow it would pass: under 1 it cavitates.
    pub margin: f64,
}

impl Pump {
    /// What the pump does at shaft speed `speed` with `intake`; a stopped or backward shaft passes nothing.
    #[must_use]
    pub fn run(&self, speed: RadiansPerSecond, intake: &Intake) -> Running {
        let omega = speed.value();
        if omega <= 0.0 || intake.wet <= 0.0 {
            return Running { margin: f64::INFINITY, ..Running::default() };
        }
        let area = core::f64::consts::FRAC_PI_4 * self.nozzle.value() * self.nozzle.value();
        let (design, head) = (det::max(self.flow.value(), 1e-9), self.head.value());
        let (turns, way) = (omega / self.speed.value(), det::max(intake.way.value(), 0.0));
        let ram = (1.0 - self.losses.0) * way * way / (2.0 * GRAVITY);
        let duct = (1.0 + self.losses.1) / (2.0 * GRAVITY * area * area);
        let lift = self.shut_off * head * turns * turns + ram;
        let wanted = det::sqrt(det::max(lift, 0.0) / (duct + (self.shut_off - 1.0) * head / (design * design)));
        let (air, vapour) = intake.pressures;
        let still = (air.value() - vapour.value()) / intake.density.value() + GRAVITY * intake.depth.value();
        let suction = det::max(still + GRAVITY * ram, 0.0);
        let needs = det::pow(omega * det::sqrt(wanted) / self.suction, 4.0 / 3.0);
        let margin = suction / det::max(needs, 1e-9);
        let most = (self.suction / omega) * (self.suction / omega) * suction * det::sqrt(suction);
        let flow = det::min(wanted, most);
        let asked = det::max(duct * flow * flow - ram, 0.0);
        let slack = det::max(2.0 - flow / (design * turns), 0.5);
        let mixture = intake.density.value() * det::min(intake.wet, 1.0);
        let torque = mixture * GRAVITY * design * asked / (self.speed.value() * self.efficiency * slack);
        Running { flow: CubicMetersPerSecond::new(flow), torque: NewtonMeters::new(torque), margin }
    }
}
