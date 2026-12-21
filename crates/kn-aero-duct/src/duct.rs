//! A cooling path's airflow (`air-water-aero.md` §5.1): grille, shutters, the stacked cores and the engine bay as one
//! loss coefficient on the core's face velocity, the fan's pressure and the car's speed (ram air) driving it:
//!
//! ```text
//! Δp_fan(Q, ω) + Δp_ram = Δp_loss(Q)
//! Δp_ram  = ½ ρ C_ram max(0, v·t̂)²                         (t̂: the way the air passes the core)
//! Δp_loss = ½ ρ (K + K_shutter) Q|Q| / A²
//! ```
//!
//! Every term is `c − a Q|Q|`, so the operating point is closed form, `Q = sgn(c) √(|c| / a)`: no iteration. A shutter
//! whose louvres leave open a fraction `n` of the face is a thin orifice, `K = (1/(ε n) − 1)²` with the jet's
//! contraction `ε = 0.57 + 0.043/(1.1 − n)` (Idelchik, *Handbook of Hydraulic Resistance*, 3rd ed., 1994, diagram
//! 4-9 and §4.1, after Altshul); fully open it adds nothing, shut it leaves 1 % open (the louvres' leakage).
//! `C_ram`, the share of the dynamic pressure the grille recovers, is 0.6 by default, a mid value of the 0.5–0.8 that
//! cooling-system texts give; the builder's inlet shape sets it.

use kn_math::{DVec3, det};
use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, KilogramsPerSecond, NewtonMeters, RadiansPerSecond};
use kn_units::{Pascals, SquareMeters};

use crate::Fan;

/// The smallest open fraction a shut shutter leaves.
const LEAK: f64 = 0.01;

/// A cooling path.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Duct {
    /// The core's face area.
    pub area: SquareMeters,
    /// The sum of the grille's, cores' and bay's loss coefficients on the face velocity.
    pub losses: f64,
    /// The share of the dynamic pressure the inlet recovers.
    pub ram: f64,
    /// The unit direction air passes the core, in body axes.
    pub through: DVec3,
    /// The shutter's open fraction, 0 to 1 (1 with no shutter).
    pub shutter: f64,
}

/// A cooling path's operating point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Operating {
    /// The volume flow through the core (forward positive).
    pub flow: CubicMetersPerSecond,
    /// The mass flow through the core.
    pub mass_flow: KilogramsPerSecond,
    /// The fan's pressure rise (zero with no fan).
    pub fan_pressure: Pascals,
    /// The torque the fan's shaft must give (zero with no fan).
    pub torque: NewtonMeters,
}

impl Duct {
    /// The shutter's loss coefficient.
    #[must_use]
    pub fn shutter_loss(&self) -> f64 {
        let n = det::clamp(self.shutter, LEAK, 1.0);
        let contraction = 0.57 + 0.043 / (1.1 - n);
        let k = 1.0 / (contraction * n) - 1.0;
        k * k
    }

    /// The ram pressure the air at `air` (the air's velocity relative to the body, body axes) gives the core.
    #[must_use]
    pub fn ram_pressure(&self, density: KilogramsPerCubicMeter, air: DVec3) -> Pascals {
        let v = det::max(air.dot(self.through), 0.0);
        Pascals::new(0.5 * density.value() * self.ram * v * v)
    }

    /// The operating point with `fan` (if any) turning at `speed`, the air moving at `air` relative to the body.
    #[must_use]
    pub fn operate(
        &self,
        density: KilogramsPerCubicMeter,
        air: DVec3,
        fan: Option<&Fan>,
        speed: RadiansPerSecond,
    ) -> Operating {
        let rho = density.value();
        let area = det::max(self.area.value(), 1e-9);
        let mut drive = self.ram_pressure(density, air).value();
        let mut resist = 0.5 * rho * (self.losses + self.shutter_loss()) / (area * area);
        if let Some(f) = fan {
            drive += f.shut(density, speed);
            resist += rho * f.flow_term();
        }
        let q = if resist > 0.0 { drive.signum() * det::sqrt(drive.abs() / resist) } else { 0.0 };
        let (fan_pressure, torque) = fan.map_or((Pascals::new(0.0), NewtonMeters::new(0.0)), |f| {
            (f.pressure(density, q, speed), f.torque(density, q, speed))
        });
        Operating {
            flow: CubicMetersPerSecond::new(q),
            mass_flow: KilogramsPerSecond::new(rho * q),
            fan_pressure,
            torque,
        }
    }
}

#[cfg(test)]
mod tests;
