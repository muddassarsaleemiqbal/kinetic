//! How a tuned intake fills the engine: its runners' and cams' [`Map`], the gas left in the cylinder, and the ECU that sets them.

use kn_math::det;

use super::Engine;
use crate::gas::GAMMA_EXHAUST;

/// The exhaust's pressure over the intake's that the map is worked out at (`air::runners`).
const OPEN: f64 = 1.05;

impl Engine {
    /// How full its cylinders get at `omega` over the intake's density; 1 without a tuned intake, whose `breathing` says it all.
    /// The gas left in the clearance swells to the intake's pressure and takes that room from the charge: Heywood 2018, eq. 6.2's
    /// `(r_c − (p_e/p_i)^(1/γ)) / (r_c − 1)`, over what the map already holds of it.
    pub(super) fn filled(&self, omega: f64) -> f64 {
        let late = self.cams.map_or(1.0, |b| b.fills());
        let Some(map) = &self.fill else { return late };
        let r = self.spec.geometry.compression_ratio;
        let left = |ratio: f64| (r - det::pow(ratio.max(0.1), 1.0 / GAMMA_EXHAUST)).max(0.0);
        let ratio = self.air.p_exhaust / self.air.p_intake.max(1.0);
        late * map.at(omega, self.set) * left(ratio) / left(OPEN)
    }

    /// The ECU sets the cam and the flap for the most charge at `omega`; the oil at `pressure` moves the cam.
    pub(super) fn step_cams(&mut self, omega: f64, pressure: f64, dt: f64) {
        if let (Some(t), Some(map)) = (&self.spec.tuning, &self.fill) {
            self.set = t.moved(self.set, map.best(omega), pressure, dt);
        }
    }
}

#[cfg(test)]
mod tests;
