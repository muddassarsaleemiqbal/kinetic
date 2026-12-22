//! Air in the oil: how it gets in at a low tank or a loose suction hose, how long the tank takes to let it go, and how it makes the
//! oil give (Merritt, *Hydraulic Control Systems*, 1967, section 2.3; Totten et al., *Tiny Bubbles*, Tribology & Lubrication
//! Technology, February 2015).
//!
//! - **It gives.** Bubbles that are a share `α` of the oil at the atmosphere's pressure `p_a` shrink to `α (p_a / p)^{1/n}` under
//!   pressure `p`, `n` = 1.4 in a pump's or a cylinder's hurry. So oil with 5 % of air in it takes up 4 % of its volume on the way to
//!   the first ten bar and little after: a cylinder sinks and springs before it lifts, a pump gives that much less, and a brake pedal goes
//!   down. [`Volume::set_air`](crate::Volume::set_air) and [`Cylinder::set_air`](crate::Cylinder::set_air) hold it so, and
//!   [`Pump::set_air`](crate::Pump::set_air) takes the bubbles out of what it delivers.
//! - **It gets in.** A tank's outlet draws a whirl down to it when the oil over it is lower than `S = d (1 + 2.3 Fr)`, `Fr = v/√(g d)`
//!   of the flow in its mouth (ANSI/HI 9.8, *Rotodynamic pumps for pump intake design*, its minimum submergence); under that the share of
//!   air grows, here as the square of what is missing, to all air with the mouth bare.
//! - **It gets out.** Small bubbles rise slowly in oil: a VG 46 may take ten minutes to be clear again (DIN 51524-2's limit for the air
//!   release of ISO 9120), about a hundred seconds to lose two thirds.

use kn_math::det::{clamp, max, min, sqrt};
use kn_units::{CubicMeters, CubicMetersPerSecond, Meters, Seconds};

/// Standard gravity, m/s².
const GRAVITY: f64 = 9.806_65;
/// How long a tank takes to let go of all but a third of its bubbles, s.
const RELEASE: f64 = 100.0;
/// The most air that oil carries and is still oil, as a share of it at the atmosphere's pressure (an estimate).
const MOST: f64 = 0.3;

/// The air in a tank's oil.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirInOil {
    share: f64,
}

impl AirInOil {
    /// The bubbles' share of the oil at the atmosphere's pressure.
    #[must_use]
    pub const fn share(&self) -> f64 {
        self.share
    }

    /// The share of air in what a mouth of diameter `mouth` draws at `flow`, `over` it of oil.
    #[must_use]
    pub fn drawn(over: Meters, mouth: Meters, flow: CubicMetersPerSecond) -> f64 {
        let d = max(mouth.value(), 1e-6);
        let speed = flow.value().abs() / (core::f64::consts::FRAC_PI_4 * d * d);
        let froude = speed / sqrt(GRAVITY * d);
        let least = d * (1.0 + 2.3 * froude);
        let missing = clamp(1.0 - over.value() / least, 0.0, 1.0);
        missing * missing
    }

    /// Goes on by `dt` with `oil` in the tank and `air` drawn into the circuit, which comes back with the oil it went out with.
    pub fn step(&mut self, oil: CubicMeters, air: CubicMetersPerSecond, dt: Seconds) {
        let dt = dt.value();
        let stays = libm::exp(-dt / RELEASE);
        self.share = min(self.share * stays + air.value() * dt / max(oil.value(), 1e-6), MOST);
    }
}
