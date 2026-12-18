//! A B-series screw's open-water coefficients, and its thrust and torque.
//!
//! `J = V_A / (n D)`, `T = ρ n |n| D⁴ K_T(J)`, `Q = ρ n |n| D⁵ K_Q(J)`, `η₀ = J K_T / (2π K_Q)` (Carlton, *Marine
//! Propellers and Propulsion*, 4th ed., 2018, ch. 6). The published polynomials cover the first quadrant only, the
//! screw turning ahead with the water coming on from ahead: until four-quadrant data is taken in, a screw turning
//! astern gives the same thrust reversed, a screw meeting water from behind is read at `J = 0` (bollard), and `J` is
//! held at [`MOST_ADVANCE`], past which the polynomials turn back up.

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, Newtons, RadiansPerSecond};

use super::table::{THRUST, TORQUE};
use crate::propeller::cavitation::{Immersion, back_cavitation, cavitation_number, thrust_kept};
use crate::propeller::ventilation::submerged_share;

/// The highest advance ratio read, beyond any B-series screw's zero thrust.
pub const MOST_ADVANCE: f64 = 1.6;

/// A Wageningen B-series screw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BSeries {
    /// Diameter `D`.
    pub diameter: Meters,
    /// Pitch over diameter, `P/D`.
    pub pitch_ratio: f64,
    /// Expanded blade area over disc area, `A_E/A_0`.
    pub area_ratio: f64,
    /// Blade count `Z`.
    pub blades: u8,
}

/// A screw's thrust and torque, and what cut them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Loads {
    /// Thrust along the shaft, positive ahead.
    pub thrust: Newtons,
    /// Torque the water puts against the shaft's turning, positive against turning ahead.
    pub torque: NewtonMeters,
    /// The advance ratio read.
    pub advance: f64,
    /// The back-cavitation extent on Burrill's diagram, per cent.
    pub cavitation: f64,
    /// The share of thrust and torque kept, from cavitation and the disc's share under water.
    pub kept: f64,
}

/// `x` to the small whole power `n` by repeated products, the same on every machine.
fn power(x: f64, n: i32) -> f64 {
    (0..n).fold(1.0, |product, _| product * x)
}

impl BSeries {
    /// `Σ C J^s (P/D)^t (A_E/A_0)^u Z^v` over `terms`.
    fn sum(&self, terms: &[(f64, [i32; 4])], advance: f64) -> f64 {
        let z = f64::from(self.blades);
        terms
            .iter()
            .map(|(c, [s, t, u, v])| {
                c * power(advance, *s) * power(self.pitch_ratio, *t) * power(self.area_ratio, *u) * power(z, *v)
            })
            .sum()
    }

    /// The thrust coefficient `K_T` at advance ratio `advance`.
    #[must_use]
    pub fn thrust_coefficient(&self, advance: f64) -> f64 {
        self.sum(&THRUST, advance)
    }

    /// The torque coefficient `K_Q` at advance ratio `advance`.
    #[must_use]
    pub fn torque_coefficient(&self, advance: f64) -> f64 {
        self.sum(&TORQUE, advance)
    }

    /// The open-water efficiency `η₀ = J K_T / (2π K_Q)`.
    #[must_use]
    pub fn efficiency(&self, advance: f64) -> f64 {
        let kq = self.torque_coefficient(advance);
        if kq.abs() < 1e-12 { 0.0 } else { advance * self.thrust_coefficient(advance) / (core::f64::consts::TAU * kq) }
    }

    /// The thrust and torque in water of `density` with the shaft turning at `shaft` and the water arriving at
    /// `inflow` along the shaft (positive from ahead), the hub at `immersion`.
    #[must_use]
    pub fn loads(
        &self,
        density: KilogramsPerCubicMeter,
        shaft: RadiansPerSecond,
        inflow: MetersPerSecond,
        immersion: &Immersion,
    ) -> Loads {
        let n = shaft.value() / core::f64::consts::TAU;
        let d = self.diameter.value();
        if n.abs() < 1e-9 || d <= 0.0 {
            return Loads {
                thrust: Newtons::new(0.0),
                torque: NewtonMeters::new(0.0),
                advance: 0.0,
                cavitation: 0.0,
                kept: 1.0,
            };
        }
        let ahead = inflow.value() * n.signum();
        let advance = det::clamp(ahead / (n.abs() * d), 0.0, MOST_ADVANCE);
        let scale = density.value() * n * n.abs() * d * d * d * d;
        let open = scale * self.thrust_coefficient(advance);
        let sigma = cavitation_number(density, immersion, inflow, shaft, self.diameter);
        let projected = self.area_ratio * core::f64::consts::FRAC_PI_4 * d * d * (1.067 - 0.229 * self.pitch_ratio);
        let speed_07 = 0.7 * core::f64::consts::PI * n * d;
        let dynamic = 0.5 * density.value() * (inflow.value() * inflow.value() + speed_07 * speed_07);
        let loading = open.abs() / det::max(projected * dynamic, 1e-9);
        let cavitation = back_cavitation(sigma, loading);
        let share = submerged_share(immersion.depth, self.diameter);
        let kept = thrust_kept(cavitation) * share;
        Loads {
            thrust: Newtons::new(open * kept),
            torque: NewtonMeters::new(scale * d * self.torque_coefficient(advance) * kept),
            advance,
            cavitation,
            kept,
        }
    }
}
