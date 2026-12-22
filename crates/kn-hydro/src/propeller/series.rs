//! A B-series screw's open-water coefficients, and its thrust and torque.
//!
//! `J = V_A / (n D)`, `T = ρ n |n| D⁴ K_T(J)`, `Q = ρ n |n| D⁵ K_Q(J)`, `η₀ = J K_T / (2π K_Q)` (Carlton, *Marine
//! Propellers and Propulsion*, 4th ed., 2018, ch. 6). The published polynomials cover the first quadrant only, the
//! screw turning ahead with the water coming on from ahead; they are read up to `J = P/D`, about where the thrust ends.
//! Stopped, turning astern, driven round by the water, or with the water coming from astern, the screw is read from the
//! measured four-quadrant series instead (`quadrant`).

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, Newtons, RadiansPerSecond};

use super::quadrant::{stalled, star};
use super::table::{THRUST, TORQUE};
use crate::propeller::cavitation::{Immersion, back_cavitation, cavitation_number, stalled_kept, thrust_kept};
use crate::propeller::ventilation::{Working, kept_near};

/// The highest advance ratio the polynomials may be read at, beyond any B-series screw's zero thrust: past it they turn
/// back up.
pub const MOST_ADVANCE: f64 = 1.6;
/// The greatest advance ratio reported, ahead or astern: a stopped screw's has no end.
const FARTHEST: f64 = 100.0;

/// The power of the thrust it keeps near the surface that an open screw's torque keeps.
const OPEN: f64 = 0.85;

/// The advance ratio of a screw whose turns carry its pitch circle's measure `n D` at `turned`, in water coming at `ahead`.
pub(super) fn advance(turned: f64, ahead: f64) -> f64 {
    if turned.abs() * FARTHEST <= ahead.abs() {
        FARTHEST * ahead.signum() * if turned < 0.0 { -1.0 } else { 1.0 }
    } else {
        ahead / turned
    }
}

/// A Wageningen B-series screw.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The advance ratio `V_A / (n D)`, within a hundred either way: negative where the water comes from behind the turning.
    pub advance: f64,
    /// The back-cavitation extent on Burrill's diagram, per cent; none for blades that are stalled.
    pub cavitation: f64,
    /// The share of its thrust kept, from cavitation and how near the surface it works.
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
        let (d, va) = (self.diameter.value(), inflow.value());
        let speed_07 = 0.7 * core::f64::consts::PI * n * d;
        let dynamic = 0.5 * density.value() * (va * va + speed_07 * speed_07);
        if d <= 0.0 || dynamic < 1e-12 {
            return Loads {
                thrust: Newtons::new(0.0),
                torque: NewtonMeters::new(0.0),
                advance: 0.0,
                cavitation: 0.0,
                kept: 1.0,
            };
        }
        let advance = advance(n * d, va);
        let [open, turning] = if n > 0.0 && (0.0..=self.pitch_ratio).contains(&advance) {
            let scale = density.value() * n * n * d * d * d * d;
            [scale * self.thrust_coefficient(advance), scale * d * self.torque_coefficient(advance)]
        } else {
            let [thrust, torque] = star(self, speed_07, va);
            let area = core::f64::consts::FRAC_PI_4 * d * d;
            [thrust * dynamic * area, torque * dynamic * area * d]
        };
        let sigma = cavitation_number(density, immersion, inflow, shaft, self.diameter);
        let projected = self.area_ratio * core::f64::consts::FRAC_PI_4 * d * d * (1.067 - 0.229 * self.pitch_ratio);
        let loading = open.abs() / det::max(projected * dynamic, 1e-9);
        let stall = stalled(self.pitch_ratio, advance);
        let working = back_cavitation(sigma, loading);
        let solid = thrust_kept(working) * (1.0 - stall) + stalled_kept(sigma, loading) * stall;
        let near = kept_near(
            &Working {
                depth: immersion.depth,
                diameter: self.diameter,
                area_ratio: self.area_ratio,
                advance,
                thrust: open.abs() / det::max(density.value() * n * n * d * d * d * d, 1e-9),
                speed2: va * va + speed_07 * speed_07,
            },
            immersion.gravity,
        );
        let kept = near * solid;
        Loads {
            thrust: Newtons::new(open * kept),
            torque: NewtonMeters::new(turning * solid * det::pow(near, OPEN)),
            advance,
            cavitation: working * (1.0 - stall),
            kept,
        }
    }
}
