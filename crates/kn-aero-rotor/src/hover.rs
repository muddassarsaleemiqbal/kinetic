//! Blade-element momentum in hover and axial climb (§4.2), annulus by annulus.
//!
//! At each station the inflow ratio `λ`, momentum's `λ_c + λ_i` with its induced part `κ` ([`Blade::induced`]) times, is what makes the annulus's momentum thrust equal its blades'
//! (Leishman 2006 §3.3, with Prandtl's tip loss `F` in the momentum balance, §3.3.3 and eq. 3.83):
//!
//! ```text
//! 4 F r λ_i |λ_c + λ_i| dr = ½ σ U² (c_l cos φ − c_d sin φ) dr,   U² = r² + λ²,  φ = atan2(λ, r),  λ = λ_c + κ λ_i
//! F = (2/π) arccos(exp(−f)),   f = (N_b / 2) (1 − r) / (r |φ|)
//! ```
//!
//! with the section read at `α = θ(r) − φ` and its Mach number `U Ω R / a`. The blades' share falls and the
//! momentum's grows with `λ_i`, so a bisection over `|λ_i| ≤ 0.5` finds the one root in a fixed number of halvings.
//! Momentum here is written for hover, climb and negative thrust; descent below hover is the vortex ring's
//! ([`crate::wake`]).

#[cfg(test)]
mod tests;

use core::f64::consts::FRAC_2_PI;

use kn_aero_surface::Section;
use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, NewtonMeters, Newtons, Radians, RadiansPerSecond, Watts};

use crate::Blade;

/// Halvings of the inflow at a station: 2⁻⁶⁰ of the bracket, past `f64`'s resolution.
const HALVINGS: u32 = 60;
/// Halvings of the collective in a trim.
const TRIM_HALVINGS: u32 = 60;
/// The bracket of the induced inflow ratio at a station.
const INFLOW: f64 = 0.5;
/// The collective a trim searches, rad (−11.5° to 28.6°).
const COLLECTIVE: (f64, f64) = (-0.2, 0.5);
/// Below this tip speed, m/s, the rotor is stopped and makes nothing.
const STOPPED: f64 = 1.0e-6;

/// A rotor in hover or axial flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axial {
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// The speed of sound in it.
    pub sound: MetersPerSecond,
    /// The rotor's speed `Ω`.
    pub speed: RadiansPerSecond,
    /// The climb speed along the shaft, up positive.
    pub climb: MetersPerSecond,
    /// Collective pitch, at 0.75 R.
    pub collective: Radians,
}

/// What a rotor makes in axial flight.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hover {
    /// Thrust along the shaft.
    pub thrust: Newtons,
    /// The air's torque against the rotation.
    pub torque: NewtonMeters,
    /// The shaft power the air takes.
    pub power: Watts,
    /// `C_T = T / (ρ A (Ω R)²)`.
    pub thrust_coefficient: f64,
    /// `C_P = P / (ρ A (Ω R)³)`, equal to `C_Q`.
    pub power_coefficient: f64,
}

impl Hover {
    /// The figure of merit `C_T^{3/2} / (√2 C_P)`, ideal over actual power in hover; zero when nothing is made.
    #[must_use]
    pub fn figure_of_merit(&self) -> f64 {
        if self.power_coefficient <= 0.0 || self.thrust_coefficient <= 0.0 {
            return 0.0;
        }
        det::pow(self.thrust_coefficient, 1.5) / (core::f64::consts::SQRT_2 * self.power_coefficient)
    }
}

impl Blade {
    /// The rotor's thrust, torque and power in axial flight.
    #[must_use]
    pub fn axial(&self, flight: &Axial) -> Hover {
        let radius = self.radius.value();
        let tip = flight.speed.value() * radius;
        if tip.abs() < STOPPED {
            return Hover::default();
        }
        let section = self.effective();
        let climb = flight.climb.value() / tip;
        let mach = tip.abs() / flight.sound.value();
        let sigma = self.solidity();
        let (mut thrust, mut power) = (0.0, 0.0);
        for (r, weight) in self.stations() {
            let pitch = self.pitch(flight.collective, r);
            let (t, p) = annulus(&section, (sigma, self.count, self.induced), r, pitch, climb, mach);
            thrust += weight * t;
            power += weight * p;
        }
        let scale = flight.density.value() * self.disc() * tip * tip;
        Hover {
            thrust: Newtons::new(scale * thrust),
            torque: NewtonMeters::new(scale * radius * power),
            power: Watts::new(scale * tip * power),
            thrust_coefficient: thrust,
            power_coefficient: power,
        }
    }

    /// The collective that gives `thrust` in this flight, and what the rotor makes there; `None` if no collective
    /// between −11.5° and 28.6° reaches it. The flight's own collective is ignored.
    #[must_use]
    pub fn trim(&self, flight: &Axial, thrust: Newtons) -> Option<(Radians, Hover)> {
        let at = |collective: f64| self.axial(&Axial { collective: Radians::new(collective), ..*flight });
        let (mut low, mut high) = COLLECTIVE;
        let target = thrust.value();
        if at(low).thrust.value() > target || at(high).thrust.value() < target {
            return None;
        }
        for _ in 0..TRIM_HALVINGS {
            let middle = 0.5 * (low + high);
            if at(middle).thrust.value() > target {
                high = middle;
            } else {
                low = middle;
            }
        }
        let collective = 0.5 * (low + high);
        Some((Radians::new(collective), at(collective)))
    }
}

/// One annulus at radius fraction `r`: `(dC_T/dr, dC_P/dr)` with the inflow that balances its momentum.
fn annulus(
    section: &Section,
    (sigma, blades, kappa): (f64, u32, f64),
    r: f64,
    pitch: f64,
    climb: f64,
    mach: f64,
) -> (f64, f64) {
    let elements = |induced: f64| {
        let inflow = climb + kappa * induced;
        let phi = det::atan2(inflow, r);
        let speed2 = r * r + inflow * inflow;
        let c = section.coefficients(Radians::new(pitch - phi), mach * det::sqrt(speed2));
        let (sin, cos) = det::sin_cos(phi);
        let thrust = 0.5 * sigma * speed2 * (c.lift * cos - c.drag * sin);
        let power = 0.5 * sigma * speed2 * (c.lift * sin + c.drag * cos) * r;
        (thrust, power, phi)
    };
    let (mut low, mut high) = (-INFLOW, INFLOW);
    for _ in 0..HALVINGS {
        let middle = 0.5 * (low + high);
        let (thrust, _, phi) = elements(middle);
        let momentum = 4.0 * tip_loss(blades, r, phi) * r * middle * (climb + middle).abs();
        if momentum > thrust {
            high = middle;
        } else {
            low = middle;
        }
    }
    let (thrust, power, _) = elements(0.5 * (low + high));
    (thrust, power)
}

/// Prandtl's tip-loss factor at radius fraction `r` and inflow angle `phi` (Leishman 2006 eq. 3.83).
fn tip_loss(blades: u32, r: f64, phi: f64) -> f64 {
    let angle = phi.abs();
    if angle < 1.0e-9 {
        return 1.0;
    }
    let f = 0.5 * f64::from(blades) * (1.0 - r) / (r * angle);
    FRAC_2_PI * det::acos(det::exp(-f))
}
