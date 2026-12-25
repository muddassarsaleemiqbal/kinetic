//! A whole rotor stepped in time: each blade's elements in the hub's own axes, the blades' flap, Pitt and Peters's
//! inflow, and the wrench the air puts on the hub (§4.3, §4.4).
//!
//! - **Hub axes:** `x` aft, `y` to starboard, `z` up the shaft; the rotor turns anticlockwise seen from above, and the
//!   azimuth `ψ` is measured from `x`, so `ψ = 0` points downstream in forward flight and the advancing blade is at
//!   `ψ = 90°`. A rotor that turns the other way is the same rotor in a mirrored frame.
//! - **The blade:** a rigid rod hinged `e` out from the shaft, flapping by `β` about `a = −e_T`; its element at `r R`
//!   sits at `p = e e_R + (r R − e) s` with `s = cos β e_R + sin β z`, and its normal is `n = −sin β e_R + cos β z`. The
//!   air at the element is the hub's air, less the induced inflow, `ω_h × p`, `Ω z × p` and the flap's `(r R − e) β̇ n`
//!   (Johnson 2013 ch. 5's kinematics, taken whole rather than to small angles).
//! - **The flap equation,** a rod's exact rotation about its hinge in a hub turning at `ω_h`:
//!   `I (β̈ + ω̇_h · a + ω_h · ((ω_h + Ω z) × a) + (ω · s)(ω · n)) = M_a − K (β − β_p)`, `ω = ω_h + Ω z`. With the hub
//!   at rest the last term is the centrifugal stiffness `Ω² sin β cos β`; with it pitching it holds the gyroscopic
//!   moments that tilt the disc. A hinge off the shaft is itself flung round, by `a_e`, and the blade's first moment
//!   `S = 3 I / 2 (R − e)` about it adds `S n · a_e`, a stiffness of `Ω² · 3e / 2(R − e)`. It is stepped by [`crate::Propagator`] with the aerodynamic damping `γ Ω / 8` and the
//!   stiffness `Ω² (ν² + γ K_p / 8)`, `ν² = 1 + 3e / 2(R − e) + K / I Ω²`, taken exactly and the rest held at the sub-interval's midpoint.
//! - **The hub:** [`Hub::Rigid`] holds every blade at the precone; [`Hub::Articulated`] flaps each on its own;
//!   [`Hub::Teetering`] is two blades on one beam, `β₁ = β_p + β_t` and `β₂ = β_p − β_t`, with `β̈_t` the mean of the
//!   two blades' own accelerations taken with opposite signs. A hinge carries no moment about its own axis, so that
//!   part of the blades' moment does not reach the hub; a flap spring's `K (β − β_p) a` does, and so does the pull of a
//!   blade on a hinge off the shaft, `e` times the lift on it less what its middle's acceleration takes. That is what lets
//!   an articulated or a hingeless rotor turn a helicopter with no thrust on it, where a teetering one cannot.
//! - **Tip loss:** inside `B R` the elements lift and drag; outside it they only drag (Leishman 2006 §3.3.3).
//! - **The vortex ring's roughness:** deep in the ring the thrust and the hub's moments shake at 1–3 Hz ([`rough`]).
//! - **The stops:** a blade that meets its stop is held there, and the momentum it had goes into the hub
//!   ([`State::bump`]): mast bumping, on a teetering hub.
//! - **Broken blades:** a blade may end short of the tip ([`State::cut`]). What is left lifts out to its end, flaps
//!   with the inertia left to it, and no longer balances the blades across the hub ([`broken`]).
//! - **The pitch links:** the moments that twist the blades, which the controls hold ([`State::links`], [`links`]).
//! - **Track and balance:** a blade set with more pitch than the others flies above them and one that is heavier pulls harder, and either
//!   shakes the hub once a turn ([`State::set_blade`], [`track`]).
//! - **Ice:** what grows on the blades, spoils their sections and is thrown off ([`State::accrete`]).
//! - **Sub-intervals:** a step is cut into `⌈Ω h / 0.22⌉` pieces, each read at its midpoint: the azimuth, each flap
//!   carried half a piece at its rate, and the inflow carried half a piece under the last piece's forcing. The blades'
//!   loads there force the whole piece.

#[cfg(test)]
mod tests;

mod broken;
mod element;
mod ice;
mod links;
mod rough;
mod step;
mod track;

use kn_aero_surface::Ice;
use kn_math::DVec3;
use kn_math::det;
use kn_units::{KilogramMetersSquared, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMetersPerRadian};
use kn_units::{Radians, RadiansPerSecond};

use crate::{Blade, Inflow};

pub use ice::{Shed, bond};
pub use links::Links;
pub use track::BladeSet;

/// How the blades are held on the shaft.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Hub {
    /// No flapping: every blade stays at the precone (a propeller, a stiff tail rotor).
    Rigid,
    /// Each blade flaps on its own hinge, [`Rotor::hinge`] out from the shaft. A hingeless hub is one of these to its
    /// blades: a hinge about a tenth of the radius out, or nearer in with a spring ([`Rotor::flap_frequency`]).
    Articulated,
    /// Two blades on one beam, teetering about the shaft.
    Teetering,
}

/// A rotor: its blades and how they are held.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rotor {
    /// The blades.
    pub blade: Blade,
    /// The hub.
    pub hub: Hub,
    /// One blade's moment of inertia about its flap hinge.
    pub inertia: KilogramMetersSquared,
    /// How far from the shaft an articulated blade's flap hinge is.
    #[serde(default)]
    pub hinge: Meters,
    /// Each blade's flap spring (zero for a free hinge).
    pub spring: NewtonMetersPerRadian,
    /// The angle the blades are set up at, and the spring's rest angle.
    pub precone: Radians,
    /// Pitch–flap coupling `K_p = tan δ₃`: pitch falls by `K_p` for each radian of flap.
    pub pitch_flap: f64,
    /// How far a blade (or the teetering beam) can flap either way from the precone before it meets its stop.
    pub stop: Radians,
    /// The tip-loss factor `B`: outside `B R` the blades only drag. See [`tip_factor`].
    pub tip: f64,
}

/// Leishman's (2006, eq. 3.82) tip-loss factor `B = 1 − √(2 C_T) / N_b` for a rotor designed to `thrust_coefficient`.
#[must_use]
pub fn tip_factor(count: u32, thrust_coefficient: f64) -> f64 {
    1.0 - det::sqrt(2.0 * det::max(thrust_coefficient, 0.0)) / f64::from(count.max(1))
}

impl Rotor {
    /// The Lock number `γ = ρ a c R⁴ / I`, the ratio of the blade's aerodynamic to its inertial flap moments.
    #[must_use]
    pub fn lock(&self, density: KilogramsPerCubicMeter) -> f64 {
        let slope = self.blade.effective().lift_slope;
        let r = self.blade.radius.value();
        density.value() * slope * self.blade.chord.value() * r * r * r * r / det::max(self.inertia.value(), 1.0e-9)
    }

    /// How often a blade flaps in a turn with no air on it, `ν_β` (§4.4): 1 hinged at the shaft, about 1.03 articulated
    /// and 1.1 to 1.15 on a hingeless hub.
    #[must_use]
    pub fn flap_frequency(&self, spin: RadiansPerSecond) -> f64 {
        let w = det::max(spin.value().abs(), 1.0e-3);
        det::sqrt(1.0 + self.lead() + self.spring.value() / (det::max(self.inertia.value(), 1.0e-9) * w * w))
    }

    /// How far out its flap hinges are, m: none off the shaft but an articulated hub's.
    pub(crate) fn out(&self) -> f64 {
        if self.hub == Hub::Articulated {
            det::clamp(self.hinge.value(), 0.0, 0.5 * self.blade.radius.value())
        } else {
            0.0
        }
    }

    /// The length of the rod beyond the hinge, m.
    pub(crate) fn arm(&self) -> f64 {
        det::max(self.blade.radius.value() - self.out(), 1.0e-9)
    }

    /// `S e / I`: what a hinge out from the shaft adds to the flap's stiffness, over `Ω²`.
    pub(crate) fn lead(&self) -> f64 {
        1.5 * self.out() / self.arm()
    }
}

/// The air and the hub's motion a rotor is stepped in, all in hub axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    /// The air's velocity relative to the hub, m/s (a hub climbing at 5 m/s sees `z = −5`).
    pub air: DVec3,
    /// The hub's angular velocity, rad/s.
    pub rate: DVec3,
    /// The hub's angular acceleration, rad/s².
    pub acceleration: DVec3,
    /// The shaft's speed `Ω`, anticlockwise from above; a negative speed is read as stopped.
    pub spin: RadiansPerSecond,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// The speed of sound.
    pub sound: MetersPerSecond,
    /// The hub's height above the ground or water, if near it (Cheeseman and Bennett, [`crate::ground`]).
    pub height: Option<Meters>,
}

/// The swashplate's pitch: `θ = θ₀ + θ_1c cos ψ + θ_1s sin ψ` at 0.75 R, with `ψ` the blade's azimuth in hub axes.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Controls {
    /// `θ₀`.
    pub collective: Radians,
    /// `θ_1c`.
    pub cosine: Radians,
    /// `θ_1s`.
    pub sine: Radians,
}

/// One flap degree of freedom: a blade's, or the teetering beam's.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flap {
    /// The angle from the precone, rad.
    pub angle: f64,
    /// Its rate, rad/s.
    pub rate: f64,
}

/// A rotor's state: where the blades are, how they flap and the inflow through the disc.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct State {
    /// The first blade's azimuth, in `[0, 2π)`.
    pub azimuth: Radians,
    /// One per blade on an articulated hub, one for a teetering beam, none on a rigid hub.
    pub flaps: Vec<Flap>,
    /// The inflow, over [`State::scale`].
    pub inflow: Inflow,
    /// The speed the inflow is over, m/s: `Ω R`, but never below 1 m/s so a stopped rotor stays finite.
    scale: f64,
    /// The inflow's last forcing, which carries it to each sub-interval's midpoint before the blades read it.
    forcing: [f64; 3],
    /// The azimuth in hub axes of the wind that both are along and across.
    #[serde(default)]
    faces: f64,
    /// The time stepped since the rotor was made, s: the vortex ring's roughness is read at it.
    clock: f64,
    /// How much of each blade is left on the hub, over the radius; empty while every blade is whole.
    #[serde(default)]
    left: Vec<f64>,
    /// The hardest moment the blades' stops put on the hub over the last step, N·m.
    #[serde(default)]
    bump: f64,
    /// The ice on each blade's lifting stations; empty while the blades are clean.
    ice: Vec<[Ice; ice::STATIONS]>,
    /// How each blade is set apart from the others; empty while they are all alike.
    #[serde(default)]
    sets: Vec<BladeSet>,
    /// What the pitch links held over the last step: Σ L, Σ L cos ψ and Σ L sin ψ, N·m.
    #[serde(default)]
    links: [f64; 3],
}

impl State {
    /// A rotor at rest: blades at the precone and no inflow.
    #[must_use]
    pub fn new(rotor: &Rotor) -> Self {
        let count = match rotor.hub {
            Hub::Rigid => 0,
            Hub::Articulated => rotor.blade.count,
            Hub::Teetering => 1,
        };
        Self {
            azimuth: Radians::new(0.0),
            flaps: (0..count).map(|_| Flap::default()).collect(),
            inflow: Inflow::default(),
            scale: 1.0,
            forcing: [0.0; 3],
            faces: 0.0,
            clock: 0.0,
            left: Vec::new(),
            bump: 0.0,
            ice: Vec::new(),
            sets: Vec::new(),
            links: [0.0; 3],
        }
    }

    /// The moment the blades put on the hub over the last step by driving onto their stops, N·m: 0 while they flap
    /// clear of them. It is in the wrench [`State::step`] returned.
    #[must_use]
    pub const fn bump(&self) -> f64 {
        self.bump
    }

    /// The speed the inflow states are over, m/s.
    #[must_use]
    pub fn scale(&self) -> f64 {
        self.scale
    }

    /// Blade `index`'s flap from the shaft's normal plane (precone included), rad, for drawing and for the checks.
    #[must_use]
    pub fn flap(&self, rotor: &Rotor, index: u32) -> f64 {
        let precone = rotor.precone.value();
        match rotor.hub {
            Hub::Rigid => precone,
            Hub::Articulated => {
                self.flaps.get(usize::try_from(index).unwrap_or(usize::MAX)).map_or(precone, |f| precone + f.angle)
            }
            Hub::Teetering => {
                let teeter = self.flaps.first().map_or(0.0, |f| f.angle);
                if index.is_multiple_of(2) { precone + teeter } else { precone - teeter }
            }
        }
    }
}
