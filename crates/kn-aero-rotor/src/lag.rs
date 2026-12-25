//! Blades that swing fore and aft on drag hinges, and the damper that each swings against (§4.4; `docs/catalogue/aero.md`, `rotor_hub`).
//!
//! A blade that flaps feels its middle drawn in and out, so an articulated hub lets it lag as well as flap, on a hinge at the same place.
//! Flung out by the rotor's turning it is a slow pendulum, `ν² = 3e / 2(R − e)` of the rotor's rate, a quarter of it or so. What it does to
//! the hub is this module's: with the blades spread evenly their pulls on the hub cancel, and with each swung a different way their middle
//! goes round off the shaft, and pulls the hub round with it.
//!
//! Nothing here is told of ground resonance. A hub that is free to sway, on its undercarriage, at the rate `Ω − ν Ω` that the blades' middle
//! goes round it at, sways the blades and is swayed by them, and the two grow on the rotor's own turning until something breaks (R. P. Coleman
//! and A. M. Feingold, NACA Report 1351, 1958). Near that rate a hub of mass `M`, damped by `c`, and `N` blades of inertia `I`, first
//! moment `S` and damper `C` grow as `e^{st}` with
//!
//! `(2s + c/M)(2s + C/I) = N S² ω³ / (4 M I ω_ζ)`, `ω = Ω − ω_ζ`
//!
//! which is M. L. Deutsch's rule ("Ground vibrations of helicopters", J. Aeronaut. Sci. 13, 1946) at `s = 0`: it takes damping of both, and
//! their product tells.
//!
//! The blades are taken as they stand and swing, whole angles and all, in the hub's plane. The spinning leaf that carries the rotor's mass has
//! them straight out already, so what is given is what they do beyond that.

#[cfg(test)]
mod tests;

use core::f64::consts::TAU;

use kn_aero_surface::Wrench;
use kn_math::{DVec3, det};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Radians, RadiansPerSecond, Seconds};

use crate::{Rotor, State};

/// The longest stretch the blades are taken in at once, rad of the rotor's turning.
const PIECE: f64 = 0.06;

/// What a blade swings against on its drag hinge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LagHinge {
    /// Its damper.
    pub damper: NewtonMeterSecondsPerRadian,
    /// Its spring, if it has one (an elastomeric damper is both).
    pub spring: NewtonMetersPerRadian,
    /// How far it swings to its stops.
    pub stop: Radians,
}

/// The blades of a rotor on their drag hinges.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lag {
    /// The hinges.
    pub hinge: LagHinge,
    /// How far each blade is swung ahead of straight out, rad, and how fast, rad/s.
    swings: Vec<[f64; 2]>,
}

/// How the hub turns and is moved over a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swayed {
    /// The first blade's azimuth.
    pub azimuth: Radians,
    /// The rotor's rate.
    pub spin: RadiansPerSecond,
    /// The hub's acceleration, hub axes, m/s².
    pub hub: DVec3,
    /// The air's moment on the rotor about its shaft.
    pub torque: NewtonMeters,
}

/// A blade's own figures: how many there are, its hinge's place, m, its mass, kg, first moment, kg·m, and inertia, kg·m², about the hinge.
struct Rod {
    count: f64,
    hinge: f64,
    mass: f64,
    first: f64,
    inertia: f64,
}

impl Lag {
    /// The blades of `rotor` straight out on `hinge`s.
    #[must_use]
    pub fn new(rotor: &Rotor, hinge: LagHinge) -> Self {
        Self { hinge, swings: (0..rotor.blade.count).map(|_| [0.0; 2]).collect() }
    }

    /// How far blade `index` is swung ahead of straight out.
    #[must_use]
    pub fn angle(&self, index: u32) -> Radians {
        let i = usize::try_from(index).unwrap_or(usize::MAX);
        Radians::new(self.swings.get(i).map_or(0.0, |s| s[0]))
    }

    /// Swings blade `index` `by` further ahead, as a blow would leave it.
    pub fn push(&mut self, index: u32, by: Radians) {
        if let Some(s) = usize::try_from(index).ok().and_then(|i| self.swings.get_mut(i)) {
            s[0] += by.value();
        }
    }

    /// How far the blades' middle stands off the shaft, m: what goes round and shakes the hub.
    #[must_use]
    pub fn off(&self, rotor: &Rotor) -> f64 {
        let rod = Rod::of(rotor);
        let middle = self.swings.iter().zip(spread(rod.count)).fold(DVec3::ZERO, |sum, (s, at)| {
            sum + (out(at) * rod.hinge * rod.mass + out(at + s[0]) * rod.first) / (rod.count * rod.mass)
        });
        middle.length()
    }

    /// Swings the blades of `rotor` over the coming step on a hub that moves as `swayed` says. Returns what they put on it beyond what they
    /// would standing straight out: a force in its plane and a moment about its shaft, the mean over the step. A blade that is broken in `state`
    /// swings as what is left of it.
    pub fn step(&mut self, rotor: &Rotor, state: &State, swayed: &Swayed, step: Seconds) -> Wrench {
        let rod = Rod::of(rotor);
        let spin = swayed.spin.value();
        let pieces = det::max(1.0, (spin.abs() * step.value() / PIECE).ceil());
        let dt = step.value() / pieces;
        let whole = state.inertia(rotor).value() / rod.inertia;
        let blown = swayed.torque.value() / det::max(whole, 1.0e-9);
        let hub = DVec3::new(swayed.hub.x, swayed.hub.y, 0.0);
        let (mut force, mut moment, mut done) = (DVec3::ZERO, 0.0, 0.0);
        while done < pieces - 0.5 {
            let azimuth = swayed.azimuth.value() + spin * dt * (done + 0.5);
            for ((swing, at), index) in self.swings.iter_mut().zip(spread(rod.count)).zip(0_u32..) {
                let left = state.left(index);
                let share = rotor.share(left);
                if share <= 0.0 {
                    continue;
                }
                let stub = rod.broken(rotor.beyond(left));
                let (pull, twist) = stub.swing(&self.hinge, swing, (azimuth + at, spin), (hub, blown * share), dt);
                (force, moment) = (force + pull / pieces, moment + twist / pieces);
            }
            done += 1.0;
        }
        Wrench { force, moment: DVec3::Z * moment }
    }
}

/// The way out at `angle` in the hub's plane.
fn out(angle: f64) -> DVec3 {
    let (sin, cos) = det::sin_cos(angle);
    DVec3::new(cos, sin, 0.0)
}

/// Where each of `count` blades is after the first, rad.
fn spread(count: f64) -> impl Iterator<Item = f64> {
    (0_u32..).map(move |i| TAU * f64::from(i) / count)
}

impl Rod {
    /// A blade of `rotor`, a uniform rod from its hinge out.
    fn of(rotor: &Rotor) -> Self {
        let hinge = rotor.hinge.value();
        let long = rotor.blade.radius.value() - hinge;
        let inertia = rotor.inertia.value();
        Self {
            count: f64::from(rotor.blade.count.max(1)),
            hinge,
            mass: 3.0 * inertia / (long * long),
            first: 1.5 * inertia / long,
            inertia,
        }
    }

    /// It with `kept` of its length beyond the hinge.
    fn broken(&self, kept: f64) -> Self {
        let square = kept * kept;
        Self { mass: self.mass * kept, first: self.first * square, inertia: self.inertia * square * kept, ..*self }
    }

    /// Swings one blade over `dt` at azimuth `at` and rate `spin`, its hub accelerating by `hub` and the air turning it with `blown`; what it
    /// puts on the hub beyond a blade straight out.
    fn swing(
        &self,
        hinge: &LagHinge,
        swing: &mut [f64; 2],
        (at, spin): (f64, f64),
        (hub, blown): (DVec3, f64),
        dt: f64,
    ) -> (DVec3, f64) {
        let [angle, rate] = *swing;
        let across = |v: DVec3| DVec3::Z.cross(v);
        let radial = out(at);
        // The hinge is flung round with the hub.
        let pin = hub - radial * (self.hinge * spin * spin);
        let held = |angle: f64, rate: f64| -hinge.spring.value() * angle - hinge.damper.value() * rate;
        let blade = out(at + angle);
        let free = blown + held(angle, 0.0) - self.first * across(blade).dot(pin);
        let after = (rate + dt * free / self.inertia) / (1.0 + dt * hinge.damper.value() / self.inertia);
        let stop = hinge.stop.value();
        let next = det::clamp(angle + after * dt, -stop, stop);
        let kept = (next - angle) / dt;
        let quickens = (kept - rate) / dt;
        *swing = [next, kept];
        let whole = spin + kept;
        // The pull of the blade as it swings, less that of one straight out.
        let pull = -self.first * (across(blade) * quickens - blade * (whole * whole) + radial * (spin * spin));
        // What its hinge hands the shaft: its pull's arm, less what turns the blade there, less the same of one straight out. The air's moment on
        // it is in both, and the leaf has it already.
        let turns = self.first * across(blade).dot(pin) + self.inertia * quickens;
        let arm = (radial * self.hinge).cross(pull).z;
        (pull, arm - turns + self.first * across(radial).dot(hub))
    }
}
