//! The centrifugal clutch a chainsaw, a brushcutter, a kart or a walk-behind mower drives through
//! (`clutch_centrifugal`, `machines-drivetrain.md` §2.4): shoes thrown out against their springs, so the engine idles
//! with the tool stopped and takes it up by itself as it is opened.
//!
//! Each shoe is a mass `m` whose centre of gravity sits at `r_cg` from the crank's axis. At `ω` it is thrown out with
//! `m r_cg ω²` and held back by its spring's pull `F_0`, so what it presses on the drum is `m r_cg ω² − F_0`, nothing
//! below the speed where the two are equal. With `n` shoes of friction `μ` against a drum of radius `r_d` that makes
//! a capacity `τ = n μ r_d (m r_cg ω² − F_0)`, which is the plate clutch's own `N μ F r` with the clamp the shoes
//! make (`plate.rs`). So the clutch is one [`Clutch`] whose clamp is set afresh each step from the speed its input
//! turns at, and everything the plate clutch knows of slip, lock-up and heat holds here unchanged.
//!
//! Slipping, it makes heat where the drum is small and the air is what cools it: past 250 °C the lining fades, as the
//! slip clutch's does, and half of what it loses hot it never gets back. Riding a saw's clutch in a cut, or a kart's
//! off the line, is how one is burnt out.

use kn_units::{
    Joules, JoulesPerKelvin, Kelvin, Kilograms, Meters, NewtonMeters, Newtons, RadiansPerSecond, WattsPerKelvin,
};

use super::plate::{Clutch, ClutchSpec};
use crate::line::{Driveline, Motion, Part, Plan, Shaft, Solved};

/// Where the lining starts to fade and where it has faded all it will, °C, and what is left of its grip there.
const FADES: (f64, f64) = (250.0, 400.0);
const FADED: f64 = 0.4;

/// A centrifugal clutch's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CentrifugalSpec {
    /// Its shoes.
    pub shoes: f64,
    /// One shoe's mass.
    pub mass: Kilograms,
    /// Where one shoe's centre of gravity sits from the axis.
    pub centre: Meters,
    /// The drum's radius.
    pub drum: Meters,
    /// What one spring pulls a shoe back with.
    pub spring: Newtons,
    /// The lining's friction on the drum while it slips; it holds a little better stuck.
    pub friction: f64,
    /// What its drum and shoes take a kelvin.
    pub capacity: JoulesPerKelvin,
    /// What they give the air a kelvin.
    pub cooling: WattsPerKelvin,
}

impl CentrifugalSpec {
    /// A 50 cm³ chainsaw's clutch: three shoes of 27 g at 22 mm in a 54 mm drum, their springs set to take it up at
    /// about 3,800 rev/min, which is above the engine's idle and below where it makes its power.
    pub const CHAINSAW: Self = Self {
        shoes: 3.0,
        mass: Kilograms::new(0.027),
        centre: Meters::new(0.022),
        drum: Meters::new(0.027),
        spring: Newtons::new(94.0),
        friction: 0.40,
        capacity: JoulesPerKelvin::new(140.0),
        cooling: WattsPerKelvin::new(2.6),
    };

    /// The speed its shoes first touch the drum at: where `m r_cg ω² = F_0`.
    #[must_use]
    pub fn engages(&self) -> RadiansPerSecond {
        let throw = self.mass.value() * self.centre.value();
        RadiansPerSecond::new(if throw > 0.0 { libm::sqrt(self.spring.value() / throw) } else { 0.0 })
    }

    /// What its shoes press on the drum at `omega`, N: nothing until they touch it.
    #[must_use]
    pub fn press(&self, omega: RadiansPerSecond) -> Newtons {
        let w = omega.value();
        Newtons::new((self.mass.value() * self.centre.value() * w * w - self.spring.value()).max(0.0))
    }

    /// The torque it can carry at `omega`, cold.
    #[must_use]
    pub fn carries(&self, omega: RadiansPerSecond) -> NewtonMeters {
        NewtonMeters::new(self.shoes * self.friction * self.drum.value() * self.press(omega).value())
    }
}

/// A centrifugal clutch: its shoes' grip grows with the square of the speed its input turns at.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Centrifugal {
    spec: CentrifugalSpec,
    clutch: Clutch,
    input: Shaft,
    air: Kelvin,
    celsius: f64,
    /// The hottest it has been, °C: a lining once burnt stays so.
    worst: f64,
    heat: f64,
}

impl Centrifugal {
    /// A centrifugal clutch from `input` to `output`, at the air's temperature.
    pub fn new(line: &mut Driveline, (input, output): (Shaft, Shaft), spec: CentrifugalSpec, air: Kelvin) -> Self {
        let plates = ClutchSpec {
            faces: spec.shoes,
            outer: spec.drum,
            inner: spec.drum,
            friction: super::friction::Stribeck::organic(1.12 * spec.friction, spec.friction),
            runaway: kn_units::KilogramMetersSquared::new(0.0),
        };
        let clutch = Clutch::new(line, input, Some(output), plates);
        let celsius = air.to_celsius();
        Self { spec, clutch, input, air, celsius, worst: celsius, heat: 0.0 }
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &CentrifugalSpec {
        &self.spec
    }

    /// The torque it holds now.
    #[must_use]
    pub fn holds(&self) -> NewtonMeters {
        self.clutch.capacity()
    }

    /// Whether it slipped over the last step.
    #[must_use]
    pub const fn slipping(&self) -> bool {
        !self.clutch.sticking()
    }

    /// Its lining's temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::from_celsius(self.celsius).unwrap_or(self.air)
    }

    /// The share of its lining's grip left for good: 1 until it has been past its fade.
    #[must_use]
    pub fn left(&self) -> f64 {
        0.5 * (1.0 + faded(self.worst))
    }

    /// The heat it has made.
    #[must_use]
    pub const fn heat_made(&self) -> Joules {
        self.clutch.slip_energy()
    }

    /// Its shoes' clutch.
    #[must_use]
    pub const fn plates(&self) -> &Clutch {
        &self.clutch
    }
}

/// A lining's share of its grip at `celsius`.
fn faded(celsius: f64) -> f64 {
    let (from, to) = FADES;
    1.0 - (1.0 - FADED) * ((celsius - from) / (to - from)).clamp(0.0, 1.0)
}

impl Part for Centrifugal {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let omega = RadiansPerSecond::new(motion.rate(self.input).abs());
        self.clutch.set_clamp(self.spec.press(omega));
        self.clutch.set_grip(faded(self.celsius).min(self.left()));
        self.clutch.prepare(motion, plan);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.clutch.settle(motion, solved);
        let made = self.clutch.slip_energy().value();
        let gained = made - self.heat;
        self.heat = made;
        let (c, g) = (self.spec.capacity.value().max(1e-9), self.spec.cooling.value());
        let (h, air) = (motion.step(), self.air.to_celsius());
        self.celsius = air + (self.celsius + gained / c - air) * libm::exp(-g * h / c);
        self.worst = self.worst.max(self.celsius);
    }

    fn heat(&self) -> f64 {
        self.clutch.heat()
    }
}

#[cfg(test)]
mod tests;
