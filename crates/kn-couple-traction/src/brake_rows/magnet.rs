//! A trailer's electric drum brake (`docs/catalogue/towing.md`, `brake_controller_electric`): a coil on the end of a lever, which pulls itself onto the drum's flat
//! face and is dragged round with it, and whose lever so spreads the shoes.
//!
//! - **It pulls** by the square of its flux, `B² A / 2 μ₀`, and its flux follows its ampere-turns until its core is full (Fröhlich's curve): [`Magnet::pull`]. A
//!   thesis at Delft that built such a brake's control measured 500 N of a car's braking at 1 A and 4,000 at 5 A ("Electric drum brake control unit", its figure 5.6),
//!   which that curve gives where 4.2 A half fill it, and has the coil at 3 Ω.
//! - **It is dragged, and does not press.** All it gives the shoes is its friction on the drum's face, so a wheel that stands still is not braked: a trailer on a hill
//!   rolls a hand's breadth before its brakes hold it, and a face that is wet or greased brakes as badly as wet linings. What it gives grows as the wheel
//!   carries it through the lever's slack ([`Magnet::turn`]).
//! - **Its controller** in the tow car feels how hard the car slows by a weight on a spring and gives the magnets a share of the battery's voltage by it
//!   ([`Controller`]). The weight hangs by the car, so nose down it feels a stop that is not there, and nose up it feels less than there is.
//!
//! The magnets are resistors to the car's battery ([`MagnetSpec::warm`]), 3 A each, on a thin wire that may be 10 m long: what that wire loses of the voltage, the brakes lose of their hold and more.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{
    Amps, Kelvin, Meters, MetersPerSecondSquared, NewtonMeters, Newtons, Ohms, Radians, Seconds, SquareMeters,
};

use super::shoes::Shoes;

const MU_0: f64 = 4e-7 * PI;
/// Where its core's steel is full, T; copper's rise of resistance, 1/K, from 20 °C.
const FULL: f64 = 1.9;
const RISES: f64 = 0.003_93;
const AT: f64 = 293.15;
const G: f64 = 9.806_65;

/// A brake's magnet and its lever.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MagnetSpec {
    /// Its poles' faces, all of them.
    pub face: SquareMeters,
    /// The current at which its core is half full.
    pub half: Amps,
    /// Its coil at 20 °C.
    pub cold: Ohms,
    /// Where it rubs on the drum, from the wheel's middle.
    pub at: Meters,
    /// How much harder its lever pushes the shoes than it is dragged itself.
    pub lever: f64,
    /// How far it is carried before the shoes touch, and how far more to press them with a kilonewton of its own drag.
    pub slack: Meters,
    /// See `slack`.
    pub gives: Meters,
}

impl MagnetSpec {
    /// A 12 inch brake's, for a 3.2 t axle: 3.2 Ω, so 3.75 A at 12 V (its makers' figure for one is 3 A). Its face, lever and slack are estimates that brake
    /// that axle at half its weight on 12 V, as a trailer's must.
    #[must_use]
    pub const fn twelve_inch() -> Self {
        Self {
            face: SquareMeters::new(2.6e-3),
            half: Amps::new(4.2),
            cold: Ohms::new(3.2),
            at: Meters::new(0.107),
            lever: 7.5,
            slack: Meters::new(5e-3),
            gives: Meters::new(12e-3),
        }
    }

    /// Its coil's resistance as warm as `coil`.
    #[must_use]
    pub fn warm(&self, coil: Kelvin) -> Ohms {
        Ohms::new(self.cold.value() * (1.0 + RISES * (coil.value() - AT)))
    }

    /// How hard it pulls itself onto the drum at `current`.
    #[must_use]
    pub fn pull(&self, current: Amps) -> Newtons {
        let i = current.value().abs();
        let b = FULL * i / (i + self.half.value());
        Newtons::new(b * b * self.face.value() / (2.0 * MU_0))
    }
}

/// A brake's magnet as the drum has carried it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Magnet {
    spec: MagnetSpec,
    /// How far it has been carried from its rest, m, forward positive.
    carried: f64,
    /// What drags it, N, the same way.
    dragged: f64,
}

impl Magnet {
    /// One at its rest.
    #[must_use]
    pub const fn new(spec: MagnetSpec) -> Self {
        Self { spec, carried: 0.0, dragged: 0.0 }
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &MagnetSpec {
        &self.spec
    }

    /// The wheel turns by `rolls` while its coil takes `current`, the drum's face as rough as `mu`: it goes with the drum until its lever holds it back harder than it holds on,
    /// and then slips.
    pub fn turn(&mut self, rolls: Radians, current: Amps, mu: f64) {
        let most = mu.max(0.0) * self.spec.pull(current).value();
        let stiff = 1e3 / self.spec.gives.value();
        let reach = self.spec.slack.value() + most / stiff;
        self.carried = det::clamp(self.carried + rolls.value() * self.spec.at.value(), -reach, reach);
        if most <= 0.0 {
            // Let go, its shoes' springs take it back.
            self.carried = 0.0;
        }
        let pressed = det::max(self.carried.abs() - self.spec.slack.value(), 0.0);
        self.dragged = (pressed * stiff).copysign(self.carried);
    }

    /// How far it has been carried, forward positive.
    #[must_use]
    pub const fn carried(&self) -> Meters {
        Meters::new(self.carried)
    }

    /// What its lever pushes the shoes' toes with.
    #[must_use]
    pub fn push(&self) -> Newtons {
        Newtons::new(self.dragged.abs() * self.spec.lever)
    }

    /// What the brake holds its wheel with: its shoes' torque, their linings as rough as `mu`, and its own drag.
    #[must_use]
    pub fn torque(&self, shoes: &Shoes, mu: f64) -> NewtonMeters {
        shoes.torque(self.push(), mu, self.carried < 0.0) + NewtonMeters::new(self.dragged.abs() * self.spec.at.value())
    }
}

/// A brake controller under a tow car's dashboard: a weight on a spring, and the driver's gain.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Controller {
    /// The share of the battery's voltage it gives at 1 g.
    pub gain: f64,
    /// The share it starts at as soon as the brake lamps are lit.
    pub least: f64,
    /// How fast its weight follows.
    pub follows: Seconds,
    felt: f64,
}

impl Controller {
    /// One set up for a trailer whose brakes at full voltage slow it by `most` g.
    #[must_use]
    pub fn matched(most: f64) -> Self {
        Self { gain: 1.0 / det::max(most, 0.05), least: 0.1, follows: Seconds::new(0.08), felt: 0.0 }
    }

    /// The share of the battery's voltage to give, the brake lamps `lit` or the driver's hand on its `lever` (0 to 1), its car speeding up along itself by `along` and its nose
    /// `up` by so much.
    pub fn duty(&mut self, (lit, lever): (bool, f64), along: MetersPerSecondSquared, up: Radians, dt: Seconds) -> f64 {
        let slows = -along.value() / G - det::sin(up.value());
        self.felt += (slows - self.felt) * det::min(dt.value() / self.follows.value(), 1.0);
        let by = if lit { det::max(self.felt * self.gain, self.least) } else { 0.0 };
        det::clamp(det::max(by, lever), 0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brake_rows::Stands;

    /// 4,000 N at 5 A for 500 at 1 A (Delft's car); 12 V on a 12 inch brake holds a 3.2 t axle's wheel of 0.36 m at half its weight and more.
    #[test]
    fn it_pulls_as_measured_and_brakes_half_a_g() {
        let spec = MagnetSpec::twelve_inch();
        let pull = |i: f64| spec.pull(Amps::new(i)).value();
        assert!((pull(5.0) / pull(1.0) / 8.0 - 1.0).abs() < 0.02, "{}", pull(5.0) / pull(1.0));
        let shoes = Shoes::car(Meters::new(0.305), Stands::Linked);
        let brakes = |volts: f64| {
            let mut magnet = Magnet::new(spec);
            magnet.turn(Radians::new(1.0), Amps::new(volts / spec.cold.value()), 0.4);
            magnet.torque(&shoes, 0.4).value()
        };
        let g = brakes(12.0) / 0.36 / (1_600.0 * G);
        assert!((0.4..0.6).contains(&g), "{g}");
        // A tenth of the voltage lost on the way is more than a tenth of the brake.
        assert!(brakes(10.8) < 0.9 * brakes(12.0));
    }

    /// Standing still it brakes nothing; it takes hold as the wheel carries it 5 mm and more, which is some 2 cm and more of rolling.
    #[test]
    fn it_holds_nothing_until_the_wheel_turns() {
        let spec = MagnetSpec::twelve_inch();
        let shoes = Shoes::car(Meters::new(0.305), Stands::Linked);
        let mut magnet = Magnet::new(spec);
        let full = Amps::new(3.75);
        magnet.turn(Radians::new(0.0), full, 0.4);
        assert!(magnet.torque(&shoes, 0.4).value() <= 0.0);
        let mut rolled = 0.0;
        while magnet.torque(&shoes, 0.4).value() < 1_500.0 {
            magnet.turn(Radians::new(-1e-3), full, 0.4);
            rolled += 1e-3 * 0.36;
        }
        assert!((0.02..0.04).contains(&rolled), "{rolled}");
        magnet.turn(Radians::new(0.0), Amps::new(0.0), 0.4);
        assert!(magnet.push().value() <= 0.0);
    }

    /// At half a g on the flat it gives what half a g asks; on a hill of 10 % down it gives a fifth more, and up a fifth less.
    #[test]
    fn its_weight_takes_a_hill_for_a_stop() {
        let of = |up: f64| {
            let mut box_ = Controller::matched(1.0);
            (0..200)
                .map(|_| {
                    box_.duty((true, 0.0), MetersPerSecondSquared::new(-0.5 * G), Radians::new(up), Seconds::new(0.01))
                })
                .last()
                .unwrap()
        };
        assert!((of(0.0) - 0.5).abs() < 1e-3 && (of(-0.1) - 0.6).abs() < 2e-3 && (of(0.1) - 0.4).abs() < 2e-3);
        let mut off = Controller::matched(1.0);
        assert!(off.duty((false, 0.0), MetersPerSecondSquared::new(-5.0), Radians::new(0.0), Seconds::new(0.1)) <= 0.0);
        assert!(
            (off.duty((false, 1.0), MetersPerSecondSquared::new(0.0), Radians::new(0.0), Seconds::new(0.1)) - 1.0)
                .abs()
                < 1e-9
        );
    }
}
