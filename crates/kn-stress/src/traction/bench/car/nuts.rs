//! A wheel put on with its nuts only run up by hand, driven until it comes off (`kn_couple_damage::WheelNuts`).

use kn_couple_damage::WheelNuts;
use kn_math::DVec3;
use kn_structure::{Bolt, Nut};
use kn_units::{Meters, NewtonMeters, NewtonsPerMeter, Pascals, SquareMeters};

use super::build::Car;

/// The wheel: the front right.
const WHICH: usize = 1;
/// What a hand with a short wrench gives, N·m, where a car's nuts are due 110.
const HAND: f64 = 10.0;
/// How much faster than life they work loose here: 300 times, or the drive would take a quarter of an hour.
const PACE: f64 = 300.0;

/// The front right wheel's nuts.
#[derive(Clone, Copy, Debug)]
pub(super) struct Loose(WheelNuts);

/// What its nuts show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Nuts {
    /// What each clamps with, N.
    pub clamp: f64,
    /// How far they have come back from the wheel, m, and how far it leans, rad.
    pub gap: f64,
    /// The wheel's lean, rad.
    pub lean: f64,
    /// Whether the wheel has come off.
    pub off: bool,
}

impl Loose {
    /// Five M12 × 1.5 nuts (d₂ 11.026 mm, `A_s` 88.1 mm², class 10.9) on a 114.3 mm circle, their studs 0.15 mm clear
    /// of the wheel's holes, 12 mm of thread in each, a dry painted face at 0.15.
    pub fn new(car: &Car) -> Option<Self> {
        let hub = car.corners.get(WHICH)?.hub;
        let bolt = Bolt {
            pitch: Meters::new(1.5e-3),
            pitch_diameter: Meters::new(11.026e-3),
            stress_area: SquareMeters::new(88.1e-6),
            head_radius: Meters::new(8.5e-3),
            thread_friction: 0.12,
            head_friction: 0.12,
            ultimate: Pascals::new(1_040e6),
            shear_factor: 0.5,
        };
        let nut = Nut::tightened(bolt, NewtonMeters::new(HAND), NewtonsPerMeter::new(2.5e8), Meters::new(12e-3));
        Some(Self(WheelNuts::new(hub, (5, nut), Meters::new(0.057_15), 0.15, Meters::new(0.15e-3))))
    }

    /// Works them by the step the car has just taken, the road's pull on the wheel passing through them, and leans it.
    pub fn step(&mut self, car: &mut Car) {
        let Some(corner) = car.corners.get_mut(WHICH) else { return };
        let pull = corner.tyre.force()[0].value() * corner.tyre.size().free.value();
        self.0.step(&mut car.world, NewtonMeters::new(pull), PACE);
        let lean = if self.0.nut.off() { 0.0 } else { self.0.lean().value() };
        corner.tyre.set_lean(DVec3::X * lean);
    }

    pub fn reading(&self) -> Nuts {
        let nut = &self.0.nut;
        Nuts { clamp: nut.preload().value(), gap: nut.gap().value(), lean: self.0.lean().value(), off: nut.off() }
    }
}
