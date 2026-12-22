//! The car's foot brake: a pedal, the vacuum booster on its engine's manifold, a master cylinder and the four brakes on its line.

use kn_couple_machines::{Booster, BoosterSpec};
use kn_units::{Meters, Newtons, Pascals, Seconds};

/// The pedal's lever.
const LEVER: f64 = 4.0;
/// The master cylinder's area, m² (23.8 mm), and what the calipers, hoses and pads take up before they press, m³, and for each pascal
/// after, m³ (8 cm³ at 100 bar).
const MASTER: f64 = 4.45e-4;
const SLACK: f64 = 1.0e-6;
const GIVES: f64 = 8.0e-13;
/// What its four brakes hold it back with, N at the road for each pascal in the line: two 57 mm pistons in front and two of 36 mm
/// behind, pads at 0.38, 115 mm out on wheels of 0.31 m.
const PADS: f64 = 2.0e-3;

/// How its foot brake stands.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BrakeReading {
    /// The foot on the pedal, N, and what the air adds at the master cylinder, N.
    pub foot: f64,
    /// The air's share.
    pub air: f64,
    /// The line's pressure, Pa.
    pub line: f64,
    /// How far under the air outside its booster's front is, Pa.
    pub vacuum: f64,
    /// What the brakes hold the car back with, N.
    pub holds: f64,
}

/// The foot brake.
pub(super) struct Brakes {
    booster: Booster,
    foot: f64,
    moved: f64,
    reading: BrakeReading,
}

impl Brakes {
    pub(super) fn new() -> Self {
        let booster = Booster::new(BoosterSpec::single(10.0), Pascals::new(super::OUTSIDE));
        Self { booster, foot: 0.0, moved: 0.0, reading: BrakeReading::default() }
    }

    /// The driver's foot on the pedal, N.
    pub(super) const fn press(&mut self, foot: f64) {
        self.foot = foot;
    }

    pub(super) const fn reading(&self) -> BrakeReading {
        self.reading
    }

    /// A step with `manifold` Pa at the booster's hose; what the brakes hold the car back with, N.
    pub(super) fn step(&mut self, manifold: f64, dt: f64) -> f64 {
        let air = (Pascals::new(manifold), Pascals::new(super::OUTSIDE));
        let rod = Newtons::new(LEVER * self.foot);
        let push = self.booster.step(rod, air, Meters::new(self.moved), Seconds::new(dt));
        let line = push.total.value() / MASTER;
        let goes = if line > 0.0 { (SLACK + GIVES * line) / MASTER } else { 0.0 };
        // The fluid takes some tens of milliseconds through its pipes.
        self.moved += (goes - self.moved) * dt / (0.03 + dt);
        let presses = ((MASTER * self.moved - SLACK) / GIVES).max(0.0);
        let [front, _] = self.booster.pressures();
        let vacuum = super::OUTSIDE - front.value();
        self.reading =
            BrakeReading { foot: self.foot, air: push.air.value(), line: presses, vacuum, holds: PADS * presses };
        self.reading.holds
    }
}
