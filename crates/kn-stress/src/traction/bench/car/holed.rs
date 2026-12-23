//! A gash in the left front tyre at speed, and the driver goes on: on a plain tyre, or on one that runs flat ([`kn_tyre::gas::runflat`]).
//!
//! A plain one comes down on its rim, works its bead off, and heats until it comes apart. A run-flat one's inserts carry it on, as warm as they get, for the time that leaves them.

use kn_couple_traction::Life;
use kn_units::{Kelvin, SquareMeters};

use super::build::Car;

/// The tyre: the left front.
const WHICH: usize = 0;
/// The gash, 100 mm².
const GASH: SquareMeters = SquareMeters::new(100e-6);
/// How long after the test begins it is cut, s, and how long its driver goes on, s.
const CUT: f64 = 2.0;
const DRIVES: f64 = 240.0;

/// What the holed tyre shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flat {
    /// Its gauge pressure, Pa.
    pub gauge: f64,
    /// Its carcass, °C.
    pub carcass: f64,
    /// How much longer its inserts last as they are now, s.
    pub lasts: Option<f64>,
    /// Whether its rim is down on its sidewalls, or its bead has come off.
    pub down: bool,
    /// Whether it has come apart.
    pub burst: bool,
}

/// The tyre as it is driven on.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Holed {
    cut: bool,
    /// The share its inserts had used of their life a while ago, and when, s; and what they use a second.
    was: [f64; 2],
    rate: f64,
    pub done: Flat,
}

impl Holed {
    /// Its tyres filled, each with its own air and heat.
    pub fn new(car: &mut Car) -> Self {
        for c in &mut car.corners {
            let size = *c.tyre.size();
            c.tyre.live(Life::new(&size, size.placard, Kelvin::STANDARD_AMBIENT));
        }
        Self::default()
    }

    /// Whether its driver still goes on, `time` into the test.
    pub fn goes(&self, time: f64) -> bool {
        !self.done.burst && time < DRIVES
    }

    /// Cuts it when its time comes, and reads it.
    pub fn step(&mut self, car: &mut Car, time: f64) {
        let Some(tyre) = car.corners.get_mut(WHICH).map(|c| &mut c.tyre) else { return };
        if time >= CUT && !self.cut {
            self.cut = true;
            if let Some(life) = tyre.life_mut() {
                life.puncture(GASH);
            }
        }
        let gauge = tyre.pressure();
        let spring = tyre.size().spring;
        let down = spring.bottomed(spring.deflection(tyre.load(), gauge));
        let Some(life) = tyre.life() else { return };
        let spent = life.spent();
        let [before, when] = self.was;
        if time - when >= 1.0 {
            (self.rate, self.was) = ((spent - before) / (time - when), [spent, time]);
        }
        self.done = Flat {
            gauge: gauge.value(),
            carcass: life.temperatures().carcass.to_celsius(),
            lasts: (self.rate > 0.0).then(|| (1.0 - spent) / self.rate),
            down: down || life.unseated(),
            burst: life.has_burst(),
        };
    }
}
