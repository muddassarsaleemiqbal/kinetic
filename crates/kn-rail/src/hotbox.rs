//! An axle box's bearing that runs hot (`rail.md` §4.5): what a sound one drags and how warm it runs, what a failing one does, and how a seized
//! one burns its axle off.
//!
//! **Sound.** A pair of tapered rows under 153 kN of a loaded wagon drags hardly more than under an empty one: its seals and its grease take most of it. It
//! warms until the air streaming past carries that off.
//!
//! **Failing.** Once its cage has broken or its rollers have spalled ([`Bearing::hurt`]) it drags some six times as much, and more the further it rolls, as what comes off it
//! goes round with it. It climbs for half an hour or two and nothing shows but its warmth.
//!
//! **Seized.** Past 180 °C in its core the grease is gone and its rollers stop. The inner rings then stand and the journal turns in them, steel on steel under fifteen
//! tonnes: 150 kW go into forty kilograms of axle end. In a minute or two it glows and bends off, and the bogie comes down.

use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals, RadiansPerSecond, Seconds};
use serde::{Deserialize, Serialize};

/// What a sound one's seals and grease drag, N m, and what each newton on it adds, m: from the power four of them took on a test rig at 280 to 560
/// rpm under 26 and 153 kN each (the University of Texas Rio Grande Valley's fuel-efficiency tests of wagon bearings, core.ac.uk/download/427482992).
const DRAGS: [f64; 2] = [6.6, 1.7e-5];
/// What it gives off for each kelvin over the air, W/K, standing and for each (m/s)^0.6 of wind: the same tests' warmth, 9.6 to 11.0 W/K in 6 m/s of air. How much of it the wind carries is
/// chosen by what the wayside detectors before East Palestine read of a sound one.
const SHEDS: [f64; 2] = [4.5, 1.9];
/// The heat its cup and its adapter hold, and its rollers, its inner rings and the journal, J/K: 26 kg and 57 kg of steel (estimates from the journal's own size).
const HOLDS: [f64; 2] = [26.0 * 465.0, 57.0 * 520.0];
/// What passes between them through the rollers, W/K (an estimate: its core some 8 K warmer than its cup, sound).
const PASSES: f64 = 50.0;
/// How many times as much one drags that has just broken up, and how much more with each turn: fitted to the last two readings before East Palestine.
const HURT: [f64; 2] = [6.5, 4e-4];
/// How hot its core is when it seizes, K, and the friction of its rings on the journal then: the grease's end, and dry steel's.
const SEIZES: f64 = 453.15;
const RUBS: f64 = 0.3;

/// An axle's end in its bearing.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Journal {
    /// Its diameter.
    pub across: Meters,
    /// How far out from the wheel's hub the bearing carries it.
    pub out: Meters,
    /// The axle steel's yield strength.
    pub strength: Pascals,
}

impl Journal {
    /// A loaded American hopper's: 6½ by 12 in (AAR Class F), its load some 160 mm out from the hub (an estimate from its length), of Grade F steel, 345 MPa.
    pub const CLASS_F: Self =
        Self { across: Meters::new(0.157), out: Meters::new(0.16), strength: Pascals::new(345e6) };

    /// The stress `load` bends it with at the hub.
    #[must_use]
    pub fn stress(&self, load: Newtons) -> Pascals {
        let d = self.across.value();
        Pascals::new(32.0 * load.value().abs() * self.out.value() / (core::f64::consts::PI * d * d * d))
    }
}

/// How a bearing is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum State {
    /// Sound.
    #[default]
    Sound,
    /// Broken up inside and running on.
    Failing,
    /// Its rollers have stopped and its journal turns in it.
    Seized,
    /// Its journal has burnt off.
    Burnt,
}

/// The bearing.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Bearing {
    /// The journal in it.
    pub journal: Journal,
    state: State,
    /// How many turns it has made since it broke up.
    turned: f64,
    /// Its cup's temperature, which a detector by the track sees, and its core's, K.
    warm: [f64; 2],
}

impl Bearing {
    /// A sound one as warm as `air`.
    #[must_use]
    pub const fn new(journal: Journal, air: Kelvin) -> Self {
        Self { journal, state: State::Sound, turned: 0.0, warm: [air.value(); 2] }
    }

    /// Breaks its cage.
    pub fn hurt(&mut self) {
        if self.state == State::Sound {
            self.state = State::Failing;
        }
    }

    /// How it is.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// Its cup's temperature and its journal's.
    #[must_use]
    pub fn temperatures(&self) -> [Kelvin; 2] {
        self.warm.map(|t| Kelvin::new(t).unwrap_or(Kelvin::STANDARD_AMBIENT))
    }

    /// What it drags its axle with under `load`.
    #[must_use]
    pub fn drag(&self, load: Newtons) -> NewtonMeters {
        let load = load.value().max(0.0);
        let [seals, each] = DRAGS;
        let [first, more] = HURT;
        let rolls = seals + each * load;
        NewtonMeters::new(match self.state {
            State::Sound => rolls,
            State::Failing => rolls * (first + more * self.turned),
            State::Seized => RUBS * load * 0.5 * self.journal.across.value(),
            State::Burnt => 0.0,
        })
    }

    /// Runs it for `dt` under `load`, its axle turning at `spin` and the train going at `speed` through `air`. Hot steel `keeps` so much of its strength. What it
    /// dragged the axle with.
    pub fn step(
        &mut self,
        (load, spin): (Newtons, RadiansPerSecond),
        (air, speed): (Kelvin, MetersPerSecond),
        keeps: impl Fn(Kelvin) -> f64,
        dt: Seconds,
    ) -> NewtonMeters {
        let drag = self.drag(load);
        let turns = spin.value().abs() * dt.value().max(0.0);
        let heat = drag.value() * turns;
        let [still, wind] = SHEDS;
        let sheds = still + wind * libm::pow(speed.value().abs(), 0.6);
        let ([of_cup, of_core], [cup, core]) = (HOLDS, self.warm);
        // Each node to where the other and the air draw it, over the step.
        let toward = |now: f64, to: f64, by: f64| to + (now - to) * libm::exp(-by * dt.value().max(0.0));
        let drawn = (PASSES * core + sheds * air.value()) / (PASSES + sheds);
        self.warm =
            [toward(cup, drawn, (PASSES + sheds) / of_cup), toward(core, cup, PASSES / of_core) + heat / of_core];
        if self.state == State::Failing {
            self.turned += turns / core::f64::consts::TAU;
            if self.warm[1] > SEIZES {
                self.state = State::Seized;
            }
        }
        let [_, journal] = self.temperatures();
        if self.state == State::Seized
            && self.journal.stress(load).value() > self.journal.strength.value() * keeps(journal)
        {
            self.state = State::Burnt;
        }
        drag
    }
}

#[cfg(test)]
mod tests;
