//! The slewing ring a crane's or a digger's house turns on, and what wears in it (`docs/PLAN.md`'s "slewing rings
//! and drums are real geared joints with bearing ratings"; `damage-wear-wear-faults.md` §2.5).
//!
//! A slewing ring is one big bearing: a toothed ring bolted to the carrier, another to the house, and balls or
//! rollers between them that carry the load, the overturning moment the boom makes, and the slewing torque. Three
//! things wear in it, and a fitter checks all three.
//!
//! - **The tilting play.** The raceways spread under the moment they carry, so the house rocks on the ring. A dial
//!   gauge at the rim reads it: a new ring of this size stands at a few tenths of a millimetre, and the maker
//!   condemns it at its own limit, 1.5 mm for a 1.2 m ring. That play shows far away: the boom's head wanders by
//!   `play × reach / diameter`, so 1.5 mm on a 1.2 m ring is 25 mm at 20 m.
//! - **The teeth.** The pinion wears its lash into the ring's teeth. A worn ring stands still when the lever is
//!   reversed until the lash is taken up, and then starts with a knock.
//! - **The bolts.** Once the ring tilts past its limit it works under the load every slew, and the bolts take that
//!   as a prying range. They break one at a time, and the ring is condemned well before many are gone.
//!
//! The wear itself is an estimate of the class, in Archard's shape: the play and the lash grow with the share of its
//! rated moment it carries and the angle it is turned through, so a crane that works near its chart wears its ring
//! in a few thousand hours and one that lifts little hardly wears it at all.

use kn_units::{Meters, NewtonMeters, Radians};

/// How far the play and the lash grow for every radian turned at the ring's full rated moment, m.
const WEARS: (f64, f64) = (2.2e-8, 5.0e-8);
/// The power the wear goes with the share of the rated moment: a lightly loaded ring hardly wears.
const LOADED: f64 = 2.0;
/// How many slews over the condemning play break one bolt (an estimate: the ring works and the bolts fatigue).
const BREAKS: f64 = 4.0e3;

/// A slewing ring's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlewSpec {
    /// The raceway's diameter.
    pub raceway: Meters,
    /// The pitch diameter of its teeth.
    pub teeth: Meters,
    /// The overturning moment it is rated for.
    pub rated: NewtonMeters,
    /// The tilting play a new one stands at, and the play its maker condemns it at.
    pub play: Meters,
    /// See above.
    pub condemn: Meters,
    /// Its bolts.
    pub bolts: u32,
}

impl SlewSpec {
    /// A 50 t mobile crane's ring: 1.2 m across its raceway, rated for 1.6 MN·m, new at 0.3 mm of play and
    /// condemned at 1.5, on 36 bolts.
    pub const CRANE: Self = Self {
        raceway: Meters::new(1.20),
        teeth: Meters::new(1.32),
        rated: NewtonMeters::new(1.6e6),
        play: Meters::new(0.3e-3),
        condemn: Meters::new(1.5e-3),
        bolts: 36,
    };
}

/// What a slewing ring is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Slewed {
    /// What a dial gauge at the rim reads, mm.
    pub play: f64,
    /// The lash in its teeth, mm at the pitch circle, and the angle that is, degrees.
    pub lash: f64,
    /// See above.
    pub slack: f64,
    /// How many bolts have broken.
    pub broken: u32,
    /// Whether the play is past what its maker condemns it at.
    pub condemned: bool,
    /// How far it has been slewed, turns.
    pub turns: f64,
}

/// A slewing ring.
#[derive(Clone, Debug)]
pub struct SlewRing {
    spec: SlewSpec,
    play: f64,
    lash: f64,
    turned: f64,
    worked: f64,
    broken: u32,
    reading: Slewed,
}

impl SlewRing {
    /// A new ring of `spec`.
    #[must_use]
    pub fn new(spec: SlewSpec) -> Self {
        let mut out = Self {
            spec,
            play: spec.play.value(),
            lash: 0.0,
            turned: 0.0,
            worked: 0.0,
            broken: 0,
            reading: Slewed::default(),
        };
        out.observe();
        out
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &SlewSpec {
        &self.spec
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> Slewed {
        self.reading
    }

    /// Wears it as `turns` turns at `moment` would, for setting a used machine up. The work goes on in spans of fifty
    /// turns, so that the bolts only count the turns made after the play passed its limit.
    pub fn worn(&mut self, turns: f64, moment: NewtonMeters) {
        let mut left = turns.max(0.0);
        while left > 0.0 {
            let span = left.min(50.0);
            self.turn(moment, Radians::new(span * core::f64::consts::TAU));
            left -= span;
        }
    }

    /// Turns it `by` under an overturning `moment`, and wears it.
    pub fn turn(&mut self, moment: NewtonMeters, by: Radians) {
        let share = (moment.value().abs() / self.spec.rated.value().max(1.0)).min(2.0);
        let hard = kn_math::det::pow(share, LOADED);
        let angle = by.value().abs();
        self.play += WEARS.0 * hard * angle;
        self.lash += WEARS.1 * hard * angle;
        self.turned += angle;
        if self.play > self.spec.condemn.value() {
            self.worked += angle / core::f64::consts::TAU;
            while self.worked > BREAKS && self.broken < self.spec.bolts {
                self.worked -= BREAKS;
                self.broken += 1;
            }
        }
        self.observe();
    }

    /// How far the head of a boom reaching `reach` wanders as the house rocks on the ring, m.
    #[must_use]
    pub fn wanders(&self, reach: Meters) -> Meters {
        Meters::new(self.play * reach.value().abs() / self.spec.raceway.value().max(1e-6))
    }

    /// The lash in its teeth as an angle, rad: the house stands still through this when the lever is reversed.
    #[must_use]
    pub fn slack(&self) -> Radians {
        Radians::new(2.0 * self.lash / self.spec.teeth.value().max(1e-6))
    }

    /// Whether its maker would condemn it: the play past its limit, or a bolt gone.
    #[must_use]
    pub fn condemned(&self) -> bool {
        self.play > self.spec.condemn.value() || self.broken > 0
    }

    fn observe(&mut self) {
        self.reading = Slewed {
            play: 1e3 * self.play,
            lash: 1e3 * self.lash,
            slack: self.slack().value().to_degrees(),
            broken: self.broken,
            condemned: self.condemned(),
            turns: self.turned / core::f64::consts::TAU,
        };
    }
}

#[cfg(test)]
mod tests;
