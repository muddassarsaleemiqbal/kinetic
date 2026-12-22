//! A vacuum brake booster (`docs/catalogue/wheels-brakes.md`, `brake_booster`): a diaphragm in a can whose front the engine
//! sucks empty through a check valve, and whose rear the pedal lets the open air into, so that the air helps the foot.
//!
//! - **Its valve** follows the foot: the reaction disc shares the push on the master cylinder between the rod and the diaphragm,
//!   so the air is let in until what the rod carries is one part in `ratio`. Past the difference there is to be had (its
//!   runout) every newton more is the foot's own.
//! - **Its air** is weighed, not counted in strokes: the front holds what the check valve has not yet let out, and each time the pedal
//!   comes up the air behind the diaphragm goes to the front. With the engine off two or three pushes use it up, and the pedal goes
//!   hard; at full throttle, or behind a turbocharger that blows, the manifold gives nothing.
//!
//! The chambers keep the bonnet's temperature (isothermal; the strokes are a few hundredths of a second, but the can is thin and
//! what counts is what is left between them).

use core::f64::consts::PI;

use kn_engine::gas::{GAMMA_AIR, R, orifice};
use kn_math::det;
use kn_units::{CubicMeters, KilogramsPerSecond, Meters, Newtons, Pascals, Seconds, SquareMeters};

/// The bonnet's temperature, K.
const WARM: f64 = 330.0;
/// What the check valve needs to open, Pa.
const CRACKS: f64 = 2e3;
/// The share of its can's area a diaphragm pushes with, its rim being held.
const WORKS: f64 = 0.85;

/// A booster's sizes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BoosterSpec {
    /// Its diaphragm's area, both of a tandem's together.
    pub area: SquareMeters,
    /// How many times the rod's push the master cylinder gets, as long as it has air to help.
    pub ratio: f64,
    /// The push the rod needs before its valve opens, N.
    pub spring: Newtons,
    /// Its longest stroke.
    pub stroke: Meters,
    /// The room in front of it at rest, hose and all.
    pub front: CubicMeters,
    /// The room behind it at rest.
    pub rear: CubicMeters,
    /// The openings of its check valve and hose, of its air valve, and between its chambers when the pedal is up.
    pub openings: [SquareMeters; 3],
    /// What leaks into its front past its seals.
    pub leak: SquareMeters,
}

impl BoosterSpec {
    /// A single diaphragm of `inches`, five to one: a family car's is ten (estimates of usual practice: a 30 mm stroke, a hose of 8 mm,
    /// an air valve that opens some 12 mm round).
    #[must_use]
    pub fn single(inches: f64) -> Self {
        let bore = 0.025_4 * inches;
        let area = WORKS * 0.25 * PI * bore * bore;
        let hole = |mm: f64| SquareMeters::new(0.25 * PI * mm * mm * 1e-6);
        Self {
            area: SquareMeters::new(area),
            ratio: 5.0,
            spring: Newtons::new(40.0),
            stroke: Meters::new(0.03),
            front: CubicMeters::new(1.7 * area * 0.03 + 5e-4),
            rear: CubicMeters::new(3e-4),
            openings: [hole(6.0), hole(12.0), hole(10.0)],
            leak: SquareMeters::ZERO,
        }
    }
}

/// A vacuum booster.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Booster {
    /// Its sizes.
    pub spec: BoosterSpec,
    /// The air in front of its diaphragm and behind it, kg.
    air: [f64; 2],
    /// How far it stands from rest, m.
    at: f64,
}

/// What a booster does over a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    /// What its rod pushes the master cylinder with: the foot's and the air's.
    pub total: Newtons,
    /// The air's share.
    pub air: Newtons,
    /// The air it gives the engine's manifold, past its throttle.
    pub drawn: KilogramsPerSecond,
}

impl Booster {
    /// One at rest, full of `air`.
    #[must_use]
    pub fn new(spec: BoosterSpec, air: Pascals) -> Self {
        let holds = |room: CubicMeters| air.value() * room.value() / (R * WARM);
        Self { spec, air: [holds(spec.front), holds(spec.rear)], at: 0.0 }
    }

    /// The room in front of its diaphragm and behind it now, m³.
    fn rooms(&self) -> [f64; 2] {
        let swept = self.spec.area.value() * self.at;
        [(self.spec.front.value() - swept).max(1e-6), self.spec.rear.value() + swept]
    }

    /// The pressure in front of its diaphragm and behind it.
    #[must_use]
    pub fn pressures(&self) -> [Pascals; 2] {
        let [front, rear] = self.rooms();
        let [ahead, behind] = self.air;
        [Pascals::new(ahead * R * WARM / front), Pascals::new(behind * R * WARM / rear)]
    }

    /// `foot` on its rod for `dt`, `manifold` at its hose and `outside` round it, its rod `moved` as far as the master cylinder has
    /// let it.
    pub fn step(&mut self, foot: Newtons, (manifold, outside): (Pascals, Pascals), moved: Meters, dt: Seconds) -> Push {
        let (spec, dt) = (self.spec, dt.value());
        let (foot, open) = (foot.value().max(0.0), outside.value());
        self.at = det::clamp(moved.value(), 0.0, spec.stroke.value());
        let [mouth, valve, across] = spec.openings.map(|a| a.value());
        let area = spec.area.value();
        // What goes through a hole in the step, at most what brings its chamber level with where it comes from.
        let through = |hole: f64, from: f64, into: f64, room: f64| {
            if from <= into {
                return 0.0;
            }
            (orifice(hole, from, WARM, into, WARM, GAMMA_AIR) * dt).min((from - into) * room / (R * WARM))
        };
        let [front, rear] = self.rooms();
        let [ahead, _] = self.pressures().map(Pascals::value);
        let drawn = through(mouth, ahead - CRACKS, manifold.value(), front);
        self.air[0] += through(spec.leak.value(), open, ahead, front) - drawn;
        let [ahead, behind] = self.pressures().map(Pascals::value);
        let wants = ahead + ((spec.ratio - 1.0) * (foot - spec.spring.value())).max(0.0) / area;
        if behind < wants {
            self.air[1] += through(valve, open, behind, rear).min((wants - behind) * rear / (R * WARM));
        } else {
            let both = front * rear / (front + rear);
            let back = through(across, behind, ahead, both).min((behind - wants) * rear / (R * WARM));
            self.air[1] -= back;
            self.air[0] += back;
        }
        let [ahead, behind] = self.pressures().map(Pascals::value);
        let air = area * (behind - ahead).max(0.0);
        Push { total: Newtons::new(foot + air), air: Newtons::new(air), drawn: KilogramsPerSecond::new(drawn / dt) }
    }
}

#[cfg(test)]
mod tests;
