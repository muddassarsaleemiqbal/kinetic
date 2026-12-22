//! Splitting a log with a wedge: a crack runs ahead of the wedge along the grain, and the halves bend apart like two beams built in at
//! its end.
//!
//! The halves, half-rounds of second moment `I` and stiffness `E` along the grain, are open by `Δ` at the wedge. The crack's end stands where
//! the energy it frees is what the wood takes to part, `G b = P² a²/(E I)` with `Δ = 2 P a³/(3 E I)`, so
//! `a = (9 E I Δ²/(4 b G))^{1/4}` and the wedge is pinched by `P = 3 E I Δ/(2 a³)`, which falls as it goes in. A beam so short also turns
//! at its root and shears, as if it were longer by `χ h` (Hashemi, Kinloch & Williams, *The analysis of interlaminar fracture in uniaxial
//! fibre-polymer composites*, Proceedings of the Royal Society A 427, 1990; `χ` is near 1.5 for wood's stiffnesses), so the crack only starts
//! once the opening has bent that much and the drying check it starts from: there the pinch is greatest. When the crack is out at the
//! log's far end the halves fall apart, the wedge some centimetres in.
//!
//! The wedge takes `2 P tan(θ + φ)`, `θ` its half-angle and `φ` the friction's.
//!
//! **Against a test.** Beech and spruce logs 0.85 m long split by a 35° wedge took 20 and 22 kN at 30 cm and 26 and 37 kN at 35 cm
//! (the lines fitted in *Drvna Industrija* 66, 2015). [`Wood`]'s toughness is what gives those 20 and 22 kN: some 200 J/m², between the 100
//! that the Wood Handbook's stress intensities give for a crack's start and the 300 to 550 that a whole parting takes (Reiterer et al.,
//! 2002).

use kn_math::det::{max, min, sqrt};
use kn_units::{Meters, Newtons, Pascals};

/// What a short beam's root and shear add to its length, in its depths.
const ROOT: f64 = 1.5;
/// Steel's friction on green wood.
const FRICTION: f64 = 0.2;
/// The second moment of a half-round about its own middle, in radii to the fourth: `π/8 − 8/(9π)`.
const HALF_ROUND: f64 = 0.109_757;

/// A green wood.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wood {
    /// Its stiffness along the grain.
    pub stiffness: Pascals,
    /// The energy a crack along the grain takes, J/m².
    pub parting: f64,
}

impl Wood {
    /// Beech, its stiffness a fifth less than dry wood's 14 GPa.
    pub const BEECH: Self = Self { stiffness: Pascals::new(11e9), parting: 190.0 };
    /// Spruce, its stiffness a seventh less than dry wood's 11 GPa.
    pub const SPRUCE: Self = Self { stiffness: Pascals::new(9.4e9), parting: 277.0 };
}

/// A log under a splitter's wedge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Log {
    wood: Wood,
    diameter: f64,
    length: f64,
    /// The drying check in its end, m, and how many times over its knots make the crack's way.
    check: f64,
    knots: f64,
    /// The tangent of the wedge's half-angle.
    taper: f64,
    travel: f64,
    crack: f64,
}

impl Log {
    /// A log of `wood`, `diameter` thick and `length` long, before a wedge whose half-angle has the tangent `taper`.
    #[must_use]
    pub fn new(wood: Wood, diameter: Meters, length: Meters, taper: f64) -> Self {
        let (diameter, length) = (diameter.value(), length.value());
        Self { wood, diameter, length, check: 0.1, knots: 1.0, taper, travel: 0.0, crack: 0.0 }
    }

    /// The same with knots across the split, which take `times` the energy to part that clear wood does: a big one ten or more.
    #[must_use]
    pub const fn knotty(self, times: f64) -> Self {
        Self { knots: times, ..self }
    }

    /// Whether it has fallen in two.
    #[must_use]
    pub fn split(&self) -> bool {
        self.travel + self.crack >= self.length
    }

    /// How far the crack has run past the wedge's edge.
    #[must_use]
    pub const fn crack(&self) -> Meters {
        Meters::new(self.crack)
    }

    /// How deep the wedge has been.
    #[must_use]
    pub const fn travel(&self) -> Meters {
        Meters::new(self.travel)
    }

    /// The push on the wedge with its edge `x` into the log, and how fast it grows with `x`, N/m. Drawn back, the halves close
    /// on it as the spring they are, the crack as long as it was.
    #[must_use]
    pub fn push(&self, x: Meters) -> (Newtons, f64) {
        let x = x.value();
        if x <= 0.0 || self.split() {
            return (Newtons::ZERO, 0.0);
        }
        let (bends, arm) = (self.bends(), max(self.arm(x), self.arm(self.travel)));
        let opening = 2.0 * x * self.taper;
        let turn = 2.0 * (self.taper + FRICTION) / (1.0 - self.taper * FRICTION);
        let force = turn * 1.5 * bends * opening / (arm * arm * arm);
        // Before the crack runs the halves are a spring; after, the pinch goes with the root of what the wedge is in.
        (
            Newtons::new(force),
            if x >= self.travel && arm > self.shortest() && arm < self.longest() {
                -0.5 * force / x
            } else {
                force / x
            },
        )
    }

    /// Goes in to `x`, the crack running ahead.
    pub fn go(&mut self, x: Meters) {
        let x = x.value();
        if x > self.travel && !self.split() {
            self.travel = x;
            self.crack = max(self.crack, self.arm(x) - ROOT * 0.5 * self.diameter);
        }
    }

    fn bends(&self) -> f64 {
        let r = 0.5 * self.diameter;
        self.wood.stiffness.value() * HALF_ROUND * r * r * r * r
    }

    /// The halves' length as beams while the crack has not run: their check, and what their root adds.
    fn shortest(&self) -> f64 {
        self.check + ROOT * 0.5 * self.diameter
    }

    /// Their length as beams with the crack out at the far end.
    fn longest(&self) -> f64 {
        self.length + ROOT * 0.5 * self.diameter
    }

    /// The halves' length as beams with the wedge `x` in.
    fn arm(&self, x: f64) -> f64 {
        let opening = 2.0 * x * self.taper;
        let takes = self.diameter * self.wood.parting * max(self.knots, 1.0);
        let runs = sqrt(sqrt(2.25 * self.bends() * opening * opening / takes));
        max(min(runs, self.longest()), self.shortest())
    }
}

#[cfg(test)]
mod tests;
