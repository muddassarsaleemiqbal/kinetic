//! A mirror that shakes on its arm (`body.md` `mirror`): a heavy head on the end of a tube that sticks out of a cab.
//!
//! - **The arm** is a cantilever. Pushed back or forward the head swings by `F L³ / 3EI`, and the glass turns with the arm's end by `3/2` of that
//!   over its length; pushed off the arm's own line it twists the tube by `T L / GJ`. Its clamps give as much again. Each is a spring with next to no
//!   damping, so the head rings at its own rate, some 25 to 30 Hz for a truck's.
//! - **The wind** pushes the head back by its drag, and shakes it: a blunt plate sheds its eddies `0.15 v / b` times a second (Fage and Johansen,
//!   *Proc. Royal Society A* 116, 1927), its drag swinging twice as often. At one speed that is the arm's own rate and the view blurs; faster it is clear
//!   again. A loose clamp brings that speed down.
//! - **The cab** shakes its foot: a bent propeller shaft, an engine.
//! - **What one sees.** The image turns by twice what the glass does. A minute of arc of blur, 0.3 mrad, is as fine as an eye resolves.

use core::f64::consts::{PI, SQRT_2, TAU};

use kn_math::det;
use kn_units::{
    Hertz, Kilograms, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals, Radians, Seconds, SquareMeters,
};

/// Steel's Young's and shear moduli, Pa.
const YOUNG: Pascals = Pascals::new(205e9);
const SHEAR: Pascals = Pascals::new(80e9);
/// Air's density, kg/m³, a blunt head's drag coefficient (a plate's, Hoerner, *Fluid-Dynamic Drag*, 1965), and how much of it swings (an estimate).
const AIR: f64 = 1.2;
const DRAGS: f64 = 1.17;
const SWINGS: f64 = 0.1;
/// How often it sheds an eddy for each of its breadths of wind that goes by.
const STROUHAL: f64 = 0.15;
/// The share of the arm's stiffness its clamps leave it, tight, and its damping, of critical (estimates).
const CLAMPS: f64 = 0.5;
const DAMPED: f64 = 0.02;
/// How long the eye gathers what it calls a blur over, s.
const LOOKS: f64 = 0.2;

/// One way the head swings on its arm: its rate, rad/s, and where it is and how fast it goes, m or rad.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Swing {
    at: f64,
    rate: f64,
}

impl Swing {
    /// `dt` on under a steady push that would hold it at `rest`, its own rate `own`, exactly.
    fn step(&mut self, rest: f64, own: f64, dt: f64) {
        let (falls, turns) = (DAMPED * own, own * det::sqrt(1.0 - DAMPED * DAMPED));
        let (sin, cos) = (det::sin(turns * dt), det::cos(turns * dt));
        let (off, fades) = (self.at - rest, det::exp(-falls * dt));
        let along = (self.rate + falls * off) / turns;
        self.at = rest + fades * (off * cos + along * sin);
        self.rate = fades * ((along * turns - falls * off) * cos - (off * turns + falls * along) * sin);
    }
}

/// A mirror on its arm.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mirror {
    /// The head.
    pub head: Kilograms,
    /// Its breadth and its height.
    pub size: [Meters; 2],
    /// The arm's length, and its tube's outside and inside diameters.
    pub arm: Meters,
    /// See [`Mirror::arm`].
    pub tube: [Meters; 2],
    /// How far over the arm's line the middle of the head lies.
    pub over: Meters,
    /// How tight its clamps are, 0 to 1.
    pub tight: f64,
    /// The head's swing back, m, and the tube's twist, rad.
    back: Swing,
    twist: Swing,
    /// The eddies' phase.
    eddies: f64,
    /// Where the image stands on the mean, rad, and the mean square of what it is off that.
    mean: [f64; 2],
    blurs: f64,
}

impl Mirror {
    /// A truck's: a 3.5 kg head of 0.2 by 0.4 m on a 28 mm tube 0.35 m long.
    #[must_use]
    pub fn truck() -> Self {
        Self {
            head: Kilograms::new(3.5),
            size: [Meters::new(0.2), Meters::new(0.4)],
            arm: Meters::new(0.35),
            tube: [Meters::new(0.028), Meters::new(0.024)],
            over: Meters::new(0.03),
            tight: 1.0,
            back: Swing::default(),
            twist: Swing::default(),
            eddies: 0.0,
            mean: [0.0; 2],
            blurs: 0.0,
        }
    }

    /// The arm's stiffness, N/m, and its tube's, N·m/rad.
    fn stiffness(&self) -> [f64; 2] {
        let [out, bore] = self.tube.map(Meters::value);
        let second = PI / 64.0 * (out.powi(4) - bore.powi(4));
        let (l, holds) = (self.arm.value(), CLAMPS * self.tight.clamp(0.05, 1.0));
        [3.0 * YOUNG.value() * second / l.powi(3) * holds, 2.0 * SHEAR.value() * second / l * holds]
    }

    /// The head's own rates, swinging back and twisting its tube.
    #[must_use]
    pub fn rings(&self) -> [Hertz; 2] {
        let ([back, twist], m) = (self.stiffness(), self.head.value());
        let [_, high] = self.size.map(Meters::value);
        let about = m * (high * high / 12.0 + self.over.value() * self.over.value());
        [Hertz::new(det::sqrt(back / m) / TAU), Hertz::new(det::sqrt(twist / about) / TAU)]
    }

    /// The wind's steady push on it at `speed`.
    #[must_use]
    pub fn drag(&self, speed: MetersPerSecond) -> Newtons {
        let [broad, high] = self.size;
        let area: SquareMeters = broad * high;
        Newtons::new(0.5 * AIR * DRAGS * area.value() * speed.value() * speed.value().abs())
    }

    /// How often that push swings at `speed`.
    #[must_use]
    pub fn sheds(&self, speed: MetersPerSecond) -> Hertz {
        let [broad, _] = self.size;
        Hertz::new(2.0 * STROUHAL * speed.value().abs() / broad.value())
    }

    /// `dt` on in air that comes at it at `speed`, its foot shaken back by `shaken`.
    pub fn step(&mut self, speed: MetersPerSecond, shaken: MetersPerSecondSquared, dt: Seconds) {
        let dt = dt.value().max(0.0);
        self.eddies = (self.eddies + self.sheds(speed).value() * dt).fract();
        let blows = self.drag(speed).value() * (1.0 + SWINGS * SQRT_2 * det::sin(TAU * self.eddies));
        let push = blows - self.head.value() * shaken.value();
        let ([back, twist], rings) = (self.stiffness(), self.rings().map(|f| TAU * f.value()));
        self.back.step(push / back, rings[0], dt);
        self.twist.step(push * self.over.value() / twist, rings[1], dt);
        let image = self.image().map(Radians::value);
        let share = 1.0 - det::exp(-dt / LOOKS);
        let mut square = 0.0;
        for (mean, now) in self.mean.iter_mut().zip(image) {
            *mean += (now - *mean) * share;
            square += (now - *mean) * (now - *mean);
        }
        self.blurs += (square - self.blurs) * share;
    }

    /// How far the image has turned, sideways and up: twice what the glass has.
    #[must_use]
    pub fn image(&self) -> [Radians; 2] {
        [Radians::new(3.0 * self.back.at / self.arm.value()), Radians::new(2.0 * self.twist.at)]
    }

    /// How far to either side of its middle the image is smeared.
    #[must_use]
    pub fn blur(&self) -> Radians {
        Radians::new(SQRT_2 * det::sqrt(self.blurs))
    }

    /// Where the head is, back from its place at rest.
    #[must_use]
    pub const fn back(&self) -> Meters {
        Meters::new(self.back.at)
    }
}

#[cfg(test)]
mod tests;
