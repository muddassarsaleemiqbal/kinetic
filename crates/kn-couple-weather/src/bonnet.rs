//! A vehicle's bonnet on its two gas struts (`docs/catalogue/body.md` `gas_strut_stay`; [`kn_suspension::stay`]), in the cold, the snow and the wind.
//!
//! Hinged at the windscreen, it turns about its hinge under its own weight and the snow's, its struts, the wind under it and a hand at its front edge:
//!
//! ```text
//! I θ'' = Σ F l(θ) − (m + s) g c cos θ + ½ ρ C A sin θ (v sin θ)² c + F_h L
//! ```
//!
//! Shut, its struts all but point through the hinge and help little: a hand has to lift. About half way up they take over and carry it the rest. Whether they hold it there is a matter of a few newtons of gas, and
//! nothing here decides it: a cold morning, a dozen years of leaking, wet snow or a gust from behind each take some, and the seals' own grip keeps up for a while what the gas no longer does.

use kn_math::det;
use kn_suspension::stay::Stay;
use kn_units::{Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond, Newtons, Radians, Seconds};

const G: f64 = 9.806_65;
/// A pickup's bonnet: its steel, kg, its length and width, m, and how far from the hinge its middle is.
const STEEL: f64 = 22.0;
const SIZE: (f64, f64) = (1.25, 1.45);
const MIDDLE: f64 = 0.60;
/// Where a strut's ball sits on the bonnet from the hinge, and where its other one does on the wing, m forward and up.
const ON: f64 = 0.42;
const FOOT: (f64, f64) = (0.74, -0.06);
/// Its struts: the force and the stroke of each.
const STRUT: (Newtons, Meters) = (Newtons::new(150.0), Meters::new(0.265));
/// The strongest a hand lifts at its edge, N, how fast it goes, m/s, and how long it goes on before giving up, s (estimates: an arm raised to the shoulder).
const ARM: (f64, f64, f64) = (130.0, 0.7, 5.0);
/// How steep it stands before the snow on it slides off, rad.
const SLIDES: f64 = 0.5;
/// How hard the air's push is on a plate across it, and the air's weight, kg/m³.
const PLATE: (f64, f64) = (1.2, 1.25);
/// Its speed at the edge under which it counts as standing, m/s.
const STANDS: f64 = 1e-3;

/// What a hand at its edge does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Hand {
    /// None is there.
    #[default]
    Off,
    /// It lifts.
    Lifts,
    /// It pulls it shut.
    Pulls,
}

/// Where it is and what it does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lies {
    /// Shut on its latch.
    Shut,
    /// All the way up on its struts.
    Up,
    /// Standing somewhere between.
    Between,
    /// Going up.
    Rising,
    /// Coming down.
    Falling,
}

/// The air it stands in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Air {
    /// How warm it is.
    pub warm: Kelvin,
    /// The wind onto the vehicle's front, less than nothing where it comes from behind.
    pub wind: MetersPerSecond,
}

/// The bonnet.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bonnet {
    /// One of its two struts: they are the same age.
    pub strut: Stay,
    /// The snow lying on it.
    pub snow: KilogramsPerSquareMeter,
    hand: Hand,
    held: f64,
    angle: f64,
    speed: f64,
    slammed: f64,
}

/// A strut's length with the bonnet `angle` up, and its lever about the hinge.
fn lever(angle: f64) -> (f64, f64) {
    let (s, c) = det::sin_cos(angle);
    let (dx, dy) = (ON * c - FOOT.0, ON * s - FOOT.1);
    let long = det::sqrt(dx * dx + dy * dy);
    (long, (FOOT.0 * dy - FOOT.1 * dx) / long)
}

impl Bonnet {
    /// Shut, on new struts.
    #[must_use]
    pub const fn pickup() -> Self {
        Self {
            strut: Stay::new(STRUT.0, STRUT.1),
            snow: KilogramsPerSquareMeter::new(0.0),
            hand: Hand::Off,
            held: 0.0,
            angle: 0.0,
            speed: 0.0,
            slammed: 0.0,
        }
    }

    /// How far up it can go: its struts all the way out.
    #[must_use]
    pub fn most(&self) -> Radians {
        let long = self.strut.long.value();
        let (mut low, mut high) = (0.0, 1.5);
        for _ in 0..40 {
            let mid = 0.5 * (low + high);
            if lever(mid).0 < long { low = mid } else { high = mid }
        }
        Radians::new(low)
    }

    /// How far up it is.
    #[must_use]
    pub const fn angle(&self) -> Radians {
        Radians::new(self.angle)
    }

    /// How fast its edge last met its latch.
    #[must_use]
    pub const fn slammed(&self) -> MetersPerSecond {
        MetersPerSecond::new(self.slammed)
    }

    /// The hand at its edge.
    #[must_use]
    pub const fn hand(&self) -> Hand {
        self.hand
    }

    /// Someone lifts it if it is shut, and pulls it down if it is not.
    pub const fn try_it(&mut self) {
        self.hand = if self.angle > 0.0 { Hand::Pulls } else { Hand::Lifts };
        self.held = 0.0;
    }

    /// What it does.
    #[must_use]
    pub fn lies(&self) -> Lies {
        let edge = self.speed * SIZE.0;
        match (self.angle <= 0.0, edge.abs() < STANDS) {
            (true, _) => Lies::Shut,
            (_, true) if self.angle > self.most().value() - 0.01 => Lies::Up,
            (_, true) => Lies::Between,
            _ if edge > 0.0 => Lies::Rising,
            _ => Lies::Falling,
        }
    }

    /// The hand's push at the edge, N, and how much less of it for each m/s, with the edge going up at `edge`.
    fn arm(&self, edge: f64) -> (f64, f64) {
        let (most, pace, _) = ARM;
        let goes = match self.hand {
            Hand::Off => return (0.0, 0.0),
            Hand::Lifts => pace,
            Hand::Pulls => -pace,
        };
        let firm = 8.0 * most / pace;
        let push = firm * (goes - edge);
        if push.abs() < most { (push, firm) } else { (most.copysign(push), 0.0) }
    }

    /// `dt` s on in `air`, some milliseconds.
    pub fn step(&mut self, air: Air, dt: Seconds) {
        let h = dt.value();
        if self.angle <= 0.0 && self.hand != Hand::Lifts {
            (self.speed, self.hand) = (0.0, Hand::Off);
            return;
        }
        if self.angle > SLIDES {
            self.snow = KilogramsPerSquareMeter::new(0.0);
        }
        let (long, arm) = lever(self.angle);
        let (sin, cos) = det::sin_cos(self.angle);
        let area = SIZE.0 * SIZE.1;
        let snow = self.snow.value() * area;
        let weight = G * (STEEL * MIDDLE + snow * 0.5 * SIZE.0) * cos;
        let onto = air.wind.value() * sin;
        let wind = 0.5 * PLATE.1 * PLATE.0 * area * onto * onto.abs() * 0.5 * SIZE.0;
        let (hand, eases) = self.arm(self.speed * SIZE.0);
        // Its struts, two of them, squeezed as it comes down.
        let push = self.strut.push(Meters::new(long), MetersPerSecond::new(-self.speed * arm), air.warm);
        let damping = 2.0 * push.damping * arm * arm + eases * SIZE.0 * SIZE.0;
        let rest = wind + hand * SIZE.0 - weight;
        let inertia = (STEEL + snow) * SIZE.0 * SIZE.0 / 3.0;
        // Standing, its struts' seals hold what they can.
        let (gas, _) = self.strut.gas(Meters::new(self.strut.long.value() - long), air.warm);
        let grips = 2.0 * self.strut.grips(air.warm).value() * arm;
        if (self.speed * SIZE.0).abs() < STANDS && (rest + 2.0 * gas.value() * arm).abs() <= grips {
            self.speed = 0.0;
        } else {
            let torque = rest + 2.0 * push.force * arm;
            self.speed = (inertia * self.speed + h * (torque + damping * self.speed)) / (inertia + h * damping);
        }
        self.strut.runs(Meters::new(self.speed * arm * h));
        self.angle += h * self.speed;
        let most = self.most().value();
        if self.angle >= most {
            (self.angle, self.speed) = (most, self.speed.min(0.0));
        } else if self.angle <= 0.0 {
            self.slammed = -self.speed * SIZE.0;
            (self.angle, self.speed) = (0.0, 0.0);
        }
        self.held += h;
        let there = match self.hand {
            Hand::Off => false,
            Hand::Lifts => self.angle >= most,
            Hand::Pulls => self.angle <= 0.0,
        };
        if there || self.held > ARM.2 {
            self.hand = Hand::Off;
        }
    }
}

#[cfg(test)]
mod tests;
