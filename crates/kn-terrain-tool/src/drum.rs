//! A vibratory roller's drum shaking on the ground (`terrain.md` §3.7): how hard its blows press, whether it stays on the
//! soil, and what its shaking tells of how packed the soil is.
//!
//! The drum's own body rolls and sinks slowly; this is the quick motion over it, a millimetre or two at 25 to 50 Hz, which
//! moves nothing on the mean and presses several times its weight (a splitting of slow and quick motion after Blekhman,
//! *Vibrational Mechanics*, 2000). The drum, of mass `m`, carries the frame's share of the weight through soft rubber
//! mounts, which pass on none of its shaking, and an eccentric whose centrifugal force `m_e e ω²` turns with it:
//!
//! `m y″ = W + m_e e ω² cos φ − F`, `F = max(0, k y + c y′)` (Adam & Kopf, "Theoretical analysis of dynamically loaded
//! soils", *Compaction of Soils and Granular Materials*, Paris 2000, whose drum on a half-space this is).
//!
//! - **The soil's spring** is a cylinder's on an elastic half-space, Lundberg's line contact as Kröber, Floss and Wallrath
//!   give it for a roller ("Dynamic soil stiffness as quality criterion for soil compaction", *Geotechnics for Roads, Rail
//!   Tracks and Earth Structures*, 2001): `z = (1 − ν²)/E · F/L · 2/π · (1.8864 + ln L/b)`, `b = √(16/π · R (1 − ν²)/E · F/L)`.
//! - **The soil's damper** is the waves it sends down, `ρ c_p` over the contact (Wolf's cone, *Foundation Vibration Analysis Using Simple
//!   Physical Models*, 1994).
//!
//! On soft ground the drum stays on it. Stiffer, it leaves it for part of every turn, and stiffer still it lands on every
//! other one only, twice as hard: the double jump that breaks what it has packed and shakes its driver. Its acceleration's second
//! harmonic over its first, 300 times, is the compaction meter's value (Thurner & Sandström, "A new device for instant
//! compaction control", Paris 1980), which rises as the soil packs.

use kn_units::{
    Kilograms, KilogramsPerCubicMeter, Meters, Newtons, NewtonsPerMeter, Pascals, Radians, RadiansPerSecond, Seconds,
    Watts,
};

/// Soil's Poisson's ratio under a roller, and gravity, m/s².
const NU: f64 = 0.3;
const G: f64 = 9.81;
/// The steps the shaking is taken in, in a turn of the eccentric.
const FINE: f64 = 96.0;
/// The turns its readings are taken over.
const TURNS: f64 = 10.0;
/// How unlike two blows running must be for a double jump.
const UNLIKE: f64 = 1.25;

/// A drum's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Drum {
    /// Its shaking mass.
    pub mass: Kilograms,
    /// Its radius.
    pub radius: Meters,
    /// Its width.
    pub width: Meters,
    /// Its eccentric's mass times its arm, kg·m.
    pub unbalance: f64,
}

/// The soil under a drum: how stiff, and how dense.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bed {
    /// Its modulus of elasticity.
    pub modulus: Pascals,
    /// Its density.
    pub density: KilogramsPerCubicMeter,
}

impl Drum {
    /// What its eccentric throws it with at `speed`.
    #[must_use]
    pub fn throws(&self, speed: RadiansPerSecond) -> Newtons {
        Newtons::new(self.unbalance * speed.value() * speed.value())
    }

    /// How far it swings either way in the air, its nominal amplitude.
    #[must_use]
    pub fn nominal(&self) -> Meters {
        Meters::new(self.unbalance / self.mass.value().max(1e-9))
    }

    /// The soil's spring under it and the breadth it touches, `load` on it.
    #[must_use]
    pub fn stands(&self, bed: &Bed, load: Newtons) -> (NewtonsPerMeter, Meters) {
        let (across, soft) = (self.width.value(), (1.0 - NU * NU) / bed.modulus.value().max(1.0));
        let line = load.value().max(1.0) / across;
        let breadth = libm::sqrt(16.0 / core::f64::consts::PI * self.radius.value() * soft * line);
        let sinks = soft * line * core::f64::consts::FRAC_2_PI * (1.8864 + libm::log(across / breadth));
        (NewtonsPerMeter::new(load.value().max(1.0) / sinks), Meters::new(breadth))
    }
}

/// How the drum goes on the ground.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Goes {
    /// Not shaking.
    #[default]
    Still,
    /// Always on it.
    Pressing,
    /// Off it for a part of every turn.
    Lifting,
    /// Landing harder every other turn.
    Jumping,
}

/// A turn of the eccentric as it goes by.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Turn {
    peak: f64,
    least: f64,
    /// The acceleration's first and second harmonics, cosine and sine, and the time.
    waves: [f64; 4],
    time: f64,
    /// The eccentric's work, J.
    work: f64,
    reach: [f64; 2],
}

impl Turn {
    const fn begun(at: f64) -> Self {
        Self { peak: 0.0, least: f64::INFINITY, waves: [0.0; 4], time: 0.0, work: 0.0, reach: [at, at] }
    }
}

/// A drum's shaking.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shaking {
    drum: Drum,
    /// How far into the soil it is, m, and how fast it goes in, m/s.
    at: f64,
    goes: f64,
    /// What the soil pushes back with, N.
    force: f64,
    /// Its eccentric's angle and speed.
    angle: f64,
    speed: f64,
    now: Turn,
    /// The last two turns, the newer first.
    last: [Turn; 2],
    /// Its meter's value and its power over the last turns.
    reads: [f64; 2],
}

impl Shaking {
    /// A drum at rest.
    #[must_use]
    pub const fn new(drum: Drum) -> Self {
        let turn = Turn::begun(0.0);
        Self {
            drum,
            at: 0.0,
            goes: 0.0,
            force: 0.0,
            angle: 0.0,
            speed: 0.0,
            now: turn,
            last: [turn; 2],
            reads: [0.0; 2],
        }
    }

    /// Its make.
    #[must_use]
    pub const fn drum(&self) -> &Drum {
        &self.drum
    }

    /// `dt` passes on `bed` under `load`, the drum's weight and the frame's on it, its eccentric turning at `speed`.
    pub fn step(&mut self, bed: &Bed, load: Newtons, speed: RadiansPerSecond, dt: Seconds) {
        let (w, weight, m) = (speed.value().abs(), load.value().max(0.0), self.drum.mass.value().max(1e-9));
        self.speed = w;
        if w * dt.value() <= 0.0 {
            self.rest();
            return;
        }
        let throws = self.drum.throws(speed).value();
        let (k, breadth) = self.drum.stands(bed, Newtons::new(weight + throws));
        let k = k.value();
        let rho = bed.density.value();
        let wave = libm::sqrt(bed.modulus.value() * (1.0 - NU) / ((1.0 + NU) * (1.0 - 2.0 * NU) * rho.max(1.0)));
        let c = rho * wave * breadth.value() * self.drum.width.value();
        let steps = libm::ceil(w * dt.value() / core::f64::consts::TAU * FINE).max(1.0);
        let h = dt.value() / steps;
        let mut left = steps;
        while left > 0.0 {
            left -= 1.0;
            let push = throws * libm::cos(self.angle + 0.5 * w * h);
            self.angle += w * h;
            let was = self.goes;
            // On the soil by the trapezoid rule, which takes no energy of its own; where they would pull, off it.
            let half = 0.5 * h;
            let on = (m * was + h * (weight + push) - half * (self.force + k * (self.at + half * was)))
                / (m + half * c + half * half * k);
            let force = (k * (self.at + half * (was + on)) + c * on).max(0.0);
            self.goes = was + h * (weight + push - 0.5 * (self.force + force)) / m;
            self.at += half * (was + self.goes);
            self.force = force;
            self.count(h, push * 0.5 * (was + self.goes), (self.goes - was) / h);
            if self.angle >= core::f64::consts::TAU {
                self.angle -= core::f64::consts::TAU;
                self.close();
            }
        }
    }

    /// Counts a fine step `h` into the turn, its eccentric giving `power`.
    fn count(&mut self, h: f64, power: f64, acceleration: f64) {
        let mid = self.angle - 0.5 * self.speed * h;
        let (force, sin, cos) = (self.force, libm::sin(mid), libm::cos(mid));
        let t = &mut self.now;
        t.peak = t.peak.max(force);
        t.least = t.least.min(force);
        t.time += h;
        t.work += power * h;
        t.reach = [t.reach[0].min(self.at), t.reach[1].max(self.at)];
        let twice = [cos * cos - sin * sin, 2.0 * sin * cos];
        for (sum, wave) in t.waves.iter_mut().zip([cos, sin, twice[0], twice[1]]) {
            *sum += acceleration * wave * h;
        }
    }

    /// Ends a turn.
    fn close(&mut self) {
        let t = self.now;
        let [c1, s1, c2, s2] = t.waves;
        let first = libm::hypot(c1, s1);
        let meter = if first > 0.0 { 300.0 * libm::hypot(c2, s2) / first } else { 0.0 };
        let new = [meter, t.work / t.time.max(1e-9)];
        for (read, new) in self.reads.iter_mut().zip(new) {
            *read += (new - *read) / TURNS;
        }
        self.last = [t, self.last[0]];
        self.now = Turn::begun(self.at);
    }

    /// Its eccentric stops: it lies on the soil.
    const fn rest(&mut self) {
        let turn = Turn::begun(0.0);
        (self.at, self.goes, self.force) = (0.0, 0.0, 0.0);
        (self.now, self.last, self.reads) = (turn, [turn; 2], [0.0; 2]);
    }

    /// The hardest its blows have pressed over the last two turns, if it has turned twice.
    #[must_use]
    pub fn blow(&self) -> Option<Newtons> {
        let [a, b] = self.last;
        (a.time > 0.0 && b.time > 0.0).then(|| Newtons::new(a.peak.max(b.peak)))
    }

    /// How it goes on the ground.
    #[must_use]
    pub fn goes(&self) -> Goes {
        let [a, b] = self.last;
        if self.blow().is_none() {
            Goes::Still
        } else if a.peak.max(b.peak) > UNLIKE * a.peak.min(b.peak) {
            Goes::Jumping
        } else if a.least <= 0.0 || b.least <= 0.0 {
            Goes::Lifting
        } else {
            Goes::Pressing
        }
    }

    /// The compaction meter's value: 300 times its acceleration's second harmonic over its first, over some ten turns.
    #[must_use]
    pub const fn meter(&self) -> f64 {
        self.reads[0]
    }

    /// How far it swings either way, over the last turn.
    #[must_use]
    pub fn swings(&self) -> Meters {
        let [least, most] = self.last[0].reach;
        Meters::new(0.5 * (most - least))
    }

    /// The power its eccentric's drive gives the soil, over some ten turns; its bearings are besides.
    #[must_use]
    pub const fn power(&self) -> Watts {
        Watts::new(self.reads[1])
    }

    /// Its eccentric's angle.
    #[must_use]
    pub const fn angle(&self) -> Radians {
        Radians::new(self.angle)
    }

    /// Its eccentric's speed.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speed)
    }

    /// The weight of the drum alone, the least it can stand under.
    #[must_use]
    pub fn weight(&self) -> Newtons {
        Newtons::new(self.drum.mass.value() * G)
    }
}

#[cfg(test)]
mod tests;
