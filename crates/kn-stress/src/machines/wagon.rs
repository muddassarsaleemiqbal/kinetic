//! A rail tank wagon braked along its track (ST-06 coupled; bench 5 and scene M5): ST-06's 95 m³ barrel of diesel half
//! full, bare or with baffles, on a one-dimensional body braked by a force from its speed, the slosh's force on the
//! barrel pushing back on the body each step. The rails, the wheels and the brake's own law are plan 1.14's; here the
//! brake is a force that decelerates the laden wagon at a set rate until it stops, and a stopped wagon is held.

use kn_math::DVec3;
use kn_storage::tank::{Shape, Tank, TankSpec};
use kn_units::CubicMeters;

const G: f64 = 9.81;
/// The wagon's tare, kg (an estimate for a four-axle tank wagon).
const TARE: f64 = 25_000.0;

/// A tank wagon along its track.
pub struct Wagon {
    tank: Tank,
    speed: f64,
    /// How far it has rolled, m.
    distance: f64,
    /// The slosh's push on the wagon last step, N (along the track).
    push: f64,
    /// When its brake goes on, s, and how hard, m/s².
    brake_at: f64,
    braking: f64,
}

impl Wagon {
    /// ST-06's barrel (14 × 2.6 × 2.6 m of diesel) half full, with `baffles`, settled at rest in a wagon rolling at
    /// `speed` (m/s) whose brake goes on at `brake_at` (s) to decelerate it at `braking` (m/s²).
    #[must_use]
    pub fn new(baffles: u16, speed: f64, brake_at: f64, braking: f64) -> Self {
        let spec = TankSpec {
            shape: Shape::Box,
            walls: 0,
            size: DVec3::new(14.0, 2.6, 2.6),
            density: 840.0,
            baffles,
            pickup: DVec3::new(0.0, -1.28, 0.0),
        };
        let mut tank = Tank::new(spec, CubicMeters::new(0.5 * 14.0 * 2.6 * 2.6));
        tank.settle(DVec3::new(0.0, G, 0.0));
        Self { tank, speed, distance: 0.0, push: 0.0, brake_at, braking }
    }

    /// One step of `dt` at time `time` (s): the brake's force and the slosh's last push move the wagon; the barrel
    /// then sloshes under the wagon's acceleration. Returns the push, N.
    pub fn step(&mut self, time: f64, dt: f64) -> f64 {
        let mass = TARE + self.tank.payload().0.value();
        let braking = time >= self.brake_at && self.speed > 0.0;
        let force = if braking { -self.braking * mass } else { 0.0 };
        // Stopped, its brake holds it.
        let a = if self.speed > 0.0 { (force + self.push) / mass } else { 0.0 };
        self.speed = (self.speed + a * dt).max(0.0);
        self.distance += self.speed * dt;
        let [along, _] = self.tank.advance(DVec3::new(a, G, 0.0), dt).push;
        self.push = along.0.x;
        self.push
    }

    /// Its speed, m/s.
    #[must_use]
    pub const fn speed(&self) -> f64 {
        self.speed
    }

    /// How far it has rolled, m.
    #[must_use]
    pub const fn distance(&self) -> f64 {
        self.distance
    }

    /// The slosh's push on it last step, N.
    #[must_use]
    pub const fn push(&self) -> f64 {
        self.push
    }

    /// Its barrel, to read.
    #[must_use]
    pub const fn tank(&self) -> &Tank {
        &self.tank
    }

    /// Its brake's deceleration of the laden wagon, m/s².
    #[must_use]
    pub const fn braking(&self) -> f64 {
        self.braking
    }

    /// Its laden mass, kg.
    #[must_use]
    pub fn mass(&self) -> f64 {
        TARE + self.tank.payload().0.value()
    }
}

/// Bench 5's two wagons side by side, bare and with three baffles, rolling at 10 m/s and braked together from 1 s.
pub struct Pair {
    wagons: [Wagon; 2],
    time: f64,
    /// The largest push each has felt, N.
    peaks: [f64; 2],
}

/// The pair's step, s.
const DT: f64 = 1.0 / 240.0;

impl Pair {
    /// The pair braking at `braking`, m/s².
    #[must_use]
    pub fn new(braking: f64) -> Self {
        let wagon = |baffles| Wagon::new(baffles, 10.0, 1.0, braking);
        Self { wagons: [wagon(0), wagon(3)], time: 0.0, peaks: [0.0; 2] }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        for (w, peak) in self.wagons.iter_mut().zip(&mut self.peaks) {
            *peak = peak.max(w.step(self.time, DT).abs());
        }
        self.time += DT;
    }

    /// The wagons: bare, then with three baffles.
    #[must_use]
    pub const fn wagons(&self) -> &[Wagon; 2] {
        &self.wagons
    }

    /// The largest push each has felt, N.
    #[must_use]
    pub const fn peaks(&self) -> [f64; 2] {
        self.peaks
    }

    /// Time, s.
    #[must_use]
    pub const fn time(&self) -> f64 {
        self.time
    }

    /// The brakes' deceleration, m/s².
    #[must_use]
    pub const fn braking(&self) -> f64 {
        let [bare, _] = &self.wagons;
        bare.braking
    }
}

#[cfg(test)]
mod tests;
