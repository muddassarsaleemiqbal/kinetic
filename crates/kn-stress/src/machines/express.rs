//! Bench 2's express: an electric train of 400 t under a 25 kV contact line ([`kn_rail::overhead`]), and the pantograph that brings it its current
//! ([`kn_rail::pantograph`]).
//!
//! - **The faster it goes the wider the push on the wire swings,** and near the speed of the wire's own waves it bounces off and draws arcs. The line is a modern one at
//!   16 kN, whose waves run at 440 km/h, or an old one at 10, where they run at 348 and it arcs at speeds that the other takes calmly.
//! - **An arc burns its carbon strips.** Worn through, they let the bellows' air go, and the pantograph falls off the wire: an express with no power that rolls on.
//! - **With no contact its motors have nothing,** and a train that lost its line for a tenth of a second has its breaker open. The driver shuts it again.

use kn_rail::overhead::{Overhead, OverheadSpec, Wire};
use kn_rail::pantograph::{Pantograph, PantographSpec};
use kn_units::{Amps, Meters, MetersPerSecond, Newtons, Pascals, Seconds};

const DT: f64 = 1.0 / 240.0;
/// Its mass, kg, its power, W, its pull off the mark, N, and its brakes', m/s².
const TRAIN: (f64, f64, f64, f64) = (400e3, 8.8e6, 280e3, 0.6);
/// Its drag: at rest, N, and by its speed and that squared (the published run of a French set of ten cars).
const DRAG: [f64; 3] = [2_540.0, 120.6, 6.84];
/// The line's volts, and what its transformer and motors pass on.
const LINE: (f64, f64) = (25e3, 0.86);
/// The old line's pull on its contact wire, N.
const OLD: Newtons = Newtons::new(10e3);
/// How long without its line opens its breaker, s; its wheels' radius, m; and how long the least and the most push are kept, s.
const OPENS: f64 = 0.1;
const WHEEL: f64 = 0.46;
const KEEPS: f64 = 2.0;
/// The waves' decay in the line, 1/s, that closes on itself.
const DECAY: f64 = 0.35;

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExpressReading {
    /// Time, s.
    pub time: f64,
    /// Its speed and the one asked, km/h, and how far it has gone, km.
    pub road: (f64, f64, f64),
    /// Its wheels' speed, r/min.
    pub wheels: f64,
    /// Its pantograph's push on the wire, N, smoothed at 20 Hz, and the least and the most of some seconds.
    pub push: (f64, f64, f64),
    /// How high the wire is lifted there, and the most at the masts it has passed, mm.
    pub lift: (f64, f64),
    /// The current it draws, A, and the arc's power, kW, smoothed.
    pub power: (f64, f64),
    /// How often it has left the wire, and the time it was off, s.
    pub lost: (u32, f64),
    /// What is left of its strips, mm, and its bellows' air, bar.
    pub strips: (f64, f64),
    /// Whether its breaker is shut, and whether it is on the wire.
    pub closed: (bool, bool),
}

/// The express.
pub struct Express {
    line: Overhead,
    pantograph: Pantograph,
    old: bool,
    /// Whether it is told to be up, and whether its bellows leak.
    up: bool,
    leaks: bool,
    asked: f64,
    speed: f64,
    at: f64,
    closed: bool,
    without: f64,
    slope: f64,
    reading: ExpressReading,
}

/// The line, new or old, its waves dying before they come round.
fn line(old: bool) -> Overhead {
    let spec = OverheadSpec { decay: DECAY, ..OverheadSpec::reference(10) };
    let contact = Wire { tension: if old { OLD } else { spec.contact.tension }, ..spec.contact };
    Overhead::new(OverheadSpec { contact, ..spec })
}

impl Express {
    /// It standing with its pantograph up and its breaker shut.
    #[must_use]
    pub fn new() -> Self {
        Self {
            line: line(false),
            pantograph: Pantograph::new(PantographSpec::EXPRESS),
            old: false,
            up: true,
            leaks: false,
            asked: 0.0,
            speed: 0.0,
            at: 30.0,
            closed: true,
            without: 0.0,
            slope: 0.0,
            reading: ExpressReading::default(),
        }
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> ExpressReading {
        self.reading
    }

    /// Asks for `more` km/h more, to 380, and gives the speed asked.
    pub fn ask(&mut self, more: f64) -> f64 {
        self.asked = (self.asked + more / 3.6).clamp(0.0, 380.0 / 3.6);
        3.6 * self.asked
    }

    /// Lowers its pantograph, or raises it and shuts its breaker; says whether it is up.
    pub const fn raise(&mut self) -> bool {
        self.up = !self.up;
        self.closed = self.up;
        self.without = 0.0;
        self.up
    }

    /// Shuts its breaker again.
    pub const fn close(&mut self) {
        self.closed = true;
        self.without = 0.0;
    }

    /// Puts it under an old slack line, or the new one again; says whether it is the old one.
    pub fn restring(&mut self) -> bool {
        self.old = !self.old;
        self.line = line(self.old);
        self.old
    }

    /// Whether it runs under the old line, and how fast waves run on its wire, km/h.
    #[must_use]
    pub fn under(&self) -> (bool, f64) {
        (self.old, 3.6 * self.line.wave_speed())
    }

    /// Wears its strips `more`.
    pub fn wear(&mut self, more: Meters) {
        self.pantograph.wear(more);
    }

    /// New strips.
    pub const fn renew(&mut self) {
        self.pantograph.renew();
    }

    /// Its bellows leak, or are mended; says whether they leak.
    pub const fn puncture(&mut self) -> bool {
        self.leaks = !self.leaks;
        self.leaks
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let spec = self.pantograph.spec;
        let to = if self.up && !self.leaks && !self.pantograph.spent() { spec.air.value() } else { 0.0 };
        let air = self.pantograph.air.value();
        self.pantograph.air = Pascals::new(air + (to - air) * DT / 1.5);
        let amps = self.drive();
        let (n, h) = Overhead::pieces(Seconds::new(DT));
        let v = MetersPerSecond::new(self.speed);
        let mut force = 0.0;
        for _ in 0..n {
            let at = Meters::new(self.at);
            let push = self.pantograph.step(&self.line, at, v, Amps::new(amps), h);
            self.line.step(&[(at, push)], h);
            self.at += self.speed * h.value();
            force += push.value() / f64::from(n);
            // EN 50317's 20 Hz, by a second-order filter.
            let w = core::f64::consts::TAU * 20.0;
            let r = &mut self.reading.push.0;
            self.slope += h.value() * (w * w * (push.value() - *r) - core::f64::consts::SQRT_2 * w * self.slope);
            *r += h.value() * self.slope;
        }
        self.at = libm::fmod(self.at, self.line.length().value());
        self.without = if force > 0.0 { 0.0 } else { self.without + DT };
        self.closed &= self.without < OPENS;
        self.read(amps);
    }

    /// Its motors and its brakes over a step; gives the current it draws, A.
    fn drive(&mut self) -> f64 {
        let (mass, power, pull, brakes) = TRAIN;
        let [rest, by, squared] = DRAG;
        let v = self.speed;
        let drag = if v > 0.0 { rest + by * v + squared * v * v } else { 0.0 };
        // It wants to be at the asked speed within two seconds.
        let wants = mass * (self.asked - v) / 2.0 + drag;
        let live = self.closed && self.pantograph.force().value() > 0.0;
        let most = if live { pull.min(power / v.max(1.0)) } else { 0.0 };
        let force = wants.clamp(-mass * brakes, most);
        self.speed = (v + DT * (force - drag) / mass).max(0.0);
        let (volts, passes) = LINE;
        if live { force.max(0.0) * v / passes / volts } else { 0.0 }
    }

    fn read(&mut self, amps: f64) {
        let (off, times, arc) = self.pantograph.lost();
        let lift = 1e3 * self.line.lift(Meters::new(self.at)).value();
        let mast = (0..self.line.spec.spans).map(|k| 1e3 * self.line.uplift(k).value()).fold(0.0, f64::max);
        let r = &mut self.reading;
        r.time += DT;
        r.road = (3.6 * self.speed, 3.6 * self.asked, r.road.2 + 1e-3 * DT * self.speed);
        r.wheels = self.speed / WHEEL * 30.0 / core::f64::consts::PI;
        let ease = DT / KEEPS;
        r.push.1 = r.push.0.min(r.push.1 + ease * (r.push.0 - r.push.1));
        r.push.2 = r.push.0.max(r.push.2 + ease * (r.push.0 - r.push.2));
        r.lift = (lift, mast.max(r.lift.1 * (1.0 - ease)));
        r.power = (r.power.0 + DT / 0.2 * (amps - r.power.0), r.power.1 + DT / 0.2 * (1e-3 * arc - r.power.1));
        r.lost = (times, off.value());
        r.strips = (
            1e3 * (self.pantograph.spec.strip.value() - self.pantograph.worn().value()),
            1e-5 * self.pantograph.air.value(),
        );
        r.closed = (self.closed, self.pantograph.force().value() > 0.0);
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

impl Default for Express {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
