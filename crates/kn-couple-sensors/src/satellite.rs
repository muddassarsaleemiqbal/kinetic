//! A satellite receiver: its antenna's own place, wrong by as much as its class is, late, and lost under cover.
//!
//! What is left of the satellites' clocks, orbits and the air's delay moves slowly, over minutes, so a receiver standing
//! still wanders rather than trembles, and two readings a second apart agree far better than either is right (Misra and
//! Enge, *Global Positioning System*, 2nd ed., Ganga-Jamuna 2006, ch. 5 and 6). The error grows as satellites are hidden:
//! with fewer in view, and all to one side, by about the root of how many are missing. With corrections from a base
//! station the receiver counts the carrier's own waves and is right to a centimetre, once it has settled which wave it is on;
//! hidden, it has to settle that again.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};

use crate::error::{Channel, Grade};
use crate::inertial::Mount;

/// The satellites of all systems above the horizon under an open sky, and the fewest for a place and for a carrier fix.
const OPEN: f64 = 24.0;
const PLACE: f64 = 4.0;
const CARRIER: f64 = 6.0;
/// How long a carrier fix takes to settle, s, once corrections and satellites are there (tens of seconds; an estimate).
const SETTLES: f64 = 20.0;
/// A speed's error along each axis from the carrier's Doppler, m/s.
const DOPPLER: f64 = 0.03;

/// What corrects a receiver.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Class {
    /// Nothing: one to three metres.
    Alone,
    /// Another satellite's corrections: half a metre to a metre.
    Augmented,
    /// A base station's, by radio: one or two centimetres.
    Base,
}

/// What a fix rests on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Fix {
    /// Too few satellites: no place.
    None,
    /// The satellites' code.
    Code,
    /// The carrier's waves, not yet settled: some decimetres.
    Float,
    /// The carrier's waves.
    Carrier,
}

impl Fix {
    /// The spread of its error along each level axis and upward, m, under an open sky.
    fn spread(self, class: Class) -> [f64; 2] {
        match (self, class) {
            (Self::Carrier, _) => [0.008, 0.015],
            (Self::Float, _) => [0.2, 0.4],
            (_, Class::Alone) => [1.0, 2.0],
            _ => [0.4, 0.8],
        }
    }
}

/// What a receiver gives.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Report {
    /// Its fix; the rest is the last there was where it is [`Fix::None`].
    pub fix: Fix,
    /// The antenna's place (world), m.
    pub place: DVec3,
    /// Its velocity (world), m/s.
    pub velocity: DVec3,
}

/// A receiver and its antenna.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Receiver {
    /// Where its antenna is.
    pub mount: Mount,
    /// What corrects it.
    pub class: Class,
    /// The time between its fixes, s, and how late each is on its wires.
    pub every: f64,
    /// See [`Receiver::every`]; less than it.
    pub late: f64,
    since: f64,
    /// How long the carrier has been counted.
    settled: f64,
    drift: [Channel; 3],
    trembles: [Channel; 3],
    speeds: [Channel; 3],
    /// Worked out and not yet given.
    coming: Option<Report>,
    given: Report,
}

impl Receiver {
    /// A receiver giving `rate` fixes a second, each a tenth of a second late or as late as that rate lets it be.
    #[must_use]
    pub fn new(mount: Mount, class: Class, rate: f64, seed: u64) -> Self {
        let every = 1.0 / det::max(rate, 0.1);
        let three = |grade: Grade, from: u64| [0, 1, 2].map(|k| Channel::new(grade, seed, from + k));
        // Nine tenths of the error's spread wanders over five minutes; the rest is each fix's own.
        let slow = Grade { wander: (0.9, 300.0), range: f64::INFINITY, ..Grade::default() };
        let own = Grade { bias: 0.0, density: 1.0, range: f64::INFINITY, ..Grade::default() };
        Self {
            mount,
            class,
            every,
            late: det::min(0.1, 0.9 * every),
            since: 0.0,
            settled: 0.0,
            drift: three(slow, 0),
            trembles: three(own, 3),
            speeds: three(own, 6),
            coming: None,
            given: Report { fix: Fix::None, place: DVec3::ZERO, velocity: DVec3::ZERO },
        }
    }

    /// Its last report.
    #[must_use]
    pub const fn report(&self) -> Report {
        self.given
    }

    /// Follows a step of the world. `open` gives the share of the sky its antenna sees ([`sky`]) and whether it hears a
    /// base station, and is asked only as a fix is worked out; whether a new report came out.
    pub fn step(&mut self, world: &World, open: impl FnOnce() -> (f64, bool)) -> bool {
        self.since += world.settings().step.value();
        if self.since >= self.every * (1.0 - 1e-9) {
            let (share, heard) = open();
            self.work_out(world, share, heard);
            self.since = 0.0;
        }
        let due = self.since >= self.late * (1.0 - 1e-9);
        match self.coming {
            Some(report) if due => {
                (self.given, self.coming) = (report, None);
                true
            }
            _ => false,
        }
    }

    /// Works a fix out from where the antenna is.
    fn work_out(&mut self, world: &World, share: f64, heard: bool) {
        let Some((pose, velocity, _)) = self.mount.motion(world) else { return };
        let seen = OPEN * det::clamp(share, 0.0, 1.0);
        let counts = self.class == Class::Base && heard && seen >= CARRIER;
        self.settled = if counts { self.settled + self.every } else { 0.0 };
        let fix = match (seen >= PLACE, counts) {
            (false, _) => Fix::None,
            (_, true) if self.settled >= SETTLES => Fix::Carrier,
            (_, true) => Fix::Float,
            _ => Fix::Code,
        };
        let dt = self.every;
        // White over a fix's own band has the spread its density gives it: here a tenth of the whole and one.
        let unit = det::sqrt(2.0 * dt);
        let mut three = |k: usize| {
            let read = |c: &mut [Channel; 3]| c.get_mut(k).map_or(0.0, |c| c.read(0.0, dt));
            (read(&mut self.drift) + 0.436 * unit * read(&mut self.trembles), unit * read(&mut self.speeds))
        };
        let (x, y, z) = (three(0), three(1), three(2));
        if fix == Fix::None {
            self.coming = Some(Report { fix, ..self.given });
            return;
        }
        let fewer = det::sqrt(OPEN / seen);
        let [level, up] = fix.spread(self.class).map(|s| s * fewer);
        self.coming = Some(Report {
            fix,
            place: pose.position + DVec3::new(level * x.0, up * y.0, level * z.0),
            velocity: velocity + DVec3::new(x.1, y.1, z.1) * (DOPPLER * fewer),
        });
    }
}

/// The share of the sky the point `at` of `body` (in its axes) sees past the world's bodies, in 25 directions weighed by
/// the sky they stand for, from 10° up. Hills and trench walls that are ground and not bodies are the caller's to add.
#[must_use]
pub fn sky(world: &World, body: BodyId, at: DVec3) -> f64 {
    /// How far off a thing still hides a satellite, m.
    const FAR: f64 = 200.0;
    let Some(pose) = world.pose(body) else { return 0.0 };
    let from = pose.transform_point(at);
    let (mut open, mut all) = (0.0, 0.0);
    // Three rings and the top; each ring's weight its band of the sky, `Δ sin(elevation)`, over its eight.
    for (elevation, band, count) in [(20.0, 0.326, 8_u32), (42.0, 0.366, 8), (63.0, 0.226, 8), (90.0, 0.082, 1)] {
        let (up, out) = det::sin_cos(f64::to_radians(elevation));
        for k in 0..count {
            let (s, c) = det::sin_cos(core::f64::consts::TAU * f64::from(k) / f64::from(count));
            let to = from + DVec3::new(out * c, up, out * s) * FAR;
            let weight = band / f64::from(count);
            all += weight;
            if world.first_between(body, (from, to), kn_units::Meters::new(0.01), &[body]).is_none() {
                open += weight;
            }
        }
    }
    open / all
}
