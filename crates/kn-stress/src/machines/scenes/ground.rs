//! Scene M4 on the ground (plan 1.19): tractors and loaders side by side on one field of loam
//! ([`crate::machines::field`]), half tractors ploughing and stepping their groups under load, half loaders through
//! their converters dragging a blade.
//!
//! A field is ploughed in passes. A pass here is 12 s, 24 m at ploughing speed; at its end the scene lays a fresh field, between frames, so a frame's time never
//! holds the rebuild. The tractors step up a group 3 s into a pass plus their stagger, and back down 2 s later, every
//! 4 s, as the stand's fleet does every 2 s ([`super::fleet`]).

use std::time::Instant;

use kn_drivetrain::differential::Bias;

use super::Split;
use crate::machines::field::{Field, Kind, Plough};
use crate::save::part;

/// A pass, s.
const PASS: f64 = 12.0;
/// The first group step, s into a pass, before the stagger.
const FIRST: f64 = 3.0;
/// Between a step up and the step down after it, s.
const HALF: f64 = 2.0;

/// The field's state for the tests and the lab.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GroundReading {
    /// Time since the scene began, s.
    pub time: f64,
    /// The slowest and the fastest crank, rpm.
    pub rpm: (f64, f64),
    /// The slowest and the fastest machine, m/s.
    pub speed: (f64, f64),
    /// The least and the most drawbar pull, N.
    pub pull: (f64, f64),
    /// Group steps begun under load.
    pub shifts: u32,
    /// Passes begun.
    pub passes: u32,
    /// Whether every machine's reading is finite.
    pub finite: bool,
}

/// M4 on the ground.
pub struct Ground {
    field: Field,
    kinds: Vec<Kind>,
    /// Each machine's stagger in a step's period, s.
    phases: Vec<f64>,
    /// Time since the scene began, s.
    time: f64,
    shifts: u32,
    passes: u32,
    reading: GroundReading,
}

/// `k` of `n` as a fraction, for staggering.
fn share(k: usize, n: usize) -> f64 {
    let at = |x: usize| f64::from(u32::try_from(x).unwrap_or(u32::MAX));
    at(k) / at(n.max(1))
}

impl Ground {
    /// `tractors` tractors and `loaders` loaders, alternating across the field. `None` if a machine cannot be built.
    #[must_use]
    pub fn new(tractors: usize, loaders: usize) -> Option<Self> {
        let count = tractors + loaders;
        let mut kinds = Vec::with_capacity(count);
        for k in 0..tractors.max(loaders) {
            if k < tractors {
                kinds.push(Kind::tractor(Bias::Open, Plough::THREE));
            }
            if k < loaders {
                kinds.push(Kind::loader());
            }
        }
        let field = Field::new(&kinds)?;
        let phases = (0..count).map(|k| HALF * share(k, count)).collect();
        let reading = GroundReading { passes: 1, finite: true, ..GroundReading::default() };
        Some(Self { field, kinds, phases, time: 0.0, shifts: 0, passes: 1, reading })
    }

    /// The field, for reading and drawing.
    #[must_use]
    pub const fn field(&self) -> &Field {
        &self.field
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> GroundReading {
        self.reading
    }

    /// The group steps due this step: each tractor up a group `FIRST` s into the pass plus its stagger, down `HALF`
    /// s later, every `2 HALF` s.
    fn events(&mut self) {
        let dt = Field::dt();
        let (t0, t1) = (self.field.time(), self.field.time() + dt);
        let crossed = |at: f64| {
            let k = libm::floor((t1 - at) / (2.0 * HALF));
            k >= 0.0 && t0 - at < k * 2.0 * HALF
        };
        for (k, (kind, &phase)) in self.kinds.iter().zip(&self.phases).enumerate() {
            if kind.converter {
                continue;
            }
            if crossed(FIRST + phase) {
                self.field.shift(k, 1);
                self.shifts += 1;
            } else if crossed(FIRST + phase + HALF) {
                self.field.shift(k, -1);
                self.shifts += 1;
            }
        }
    }

    /// One 240 Hz step; the machines' share of its time and its whole, s.
    pub fn step(&mut self) -> (f64, f64) {
        let start = Instant::now();
        self.events();
        let events = start.elapsed().as_secs_f64();
        let (machines, total) = self.field.step_timed();
        self.time += Field::dt();
        let mut r = GroundReading {
            time: self.time,
            rpm: (f64::INFINITY, 0.0),
            speed: (f64::INFINITY, f64::NEG_INFINITY),
            pull: (f64::INFINITY, f64::NEG_INFINITY),
            shifts: self.shifts,
            passes: self.passes,
            finite: true,
        };
        for k in 0..self.kinds.len() {
            let m = self.field.reading(k);
            r.finite &= m.engine_rpm.is_finite() && m.speed.is_finite() && m.pull.is_finite();
            r.rpm = (r.rpm.0.min(m.engine_rpm), r.rpm.1.max(m.engine_rpm));
            r.speed = (r.speed.0.min(m.speed), r.speed.1.max(m.speed));
            r.pull = (r.pull.0.min(m.pull), r.pull.1.max(m.pull));
        }
        self.reading = r;
        (events + machines, events + total)
    }

    /// Lays a fresh field for the next pass, if this one is done. `false` if it could not be built.
    fn turn(&mut self) -> bool {
        if self.field.time() < PASS - 0.5 * Field::dt() {
            return true;
        }
        let Some(field) = Field::new(&self.kinds) else { return false };
        self.field = field;
        self.passes += 1;
        true
    }

    /// One 60 fps frame: four steps, timed (a new pass is laid before it, untimed).
    pub fn frame(&mut self) -> Split {
        let mut split = Split::default();
        if !self.turn() {
            self.reading.finite = false;
            return split;
        }
        for _ in 0..4 {
            let (machines, total) = self.step();
            split.machines += machines * 1e3;
            split.total += total * 1e3;
        }
        split
    }

    /// Its save: its field's and where it is in its schedule.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.field.save()?, (self.time, self.shifts, self.passes), self.reading), "the ground")
    }

    /// Reads [`Self::save`]'s bytes back into a scene of the same machines.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (field, at, reading): (Vec<u8>, _, _) = part::read(bytes, "the ground")?;
        self.field.load(&field)?;
        ((self.time, self.shifts, self.passes), self.reading) = (at, reading);
        Ok(())
    }
}
