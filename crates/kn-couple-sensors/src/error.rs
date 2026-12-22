//! What a sensor's channel makes of the true value it feels.
//!
//! The model is the one inertial sensors are specified by (IEEE Std 952-1997 and 1293-1998): a first-order lag at the
//! channel's bandwidth, a scale that is off by a fixed share, a bias that is off by a fixed amount from the day it was
//! switched on and wanders slowly (a first-order Gauss–Markov process), white noise given by its density, and an output
//! that clips at its range and moves by whole steps.

use kn_math::{det, noise};

/// A channel's grade, in its own unit `u` (m/s², rad/s).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grade {
    /// Its bandwidth, Hz: what is faster is lost.
    pub bandwidth: f64,
    /// The white noise's density, `u/√Hz` (one-sided, as datasheets give it).
    pub density: f64,
    /// The turn-on bias's spread, `u`.
    pub bias: f64,
    /// The spread the bias wanders over, `u`, and the time it takes to, s.
    pub wander: (f64, f64),
    /// The scale's spread, a share.
    pub scale: f64,
    /// The largest reading either way, `u`.
    pub range: f64,
    /// The output's step, `u`.
    pub step: f64,
}

/// One channel and where it stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Channel {
    /// Its grade.
    pub grade: Grade,
    seed: u64,
    /// Which of its sensor's channels it is.
    number: u64,
    /// The samples it has given.
    taken: u64,
    /// The lagged value, once it has one, and the wandering part of its bias.
    held: Option<f64>,
    wandered: f64,
}

/// The kinds of draw a channel makes.
const DRAWS: u64 = 4;

impl Channel {
    /// Channel `number` of the sensor whose draws come from `seed`, just switched on.
    #[must_use]
    pub fn new(grade: Grade, seed: u64, number: u64) -> Self {
        let mut channel = Self { grade, seed, number, taken: 0, held: None, wandered: 0.0 };
        channel.wandered = grade.wander.0 * channel.draw(2);
        channel
    }

    /// Its fixed bias: what it reads at rest with no noise, less its wander.
    #[must_use]
    pub fn bias(&self) -> f64 {
        self.grade.bias * noise::gaussian(self.seed, self.number, 0, 0)
    }

    /// Its scale's fixed error, a share.
    #[must_use]
    pub fn off_scale(&self) -> f64 {
        self.grade.scale * noise::gaussian(self.seed, self.number, 0, 1)
    }

    fn draw(&self, kind: u64) -> f64 {
        noise::gaussian(self.seed, self.number, self.taken, kind % DRAWS)
    }

    /// The reading of a value that has been `truth` over the last `dt` s.
    pub fn read(&mut self, truth: f64, dt: f64) -> f64 {
        self.taken += 1;
        let g = self.grade;
        let share = if g.bandwidth > 0.0 { 1.0 - det::exp(-core::f64::consts::TAU * g.bandwidth * dt) } else { 1.0 };
        let held = self.held.map_or(truth, |h| h + (truth - h) * share);
        self.held = Some(held);
        let (spread, time) = g.wander;
        if spread > 0.0 && time > 0.0 {
            let keeps = det::exp(-dt / time);
            self.wandered = self.wandered * keeps + spread * det::sqrt(1.0 - keeps * keeps) * self.draw(2);
        }
        // White over the band the samples hold, or the channel's own where that is less.
        let band = if g.bandwidth > 0.0 { det::min(0.5 / dt, g.bandwidth) } else { 0.5 / dt };
        let white = g.density * det::sqrt(band) * self.draw(3);
        let read = held * (1.0 + self.off_scale()) + self.bias() + self.wandered + white;
        let clipped = det::clamp(read, -g.range, g.range);
        if g.step > 0.0 { (clipped / g.step).round() * g.step } else { clipped }
    }
}
