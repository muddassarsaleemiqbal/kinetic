//! A wheel's speed, counted from the teeth that pass its pickup.
//!
//! It measures its own tone ring and never the road: a locked wheel reads nothing on a car that slides. A coil on a magnet
//! gives a voltage that grows with the teeth's speed, so below a crawl its signal drowns; an active one reads down to a
//! tooth or two a second (Bosch, *Automotive Handbook*, on wheel-speed sensors). A ring with a tooth broken off reads one
//! gap twice as long once a turn, which an anti-lock control takes for a wheel about to lock.

/// A tooth-period pickup.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pickup {
    /// The ring's teeth.
    pub teeth: u32,
    /// The slowest tooth frequency it sees, Hz.
    pub least: f64,
    /// Whether a tooth is broken off.
    pub broken: bool,
    /// The teeth passed since the ring's first, and how far the wheel has turned past the last of them, rad; the time since
    /// a tooth last passed, s; and its reading, rad/s.
    passed: u32,
    into: f64,
    waited: f64,
    speed: f64,
}

impl Pickup {
    /// A coil on a magnet by a ring of `teeth`.
    #[must_use]
    pub const fn coil(teeth: u32) -> Self {
        Self { teeth, least: 25.0, broken: false, passed: 0, into: 0.0, waited: 0.0, speed: 0.0 }
    }

    /// A Hall or magnetoresistive one.
    #[must_use]
    pub const fn active(teeth: u32) -> Self {
        Self { least: 1.0, ..Self::coil(teeth) }
    }

    /// Its reading, rad/s, never less than nothing: a plain pickup can't tell which way the wheel goes.
    #[must_use]
    pub const fn speed(&self) -> f64 {
        self.speed
    }

    /// Follows the wheel turning at `rate` over `dt` s.
    pub fn step(&mut self, rate: f64, dt: f64) -> f64 {
        let (gap, rate) = (core::f64::consts::TAU / f64::from(self.teeth.max(1)), rate.abs());
        let mut left = dt;
        // Tooth by tooth to the step's end; the first of the ring is the one that breaks.
        while rate > 0.0 && left > 0.0 {
            let time = (gap - self.into).max(0.0) / rate;
            if time > left {
                break;
            }
            left -= time;
            self.waited += time;
            // Counted and not read off the angle, whose rounding can put it back before the tooth just passed for ever.
            (self.passed, self.into) = ((self.passed + 1) % self.teeth.max(1), 0.0);
            if self.passed == 0 && self.broken {
                continue;
            }
            // One tooth's angle, however long the gap was.
            self.speed = gap / self.waited.max(1e-9);
            self.waited = 0.0;
        }
        self.waited += left;
        self.into += rate * left;
        // No tooth yet for longer than the last gap: it is no faster than that, and past its least it is lost.
        self.speed = self.speed.min(gap / self.waited.max(1e-9));
        if self.speed < self.least * gap {
            self.speed = 0.0;
        }
        self.speed
    }
}
