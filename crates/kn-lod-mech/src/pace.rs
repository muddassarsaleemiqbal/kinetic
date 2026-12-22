//! How often a machine in a world of its own is stepped (`docs/design/lod-mechanical.md` §7): every tick of the 240 Hz
//! master clock near by, every fourth or eighth farther off, its steps staggered among the ticks by its id so that a
//! crowd's fall evenly on them, and brought up to the clock before anything meets it.

use kn_physics::World;
use kn_units::Seconds;

/// The master clock's rate, Hz.
const RATE: u32 = 240;
/// How far two machines' guards reach past their own boxes: a tick count's travel at their fastest, and m.
const TICKS: u32 = 8;
const ROOM: f64 = 2.0;

/// A machine's own clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Pace {
    /// Its persistent id: which of the ticks its steps fall on.
    id: u64,
    every: u64,
    /// The tick its state stands at.
    at: u64,
}

impl Pace {
    /// Machine `id`'s, its state at tick `now`, stepped on every tick.
    #[must_use]
    pub const fn new(id: u64, now: u64) -> Self {
        Self { id, every: 1, at: now }
    }

    /// Steps it on every `ticks`th tick from now on (1 for none).
    pub fn every(&mut self, ticks: u32) {
        self.every = u64::from(ticks.max(1));
    }

    /// The tick its state stands at.
    #[must_use]
    pub const fn at(&self) -> u64 {
        self.at
    }

    /// The step that brings it to tick `now`, where one falls due there, its clock moved on by it.
    pub fn due(&mut self, now: u64) -> Option<Seconds> {
        if now % self.every == self.id % self.every { self.catch_up(now) } else { None }
    }

    /// The step that brings it to tick `now` whether one is due or not, its clock moved on by it: before it is stepped
    /// more often, or anything meets it. `None` where it is there already.
    pub fn catch_up(&mut self, now: u64) -> Option<Seconds> {
        let behind = u32::try_from(now.checked_sub(self.at)?).ok().filter(|&n| n > 0)?;
        self.at = now;
        Some(Seconds::new(f64::from(behind) / f64::from(RATE)))
    }
}

/// Whether two machines may meet before the slower's next step falls due, their boxes grown by what their fastest point
/// goes in eight ticks and two metres more: they are then both stepped on every tick, and may be joined.
#[must_use]
pub fn guards_meet(a: &World, b: &World) -> bool {
    let Some((a, b)) = a.extent().zip(b.extent()) else { return false };
    let reach = (a.speed + b.speed) * f64::from(TICKS) / f64::from(RATE);
    a.near(&b, reach + 2.0 * ROOM)
}

#[cfg(test)]
mod tests;
