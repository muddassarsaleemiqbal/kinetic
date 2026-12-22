//! A thunderstorm crossing the town (`lod.md` §5.1, L4): its cell moves east over the streets and back, and every two
//! seconds a strike near its middle flashes over the nearest line, one in three between the three phases, the rest
//! from a phase to earth.

use super::street::Flash;
use crate::Rng;

/// Steps between strikes, 2 s; the cell's speed, m/s (30 km/h, a common thunderstorm's), and how far from its middle it
/// strikes, m.
pub(super) const EVERY: u64 = 480;
const SPEED: f64 = 8.3;
const SPREAD: f64 = 1500.0;

/// The storm.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Storm {
    rng: Rng,
    /// Half the town's width it crosses, m.
    half: f64,
}

/// A strike's flashover: which flash point, and whether across all three phases.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Strike {
    pub(super) flash: usize,
    pub(super) bolted: bool,
}

impl Storm {
    pub(super) const fn new(seed: u64, half: f64) -> Self {
        Self { rng: Rng::new(seed ^ 0x5707), half }
    }

    /// Its middle at `t` seconds, east and north, m: east and west across the town, drifting north and back slower.
    fn middle(&self, t: f64) -> (f64, f64) {
        let sweep = |x: f64| {
            let period = 4.0 * self.half;
            (((x + self.half).rem_euclid(period)) - 2.0 * self.half).abs() - self.half
        };
        (sweep(SPEED * t), sweep(0.3 * SPEED * t))
    }

    /// The strike at step `step`, `t` seconds in, if one lands then, on the nearest of `flashes`.
    pub(super) fn strike(&mut self, step: u64, t: f64, flashes: &[Flash]) -> Option<Strike> {
        if step % EVERY != EVERY / 2 {
            return None;
        }
        let (east, north) = self.middle(t);
        let at = (east + self.rng.range(-SPREAD, SPREAD), north + self.rng.range(-SPREAD, SPREAD));
        let bolted = self.rng.chance(1.0 / 3.0);
        let far = |f: &Flash| (f.at.0 - at.0).powi(2) + (f.at.1 - at.1).powi(2);
        let nearest = flashes.iter().enumerate().min_by(|(_, a), (_, b)| far(a).total_cmp(&far(b)));
        nearest.map(|(flash, _)| Strike { flash, bolted })
    }
}
