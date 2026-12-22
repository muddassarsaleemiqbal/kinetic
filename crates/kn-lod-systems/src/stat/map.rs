//! An engine's compiled quasi-steady map (`lod-systems.md` §2.1, LOD2 and LOD3): its most torque at each speed and
//! its fuel flow over speed and load, swept from the engine's own model at load time and read here bilinearly.

use kn_units::{KilogramsPerSecond, NewtonMeters, RadiansPerSecond};

use super::ring::{count, index};

/// An engine's quasi-steady map.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineMap {
    speeds: Vec<f64>,
    most: Vec<f64>,
    /// Fuel flow, kg/s, row by speed, column by load from none to the most at that speed, evenly.
    fuel: Vec<f64>,
    loads: usize,
}

impl EngineMap {
    /// A map at rising `speeds` (at least two, from idle to the top), the `most` torque at each, and the fuel flow
    /// at each speed (rows) and `loads` even steps of load from none to the most (columns, at least two). `None` if
    /// the sizes disagree, or the speeds do not rise from more than nothing.
    #[must_use]
    pub fn new(
        speeds: &[RadiansPerSecond],
        most: &[NewtonMeters],
        loads: usize,
        fuel: &[KilogramsPerSecond],
    ) -> Option<Self> {
        let speeds: Vec<f64> = speeds.iter().map(|w| w.value()).collect();
        let rising = speeds.first().is_some_and(|&w| w > 0.0) && speeds.windows(2).all(|w| w.first() < w.get(1));
        let fits = speeds.len() >= 2 && most.len() == speeds.len() && loads >= 2 && fuel.len() == speeds.len() * loads;
        (rising && fits).then(|| Self {
            speeds,
            most: most.iter().map(|t| t.value()).collect(),
            fuel: fuel.iter().map(|f| f.value()).collect(),
            loads,
        })
    }

    /// Its idle speed, the map's lowest.
    #[must_use]
    pub fn idle(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speeds.first().copied().unwrap_or(0.0))
    }

    /// Its top speed, the map's highest.
    #[must_use]
    pub fn top(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speeds.last().copied().unwrap_or(0.0))
    }

    /// The most torque at speed `w` (held at the ends).
    #[must_use]
    pub fn most(&self, w: RadiansPerSecond) -> NewtonMeters {
        let (i, t) = self.place(w.value());
        let a = self.most.get(i).copied().unwrap_or(0.0);
        NewtonMeters::new(a + (self.most.get(i + 1).copied().unwrap_or(a) - a) * t)
    }

    /// The fuel flow at speed `w` and torque `torque` (load held between none and the most).
    #[must_use]
    pub fn fuel(&self, w: RadiansPerSecond, torque: NewtonMeters) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.read(&self.fuel, w, torque))
    }

    /// Whether `table` has a value at every point of its grid.
    pub(super) fn fits(&self, table: &[f64]) -> bool {
        table.len() == self.fuel.len()
    }

    /// `table`, laid out as its fuel flow is, at speed `w` and torque `torque`.
    pub(super) fn read(&self, table: &[f64], w: RadiansPerSecond, torque: NewtonMeters) -> f64 {
        let (i, t) = self.place(w.value());
        let most = self.most(w).value();
        let load = if most > 0.0 { kn_math::det::clamp(torque.value() / most, 0.0, 1.0) } else { 0.0 };
        let steps = count(self.loads - 1);
        let k = libm::floor(load * steps);
        let j = index(k).unwrap_or(0).min(self.loads - 2);
        let u = load * steps - count(j);
        let at = |r: usize, c: usize| table.get(r * self.loads + c).copied().unwrap_or(0.0);
        let row = |r: usize| at(r, j) + (at(r, j + 1) - at(r, j)) * u;
        let next = (i + 1).min(self.speeds.len() - 1);
        // Between two speeds what an engine burns or makes a radian is what goes evenly: friction and load each take theirs by the
        // turn, so the flow bends upward, and a chord across it reads 2 % too much at a light load.
        let speed = |r: usize| self.speeds.get(r).copied().unwrap_or(1.0);
        let (a, b) = (speed(i), speed(next));
        let (first, second) = (row(i) / a, row(next) / b);
        (first + (second - first) * t) * (a + (b - a) * t)
    }

    /// The interval of `w` in the speed axis and the fraction across it, held at the ends.
    fn place(&self, w: f64) -> (usize, f64) {
        let n = self.speeds.len();
        let k = self.speeds.partition_point(|&s| s <= w).saturating_sub(1).min(n - 2);
        let (a, b) = (self.speeds.get(k).copied().unwrap_or(0.0), self.speeds.get(k + 1).copied().unwrap_or(1.0));
        (k, kn_math::det::clamp((w - a) / (b - a), 0.0, 1.0))
    }
}
