//! An engine's compiled quasi-steady map (`lod-systems.md` §2.1, LOD2 and LOD3): its most torque at each speed and
//! its fuel flow over speed and load, swept from the engine's own model at load time and read here bilinearly.

use kn_units::{KilogramsPerCubicMeter, KilogramsPerSecond, NewtonMeters, RadiansPerSecond};

use super::ring::{count, index};

/// The most torque over the map's own that dense cold air can lend an engine.
const DENSEST: f64 = 1.3;

/// An engine's quasi-steady map.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineMap {
    speeds: Vec<f64>,
    most: Vec<f64>,
    /// Fuel flow, kg/s, row by speed, column by load from none to the most at that speed, evenly.
    fuel: Vec<f64>,
    loads: usize,
    /// What thinner air leaves of its most torque, where that was swept.
    thin: Option<Thin>,
}

/// An engine's most torque in thinner air than its map's.
#[derive(Clone, Debug, PartialEq)]
struct Thin {
    /// The air its map was swept in, and the thinner air, kg/m³.
    air: [f64; 2],
    /// The most torque there at each of the map's speeds.
    most: Vec<f64>,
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
            thin: None,
        })
    }

    /// It, swept in air of density `air`, giving only `most` at its speeds in thinner air of density `thinner`: between and
    /// beyond the two its most torque goes evenly with density, as an engine that draws its own air loses it (Gagg &
    /// Ferrar, *SAE Journal* 34, 1934) and a turbocharged one hardly does. `None` if the sizes or densities do not fit.
    #[must_use]
    pub fn breathing(
        self,
        (air, thinner): (KilogramsPerCubicMeter, KilogramsPerCubicMeter),
        most: &[NewtonMeters],
    ) -> Option<Self> {
        let fits = most.len() == self.speeds.len() && thinner.value() > 0.0 && air.value() > thinner.value();
        let most = most.iter().map(|t| t.value()).collect();
        fits.then(|| Self { thin: Some(Thin { air: [air.value(), thinner.value()], most }), ..self })
    }

    /// `count` of this engine on one shaft.
    #[must_use]
    pub fn ganged(&self, count: f64) -> Self {
        let times = |of: &[f64]| of.iter().map(|x| x * count).collect();
        let thin = self.thin.as_ref().map(|t| Thin { air: t.air, most: times(&t.most) });
        Self { speeds: self.speeds.clone(), most: times(&self.most), fuel: times(&self.fuel), loads: self.loads, thin }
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

    /// The most torque at speed `w` breathing air of density `air`: the map's own where no thinner air was swept.
    #[must_use]
    pub fn most_in(&self, w: RadiansPerSecond, air: KilogramsPerCubicMeter) -> NewtonMeters {
        let most = self.most(w);
        let Some(Thin { air: [swept, thinner], most: there }) = &self.thin else { return most };
        let (i, t) = self.place(w.value());
        let a = there.get(i).copied().unwrap_or(0.0);
        let thin = a + (there.get(i + 1).copied().unwrap_or(a) - a) * t;
        let most = most.value();
        NewtonMeters::new((most + (thin - most) * (swept - air.value()) / (swept - thinner)).max(0.0))
    }

    /// The fuel flow at speed `w` and torque `torque` (none less than its flow at no load). Thin air does not change what a
    /// torque burns by more than a hundredth or two, so the one map serves every height.
    #[must_use]
    pub fn fuel(&self, w: RadiansPerSecond, torque: NewtonMeters) -> KilogramsPerSecond {
        // Between two speeds the fuel a radian is what goes evenly: friction and load each take theirs by the turn, so
        // the flow bends upward, and a chord across it reads 2 % too much at a light load.
        let ((i, t), [here, next]) = self.rows(&self.fuel, w, torque);
        let speed = |r: usize| self.speeds.get(r).copied().unwrap_or(1.0);
        let (a, b) = (speed(i), speed(i + 1));
        let (first, second) = (here / a, next / b);
        KilogramsPerSecond::new((first + (second - first) * t) * (a + (b - a) * t))
    }

    /// Whether `table` has a value at every point of its grid.
    pub(super) fn fits(&self, table: &[f64]) -> bool {
        table.len() == self.fuel.len()
    }

    /// `table`, laid out as its fuel flow is, at speed `w` and torque `torque`.
    pub(super) fn read(&self, table: &[f64], w: RadiansPerSecond, torque: NewtonMeters) -> f64 {
        let ((_, t), [here, next]) = self.rows(table, w, torque);
        here + (next - here) * t
    }

    /// Where speed `w` lies between the map's, and `table` at the two either side of it at torque `torque`.
    fn rows(&self, table: &[f64], w: RadiansPerSecond, torque: NewtonMeters) -> ((usize, f64), [f64; 2]) {
        let (i, t) = self.place(w.value());
        let most = self.most(w).value();
        let load = if most > 0.0 { kn_math::det::clamp(torque.value() / most, 0.0, DENSEST) } else { 0.0 };
        let steps = count(self.loads - 1);
        let k = libm::floor(load * steps);
        let j = index(k).unwrap_or(0).min(self.loads - 2);
        let u = load * steps - count(j);
        let at = |r: usize, c: usize| table.get(r * self.loads + c).copied().unwrap_or(0.0);
        let row = |r: usize| at(r, j) + (at(r, j + 1) - at(r, j)) * u;
        ((i, t), [row(i), row((i + 1).min(self.speeds.len() - 1))])
    }

    /// The interval of `w` in the speed axis and the fraction across it, held at the ends.
    fn place(&self, w: f64) -> (usize, f64) {
        let n = self.speeds.len();
        let k = self.speeds.partition_point(|&s| s <= w).saturating_sub(1).min(n - 2);
        let (a, b) = (self.speeds.get(k).copied().unwrap_or(0.0), self.speeds.get(k + 1).copied().unwrap_or(1.0));
        (k, kn_math::det::clamp((w - a) / (b - a), 0.0, 1.0))
    }
}
