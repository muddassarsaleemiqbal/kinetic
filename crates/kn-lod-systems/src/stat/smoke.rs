//! A far diesel's black smoke (`lod-systems.md` §2.1, §4.1): the soot its own burning makes at the air it gets, and its
//! turbocharger's lag, so that a truck far up a hill puffs as it takes its load and clears as its boost comes.
//!
//! The excess air at each speed and load is swept from the engine as its fuel is, with its boost there. While the boost lags
//! the load's, the charge is that much thinner and the excess air falls with it, `λ = λ_ss p / p_ss` (speed density:
//! Heywood, *Internal Combustion Engine Fundamentals*, §2.10), down to where its pump holds its fuel back; the soot is the
//! engine's own law of `λ`.

use kn_units::{KilogramsPerSecond, NewtonMeters, RadiansPerSecond, Seconds};

use super::{EngineMap, count, index};

/// What makes an engine smoke, over its [`EngineMap`]'s grid.
#[derive(Clone, Debug, PartialEq)]
pub struct SmokeMap {
    /// The excess air ratio and the boost, absolute over the ambient pressure, where each is settled.
    lambda: Vec<f64>,
    boost: Vec<f64>,
    /// The soot a kilogram of fuel makes at even steps of excess air from none.
    soot: Vec<f64>,
    step: f64,
    /// The least excess air its pump lets it burn at.
    least: f64,
    lag: f64,
}

impl SmokeMap {
    /// The smoke of the engine of `map`: its settled excess air `lambda` and boost `boost` (absolute over ambient) laid out as
    /// the map's fuel flow is, the soot a kilogram of its fuel makes at every `step` of excess air from none, the `least` it
    /// is let burn at, and its boost's time constant `lag`. `None` where they do not fit.
    #[must_use]
    pub fn new(
        map: &EngineMap,
        [lambda, boost]: [Vec<f64>; 2],
        (soot, step): (Vec<f64>, f64),
        least: f64,
        lag: Seconds,
    ) -> Option<Self> {
        let fits = map.fits(&lambda) && map.fits(&boost) && soot.len() >= 2 && step > 0.0 && lag.value() > 0.0;
        fits.then(|| Self { lambda, boost, soot, step, least, lag: lag.value() })
    }

    /// The soot a kilogram of fuel makes at `lambda`.
    fn made(&self, lambda: f64) -> f64 {
        let x = (lambda / self.step).clamp(0.0, count(self.soot.len() - 1));
        let k = index(libm::floor(x)).unwrap_or(0).min(self.soot.len() - 2);
        let at = |k: usize| self.soot.get(k).copied().unwrap_or(0.0);
        at(k) + (at(k + 1) - at(k)) * (x - count(k))
    }
}

/// How a vehicle's engine is blown and smokes.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Puff {
    /// Its boost, absolute over the ambient pressure; read as one where less.
    pub boost: f64,
    /// The soot going out of its exhaust.
    pub soot: KilogramsPerSecond,
}

impl Puff {
    /// It `h` on, the engine of `map` at speed and torque `at` burning `flow`.
    #[must_use]
    pub fn after(
        self,
        smoke: &SmokeMap,
        map: &EngineMap,
        (w, torque): (RadiansPerSecond, NewtonMeters),
        (flow, h): (KilogramsPerSecond, Seconds),
    ) -> Self {
        let settled = map.read(&smoke.boost, w, torque).max(1.0);
        let boost = settled + (self.boost.max(1.0) - settled) * libm::exp(-h.value() / smoke.lag);
        let lambda = (map.read(&smoke.lambda, w, torque) * boost / settled).max(smoke.least);
        Self { boost, soot: flow * smoke.made(lambda) }
    }
}
