//! A diesel's exhaust line on its machine (`machines-engines.md` §4): the catalysts and the filter of `kn-engine`'s
//! [`Aftertreatment`] with the controller that burns the filter clean, choking the engine by its back pressure and taking its
//! late fuel from the machine's own tank. The pipe to them from the turbocharger ([`Runner`]) takes the first heat of a cold
//! engine's exhaust, so they light later than they would beside it.
//!
//! Nothing here says when a filter is a nuisance: a machine worked hard keeps its own clean by its heat, one that only idles
//! never lights its catalyst and fills it, and a full one costs the engine its boost and its power through its back pressure.

use core::f64::consts::PI;

use kn_engine::engine::{Inputs, Outputs};
use kn_engine::exhaust::{Aftertreatment, DEF_FREEZES, Emissions, Regenerator, Runner, Treated};
use kn_math::det;
use kn_units::{
    CubicMeters, CubicMetersPerSecond, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, Seconds, SquareMeters,
};

use crate::DefTank;

/// The pipe's gas speed at its rating, m/s, its length and its wall, m (estimates of usual practice).
const PIPE: [f64; 3] = [70.0, 1.2, 0.0015];

/// The DEF tank's size for each cubic metre a second of exhaust, m³ (a tenth of the fuel tank's: some 16 litres on a 4.5 L engine).
const DEF: f64 = 0.027;

/// An engine's exhaust line.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ExhaustLine {
    /// The pipe before them.
    pub pipe: Runner,
    /// The catalysts, the filter and the silencer.
    pub parts: Aftertreatment,
    /// Their state.
    pub state: Treated,
    /// The controller that keeps the filter clean.
    pub control: Regenerator,
    /// The DEF its last catalyst is dosed from.
    pub def: DefTank,
    /// The hole it leaks by before the turbine: a blown manifold gasket, a crack.
    pub gap: SquareMeters,
}

impl ExhaustLine {
    /// A line for a diesel whose exhaust at its rating is `rated` at 700 K, clean and at `t`.
    #[must_use]
    pub fn diesel(rated: CubicMetersPerSecond, t: Kelvin) -> Self {
        let ([speed, length, wall], still) = (PIPE, Kelvin::STANDARD_AMBIENT);
        let bore = det::sqrt(4.0 * rated.value() / (PI * speed));
        Self {
            pipe: Runner::pipe(bore, length, wall, t.value()),
            parts: Aftertreatment::diesel(rated.value()),
            state: Treated::at(t.value()),
            control: Regenerator::default(),
            def: DefTank::full(CubicMeters::new(DEF * rated.value()), if t < still { t } else { still }),
            gap: SquareMeters::ZERO,
        }
    }

    /// Puts its back pressure and its leak on the engine for the step, and what its controller allows it for its DEF.
    pub fn feed(&self, i: &mut Inputs) {
        i.back_pressure = self.state.back_pressure;
        (i.exhaust_leak, i.fuel_limit) = (self.gap.value(), self.def.allows());
    }

    /// Steps it over `dt` behind an engine that gave `out` with `i` working on it; the late fuel it has injected.
    pub fn run(&mut self, i: &Inputs, out: &Outputs, dt: Seconds) -> KilogramsPerSecond {
        // It doses while its pump gets any that has thawed.
        let at = (i.p_ambient, if self.def.draws() { self.def.temperature().max(DEF_FREEZES + 1.0) } else { 0.0 });
        let e = &out.emissions;
        let temperature = self.pipe.step(e.flow, e.temperature, (i.t_ambient, 0.0), dt.value());
        let late = self.control.step(&self.parts, &mut self.state, &Emissions { temperature, ..*e }, at, dt.value());
        let warmth = |k: f64| Kelvin::new(k).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let engine = (i.omega > 0.0, warmth(i.t_coolant));
        self.def.step(KilogramsPerSecond::new(self.state.def), engine, warmth(i.t_ambient), dt);
        KilogramsPerSecond::new(late)
    }

    /// Fills its filter with soot to `held` for each cubic metre of it (kg/m³ is g/L).
    pub fn fill(&mut self, held: KilogramsPerCubicMeter) {
        self.state.soot = held.value().max(0.0) * self.volume();
    }

    /// The soot its filter holds, by the filter's volume; none without one.
    #[must_use]
    pub fn load(&self) -> KilogramsPerCubicMeter {
        let v = self.volume();
        KilogramsPerCubicMeter::new(if v > 0.0 { self.state.soot / v } else { 0.0 })
    }

    /// The share of the engine's soot its tailpipe gives: all of it without a filter, or past one that heat has cracked.
    #[must_use]
    pub fn past(&self) -> f64 {
        1.0 - self.parts.dpf.filter(|_| !self.state.broken).map_or(0.0, |f| f.efficiency)
    }

    fn volume(&self) -> f64 {
        self.parts.dpf.map_or(0.0, |f| f.volume)
    }
}
