//! The tank of urea water that a diesel's SCR catalyst is dosed from (DEF, ISO 22241-1: 32.5 % urea, `machines-engines.md` §4): it empties,
//! it freezes, and an engine left without it is held back.
//!
//! - **It freezes at −11 °C**, all at one heat, and takes 270 kJ to thaw a kilogram. Coolant through its pick-up thaws it once the engine is
//!   warm, from the pick-up out, so it can dose long before the last of its ice is gone.
//! - **It runs out.** Its engine's controller then takes a quarter of the torque after 36 hours, half after 100 and leaves only idling 4 hours
//!   later: the steps the EPA advises for off-road machines since August 2025 (EPA-420-F-25-011); before that an engine had 4 hours to idling.
//!   Frozen, it does not count against the engine, whose heat is on its way.
//!
//! The heat its coolant line and its walls pass are **estimates** (`docs/decisions.md` §1167).

use kn_units::{CubicMeters, Kelvin, KilogramsPerSecond, Seconds};

/// DEF's density, kg/m³, its heat, J/(kg·K), and what thawing it takes, J/kg.
const DEF: (f64, f64, f64) = (1_090.0, 3_400.0, 270e3);
/// Where it freezes, K.
const FREEZES: f64 = kn_engine::exhaust::DEF_FREEZES;
/// The share that must be thawed for its pump to draw.
const DRAWS: f64 = 0.05;
/// What its coolant line passes to it, and its walls from the air, W/K for a tank of 20 litres.
const PASSES: (f64, f64) = (8.0, 1.0);
/// The coolant's heat from which its valve lets any by, K.
const VALVE: f64 = 333.0;
/// The hours without it at which the engine is held to each share of its rack.
const HOLDS: [(f64, f64); 3] = [(36.0, 0.75), (100.0, 0.50), (104.0, 0.15)];

/// A DEF tank.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DefTank {
    /// What it holds full.
    pub capacity: CubicMeters,
    /// What is in it, kg.
    mass: f64,
    /// Its heat over its freezing point while it is all one, J/kg, and less than none as ice.
    heat: f64,
    /// How long its engine has run without it, s.
    without: f64,
}

impl DefTank {
    /// A full tank of `capacity` at `t`.
    #[must_use]
    pub fn full(capacity: CubicMeters, t: Kelvin) -> Self {
        let mut tank = Self { capacity, mass: DEF.0 * capacity.value(), heat: 0.0, without: 0.0 };
        tank.soak(t);
        tank
    }

    /// Left standing at `t` until it is as warm as that.
    pub fn soak(&mut self, t: Kelvin) {
        let (_, c, melts) = DEF;
        let over = c * (t.value() - FREEZES);
        self.heat = if over > 0.0 { melts + over } else { 0.5 * over };
    }

    /// Its heat, K.
    #[must_use]
    pub fn temperature(&self) -> f64 {
        let (_, c, melts) = DEF;
        FREEZES + if self.heat < 0.0 { 2.0 * self.heat / c } else { (self.heat - melts).max(0.0) / c }
    }

    /// The share of it that is thawed.
    #[must_use]
    pub fn thawed(&self) -> f64 {
        (self.heat / DEF.2).clamp(0.0, 1.0)
    }

    /// How full it is.
    #[must_use]
    pub fn level(&self) -> f64 {
        self.mass / (DEF.0 * self.capacity.value()).max(1e-9)
    }

    /// Fills it to `level`, 0 to 1, with DEF as warm as what is in it; one that is filled counts its hours anew.
    pub fn fill(&mut self, level: f64) {
        self.mass = level.clamp(0.0, 1.0) * DEF.0 * self.capacity.value();
    }

    /// Whether its pump gets any.
    #[must_use]
    pub fn draws(&self) -> bool {
        self.mass > 0.0 && self.thawed() > DRAWS
    }

    /// The hours its engine has run without it.
    #[must_use]
    pub const fn hours(&self) -> f64 {
        self.without / 3_600.0
    }

    /// Lets `hours` more go by without it.
    pub fn go_without(&mut self, hours: f64) {
        self.fill(0.0);
        self.without += 3_600.0 * hours.max(0.0);
    }

    /// The most of its rack that its engine is allowed.
    #[must_use]
    pub fn allows(&self) -> f64 {
        HOLDS.iter().filter(|(from, _)| self.hours() >= *from).map(|(_, share)| *share).fold(1.0, f64::min)
    }

    /// `dt` of `dosed` drawn from it beside a `running` engine whose coolant is at `coolant`, in air at `air`.
    pub fn step(&mut self, dosed: KilogramsPerSecond, (running, coolant): (bool, Kelvin), air: Kelvin, dt: Seconds) {
        let (dt, size) = (dt.value(), self.capacity.value() / 0.020);
        self.mass = (self.mass - dosed.value().max(0.0) * dt).max(0.0);
        self.without = if self.mass > 0.0 {
            0.0
        } else if running {
            self.without + dt
        } else {
            self.without
        };
        let line = if running && coolant.value() > VALVE { PASSES.0 * size } else { 0.0 };
        let t = self.temperature();
        // Its coolant valve shuts once it is warm: hot urea breaks down.
        let line = if t > 298.0 { 0.0 } else { line };
        let gets = line * (coolant.value() - t) + PASSES.1 * size * (air.value() - t);
        // An empty tank still has its walls.
        self.heat += gets * dt / self.mass.max(1.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOUR: Seconds = Seconds::new(1.0);

    fn celsius(t: f64) -> Kelvin {
        Kelvin::from_celsius(t).unwrap()
    }

    /// A night at −20 °C freezes it. The engine warm, it doses within twenty minutes, an hour before the last ice is gone: a machine is
    /// certified to dose within 70 minutes of a start in the cold.
    #[test]
    fn frozen_it_thaws_from_its_pick_up() {
        let mut tank = DefTank::full(CubicMeters::new(0.020), celsius(-20.0));
        assert!(!tank.draws() && (tank.temperature() - 253.15).abs() < 1e-9);
        let (mut draws, mut clear) = (None, None);
        for k in 0..4 * 3_600 {
            tank.step(KilogramsPerSecond::new(0.0), (true, celsius(85.0)), celsius(-20.0), HOUR);
            let minutes = f64::from(k) / 60.0;
            draws = draws.or(tank.draws().then_some(minutes));
            clear = clear.or((tank.thawed() >= 1.0).then_some(minutes));
        }
        let (draws, clear) = (draws.unwrap(), clear.unwrap());
        println!("doses after {draws:.0} minutes, thawed after {clear:.0}");
        assert!((5.0..70.0).contains(&draws) && clear > draws + 60.0);
        assert!(tank.temperature() < 300.0, "its valve shuts: {}", tank.temperature());
    }

    /// Dry, it holds its engine back in steps, and lets go once it is filled.
    #[test]
    fn dry_it_holds_its_engine_back() {
        let mut tank = DefTank::full(CubicMeters::new(0.020), celsius(20.0));
        let run = |tank: &mut DefTank| {
            tank.step(KilogramsPerSecond::new(1e-3), (true, celsius(85.0)), celsius(20.0), HOUR);
        };
        run(&mut tank);
        assert!(tank.draws() && (tank.allows() - 1.0).abs() < 1e-12 && tank.level() < 1.0);
        for (hours, share) in [(30.0, 1.0), (10.0, 0.75), (61.0, 0.5), (5.0, 0.15)] {
            tank.go_without(hours);
            run(&mut tank);
            assert!((tank.allows() - share).abs() < 1e-12, "{} h: {}", tank.hours(), tank.allows());
        }
        tank.fill(0.5);
        run(&mut tank);
        assert!((tank.allows() - 1.0).abs() < 1e-12);
    }
}
