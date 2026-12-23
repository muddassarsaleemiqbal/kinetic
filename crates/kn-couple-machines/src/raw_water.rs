//! The sea water that cools a boat's engine (`docs/catalogue/marine.md`, `through_hull`; `machines-engines.md` §5): in by a fitting through
//! the hull and its seacock, through a strainer to a pump with a rubber impeller, and through the exchanger that stands in the radiator's
//! place ([`super::Cooling::sea`]).
//!
//! The impeller's vanes sweep the same water every turn, so it gives what the crank asks until the way in will not let it by: what the hull
//! fitting, the seacock, the strainer and the hose lose, `K Q²`, is no more than the suction the vanes hold, and past that the flow stays at
//! `√(p / K)` however fast the engine turns. So a seacock half shut or a bag over the strainer costs nothing at an idle and boils an engine
//! at speed.
//!
//! Its rubber rubs in its bronze and is wet and cooled only by the water it pumps. Dry, it heats by its own friction until the vanes come
//! off, in a minute or two, and an impeller without vanes pumps nothing when the seacock is opened again.
//!
//! **The fitting.** Plain brass gives its zinc up to sea water and leaves a sponge of copper that bears nothing. The Marine Accident
//! Investigation Branch measured it at 0.56 mm a year evenly and 1.275 mm a year in plugs, through the 1.7 mm that is left at a thread's
//! root, on a fishing boat whose inlet broke off at its flange after sixteen months (*Random Harvest*, report of 2005). [`SkinFitting`] bends as
//! a thin tube of the wall it has left, `M = σ π r² t`, so it looks whole until somebody leans on it, and then the sea comes in by its bore.

use kn_math::det;
use kn_units::{
    CubicMeters, CubicMetersPerSecond, JoulesPerKelvin, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, Meters,
    MetersPerSecond, NewtonMeters, Pascals, RadiansPerSecond, Seconds, WattsPerKelvin,
};

/// Sea water's specific heat, J/(kg·K).
const HEAT: f64 = 3_990.0;
/// The share of the water's heat capacity that cools the vanes as it goes by (estimate).
const BATHES: f64 = 0.2;
/// How fast vanes too hot come off, 1/s: all of them in some ten seconds (estimate).
const SHEDS: f64 = 0.1;

/// How it is built.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RawWaterSpec {
    /// The bore of the hull's fitting and its seacock.
    pub bore: Meters,
    /// What the way in loses, in heads of the speed in that bore: the fitting, cock and hose, and the clean strainer.
    pub losses: [f64; 2],
    /// What the impeller sweeps in a turn of the crank.
    pub sweeps: CubicMeters,
    /// The most suction its vanes hold.
    pub holds: Pascals,
    /// Its rubber: the torque it rubs with, what it and the bronze round it hold, its loss to the air, and where its vanes let go.
    pub rubber: (NewtonMeters, JoulesPerKelvin, WattsPerKelvin, Kelvin),
}

impl RawWaterSpec {
    /// A 130 kW diesel's: 38 mm of bore and 45 mL a turn, some 100 L/min at 2,200 rpm.
    #[must_use]
    pub fn diesel() -> Option<Self> {
        Some(Self {
            bore: Meters::new(0.038),
            losses: [6.0, 4.0],
            sweeps: CubicMeters::new(4.5e-5),
            holds: Pascals::new(3.0e4),
            rubber: (
                NewtonMeters::new(1.5),
                JoulesPerKelvin::new(400.0),
                WattsPerKelvin::new(1.5),
                Kelvin::from_celsius(120.0)?,
            ),
        })
    }
}

/// The way in for a boat's cooling water, and its pump.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RawWater {
    /// How it is built.
    pub spec: RawWaterSpec,
    /// How far its seacock is open, shut at none.
    pub seacock: f64,
    /// The share of its strainer that weed or a bag covers.
    pub covered: f64,
    /// The share of its impeller's vanes left.
    pub vanes: f64,
    /// Its rubber's temperature.
    pub rubber: Kelvin,
    flow: f64,
}

impl RawWater {
    /// A sound one, open, at `start`.
    #[must_use]
    pub const fn new(spec: RawWaterSpec, start: Kelvin) -> Self {
        Self { spec, seacock: 1.0, covered: 0.0, vanes: 1.0, rubber: start, flow: 0.0 }
    }

    /// The most that the way in lets by, in water of `density`: `√(p / K)`.
    #[must_use]
    pub fn admits(&self, density: KilogramsPerCubicMeter) -> CubicMetersPerSecond {
        let (open, bare) = (det::clamp(self.seacock, 0.0, 1.0), det::clamp(1.0 - self.covered, 0.0, 1.0));
        if open * bare <= 0.0 {
            return CubicMetersPerSecond::ZERO;
        }
        let bore = self.spec.bore.value();
        let area = core::f64::consts::FRAC_PI_4 * bore * bore;
        let [way, strainer] = self.spec.losses;
        // A cock part shut speeds the water up by what it shuts, and loses that head once more.
        let heads = way + (1.0 / (open * open) - 1.0) + strainer / (bare * bare);
        CubicMetersPerSecond::new(area * det::sqrt(2.0 * self.spec.holds.value() / (density.value() * heads)))
    }

    /// Turns the pump with the crank at `omega` for `dt`, its fitting in water of `density` at `temperature`, or out of it with none; what it
    /// sends through the exchanger.
    pub fn turn(
        &mut self,
        omega: RadiansPerSecond,
        water: Option<(KilogramsPerCubicMeter, Kelvin)>,
        dt: Seconds,
    ) -> KilogramsPerSecond {
        let asks = omega.value().abs() * self.spec.sweeps.value() * self.vanes / core::f64::consts::TAU;
        let (torque, holds, airs, fails) = self.spec.rubber;
        self.flow = water.map_or(0.0, |(density, _)| det::min(asks, self.admits(density).value()) * density.value());
        let bath = water.map_or(self.rubber, |(_, t)| t).value();
        let cools = airs.value() + BATHES * HEAT * self.flow;
        let rubs = torque.value() * omega.value().abs() * self.vanes;
        // Implicit in its own cooling, which the water makes quick.
        let share = dt.value() / holds.value();
        let warm = (self.rubber.value() + share * (rubs + cools * bath)) / (1.0 + share * cools);
        self.rubber = Kelvin::new(warm).unwrap_or(self.rubber);
        if self.rubber.value() > fails.value() {
            self.vanes = det::max(self.vanes - SHEDS * dt.value(), 0.0);
        }
        KilogramsPerSecond::new(self.flow)
    }

    /// What it sends now.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }
}

/// A fitting through a hull under water.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SkinFitting {
    /// Its bore, and the wall it has at its thread's root when new.
    pub size: [Meters; 2],
    /// Its metal's strength.
    pub strength: Pascals,
    /// How much of it sea water eats in a second.
    pub eats: MetersPerSecond,
    /// How deep it is eaten.
    pub eaten: Meters,
}

impl SkinFitting {
    /// A new one of `bore`, of 60/40 leaded brass, that is eaten evenly.
    #[must_use]
    pub fn brass(bore: Meters) -> Self {
        let year = Seconds::from_hours(8_766.0).value();
        Self {
            size: [bore, Meters::new(1.7e-3)],
            strength: Pascals::new(3.5e8),
            eats: MetersPerSecond::new(0.56e-3 / year),
            eaten: Meters::ZERO,
        }
    }

    /// Leaves it in the water for `time`.
    pub fn stand(&mut self, time: Seconds) {
        let deep = self.eaten.value() + self.eats.value() * time.value();
        self.eaten = Meters::new(det::min(deep, self.size[1].value()));
    }

    /// The bending at its flange it breaks off at.
    #[must_use]
    pub fn bears(&self) -> NewtonMeters {
        let [bore, wall] = self.size.map(Meters::value);
        let (left, radius) = (wall - self.eaten.value(), 0.5 * (bore + wall));
        NewtonMeters::new(self.strength.value() * core::f64::consts::PI * radius * radius * left)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SEA: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1_025.0);

    fn fresh() -> RawWater {
        RawWater::new(RawWaterSpec::diesel().unwrap(), Kelvin::from_celsius(15.0).unwrap())
    }

    /// Runs it for `seconds` at `omega` rad/s; what it sends then, kg/s.
    fn runs(raw: &mut RawWater, omega: f64, seconds: u32) -> f64 {
        let bath = Kelvin::from_celsius(15.0).unwrap();
        for _ in 0..240 * seconds {
            let _ = raw.turn(RadiansPerSecond::new(omega), Some((SEA, bath)), Seconds::new(1.0 / 240.0));
        }
        raw.flow().value()
    }

    /// By hand: 45 mL a turn at 2,200 rpm (230.4 rad/s) is 1.65 L/s, 1.69 kg/s; 38 mm of bore (1,134 mm²) with ten heads lost lets by
    /// `1.134e-3 √(2 · 30,000 / (1,025 · 10))` = 2.74 L/s, so it gives what is asked. Four fifths of the strainer covered it is 106 heads and
    /// 0.843 L/s, half of what the engine asks at speed and more than the 0.54 it asks at 720 rpm.
    #[test]
    fn a_covered_strainer_starves_it_at_speed_and_not_at_an_idle() {
        let mut raw = fresh();
        assert!((runs(&mut raw, 230.4, 1) / 1.691 - 1.0).abs() < 1e-3);
        assert!((raw.admits(SEA).value() / 2.744e-3 - 1.0).abs() < 2e-3);
        raw.covered = 0.8;
        assert!((runs(&mut raw, 230.4, 1) / (1.025 * 0.843) - 1.0).abs() < 2e-3);
        assert!((runs(&mut raw, 75.4, 1) / (1.025 * 0.54) - 1.0).abs() < 2e-3);
    }

    /// Its seacock shut, it rubs with 1.5 N·m at 230.4 rad/s, 346 W into 400 J/K: 105 K in 2 min 40 s with what the air takes, and then its
    /// vanes are off within ten seconds. Opened again it sends nothing.
    #[test]
    fn dry_its_impeller_burns_its_vanes_off() {
        let mut raw = fresh();
        let _ = runs(&mut raw, 230.4, 600);
        assert!(raw.vanes == 1.0 && raw.rubber.to_celsius() < 16.0);
        raw.seacock = 0.0;
        let _ = runs(&mut raw, 230.4, 100);
        assert_eq!(raw.vanes, 1.0);
        let _ = runs(&mut raw, 230.4, 100);
        assert!(raw.vanes == 0.0, "{} {}", raw.vanes, raw.rubber.to_celsius());
        raw.seacock = 1.0;
        assert_eq!(runs(&mut raw, 230.4, 1), 0.0);
    }

    /// New, 38 mm of bore bears `350e6 π 0.01985² 1.7e-3` = 736 N·m, more than anybody puts on it. Eaten in plugs it is through in sixteen
    /// months, as the boat's was; evenly, in three years, and a hand's 100 N·m has it off 0.23 mm sooner, after two years and seven months.
    #[test]
    fn a_brass_fitting_holds_for_years_and_then_breaks_off() {
        let months = |n: f64| Seconds::from_hours(n * 730.5);
        let mut fitting = SkinFitting::brass(Meters::new(0.038));
        assert!((fitting.bears().value() / 736.5 - 1.0).abs() < 2e-3);
        let mut plugged = SkinFitting { eats: MetersPerSecond::new(fitting.eats.value() * 1.275 / 0.56), ..fitting };
        plugged.stand(months(15.9));
        assert!(plugged.bears().value() > 0.0);
        plugged.stand(months(0.2));
        assert_eq!(plugged.bears().value(), 0.0);
        fitting.stand(months(31.0));
        assert!(fitting.bears().value() > 100.0);
        fitting.stand(months(1.0));
        assert!(fitting.bears().value() < 100.0);
    }
}
