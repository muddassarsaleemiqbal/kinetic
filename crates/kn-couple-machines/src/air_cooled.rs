//! An air-cooled engine's fins and the fan on its flywheel: no water, no pump, no radiator, only what the crank blows past it.
//!
//! The walls' heat goes into the cylinder's metal and out over its fins, whose film goes as the flow to the 0.7 (Heywood 2018,
//! §12.2 has air-cooled engines' walls some 50 to 100 K over a water-cooled one's); the air warms as it goes by, so little of it
//! soon carries little away. The fan ([`Fan`]) works against its screen, its shroud and the fins ([`Duct`]) and takes its torque
//! off the crank. So a screen matted with grass, a shroud left off or a fin nest packed with chaff brings heat back to the engine
//! as `kn_engine::engine::Inputs::t_coolant`, which here is its fins, and to its oil.
//!
//! What the makers print, and `docs/decisions.md` takes as **estimates**: the numbers of [`AirCooledSpec::single`].

use kn_aero_duct::{Duct, Fan};
use kn_math::{DVec3, det};
use kn_units::{
    JoulesPerKelvin, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, Meters, NewtonMeters, RadiansPerSecond,
    Seconds, SquareMeters, Watts, WattsPerKelvin,
};

/// Air's specific heat, J/(kg·K).
const AIR_HEAT: f64 = 1_005.0;
/// How a fin's film goes with the flow past it.
const FILM: f64 = 0.7;
/// What fins lose to still air and by radiation, of their conductance at the rated flow (estimate).
const STILL: f64 = 0.05;
/// The share of the fan's air that finds the fins with the shroud off (estimate).
const UNSHROUDED: f64 = 0.2;

/// How it is built.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirCooledSpec {
    /// The fan on the flywheel, and its way through the screen, the shroud and the fins.
    pub air: (Fan, Duct),
    /// The fins' conductance to the air at a flow.
    pub fins: (WattsPerKelvin, KilogramsPerSecond),
    /// What the cylinder's and the head's metal holds.
    pub metal: JoulesPerKelvin,
    /// What the oil and its sump hold, and what they lose to the air round them at the fins' rated flow.
    pub oil: (JoulesPerKelvin, WattsPerKelvin),
}

impl AirCooledSpec {
    /// A mower's or a pump's single that gives `heat` W to its fins at 3,600 rpm: 3 kW from some 190 cm³, all in proportion.
    #[must_use]
    pub fn single(heat: Watts) -> Self {
        let x = heat.value() / 3e3;
        let side = det::sqrt(x.max(0.0));
        let fan = Fan {
            diameter: Meters::new(0.17 * side),
            shutoff: 0.10,
            free_delivery: 0.055,
            efficiency: 0.35,
            windage: 0.002,
        };
        let duct = Duct { area: SquareMeters::new(0.010 * x), losses: 10.0, ram: 0.0, through: DVec3::X, shutter: 1.0 };
        Self {
            air: (fan, duct),
            fins: (WattsPerKelvin::new(24.0 * x), KilogramsPerSecond::new(0.075 * x)),
            metal: JoulesPerKelvin::new(3.6e3 * x),
            oil: (JoulesPerKelvin::new(2.0e3 * x), WattsPerKelvin::new(6.0 * x)),
        }
    }
}

/// What is wrong with it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirCooledFaults {
    /// The share of the screen that grass has matted over.
    pub screen: f64,
    /// The share of the fins packed with chaff and oil.
    pub fins: f64,
    /// False with the shroud left off.
    pub shroud: bool,
}

impl Default for AirCooledFaults {
    fn default() -> Self {
        Self { screen: 0.0, fins: 0.0, shroud: true }
    }
}

/// An air-cooled engine's metal, oil and fan.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirCooled {
    /// How it is built.
    pub spec: AirCooledSpec,
    /// What is wrong with it.
    pub faults: AirCooledFaults,
    metal: f64,
    oil: f64,
    flow: f64,
    leaves: f64,
}

impl AirCooled {
    /// It at rest, all at `start`.
    #[must_use]
    pub fn new(spec: AirCooledSpec, start: Kelvin) -> Self {
        let t = start.value();
        Self { spec, faults: AirCooledFaults::default(), metal: t, oil: t, flow: 0.0, leaves: t }
    }

    /// Steps it over `dt` with its crank at `speed`, the engine's heat to its walls' far side and to its oil
    /// (`Outputs::q_coolant` and `q_oil`), and air of a density and a temperature round it. Gives the torque the fan takes.
    pub fn step(
        &mut self,
        speed: RadiansPerSecond,
        (walls, oil): (Watts, Watts),
        (density, air): (KilogramsPerCubicMeter, Kelvin),
        dt: Seconds,
    ) -> NewtonMeters {
        let (h, t) = (dt.value(), air.value());
        let (fan, mut duct) = self.spec.air;
        let packed = 1.0 - self.faults.fins.clamp(0.0, 1.0);
        duct.shutter = (1.0 - self.faults.screen.clamp(0.0, 1.0)) * packed.max(0.02);
        let point = duct.operate(density, DVec3::ZERO, Some(&fan), speed);
        let blown = point.mass_flow.value().max(0.0);
        self.flow = blown * if self.faults.shroud { 1.0 } else { UNSHROUDED };

        let (fins, rated) = self.spec.fins;
        let share = det::pow(self.flow / rated.value().max(1e-9), FILM);
        // By effectiveness: the air can take no more than it warms to the fins, and what stands about them takes a little.
        let ua = fins.value() * packed * share;
        let carried = self.flow * AIR_HEAT;
        let blown = if carried > 1e-9 { carried * (1.0 - det::exp(-ua / carried)) } else { 0.0 };
        let loss = blown + STILL * fins.value();
        let holds = self.spec.metal.value();
        self.metal = (holds * self.metal + h * (walls.value() + loss * t)) / (holds + h * loss);
        self.leaves = if carried > 1e-9 { t + blown * (self.metal - t) / carried } else { self.metal };

        let (sump, skin) = self.spec.oil;
        let skin = skin.value() * (0.2 + 0.8 * share);
        let holds = sump.value();
        self.oil = (holds * self.oil + h * (oil.value() + skin * t)) / (holds + h * skin);
        point.torque
    }

    /// Its fins at their roots: what the engine takes for its water.
    #[must_use]
    pub fn metal(&self) -> Kelvin {
        Kelvin::new(self.metal).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Its oil.
    #[must_use]
    pub fn oil(&self) -> Kelvin {
        Kelvin::new(self.oil).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The air past its fins, and what that leaves them at.
    #[must_use]
    pub fn draught(&self) -> (KilogramsPerSecond, Kelvin) {
        (KilogramsPerSecond::new(self.flow), Kelvin::new(self.leaves).unwrap_or(Kelvin::STANDARD_AMBIENT))
    }
}

#[cfg(test)]
mod tests;
