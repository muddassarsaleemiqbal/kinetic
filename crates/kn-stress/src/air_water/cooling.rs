//! AW4's cooling loop (`air-water.md` §5.1): the grille's air from the truck's speed and a fan on a viscous clutch
//! (`kn_aero_duct`: the duct's closed-form operating point, the fan's affinity laws and the clutch's bimetal), through
//! one cross-flow radiator by ε–NTU (`kn_net_heat::effectiveness`; Incropera & DeWitt, *Fundamentals of Heat and Mass
//! Transfer*, 6th ed., 2007, eq. 11.32), into one lump of coolant that the engine heats. The fan's speed and the
//! coolant's temperature are stepped explicitly; the bimetal reads the air leaving the core.

use kn_aero_duct::{Duct, Fan, ViscousClutch};
use kn_math::{DVec3, det};
use kn_net_heat::effectiveness;
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, NewtonMeterSecondsPerRadian, RadiansPerSecond, SquareMeters};

/// The fan's polar moment, kg·m².
const FAN_INERTIA: f64 = 0.08;
/// The coolant's and the block's heat capacity, J/K: 12 kg of water and glycol.
const COOLANT: f64 = 50_000.0;
/// The coolant pump's capacity rate through the core, W/K: 1.2 kg/s.
const LIQUID: f64 = 1.2 * 4_186.0;
/// The core's conductance, W/K.
const CORE: f64 = 1_800.0;
/// Air's specific heat, J/(kg·K).
const AIR_HEAT: f64 = 1_005.0;
/// The air outside, K.
pub const AMBIENT: f64 = 300.0;

/// A truck's cooling: its path, fan and clutch, and their state.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cooling {
    duct: Duct,
    fan: Fan,
    clutch: ViscousClutch,
    /// The fan's speed, rad/s.
    pub fan_speed: f64,
    /// The coolant's temperature, K.
    pub coolant: f64,
    /// The air's temperature leaving the core, K.
    pub leaving: f64,
}

impl Cooling {
    /// A light truck's: a 0.35 m² core path behind the grille, a 550 mm fan on a clutch engaging from 320 to 340 K,
    /// the coolant at `coolant` K.
    #[must_use]
    pub fn new(coolant: f64) -> Option<Self> {
        let duct = Duct { area: SquareMeters::new(0.35), losses: 16.3, ram: 0.6, through: -DVec3::X, shutter: 1.0 };
        let fan =
            Fan { diameter: Meters::new(0.55), shutoff: 0.017, free_delivery: 0.06, efficiency: 0.6, windage: 0.002 };
        let clutch = ViscousClutch {
            cold: NewtonMeterSecondsPerRadian::new(0.02),
            ratio: 15.0,
            engage: Kelvin::new(320.0)?,
            locked: Kelvin::new(340.0)?,
        };
        Some(Self { duct, fan, clutch, fan_speed: 0.0, coolant, leaving: AMBIENT })
    }

    /// Steps `dt` s with the air at `air` relative to the truck (its axes, m/s) of `density`, the fan's pulley at
    /// `pulley` rad/s and the engine putting `heat` W into the coolant. Returns the heat the core gave the air, W.
    pub fn step(&mut self, (air, density): (DVec3, KilogramsPerCubicMeter), pulley: f64, heat: f64, dt: f64) -> f64 {
        let speed = RadiansPerSecond::new(self.fan_speed);
        let point = self.duct.operate(density, air, Some(&self.fan), speed);
        let pulley = RadiansPerSecond::new(pulley);
        let drag = Kelvin::new(self.leaving).map_or(0.0, |air| self.clutch.torque(pulley, speed, air).value());
        self.fan_speed += dt * (drag - point.torque.value()) / FAN_INERTIA;
        let air_rate = det::max(point.mass_flow.value(), 0.0) * AIR_HEAT;
        let (low, high) = (det::min(LIQUID, air_rate), det::max(LIQUID, air_rate));
        let given = effectiveness(low, high, CORE) * low * (self.coolant - AMBIENT);
        self.coolant += dt * (heat - given) / COOLANT;
        self.leaving = if air_rate > 0.0 { AMBIENT + given / air_rate } else { self.coolant };
        given
    }
}
