//! AW4's cooling loop (`air-water.md` §5.1): the grille's air from the truck's speed and a fan on a viscous clutch
//! (`kn_aero_duct`: the duct's closed-form operating point, the fan's affinity laws and the clutch's bimetal), through
//! one cross-flow radiator by ε–NTU (`kn_net_heat::effectiveness`; Incropera & DeWitt, *Fundamentals of Heat and Mass
//! Transfer*, 6th ed., 2007, eq. 11.32), into one lump of coolant that the engine heats. The fan's speed and the
//! coolant's temperature are stepped explicitly; the bimetal reads the air leaving the core. Part under water
//! (`kn_aero_duct::Dip`), the fan slows on its clutch, or bends its blades into the core and leaves the coolant to run out.

use kn_aero_duct::{Blades, Dip, Duct, Fan, ViscousClutch};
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
/// Water's, J/(kg·K), its temperature in the ford, K, and how many times the core gives its heat with water on its fins
/// (`kn_couple_machines::Cooling`'s).
const FORD: (f64, f64, f64) = (4_186.0, 285.0, 5.0);
/// The gap from the blades to the core, m, and the share of the coolant that a core they cut loses in a second.
const CUT: (f64, f64) = (0.035, 0.05);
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
    /// Whether the fan has its blades, and the share of its coolant that is left.
    pub sound: (bool, f64),
}

/// The water round the fan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wet {
    /// How deep the fan's lowest point is under, m.
    pub depth: f64,
    /// The water's density.
    pub density: KilogramsPerCubicMeter,
    /// Its velocity past the truck, the truck's axes, m/s.
    pub past: DVec3,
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
        Some(Self { duct, fan, clutch, fan_speed: 0.0, coolant, leaving: AMBIENT, sound: (true, 1.0) })
    }

    /// Steps `dt` s with the air at `air` relative to the truck (its axes, m/s) of `density`, the `wet` round the fan if any, the
    /// fan's pulley at `pulley` rad/s and the engine putting `heat` W into the coolant. Returns the heat the core gave, W.
    pub fn step(
        &mut self,
        (air, density): (DVec3, KilogramsPerCubicMeter),
        wet: Option<Wet>,
        pulley: f64,
        heat: f64,
        dt: f64,
    ) -> f64 {
        let (depth, water, past) = wet.map_or((0.0, density, air), |w| (w.depth, w.density, w.past));
        let depth = Meters::new(depth);
        let dip = Dip { disc: (self.fan.diameter, depth), density: [density, water], past: [air, past] };
        let sunk = dip.sunk().0;
        let grip = Kelvin::new(self.leaving).map_or(0.0, |air| self.clutch.damping(air).value());
        let whole = self.sound.0.then_some(&self.fan);
        let speed = RadiansPerSecond::new(self.fan_speed);
        let point = dip.operate(&self.duct, whole, speed);
        self.fan_speed = match whole {
            Some(fan) if sunk > 0.0 => {
                dip.spin((&self.duct, fan), speed, FAN_INERTIA, |w| grip * (pulley - w), dt).value()
            }
            _ => self.fan_speed + dt * (grip * (pulley - self.fan_speed) - point.torque.value()) / FAN_INERTIA,
        };
        if whole.is_some() && sunk > 0.0 {
            let pressure = dip.operate(&self.duct, whole, RadiansPerSecond::new(self.fan_speed)).pressure;
            let bent = Blades::NYLON.bend(&self.fan, pressure, depth);
            self.sound.0 = bent.tip.value() < CUT.0 && bent.stress.value() < Blades::NYLON.material.1.value();
        } else if whole.is_none() {
            self.sound.1 = det::max(self.sound.1 - CUT.1 * dt, 0.0);
        }
        let [dry, wade] = point.flow.map(|m| det::max(m.value(), 0.0));
        let (air_rate, water_rate) = (dry * AIR_HEAT, wade * FORD.0);
        let rate = air_rate + water_rate;
        let into = if rate > 0.0 { (air_rate * AMBIENT + water_rate * FORD.1) / rate } else { AMBIENT };
        let liquid = LIQUID * self.sound.1;
        let (low, high) = (det::min(liquid, rate), det::max(liquid, rate));
        let given = if low > 0.0 {
            effectiveness(low, high, CORE * (1.0 + (FORD.2 - 1.0) * sunk)) * low * (self.coolant - into)
        } else {
            0.0
        };
        self.coolant += dt * (heat - given) / COOLANT;
        self.leaving = if rate > 0.0 { into + given / rate } else { self.coolant };
        given
    }
}
