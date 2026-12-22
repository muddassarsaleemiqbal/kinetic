//! What a train's brake heats: the two wheels' rims under tread brakes, or the discs on the axle (`rail.md` §7).
//!
//! The brake's work, its torque by the wheelset's turn against it, goes into the rubbing pair and out again to the air
//! and to all around. Of a tread brake's heat the blocks keep a share by what they are made of, the wheels the rest:
//! 93 to 96 % by organic blocks, 86 to 91 % by sintered ones and 76 to 87 % by cast iron; and the rail takes a fifth to
//! nearly a third of the wheel's as it rolls over it (Vernersson's and Teimourimanesh's tests, both as Bracciali and
//! others tell them, *Machines* 13, 2025, a review of tread-braked wheels).
//!
//! A rim is one lump: the ring of steel under the tread, some 60 mm deep, cooled by the air that streams past it as a
//! flat plate as long as the wheel is wide is (`Nu = 0.037 Re^0.8 Pr^(1/3)`, Incropera and DeWitt, §7.2) and radiating as
//! oxidised steel does. The web behind it is left cold, so a rim a brake has dragged on for half an hour is a little hotter
//! than a real one.

use kn_units::{JoulesPerKelvin, Kelvin, Meters, MetersPerSecond, Seconds, SquareMeters, Watts};
use libm::{exp, pow};

use super::Lining;

/// The steel under a tread that its brake heats: how deep, how wide, m; its density, kg/m³, and what a kilogram holds hot,
/// J/(kg·K).
const RIM: f64 = 0.060;
const TREAD: f64 = 0.135;
const STEEL: f64 = 7_850.0;
const HOLDS: f64 = 560.0;
/// The share of a wheel's heat that its rail takes: the middle of the measured 20 to 29 %.
const CHILL: f64 = 0.25;
/// Oxidised steel's emissivity, and Stefan and Boltzmann's constant, W/(m²·K⁴).
const EMITS: f64 = 0.7;
const RADIATES: f64 = 5.670_374e-8;
/// Air near a hot rim, at some 150 °C: its kinematic viscosity, m²/s, conductivity, W/(m·K), and Prandtl number.
const VISCOSITY: f64 = 2.9e-5;
const CONDUCTS: f64 = 0.035;
const PRANDTL: f64 = 0.7;
/// What still air carries off a hot body, W/(m²·K).
const STILL: f64 = 6.0;

/// The rubbing pair of one wheelset's brake as a lump of heat.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rubbed {
    /// The share of the brake's work it takes.
    pub takes: f64,
    /// The heat it holds a kelvin.
    pub holds: JoulesPerKelvin,
    /// The face it cools by.
    pub face: SquareMeters,
    /// How long that face is along the air's stream.
    pub length: Meters,
    /// Its temperature.
    pub temperature: Kelvin,
}

impl Rubbed {
    /// The rims of a wheelset's two wheels of tread radius `radius` under blocks of `lining`, at `temperature`.
    #[must_use]
    pub fn rims(lining: Lining, radius: Meters, temperature: Kelvin) -> Self {
        let r = radius.value().max(RIM);
        let round = 2.0 * core::f64::consts::PI * (r - 0.5 * RIM);
        Self {
            takes: lining.leaves() * (1.0 - CHILL),
            holds: JoulesPerKelvin::new(2.0 * round * RIM * TREAD * STEEL * HOLDS),
            face: SquareMeters::new(2.0 * round * (TREAD + 2.0 * RIM)),
            length: Meters::new(2.0 * r),
            temperature,
        }
    }

    /// Heats it by a brake's `power` for `time` as it runs at `speed` through air at `air`.
    pub fn step(&mut self, power: Watts, (speed, air): (MetersPerSecond, Kelvin), time: Seconds) {
        let (t, around) = (self.temperature.value(), air.value());
        let radiates = EMITS * RADIATES * (t + around) * (t * t + around * around);
        let loses = (self.cooling(speed) + radiates) * self.face.value();
        let fed = self.takes * power.value().max(0.0);
        // The lump's own exact decay over the step at the step's start's losses.
        let steady = around + fed / loses;
        let left = exp(-loses * time.value().max(0.0) / self.holds.value());
        let next = steady + (t - steady) * left;
        self.temperature = Kelvin::new(next).unwrap_or(self.temperature);
    }

    /// What the air carries off its face at `speed`, W/(m²·K).
    fn cooling(&self, speed: MetersPerSecond) -> f64 {
        let length = self.length.value().max(1e-3);
        let reynolds = speed.value().abs() * length / VISCOSITY;
        let nusselt = 0.037 * pow(reynolds, 0.8) * pow(PRANDTL, 1.0 / 3.0);
        (nusselt * CONDUCTS / length).max(STILL)
    }
}
