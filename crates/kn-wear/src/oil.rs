//! Oil in a sump: oxidation, shear thinning and soot (`damage-wear-wear-faults.md` §2.7).
//!
//! Oxidation follows the lubrication engineer's rule of ten: the oil's life halves for every 10 K hotter, from a
//! base life at a reference temperature (engine oil 300 h at 105 °C, hydraulic oil 2,000 h at 65 °C, as the design
//! takes them). Viscosity follows ASTM D341's Walther relation, log₁₀ log₁₀(ν + 0.7) = A − B log₁₀ T with ν in cSt
//! and T in kelvin, fitted through the grade's 40 °C and 100 °C viscosities. Shear thinning takes up to 35 % off the
//! hot viscosity, approaching it exponentially over 500 h of hard running; oxidation thickens the oil by up to
//! half, and soot past 4 % thickens it by 5 % for each further percent.
//!
//! Fuel washed past the rings thins it: the two blend by the refiners' index, `VBI = 14.534 ln ln(ν + 0.8) + 10.975` adding by mass
//! (Maples, *Petroleum Refinery Process Economics*, 2nd ed. 2000, ch. 2). Petrol leaves a hot sump again within the hour; diesel boils far
//! above it and stays until the oil is changed.

use kn_math::det;
use kn_units::{Kelvin, Seconds, SquareMetersPerSecond};

/// The most shear takes off the hot viscosity.
const SHEAR_MAX: f64 = 0.35;

/// Hard running's shear time constant, in seconds.
const SHEAR_TIME: f64 = 500.0 * 3600.0;

/// Walther's offset, in cSt.
const WALTHER: f64 = 0.7;

/// The soot share past which oil thickens.
const SOOT_ONSET: f64 = 0.04;

/// The soot an engine sump tops out at.
const SOOT_MAX: f64 = 0.08;

/// The most water oil stays churned up with.
const WATER_MAX: f64 = 0.3;

/// Where water leaves hot oil, in kelvin, and the kelvin-seconds past it that take it down e-fold (an estimate: at 110 °C
/// a sump is dry in half an hour).
const BOILS: f64 = 373.15;
const DRIES: f64 = 6_000.0;

/// The most fuel a sump is let hold, and a fuel's viscosity at the two reference temperatures below, cSt: diesel's, and petrol's.
const FUEL_MAX: f64 = 0.6;
const DIESEL: [f64; 2] = [2.7, 1.1];
const PETROL: [f64; 2] = [0.55, 0.35];
/// Where petrol leaves oil, K, and the kelvin-seconds past it that take it down e-fold (an estimate: half an hour at 90 °C).
const LIGHT: (f64, f64) = (333.15, 5.4e4);

/// The two ASTM D341 reference temperatures, in kelvin.
const LOW: f64 = 313.15;
const HIGH: f64 = 373.15;

/// The oil in one sump or reservoir.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Oil {
    /// The kinematic viscosity at 40 °C, new.
    pub cold: SquareMetersPerSecond,
    /// The kinematic viscosity at 100 °C, new.
    pub hot: SquareMetersPerSecond,
    /// The oxidation life at the reference temperature.
    pub life: Seconds,
    /// The reference temperature.
    pub reference: Kelvin,
    /// The oxidation index, from 0 (new) to 1 (spent).
    oxidation: f64,
    /// The share of hot viscosity sheared away.
    shear: f64,
    /// The soot it carries, as a mass fraction.
    soot: f64,
    /// The water it carries, as a mass fraction.
    water: f64,
    /// The diesel and the petrol it carries, as mass fractions.
    #[serde(default)]
    fuel: [f64; 2],
}

impl Oil {
    /// Engine oil of this grade: 300 h at 105 °C.
    #[must_use]
    pub fn engine(cold: SquareMetersPerSecond, hot: SquareMetersPerSecond) -> Self {
        Self::new(cold, hot, 300.0, 105.0)
    }

    /// Hydraulic oil of this grade: 2,000 h at 65 °C.
    #[must_use]
    pub fn hydraulic(cold: SquareMetersPerSecond, hot: SquareMetersPerSecond) -> Self {
        Self::new(cold, hot, 2000.0, 65.0)
    }

    /// Mineral gear oil of this grade: 2,000 h at 90 °C, which is some two years at the 60 °C an industrial box runs at.
    #[must_use]
    pub fn gear(cold: SquareMetersPerSecond, hot: SquareMetersPerSecond) -> Self {
        Self::new(cold, hot, 2000.0, 90.0)
    }

    fn new(cold: SquareMetersPerSecond, hot: SquareMetersPerSecond, hours: f64, celsius: f64) -> Self {
        Self {
            cold,
            hot,
            life: Seconds::new(hours * 3600.0),
            reference: Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT),
            oxidation: 0.0,
            shear: 0.0,
            soot: 0.0,
            water: 0.0,
            fuel: [0.0; 2],
        }
    }

    /// The oxidation life at a steady temperature.
    #[must_use]
    pub fn life_at(&self, temperature: Kelvin) -> Seconds {
        let hotter = temperature.value() - self.reference.value();
        Seconds::new(self.life.value() * det::pow(2.0, -hotter / 10.0))
    }

    /// Runs the oil for `step` at this temperature, `shearing` from 0 (idle) to 1 (hard running).
    pub fn run(&mut self, step: Seconds, temperature: Kelvin, shearing: f64) {
        let step = step.value().max(0.0);
        self.oxidation = (self.oxidation + step / self.life_at(temperature).value()).min(1.0);
        let keep = det::exp(-step * shearing.clamp(0.0, 1.0) / SHEAR_TIME);
        self.shear = SHEAR_MAX - (SHEAR_MAX - self.shear) * keep;
        self.water *= det::exp(-step * (temperature.value() - BOILS).max(0.0) / DRIES);
        let [_, petrol] = &mut self.fuel;
        *petrol *= det::exp(-step * (temperature.value() - LIGHT.0).max(0.0) / LIGHT.1);
    }

    /// Drains it and refills with new oil of the same grade.
    pub fn renew(&mut self) {
        self.oxidation = 0.0;
        self.shear = 0.0;
        self.soot = 0.0;
        self.water = 0.0;
        self.fuel = [0.0; 2];
    }

    /// Adds soot blown past the rings, as a mass fraction of the oil.
    pub fn add_soot(&mut self, share: f64) {
        self.soot = (self.soot + share.max(0.0)).min(SOOT_MAX);
    }

    /// Mixes water into it, as a mass fraction of the oil.
    pub fn add_water(&mut self, share: f64) {
        self.water = (self.water + share.max(0.0)).min(WATER_MAX);
    }

    /// Mixes fuel into it, as a mass fraction of the oil: petrol where `light`, else diesel.
    pub fn add_fuel(&mut self, share: f64, light: bool) {
        let room = FUEL_MAX - self.fuel();
        let [diesel, petrol] = &mut self.fuel;
        *(if light { petrol } else { diesel }) += share.clamp(0.0, room.max(0.0));
    }

    /// The fuel carried, as a mass fraction: it smells of it from about a fiftieth.
    #[must_use]
    pub const fn fuel(&self) -> f64 {
        let [diesel, petrol] = self.fuel;
        diesel + petrol
    }

    /// `oil` cSt with the fuel it carries mixed in, at the first reference temperature or the second.
    fn thinned(&self, oil: f64, hot: bool) -> f64 {
        let [diesel, petrol] = self.fuel;
        if diesel + petrol <= 0.0 {
            return oil;
        }
        let index = |nu: f64| det::ln(det::ln(nu + 0.8));
        let at = |[low, high]: [f64; 2]| if hot { high } else { low };
        let mixed = (1.0 - diesel - petrol) * index(oil) + diesel * index(at(DIESEL)) + petrol * index(at(PETROL));
        det::exp(det::exp(mixed)) - 0.8
    }

    /// The water carried, as a mass fraction: milky from about a hundredth.
    #[must_use]
    pub const fn water(&self) -> f64 {
        self.water
    }

    /// The oxidation index.
    #[must_use]
    pub const fn oxidation(&self) -> f64 {
        self.oxidation
    }

    /// The share of hot viscosity sheared away.
    #[must_use]
    pub const fn shear(&self) -> f64 {
        self.shear
    }

    /// The soot carried, as a mass fraction.
    #[must_use]
    pub const fn soot(&self) -> f64 {
        self.soot
    }

    /// The kinematic viscosity at a temperature, by Walther through the aged oil's two reference points.
    #[must_use]
    pub fn viscosity(&self, temperature: Kelvin) -> SquareMetersPerSecond {
        // Droplets thicken what carries them (Taylor 1932, water's own viscosity being far under the oil's).
        let drops = 1.0 + self.water;
        let thick = drops * (1.0 + 0.5 * self.oxidation + 5.0 * (self.soot - SOOT_ONSET).max(0.0));
        let low = self.thinned(self.cold.value() * 1e6 * thick, false);
        let high = self.thinned(self.hot.value() * 1e6 * thick * (1.0 - self.shear), true);
        let walther = |nu: f64| det::log10(det::log10(nu + WALTHER));
        let slope = (walther(low) - walther(high)) / (det::log10(HIGH) - det::log10(LOW));
        let at = walther(low) - slope * (det::log10(temperature.value().max(1.0)) - det::log10(LOW));
        let nu = det::pow(10.0, det::pow(10.0, at)) - WALTHER;
        SquareMetersPerSecond::new(nu * 1e-6)
    }
}
