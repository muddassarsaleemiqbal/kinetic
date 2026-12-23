//! What an engine's service items do to it as they wear out: the air filter's element and the sump's oil, by the laws of
//! `kn-wear`, read into the engine's inputs, and the harm they do its rings (`machines-engines.md` §2.2, §5).
//!
//! - **Air element:** dust loads it, and its drag rises over a clean one's ([`kn_wear::Filter`]); water or snow in it does
//!   the same at once. What dust it lets by, nearly all with the element torn or left out, wears the rings
//!   and a turbocharger's blades.
//! - **Oil:** heat oxidises it, running shears it thin, and the soot that blows past the rings thickens it
//!   ([`kn_wear::Oil`]); the engine's friction and its gallery's pressure go by the viscosity that is left.
//!   Fuel that a dribbling injector washes down the bore thins it, and coolant past the rings turns it milky: the bearings' film goes with either.
//! - The two feed each other: grit opens the rings, open rings pass more soot, and the oil is spent the sooner.
//!
//! The numbers marked so are estimates (`docs/decisions.md` §609).

use kn_engine::engine::{Engine, Inputs, Outputs};
use kn_units::{
    CubicMetersPerSecond, Kelvin, Kilograms, KilogramsPerCubicMeter, PascalSeconds, Pascals, Seconds,
    SquareMetersPerSecond,
};
use kn_wear::{Filter, Oil};

/// Air's viscosity, Pa·s, and its density, kg/m³, that the element's rating is given at.
const AIR: (f64, f64) = (1.8e-5, 1.2);
/// The dust past the filter that opens a cylinder's rings by the gap of a new set, kg for each cubic metre it sweeps
/// (estimate: a 4.5 L engine is worn out by some 150 g of road dust, its rings five times their gap).
const GRIT: f64 = 8.0;
/// The share of the soot a cylinder makes that its blow-by carries to the oil, with new rings (estimate).
const SOOT: f64 = 0.02;
/// How many times a clean element's drag one soaked through or packed with snow has (`machines-engines.md` §2.2: 3 to
/// 12).
const SOAKED: f64 = 12.0;

/// An engine's service items.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Service {
    /// The air filter's element.
    pub element: Filter,
    /// How wet it is, or how packed with snow, 0 to 1.
    pub wet: f64,
    /// False with the element torn, or left out.
    pub sound: bool,
    /// The sump's oil.
    pub oil: Oil,
    /// How much of it there is.
    pub sump: Kilograms,
    /// The dust that got past the element over the last step, kg/s.
    past: f64,
}

impl Service {
    /// New items for an engine that draws `air` kg/s at its rating, holds `sump` of oil and is filled with oil of these
    /// viscosities at 40 and 100 °C: a dry paper element of an estimated 2.5 kPa clean and 6 kPa spent that stops 99.9 %
    /// and holds 8 kg of dust for each kilogram of air a second.
    #[must_use]
    pub fn new(air: f64, sump: Kilograms, (cold, hot): (SquareMetersPerSecond, SquareMetersPerSecond)) -> Self {
        let (viscosity, density) = AIR;
        let element = Filter::new(
            1_000.0,
            Kilograms::new(8.0 * air),
            (Pascals::new(2.5e3), Pascals::new(6.0e3)),
            (CubicMetersPerSecond::new(air / density), PascalSeconds::new(viscosity)),
            None,
        );
        Self { element, wet: 0.0, sound: true, oil: Oil::engine(cold, hot), sump, past: 0.0 }
    }

    /// The element's drag over a clean one's.
    #[must_use]
    pub fn drag(&self) -> f64 {
        if !self.sound {
            return 0.0;
        }
        let loaded = self.element.element_drop(self.element.flow, self.element.viscosity).value();
        loaded / self.element.clean.value().max(1e-9) * (1.0 + (SOAKED - 1.0) * self.wet.clamp(0.0, 1.0))
    }

    /// Puts the items' state in the engine's inputs for the step.
    pub fn feed(&self, i: &mut Inputs) {
        (i.filter, i.intake_dust) = (self.drag(), self.past);
        let mut new = self.oil;
        new.renew();
        if let Some(t) = Kelvin::new(i.t_oil) {
            i.oil_water = self.oil.water();
            i.oil_age = self.oil.viscosity(t).value() / new.viscosity(t).value().max(1e-12);
        }
    }

    /// Ages them by `dt` of the engine's running, which gave `out` with its oil at `t_oil`, in air that carries `dust`.
    pub fn run(&mut self, e: &mut Engine, (out, t_oil): (&Outputs, Kelvin), dust: KilogramsPerCubicMeter, dt: Seconds) {
        let air = CubicMetersPerSecond::new(e.air.flow.max(0.0) / AIR.1);
        let past = if self.sound { self.element.pass(air, self.element.viscosity, dust, dt).outlet } else { dust };
        self.past = past.value() * air.value();
        let drawn = self.past * dt.value();
        let geometry = e.spec.geometry;
        let mut open = 0.0;
        for k in 0..geometry.cylinders {
            if let Some(c) = e.condition_mut(k) {
                c.rings += drawn / geometry.count() / (GRIT * geometry.swept());
                open += c.rings / geometry.count();
            }
        }
        let turning = e.sensor.speed / e.spec.float_speed();
        self.oil.run(dt, t_oil, 1.5 * turning);
        let soot = out.emissions.soot * SOOT * open * dt.value();
        self.oil.add_soot(soot / self.sump.value().max(1e-6));
        self.oil.add_water(out.coolant[1] * dt.value() / self.sump.value().max(1e-6));
        let light = !e.spec.fuel.is_diesel();
        self.oil.add_fuel(out.fuel_to_oil * dt.value() / self.sump.value().max(1e-6), light);
    }

    /// Drains the oil and fills with new of the same grade.
    pub fn change_oil(&mut self) {
        self.oil.renew();
    }

    /// Fits a new element.
    pub fn change_element(&mut self) {
        self.element.renew();
        (self.wet, self.sound) = (0.0, true);
    }
}

#[cfg(test)]
mod tests;
