//! A headlamp's lens under the weather (`weather-precip.md` §2.4 and §4): the rain, snow, frost and ice on it, the heat of its
//! lamp, and how much of its beam gets out.
//!
//! The lens is a [`Screen`] standing nearly upright, so little lands on it but what the vehicle drives into. A filament lamp
//! sends most of its power into its own lens as infra-red and hot air, and melts what lands. A light-emitting diode's heat
//! goes out of its back through a sink and its lens stays as cold as the air: snow and glaze build up on it unless it has a
//! heated lens. What lies on the lens turns the beam out of its way as it does a view, so the share of the beam that goes where
//! it is aimed is [`Screen::clear`]; the rest is glare.

use kn_units::{DeltaKelvin, Kelvin, Radians, Seconds, SquareMeters, Watts};

use crate::screen::{Meets, STILL, Screen};

/// How steep a headlamp's lens stands, rad from level (75°), and its area.
const RAKE: Radians = Radians::new(1.309);
const AREA: SquareMeters = SquareMeters::new(0.04);
/// The share of a filament lamp's power that its lens takes in, and of a diode lamp's: estimates. A filament gives some 5 % of
/// its power as light and the rest as heat, about half of it forward; a diode's lens takes in a little of its light.
const FILAMENT: f64 = 0.5;
const DIODE: f64 = 0.03;

/// What lights a lamp.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Light {
    /// A halogen filament.
    Filament,
    /// Light-emitting diodes.
    Diode,
    /// Diodes behind a lens with a heater of this power in it, which is on with the lamp under 5 °C.
    Heated(Watts),
}

/// A lamp's lens and what lies on it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lens {
    light: Light,
    glass: Screen,
}

impl Lens {
    /// A clean, dry one at `start`.
    #[must_use]
    pub fn new(light: Light, start: Kelvin) -> Self {
        Self { light, glass: Screen::new(RAKE, start) }
    }

    /// What lights it.
    #[must_use]
    pub const fn light(&self) -> Light {
        self.light
    }

    /// The heat its lens takes in while its lamp draws `power` in air at `air`.
    #[must_use]
    pub fn heat(&self, power: Watts, air: Kelvin) -> Watts {
        let (lit, warm) = (power.value().max(0.0), air.value() > 278.15);
        Watts::new(match self.light {
            Light::Filament => FILAMENT * lit,
            Light::Diode => DIODE * lit,
            Light::Heated(heater) => DIODE * lit + if lit > 0.0 && !warm { heater.value() } else { 0.0 },
        })
    }

    /// `dt` in the weather it `meets` with its lamp drawing `power`.
    pub fn step(&mut self, meets: &Meets, power: Watts, dt: Seconds) {
        // The lamp's housing is as much warmer than the lens as drives that heat into it.
        let flux = self.heat(power, meets.around.air).value() / AREA.value();
        self.glass.set_cab(self.glass.temperature() + DeltaKelvin::new(flux / STILL), false);
        self.glass.step(meets, dt);
    }

    /// The share of its beam that goes where it is aimed, 0 to 1.
    #[must_use]
    pub fn throws(&self) -> f64 {
        self.glass.clear()
    }

    /// The glass itself, to read.
    #[must_use]
    pub const fn glass(&self) -> &Screen {
        &self.glass
    }

    /// Someone wipes it clear.
    pub fn scrape(&mut self) {
        self.glass.scrape();
    }
}

#[cfg(test)]
mod tests;
