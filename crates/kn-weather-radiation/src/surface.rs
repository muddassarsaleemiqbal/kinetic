//! A surface's energy balance (`weather-radiation.md` §3.3): a parked vehicle's roof, a tank, a panel in the open.
//! Sunlight absorbed and sky longwave in, its own emission and convection to the air out (Incropera & DeWitt 2011,
//! §1.3; Oke 1987, ch. 1).

use kn_units::{Kelvin, WattsPerSquareMeter, WattsPerSquareMeterKelvin};

use crate::sky::{STEFAN_BOLTZMANN, black_body};

/// The equilibrium search's bracket, kelvin.
const BRACKET: (f64, f64) = (150.0, 500.0);

/// Halvings of the bracket: past a nanokelvin.
const HALVINGS: u32 = 60;

/// A surface out in the weather.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exposure {
    /// The share of sunlight it absorbs.
    pub absorptivity: f64,
    /// Its longwave emissivity, which is also its longwave absorptivity.
    pub emissivity: f64,
    /// Its convective heat transfer coefficient to the air.
    pub convection: WattsPerSquareMeterKelvin,
    /// The sunlight on it.
    pub sunlight: WattsPerSquareMeter,
    /// The sky's longwave radiation down onto it.
    pub longwave: WattsPerSquareMeter,
    /// The air's temperature.
    pub air: Kelvin,
}

impl Exposure {
    /// The net heat flux into the surface at temperature `surface`: α G + ε (L↓ − σT⁴) − h (T − T_air).
    #[must_use]
    pub fn net(&self, surface: Kelvin) -> WattsPerSquareMeter {
        let radiation = self.emissivity * (self.longwave.value() - black_body(surface).value());
        let convection = self.convection.value() * (surface.value() - self.air.value());
        WattsPerSquareMeter::new(self.absorptivity * self.sunlight.value() + radiation - convection)
    }

    /// Its linearised radiative and convective conductance at `surface`: 4εσT³ + h.
    #[must_use]
    pub fn conductance(&self, surface: Kelvin) -> WattsPerSquareMeterKelvin {
        let t = surface.value();
        WattsPerSquareMeterKelvin::new(4.0 * self.emissivity * STEFAN_BOLTZMANN * t * t * t + self.convection.value())
    }

    /// The temperature at which the net flux is zero, where a thin surface with no other heat path settles. The net
    /// falls steadily with temperature, so a bisection finds it.
    #[must_use]
    pub fn equilibrium(&self) -> Kelvin {
        let (mut low, mut high) = BRACKET;
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            let warm = Kelvin::new(middle).is_some_and(|t| self.net(t).value() > 0.0);
            if warm {
                low = middle;
            } else {
                high = middle;
            }
        }
        Kelvin::new(0.5 * (low + high)).unwrap_or(self.air)
    }
}
