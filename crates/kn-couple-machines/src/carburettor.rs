//! Ice in a carburettor (`docs/design/air-water-aero.md` §2.6): the petrol that evaporates at the throttle chills it far
//! below the air around the engine, the air's own moisture freezes on it, and the ice closes the throat.
//!
//! - **The chill:** the charge gives up the fuel's heat of evaporation, `ΔT = h_fg / (λ AFR c_p)`, 24 K on a stoichiometric
//!   mixture with `h_fg` 350 kJ/kg (Heywood 2018, table D.4, gasoline), and the metal around the gap the throttle
//!   leaves sits below the air's own temperature by the part of its speed's cooling a surface does not recover,
//!   `(1 − √Pr) T (1 − (p_m / p)^((γ−1)/γ))`, with the gap choked below a pressure ratio of 0.528. So a nearly shut
//!   throttle ices in warmer air than an open one.
//! - **The ice:** the vapour over saturation at that temperature, and any supercooled water, lands on the plate and the
//!   wall round it at the rate Reynolds's analogy gives a turbulent passage: a share `1 − exp(−St A_s / A)` of what
//!   passes, with a Stanton number of 0.005 (a friction factor of 0.01 halved) and four throats' area of wall. By the
//!   same analogy air above freezing melts it.
//! - **The throat:** ice of thickness `δ` on both sides of the gap `g = a D / 4` that a throttle open by the share `a`
//!   leaves takes `2δ / g` of it, so the engine is throttled as if its pedal were let up. An engine whose governor works
//!   the throttle does not read its pedal ([`Inputs::demand`]) and does not feel this.
//! - **Heat:** hot air from round the exhaust in place of the cold, 50 K warmer: what 14 CFR 23.1093 (a) asked of light
//!   aeroplanes with a sea-level engine and a venturi carburettor (90 °F).
//!
//! Left out: the fuel is taken to evaporate wholly at the throttle, where some does so later, and the heat the vapour
//! gives as it condenses in the stream is left out, since the charge crosses the gap in well under a millisecond. The two
//! errors oppose each other, and with both the limits fall where flight tests found them (EGAST leaflet GA5, *Piston engine
//! icing*, 2013): at cruise power in air of 20 °C, and at descent power above 25 °C with a relative humidity of 30 %.

use kn_atmo::moist_air;
use kn_engine::engine::{Engine, Inputs};
use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Kilograms, Meters, Pascals};

use crate::IntakeAir;

/// Petrol's heat of evaporation, J/kg.
const EVAPORATION: f64 = 350e3;
/// Dry air's specific heat at constant pressure, J/(kg·K), its exponent `(γ−1)/γ`, and its Prandtl number.
const AIR: (f64, f64, f64) = (1004.685, 0.285_714, 0.71);
/// The pressure ratio at which a gap chokes.
const CHOKED: f64 = 0.528;
/// The Stanton number of the passage, and its wall over its throat.
const WALL: (f64, f64) = (0.005, 4.0);
/// The ice's density, kg/m³ (rime), and latent heat of fusion, J/kg.
const ICE: (f64, f64) = (600.0, 334e3);
/// Water freezes below this, K.
const FREEZING: f64 = 273.15;
/// How much warmer the heated air is, K.
const HEATED: f64 = 50.0;

/// A carburettor's throat and the ice in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Carburettor {
    /// The throat's diameter at the throttle plate.
    pub bore: Meters,
    /// The ice round the throttle.
    pub ice: Kilograms,
}

impl Carburettor {
    /// A clean one.
    #[must_use]
    pub const fn new(bore: Meters) -> Self {
        Self { bore, ice: Kilograms::ZERO }
    }

    /// The temperature of the throttle's metal, for a charge of `air` at `temperature`, `lambda` over stoichiometric
    /// air for `ratio` kg of air a kg of fuel, and the manifold at `manifold`.
    #[must_use]
    pub fn plate(temperature: Kelvin, pressure: Pascals, manifold: Pascals, lambda: f64, ratio: f64) -> Kelvin {
        let (cp, exponent, prandtl) = AIR;
        let fuel = EVAPORATION / (det::max(lambda * ratio, 1.0) * cp);
        let across = det::clamp(manifold.value() / pressure.value().max(1.0), CHOKED, 1.0);
        let speed = temperature.value() * (1.0 - det::pow(across, exponent));
        temperature + DeltaKelvin::new(-fuel - (1.0 - det::sqrt(prandtl)) * speed)
    }

    /// The share of the gap still open with the throttle open by the share `opening`.
    #[must_use]
    pub fn clear(&self, opening: f64) -> f64 {
        let bore = self.bore.value().max(1e-6);
        let thick = self.ice.value() / (ICE.0 * WALL.1 * throat(bore));
        det::max(1.0 - 2.0 * thick / (det::clamp(opening, 1e-3, 1.0) * bore / 4.0), 0.0)
    }

    /// Lets `engine` breathe `air` through the carburettor over the coming step: its ice grows or melts by what the
    /// engine drew over the last one, and `inputs` get the air's pressure and temperature, warmed by the share `heat`
    /// (0 to 1) of the hot air's, and the pedal's opening less what the ice has closed.
    pub fn breathe(&mut self, air: &IntakeAir, engine: &Engine, heat: f64, inputs: &mut Inputs) {
        air.apply(inputs);
        let warmed = air.temperature + DeltaKelvin::new(HEATED * det::clamp(heat, 0.0, 1.0));
        inputs.t_ambient = warmed.value();
        let flow = det::max(engine.air.flow, 0.0);
        let lambda = if inputs.fuel_on { det::clamp(engine.lambda, 0.5, 3.0) } else { f64::INFINITY };
        let manifold = Pascals::new(engine.air.p_intake);
        let plate = Self::plate(warmed, air.pressure, manifold, lambda, engine.spec.fuel.stoich);
        let caught = flow * inputs.dt * (1.0 - det::exp(-WALL.0 * WALL.1));
        let change = if plate.value() < FREEZING {
            let vapour = moist_air(air.temperature, air.static_pressure, air.humidity).mixing_ratio;
            let held = moist_air(plate, air.pressure, 1.0).mixing_ratio;
            let drops = air.water.value() / air.density.value().max(1e-6);
            caught * det::max(vapour + drops - held, 0.0)
        } else {
            -caught * AIR.0 * (plate.value() - FREEZING) / ICE.1
        };
        self.ice = Kilograms::new(det::max(self.ice.value() + change, 0.0));
        inputs.demand *= self.clear(inputs.demand);
    }
}

/// The area of a throat `bore` m across, m².
const fn throat(bore: f64) -> f64 {
    core::f64::consts::FRAC_PI_4 * bore * bore
}

#[cfg(test)]
mod tests;
