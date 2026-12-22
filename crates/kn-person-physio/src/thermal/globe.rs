//! ISO 7243's wet-bulb globe temperature, from what a body is in: what its two instruments, a black globe and a wetted wick bared to the wind and the sun, would settle at,
//! each by its own heat balance (J. C. Liljegren and others, "Modeling the wet bulb globe temperature using standard meteorological measurements", *Journal of Occupational and
//! Environmental Hygiene* 5, 2008; the globe's film ISO 7726:1998's).

use kn_math::det;
use kn_units::Kelvin;

use super::environment::{Medium, Surroundings};

const STEFAN: f64 = 5.670_37e-8;
const PRESSURE: f64 = 101_325.0;
/// The globe's diameter, m, and both instruments' emissivity.
const GLOBE: f64 = 0.15;
const EMITS: f64 = 0.95;
/// The wick's diameter, m.
const WICK: f64 = 0.007;
/// Air near 30 °C: its kinematic viscosity, m²/s, conductivity, W/(m·K), and Prandtl and Schmidt numbers.
const AIR: [f64; 4] = [1.6e-5, 0.026, 0.71, 0.60];
/// What a kilogram of water takes to evaporate, J, and air's heat, J/(kg·K).
const LATENT: f64 = 2.43e6;
const HEAT: f64 = 1_005.0;
/// How far from the air's temperature either can stand, K.
const REACH: [f64; 2] = [60.0, 80.0];

/// Vapour's pressure over water at `t` K, Pa (Buck 1981).
fn saturated(t: f64) -> f64 {
    let c = t - 273.15;
    611.21 * det::exp(17.502 * c / (240.97 + c))
}

/// Where `gains`, falling with temperature, is nothing, K.
fn settles(air: f64, gains: impl Fn(f64) -> f64) -> f64 {
    let [under, over] = REACH;
    let (mut low, mut high) = (air - under, air + over);
    for _ in 0..30 {
        let middle = 0.5 * (low + high);
        if gains(middle) > 0.0 {
            low = middle;
        } else {
            high = middle;
        }
    }
    0.5 * (low + high)
}

impl Surroundings {
    /// The globe's temperature in it, K.
    fn globe(&self) -> f64 {
        let (air, radiant, wind) = (self.temperature.value(), self.radiant.value(), self.air_speed.value().max(0.0));
        let forced = 6.3 * det::pow(wind, 0.6) / det::pow(GLOBE, 0.4);
        settles(air, |t| {
            let free = 1.4 * det::pow((t - air).abs() / GLOBE, 0.25);
            EMITS * STEFAN * (radiant * radiant * radiant * radiant - t * t * t * t) + forced.max(free) * (air - t)
        })
    }

    /// The wetted wick's, K: what comes to it by the air and by radiation boils its water off, heat and vapour by one analogy.
    fn wick(&self) -> f64 {
        let (air, radiant) = (self.temperature.value(), self.radiant.value());
        let [viscosity, conducts, prandtl, schmidt] = AIR;
        let reynolds = self.air_speed.value().max(0.05) * WICK / viscosity;
        let film = 0.281 * det::pow(reynolds, 0.6) * det::pow(prandtl, 0.44) * conducts / WICK;
        let there = self.humidity.clamp(0.0, 1.0) * saturated(air);
        let mixes = 0.622 * LATENT / HEAT * det::pow(prandtl / schmidt, 0.56);
        settles(air, |t| {
            let at = saturated(t);
            let dries = mixes * (at - there) / (PRESSURE - at).max(1.0);
            EMITS * STEFAN * (radiant * radiant * radiant * radiant - t * t * t * t) + film * (air - t - dries)
        })
    }

    /// The wet-bulb globe temperature a body in it works by: `0.7 T_nw + 0.3 T_g`, and with the sun on it `0.7 T_nw + 0.2 T_g + 0.1 T_a` (ISO 7243:2017). What it sees more than 15 K
    /// warmer than the air is taken for the sun. In water it is the water's.
    #[must_use]
    pub fn wbgt(&self) -> Kelvin {
        if self.medium == Medium::Water {
            return self.temperature;
        }
        let at = |t: f64| Kelvin::new(t).unwrap_or(self.temperature);
        let sunned = self.radiant.value() > self.temperature.value() + 15.0;
        super::environment::wbgt(at(self.wick()), at(self.globe()), self.temperature, sunned)
    }
}

#[cfg(test)]
mod tests {
    use kn_units::MetersPerSecond;

    use super::*;

    fn around(air: f64, radiant: f64, wind: f64, humidity: f64) -> Surroundings {
        let k = |c: f64| Kelvin::from_celsius(c).unwrap();
        let medium = Medium::Air;
        Surroundings {
            medium,
            temperature: k(air),
            radiant: k(radiant),
            air_speed: MetersPerSecond::new(wind),
            humidity,
        }
    }

    /// In a strong wind the wick is a psychrometer's: 30 °C at 50 % has its wet bulb at 22.0 °C (ASHRAE's chart). In the shade a globe stands at the air's
    /// temperature, so the index is 24.4 °C; and at noon in the desert, 38 °C and 20 %, the walls round it as good as 70 °C, near 30.
    #[test]
    fn it_reads_as_its_instruments_do() {
        let shade = around(30.0, 30.0, 5.0, 0.5);
        assert!((shade.wick() - 273.15 - 22.0).abs() < 0.3, "{}", shade.wick() - 273.15);
        let wbgt = shade.wbgt().to_celsius();
        assert!((wbgt - 24.4).abs() < 0.3, "{wbgt}");
        let noon = around(38.0, 70.0, 2.0, 0.2).wbgt().to_celsius();
        assert!((28.0..32.0).contains(&noon), "{noon}");
        // Air at its dew point dries nothing.
        assert!((around(33.0, 33.0, 1.0, 1.0).wbgt().to_celsius() - 33.0).abs() < 0.05);
    }
}
