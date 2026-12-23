//! Cold air that gathers in valleys on clear still nights, and the fog it leaves (`weather-synoptic.md` §4, item 3).
//!
//! The ground cools under a clear sky, the air on it runs down the slopes and fills the valley from its floor. Potential temperature
//! then rises up through it by 0.026 K/m on the mean of the valleys C. D. Whiteman sounded ("Breakup of temperature inversions in deep mountain valleys: Part I",
//! *J. Appl. Meteor.* 21, 1982), so a floor `d` under its sides is `(0.026 − Γ_d) d` colder than they are where the open land's lapse would have it warmer. The morning sun
//! breaks it up within three and a half to five hours of rising, as he found.
//!
//! Cloud keeps the ground warm and wind stirs the pool out of the valley. How much of either it takes is an estimate: none is left under a whole sky of
//! cloud, or in 6 m/s over the open land about; and the wind in a full pool is a fifth of theirs. Pools deeper than 300 m are taken as that deep.

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Meters};
use kn_weather_radiation::moist::saturation;

use crate::climate::LAPSE;
use crate::moisture::DRY_LAPSE;

/// How potential temperature rises up through a pool, K/m, and the deepest one reckoned, m.
const RISES: f64 = 0.026;
const DEEPEST: f64 = 300.0;
/// The depth of valley whose pool shuts the wind out, m, and what a full one leaves of it.
const SHUTS: f64 = 100.0;
const LEFT: f64 = 0.2;
/// The wind over the open land that leaves a pool be, and the one that empties it, m/s.
const STIRS: (f64, f64) = (2.0, 6.0);
/// The most water its fog holds, kg/m³ (radiation fog's 0.2 g/m³), and water vapour's gas constant, J/(kg·K).
const FOG: f64 = 2.0e-4;
const VAPOUR_GAS: f64 = 461.5;

/// What a night has made of a valley's air.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pool {
    /// How much colder than the open land's lapse has it.
    pub colder: DeltaKelvin,
    /// What is left of the wind.
    pub wind: f64,
    /// How whole the pool is, 0 to 1.
    pub whole: f64,
    /// How deep it is; nothing where there is none.
    pub deep: Meters,
}

/// A straight step from 0 at `from` to 1 at `to`.
fn between(x: f64, from: f64, to: f64) -> f64 {
    ((x - from) / (to - from)).clamp(0.0, 1.0)
}

/// The pool in ground `sunk` under its sides at `hour` of the day, 0 to 24, under `cover` of cloud, with `wind` m/s 10 m over the open land about. It fills from
/// six in the evening till eleven and is gone by eleven in the morning.
#[must_use]
pub fn pool(sunk: Meters, hour: f64, cover: f64, wind: f64) -> Pool {
    let night = if hour >= 18.0 { between(hour, 18.0, 23.0) } else { 1.0 - between(hour, 7.0, 11.0) };
    let clear = 1.0 - cover.clamp(0.0, 1.0);
    let whole = night * clear * (1.0 - between(wind, STIRS.0, STIRS.1));
    let deep = sunk.value().clamp(0.0, DEEPEST);
    Pool {
        colder: DeltaKelvin::new(-(RISES - DRY_LAPSE + LAPSE) * deep * whole),
        wind: 1.0 - (1.0 - LEFT) * whole * (deep / SHUTS).min(1.0),
        whole: if deep > 0.0 { whole } else { 0.0 },
        deep: Meters::new(if whole > 0.0 { deep } else { 0.0 }),
    }
}

/// The fog a pool's air holds, kg/m³, cooled to `temperature` from under the dew point `dew` it had: what vapour it can no longer hold, but for what is over [`FOG`] and lies
/// on the grass as dew.
#[must_use]
pub(crate) fn fog((temperature, dew): (Kelvin, Kelvin), pool: &Pool) -> f64 {
    let over = (saturation(dew).value() - saturation(temperature).value()).max(0.0);
    det::min(over / (VAPOUR_GAS * temperature.value().max(150.0)), FOG) * pool.whole
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A clear still midnight over a valley 100 m deep: `(0.026 − 0.00976 + 0.0065) × 100` = 2.27 K colder than its height would have it, its wind a fifth;
    /// half the night's cloud halves that, a 6 m/s wind or an open plain ends it, and it is gone by eleven.
    #[test]
    fn a_valleys_cold_air_by_hand() {
        let night = pool(Meters::new(100.0), 0.0, 0.0, 1.0);
        assert!((night.colder.value() + 2.274).abs() < 1e-9 && (night.wind - 0.2).abs() < 1e-12, "{night:?}");
        assert!((pool(Meters::new(100.0), 0.0, 0.5, 1.0).colder.value() + 1.137).abs() < 1e-9);
        for gone in [
            pool(Meters::new(100.0), 0.0, 0.0, 6.0),
            pool(Meters::new(0.0), 0.0, 0.0, 1.0),
            pool(Meters::new(100.0), 11.0, 0.0, 1.0),
        ] {
            assert_eq!(
                (gone.colder.value().abs(), gone.wind, gone.whole.min(gone.colder.value().abs())),
                (0.0, 1.0, 0.0)
            );
        }
        // From a dew point of 5 °C down to 3 °C: (872.6 − 758.0) Pa / (461.5 × 276.15) = 0.90 g/m³, held to 0.2; to 4.9 °C, 0.047 g/m³.
        let at = |celsius: f64| Kelvin::from_celsius(celsius).unwrap();
        assert!((fog((at(3.0), at(5.0)), &night) - 2e-4).abs() < 1e-12);
        let thin = fog((at(4.9), at(5.0)), &night) * 1e3;
        assert!((thin - 0.047).abs() < 0.001, "{thin} g/m³");
    }
}
