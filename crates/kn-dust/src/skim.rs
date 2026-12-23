//! What air tears off loose snow and off open water (`air-water-atmosphere.md` §5.1).
//!
//! - **Powder** goes up where the air's drag `τ = ρ u*²` passes what starts it drifting: each newton over that on a square metre lifts `1.5 / 8 π d²` grains a second (Anderson & Haff, *Acta Mechanica Suppl.* 1, 1991, as Doorschot
//!   & Lehning have it for snow, *Boundary-Layer Meteorology* 104, 2002).
//! - **Spray** comes off the breaking crests: they cover `3.84e-6 U^3.41` of the water in a wind of `U` m/s 10 m up (Monahan & O'Muircheartaigh, *J. Physical Oceanography* 10, 1980), and each square metre of
//!   them gives 5 g of drops a second (Fairall, Kepert & Holland, *Global Atmosphere and Ocean System* 2, 1994). Under a rotor `U` is the wind that would drag as hard on the open sea, by Charnock's roughness.

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, MetersPerSecond};

use crate::Grain;

const G: f64 = 9.806_65;
const KARMAN: f64 = 0.4;
/// Grains that each newton lifts in a second, over `8 π d²`.
const LIFTS: f64 = 1.5;
/// The grains that hop on the ground, m: twice as wide as those that hang.
const HOPS: f64 = 200e-6;
/// Monahan and O'Muircheartaigh's whitecaps, and the drops off each square metre of them, kg/(m² s).
const CAPS: (f64, f64) = (3.84e-6, 3.41);
const DROPS: f64 = 5e-3;
/// Charnock's constant.
const CHARNOCK: f64 = 0.018;

/// What lies under the air.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Skin {
    /// Loose snow, that starts to drift at this friction velocity (`kn_weather_surface::drift`).
    Powder(MetersPerSecond),
    /// Open water.
    Water,
}

impl Skin {
    /// What goes up off it.
    #[must_use]
    pub const fn grain(&self) -> Grain {
        match self {
            Self::Powder(_) => Grain::POWDER,
            Self::Water => Grain::SPRAY,
        }
    }

    /// How fast that goes up at the friction velocity `star` in air of `density`.
    #[must_use]
    pub fn lifts(&self, star: MetersPerSecond, density: KilogramsPerCubicMeter) -> KilogramsPerSquareMeterSecond {
        let Self::Powder(starts) = self else { return spray(star) };
        let over = density.value() * (star.value() * star.value() - starts.value() * starts.value());
        // A grain of `π/6 ρ d³`, so many of them to a square metre.
        let each = LIFTS * Grain::POWDER.density.value() * HOPS / 48.0;
        KilogramsPerSquareMeterSecond::new(each * det::max(over, 0.0))
    }
}

/// The spray that goes up off open water at the friction velocity `star`.
#[must_use]
pub fn spray(star: MetersPerSecond) -> KilogramsPerSquareMeterSecond {
    let star = star.value();
    if star.is_nan() || star <= 0.0 {
        return KilogramsPerSquareMeterSecond::new(0.0);
    }
    let rough = CHARNOCK * star * star / G;
    let wind = det::max(star / KARMAN * det::ln(10.0 / rough), 0.0);
    let (share, power) = CAPS;
    KilogramsPerSquareMeterSecond::new(DROPS * det::min(share * det::pow(wind, power), 1.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: snow that drifts from 0.25 m/s, at 0.7 m/s in air of 1.35 kg/m³, is dragged on by 0.577 Pa more than starts it, and 5.73e-3 kg of it go up a newton second: 3.31e-3 kg/(m² s). Water at 0.7 m/s has the drag of a wind of
    /// 1.75 · ln(10 / 9.0e-4) = 16.3 m/s, 5.2 % of whitecaps and 2.6e-4 kg/(m² s).
    #[test]
    fn powder_and_spray_go_up_by_the_airs_drag() {
        let star = MetersPerSecond::new(0.7);
        let snow = Skin::Powder(MetersPerSecond::new(0.25));
        let up = |skin: Skin, star| skin.lifts(star, KilogramsPerCubicMeter::new(1.35)).value();
        assert!((up(snow, star) / 3.307e-3 - 1.0).abs() < 2e-3, "{}", up(snow, star));
        assert!((up(Skin::Water, star) / 2.62e-4 - 1.0).abs() < 0.02, "{}", up(Skin::Water, star));
        assert!(up(snow, MetersPerSecond::new(0.25)) == 0.0 && up(Skin::Water, MetersPerSecond::new(0.2)) < 5e-6);
    }
}
