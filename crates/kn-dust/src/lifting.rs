//! What lifts dust.
//!
//! - **When grains start to hop:** at the friction velocity `u*t = √(A (ρ_p g d / ρ + γ / (ρ d)))`, `A` 0.0123 and `γ` 3e-4
//!   kg/s² (Shao & Lu, *Journal of Geophysical Research* 105(D17), 2000), least for grains of some 75 µm, which any soil has;
//!   a damp soil's is `√(1 + 1.21 (w − w')^0.68)` as much past the water `w' = 0.0014 c² + 0.17 c` its clay `c` binds, all
//!   in per cent by mass (Fécan, Marticorena & Bergametti, *Annales Geophysicae* 17, 1999).
//! - **What hops:** `Q = 2.61 ρ/g u*³ (1 + u*t/u*)(1 − (u*t/u*)²)` past each metre across the wind (White, *Journal of
//!   Geophysical Research* 84(B9), 1979).
//! - **The dust it knocks loose:** `F = α Q`, `log₁₀ α = 0.134 c − 6` in 1/cm up to a fifth of clay (Marticorena & Bergametti,
//!   *Journal of Geophysical Research* 100(D8), 1995).
//! - **A road's:** a vehicle lifts `4.9 (s/12)^0.7 (W/3)^0.45` lb a mile of dust under 30 µm off a dry road with `s` per cent of
//!   silt, `W` in short tons, by its speed under 15 mph; water cuts three quarters of it at twice the dry surface's moisture
//!   and 95 % at five times (US EPA, *AP-42*, 5th ed., §13.2.2, 2006, eq. 1a and fig. 13.2.2-2).

use kn_math::det;
use kn_units::{
    Kilograms, KilogramsPerCubicMeter, KilogramsPerMeter, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond,
};

const G: f64 = 9.806_65;
/// Von Kármán's constant.
const KARMAN: f64 = 0.4;
/// The easiest grain's size, m, and a mineral grain's density, kg/m³.
const GRAIN: f64 = 75e-6;
const MINERAL: f64 = 2_650.0;
/// The clay past which `α` is not measured, per cent.
const CLAY: f64 = 20.0;
/// Bare ground's roughness, m (a smooth field's: Oke, *Boundary Layer Climates*, 1987, table 2.2).
const ROUGH: f64 = 1e-3;
/// Air's kinematic viscosity, m²/s.
const VISCOSITY: f64 = 1.5e-5;
/// The surface moisture of a dry unpaved road, per cent (AP-42 §13.2.2).
const DRY_ROAD: f64 = 0.2;
/// AP-42's units: kg/m in a pound a mile; a short ton, kg; 15 mph, m/s.
const POUND_A_MILE: f64 = 2.819e-4;
const SHORT_TON: f64 = 907.185;
const SLOW: f64 = 6.705_6;

/// The loose top of a piece of ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Loose {
    /// Its clay and its silt (what passes 75 µm), per cent by mass.
    pub clay: f64,
    /// Its silt.
    pub silt: f64,
    /// Its water, per cent of its dry mass.
    pub water: f64,
    /// How many times harder the wind has to blow over it than over the same soil lying loose: 1 where it does, some 2 on
    /// ground nobody has broken for a while, which rain and its clay crust over (Gillette and others, *Journal of Geophysical
    /// Research* 85(C10), 1980).
    pub crust: f64,
}

/// A piece of ground as the air finds it: nothing to lift where it is rock, frozen, drowned or snowed over.
pub type Bed = Option<Loose>;

impl Loose {
    /// The friction velocity its grains start to hop at in air of `density`.
    #[must_use]
    pub fn starts(&self, density: KilogramsPerCubicMeter) -> MetersPerSecond {
        let rho = density.value().max(0.1);
        let dry = det::sqrt(0.0123 * (MINERAL * G * GRAIN / rho + 3e-4 / (rho * GRAIN)));
        let bound = 0.0014 * self.clay * self.clay + 0.17 * self.clay;
        let free = (self.water - bound).max(0.0);
        MetersPerSecond::new(self.crust.max(1.0) * dry * det::sqrt(1.0 + 1.21 * det::pow(free, 0.68)))
    }

    /// The grains that hop past each metre across the wind in a second at the friction velocity `star`, as mass a metre.
    #[must_use]
    pub fn hops(&self, star: MetersPerSecond, density: KilogramsPerCubicMeter) -> KilogramsPerMeter {
        let (u, t) = (star.value(), self.starts(density).value());
        if u <= t {
            return KilogramsPerMeter::new(0.0);
        }
        let r = t / u;
        KilogramsPerMeter::new(2.61 * density.value() / G * u * u * u * (1.0 + r) * (1.0 - r * r))
    }

    /// The dust that goes up off it at the friction velocity `star`.
    #[must_use]
    pub fn lifts(&self, star: MetersPerSecond, density: KilogramsPerCubicMeter) -> KilogramsPerSquareMeterSecond {
        let alpha = 100.0 * det::pow(10.0, 0.134 * self.clay.clamp(0.0, CLAY) - 6.0);
        KilogramsPerSquareMeterSecond::new(alpha * self.hops(star, density).value())
    }
}

/// The friction velocity of a `wind` 10 m up over bare ground.
#[must_use]
pub fn over_ground(wind: MetersPerSecond) -> MetersPerSecond {
    MetersPerSecond::new(KARMAN * wind.value() / det::ln(10.0 / ROUGH))
}

/// The friction velocity under a wall jet whose fastest air, `peak`, flows `up` over the ground: `c_f = 0.0315 Re^−0.182`
/// (Bradshaw & Gee, Aeronautical Research Council R&M 3252, 1960).
#[must_use]
pub fn under_a_jet(peak: MetersPerSecond, up: Meters) -> MetersPerSecond {
    let reynolds = (peak.value() * up.value() / VISCOSITY).max(1e3);
    MetersPerSecond::new(peak.value() * det::sqrt(0.5 * 0.0315 * det::pow(reynolds, -0.182)))
}

/// The dust a vehicle of `mass` at `speed` lifts off each metre of an unpaved road of `bed`, all its wheels together.
#[must_use]
pub fn wheels(bed: &Loose, mass: Kilograms, speed: MetersPerSecond) -> KilogramsPerMeter {
    let tons = mass.value().max(0.0) / SHORT_TON;
    let dry = 4.9 * det::pow(bed.silt.max(0.0) / 12.0, 0.7) * det::pow(tons / 3.0, 0.45) * POUND_A_MILE;
    let slow = (speed.value().abs() / SLOW).min(1.0);
    let wet = bed.water / DRY_ROAD;
    let kept = if wet <= 1.0 {
        1.0
    } else if wet <= 2.0 {
        1.0 - 0.75 * (wet - 1.0)
    } else {
        (0.25 - 0.2 / 3.0 * (wet - 2.0)).max(0.0)
    };
    KilogramsPerMeter::new(dry * slow * kept)
}

#[cfg(test)]
mod tests {
    use super::*;

    const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.225);
    const FIELD: Loose = Loose { clay: 10.0, silt: 30.0, water: 0.5, crust: 1.0 };

    /// Shao and Lu's least threshold by hand: `√(0.0123 (1.592 + 3.265))` = 0.244 m/s. At 10 % of clay 1.84 % of water is bound;
    /// a soil at 5 % then needs `√(1 + 1.21 · 3.16^0.68)` = 1.91 times that. At 0.5 m/s it lifts, by hand, 2.19e-3 · 0.0461 =
    /// 1.0e-4 kg/m²s.
    #[test]
    fn grains_hop_from_a_quarter_metre_a_second() {
        let star = MetersPerSecond::new;
        assert!((FIELD.starts(AIR).value() - 0.2444).abs() < 1e-3, "{:?}", FIELD.starts(AIR));
        let wet = Loose { water: 5.0, ..FIELD };
        assert!((wet.starts(AIR).value() / FIELD.starts(AIR).value() - 1.91).abs() < 0.01, "{:?}", wet.starts(AIR));
        assert_eq!(FIELD.lifts(star(0.24), AIR).value(), 0.0);
        let flux = FIELD.lifts(star(0.5), AIR).value();
        assert!((flux / 1.01e-4 - 1.0).abs() < 0.01, "{flux}");
        assert!(wet.lifts(star(0.5), AIR).value() < 0.25 * flux);
    }

    /// AP-42's quarry road of 8.3 % silt under a 10 t truck: by hand 6.80 lb a mile, 1.92 kg/km, a quarter of it watered to twice
    /// the dry road's moisture, half of it at 3.35 m/s.
    #[test]
    fn a_haul_road_dusts_as_ap_42_has_it() {
        let road = Loose { clay: 5.0, silt: 8.3, water: 0.2, crust: 2.0 };
        let dust = |road: &Loose, v: f64| wheels(road, Kilograms::new(1e4), MetersPerSecond::new(v)).value() * 1e3;
        assert!((dust(&road, 12.0) - 1.92).abs() < 0.01, "{}", dust(&road, 12.0));
        assert!((dust(&Loose { water: 0.4, ..road }, 12.0) - 0.48).abs() < 0.005);
        assert!((dust(&road, 3.3528) - 0.96).abs() < 0.005);
    }
}
