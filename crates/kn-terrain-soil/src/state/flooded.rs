//! Ground full of water and ground under it (`terrain.md` §3.6): what saturation does to a soil's weight and its strength.
//!
//! - **Weight:** a soil's dry bank density `ρ_d` leaves the pores `n = 1 − ρ_d / ρ_s` between grains of `ρ_s` = 2,650 kg/m³
//!   (Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §3.3 and table 2.4, quartz). Full, they add `n ρ_w`; under
//!   open water the water carries `ρ_w` of it all, and `ρ' = ρ_d (1 − ρ_w / ρ_s)` is left to press on the grains below (§9.1).
//! - **Strength:** clay and loam go by Wong's rows for one soil at two moistures (*Theory of Ground Vehicles*, 4th ed., 2008,
//!   Table 2.3): the heavy clay's cohesion falls from 69.95 to 20.69 kPa and its friction from 34° to 6°, the sandy loam's
//!   cohesion from 1.72 to 1.38 kPa. The loam's friction rises there from 29° to 38°, a scatter of tests; it is kept as it
//!   was. What cohesion sand and gravel have is the pull of the damp between their grains, and goes when they are flooded.
//!   Silt, peat and the rest keep theirs until rows are cited (issue #109).

use kn_units::{KilogramsPerCubicMeter, Pascals, Radians};

use crate::SoilKind;
use crate::soil::TABLE_2_3;

use super::WATER_DENSITY;

/// Quartz's density, kg/m³.
const GRAINS: f64 = 2_650.0;

/// The density of `kind`'s bank with its pores full of water.
#[must_use]
pub fn saturated_density(kind: SoilKind) -> KilogramsPerCubicMeter {
    let dry = kind.params().bank_density.value();
    KilogramsPerCubicMeter::new(dry + (1.0 - dry / GRAINS).max(0.0) * WATER_DENSITY.value())
}

/// What `kind`'s bank weighs on what is under it with open water over it, as a density.
#[must_use]
pub fn buoyant_density(kind: SoilKind) -> KilogramsPerCubicMeter {
    kind.params().bank_density * (1.0 - WATER_DENSITY.value() / GRAINS)
}

/// The cohesion and friction of `kind` saturated.
#[must_use]
pub fn saturated_strength(kind: SoilKind) -> (Pascals, Radians) {
    let own = kind.params();
    let row = |name: &str, moisture: &str| TABLE_2_3.iter().find(|r| r.name == name && r.moisture == moisture);
    let share = |(dry, wet): (f64, f64)| if dry > 0.0 { wet / dry } else { 1.0 };
    match kind {
        SoilKind::Sand | SoilKind::Gravel => (Pascals::new(0.0), own.friction),
        SoilKind::Clay | SoilKind::Loam => {
            let (name, moist, soaked) =
                if kind == SoilKind::Clay { ("Heavy clay", "25 %", "40 %") } else { ("Sandy loam", "15 %", "22 %") };
            let (Some(dry), Some(wet)) = (row(name, moist), row(name, soaked)) else {
                return (own.cohesion, own.friction);
            };
            let friction = share((dry.friction.value(), wet.friction.value())).min(1.0);
            (own.cohesion * share((dry.cohesion.value(), wet.cohesion.value())), own.friction * friction)
        }
        _ => (own.cohesion, own.friction),
    }
}

#[cfg(test)]
mod tests {
    use super::{buoyant_density, saturated_density, saturated_strength};
    use crate::SoilKind;

    /// Sand of 1,900 kg/m³ has pores of 28.3 %: 2,183 kg/m³ full and 1,183 under water, a thousand less. Clay of 28 kPa and
    /// 24° keeps 0.2958 of its cohesion, 8.28 kPa, and 4.2° of its friction; loam 4.01 kPa and all of it; sand none.
    #[test]
    fn a_soaked_soil_by_hand() {
        let (full, under) = (saturated_density(SoilKind::Sand).value(), buoyant_density(SoilKind::Sand).value());
        assert!((full - 2_182.98).abs() < 0.01 && (full - under - 999.84).abs() < 1e-9, "{full} {under}");
        for (kind, cohesion, friction) in
            [(SoilKind::Clay, 8_282.0, 4.235), (SoilKind::Loam, 4_011.6, 28.0), (SoilKind::Sand, 0.0, 31.0)]
        {
            let (c, phi) = saturated_strength(kind);
            assert!(
                (c.value() - cohesion).abs() < 0.5 && (phi.value().to_degrees() - friction).abs() < 1e-3,
                "{c} {phi}"
            );
        }
    }
}
