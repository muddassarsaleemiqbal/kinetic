//! Ground full of water and ground under it (`terrain.md` §3.6): what saturation does to a soil's weight.
//!
//! - **Weight:** a soil's dry bank density `ρ_d` leaves the pores `n = 1 − ρ_d / ρ_s` between grains of `ρ_s` = 2,650 kg/m³
//!   (Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §3.3 and table 2.4, quartz). Full, they add `n ρ_w`; under
//!   open water the water carries `ρ_w` of it all, and `ρ' = ρ_d (1 − ρ_w / ρ_s)` is left to press on the grains below (§9.1).
//!
//! What it does to the strength is [`super::wet_strength`]'s at a saturation of 1.

use kn_units::KilogramsPerCubicMeter;

use crate::SoilKind;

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

#[cfg(test)]
mod tests {
    use super::{buoyant_density, saturated_density};
    use crate::{SoilKind, wet_strength};

    /// Sand of 1,900 kg/m³ has pores of 28.3 %: 2,183 kg/m³ full and 1,183 under water, a thousand less. Wong's wet rows are
    /// what clay and loam have left; sand holds nothing together, and keeps its friction.
    #[test]
    fn a_soaked_soil_by_hand() {
        let (full, under) = (saturated_density(SoilKind::Sand).value(), buoyant_density(SoilKind::Sand).value());
        assert!((full - 2_182.98).abs() < 0.01 && (full - under - 999.84).abs() < 1e-9, "{full} {under}");
        for (kind, cohesion, friction) in
            [(SoilKind::Clay, 20_690.0, 6.0), (SoilKind::Loam, 1_380.0, 38.0), (SoilKind::Sand, 0.0, 31.0)]
        {
            let (c, phi) = wet_strength(kind, 1.0);
            assert!(
                (c.value() - cohesion).abs() < 0.5 && (phi.value().to_degrees() - friction).abs() < 1e-3,
                "{kind:?} {c} {phi}"
            );
        }
    }
}
