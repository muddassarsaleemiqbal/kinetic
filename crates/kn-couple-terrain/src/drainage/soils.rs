//! How each soil kind gives way to running water.
//!
//! `K_r`, `τ_c` and `K_i` (its `K_i2`) are the Water Erosion Prediction Project's field measurements (Elliot & Flanagan, *Estimating WEPP
//! Cropland Erodibility Values from Soil Properties*, ASABE, 2023, Table 1, after Elliot et al., NSERL Report 3, 1989), each
//! kind on the soil of its texture. The kinds the project measured nothing for do not wash here: gravel and crushed rock,
//! whose stones the shears of a rill (some 10 Pa) hardly move, peat, and snow, which melts rather than washes.
//!
//! What is cut hangs in the water as the class that makes up most of its sediment by WEPP's own split (Foster, Young &
//! Neibling, *Transactions of the ASAE* 28, 1985, as WEPP's `prtcmp.for` has it): sand as 0.2 mm grains; loam, silt and clay
//! as small aggregates of 1,800 kg/m³, 0.03 mm across up to a quarter clay and `0.2 (clay − 0.25)` mm more above it.

use kn_terrain_soil::SoilKind;
use kn_water_surface::runoff::{Erodible, KINDS, fall_speed};

/// Small aggregates' and quartz's densities, kg/m³.
const AGGREGATE: f64 = 1_800.0;
const QUARTZ: f64 = 2_650.0;

/// How `kind` gives way to running water and settles out of it; no erodibility (zero) for a kind that does not wash.
#[must_use]
pub fn erodible(kind: SoilKind) -> Erodible {
    let soil =
        |rill, critical, drops, (grain, density)| Erodible { rill, critical, fall: fall_speed(grain, density), drops };
    match kind {
        // Bonifay, 91 % sand.
        SoilKind::Sand => soil(17.9e-3, 1.0, 0.87e6, (0.2e-3, QUARTZ)),
        // Williams, a quarter clay.
        SoilKind::Loam => soil(4.5e-3, 3.4, 2.94e6, (0.03e-3, AGGREGATE)),
        // Heiden, 53 % clay.
        SoilKind::Clay => soil(8.9e-3, 2.9, 1.70e6, (0.086e-3, AGGREGATE)),
        // Portneuf silt loam.
        SoilKind::Silt => soil(10.6e-3, 3.1, 1.26e6, (0.03e-3, AGGREGATE)),
        SoilKind::Gravel | SoilKind::Peat | SoilKind::Snow | SoilKind::CrushedRock => {
            soil(0.0, 0.0, 0.0, (0.2e-3, QUARTZ))
        }
    }
}

/// Every kind's, in the ledger's order.
pub(super) fn every() -> [Erodible; KINDS] {
    SoilKind::ALL.map(erodible)
}
