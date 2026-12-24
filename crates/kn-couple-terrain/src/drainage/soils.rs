//! How each soil kind gives way to running water.
//!
//! `K_r`, `τ_c` and `K_i` (its `K_i2`) are the Water Erosion Prediction Project's field measurements (Elliot & Flanagan, *Estimating WEPP
//! Cropland Erodibility Values from Soil Properties*, ASABE, 2023, Table 1, after Elliot et al., NSERL Report 3, 1989), each
//! kind on the soil of its texture. The kinds the project measured nothing for do not wash here: gravel and crushed rock,
//! whose stones the shears of a rill (some 10 Pa) hardly move, peat, and snow, which melts rather than washes.
//!
//! That is soil lying loose, as their plots were tilled. **Settled** ground, a bank or fill packed to its density, stands by
//! the project's consolidated values, `K_r = 0.00035 − 0.0014 θ_fc + 0.00068 silt` and `τ_c = 8.37 − 11.8 θ_fc − 4.9 sand`, held to
//! 0.05 and over of the loose `K_r` and 1 to 4 times its `τ_c`: a twentieth as fast. **Thawed** over frost and wet to within 10 kPa, any
//! gives way up to 1.9 times as fast, `2 · 0.933^ψ`, and from a shear of `0.875 + 0.0543 ln ψ` of its own (both as WEPP's
//! `scon.for` and `soil.for` have them, USDA–ARS). Frozen to the top it does not wash.
//!
//! What is cut hangs in the water as the class that makes up most of its sediment by WEPP's own split (Foster, Young &
//! Neibling, *Transactions of the ASAE* 28, 1985, as WEPP's `prtcmp.for` has it): sand as 0.2 mm grains; loam, silt and clay
//! as small aggregates of 1,800 kg/m³, 0.03 mm across up to a quarter clay and `0.2 (clay − 0.25)` mm more above it.

use kn_terrain::Terrain;
use kn_terrain_soil::{SoilKind, SoilWater};
use kn_terrain_world::CellPos;
use kn_water_surface::runoff::{Erodible, KINDS, fall_speed};

/// Small aggregates' and quartz's densities, kg/m³.
const AGGREGATE: f64 = 1_800.0;
const QUARTZ: f64 = 2_650.0;
/// The suction thawed ground is as strong as it was from, kPa, and what it draws at when it has drained, over 1 kPa, as a power of ten
/// (33 kPa).
const DRAINED: f64 = 10.0;
const FIELD: f64 = 1.518_514;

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

/// `kind`'s consolidated `K_r` and `τ_c` over its loose ones, by the consolidated values above for the same soils (5, 32, 38
/// and 67 % silt; 91, 42, 9 and 22 % sand) and the water [`SoilWater`] has them hold.
const fn settled(kind: SoilKind) -> [f64; 2] {
    match kind {
        SoilKind::Sand => [0.05, 2.8],
        SoilKind::Loam => [0.06, 1.14],
        SoilKind::Clay => [0.05, 1.13],
        SoilKind::Silt => [0.05, 1.10],
        SoilKind::Gravel | SoilKind::Peat | SoilKind::Snow | SoilKind::CrushedRock => [1.0; 2],
    }
}

/// How the `kind` on top of `cell` gives way beside its kind lying loose: the shares of its `K_r` and its `τ_c`.
pub(super) fn stands(terrain: &Terrain, cell: CellPos, kind: SoilKind) -> [f64; 2] {
    let world = terrain.world();
    let firm = firmness(terrain, cell, kind);
    let [rill, critical] = settled(kind).map(|s| 1.0 + (s - 1.0) * firm);
    let state = world.condition(cell);
    let pull = if state.thawed.value() > 0.0 && state.frost().value() > 0.0 {
        SoilWater::of(kind).map(|w| pull(w, state.saturation))
    } else {
        None
    };
    pull.filter(|&kpa| kpa <= DRAINED).map_or([rill, critical], |kpa| {
        [rill * 2.0 * libm::pow(0.933, kpa), critical * (0.875 + 0.0543 * libm::log(kpa))]
    })
}

/// The least shear that cuts any of `kinds` however it stands, Pa: a settled bank takes no less than loose soil, and one that
/// thaws no less than 0.875 of it ([`stands`]).
pub(super) fn least(kinds: &[Erodible; KINDS]) -> f64 {
    kinds.iter().filter(|k| k.rill > 0.0).fold(f64::MAX, |least, k| least.min(k.critical * 0.875))
}

/// The suction the water in ground at `saturation` is held at, kPa, as WEPP has it: 1 when full, 33 when drained, and as
/// many times again as it dries.
fn pull(water: &SoilWater, saturation: f64) -> f64 {
    let dry = (1.0 - saturation) * water.porosity / (water.porosity - water.field);
    libm::pow(10.0, FIELD * dry.max(0.0))
}

/// How far the top of `cell` has settled, from none for soil lying loose to one for a bank or fill packed as dense as
/// one. What a tick's cut has just turned up of a bank, a unit deep at most, is the bank still.
fn firmness(terrain: &Terrain, cell: CellPos, kind: SoilKind) -> f64 {
    let world = terrain.world();
    let lying = u64::from(world.loose_ticks(cell).get(kind.index()).copied().unwrap_or(0));
    let unit = world.cut_ticks(cell, 1).map_or(0, |(_, out)| out.iter().sum::<u64>());
    if lying > unit {
        return 0.0;
    }
    let soil = kind.params();
    let (loose, bank) = (soil.loose_density.value(), soil.bank_density.value());
    world
        .fill(cell)
        .last()
        .filter(|l| l.kind == kind)
        .map_or(1.0, |top| ((top.density().value() - loose) / (bank - loose).max(1.0)).clamp(0.0, 1.0))
}

/// Every kind's, in the ledger's order.
pub(super) fn every() -> [Erodible; KINDS] {
    SoilKind::ALL.map(erodible)
}

#[cfg(test)]
mod tests;
