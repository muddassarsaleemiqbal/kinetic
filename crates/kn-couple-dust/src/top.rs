//! What of the ground's top the air can lift.

use kn_dust::{Bed, Loose};
use kn_terrain_soil::{SoilKind, SoilWater, TOPSOIL};
use kn_terrain_world::{CellPos, PatchKey, World};

/// Water standing deeper than this keeps the ground down, nm: a tenth of a millimetre.
const FILM: u32 = 100_000;
/// The water, per cent of the dry mass, that fills a mineral soil: 0.4 of its volume at 1,600 kg/m³.
const FULL: f64 = 25.0;
/// The top of the topsoil, m, that the sun dries before the rest of it (Allen and others, FAO Irrigation and Drainage Paper 56, 1998,
/// ch. 7: 0.10 to 0.15).
const SKIN: f64 = 0.1;
/// How much harder ground that nobody has broken is to blow off than the same soil loose (`kn_dust::Loose::crust`).
const CRUST: f64 = 2.0;

/// The clay and the silt of a soil, per cent: a clean sand, a sandy loam, a firm clay, a dirt road's gravel and an alluvial silt
/// by the middles of their classes (USDA's triangle), but for that last one's silt, some 65 %, held to the 25 that the dustiest of AP-42's own roads had, a quarry's haul road (US EPA, *AP-42* §13.2.2, table 13.2.2-1: 8.3 % of silt, 6.4 on
/// gravel roads). Peat's fibres and snow raise no dust.
const fn fines(kind: SoilKind) -> Option<[f64; 2]> {
    match kind {
        SoilKind::Sand => Some([2.0, 3.0]),
        SoilKind::Loam => Some([10.0, 20.0]),
        SoilKind::Clay => Some([40.0, 25.0]),
        SoilKind::Gravel => Some([3.0, 6.4]),
        SoilKind::Silt => Some([15.0, 25.0]),
        SoilKind::CrushedRock => Some([2.0, 8.3]),
        SoilKind::Peat | SoilKind::Snow => None,
    }
}

/// The share of its topsoil's water that the skin of ground of `kind` still has: the sun has drawn on the skin first, so it is dry
/// once the topsoil has lost as much as the skin gives up.
fn damp(kind: SoilKind, saturation: f64) -> f64 {
    let lost = 1.0 - SoilWater::of(kind).map_or(1.0, |w| w.drying(saturation));
    (1.0 - lost * TOPSOIL.value() / SKIN).max(0.0)
}

/// The top of the ground at `cell` as the air finds it.
#[must_use]
pub fn bed(world: &World, cell: CellPos) -> Bed {
    if let Some(patch) = world.patch(PatchKey::of(cell)) {
        let under = patch.snow_mm(cell).unwrap_or(0) > 0 || patch.puddle_nm(cell).unwrap_or(0) > FILM;
        if under || patch.flood_mm(cell) > 0 {
            return None;
        }
    }
    if world.condition(cell).hard() {
        return None;
    }
    let loose = world.loose_ticks(cell);
    let lies = SoilKind::ALL.iter().zip(loose).filter(|(_, n)| *n > 0).max_by_key(|(_, n)| *n).map(|(k, _)| *k);
    let kind = lies.or_else(|| world.kind_at(cell, world.solid_units(cell)))?;
    let [clay, silt] = fines(kind)?;
    let saturation = f64::from(world.moisture(cell)) / 255.0;
    let water = saturation * FULL * damp(kind, saturation);
    Some(Loose { clay, silt, water, crust: if lies.is_some() { 1.0 } else { CRUST } })
}

#[cfg(test)]
mod tests {
    use super::damp;
    use kn_terrain_soil::SoilKind;

    /// Loam gives up 11.2 % of its volume between draining and wilting, 33.6 mm of 0.3 m: at 5 mm a day its top 0.1 m is dry after 11.2 mm,
    /// two days and a quarter, the topsoil two thirds full of what it had (saturation 0.375).
    #[test]
    fn the_sun_dries_the_skin_first() {
        let after = |days: f64| damp(SoilKind::Loam, (0.207 - 5e-3 * days / 0.3) / 0.453);
        assert!((after(0.0) - 1.0).abs() < 1e-9 && (after(1.0) - 0.554).abs() < 1e-3, "{}", after(1.0));
        assert!(after(2.2) > 0.0 && after(2.3) <= 0.0);
    }
}
