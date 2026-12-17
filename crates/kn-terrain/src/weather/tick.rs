//! The 1 Hz weather tick over the made patches (`terrain.md` §3.6).
//!
//! What it does now is what has cited numbers: ground under the water table saturates, rain the soil cannot take in
//! stands as water, and standing water soaks away at the soil's saturated hydraulic conductivity and evaporates.
//! The soaked-in water's effect on each cell's saturation needs the soil's porosity and the depth it wets, and the
//! frost front needs frozen soil's thermal conductivity; neither has a cited per-soil number yet, so both wait
//! (issue #109, `decisions.md` §130) rather than being guessed.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, PATCH_CELLS, PUDDLE_MAX_NM, World};
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The weather over the terrain, as the weather systems (plan 1.30, 1.31) will pass it; for now the caller's.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Weather {
    /// Rain falling, as a depth of water per second.
    pub rain: MetersPerSecond,
    /// Water evaporating from standing water, as a depth per second.
    pub evaporation: MetersPerSecond,
    /// The water table's height, where there is one.
    pub water_table: Option<Meters>,
}

/// A saturation byte for saturated ground.
const SATURATED: u8 = u8::MAX;

/// A soil's saturated hydraulic conductivity `K_sat` in m/s, where it is cited: `terrain.md` §3.6's values (sand and
/// gravel `10⁻⁴`, loam `10⁻⁵`, clay `10⁻⁷`), each inside the range of its soil in Freeze & Cherry, *Groundwater*,
/// Prentice-Hall, 1979, Table 2.2 (clean sand `10⁻⁵`–`10⁻²`; silty sand and loam `10⁻⁷`–`10⁻³`; clay and glacial
/// till `10⁻¹²`–`10⁻⁶`), gravel taken at the sand's value as the design does. The other kinds wait for a cited value
/// (#109) and are left alone.
const fn conductivity(kind: SoilKind) -> Option<f64> {
    match kind {
        SoilKind::Sand | SoilKind::Gravel => Some(1e-4),
        SoilKind::Loam => Some(1e-5),
        SoilKind::Clay => Some(1e-7),
        _ => None,
    }
}

/// The soil at the surface of `cell`: the loose kind with the most ticks there, or the bank's own kind at its depth.
fn surface_kind(world: &World, cell: CellPos) -> Option<SoilKind> {
    let loose = world.loose_ticks(cell);
    let top = SoilKind::ALL
        .iter()
        .zip(loose)
        .filter(|(_, n)| *n > 0)
        .max_by_key(|(k, n)| (*n, core::cmp::Reverse(k.index())));
    if let Some((k, _)) = top {
        return Some(*k);
    }
    let depth = (world.original_units(cell) - world.solid_units(cell)).max(0);
    world.strata(cell).and_then(|s| s.kind_at(depth))
}

/// Nanometres of water in `rate` over `dt`, rounded to the nearest nanometre (bounded to the puddle's range, so
/// the conversion is exact).
fn nanometres(rate: MetersPerSecond, dt: Seconds) -> u32 {
    let nm = (rate.value() * dt.value() * 1e9).clamp(0.0, f64::from(PUDDLE_MAX_NM));
    let mut out = 0u32;
    let mut left = libm::round(nm);
    for bit in (0..28).rev() {
        let w = f64::from(1u32 << bit);
        if left >= w {
            left -= w;
            out |= 1 << bit;
        }
    }
    out
}

/// Runs the weather over every made patch, in patch order, for a tick of `dt`.
pub(crate) fn weather_tick(world: &mut World, weather: &Weather, dt: Seconds) {
    let rain = nanometres(weather.rain, dt);
    let evaporation = nanometres(weather.evaporation, dt);
    for key in world.patch_keys() {
        let origin = key.origin();
        let mut cells = Vec::with_capacity(1024);
        for z in 0..PATCH_CELLS {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(origin.x + x, origin.z + z);
                let under = weather.water_table.is_some_and(|t| world.surface(cell) <= t.value());
                let soak = conductivity_for(world, cell, dt);
                cells.push((cell, under, soak));
            }
        }
        let Some(patch) = world.patch_mut(key) else { continue };
        for (cell, under, soak) in cells {
            let Some((moisture, frost)) = patch.moisture_frost(cell) else { continue };
            let Some(water) = patch.puddle_nm(cell) else { continue };
            let moisture = if under { SATURATED } else { moisture };
            // Saturated ground takes in nothing more (terrain.md §3.6); a kind with no cited conductivity is left as
            // it was.
            let Some(soak) = soak else {
                patch.set_moisture_frost(cell, moisture, frost);
                continue;
            };
            let soak = if moisture == SATURATED { 0 } else { soak };
            let standing = water.saturating_add(rain).saturating_sub(soak).saturating_sub(evaporation);
            patch.set_moisture_frost(cell, moisture, frost);
            patch.set_puddle_nm(cell, standing);
        }
    }
}

/// How much water `cell`'s surface soil can take in over `dt`, in nanometres, where its conductivity is cited.
fn conductivity_for(world: &World, cell: CellPos, dt: Seconds) -> Option<u32> {
    let k = conductivity(surface_kind(world, cell)?)?;
    Some(nanometres(MetersPerSecond::new(k), dt))
}
