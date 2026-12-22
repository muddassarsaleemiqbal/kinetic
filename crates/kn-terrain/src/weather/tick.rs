//! The 1 Hz weather tick over the made patches (`terrain.md` §3.6).
//!
//! What it does now is what has cited numbers: ground under the water table saturates, rain the soil cannot take in
//! stands as water, and standing water soaks away at the soil's saturated hydraulic conductivity and evaporates.
//! The soaked-in water's effect on each cell's saturation needs the soil's porosity and the depth it wets, and the
//! frost front needs frozen soil's thermal conductivity; neither has a cited per-soil number yet, so both wait
//! (issue #109, `decisions.md` §130) rather than being guessed.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PUDDLE_MAX_NM, PatchKey, World};
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The weather over the terrain, as the weather systems (plan 1.30, 1.31) will pass it; for now the caller's.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Weather {
    /// Rain falling, as a depth of water per second.
    pub rain: MetersPerSecond,
    /// Water evaporating from standing water, as a depth per second.
    pub evaporation: MetersPerSecond,
    /// The water table's height, where there is one.
    pub water_table: Option<Meters>,
    /// A band of rain passing over, where there is one: its rain falls on top of [`Self::rain`].
    pub front: Option<Front>,
}

/// A band of rain moving east, as a front passes (`terrain.md` §7.1, T5): its rain falls on every cell whose centre
/// lies from `lead - width` to `lead` east. The caller moves `lead` as the front goes.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Front {
    /// Its leading edge, east.
    pub lead: Meters,
    /// How wide it is, east to west.
    pub width: Meters,
    /// The rain falling under it, as a depth of water per second.
    pub rain: MetersPerSecond,
}

impl Weather {
    /// The rain falling on `cell`, as a depth of water per second.
    #[must_use]
    pub fn on(&self, cell: CellPos) -> MetersPerSecond {
        let passing = self.front.filter(|f| f.covers(cell)).map_or(0.0, |f| f.rain.value());
        MetersPerSecond::new(self.rain.value() + passing)
    }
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

/// The soil at the surface of `cell`: the loose kind with the most ticks there, or the ground's own kind at its top.
pub(crate) fn surface_kind(world: &World, cell: CellPos) -> Option<SoilKind> {
    let loose = world.loose_ticks(cell);
    let top = SoilKind::ALL
        .iter()
        .zip(loose)
        .filter(|(_, n)| *n > 0)
        .max_by_key(|(k, n)| (*n, core::cmp::Reverse(k.index())));
    if let Some((k, _)) = top {
        return Some(*k);
    }
    world.kind_at(cell, world.solid_units(cell))
}

/// Nanometres of water in `rate` over `dt`, rounded to the nearest nanometre (bounded to the puddle's range, so
/// the conversion is exact).
pub(crate) fn nanometres(rate: MetersPerSecond, dt: Seconds) -> u32 {
    let nm = (rate.value() * dt.value() * 1e9).clamp(0.0, f64::from(PUDDLE_MAX_NM));
    let mut out = 0u32;
    let mut left = libm::round(nm);
    for bit in (0..32).rev() {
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
    let keys = world.patch_keys();
    weather_over(world, weather, dt, &keys);
}

/// Runs the weather over the patches `keys`, in their order, for a tick of `dt`. Each cell's tick reads only that
/// cell, so a patch ticked alone, later, gets what it would have got with the rest (streaming's catch-up, §2.5).
pub(crate) fn weather_over(world: &mut World, weather: &Weather, dt: Seconds, keys: &[PatchKey]) {
    let base = nanometres(weather.rain, dt);
    let under =
        weather.front.map_or(base, |f| nanometres(MetersPerSecond::new(weather.rain.value() + f.rain.value()), dt));
    let evaporation = nanometres(weather.evaporation, dt);
    for &key in keys {
        let origin = key.origin();
        let mut cells = Vec::with_capacity(1024);
        for z in 0..PATCH_CELLS {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(origin.x + x, origin.z + z);
                let under_table = weather.water_table.is_some_and(|t| world.surface(cell) <= t.value());
                let soak = conductivity_for(world, cell, dt);
                let rain = if weather.front.is_some_and(|f| f.covers(cell)) { under } else { base };
                cells.push((cell, under_table, soak, rain));
            }
        }
        let Some(patch) = world.patch_mut(key) else { continue };
        for (cell, under, soak, rain) in cells {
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
            // Under a sea or a lake rain and drying are that water's.
            let standing = if patch.flood_mm(cell) > 0 {
                water
            } else {
                water.saturating_add(rain).saturating_sub(soak).saturating_sub(evaporation)
            };
            patch.set_moisture_frost(cell, moisture, frost);
            patch.set_puddle_nm(cell, standing);
        }
    }
}

impl Front {
    /// Whether its rain falls on `cell`: the cell's centre lies under the band.
    fn covers(self, cell: CellPos) -> bool {
        let x = (f64::from(i32::try_from(cell.x).unwrap_or(i32::MAX)) + 0.5) * CELL.value();
        (self.lead.value() - self.width.value()..=self.lead.value()).contains(&x)
    }
}

/// How much water `cell`'s surface soil can take in over `dt`, in nanometres, where its conductivity is cited.
fn conductivity_for(world: &World, cell: CellPos, dt: Seconds) -> Option<u32> {
    let k = conductivity(surface_kind(world, cell)?)?;
    Some(nanometres(MetersPerSecond::new(k), dt))
}
