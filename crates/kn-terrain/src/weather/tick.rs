//! The 1 Hz weather tick over the made patches (`terrain.md` §3.6).
//!
//! Rain stands on the ground, soaks into it, drains and dries, and frost goes into it and out again, each cell by its own soil and its own water
//! ([`super::ground`]); ground under the water table is saturated. What a wheel pressed into a cell stays as deep as it was when the weather
//! wets or dries the soil: the pressure the cell remembers it by changes with its law.

use kn_terrain_soil::{REFERENCE_WIDTH, SoilKind};
use kn_terrain_world::{CELL, CellPos, Depths, PATCH_CELLS, PUDDLE_MAX_NM, PatchKey, World};
use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds};

use super::ground::{Cell, Falls};
use super::heave::{Heave, heave};
use super::paved::{Lay, standing};
use crate::contact::bank_law;

/// The weather over the terrain, as the weather systems (plan 1.30, 1.31) will pass it; for now the caller's.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Weather {
    /// Rain falling, as a depth of water per second.
    pub rain: MetersPerSecond,
    /// Water evaporating from standing water, as a depth per second.
    pub evaporation: MetersPerSecond,
    /// The water table's height, where there is one and nothing keeps the ground water itself ([`World::table`]).
    pub water_table: Option<Meters>,
    /// A band of rain passing over, where there is one: its rain falls on top of [`Self::rain`].
    pub front: Option<Front>,
    /// The temperature the bare ground's surface is at, which its frost goes by: none leaves what frost there is as it is.
    pub skin: Option<Kelvin>,
    /// What it does to ground that a roof keeps the rain, the sky or the sun off ([`World::set_roofs`]).
    pub shades: Shades,
}

/// How ground dries and what its surface is at, out of the sight of the sun or the whole sky.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shade {
    /// Water evaporating from standing water, as a depth per second.
    pub evaporation: MetersPerSecond,
    /// The bare ground's temperature, as [`Weather::skin`].
    pub skin: Option<Kelvin>,
}

/// The weather under and beside a roof (`weather-precip.md` §2.4, `weather-radiation.md` §3.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shades {
    /// How far the wind drives the rain in x and z for each metre it falls.
    pub rain: [f64; 2],
    /// How far the sun's light goes in x and z for each metre down; none at night.
    pub light: Option<[f64; 2]>,
    /// Ground a roof stands straight over, which sees the roof for a sky.
    pub roofed: Shade,
    /// Ground in the shadow of a roof, a caster ([`World::set_casters`]) or a hill under the open sky.
    pub shaded: Shade,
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

/// Runs the weather over every made patch, in patch order, for a tick of `dt`; what [`weather_over`] gives back.
pub(crate) fn weather_tick(world: &mut World, weather: &Weather, dt: Seconds) -> Vec<(PatchKey, f64)> {
    let keys = world.patch_keys();
    weather_over(world, weather, dt, &keys)
}

/// Runs the weather over the patches `keys`, in their order, for a tick of `dt`. Each cell's tick reads only that
/// cell, so a patch ticked alone, later, gets what it would have got with the rest (streaming's catch-up, §2.5), but for the hills' shadows, which
/// go by the ground round it as it stands then.
///
/// Gives back the patches a thaw has slumped the ruts of and how far, as the exponent of the ground at their middle ([`heave`]).
pub(crate) fn weather_over(
    world: &mut World,
    weather: &Weather,
    dt: Seconds,
    keys: &[PatchKey],
) -> Vec<(PatchKey, f64)> {
    let mut slumped = Vec::new();
    let base = nanometres(weather.rain, dt);
    let under =
        weather.front.map_or(base, |f| nanometres(MetersPerSecond::new(weather.rain.value() + f.rain.value()), dt));
    let evaporation = nanometres(weather.evaporation, dt);
    for &key in keys {
        let origin = key.origin();
        let middle = CellPos::new(origin.x + PATCH_CELLS / 2, origin.z + PATCH_CELLS / 2);
        let mut cells = Vec::with_capacity(1024);
        let mut lay = None;
        let behind = weather.shades.light.map(|light| hidden(world, origin, light));
        for z in 0..PATCH_CELLS {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(origin.x + x, origin.z + z);
                let rain = if weather.front.is_some_and(|f| f.covers(cell)) { under } else { base };
                let mut falls = Falls { rain, evaporation, skin: weather.skin, dt };
                if !world.roofs().is_empty() || !world.casters().is_empty() || behind.is_some_and(|b| b != 0) {
                    let hill = behind.is_some_and(|b| b & bit(x, z) != 0);
                    falls = kept_off(world, weather, (cell, hill), falls);
                }
                if surface_kind(world, cell).is_none() {
                    cells.extend(on_paving(world, &mut lay, cell, &falls));
                } else {
                    cells.extend(weathered(world, weather, cell, &falls));
                }
            }
        }
        for (cell, now, standing) in cells {
            if let Some(thaw) = thawed(world, cell, now) {
                // The ground forgets the loads that packed it as it loosens.
                world.remould(cell, |p| p * kn_math::det::exp(-thaw.strength));
                if cell == middle && thaw.shape > 0.0 {
                    slumped.push((key, thaw.shape));
                }
            }
            set_ground(world, cell, now);
            if let Some(patch) = world.patch_mut(key) {
                patch.set_puddle_nm(cell, standing);
            }
        }
    }
    slumped
}

/// What a thaw does to `cell` as its ground goes to `now`.
fn thawed(world: &World, cell: CellPos, (moisture, now): (u8, Depths)) -> Option<Heave> {
    let was = world.patch(PatchKey::of(cell))?.depths(cell);
    if was.frozen == 0 {
        return None;
    }
    heave(surface_kind(world, cell)?, f64::from(moisture) / 255.0, (was, now))
}

/// How many cells across the squares are that a hill's shadow is found for: a metre.
const SQUARE: i64 = 8;

/// The bit of [`hidden`] for the cell `x` and `z` into its patch.
const fn bit(x: i64, z: i64) -> u16 {
    1 << (z / SQUARE * (PATCH_CELLS / SQUARE) + x / SQUARE)
}

/// Which squares of the patch whose first cell is `origin` the ground itself hides from the sun, a bit each, each by its middle.
fn hidden(world: &World, origin: CellPos, light: [f64; 2]) -> u16 {
    let mut out = 0;
    for z in (0..PATCH_CELLS).step_by(8) {
        for x in (0..PATCH_CELLS).step_by(8) {
            let middle = CellPos::new(origin.x + x + SQUARE / 2, origin.z + z + SQUARE / 2);
            if world.behind_ground(middle, light) {
                out |= bit(x, z);
            }
        }
    }
    out
}

/// `falls` on `cell` as the roofs over the world let it through, and what the beam gets past, `hill` saying whether the ground itself is in its way.
fn kept_off(world: &World, weather: &Weather, (cell, hill): (CellPos, bool), mut falls: Falls) -> Falls {
    let shades = &weather.shades;
    if world.sheltered(cell, shades.rain) {
        falls.rain = 0;
    }
    if world.sheltered(cell, [0.0; 2]) {
        let Shade { evaporation, skin } = shades.roofed;
        return Falls { evaporation: nanometres(evaporation, falls.dt), skin, ..falls };
    }
    let Some(light) = shades.light else { return falls };
    let lit = if hill || world.sheltered(cell, light) { 0.0 } else { world.passes(cell, light) };
    if lit >= 1.0 {
        return falls;
    }
    // In part of the beam it is part of the way between the two.
    let Shade { evaporation, skin } = shades.shaded;
    let dries = evaporation.value() + lit * (weather.evaporation.value() - evaporation.value());
    let evaporation = nanometres(MetersPerSecond::new(dries), falls.dt);
    let skin = match (skin, falls.skin) {
        (Some(dark), Some(sun)) => Kelvin::new(dark.value() + lit * (sun.value() - dark.value())),
        (dark, _) => dark,
    };
    Falls { evaporation, skin, ..falls }
}

/// The ground of `cell` after `falls`, its moisture byte and the rest of it, and the water standing on it; none where nothing soaks, on bare rock.
fn weathered(world: &World, weather: &Weather, cell: CellPos, falls: &Falls) -> Option<(CellPos, (u8, Depths), u32)> {
    let patch = world.patch(PatchKey::of(cell))?;
    let (moisture, _) = patch.moisture_frost(cell)?;
    let was = Cell {
        kind: surface_kind(world, cell)?,
        moisture,
        depths: patch.depths(cell),
        standing: patch.puddle_nm(cell)?,
        snow: patch.snow(cell)?,
    };
    if patch.flood_mm(cell) > 0 {
        // Under a sea or a lake rain and drying are that water's.
        return Some((cell, (SATURATED, Depths { damp: 0, ..was.depths }), was.standing));
    }
    if world.table(cell).or(weather.water_table).is_some_and(|t| world.surface(cell) <= t.value()) {
        // Drowned ground is full and takes in nothing more.
        let standing = was.standing.saturating_add(falls.rain).saturating_sub(falls.evaporation);
        return Some((cell, (SATURATED, Depths { damp: 0, ..was.depths }), standing));
    }
    let now = was.weathered(falls);
    Some((cell, (now.moisture, now.depths), now.standing))
}

/// The ground of `cell`, bare rock or paving, as it was, and the water standing on it after `falls`; none where it is dry and
/// stays so. `lay` is its patch's, made once one of its cells is wet.
fn on_paving(
    world: &World,
    lay: &mut Option<Lay>,
    cell: CellPos,
    falls: &Falls,
) -> Option<(CellPos, (u8, Depths), u32)> {
    let key = PatchKey::of(cell);
    let patch = world.patch(key)?;
    let was = patch.puddle_nm(cell)?;
    if (was == 0 && falls.rain == 0) || patch.flood_mm(cell) > 0 {
        return None;
    }
    let lay = lay.get_or_insert_with(|| Lay::of(world, key));
    Some((cell, (patch.moisture_frost(cell)?.0, patch.depths(cell)), standing(lay, cell, was, falls)))
}

/// Sets `cell`'s ground, the depth it was pressed to left as it was.
fn set_ground(world: &mut World, cell: CellPos, (moisture, depths): (u8, Depths)) {
    let key = PatchKey::of(cell);
    let Some(patch) = world.patch(key) else { return };
    let changed = patch.moisture_frost(cell).is_some_and(|(was, _)| was != moisture);
    let pressed = changed && patch.compaction(cell).is_some_and(|c| c > 0);
    let solid = world.solid_units(cell);
    let before = pressed.then(|| bank_law(world, cell, solid));
    world.set_ground(cell, moisture, depths);
    let Some(old) = before else { return };
    let new = bank_law(world, cell, solid);
    if old != new {
        world.remould(cell, |p| new.pressure(REFERENCE_WIDTH, old.sinkage(REFERENCE_WIDTH, p)));
    }
}

impl Front {
    /// Whether its rain falls on `cell`: the cell's centre lies under the band.
    fn covers(self, cell: CellPos) -> bool {
        let x = (f64::from(i32::try_from(cell.x).unwrap_or(i32::MAX)) + 0.5) * CELL.value();
        (self.lead.value() - self.width.value()..=self.lead.value()).contains(&x)
    }
}
