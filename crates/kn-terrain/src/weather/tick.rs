//! The 1 Hz weather tick over the made patches (`terrain.md` §3.6).
//!
//! Rain stands on the ground, soaks into it, drains and dries, and frost goes into it and out again, each cell by its own soil and its own water
//! ([`super::ground`]); ground under the water table is saturated. What a wheel pressed into a cell stays as deep as it was when the weather
//! wets or dries the soil: the pressure the cell remembers it by changes with its law.

use kn_terrain_soil::{Condition, REFERENCE_WIDTH, SoilKind};
use kn_terrain_world::{
    CELL, CellPos, Depths, FinePatch, Laid, PATCH_CELLS, PUDDLE_MAX_NM, PatchKey, Walk, World, as_remembered, least,
};
use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals, Seconds, floor_u64};
use rayon::prelude::*;

use super::ground::{Cell, Falls};
use super::heave::{Heave, heave};
use super::paved::{Lay, standing};
use crate::contact::bank_laws;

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
    kind_on(&mut world.walk(), cell)
}

/// [`surface_kind`] of a cell that a `walk` comes to.
fn kind_on(walk: &mut Walk<'_>, cell: CellPos) -> Option<SoilKind> {
    let loose = walk.loose_ticks(cell);
    if loose != [0; 8] {
        let kinds = SoilKind::ALL.iter().zip(loose).filter(|(_, n)| *n > 0);
        return kinds.max_by_key(|(k, n)| (*n, core::cmp::Reverse(k.index()))).map(|(k, _)| *k);
    }
    let spot = walk.spot(cell);
    spot.kind_at(spot.solid_units())
}

/// Nanometres of water in `rate` over `dt`, rounded to the nearest nanometre (bounded to the puddle's range, so
/// the conversion is exact).
pub(crate) fn nanometres(rate: MetersPerSecond, dt: Seconds) -> u32 {
    let nm = (rate.value() * dt.value() * 1e9).clamp(0.0, f64::from(PUDDLE_MAX_NM));
    floor_u64(libm::round(nm)).and_then(|n| u32::try_from(n).ok()).unwrap_or(0)
}

/// Runs the weather over every made patch, in patch order, for a tick of `dt`; what [`weather_over`] gives back.
pub(crate) fn weather_tick(world: &mut World, weather: &Weather, dt: Seconds) -> Vec<(PatchKey, f64)> {
    let keys = world.patch_keys();
    weather_over(world, weather, dt, &keys, &mut Vec::new())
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
    still: &mut Vec<PatchKey>,
) -> Vec<(PatchKey, f64)> {
    let base = nanometres(weather.rain, dt);
    let under =
        weather.front.map_or(base, |f| nanometres(MetersPerSecond::new(weather.rain.value() + f.rain.value()), dt));
    let evaporation = nanometres(weather.evaporation, dt);
    let falls = Falls { rain: base, evaporation, skin: weather.skin, dt };
    let mut slumped = Vec::new();
    for keys in keys.chunks(AT_ONCE) {
        let seen: &World = world;
        let each: Vec<Ticked> = keys
            .par_iter()
            .with_min_len(least(keys.len(), 150))
            .map(|&key| ticked(seen, weather, key, (falls, under)))
            .collect();
        let (mut laid, shapes): (Vec<_>, Vec<_>) = each.into_iter().unzip();
        // A patch whose turn changed nothing, and that nothing slumped, is told to the caller, which leaves it out of
        // its next turns until something stirs it (`docs/decisions.md` §1651).
        still.extend(
            laid.iter()
                .zip(&shapes)
                .filter(|((_, cells), shape)| cells.is_empty() && shape.is_none())
                .map(|((key, _), _)| *key),
        );
        slumped.extend(keys.iter().copied().zip(shapes).filter_map(|(key, shape)| Some((key, shape?))));
        laid.sort_unstable_by_key(|(key, _)| *key);
        world.lay_grounds(&laid);
    }
    slumped
}

/// How many patches' cells are found before they are laid: enough to share out, and no more of them held than that.
const AT_ONCE: usize = 256;

/// What a tick makes of a patch: its cells that change, and the exponent of a rut's shape that a thaw takes at its middle, where one does.
type Ticked = ((PatchKey, Vec<Laid>), Option<f64>);

/// The patch `key` of `world` after `weather`, whose rain is `under` where its front is and the rest `falls` everywhere.
fn ticked(world: &World, weather: &Weather, key: PatchKey, (falls, under): (Falls, u32)) -> Ticked {
    let origin = key.origin();
    let middle = CellPos::new(origin.x + PATCH_CELLS / 2, origin.z + PATCH_CELLS / 2);
    let (mut cells, mut slumped, mut lay, mut last) = (Vec::new(), None, None, None);
    let Some(patch) = world.patch(key) else { return ((key, cells), slumped) };
    let mut walk = world.walk();
    let behind = weather.shades.light.map(|light| hidden(world, origin, light));
    let kept = !world.roofs().is_empty() || !world.casters().is_empty() || behind.is_some_and(|b| b != 0);
    for z in 0..PATCH_CELLS {
        for x in 0..PATCH_CELLS {
            let cell = CellPos::new(origin.x + x, origin.z + z);
            let rain = if weather.front.is_some_and(|f| f.covers(cell)) { under } else { falls.rain };
            let mut falls = Falls { rain, ..falls };
            if kept {
                let hill = behind.is_some_and(|b| b & bit(x, z) != 0);
                falls = kept_off(world, weather, (cell, hill), falls);
            }
            let kind = kind_on(&mut walk, cell);
            let now = match kind {
                Some(kind) => weathered(world, weather, (cell, patch, kind), (&falls, &mut last)),
                None => on_paving(world, &mut lay, (cell, patch), &falls),
            };
            let Some(((moisture, depths), puddle_nm)) = now else { continue };
            let thaw = thawed(patch, (cell, kind), (moisture, depths));
            if let Some(thaw) = thaw.filter(|t| cell == middle && t.shape > 0.0) {
                slumped = Some(thaw.shape);
            }
            let laid =
                Laid { cell, moisture, depths, puddle_nm, pressure: remembers(world, (cell, patch), moisture, thaw) };
            if !laid.is_on(patch) {
                cells.push(laid);
            }
        }
    }
    ((key, cells), slumped)
}

/// The pressure `cell` remembers once its moisture byte is `moisture` and it has been through `thaw`: none where it stays as it was.
///
/// The ground forgets the loads that packed it as it loosens; and the depth it was pressed to stays as it was, so where its law changes the
/// pressure that stands for it does.
fn remembers(
    world: &World,
    (cell, patch): (CellPos, &FinePatch),
    moisture: u8,
    thaw: Option<Heave>,
) -> Option<Pascals> {
    if patch.compaction(cell).is_none_or(|c| c == 0) {
        return None;
    }
    let loosened = thaw.map(|t| world.preconsolidation(cell) * kn_math::det::exp(-t.strength));
    if patch.moisture_frost(cell).is_none_or(|(was, _)| was == moisture) {
        return loosened;
    }
    let states = [world.moisture(cell), moisture].map(|byte| Condition::wet(f64::from(byte) / 255.0));
    let spot = world.spot(cell);
    let [old, new] = bank_laws(&spot, spot.solid_units(), states);
    if old == new {
        return loosened;
    }
    let from = loosened.map_or_else(|| world.preconsolidation(cell), as_remembered);
    Some(new.pressure(REFERENCE_WIDTH, old.sinkage(REFERENCE_WIDTH, from)))
}

/// What a thaw does to `cell`, its surface of `kind`, as its ground goes to `now`.
fn thawed(
    patch: &FinePatch,
    (cell, kind): (CellPos, Option<SoilKind>),
    (moisture, now): (u8, Depths),
) -> Option<Heave> {
    let was = patch.depths(cell);
    if was.frozen == 0 {
        return None;
    }
    heave(kind?, f64::from(moisture) / 255.0, (was, now))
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

/// A cell of ground, what fell on it, and what it is after.
type After = (Cell, Falls, Cell);

/// The ground of `cell` after `falls`, its moisture byte and the rest of it, and the water standing on it; none where nothing soaks, on bare rock.
/// Most of a patch's cells are as the one before them: `last` is what the last one worked out came to.
fn weathered(
    world: &World,
    weather: &Weather,
    (cell, patch, kind): (CellPos, &FinePatch, SoilKind),
    (falls, last): (&Falls, &mut Option<After>),
) -> Option<((u8, Depths), u32)> {
    let (moisture, _) = patch.moisture_frost(cell)?;
    let was =
        Cell { kind, moisture, depths: patch.depths(cell), standing: patch.puddle_nm(cell)?, snow: patch.snow(cell)? };
    if patch.flood_mm(cell) > 0 {
        // Under a sea or a lake rain and drying are that water's.
        return Some(((SATURATED, Depths { damp: 0, ..was.depths }), was.standing));
    }
    if world.table(cell).or(weather.water_table).is_some_and(|t| world.surface(cell) <= t.value()) {
        // Drowned ground is full and takes in nothing more.
        let standing = was.standing.saturating_add(falls.rain).saturating_sub(falls.evaporation);
        return Some(((SATURATED, Depths { damp: 0, ..was.depths }), standing));
    }
    let now = match last {
        Some((cell, fell, now)) if *cell == was && fell == falls => *now,
        _ => last.insert((was, *falls, was.weathered(falls))).2,
    };
    Some(((now.moisture, now.depths), now.standing))
}

/// The ground of `cell`, bare rock or paving, as it was, and the water standing on it after `falls`; none where it is dry and
/// stays so. `lay` is its patch's, made once one of its cells is wet.
fn on_paving(
    world: &World,
    lay: &mut Option<Lay>,
    (cell, patch): (CellPos, &FinePatch),
    falls: &Falls,
) -> Option<((u8, Depths), u32)> {
    let was = patch.puddle_nm(cell)?;
    if (was == 0 && falls.rain == 0) || patch.flood_mm(cell) > 0 {
        return None;
    }
    let lay = lay.get_or_insert_with(|| Lay::of(world, PatchKey::of(cell)));
    Some(((patch.moisture_frost(cell)?.0, patch.depths(cell)), standing(lay, cell, was, falls)))
}

impl Front {
    /// Whether its rain falls on `cell`: the cell's centre lies under the band.
    fn covers(self, cell: CellPos) -> bool {
        let x = (f64::from(i32::try_from(cell.x).unwrap_or(i32::MAX)) + 0.5) * CELL.value();
        (self.lead.value() - self.width.value()..=self.lead.value()).contains(&x)
    }
}
