//! One caving pass over the crests that something has stirred (`stir`): every one planned from one snapshot in parallel, then
//! applied in patch order.
//!
//! Water weakens a face (`terrain.md` §3.6): beside open water, or where it has just stood, a bank is soaked through as far up as the water
//! reached. There it holds by its wet strength and weighs what a full soil does, but the buoyant soil's weight as far up as the water still stands. So a face stands
//! while a flood holds it up and caves as it drains away.

use std::sync::LazyLock;

use rayon::prelude::*;

use kn_terrain_soil::{Condition, SoilKind, buoyant_density, flooded_crack, saturated_density, wet_strength};
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use crate::cave::around::{Around, Limits, ROWS, exact, limits};
use crate::cave::face::{GRAVITY, stable_height, stands};
use crate::cave::shore::{Shore, toe_height};
use crate::cave::stir::{Cells, crests};
use crate::coord::{BLOCK_CELLS, CELL, CellPos, DIRS, PATCH_CELLS, PatchKey, UNIT};
use crate::patch::FinePatch;
use crate::relax::{SETTLE, floor_u64};
use crate::spread::{least, most};
use crate::world::{Held, Spot, World};

/// The moisture byte from which rain runs off a crest, and into the crack behind it: all but 3 % of its pores full, the step its faces are
/// looked at again on.
const POURING: u8 = 248;

/// How far a crest looks for its toe: eight cells, 1 m (`terrain.md` §4.3, `MARCH`).
pub const MARCH: i64 = 8;

/// A crest that fails: its new bank and the loose ticks its failed bank makes.
struct Cave {
    cell: CellPos,
    bank: i32,
    ticks: [u64; 8],
}

/// What each kind's faces hold.
struct Holds {
    /// The height each kind's face holds over each run, in 40 µm units: `[kind][diagonal][cells − 1]`.
    heights: [[[f64; 8]; 2]; 8],
    /// The flattest slope of friction each kind has however wet it is. A face no steeper stands whatever its water and its frost, short of
    /// ground water seeping out of it, and most of a beach's, a river bed's or a wet field's are not.
    gentle: [f64; 8],
    /// The height each kind's face holds at whatever its water and its frost, in 40 µm units, with no ground water seeping out of it: with
    /// the crack behind it dry, and with it full of rain ([`surest`]).
    sure: [[f64; 2]; 8],
    /// How far under a crest of each kind, by each [`STEP`] of its moisture byte, each toe may lie at the least before the face over it can fail, dry
    /// and with rain in its crack, where no water stands in the ground or on it anywhere near.
    dry: [[[Limits; 2]; STEPS]; 8],
    /// The same by any water, and by its weight in the soil where open water stands or has stood: the look itself says there.
    wet: [[Limits; 2]; 8],
}

/// How many of a moisture byte's steps are taken together, and how many such there are. [`POURING`] is where the last of them begins.
const STEP: u8 = 8;
const STEPS: usize = 32;
const _: () = assert!(POURING == 248);

impl Holds {
    /// The flattest slope of friction of the `kinds` whose bits are set, and the least height a face of any of them holds, in the rain's reach if it `pours`.
    fn least(&self, kinds: u8, pours: bool) -> (f64, f64) {
        let all = self.gentle.iter().zip(&self.sure).enumerate().filter(|(n, _)| kinds >> n & 1 == 1);
        all.fold((f64::INFINITY, f64::INFINITY), |(flat, low), (_, (&gentle, &[dry, wet]))| {
            (flat.min(gentle), low.min(if pours { wet } else { dry }))
        })
    }
}

/// Checks every crest that sees what has changed, drops the ones that fail, and returns the ticks of bank they turned
/// into loose soil.
pub fn cave_pass(world: &mut World) -> u64 {
    if world.unstable.is_empty() {
        return 0;
    }
    let mut looks = crests(&core::mem::take(&mut world.unstable));
    looks.retain(|&(key, _)| world.patches.contains(key));
    let ranges = banks_near(world, &looks);
    let plans: Vec<Vec<Cave>> = {
        let w: &World = world;
        let least = least(looks.len(), 20);
        let each = looks.par_iter().with_min_len(least).with_max_len(most(looks.len(), least));
        each.map(|look| plan_patch(w, look, &HOLDS, &ranges)).collect()
    };
    let mut caved = 0u64;
    for cave in plans.iter().flatten() {
        world.set_bank(cave.cell, cave.bank);
        caved = cave.ticks.iter().fold(caved, |sum, &n| sum.saturating_add(n));
        world.deposit_all(cave.cell, cave.ticks);
    }
    caved
}

/// The lowest and the highest bank of every patch a crest of `looks` can see, its own and the eight round it, by key:
/// one look at each instead of one for every crest, and the macro ground's own range where a patch is not made
/// (`docs/decisions.md` §1526).
fn banks_near(world: &World, looks: &[(PatchKey, Cells)]) -> Vec<(PatchKey, [i64; 2])> {
    let mut keys: Vec<PatchKey> = Vec::with_capacity(9 * looks.len());
    for &(key, _) in looks {
        let (x, z) = key.coords();
        keys.extend((-1..=1).flat_map(|dz| (-1..=1).map(move |dx| PatchKey::at(x + dx, z + dz))));
    }
    keys.sort_unstable();
    keys.dedup();
    let mut out: Vec<(PatchKey, [i64; 2])> = Vec::with_capacity(keys.len());
    let range = |key: &PatchKey| {
        let made = world.patches.get(*key).and_then(FinePatch::bank_range);
        let range = made.map_or_else(
            || {
                let (from, last) = (key.origin(), PATCH_CELLS - 1);
                world.ground.range_units(from, CellPos::new(from.x + last, from.z + last))
            },
            |[low, high]| [i64::from(low), i64::from(high)],
        );
        (*key, range)
    };
    out.par_extend(keys.par_iter().with_min_len(least(keys.len(), 4)).map(range));
    out
}

/// Whether the banks of `key` and the eight patches round it stand `bound` (40 µm units) or more apart anywhere. The
/// banks' own range bounds every fall a crest of the patch can see, since loose soil over a toe only shortens one; a
/// key that is not ranged at all leaves its crests to be looked at.
fn relief_over(ranges: &[(PatchKey, [i64; 2])], key: PatchKey, bound: f64) -> bool {
    let (x, z) = key.coords();
    let (mut low, mut high) = (i64::MAX, i64::MIN);
    for near in (-1..=1).flat_map(|dz| (-1..=1).map(move |dx| PatchKey::at(x + dx, z + dz))) {
        let Ok(at) = ranges.binary_search_by_key(&near, |r| r.0) else { return true };
        let Some(&(_, [lo, hi])) = ranges.get(at) else { return true };
        low = low.min(lo);
        high = high.max(hi);
    }
    high.saturating_sub(low) >= floor_i64(bound)
}

/// `bound` rounded down to a whole number of units, or the most there is where it is past them.
fn floor_i64(bound: f64) -> i64 {
    floor_u64(bound).and_then(|n| i64::try_from(n).ok()).unwrap_or(i64::MAX)
}

/// The height table for every kind and run, worked out once.
static HOLDS: LazyLock<Holds> = LazyLock::new(holds);

/// See [`HOLDS`].
fn holds() -> Holds {
    let mut heights = [[[0.0; 8]; 2]; 8];
    for (row, kind) in heights.iter_mut().zip(SoilKind::ALL) {
        let p = kind.params();
        let gamma = PascalsPerMeter::new(p.bank_density.value() * GRAVITY);
        for (diagonal, runs) in row.iter_mut().enumerate() {
            let step = if diagonal == 1 { libm::sqrt(2.0) } else { 1.0 };
            for (cells, h) in (1u32..).zip(runs.iter_mut()) {
                let run = Meters::new(f64::from(cells) * step * CELL.value());
                *h = stable_height(p.cohesion, p.friction, gamma, run).value() / UNIT.value();
            }
        }
    }
    // Friction only falls, or only rises, with its water: the least is at one end.
    let slope = |kind: SoilKind, full: f64| libm::tan(wet_strength(kind, full).1.value());
    let gentle = SoilKind::ALL.map(|kind| 0.999 * slope(kind, 0.0).min(slope(kind, 1.0)));
    let sure = SoilKind::ALL.map(surest);
    let mut wet = [[[[0.0; 8]; 2]; 2]; 8];
    for ((out, sure), &gentle) in wet.iter_mut().zip(&sure).zip(&gentle) {
        *out = sure.map(|sure| limits(gentle, sure.max(SETTLE)));
    }
    Holds { heights, gentle, sure, dry: SoilKind::ALL.map(by_moisture), wet }
}

/// See [`Holds::dry`] (`docs/decisions.md` §1587): the height a face holds by the least cohesion and the least friction that the soil has in each step,
/// for it rises with both. Frost only adds to them.
pub(super) fn by_moisture(kind: SoilKind) -> [[Limits; 2]; STEPS] {
    let gamma = kind.params().bank_density.value() * GRAVITY;
    let mut out = [[[[0.0; 8]; 2]; 2]; STEPS];
    for (out, first) in out.iter_mut().zip((0..=u8::MAX).step_by(usize::from(STEP))) {
        let (mut cohesion, mut slope, mut most) = (f64::INFINITY, f64::INFINITY, 0.0_f64);
        for byte in first..=first + (STEP - 1) {
            let soil = Condition::wet(f64::from(byte) / 255.0).soil(kind, Meters::new(1.0));
            let rubs = libm::tan(soil.friction.value());
            (cohesion, slope, most) = (cohesion.min(soil.cohesion.value()), slope.min(rubs), most.max(rubs));
        }
        // The water in a crack takes the most from the soil that rubs the most, and in the crack of a crest it may be soil of any other step's.
        let left = flooded_crack(Radians::new(libm::atan(most.max(STEEPEST))), PascalsPerMeter::new(gamma));
        *out = [1.0, left].map(|left| {
            [1.0, core::f64::consts::SQRT_2].map(|step| {
                [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0].map(|cells| {
                    // A face that is more than the settling higher than it holds is one that fails.
                    0.99 * planar((cohesion * left, slope), gamma, cells * step * CELL.value()) / UNIT.value() + SETTLE
                })
            })
        });
    }
    out
}

/// A slope of friction no soil has more of: 60°'s.
const STEEPEST: f64 = 1.733;

/// [`stable_height`] in one sum, in soil whose friction has the slope `rubs`: with `K = 4 c cos φ / γ + r cos φ` Culmann's balance
/// `γ (L − r cos φ − h sin φ) = 4 c cos φ`, `L² = h² + r²`, is a quadratic in the height.
fn planar((cohesion, rubs): (f64, f64), unit_weight: f64, run: f64) -> f64 {
    let cos = 1.0 / libm::sqrt(1.0 + rubs * rubs);
    let k = (4.0 * cohesion / unit_weight + run) * cos;
    (rubs * cos * k + libm::sqrt((k * k - run * run * cos * cos).max(0.0))) / (cos * cos)
}

/// See [`Holds::sure`]: Culmann's height of a vertical face with no friction, `4 c / γ`, which no face of the same cohesion and weight holds less
/// than, at the least cohesion `kind` has by any water, as heavy as it gets; over it, the most that water in the crack takes. Frost and the damp
/// between a sand's grains only add to what holds.
pub(super) fn sure(kind: SoilKind) -> [f64; 2] {
    let wet = || (0..=u8::MAX).map(|byte| wet_strength(kind, f64::from(byte) / 255.0));
    let cohesion = wet().map(|(c, _)| c.value()).fold(f64::INFINITY, f64::min);
    let friction = wet().map(|(_, phi)| phi.value()).fold(0.0, f64::max);
    let dry = 0.99 * 4.0 * cohesion / (saturated_density(kind).value() * GRAVITY) / UNIT.value();
    let light = PascalsPerMeter::new(buoyant_density(kind).value() * GRAVITY);
    [dry, dry * flooded_crack(Radians::new(friction), light)]
}

/// The least height a face of `kind` holds over the shortest run a crest looks along, one cell, in 40 µm units: by any
/// water in it, as heavy as it gets, rubbing nothing, with the crack behind it dry and with it full. A face over a
/// longer run holds more and the march looks along no shorter one, so no crest of that kind fails under this. [`sure`]
/// is the same for a vertical face, which holds least of any and so lets fewer crests be passed over; this is never
/// less than that (`docs/decisions.md` §1526).
pub(super) fn surest(kind: SoilKind) -> [f64; 2] {
    let gamma = PascalsPerMeter::new(saturated_density(kind).value() * GRAVITY);
    let wet = || (0..=u8::MAX).map(|byte| wet_strength(kind, f64::from(byte) / 255.0));
    // With no friction at all: water seeping out of a face rubs away as much of it as it likes (`World::dry_share`).
    let least =
        wet().map(|(c, _)| stable_height(c, Radians::new(0.0), gamma, CELL).value()).fold(f64::INFINITY, f64::min);
    let friction = wet().map(|(_, phi)| phi.value()).fold(0.0, f64::max);
    let light = PascalsPerMeter::new(buoyant_density(kind).value() * GRAVITY);
    let dry = 0.99 * least / UNIT.value();
    let [flat, cracked] = sure(kind);
    [(dry).max(flat), (dry * flooded_crack(Radians::new(friction), light)).max(cracked)]
}

/// A crest as the water and the frost in it leave it.
struct Weathered {
    held: Held,
    /// Its unit weight, N/m³, and whether rain runs off it.
    gamma: f64,
    pours: bool,
}

/// Whether rain runs off the crest at `cell` and into the crack behind it: over open water, and on ground that is not frozen.
fn pours(world: &World, cell: CellPos) -> bool {
    let state = world.condition(cell);
    world.moisture(cell) >= POURING && world.flooded(cell) <= 0.0 && state.frozen <= state.thawed
}

impl Weathered {
    fn of(world: &World, cell: CellPos, kind: SoilKind) -> Self {
        let gamma = kind.params().bank_density.value() * GRAVITY;
        Self { held: world.held(cell, kind), gamma, pours: pours(world, cell) }
    }

    /// The same `high` units over a `toe` that open water stands on, or has just left; none where none has.
    fn over(world: &World, [cell, toe]: [CellPos; 2], kind: SoilKind, high: f64) -> Option<Self> {
        let metres = high * UNIT.value();
        let (soaked, under) = (world.soaked(toe).min(metres), world.flooded(toe).min(metres));
        if soaked <= 0.0 {
            return None;
        }
        let dry = if world.flooded(cell) > 0.0 { 0.0 } else { metres - soaked };
        let full = metres - dry - under;
        let weight = dry * kind.params().bank_density.value()
            + full * saturated_density(kind).value()
            + under * buoyant_density(kind).value();
        let gamma = weight / metres * GRAVITY;
        Some(Self { held: world.held_over(cell, kind, dry), gamma, pours: pours(world, cell) })
    }

    /// The height, 40 µm units, that it holds over a `run`, m, down a face `high` units to `toe`; `high` itself where that stands.
    fn holds(&self, world: &World, [cell, toe]: [CellPos; 2], (high, run): (f64, f64)) -> f64 {
        let metres = high * UNIT.value();
        let (cohesion, rubs) = self.held.mean([0.0, metres]);
        let gamma = PascalsPerMeter::new(self.gamma);
        let rubs = rubs * world.dry_share([cell, toe], metres, gamma);
        let cohesion =
            if self.pours { cohesion * flooded_crack(Radians::new(libm::atan(rubs)), gamma) } else { cohesion };
        if stands((cohesion, rubs), self.gamma, [metres, run]) {
            return high;
        }
        let friction = Radians::new(libm::atan(rubs));
        stable_height(Pascals::new(cohesion), friction, gamma, Meters::new(run)).value() / UNIT.value()
    }
}

/// Those of the crests `looks` of patch `key` that fail.
fn plan_patch(
    world: &World,
    &(key, ref looks): &(PatchKey, Cells),
    holds: &Holds,
    ranges: &[(PatchKey, [i64; 2])],
) -> Vec<Cave> {
    let mut out = Vec::new();
    let o = key.origin();
    let Some(patch) = world.patches.get(key) else { return out };
    let dry = world.table(o).is_none();
    // What no crest of the patch is less than, whatever soil it is of.
    let (gentle, sure) =
        if dry { holds.least(patch.kinds(&world.ground), patch.wettest() >= POURING) } else { (0.0, 0.0) };
    // Before the ground round the patch is read at all: where its banks nowhere stand that far apart, no crest of it
    // can fail, and a rutted field's patches are nearly all of that kind.
    if dry && !relief_over(ranges, key, sure.max(SETTLE)) {
        return out;
    }
    let around = Around::new(world, key, looks);
    let mut left = around.high(sure.max(SETTLE));
    left.iter_mut().zip(looks).for_each(|(row, look)| *row &= look);
    if left == [0; ROWS] {
        return out;
    }
    let mut steep = around.steep(gentle);
    steep.iter_mut().zip(left).for_each(|(row, look)| *row &= u64::from(look));
    if steep == [0; ROWS] {
        return out;
    }
    let shores = world.shores_near(key, 1.5);
    // Every toe lies in one of the nine patches round the crest's.
    const { assert!(MARCH <= PATCH_CELLS) };
    let mut near = (-1..=1).flat_map(|z| (-1..=1).map(move |x| CellPos::new(x * PATCH_CELLS, z * PATCH_CELLS)));
    let soaked = near.any(|by| {
        let near = PatchKey::of(CellPos::new(o.x + by.x, o.z + by.z));
        world.patches.get(near).is_some_and(|patch| !patch.is_dry())
    });
    let by_water = soaked || !shores.is_empty();
    // The ground's own moisture under each of the patch's blocks, looked up once.
    let under = [(0, 0), (1, 0), (0, 1), (1, 1)]
        .map(|(x, z)| world.ground.base_moisture(CellPos::new(o.x + x * BLOCK_CELLS, o.z + z * BLOCK_CELLS)));
    let mut bounds = Bounds { holds, dry, by_water, last: None };
    let holds = (holds, dry, soaked);
    for (z, mut row) in (0..PATCH_CELLS).zip(steep) {
        while row != 0 {
            let x = i64::from(row.trailing_zeros());
            row &= row - 1;
            let spot = Spot::on(world, CellPos::new(o.x + x, o.z + z), Some(patch), 0);
            let block = usize::try_from(2 * (z / BLOCK_CELLS) + x / BLOCK_CELLS).unwrap_or(0);
            let under = under.get(block).copied().unwrap_or(0);
            if let Some(c) = plan_cell(world, &spot, holds, (&mut bounds, under), &shores, &around) {
                out.push(c);
            }
        }
    }
    out
}

/// How far down the toes round one crest of a patch after another may lie before it is worth a look ([`Holds::dry`]).
struct Bounds<'a> {
    holds: &'a Holds,
    /// Whether no ground water stands behind the patch's faces, and whether open water stands by them or has.
    dry: bool,
    by_water: bool,
    /// The last crest's, by its kind, the steps of the moisture in its topsoil and under it, and the rain in its crack: most are the next one's too.
    last: Option<([usize; 4], Limits)>,
}

impl Bounds<'_> {
    /// Those of a crest of `kind` with this moisture in its topsoil and `under` it.
    fn of(&mut self, kind: SoilKind, [topsoil, under]: [u8; 2]) -> Option<&Limits> {
        let (kind, cracked) = (kind.index(), usize::from(topsoil >= POURING));
        let step = |byte: u8| usize::from(byte / STEP);
        let key = [kind, step(topsoil), step(under), cracked];
        if self.last.is_none_or(|(last, _)| last != key) {
            let limits = if !self.dry {
                [[SETTLE; 8]; 2]
            } else if self.by_water {
                *self.holds.wet.get(kind)?.get(cracked)?
            } else {
                // The weather's water in the topsoil and the ground's own under it: a face that holds by both holds by any mean of them.
                let rows = self.holds.dry.get(kind)?;
                let [mut limits, under] =
                    [*rows.get(step(topsoil))?.get(cracked)?, *rows.get(step(under))?.get(cracked)?];
                limits.as_flattened_mut().iter_mut().zip(under.as_flattened()).for_each(|(a, b)| *a = a.min(*b));
                limits
            };
            self.last = Some((key, limits));
        }
        self.last.as_ref().map(|(_, limits)| limits)
    }
}

/// Whether the crest at `spot` fails, and by how much; `dry` where no ground water stands behind it, `soaked` where open water stands by it or has left
/// the ground there full.
fn plan_cell(
    world: &World,
    spot: &Spot,
    (holds, dry, soaked): (&Holds, bool, bool),
    (bounds, under): (&mut Bounds<'_>, u8),
    shores: &[Shore],
    around: &Around,
) -> Option<Cave> {
    let (cell, bank) = (spot.cell(), spot.solid_units());
    let kind = spot.kind_at(bank)?;
    let table = holds.heights.get(kind.index())?;
    let gentle = if dry { *holds.gentle.get(kind.index())? } else { 0.0 };
    // Most crests of a heap or a hollow lie flatter than their own kind of soil rubs.
    let top = exact(bank)?;
    // Nor does one fail that is lower than any face of its kind holds by its water: a rut's.
    let limits = bounds.of(kind, [spot.moisture(), under])?;
    if !around.stands_over(cell, top, limits) {
        return None;
    }
    // Read once a face stands under it, and nothing of it where its kind's own table holds.
    let mut state: Option<Option<Weathered>> = None;
    let mut drop = 0.0f64;
    for d in &DIRS {
        let runs = table.get(usize::from(d.diagonal))?;
        let mut toe = cell;
        for (cells, &hold) in (1u32..).zip(runs) {
            toe = toe.step(*d);
            let surface = around.at(toe)?;
            let surface = if shores.is_empty() { surface } else { toe_height(shores, cell, toe, surface) };
            if top - surface <= SETTLE {
                continue;
            }
            let step = if d.diagonal { libm::sqrt(2.0) } else { 1.0 };
            let face = (top - surface, f64::from(cells) * step * CELL.value());
            if face.0 * UNIT.value() <= face.1 * gentle {
                continue;
            }
            let state =
                state.get_or_insert_with(|| (!world.plain(cell, kind)).then(|| Weathered::of(world, cell, kind)));
            let over = if soaked { Weathered::over(world, [cell, toe], kind, top - surface) } else { None };
            let hold = match over {
                Some(wet) => wet.holds(world, [cell, toe], face),
                None => state.as_ref().map_or(hold, |s| s.holds(world, [cell, toe], face)),
            };
            let need = top - surface - hold;
            if need > SETTLE {
                drop = drop.max(need);
            }
        }
    }
    if drop <= 0.0 {
        return None;
    }
    // Whole units, rounded up so the crest ends at or below the height it holds, and never into bedrock.
    let whole = i64::try_from(floor_u64(drop)?).ok()? + 1;
    let (units, ticks) = world.cut_ticks(cell, whole)?;
    Some(Cave { cell, bank: i32::try_from(bank - units).ok()?, ticks })
}
