//! One caving pass over the crests that something has stirred (`stir`): every one planned from one snapshot in parallel, then
//! applied in patch order.
//!
//! Water weakens a face (`terrain.md` §3.6): beside open water, or where it has just stood, a bank is soaked through as far up as the water
//! reached. There it holds by its wet strength and weighs what a full soil does, but the buoyant soil's weight as far up as the water still stands. So a face stands
//! while a flood holds it up and caves as it drains away.

use std::sync::LazyLock;

use rayon::prelude::*;

use kn_terrain_soil::{SoilKind, buoyant_density, flooded_crack, saturated_density, wet_strength};
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use crate::cave::around::{Around, ROWS, exact};
use crate::cave::face::{GRAVITY, stable_height, stands};
use crate::cave::shore::{Shore, toe_height};
use crate::cave::stir::{Cells, crests};
use crate::coord::{CELL, CellPos, DIRS, PATCH_CELLS, PatchKey, UNIT};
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
    /// the crack behind it dry, and with it full of rain ([`sure`]).
    sure: [[f64; 2]; 8],
}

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
    let plans: Vec<Vec<Cave>> = {
        let w: &World = world;
        let least = least(looks.len(), 20);
        let each = looks.par_iter().with_min_len(least).with_max_len(most(looks.len(), least));
        each.map(|look| plan_patch(w, look, &HOLDS)).collect()
    };
    let mut caved = 0u64;
    for cave in plans.iter().flatten() {
        world.set_bank(cave.cell, cave.bank);
        caved = cave.ticks.iter().fold(caved, |sum, &n| sum.saturating_add(n));
        world.deposit_all(cave.cell, cave.ticks);
    }
    caved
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
    Holds { heights, gentle, sure: SoilKind::ALL.map(sure) }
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
fn plan_patch(world: &World, &(key, ref looks): &(PatchKey, Cells), holds: &Holds) -> Vec<Cave> {
    let mut out = Vec::new();
    let o = key.origin();
    let Some(patch) = world.patches.get(key) else { return out };
    let around = Around::new(world, key, looks);
    let dry = world.table(o).is_none();
    // What no crest of the patch is less than, whatever soil it is of.
    let (gentle, sure) =
        if dry { holds.least(patch.kinds(&world.ground), patch.wettest() >= POURING) } else { (0.0, 0.0) };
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
    let holds = (holds, dry, soaked);
    for (z, mut row) in (0..PATCH_CELLS).zip(steep) {
        while row != 0 {
            let x = i64::from(row.trailing_zeros());
            row &= row - 1;
            let spot = Spot::on(world, CellPos::new(o.x + x, o.z + z), Some(patch), 0);
            if let Some(c) = plan_cell(world, &spot, holds, &shores, &around) {
                out.push(c);
            }
        }
    }
    out
}

/// Whether the crest at `spot` fails, and by how much; `dry` where no ground water stands behind it, `soaked` where open water stands by it or has left
/// the ground there full.
fn plan_cell(
    world: &World,
    spot: &Spot,
    (holds, dry, soaked): (&Holds, bool, bool),
    shores: &[Shore],
    around: &Around,
) -> Option<Cave> {
    let (cell, bank) = (spot.cell(), spot.solid_units());
    let kind = spot.kind_at(bank)?;
    let table = holds.heights.get(kind.index())?;
    let gentle = if dry { *holds.gentle.get(kind.index())? } else { 0.0 };
    // Most crests of a heap or a hollow lie flatter than their own kind of soil rubs.
    let top = exact(bank)?;
    // Nor does one fail that is lower than any face of its kind holds: a rut's.
    let cracked = usize::from(spot.moisture() >= POURING);
    let sure = if dry { *holds.sure.get(kind.index())?.get(cracked)? } else { 0.0 };
    if !around.stands_over(cell, top, (gentle, sure.max(SETTLE))) {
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
