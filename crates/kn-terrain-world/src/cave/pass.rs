//! One caving pass over the patches marked unstable: every crest planned from one snapshot in parallel, then
//! applied in patch order.
//!
//! Water weakens a face (`terrain.md` §3.6): beside open water, or where it has just stood, a bank is soaked through as far up as the water
//! reached. There it holds by its wet strength and weighs what a full soil does, but the buoyant soil's weight as far up as the water still stands. So a face stands
//! while a flood holds it up and caves as it drains away.

use rayon::prelude::*;

use kn_terrain_soil::{SoilKind, buoyant_density, flooded_crack, saturated_density, wet_strength};
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use crate::cave::face::{GRAVITY, stable_height, stands};
use crate::cave::shore::{Shore, toe_height};
use crate::coord::{CELL, CellPos, DIRS, PATCH_CELLS, PatchKey, UNIT};
use crate::relax::{SETTLE, floor_u64};
use crate::world::{Held, World};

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

/// What each kind's faces hold, had once a pass.
struct Holds {
    /// The height each kind's face holds over each run, in 40 µm units: `[kind][diagonal][cells − 1]`.
    heights: [[[f64; 8]; 2]; 8],
    /// The flattest slope of friction each kind has however wet it is. A face no steeper stands whatever its water and its frost, short of
    /// ground water seeping out of it, and most of a beach's, a river bed's or a wet field's are not.
    gentle: [f64; 8],
}

impl Holds {
    /// The flattest of all kinds' slopes.
    fn gentlest(&self) -> f64 {
        self.gentle.iter().copied().fold(f64::INFINITY, f64::min)
    }
}

/// Checks every crest in the unstable patches, drops the ones that fail, and returns the ticks of bank they turned
/// into loose soil.
pub fn cave_pass(world: &mut World) -> u64 {
    let unstable = core::mem::take(&mut world.unstable);
    if unstable.is_empty() {
        return 0;
    }
    let holds = holds();
    let plans: Vec<Vec<Cave>> = {
        let w: &World = world;
        unstable.par_iter().map(|&k| plan_patch(w, k, &holds)).collect()
    };
    let mut caved = 0u64;
    for cave in plans.iter().flatten() {
        world.set_bank(cave.cell, cave.bank);
        for (k, &n) in SoilKind::ALL.iter().zip(&cave.ticks) {
            caved = caved.saturating_add(n);
            world.deposit_wide(cave.cell, *k, n);
        }
    }
    caved
}

/// The height table for every kind and run.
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
    Holds { heights, gentle: SoilKind::ALL.map(|kind| 0.999 * slope(kind, 0.0).min(slope(kind, 1.0))) }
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

/// A patch's cells across with the march's reach on both sides.
const ACROSS: i64 = PATCH_CELLS + 2 * MARCH;

/// The solid heights and the surfaces a patch's crests look at, in units: the patch's own and its neighbours' within the march, each read
/// once. Every crest looks at 64, so a patch read each cell 64 times over, and a wheel test's ruts spent half their
/// step looking the same cells up.
struct Around {
    from: CellPos,
    solids: Vec<i64>,
    /// No number where the solid is past any height.
    surfaces: Vec<f64>,
    lowest: f64,
}

impl Around {
    fn new(world: &World, key: PatchKey) -> Self {
        let o = key.origin();
        let from = CellPos::new(o.x - MARCH, o.z - MARCH);
        let read = world.heights(from, [ACROSS, ACROSS]);
        let solids = read.iter().map(|r| r.0).collect();
        let surfaces: Vec<f64> =
            read.into_iter().map(|(solid, loose)| exact(solid).map_or(f64::NAN, |s| s + loose)).collect();
        let lowest = surfaces.iter().copied().fold(f64::INFINITY, f64::min);
        Self { from, solids, surfaces, lowest }
    }

    /// `cell`'s place in the lists.
    fn place(&self, cell: CellPos) -> Option<usize> {
        usize::try_from((cell.z - self.from.z) * ACROSS + (cell.x - self.from.x)).ok()
    }

    /// The solid height at `cell`.
    fn solid(&self, cell: CellPos) -> Option<i64> {
        self.solids.get(self.place(cell)?).copied()
    }

    /// The surface at `cell`.
    fn at(&self, cell: CellPos) -> Option<f64> {
        self.surfaces.get(self.place(cell)?).copied().filter(|s| !s.is_nan())
    }

    /// Whether some toe that `cell`'s crest, `top` units high, looks at lies under it by more than soil settles to and more steeply than `gentle`: no
    /// other crest is worth a look at what it is made of.
    fn stands_over(&self, cell: CellPos, top: f64, gentle: f64) -> bool {
        if top - self.lowest <= SETTLE {
            return false;
        }
        let (Some(at), Some(across)) = (self.place(cell), usize::try_from(ACROSS).ok()) else { return true };
        DIRS.iter().any(|d| {
            let step = if d.diagonal { core::f64::consts::SQRT_2 } else { 1.0 };
            let low = top - if gentle > 0.0 { 0.999 * step * gentle * CELL.value() / UNIT.value() } else { 0.0 };
            // Each toe further out may lie as much lower again before it is steep.
            let fall = top - low;
            let next = |i: usize| match (d.dx, d.dz) {
                (x, z) if x < 0 && z < 0 => i.checked_sub(across + 1),
                (0, z) if z < 0 => i.checked_sub(across),
                (_, z) if z < 0 => i.checked_sub(across - 1),
                (x, 0) if x < 0 => i.checked_sub(1),
                (_, 0) => Some(i + 1),
                (x, _) if x < 0 => Some(i + across - 1),
                (0, _) => Some(i + across),
                _ => Some(i + across + 1),
            };
            let (mut i, mut under) = (at, top);
            for _ in 0..MARCH {
                let Some(toe) = next(i) else { return true };
                i = toe;
                under -= fall;
                match self.surfaces.get(i) {
                    Some(&s) if top - s <= SETTLE || s >= under => {}
                    _ => return true,
                }
            }
            false
        })
    }
}

/// The crests of patch `key` that fail.
fn plan_patch(world: &World, key: PatchKey, holds: &Holds) -> Vec<Cave> {
    let mut out = Vec::new();
    let o = key.origin();
    let shores = world.shores_near(key, 1.5);
    let around = Around::new(world, key);
    let holds = (holds, world.table(o).is_none());
    for z in 0..PATCH_CELLS {
        for x in 0..PATCH_CELLS {
            if let Some(c) = plan_cell(world, CellPos::new(o.x + x, o.z + z), holds, &shores, &around) {
                out.push(c);
            }
        }
    }
    out
}

/// Whether the crest at `cell` fails, and by how much; `dry` where no ground water stands behind it.
fn plan_cell(
    world: &World,
    cell: CellPos,
    (holds, dry): (&Holds, bool),
    shores: &[Shore],
    around: &Around,
) -> Option<Cave> {
    let bank = around.solid(cell)?;
    if !around.stands_over(cell, exact(bank)?, if dry { holds.gentlest() } else { 0.0 }) {
        return None;
    }
    let kind = world.kind_at(cell, bank)?;
    let table = holds.heights.get(kind.index())?;
    let gentle = if dry { *holds.gentle.get(kind.index())? } else { 0.0 };
    let top = exact(bank)?;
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
            let hold = match Weathered::over(world, [cell, toe], kind, top - surface) {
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

/// A height in units as a float (exact: heights are far below 2⁵³ units).
fn exact(units: i64) -> Option<f64> {
    i32::try_from(units).ok().map(f64::from)
}
