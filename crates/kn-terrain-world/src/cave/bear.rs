//! Faces with a load behind them (`terrain.md` §4.3, "Edge failure under load"): a truck on a trench's edge, an
//! outrigger's pad beside a cut.
//!
//! - **Which slips.** From each load eight lines go out to the toes of the faces within [`REACH`]. Through each toe go
//!   slip surfaces that come up behind the load, plane and bowed, and each is asked whether it holds (Bishop's
//!   simplified method at a factor of safety of one, `kn_terrain_soil::Slip`): the ground's own layers, the loose soil on
//!   them, the load and any other load on the same block.
//! - **How wide a block.** A slip under a wheel is not endless along the face. The load spreads one across to two down
//!   (Das, *Principles of Foundation Engineering*, 7th ed., 2010, §5.6), so over a face `H` high a load `b` wide is
//!   carried by `b + H` of it. The drag on the block's two ends is left out.
//! - **What falls.** Of the slips that fail the worst is taken, and over it the bank of that width turns to loose soil
//!   where it stands, of exactly its mass; the relaxation runs it out over the toe, and what stood on it goes down
//!   with it. Its sides and back are then faces for the next pass.
//! - **Shoring** between a load and a toe raises the toe to its top (`shore.rs`).
//! - **Water** in the ground weakens it by the weather's wetting alone here: what open water or the water table soaks from beside or below is the
//!   caving pass's.

use core::cell::RefCell;

use kn_terrain_soil::{Slice, Slip, SoilKind};
use kn_units::{Meters, Newtons, floor_i64};
use rayon::prelude::*;

use super::face::GRAVITY;
use super::shore::{Shore, toe_height};
use crate::coord::{CELL, CellPos, DIRS, Dir, PATCH_CELLS, PatchKey, UNIT};
use crate::relax::floor_u64;
use crate::spread::{least, most};
use crate::world::{Held, Spot, World};

/// How far from a load a toe is looked for, cells: 4 m.
pub const REACH: i64 = 32;
/// How far behind a load a slip may come up, cells: 1 m.
const BEHIND: i64 = 8;
/// The least face a load can break, m: lower ones are the caving pass's and the ruts' own.
const LEAST: f64 = 0.25;
/// How far the slips are bowed, of their chords. A steep face fails on a nearly plane one, a 45° slope at 0.1 to 0.2.
const BOWS: [f64; 4] = [0.0, 0.06, 0.12, 0.2];

/// A load on the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bearing {
    /// The cell under its middle.
    pub cell: CellPos,
    /// How hard it presses down.
    pub load: Newtons,
    /// How broad its contact is: the side of a square of its area.
    pub breadth: Meters,
}

/// A block about to slip: its surface, from the toe `toe` cells out from the load along `way`, and its width, m.
#[derive(Clone, Copy, Debug)]
struct Block {
    from: CellPos,
    way: Dir,
    /// Cells from the load to the toe, and from the load back to where the slip comes up.
    toe: i64,
    behind: i64,
    slip: Slip,
    width: f64,
    /// What the slip lacks, over what the block weighs: the larger the worse.
    lacks: f64,
}

fn float(n: i64) -> f64 {
    f64::from(i32::try_from(n).unwrap_or(i32::MAX))
}

/// `cell` and `n` steps `way` on.
fn along(cell: CellPos, way: Dir, n: i64) -> CellPos {
    CellPos::new(cell.x + way.dx * n, cell.z + way.dz * n)
}

/// How long one step `way` is, m.
fn pace(way: Dir) -> f64 {
    if way.diagonal { core::f64::consts::SQRT_2 * CELL.value() } else { CELL.value() }
}

/// Breaks the faces that `loads` are too much for, and returns the ticks of bank they turned into loose soil.
pub fn bear_pass(world: &mut World, loads: &[Bearing]) -> u64 {
    if loads.is_empty() {
        return 0;
    }
    let blocks: Vec<Option<Block>> = {
        let w: &World = world;
        // Few of many loads stand by a face, and those take a tenth of a millisecond each, side by side in the list as they are.
        let by_faces: Vec<&Bearing> =
            loads.iter().zip(near_falls(w, loads)).filter_map(|(b, falls)| falls.then_some(b)).collect();
        let least = least(by_faces.len(), 60);
        by_faces
            .par_iter()
            .with_min_len(least)
            .with_max_len(most(by_faces.len(), least))
            .map(|b| worst(w, b, loads))
            .collect()
    };
    let mut fallen = 0u64;
    for block in blocks.into_iter().flatten() {
        fallen = fallen.saturating_add(fall(world, &block));
    }
    fallen
}

/// Whether the ground anywhere near each of `loads` lies low enough under it for a face it can break: no wheel's on a field, where a rut is all that lies
/// lower.
pub(super) fn near_falls(world: &World, loads: &[Bearing]) -> Vec<bool> {
    // The reach is a patch's own side, so every line ends in one of the nine patches round the load's.
    const { assert!(REACH <= PATCH_CELLS) };
    let near = |b: &Bearing| {
        let (x, z) = PatchKey::of(b.cell).coords();
        (-1..=1).flat_map(move |dz| (-1..=1).map(move |dx| PatchKey::at(x + dx, z + dz)))
    };
    let mut keys: Vec<PatchKey> = loads.iter().flat_map(near).collect();
    keys.sort_unstable();
    keys.dedup();
    let lows: Vec<i64> = keys.par_iter().with_min_len(least(keys.len(), 1)).map(|&key| world.lowest_in(key)).collect();
    let low = |key: PatchKey| keys.binary_search(&key).ok().and_then(|at| lows.get(at)).copied().unwrap_or(i64::MIN);
    let falls = |b: &Bearing| {
        let low = near(b).map(low).min().unwrap_or(i64::MIN);
        // A unit to spare for the roundings.
        float(world.solid_units(b.cell).saturating_sub(low).saturating_add(1)) * UNIT.value() >= LEAST
    };
    loads.iter().map(falls).collect()
}

/// The worst slip under `b`, if any fails.
fn worst(world: &World, b: &Bearing, loads: &[Bearing]) -> Option<Block> {
    if b.load.value() <= 0.0 {
        return None;
    }
    let shores = world.shores_near(PatchKey::of(b.cell), float(REACH) * CELL.value());
    let mut found: Option<Block> = None;
    for way in DIRS {
        let Some(line) = Line::new(world, b, way, &shores) else { continue };
        for toe in line.toes() {
            if let Some(block) = line.worst(world, b, loads, toe)
                && found.is_none_or(|f| block.lacks > f.lacks)
            {
                found = Some(block);
            }
        }
    }
    found
}

/// The ground along a line from behind a load out past the faces before it.
struct Line<'a> {
    way: Dir,
    pace: f64,
    /// The bank's height at each cell from [`BEHIND`] (and half the load) behind to [`REACH`] out, m.
    bank: Vec<f64>,
    /// The same with its loose soil, raised to a plate's top where one holds: what a toe is.
    front: Vec<f64>,
    /// Cells behind the load that `bank` starts at, and how many of them the load covers each way.
    back: i64,
    half: i64,
    /// The cells of `bank`, and what the loose soil on each weighs on it, Pa: every slip tried asks for them again.
    spots: Vec<Spot<'a>>,
    over: Vec<f64>,
    /// What the soils met in each cell of `bank` hold together with, as they are first asked for.
    held: RefCell<Vec<Vec<(SoilKind, Held)>>>,
}

impl<'a> Line<'a> {
    /// None where no ground before the load lies low enough under it for a face it can break.
    fn new(world: &'a World, b: &Bearing, way: Dir, shores: &[Shore]) -> Option<Self> {
        let pace = pace(way);
        let half = whole(0.5 * b.breadth.value() / pace);
        // Loose soil and shores only raise a toe.
        let mut walk = world.walk();
        let mut solid = |n: i64| float(walk.solid_units(along(b.cell, way, n))) * UNIT.value();
        let stood = solid(0);
        if !(half + 1..=REACH).any(|n| stood - solid(n) >= LEAST) {
            return None;
        }
        let back = BEHIND + half + 1;
        let cells = || (-back..=REACH).map(|n| (n, along(b.cell, way, n)));
        let spots: Vec<Spot> = cells().map(|(_, c)| walk.spot(c)).collect();
        let bank: Vec<f64> = spots.iter().map(|spot| float(spot.solid_units()) * UNIT.value()).collect();
        let front = cells()
            .zip(&spots)
            .map(|((n, c), spot)| {
                let surface = float(spot.solid_units()) + world.loose_high(c);
                let toe = if n > 0 { toe_height(shores, b.cell, c, surface) } else { surface };
                toe * UNIT.value()
            })
            .collect();
        let over = cells().map(|(_, c)| loose_weight(world, c)).collect();
        let held = RefCell::new(cells().map(|_| Vec::new()).collect());
        Some(Self { way, pace, bank, front, back, half, spots, over, held })
    }

    fn at(of: &[f64], back: i64, n: i64) -> f64 {
        usize::try_from(n + back).ok().and_then(|i| of.get(i)).copied().unwrap_or(f64::NAN)
    }

    /// The feet of the faces before the load: where the ground stops falling, low enough under it.
    fn toes(&self) -> Vec<i64> {
        let front = |n: i64| Self::at(&self.front, self.back, n);
        let stood = Self::at(&self.bank, self.back, 0);
        let falls = |n: i64| front(n - 1) - front(n) > 0.5 * self.pace;
        (self.half + 1..=REACH)
            .filter(|&n| falls(n) && (n == REACH || !falls(n + 1)) && stood - front(n) >= LEAST)
            .collect()
    }

    /// The worst failing slip through `toe`.
    fn worst(&self, world: &World, b: &Bearing, loads: &[Bearing], toe: i64) -> Option<Block> {
        let foot = Self::at(&self.front, self.back, toe);
        let width = b.breadth.value() + (Self::at(&self.bank, self.back, 0) - foot);
        let mut found: Option<Block> = None;
        for behind in self.half + 1..=self.back {
            let slices = self.slices(b, loads, (behind, toe, width));
            let soil = |k: usize, height: f64| {
                let n = i64::try_from(k).unwrap_or(0) - behind;
                self.strength(world, n, height)
            };
            let weight: f64 = slices.iter().map(|s| (s.load + 18e3 * (s.top - foot).max(0.0)) * self.pace).sum();
            for bow in BOWS {
                let slip = Slip {
                    run: float(behind + toe) * self.pace,
                    toe: foot,
                    head: Self::at(&self.bank, self.back, -behind),
                    bow,
                };
                let Some(spare) = slip.spare(&slices, soil) else { continue };
                let lacks = -spare / weight.max(1.0);
                if lacks > 0.0 && found.is_none_or(|f| lacks > f.lacks) {
                    found = Some(Block { from: b.cell, way: self.way, toe, behind, slip, width, lacks });
                }
            }
        }
        found
    }

    /// The unit weight, cohesion and slope of friction of the bank at the line's `n`th cell, `height` metres up; rock, which nothing slips in, where there
    /// is none.
    fn strength(&self, world: &World, n: i64, height: f64) -> (f64, f64, f64) {
        const ROCK: (f64, f64, f64) = (22e3, 1e9, 1.0);
        let units = libm::floor(height / UNIT.value());
        let units = if units >= 0.0 { whole(units) } else { -whole(-units) };
        let mut met = self.held.borrow_mut();
        let at = usize::try_from(n + self.back).ok();
        let Some((spot, known)) = at.and_then(|i| self.spots.get(i).zip(met.get_mut(i))) else { return ROCK };
        let Some(kind) = spot.kind_at(units) else { return ROCK };
        let under = (Self::at(&self.bank, self.back, n) - height).max(0.0);
        let held = known.iter().find(|(k, _)| *k == kind).map(|(_, held)| *held).unwrap_or_else(|| {
            let held = world.held(spot.cell(), kind);
            known.push((kind, held));
            held
        });
        let (cohesion, rubs) = held.mean([under, under]);
        (kind.params().bank_density.value() * GRAVITY, cohesion, rubs)
    }

    /// The ground from `behind` cells behind the load to the one before `toe`, with what stands on it over `width`.
    fn slices(&self, b: &Bearing, loads: &[Bearing], (behind, toe, width): (i64, i64, f64)) -> Vec<Slice> {
        let mut out: Vec<Slice> = (-behind..toe)
            .map(|n| Slice { top: Self::at(&self.bank, self.back, n), load: Self::at(&self.over, self.back, n) })
            .collect();
        // Each load whose middle stands on the block's width, over the cells of it that its contact covers along the line: none for one behind it.
        let (dx, dz) = (float(self.way.dx), float(self.way.dz));
        let square = dx * dx + dz * dz;
        for l in loads {
            let (x, z) = (float(l.cell.x - b.cell.x), float(l.cell.z - b.cell.z));
            let (on, across) = ((x * dx + z * dz) / square, (x * dz - z * dx) / libm::sqrt(square) * CELL.value());
            if across.abs() > 0.5 * width {
                continue;
            }
            let half = whole(0.5 * l.breadth.value() / self.pace);
            let Some(middle) = floor_i64(on + 0.5) else { continue };
            let covered = float(2 * half + 1) * self.pace;
            for n in middle - half..=middle + half {
                if let Some(s) = usize::try_from(n + behind).ok().and_then(|i| out.get_mut(i)) {
                    s.load += l.load.value() / (width * covered);
                }
            }
        }
        out
    }
}

/// The whole part of a length in cells that is not negative.
fn whole(x: f64) -> i64 {
    floor_u64(x.max(0.0)).and_then(|n| i64::try_from(n).ok()).unwrap_or(0)
}

/// What the loose soil on `cell` weighs on it, Pa.
fn loose_weight(world: &World, cell: CellPos) -> f64 {
    let ticks: f64 = world.loose_ticks(cell).into_iter().map(f64::from).sum();
    // A tick is 625 µg (`terrain.md` §2.4).
    ticks * 625e-9 * GRAVITY / (CELL.value() * CELL.value())
}

/// Turns the bank over the block's slip into loose soil where it stands, and returns its ticks.
fn fall(world: &mut World, block: &Block) -> u64 {
    let (dx, dz) = (float(block.way.dx), float(block.way.dz));
    let square = dx * dx + dz * dz;
    let pace = pace(block.way);
    let reach = whole(block.width / CELL.value()) + 2;
    let (near, far) = (along(block.from, block.way, -block.behind), along(block.from, block.way, block.toe));
    let mut fallen = 0u64;
    for z in near.z.min(far.z) - reach..=near.z.max(far.z) + reach {
        for x in near.x.min(far.x) - reach..=near.x.max(far.x) + reach {
            let (px, pz) = (float(x - block.from.x), float(z - block.from.z));
            let on = (px * dx + pz * dz) / square;
            let across = (px * dz - pz * dx) / libm::sqrt(square) * CELL.value();
            // The slip leaves the toe's cell at its near edge.
            let out = (float(block.toe) - 0.5 - on) * pace;
            if across.abs() > 0.5 * block.width || out <= 0.0 || out >= block.slip.run {
                continue;
            }
            let cell = CellPos::new(x, z);
            let (height, _) = block.slip.at(out);
            let over = libm::floor(float(world.solid_units(cell)) - height / UNIT.value());
            if over < 1.0 {
                continue;
            }
            let Some((units, ticks)) = world.cut_ticks(cell, whole(over)) else { continue };
            let Ok(bank) = i32::try_from(world.solid_units(cell) - units) else { continue };
            world.set_bank(cell, bank);
            fallen = ticks.iter().fold(fallen, |sum, &n| sum.saturating_add(n));
            world.deposit_all(cell, ticks);
        }
    }
    fallen
}
