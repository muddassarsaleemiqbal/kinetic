//! The site: a square of patches whose standing water runs.

use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{SoilKind, TICK};
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PatchKey};
use kn_units::{CubicMetersPerSecond, Meters, Seconds, SquareMeters};
use rayon::prelude::*;

use kn_water_surface::runoff::{Erodible, Ground, KINDS, Left, Moved, OPEN, Runoff, RunoffSaved, Top};

use super::above::Above;
use super::soils::{every, least, stands};

/// The site's side, patches: 52 m, the design's 50 m round what is worked, in whole patches.
const SIDE: i64 = 13;
/// How many patches the player goes from the site's middle before it follows.
const STRAYS: i64 = 2;
/// Physics steps between two of the water's ticks: 240 Hz to 30 Hz.
pub(super) const EVERY: u64 = 8;
const BETWEEN: f64 = 1.0 / 30.0;
/// The cells of a patch's row.
const ROW: usize = 32;
/// Bare ground's roughness, s/m^(1/3): the top of Chow's 0.020 to 0.040 for ground worked and without a crop (*Open-Channel
/// Hydraulics*, 1959, Table 5-6 D-2b), which gives a rill the shear Elliot et al. measured in WEPP's (RO-5).
const ROUGH: f64 = 0.04;
/// How long the rain of a wait falls between two looks at where it has run to, s.
const MINUTE: f64 = 60.0;

/// Rain running over the site round the player: it reads and writes the terrain's own standing water and soil.
#[derive(Clone, Debug, PartialEq)]
pub struct Drainage {
    /// The site's low corner, in patches.
    corner: [i64; 2],
    steps: u64,
    run: Runoff,
    kinds: [Erodible; KINDS],
    /// The land that drains onto it, once it has been looked at, and the water that has come from there, nm on one cell.
    above: Option<Above>,
    came: u64,
}

/// A drainage's state, for a save. The water standing on the ground is the terrain's to keep.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DrainageSaved {
    corner: [i64; 2],
    steps: u64,
    run: RunoffSaved,
    #[serde(default)]
    above: Option<Above>,
    #[serde(default)]
    came: u64,
}

impl Drainage {
    /// A site round the point `x` east and `z` south.
    #[must_use]
    pub fn new(x: Meters, z: Meters) -> Self {
        let side = usize::try_from(SIDE * PATCH_CELLS).unwrap_or(0);
        let run = Runoff::new([side; 2], CELL.value(), TICK.value(), OPEN);
        Self { corner: corner(middle(x, z)), steps: 0, run, kinds: every(), above: None, came: 0 }
    }

    /// What has run off the site over its edges.
    #[must_use]
    pub const fn left(&self) -> &Left {
        self.run.left()
    }

    /// The water that has run onto the site from the land above it, nm on one cell.
    #[must_use]
    pub const fn came(&self) -> u64 {
        self.came
    }

    /// How much land outside the site drains onto it: none until its first step.
    #[must_use]
    pub fn drains(&self) -> SquareMeters {
        SquareMeters::new(self.above.as_ref().map_or(0.0, Above::area))
    }

    /// Has a river or a ditch bring `flow` onto the site at `cell`'s patch from now on, whatever its flow at the time is; none stops it.
    pub fn stream(&mut self, terrain: &Terrain, cell: CellPos, flow: CubicMetersPerSecond) {
        let corner = self.corner;
        let above = self.above.get_or_insert_with(|| Above::round(terrain, corner, SIDE, &Above::default()));
        above.stream(PatchKey::of(cell).origin(), flow.value());
    }

    /// Takes on over the site's edge what the land above sheds under `weather` in `dt`, s.
    fn run_on(&mut self, terrain: &mut Terrain, weather: &Weather, dt: f64) {
        let corner = self.corner;
        let above = self.above.get_or_insert_with(|| Above::round(terrain, corner, SIDE, &Above::default()));
        self.came += above.comes(terrain, weather, dt);
    }

    /// The soil hanging in the site's water, ticks by kind in the ledger's order.
    #[must_use]
    pub fn carried(&self) -> [u64; KINDS] {
        self.run.carried()
    }

    /// The water's velocity over `cell`, east and south, m/s; none off the site.
    #[must_use]
    pub fn velocity(&self, cell: CellPos) -> [f64; 2] {
        self.index(cell).map_or([0.0; 2], |i| self.run.velocity(i))
    }

    /// The soil hanging in the water on `cell`, ticks by kind in the ledger's order; none off the site.
    #[must_use]
    pub fn load(&self, cell: CellPos) -> [u32; KINDS] {
        self.index(cell).map_or([0; KINDS], |i| self.run.load(i))
    }

    /// Moves the site to the player at `x` east and `z` south once they are over two patches from its middle. What moves
    /// over the ground it keeps goes on moving; the water it leaves stands still, and its soil comes down.
    pub fn follow(&mut self, terrain: &mut Terrain, x: Meters, z: Meters) {
        let [px, pz] = corner(middle(x, z));
        let [dx, dz] = [px - self.corner[0], pz - self.corner[1]];
        if dx.abs().max(dz.abs()) <= STRAYS {
            return;
        }
        let (run, behind) = self.run.moved([dx * PATCH_CELLS, dz * PATCH_CELLS]);
        self.settle(terrain, &behind);
        self.run = run;
        self.corner = [px, pz];
        self.above = self.above.as_ref().map(|above| Above::round(terrain, [px, pz], SIDE, above));
        // What stands on the ground it came over is not rain that fell just now.
        let _ = self.read(terrain);
        self.run.found();
    }

    /// One 240 Hz step, to be run after the terrain's under the same `weather`: every eighth moves the water a thirtieth of
    /// a second. Whether it did.
    pub fn step(&mut self, terrain: &mut Terrain, weather: &Weather) -> bool {
        self.steps = self.steps.wrapping_add(1);
        if !self.steps.is_multiple_of(EVERY) {
            return false;
        }
        self.run_on(terrain, weather, BETWEEN);
        let wet = self.read(terrain);
        if self.steps == EVERY || !wet.iter().any(|&w| w) {
            self.run.found();
        }
        if !wet.iter().any(|&w| w) {
            return false;
        }
        let near = self.near(&wet);
        let heights = self.heights(terrain, &near);
        let rain = self.rain(weather);
        let (kinds, corner) = (self.kinds, self.corner);
        let soils = |i: usize, cuts: bool| on_top(terrain, at(corner, i)?, &kinds, cuts);
        let ground = Ground {
            heights: &heights,
            soils: &soils,
            films: false,
            least: least(&kinds),
            kinds: &kinds,
            roughness: ROUGH,
            rain: &rain,
        };
        let moved = self.run.tick(&ground);
        self.write(terrain, &near);
        self.settle(terrain, &moved);
        true
    }

    /// Lets `dt` pass over `terrain` under `weather`, in place of its own steps and these: each minute's rain soaks in where
    /// it falls, and what stands runs off to where it comes to rest ([`Runoff::rest`]). It washes no soil away.
    pub fn wait(&mut self, terrain: &mut Terrain, weather: &Weather, dt: Seconds) {
        let [nx, nz] = self.run.size();
        let mut left = dt.value();
        while left > 0.0 {
            terrain.wait(weather, Seconds::new(left.min(MINUTE)));
            self.run_on(terrain, weather, left.min(MINUTE));
            left -= MINUTE;
            if self.read(terrain).iter().any(|&w| w) {
                let ground = terrain.world();
                let heights: Vec<f64> =
                    (0..nx * nz).map(|i| self.cell(i).map_or(0.0, |cell| ground.surface(cell))).collect();
                self.run.rest(&heights);
                self.write(terrain, &self.patches().collect::<Vec<_>>());
            }
        }
    }

    /// Its state.
    #[must_use]
    pub fn save(&self) -> DrainageSaved {
        let above = self.above.clone();
        DrainageSaved { corner: self.corner, steps: self.steps, run: self.run.save(), above, came: self.came }
    }

    /// The drainage [`Self::save`] kept; `None` for a save that is not one's.
    #[must_use]
    pub fn restore(saved: &DrainageSaved) -> Option<Self> {
        let run = Runoff::restore(&saved.run)?;
        let side = usize::try_from(SIDE * PATCH_CELLS).ok()?;
        (run.size() == [side; 2]).then(|| Self {
            corner: saved.corner,
            steps: saved.steps,
            run,
            kinds: every(),
            above: saved.above.clone(),
            came: saved.came,
        })
    }

    /// The site's patches, row by row.
    fn patches(&self) -> impl Iterator<Item = [i64; 2]> + use<> {
        (0..SIDE).flat_map(|z| (0..SIDE).map(move |x| [x, z]))
    }

    /// Patch `[x, z]` of the site.
    fn key(&self, [x, z]: [i64; 2]) -> PatchKey {
        PatchKey::at(self.corner[0] + x, self.corner[1] + z)
    }

    /// Takes the terrain's water into the run-off, making the ground where it is not; and which patches' water runs or
    /// holds soil.
    fn read(&mut self, terrain: &mut Terrain) -> Vec<bool> {
        let mut wet = Vec::new();
        for at in self.patches() {
            let key = self.key(at);
            terrain.make(key);
            let mut runs = false;
            let Some(patch) = terrain.world().patch(key) else { continue };
            for (first, row) in rows(at).zip(patch.puddles().chunks(ROW)) {
                runs |= self.run.set_row(first, row);
            }
            wet.push(runs);
        }
        wet
    }

    /// The `wet` patches and those beside them, which is as far as water runs in a tick.
    fn near(&self, wet: &[bool]) -> Vec<[i64; 2]> {
        let wet_at = |x: i64, z: i64| {
            let inside = (0..SIDE).contains(&x) && (0..SIDE).contains(&z);
            inside && usize::try_from(z * SIDE + x).ok().and_then(|i| wet.get(i).copied()).unwrap_or(false)
        };
        self.patches().filter(|[x, z]| (-1..=1).any(|dz| (-1..=1).any(|dx| wet_at(x + dx, z + dz)))).collect()
    }

    /// The ground's heights on the patches `near` the water.
    fn heights(&self, terrain: &Terrain, near: &[[i64; 2]]) -> Vec<f64> {
        let [nx, nz] = self.run.size();
        let world = terrain.world();
        let found: Vec<Vec<f64>> = near.par_iter().map(|at| world.surfaces(self.key(*at))).collect();
        let mut heights = vec![0.0; nx * nz];
        for (&at, found) in near.iter().zip(&found) {
            for (first, row) in rows(at).zip(found.chunks(ROW)) {
                if let Some(to) = heights.get_mut(first..first + ROW) {
                    to.copy_from_slice(row);
                }
            }
        }
        heights
    }

    /// The rain on each cell, m/s; nothing where none falls anywhere.
    fn rain(&self, weather: &Weather) -> Vec<f64> {
        if weather.rain.value() <= 0.0 && weather.front.is_none() {
            return Vec::new();
        }
        let [nx, nz] = self.run.size();
        (0..nx * nz).map(|i| self.cell(i).map_or(0.0, |cell| weather.on(cell).value())).collect()
    }

    /// Gives the terrain back the water of the `patches`.
    fn write(&self, terrain: &mut Terrain, patches: &[[i64; 2]]) {
        for &at in patches {
            let water: Vec<u32> = rows(at).flat_map(|first| self.run.row(first, ROW)).copied().collect();
            terrain.set_puddles(self.key(at), &water);
        }
    }

    /// Takes off the ground, or lays on it, what the water `moved`.
    fn settle(&self, terrain: &mut Terrain, moved: &[Moved]) {
        for m in moved {
            let (Some(cell), Some(kind)) = (self.cell(m.cell), SoilKind::ALL.get(m.kind).copied()) else { continue };
            let ticks = u32::try_from(m.ticks.unsigned_abs()).unwrap_or(u32::MAX);
            if m.ticks > 0 {
                terrain.settle(cell, kind, ticks);
            } else {
                // No more than `washable` said is there, so all of it comes.
                let _ = terrain.wash(cell, kind, ticks);
            }
        }
    }

    /// The cell at `i` in the window.
    fn cell(&self, i: usize) -> Option<CellPos> {
        at(self.corner, i)
    }

    /// `cell`'s place in the window, where it is on the site.
    fn index(&self, cell: CellPos) -> Option<usize> {
        let side = SIDE * PATCH_CELLS;
        let [x, z] = [cell.x - self.corner[0] * PATCH_CELLS, cell.z - self.corner[1] * PATCH_CELLS];
        let inside = (0..side).contains(&x) && (0..side).contains(&z);
        usize::try_from(z * side + x).ok().filter(|_| inside)
    }
}

/// The patch under the point `x` east and `z` south.
fn middle(x: Meters, z: Meters) -> [i64; 2] {
    let (px, pz) = PatchKey::of(CellPos::under(x, z)).coords();
    [px, pz]
}

/// The low corner of the site whose middle patch is `at`.
fn corner(at: [i64; 2]) -> [i64; 2] {
    at.map(|c| c - SIDE / 2)
}

/// The place in the window of the first cell of each row of the site's patch `[x, z]`.
fn rows([x, z]: [i64; 2]) -> impl Iterator<Item = usize> {
    let side = SIDE * PATCH_CELLS;
    let first = (z * side + x) * PATCH_CELLS;
    (0..PATCH_CELLS).filter_map(move |row| usize::try_from(first + row * side).ok())
}

/// The cell at `i` in the window whose low corner is the patch `corner`.
fn at(corner: [i64; 2], i: usize) -> Option<CellPos> {
    let side = SIDE * PATCH_CELLS;
    let i = i64::try_from(i).ok()?;
    let [x, z] = corner.map(|c| c * PATCH_CELLS);
    Some(CellPos::new(x + i % side, z + i / side))
}

/// The soil on top of `cell` that water running there can wash off, where it can cut its kind; and how it stands where the
/// flow `cuts`.
fn on_top(terrain: &Terrain, cell: CellPos, kinds: &[Erodible; KINDS], cuts: bool) -> Option<Top> {
    let (kind, ticks) = terrain.washable(cell)?;
    kinds.get(kind.index()).filter(|k| k.rill > 0.0)?;
    let top = Top::loose(kind.index(), ticks);
    Some(if cuts { Top { stands: stands(terrain, cell, kind), ..top } } else { top })
}
