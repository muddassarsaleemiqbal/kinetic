//! The ground water under the site the player works (`terrain.md` §10.2 Q3, `air-water-hydro.md` §2.4 item 4): the terrain's
//! layers are `kn-water-surface`'s [`Aquifer`] on a grid of whole metres, which the topsoil drains down into, and whose table
//! stands under the terrain's patches ([`kn_terrain_world::World::set_tables`]), wets its walls and pushes them in.
//!
//! Where a pit's floor lies under the table the water comes out onto it, and [`crate::Drainage`] gathers it there; pumped out
//! ([`Sump`]) the pit draws the table round it down, and goes on filling as long as nobody pumps. The land past the site's
//! rim keeps the table it had.
//!
//! The table is the ground's own: what comes out of it is not taken from the terrain's accounts, which count what stands on the
//! ground ([`Groundwater::came`] is what they are up by).

use kn_terrain::Terrain;
use kn_terrain_soil::{SoilKind, SoilWater};
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PatchKey, UNIT, World};
use kn_units::{CubicMeters, Meters, Seconds};
use kn_water_surface::{Aquifer, Layer, Over};

mod sump;

pub use sump::Sump;

/// The site's side, patches, as the drainage's, and the grid's cells along a patch, and the terrain's along one of them.
const SIDE: i64 = 13;
const ALONG: i64 = 4;
const FINE: i64 = PATCH_CELLS / ALONG;
/// How many patches the player goes from the site's middle before it follows.
const STRAYS: i64 = 2;
/// How far over the lowest ground of a metre the water that comes out of it lies, m: the floor of a pit, not its walls.
const FLOOR: f64 = 0.05;
/// Clean gravel's conductivity, m/s, within the 1e-3 to 1 of R. A. Freeze and J. A. Cherry, *Groundwater*, 1979, Table 2.2.
const GRAVEL: f64 = 1e-2;
/// The ground a sorption meter wets passes water half as fast as when all its pores are full (W. J. Rawls and others, *Journal of
/// Hydraulic Engineering* 109(1), 1983, whose Green and Ampt conductivities [`SoilWater`] has).
const FULL: f64 = 2.0;

/// The ground water under a site.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Groundwater {
    /// The site's low corner, in patches.
    corner: [i64; 2],
    /// The land's own table.
    table: Meters,
    aquifer: Aquifer,
    /// What each metre has still to give, under a nanometre on its floor, m³.
    owed: Vec<f64>,
    came: f64,
}

/// A layer of `kind` down to `bottom` as the ground water runs through it; snow holds none and lets it through as gravel.
fn layer(kind: SoilKind, bottom: f64) -> Layer {
    let water = SoilWater::of(kind);
    let drains = water.map_or(1.0, |w| w.porosity - w.field);
    let conductivity = match kind {
        SoilKind::Gravel | SoilKind::CrushedRock | SoilKind::Snow => GRAVEL,
        _ => water.map_or(0.0, |w| FULL * w.conductivity.value()),
    };
    Layer { bottom, conductivity, drains }
}

/// The ground's layers under `cell`, from the top down.
fn layers(world: &World, cell: CellPos) -> Vec<Layer> {
    let mut at = world.original_units(cell);
    let strata = world.strata(cell).map_or(&[][..], |s| s.layers());
    let mut down = |&(kind, thick): &(SoilKind, i64)| {
        at -= thick;
        layer(kind, height(at))
    };
    strata.iter().map(&mut down).collect()
}

/// A height in the terrain's units, m.
fn height(units: i64) -> f64 {
    f64::from(i32::try_from(units).unwrap_or(i32::MAX)) * UNIT.value()
}

impl Groundwater {
    /// The water under a site round the point `x` east and `z` south, where the land's table stands at `table`.
    #[must_use]
    pub fn new(terrain: &Terrain, (x, z): (Meters, Meters), table: Meters) -> Option<Self> {
        let (px, pz) = PatchKey::of(CellPos::under(x, z)).coords();
        Self::at(terrain, [px - SIDE / 2, pz - SIDE / 2], table)
    }

    fn at(terrain: &Terrain, corner: [i64; 2], table: Meters) -> Option<Self> {
        let side = usize::try_from(SIDE * ALONG).ok()?;
        let under: Vec<_> = metres(corner).map(|m| layers(terrain.world(), middle(m))).collect();
        let heads = vec![table.value(); under.len()];
        let owed = vec![0.0; under.len()];
        Some(Self { corner, table, aquifer: Aquifer::new([side; 2], 1.0, under, heads)?, owed, came: 0.0 })
    }

    /// The height of the table under `cell`: the land's own past the site.
    #[must_use]
    pub fn table(&self, cell: CellPos) -> Meters {
        self.index(cell).and_then(|i| self.aquifer.head(i)).map_or(self.table, Meters::new)
    }

    /// What has come out of the ground onto it so far, less what went back.
    #[must_use]
    pub const fn came(&self) -> CubicMeters {
        CubicMeters::new(self.came)
    }

    /// Moves the site to the player at `x` east and `z` south once they are over two patches from its middle. The ground it
    /// keeps keeps its table; the ground it comes over has the land's.
    pub fn follow(&mut self, terrain: &Terrain, x: Meters, z: Meters) {
        let (px, pz) = PatchKey::of(CellPos::under(x, z)).coords();
        let corner = [px - SIDE / 2, pz - SIDE / 2];
        let far = (corner[0] - self.corner[0]).abs().max((corner[1] - self.corner[1]).abs());
        if far <= STRAYS {
            return;
        }
        let Some(mut next) = Self::at(terrain, corner, self.table) else { return };
        for (i, m) in metres(corner).enumerate() {
            let Some(was) = self.index(middle(m)) else { continue };
            if let (Some(h), Some(owed)) = (self.aquifer.head(was), self.owed.get(was)) {
                next.aquifer.set_head(i, h);
                if let Some(o) = next.owed.get_mut(i) {
                    *o = *owed;
                }
            }
        }
        next.came = self.came;
        *self = next;
    }

    /// `dt` of it, a second or so at a time, after the terrain's own weather: the topsoil's water soaks down, the table levels
    /// out, water comes out onto the ground that lies under it, and the terrain's patches have the table it leaves.
    pub fn step(&mut self, terrain: &mut Terrain, dt: Seconds) {
        let over: Vec<_> = metres(self.corner)
            .enumerate()
            .map(|(i, m)| over(terrain.world(), m, self.aquifer.head(i).unwrap_or(self.table.value()), dt))
            .collect();
        let out = self.aquifer.step(dt.value(), &over);
        for (i, ((m, over), out)) in metres(self.corner).zip(&over).zip(out).enumerate() {
            let Some(owed) = self.owed.get_mut(i) else { continue };
            *owed += out;
            if *owed == 0.0 {
                continue;
            }
            let moved = stand(terrain, m, over.floor + FLOOR, *owed);
            *owed -= moved;
            self.came += moved;
            if *owed < 0.0 {
                // The pool was not deep enough to give that much: the ground under it is short of it.
                self.aquifer.draw(i, -*owed);
                *owed = 0.0;
            }
        }
        self.lay(terrain);
    }

    /// Sets the table under the terrain's patches: the mean of each one's metres where the ground is not open to it, for its walls
    /// stand in that, or of all of them.
    pub fn lay(&self, terrain: &mut Terrain) {
        let mut tables = Vec::new();
        for z in 0..SIDE {
            for x in 0..SIDE {
                let (mut shut, mut all) = ((0.0, 0.0), (0.0, 0.0));
                for i in (0..ALONG * ALONG).filter_map(|n| {
                    usize::try_from((z * ALONG + n / ALONG) * SIDE * ALONG + x * ALONG + n % ALONG).ok()
                }) {
                    let Some(h) = self.aquifer.head(i) else { continue };
                    all = (all.0 + h, all.1 + 1.0);
                    let cell = self.place(i);
                    if cell.is_some_and(|c| terrain.world().surface(c) > h) {
                        shut = (shut.0 + h, shut.1 + 1.0);
                    }
                }
                let (sum, count): (f64, f64) = if shut.1 > 0.0 { shut } else { all };
                tables.push((PatchKey::at(self.corner[0] + x, self.corner[1] + z), Meters::new(sum / count.max(1.0))));
            }
        }
        tables.sort_unstable_by_key(|t| t.0);
        terrain.set_tables(tables);
    }

    /// The middle cell of the grid's metre `i`.
    fn place(&self, i: usize) -> Option<CellPos> {
        let i = i64::try_from(i).ok()?;
        let side = SIDE * ALONG;
        Some(middle([self.corner[0] * ALONG + i % side, self.corner[1] * ALONG + i / side]))
    }

    /// The metre `cell` lies in, where it is on the site.
    fn index(&self, cell: CellPos) -> Option<usize> {
        let side = SIDE * ALONG;
        let [x, z] = [cell.x.div_euclid(FINE), cell.z.div_euclid(FINE)];
        let [x, z] = [x - self.corner[0] * ALONG, z - self.corner[1] * ALONG];
        let inside = (0..side).contains(&x) && (0..side).contains(&z);
        usize::try_from(z * side + x).ok().filter(|_| inside)
    }
}

/// The metres of the site whose low corner is patch `corner`, row by row, by their whole coordinates.
fn metres(corner: [i64; 2]) -> impl Iterator<Item = [i64; 2]> {
    let side = SIDE * ALONG;
    let [x0, z0] = corner.map(|c| c * ALONG);
    (0..side).flat_map(move |z| (0..side).map(move |x| [x0 + x, z0 + z]))
}

/// The middle cell of a metre.
fn middle([x, z]: [i64; 2]) -> CellPos {
    CellPos::new(x * FINE + FINE / 2, z * FINE + FINE / 2)
}

/// The cells of a metre.
fn fine([x, z]: [i64; 2]) -> impl Iterator<Item = CellPos> {
    (0..FINE).flat_map(move |j| (0..FINE).map(move |i| CellPos::new(x * FINE + i, z * FINE + j)))
}

/// The water standing on `cell`, m.
fn stands(world: &World, cell: CellPos) -> f64 {
    world.patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).map_or(0.0, |nm| f64::from(nm) * 1e-9)
}

/// What is over the water of metre `m`, whose table stands at `head`: its lowest ground, the water on that, and what its topsoil lets down in
/// `dt` where it lies clear of the table.
fn over(world: &World, m: [i64; 2], head: f64, dt: Seconds) -> Over {
    let low = fine(m).map(|c| (world.surface(c), c)).min_by(|a, b| a.0.total_cmp(&b.0));
    let (floor, cell) = low.unwrap_or((f64::INFINITY, middle(m)));
    let kind = world.kind_at(cell, world.solid_units(cell)).and_then(SoilWater::of);
    let drains = |w: &SoilWater| w.draining(f64::from(world.moisture(cell)) / 255.0).value() * dt.value();
    let frozen = world.condition(cell).frozen.value() > 0.0;
    let soaks = if floor > head && !frozen { kind.map_or(0.0, drains) } else { 0.0 };
    Over { floor, level: floor + stands(world, cell), soaks }
}

/// Lays `water` m³ on the cells of metre `m` whose ground lies under `most`, or takes it off them where it is less than nothing; and what of it
/// was laid or taken, to the nanometre.
fn stand(terrain: &mut Terrain, m: [i64; 2], most: f64, water: f64) -> f64 {
    let low: Vec<_> = fine(m).filter(|&c| terrain.world().surface(c) <= most).collect();
    let Ok(count) = u32::try_from(low.len()) else { return 0.0 };
    // A nanometre on one cell, m³.
    let one = CELL.value() * CELL.value() * 1e-9;
    let each = whole(water.abs() / (one * f64::from(count.max(1))));
    let mut moved = 0.0;
    for cell in low {
        let was = terrain.world().patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap_or(0);
        let now = if water > 0.0 { was.saturating_add(each) } else { was.saturating_sub(each) };
        if terrain.set_water(cell, now) {
            moved += (f64::from(now) - f64::from(was)) * one;
        }
    }
    moved
}

/// The whole number of nanometres in `x`, held to what a cell holds.
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "clamped to a u32's range"
)]
fn whole(x: f64) -> u32 {
    x.clamp(0.0, f64::from(u32::MAX)) as u32
}

#[cfg(test)]
mod tests;
