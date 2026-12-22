//! The wind drifting the snow cover over the terrain (`weather-precip.md` §2.2), minute by minute: what
//! `kn_weather_surface::drift` says a wind carries hopping along the ground, taken off open snow and laid in the lee of what
//! stands over it.
//!
//! The wind crosses the made patches in lines a cell apart. Behind a crest, the edge of a ploughed lane or a bank, it is
//! weak: it meets the ground again only some seven heights on (Eaton & Johnston 1981, *AIAA Journal* 19(9):1093–1100) and has its
//! speed back about thirty heights on (Heisler & DeWalle 1988, *Agriculture, Ecosystems & Environment* 22/23:41–69), taken as
//! a straight line between. What it can no longer carry there falls, until the snow stands so high that it can. So a lane
//! across the wind fills from its windward edge to a line falling one in thirty, and one along it stays open. Over snow
//! loose enough the wind takes up what it still can. A crest is a height over the ground as the map has it: a hill's own
//! slopes shelter nothing here. A line meets the made ground with what open snow upwind gave it. Whole millimetres move;
//! what is less stays in the air for the cells after, so no mass is lost.

use std::collections::BTreeMap;

use kn_terrain::Terrain;
use kn_terrain_world::{CELL, CellPos, PatchKey, SnowCover, UNIT, World as Ground};
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds};
use kn_weather::WeatherWorld;
use kn_weather_surface::drift::{LOOSE, carried, taken_up};

/// Where the wind meets the ground again behind a crest and where it has its speed back, in heights of the crest.
const MEETS: f64 = 7.0;
const RECOVERED: f64 = 30.0;
/// Steps of the table of what a weakened wind carries.
const SHARES: u32 = 64;
/// How often the wind's work is laid.
pub const EVERY: Seconds = Seconds::new(60.0);
/// The density new drifts lie at: wind-broken grains pack closer than flakes do, about this (an estimate).
const DRIFTED: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(250.0);
/// Dry air's gas constant, J/(kg·K) (ISO 2533:1975).
const GAS: f64 = 287.052_87;
/// The golden ratio's fraction: where along a line its first grain falls, from minute to minute, so that no pattern of
/// whole millimetres stands still.
const TURN: f64 = 0.618_033_988_749_894_8;

/// The wind over a piece of terrain and the open snow it comes over.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blow {
    /// The wind 10 m up along the terrain's x and z.
    pub wind: [MetersPerSecond; 2],
    /// The air's temperature and density.
    pub air: Kelvin,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// Whether loose snow lies upwind of the ground that is made.
    pub upwind: bool,
}

impl Blow {
    /// The wind and the snow at (`east`, `north`) on `weather`'s map; none off it.
    #[must_use]
    pub fn at(weather: &WeatherWorld, east: Meters, north: Meters) -> Option<Self> {
        let sample = weather.weather(east, north)?;
        let snow = weather.cover(east, north).unwrap_or_default().snow;
        let density = sample.pressure.value() / (GAS * sample.temperature.value());
        Some(Self {
            wind: [sample.wind.east, -sample.wind.north],
            air: sample.temperature,
            density: KilogramsPerCubicMeter::new(density),
            upwind: snow.depth().value() > 0.0 && snow.density.value() <= LOOSE.value(),
        })
    }
}

/// What a line of wind carries and where its last crest stands.
struct Line {
    /// The snow in the air, kg for each metre across the wind.
    load: f64,
    /// The crest's height over the map's ground, and how far behind it the wind is, m.
    crest: f64,
    behind: f64,
    /// The part of a millimetre's fall it is owed.
    owed: f64,
}

/// Lets `blow` drift the snow on `terrain` for `dt`, the `turn`th time.
pub fn drift(terrain: &mut Terrain, blow: &Blow, dt: Seconds, turn: u64) {
    let [x, z] = blow.wind.map(|w| w.value());
    let speed = kn_math::det::hypot(x, z);
    let most = carried(MetersPerSecond::new(speed), blow.air, blow.density, dt).value();
    if most <= 0.0 {
        return;
    }
    let world = terrain.world();
    let keys = world.patch_keys();
    let mut laid: BTreeMap<CellPos, SnowCover> = BTreeMap::new();
    // Along the axis the wind runs more of; a line steps one cell along it and `slope` of one across.
    let along_x = x.abs() >= z.abs();
    let (main, cross) = if along_x { (x, z) } else { (z, x) };
    let (way, slope) = (if main >= 0.0 { 1 } else { -1 }, cross / main.abs());
    let step = CELL.value() * speed / main.abs();
    let weak = |n: u32| {
        let share = f64::from(n) / f64::from(SHARES);
        carried(MetersPerSecond::new(speed * share), blow.air, blow.density, dt).value()
    };
    let carries: Vec<f64> = (0..=SHARES).map(weak).collect();
    let sweep = Sweep { way, slope, along_x, step, most, carries, upwind: blow.upwind, turn };
    for (line, cells) in sweep.lines(&keys) {
        sweep.blow(world, line, &cells, &mut laid);
    }
    terrain.lay_weather(|key, patch| {
        let origin = key.origin();
        let last = CellPos::new(origin.x + PATCH - 1, origin.z + PATCH - 1);
        for z in origin.z..=last.z {
            for x in origin.x..=last.x {
                let cell = CellPos::new(x, z);
                if let Some(&cover) = laid.get(&cell) {
                    patch.set_snow(cell, cover);
                }
            }
        }
    });
}

/// Cells along a patch.
const PATCH: i64 = kn_terrain_world::PATCH_CELLS;

/// How the wind crosses the cells.
struct Sweep {
    way: i64,
    slope: f64,
    along_x: bool,
    /// The wind's way from cell to cell, m.
    step: f64,
    /// The most it carries, kg for each metre across it.
    most: f64,
    /// The same for a wind of each share of its speed, in [`SHARES`] steps.
    carries: Vec<f64>,
    upwind: bool,
    turn: u64,
}

impl Sweep {
    /// The cell `i` along the main axis on line `line`.
    fn cell(&self, i: i64, line: i64) -> CellPos {
        let j = line
            .saturating_add(whole((real(i) * f64::from(i32::try_from(self.way).unwrap_or(1)) * self.slope).round()));
        if self.along_x { CellPos::new(i, j) } else { CellPos::new(j, i) }
    }

    /// Every line over the patches `keys`, with the main axis's places it takes them at, downwind in order.
    fn lines(&self, keys: &[PatchKey]) -> BTreeMap<i64, Vec<i64>> {
        let mut out: BTreeMap<i64, Vec<i64>> = BTreeMap::new();
        for key in keys {
            let o = key.origin();
            let (i0, j0) = if self.along_x { (o.x, o.z) } else { (o.z, o.x) };
            for i in i0..i0 + PATCH {
                let shift = match (self.cell(i, 0), self.along_x) {
                    (c, true) => c.z,
                    (c, false) => c.x,
                };
                for j in j0..j0 + PATCH {
                    out.entry(j - shift).or_default().push(i);
                }
            }
        }
        for cells in out.values_mut() {
            cells.sort_unstable_by_key(|i| i * self.way);
        }
        out
    }

    /// One line of wind over `places`, what it changes put in `laid`.
    fn blow(&self, world: &Ground, line: i64, places: &[i64], laid: &mut BTreeMap<CellPos, SnowCover>) {
        let phase = (real(line) + real(i64::try_from(self.turn % (1 << 40)).unwrap_or(0))) * TURN;
        let fresh = || Line {
            load: if self.upwind { self.most } else { 0.0 },
            crest: f64::NEG_INFINITY,
            behind: 0.0,
            owed: phase - phase.floor(),
        };
        let mut wind = fresh();
        let mut before = None;
        for &i in places {
            // Past a gap in the made ground it comes over open snow again.
            if before.is_some_and(|b: i64| (i - b).abs() > 1) {
                wind = fresh();
            }
            before = Some(i);
            let cell = self.cell(i, line);
            let cover = world.snow(cell);
            let ground = i32::try_from(world.original_units(cell)).map_or(0.0, f64::from) * UNIT.value();
            let next = self.over(&mut wind, world.surface(cell) - ground, cover);
            if next != cover {
                laid.insert(cell, next);
            }
        }
    }

    /// The most a wind of `share` of its speed carries.
    fn most_at(&self, share: f64) -> f64 {
        let at = share.clamp(0.0, 1.0) * f64::from(SHARES);
        let low = usize::try_from(whole(at.floor())).unwrap_or(0);
        let of = |n: usize| self.carries.get(n).copied().unwrap_or(self.most);
        of(low) + (of(low + 1) - of(low)) * (at - at.floor())
    }

    /// The share of its speed at which the wind just carries `load`.
    fn share_for(&self, load: f64) -> f64 {
        let n = self.carries.iter().position(|&c| c >= load).unwrap_or(self.carries.len());
        (real(i64::try_from(n).unwrap_or(0)) / f64::from(SHARES)).min(1.0)
    }

    /// The wind over one cell, its ground `ground` over the map's, under `cover`: the cover it leaves.
    fn over(&self, wind: &mut Line, ground: f64, cover: SnowCover) -> SnowCover {
        let top = ground + cover.depth().value();
        wind.behind += self.step;
        let drop = wind.crest - top;
        if drop * RECOVERED <= wind.behind {
            (wind.crest, wind.behind) = (top, 0.0);
            return self.lift(wind, cover);
        }
        let share = (wind.behind / drop - MEETS) / (RECOVERED - MEETS);
        if self.most_at(share) >= wind.load {
            return self.lift(wind, cover);
        }
        // It lets fall what it cannot carry, till the snow stands where it can.
        let heights = MEETS + (RECOVERED - MEETS) * self.share_for(wind.load);
        let room = (drop - wind.behind / heights).max(0.0) * DRIFTED.value() * self.step;
        self.drop(wind, cover, room.min(wind.load - self.most_at(share)))
    }

    /// `mass` of the wind's load, kg for each metre across it, let fall on `cover`, to the whole millimetre.
    fn drop(&self, wind: &mut Line, cover: SnowCover, mass: f64) -> SnowCover {
        let grain = 1e-3 * DRIFTED.value() * self.step;
        let falls = (mass / grain + wind.owed).floor().min((wind.load / grain).floor());
        wind.owed = (wind.owed + mass / grain - falls).clamp(0.0, 1.0);
        if falls < 1.0 {
            return cover;
        }
        let total = cover.mass().value() + falls * 1e-3 * DRIFTED.value();
        let next = cover_of(total, total / (cover.depth().value() + falls * 1e-3));
        wind.load = (wind.load - (next.mass().value() - cover.mass().value()) * self.step).max(0.0);
        next
    }

    /// What it takes up off `cover`, a fetch's share of what it could still carry, to the whole millimetre.
    fn lift(&self, wind: &mut Line, cover: SnowCover) -> SnowCover {
        if cover.mm == 0 || cover.density().value() > LOOSE.value() || wind.behind > 0.0 {
            return cover;
        }
        let wants = (self.most - wind.load) * taken_up(Meters::new(self.step));
        let grain = 1e-3 * cover.density().value() * self.step;
        let lifts = (wants / grain + wind.owed).floor().clamp(0.0, f64::from(cover.mm));
        wind.owed = (wind.owed + wants / grain - lifts).clamp(0.0, 1.0);
        let left = cover.mm.saturating_sub(millimetres(lifts));
        let next = if left == 0 { SnowCover::default() } else { SnowCover { mm: left, ..cover } };
        wind.load += (cover.mass().value() - next.mass().value()) * self.step;
        next
    }
}

/// `mass` kg/m² of snow at `density`.
fn cover_of(mass: f64, density: f64) -> SnowCover {
    SnowCover::new(KilogramsPerSquareMeter::new(mass), KilogramsPerCubicMeter::new(density))
}

/// A whole number of millimetres.
fn millimetres(n: f64) -> u16 {
    u16::try_from(crate::terrain::whole(n)).unwrap_or(u16::MAX)
}

/// A whole `f64` as an integer, none past 2⁵².
fn whole(x: f64) -> i64 {
    let n = i64::try_from(crate::terrain::whole(x.abs())).unwrap_or(i64::MAX);
    if x < 0.0 { -n } else { n }
}

/// A cell index as a double, exact for any map smaller than 2³¹ cells.
fn real(i: i64) -> f64 {
    f64::from(i32::try_from(i).unwrap_or(i32::MAX))
}

#[cfg(test)]
mod tests;
