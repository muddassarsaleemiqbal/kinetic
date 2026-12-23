//! The weather lab's avalanche (`weather-precip.md` §2.3, bench 3): two slopes of 38° over a road, side by side. As much snow lies on both in the end. On one it fell in two days, and it has settled;
//! on the other a storm lays it down in ten hours, faster than the snow under it grows stronger ([`kn_weather_surface::Slab`]). That one lets go, runs down over the road
//! ([`kn_couple_terrain::Landslide::snow`]), takes a parked car with it and lies there for somebody to dig off.
//!
//! Two minutes of the storm go by in a beat; what runs, runs at its own pace.

use kn_couple_terrain::{Going, Landslide, Rest};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{CellPos, MacroCell, MacroMap, MacroTile, PATCH_CELLS, PatchKey, SnowCover, Strata};
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, Meters, Radians, Seconds};
use kn_weather_surface::{Slab, Snowpack};

/// The ground, in patches of 4 m along the slopes and across them, and in metres.
const PATCHES: [i64; 2] = [24, 10];
const SIZE: [f64; 2] = [96.0, 40.0];
/// Where the slopes come down to the flat, m, how steep they are and how high their top is.
const FOOT: f64 = 46.0;
const STEEP: f64 = 38.0;
const TOP: f64 = 35.0;
/// Where along `x` the snow that goes begins and ends, and how far from its own slope's sides, m.
const PIECE: [f64; 2] = [3.0, 44.0];
const SIDES: f64 = 2.0;
/// The road's sides, m.
const ROAD: [f64; 2] = [48.0, 55.0];
/// The storm's snow and the quiet days', as water, mm an hour, and how long those went on before it, h.
const STORM: f64 = 5.0;
const QUIET: f64 = 1.0;
const BEFORE: u32 = 48;
/// The air, °C.
const AIR: f64 = -8.0;
/// How much of the storm goes by in a beat, s, and the beats between two layings of the cover.
const BEAT: f64 = 120.0;
const LAYS: u32 = 10;
/// Steps a beat while something runs.
const STEPS: u32 = 4;
/// The slide's number in the terrain's commits.
const ID: u32 = 961;
/// The parked car: a block of its size, m, its density that of a car of 1.4 t, kg/m³, how its tyres grip the snow it stands on, and where it stands.
const CAR: DVec3 = DVec3::new(1.8, 1.45, 4.4);
const LIGHT: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1_400.0 / (1.8 * 1.45 * 4.4));
const GRIPS: f64 = 0.3;
const PARKED: [f64; 2] = [50.0, 10.0];

/// The two slopes.
pub struct Avalanche {
    world: World,
    terrain: Terrain,
    /// What each slope's snow would go on, and its whole pack: the storm's, then the quiet one's.
    slabs: [Slab; 2],
    packs: [Snowpack; 2],
    slide: Landslide,
    car: BodyId,
    rest: Rest,
    /// The storm so far, s, and the beats since the start.
    storm: Seconds,
    beats: u32,
}

/// How high the ground lies at `x`, m.
fn high(x: f64) -> f64 {
    ((FOOT - x) * libm::tan(STEEP.to_radians())).clamp(0.0, TOP)
}

impl Avalanche {
    /// The ground's length down the slopes and its width across them, m.
    pub const SIZE: [f64; 2] = SIZE;
    /// The road's two sides, m.
    pub const ROAD: [f64; 2] = ROAD;
    /// The car, m: wide, high and long.
    pub const CAR: DVec3 = CAR;

    /// The slopes as the storm begins on one of them; none where a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let air = Kelvin::from_celsius(AIR)?;
        let bare = Slab::fresh(Radians::new(STEEP.to_radians()), air);
        let mut out = [(bare, Snowpack::default()); 2];
        for _ in 0..BEFORE {
            falls(&mut out[1], QUIET, air, Seconds::new(3_600.0));
        }
        let middle = 0.5 * SIZE[1];
        let goes = |x: f64, z: f64| (PIECE[0]..PIECE[1]).contains(&x) && (SIDES..middle - SIDES).contains(&z);
        let slide = Landslide::snow(ID, (Meters::new(0.0), Meters::new(0.0)), [192, 80], goes);
        let shape = Shape::cuboid(CAR);
        let made = Material { density: LIGHT, ..Material::STEEL };
        let stands = Pose::at(DVec3::new(PARKED[0], 0.5 * CAR.y, PARKED[1]));
        let car = world.add_body(&BodyDesc::dynamic(shape, made, stands)).ok()?;
        let mut new = Self {
            rest: Rest::new(car, shape, GRIPS)?,
            world,
            terrain: land(),
            slabs: out.map(|(slab, _)| slab),
            packs: out.map(|(_, pack)| pack),
            slide,
            car,
            storm: Seconds::new(0.0),
            beats: 0,
        };
        new.lays();
        Some(new)
    }

    /// Whether all that will happen has.
    #[must_use]
    pub fn over(&self) -> bool {
        self.slide.going() == Going::Lies
    }

    /// The storm so far, h.
    #[must_use]
    pub fn hours(&self) -> f64 {
        self.storm.value() / 3_600.0
    }

    /// The storm so far, in the tenths of an hour its snow is laid at.
    #[must_use]
    pub const fn tenths(&self) -> u32 {
        self.beats / LAYS
    }

    /// Whether it stands, runs or lies.
    #[must_use]
    pub const fn going(&self) -> Going {
        self.slide.going()
    }

    /// Each slope's snow, the storm's and the quiet days': how many times over it holds, and how deep it lies.
    #[must_use]
    pub fn slopes(&self) -> [(f64, Meters); 2] {
        let [storm, quiet] = &self.slabs;
        let [new, old] = &self.packs;
        [(storm.holds(), new.depth()), (quiet.holds(), old.depth())]
    }

    /// What runs, t.
    #[must_use]
    pub fn runs(&self) -> f64 {
        self.slide.carried().mass().value() / 1e3
    }

    /// Where the car is.
    #[must_use]
    pub fn car(&self) -> Option<Pose> {
        self.world.pose(self.car)
    }

    /// How high the ground lies at a place, and how deep the snow on it, lying and running, m.
    #[must_use]
    pub fn snow(&self, x: f64, z: f64) -> [f64; 2] {
        let cell = CellPos::under(Meters::new(x), Meters::new(z));
        let ground = self.terrain.world();
        let lies = ground.snow(cell).depth().value() + ground.loose_deep(cell).value();
        [high(x), lies + self.slide.deep(x, z).value()]
    }

    /// One 60 Hz beat; nothing once it is over.
    pub fn beat(&mut self) {
        match self.slide.going() {
            Going::Lies => {}
            Going::Stands if self.slabs[0].holds() >= 1.0 => {
                let (dt, air) = (Seconds::new(BEAT), self.slabs[0].temperature);
                for ((slab, pack), rate) in self.slabs.iter_mut().zip(&mut self.packs).zip([STORM, 0.0]) {
                    let mut both = (*slab, *pack);
                    falls(&mut both, rate, air, dt);
                    (*slab, *pack) = both;
                }
                self.storm += dt;
                self.beats += 1;
                if self.beats.is_multiple_of(LAYS) {
                    self.lays();
                }
            }
            Going::Stands => {
                self.lays();
                self.slide.release();
                self.step();
            }
            Going::Runs => (0..STEPS).for_each(|_| self.step()),
        }
    }

    /// One step of what runs, and of the car in it.
    fn step(&mut self) {
        let dt = self.world.settings().step;
        let _ = self.rest.prepare(&mut self.world, self.terrain.world());
        self.slide.step(dt);
        self.slide.push(&mut self.world, self.car);
        self.world.step();
        let commits = self.slide.commits(self.terrain.world());
        let _ = self.terrain.step(commits, &Weather::default(), dt);
        for (id, mut soil) in self.terrain.take_cut() {
            let _ = self.slide.fill(id, &mut soil);
        }
    }

    /// Lays each slope's snow over it and the flat below it.
    fn lays(&mut self) {
        let [storm, quiet] = self.packs.map(|pack| SnowCover::new(pack.water, pack.density));
        let middle = CellPos::under(Meters::new(0.0), Meters::new(0.5 * SIZE[1])).z;
        self.terrain.lay_weather(|key, patch| {
            let o = key.origin();
            for (x, z) in (0..32).flat_map(|x| (0..32).map(move |z| (x, z))) {
                let cell = CellPos::new(o.x + x, o.z + z);
                patch.set_snow(cell, if cell.z < middle { storm } else { quiet });
            }
        });
    }
}

/// `dt` of snow, `rate` mm of water an hour, on a slope and what it would go on.
fn falls((slab, pack): &mut (Slab, Snowpack), rate: f64, air: Kelvin, dt: Seconds) {
    let rate = KilogramsPerSquareMeterSecond::new(rate / 3_600.0);
    slab.snows(rate, dt);
    pack.fall(rate, air, dt);
    pack.settle(dt);
}

/// The slopes and the flat below them, of rock as hard as a road.
fn land() -> Terrain {
    let mut map = MacroMap::flat(0, Strata::new(&[]));
    let mut tile = MacroTile::filled(MacroCell::default());
    for i in 0..128_i64 {
        let x = 2.0 * f64::from(i32::try_from(i).unwrap_or(0));
        let millimetres = libm::round(high(x) * 1e3);
        // Counted up to rather than cast.
        let tall = (0..16)
            .rev()
            .fold(0_i32, |mm, bit| if f64::from(mm | (1 << bit)) <= millimetres { mm | (1 << bit) } else { mm });
        for j in 0..128 {
            if let Some(cell) = tile.cell_mut(i, j) {
                cell.elevation_mm = tall;
            }
        }
    }
    map.set_tile(0, 0, tile);
    let mut terrain = Terrain::new(map);
    let patches = (0..PATCHES[0]).flat_map(|x| (0..PATCHES[1]).map(move |z| (x, z)));
    for (x, z) in patches {
        terrain.make(PatchKey::of(CellPos::new(x * PATCH_CELLS, z * PATCH_CELLS)));
    }
    terrain
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The storm's slope goes after some ten hours with 50 kg/m² on it and the quiet one, with as much, stays. The snow comes over the road and takes the car along; every kilogram that left the
    /// slope lies below.
    #[test]
    fn the_storm_brings_one_slope_down() {
        let mut snow = Avalanche::new().unwrap();
        let mut beats = 0;
        let mass = |a: &Avalanche| {
            let cells = (0..PATCHES[0] * 32).flat_map(|x| (0..PATCHES[1] * 32).map(move |z| CellPos::new(x, z)));
            let cover: f64 = cells.map(|c| a.terrain.world().snow(c).mass().value() / 64.0).sum();
            let loose = a.terrain.world().total().mass().value();
            cover + loose + a.slide.carried().mass().value()
        };
        let (mut before, mut took) = (0.0, 0.0_f64);
        while !snow.over() && beats < 60 * 120 {
            let stood = snow.going() == Going::Stands;
            snow.beat();
            if stood {
                before = mass(&snow);
            }
            beats += 1;
            took = took.max(snow.runs());
            if beats % 60 == 0 {
                println!(
                    "{} s, {:.1} h: {:?}, {:?}, {:.0} t, car at {:.1}",
                    beats / 60,
                    snow.hours(),
                    snow.going(),
                    snow.slopes(),
                    snow.runs(),
                    snow.car().unwrap().position
                );
                println!(
                    "at the foot {:?}, on the road {:?}",
                    snow.slide.flow().map(|f| (f.depth(90, 20).value(), f.speed(90, 20)[0].value())),
                    snow.slide.flow().map(|f| (f.depth(100, 20).value(), f.speed(100, 20)[0].value()))
                );
            }
        }
        let car = snow.car().unwrap().position;
        let on = |x: f64, z: f64| snow.snow(x, z)[1];
        println!(
            "{beats} beats, {took:.0} t, car at {car:.1}, on the road {:.2} and {:.2} m, up the slope {:.3} and {:.2} m",
            on(52.0, 5.0),
            on(52.0, 30.0),
            on(20.0, 10.0),
            on(20.0, 30.0)
        );
        println!("{before:.0} kg before, {:.0} after", mass(&snow));
        assert!(snow.over() && (8.0..13.0).contains(&snow.hours()) && snow.slopes()[1].0 > 1.2);
        assert!((mass(&snow) / before - 1.0).abs() < 0.01 && car.x > PARKED[0] + 1.0);
        assert!(on(52.0, 5.0) > on(52.0, 30.0) + 0.1 && on(20.0, 10.0) < 0.01);
    }
}
