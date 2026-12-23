//! The weather lab's avalanche (`weather-precip.md` §2.3, bench 3): two slopes of 38° over a road, side by side. As much snow lies on both in the end. On one it fell in two days, and it has settled;
//! on the other a storm lays it down in ten hours, faster than the snow under it grows stronger ([`kn_weather_surface::Slab`]). That one lets go, runs down over the road
//! ([`kn_couple_terrain::Landslide::snow`]), takes a parked car with it and lies there for somebody to dig off.
//!
//! Then it rains on the slope that held. Its water stays in the snow and pulls at once, and what the snow cannot hold reaches the layer and
//! takes its strength out ([`kn_weather_surface::Slab::rains`]), so that slope goes too, within the hours such slopes were measured going in,
//! and buries the far half of the road.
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
/// The rain that falls on the slope that held, once the other has come down, mm an hour.
const RAIN: f64 = 5.0;
/// The air, °C.
const AIR: f64 = -8.0;
/// How much of the storm goes by in a beat, s, and the beats between two layings of the cover.
const BEAT: f64 = 120.0;
const LAYS: u32 = 10;
/// Steps a beat while something runs.
const STEPS: u32 = 4;
/// The slides' numbers in the terrain's commits, the storm's slope first.
const IDS: [u32; 2] = [961, 1152];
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
    /// What each slope lets go of: the storm's, then the quiet one's.
    slides: [Landslide; 2],
    car: BodyId,
    rest: Rest,
    /// The storm so far, s, and the beats since the start.
    storm: Seconds,
    beats: u32,
    /// Whether it has begun to rain on the slope that held, and how long it has rained, s.
    raining: bool,
    rained: Seconds,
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
            if let Some(quiet) = out.get_mut(1) {
                falls(quiet, QUIET, false, air, Seconds::new(3_600.0));
            }
        }
        let middle = 0.5 * SIZE[1];
        let corner = (Meters::new(0.0), Meters::new(0.0));
        let band =
            |from: f64, to: f64| move |x: f64, z: f64| (PIECE[0]..PIECE[1]).contains(&x) && (from..to).contains(&z);
        let [storm, quiet] = IDS;
        let slides = [
            Landslide::snow(storm, corner, [192, 80], band(SIDES, middle - SIDES)),
            Landslide::snow(quiet, corner, [192, 80], band(middle + SIDES, SIZE[1] - SIDES)),
        ];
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
            slides,
            car,
            storm: Seconds::new(0.0),
            beats: 0,
            raining: false,
            rained: Seconds::new(0.0),
        };
        new.lays();
        Some(new)
    }

    /// Whether all that will happen has: both slopes have come down and lie still.
    #[must_use]
    pub fn over(&self) -> bool {
        self.slides.iter().all(|slide| slide.going() == Going::Lies)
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

    /// Whether the storm's slope stands, runs or lies.
    #[must_use]
    pub fn going(&self) -> Going {
        self.goings()[0]
    }

    /// How each slope goes, the storm's and the one that held.
    #[must_use]
    pub fn goings(&self) -> [Going; 2] {
        let going = |n: usize| self.slides.get(n).map_or(Going::Lies, Landslide::going);
        [going(0), going(1)]
    }

    /// Whether it is raining on the slope that held, and for how long, h.
    #[must_use]
    pub fn rain(&self) -> Option<f64> {
        self.raining.then(|| self.rained.value() / 3_600.0)
    }

    /// How much water the layer under the slope that held is carrying, per cent of its own weight.
    #[must_use]
    pub fn wet(&self) -> f64 {
        self.slabs.get(1).map_or(0.0, |slab| slab.wet)
    }

    /// Each slope's snow, the storm's and the quiet days': how many times over it holds, and how deep it lies.
    #[must_use]
    pub fn slopes(&self) -> [(f64, Meters); 2] {
        let [storm, quiet] = &self.slabs;
        let [new, old] = &self.packs;
        [(storm.holds(), new.depth()), (quiet.holds(), old.depth())]
    }

    /// What runs, t, from both slopes.
    #[must_use]
    pub fn runs(&self) -> f64 {
        self.slides.iter().map(|slide| slide.carried().mass().value()).sum::<f64>() / 1e3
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
        let running: f64 = self.slides.iter().map(|slide| slide.deep(x, z).value()).sum();
        [high(x), lies + running]
    }

    /// One 60 Hz beat; nothing once it is over. A slope whose layer has given way lets go; while nothing runs, the weather goes on, and it
    /// rains on the slope that held once the other lies still.
    pub fn beat(&mut self) {
        if self.over() {
            return;
        }
        let gone = [0, 1].map(|n| self.slabs.get(n).is_some_and(|slab| slab.holds() < 1.0));
        let lets_go = self.slides.iter().zip(gone).any(|(slide, gone)| gone && slide.going() == Going::Stands);
        if lets_go {
            self.lays();
            for (slide, gone) in self.slides.iter_mut().zip(gone) {
                if gone && slide.going() == Going::Stands {
                    slide.release();
                }
            }
            self.step();
            return;
        }
        if self.slides.iter().any(|slide| slide.going() == Going::Runs) {
            (0..STEPS).for_each(|_| self.step());
            return;
        }
        self.weathers();
    }

    /// A beat of weather on both slopes: snow on the storm's until it goes, and then rain on the one that held.
    fn weathers(&mut self) {
        let Some(air) = self.slabs.first().map(|slab| slab.temperature) else { return };
        let dt = Seconds::new(BEAT);
        self.raining = self.raining || self.goings()[0] == Going::Lies;
        let rates = if self.raining { [0.0, RAIN] } else { [STORM, 0.0] };
        for (((slab, pack), rate), wet) in
            self.slabs.iter_mut().zip(&mut self.packs).zip(rates).zip([false, self.raining])
        {
            let mut both = (*slab, *pack);
            falls(&mut both, rate, wet, air, dt);
            (*slab, *pack) = both;
        }
        if self.raining {
            self.rained += dt;
        } else {
            self.storm += dt;
        }
        self.beats += 1;
        if self.beats.is_multiple_of(LAYS) {
            self.lays();
        }
    }

    /// One step of what runs on either slope, and of the car in it.
    fn step(&mut self) {
        let dt = self.world.settings().step;
        let _ = self.rest.prepare(&mut self.world, self.terrain.world());
        for slide in &mut self.slides {
            slide.step(dt);
            slide.push(&mut self.world, self.car);
        }
        self.world.step();
        let mut commits = Vec::new();
        for slide in &mut self.slides {
            commits.extend(slide.commits(self.terrain.world()));
        }
        let _ = self.terrain.step(commits, &Weather::default(), dt);
        for (id, mut soil) in self.terrain.take_cut() {
            for slide in &mut self.slides {
                let _ = slide.fill(id, &mut soil);
            }
        }
    }

    /// Lays each slope's snow over it and the flat below it, leaving alone a slope whose snow has already gone: what it let go of lies
    /// where it ran, and its own slope is bare.
    fn lays(&mut self) {
        let [storm, quiet] = self.packs.map(|pack| SnowCover::new(pack.water, pack.density));
        let stands = self.goings().map(|going| going == Going::Stands);
        let middle = CellPos::under(Meters::new(0.0), Meters::new(0.5 * SIZE[1])).z;
        self.terrain.lay_weather(|key, patch| {
            let o = key.origin();
            for (x, z) in (0..32).flat_map(|x| (0..32).map(move |z| (x, z))) {
                let cell = CellPos::new(o.x + x, o.z + z);
                let near = cell.z < middle;
                let (cover, standing) = if near { (storm, stands[0]) } else { (quiet, stands[1]) };
                if standing {
                    patch.set_snow(cell, cover);
                }
            }
        });
    }
}

/// `dt` of snow, or of rain where `wet`, at `rate` mm of water an hour, on a slope and what it would go on. Rain soaks the snow that lies
/// there rather than deepening it, so the pack takes none of it.
fn falls((slab, pack): &mut (Slab, Snowpack), rate: f64, wet: bool, air: Kelvin, dt: Seconds) {
    let rate = KilogramsPerSquareMeterSecond::new(rate / 3_600.0);
    if wet {
        slab.rains(rate, dt);
    } else {
        slab.snows(rate, dt);
        pack.fall(rate, air, dt);
    }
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

    /// The storm's slope goes after some ten hours with 50 kg/m² on it and the quiet one, with as much, stays. The snow comes over the road
    /// and takes the car along; every kilogram that left the slope lies below. Then it rains on the slope that held, and that one goes too,
    /// within the hours such slopes were measured going in, and lies over the far half of the road.
    #[test]
    fn the_storm_brings_one_slope_down_and_rain_brings_the_other() {
        let mut snow = Avalanche::new().unwrap();
        let mut beats = 0;
        let mass = |a: &Avalanche| {
            let cells = (0..PATCHES[0] * 32).flat_map(|x| (0..PATCHES[1] * 32).map(move |z| CellPos::new(x, z)));
            let cover: f64 = cells.map(|c| a.terrain.world().snow(c).mass().value() / 64.0).sum();
            let loose = a.terrain.world().total().mass().value();
            let carried: f64 = a.slides.iter().map(|slide| slide.carried().mass().value()).sum();
            cover + loose + carried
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
                println!("rain {:.1?} h, {:.1} % water, going {:?}", snow.rain(), snow.wet(), snow.goings());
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
        println!("rained {:.2?} h, {:.1} % water in the layer", snow.rain(), snow.wet());
        assert!(snow.over() && (8.0..13.0).contains(&snow.hours()));
        assert!((mass(&snow) / before - 1.0).abs() < 0.01 && car.x > PARKED[0] + 1.0);
        assert!(on(52.0, 5.0) > 0.1 && on(20.0, 10.0) < 0.01 && on(20.0, 30.0) < 0.01);
        // The rain took the slope that held two days of snow, within the hours such slopes were measured going in.
        assert!(matches!(snow.rain(), Some(h) if (0.1..13.0).contains(&h)), "{:?}", snow.rain());
        assert!(snow.wet() > 3.0 && on(52.0, 30.0) > 0.1);
    }
}
