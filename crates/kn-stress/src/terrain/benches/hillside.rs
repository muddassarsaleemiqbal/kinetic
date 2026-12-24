//! Bench 11 (`terrain.md` §3.10): two pieces of one hillside over a gravel road, in rain that has gone on for days. Its soil is 1.2 m of loam on firm ground at 30°. The trees on the
//! one were felled some years ago and their roots are gone; the other's still stand. An hour of the rain passes in a second. The water in both rises alike, until the felled one
//! lets go: its soil runs down over the road, pushes a road crew's hut before it and lies there a metre deep, loose, for somebody to dig off. The other stays where it is.
//!
//! In dry ground the bench waits two minutes for that, in moist ground one, and in saturated ground it comes down as the bench opens.

use kn_couple_terrain::{Going, Landslide, Rest};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Hillside, Ledger, SoilKind};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use super::super::{Machine, Site};
use super::ground::f64_of;
use super::pick::Wetness;
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;

/// The slides' numbers in the terrain's commits.
const IDS: [u32; 2] = [951, 952];
/// Where the hillside comes down to the flat, m, how steep it is, and how high its top stands.
const FOOT: f64 = 36.0;
const STEEP: f64 = 30.0;
const TOP: f64 = 19.6;
/// The road's sides along x, m.
const ROAD: [f64; 2] = [40.0, 48.0];
/// Where along x each piece that slides begins and ends, and the two along z, m.
const PIECE: [f64; 2] = [8.0, 26.0];
const ACROSS: [[f64; 2]; 2] = [[10.0, 22.0], [30.0, 42.0]];
/// The ground each may reach: its low corner, m, and its squares.
const CORNERS: [[f64; 2]; 2] = [[2.0, 2.0], [2.0, 27.0]];
const REACH: [usize; 2] = [190, 50];
/// What the trees' roots add to the standing one's soil, Pa (the middle of what conifers' do, R. C. Sidle 1991).
const ROOTS: f64 = 5_000.0;
/// The rain, m/s: 50 mm a day, and how many seconds of it pass in one.
const RAIN: f64 = 0.05 / 86_400.0;
const FASTER: f64 = 3_600.0;
/// The hut, m, how dense it is on the whole, kg/m³, how it grips the ground, and where its middle stands.
const HUT: DVec3 = DVec3::new(2.4, 2.4, 5.0);
const LIGHT: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(80.0);
const GRIPS: f64 = 0.5;
const STANDS: [f64; 2] = [44.0, 16.0];
/// The trees that stand: how thick and tall each trunk is, m, and where along x and z. The felled piece has stumps left only over its top.
const TRUNK: [f64; 2] = [0.36, 9.0];
const TREES: [[f64; 2]; 8] =
    [[9.0, 32.0], [10.5, 39.0], [14.0, 35.5], [16.5, 31.0], [18.0, 40.0], [21.5, 36.0], [24.0, 32.5], [25.0, 40.5]];
const STUMPS: [[f64; 2]; 3] = [[4.0, 12.0], [6.0, 16.5], [3.5, 20.5]];
/// How far a trunk goes on into the ground, m.
const ROOTED: f64 = 0.8;

/// 40 µm units in a metre.
pub(super) const PER_METER: i64 = 25_000;
/// Macro nodes are 2 m apart, 128 to a tile.
pub(super) const NODE: f64 = 2.0;
pub(super) const NODES: i64 = 128;

/// The bench, its hillside with as much water in it as `wet` says.
pub(super) fn bench(wet: Wetness) -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(slopes) = Slopes::new(&mut world, wet) {
        machines.push(Box::new(slopes));
    }
    let rain = Weather { rain: MetersPerSecond::new(RAIN), ..Weather::default() };
    Site::new(world, Terrain::new(map(wet)), rain, machines)
}

/// The hill over the flat, and the road.
fn map(wet: Wetness) -> MacroMap {
    let loam = || Strata::new(&[(SoilKind::Loam, 4 * PER_METER)]);
    let mut map = MacroMap::flat(0, loam());
    let soil = map.add_strata(loam());
    let road = map.add_strata(Strata::new(&[(SoilKind::Gravel, PER_METER / 2), (SoilKind::Loam, 3 * PER_METER)]));
    // The tiles before the hill's own go on as it begins, or its top would end in a cliff there that crumbles for ever.
    for (east, south) in [(0, 0), (-1, 0), (0, -1), (-1, -1)] {
        let mut tile = MacroTile::filled(MacroCell { strata: soil, base_moisture: wet.byte(), ..MacroCell::default() });
        for i in 0..NODES {
            let x = NODE * f64_of(i + east * NODES);
            let high = high(x);
            for j in 0..NODES {
                if let Some(cell) = tile.cell_mut(i, j) {
                    cell.elevation_mm = millimetres(high);
                    if (ROAD[0]..ROAD[1]).contains(&x) {
                        cell.strata = road;
                    }
                }
            }
        }
        map.set_tile(east, south, tile);
    }
    map
}

/// How high the ground lies at `x`, m.
fn high(x: f64) -> f64 {
    ((FOOT - x) * kn_math::det::tan(STEEP.to_radians())).clamp(0.0, TOP)
}

/// The trees and the stumps.
fn plant(world: &mut World) -> bool {
    let trunk = |[x, z]: [f64; 2], tall: f64| {
        let shape =
            Shape::Cylinder { half_length: Meters::new(0.5 * (tall + ROOTED)), radius: Meters::new(0.5 * TRUNK[0]) };
        let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let at = Pose::new(DVec3::new(x, high(x) + 0.5 * (tall - ROOTED), z), upright);
        BodyDesc::fixed(shape, Material::WOOD, at)
    };
    let trees = TREES.map(|at| trunk(at, TRUNK[1]));
    let stumps = STUMPS.map(|at| trunk(at, 0.35));
    trees.iter().chain(&stumps).all(|t| world.add_body(t).is_ok())
}

/// `metres` in whole millimetres, for a height the bench has.
pub(super) fn millimetres(metres: f64) -> i32 {
    (0..15).rev().fold(0, |mm, bit| {
        let more = mm | (1 << bit);
        if f64::from(more) <= metres * 1e3 { more } else { mm }
    })
}

/// The two pieces, and the hut.
#[derive(serde::Serialize, serde::Deserialize)]
struct Slopes {
    slides: Vec<Landslide>,
    hut: BodyId,
    rest: Rest,
    /// The rain's hours so far.
    hours: f64,
}

impl Slopes {
    fn new(world: &mut World, wet: Wetness) -> Option<Self> {
        let deep = Meters::new(1.2);
        let piece = |((id, across), (corner, roots)): ((u32, [f64; 2]), ([f64; 2], f64))| {
            let hill = Hillside {
                slope: Radians::new(STEEP.to_radians()),
                deep,
                long: Meters::new(40.0),
                cohesion: Pascals::new(2_000.0),
                roots: Pascals::new(roots),
                friction: Radians::new(33.0_f64.to_radians()),
                weight: PascalsPerMeter::new(18_000.0),
                lets: MetersPerSecond::new(5e-5),
                pores: 0.2,
                water: match wet {
                    Wetness::Dry => Meters::new(0.0),
                    Wetness::Moist => deep * 0.25,
                    Wetness::Saturated => deep * 0.6,
                },
            };
            let goes = move |x: f64, z: f64| (PIECE[0]..PIECE[1]).contains(&x) && (across[0]..across[1]).contains(&z);
            Landslide::new(id, (Meters::new(corner[0]), Meters::new(corner[1])), REACH, hill, goes)
        };
        let slides = IDS.into_iter().zip(ACROSS).zip(CORNERS.into_iter().zip([0.0, ROOTS])).map(piece).collect();
        let shape = Shape::cuboid(HUT);
        let made = Material { density: LIGHT, ..Material::WOOD };
        let at = Pose::at(DVec3::new(STANDS[0], 0.5 * HUT.y, STANDS[1]));
        let hut = world.add_body(&BodyDesc::dynamic(shape, made, at)).ok()?;
        if !plant(world) {
            return None;
        }
        Some(Self { slides, hut, rest: Rest::new(hut, shape, GRIPS)?, hours: 0.0 })
    }
}

impl Machine for Slopes {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let dt = world.settings().step;
        let _ = self.rest.prepare(world, ground);
        // The clock of the rain stops while something runs.
        let running = self.slides.iter().any(|s| s.going() == Going::Runs);
        if !running {
            self.hours += dt.value() * FASTER / 3_600.0;
        }
        for slide in &mut self.slides {
            if !running {
                slide.rains(MetersPerSecond::new(RAIN), dt * FASTER);
            }
            slide.step(dt);
            slide.push(world, self.hut);
        }
    }

    fn commits(&mut self, _world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.slides.iter_mut().flat_map(|s| s.commits(ground)));
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.slides.iter_mut().any(|s| s.fill(id, soil))
    }

    fn carried(&self) -> Ledger {
        self.slides.iter().fold(Ledger::default(), |mut all, s| {
            let _ = all.absorb(&mut s.carried());
            all
        })
    }

    fn describe(&self) -> String {
        let one = |s: &Landslide| {
            let (holds, water) = s.hill.map_or((0.0, 0.0), |hill| (hill.holds(), hill.water.value()));
            match s.going() {
                Going::Stands => format!("holds {holds:.2} times over with {water:.2} m of water in it"),
                Going::Runs => format!("runs, {:.0} t of it", s.carried().mass().value() / 1e3),
                Going::Lies => "has come down".to_owned(),
            }
        };
        let mut each = self.slides.iter().map(one);
        let (felled, wooded) = (each.next().unwrap_or_default(), each.next().unwrap_or_default());
        format!("{:.0} h of rain, 50 mm a day; felled hillside {felled}; wooded one {wooded}", self.hours)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "two hillsides")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "two hillsides")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.hours);
        for slide in &self.slides {
            h.f64(slide.hill.map_or(0.0, |hill| hill.water.value()));
            h.f64(slide.flow().map_or(0.0, kn_terrain_soil::Debris::volume));
        }
    }

    fn show(&self, _world: &World, out: &mut Moving) {
        for (which, slide) in self.slides.iter().enumerate() {
            out.flows.extend(slide.slabs().into_iter().map(|(n, at, size)| ([which, n], at, size)));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// In moist ground the felled piece comes down inside its minute, over the whole road, and takes the hut with it; the wooded one, as wet, stands. No soil is lost.
    #[test]
    fn the_felled_hillside_comes_down_on_the_road() {
        let mut site = bench(Wetness::Moist);
        let hut = site.world.bodies().next().unwrap();
        let mut second = 0;
        while second < 150 && !(site.describe()[0].contains("come down")) {
            for _ in 0..240 {
                site.step();
            }
            second += 1;
            if second % 10 == 0 {
                println!("{second} s: {}, hut at {:.1}", site.describe()[0], site.world.pose(hut).unwrap().position);
            }
        }
        let deep = |x: f64, z: f64| {
            let cell = kn_terrain_world::CellPos::under(Meters::new(x), Meters::new(z));
            site.terrain().world().loose_deep(cell).value()
        };
        let on = site.world.pose(hut).unwrap().position;
        println!(
            "{second} s, hut at {on:.1}, {:.2} and {:.2} m on the road, {:.2} on the other piece's",
            deep(41.0, 16.0),
            deep(46.0, 16.0),
            deep(44.0, 38.0)
        );
        println!("{}", site.describe()[0]);
        assert!(second < 150 && site.balanced() && site.describe()[0].contains("wooded one holds"));
        assert!(deep(41.0, 16.0) > 0.2 && deep(46.0, 16.0) > 0.2 && deep(44.0, 38.0) < 0.05 && on.x > STANDS[0] + 2.0);
    }
}
