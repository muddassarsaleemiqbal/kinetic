//! Bench 9: a quarry's haul road, level at its top and its foot with a hill down at one in ten between them. A laden articulated hauler, whole
//! (`traction/hauler`'s `Plant`), comes down it on its retarder, or on its brakes alone until its axles' oil has had enough
//! (`coverage-machines.md`, ADT, swap 2; decision §1122).

use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_units::Kelvin;

pub use crate::traction::hauler::{Hands, Panel};

use crate::terrain::mud::Lane;
use crate::terrain::{Machine, Works};
use crate::traction::hauler::Hauler;

/// Where the hill begins and ends, m along, and how steep it is.
const HILL: [f64; 2] = [30.0, 480.0];
const GRADE: f64 = 0.10;
/// The macro terrain's nodes, m apart, and how many to a tile.
const NODE: f64 = 2.0;
const NODES: i32 = 128;
/// The truck's road along the hill: its straight, m along; it never gets round.
const ROAD: Lane = Lane { z: 20.0, ends: [0.0, 700.0], radius: 20.0 };

/// What the bench is set to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setting {
    /// The speed it is let down at, m/s, and how warm its axles' oil is, °C.
    pub speed: f64,
    /// The oil.
    pub warm: f64,
}

/// The truck's bodies, for a drawing.
#[derive(Clone, Debug, PartialEq)]
pub struct Parts {
    /// Its front frame, its rear one with its load, the joint's yoke between them and its steering wheel.
    pub front: BodyId,
    /// The rear frame.
    pub rear: BodyId,
    /// The yoke.
    pub yoke: BodyId,
    /// The steering wheel.
    pub helm: BodyId,
    /// The front wheels' arms and the bogie's beams.
    pub links: Vec<BodyId>,
    /// The wheels: front left and right, then the bogie's left ones and right ones.
    pub wheels: Vec<BodyId>,
    /// The shafts inside its front frame.
    pub shafts: Vec<BodyId>,
}

/// The truck on its hill.
pub struct Haul {
    world: World,
    works: Works,
    truck: Hauler,
}

/// How far below its top the road is at `x` along, m.
fn below(x: f64) -> f64 {
    let [top, foot] = HILL;
    GRADE * (x.clamp(top, foot) - top)
}

fn ground() -> Terrain {
    let mut map = MacroMap::flat(0, Strata::new(&[]));
    for east in -1..=3_i32 {
        let mut tile = MacroTile::filled(MacroCell::default());
        for i in 0..NODES {
            let mm = libm::round(-1e3 * below(NODE * f64::from(i + east * NODES)));
            // Whole millimetres well inside an i32, by halving.
            let mm = (0..18).rev().fold(0_i32, |sum, bit| {
                let more = sum | (1 << bit);
                if f64::from(more) <= -mm { more } else { sum }
            });
            for j in 0..NODES {
                if let Some(cell) = tile.cell_mut(i64::from(i), i64::from(j)) {
                    cell.elevation_mm = -mm;
                }
            }
        }
        for south in [-1, 0] {
            map.set_tile(i64::from(east), south, tile.clone());
        }
    }
    Terrain::new(map)
}

impl Haul {
    /// A laden hauler rolling toward the hill's top. `None` for a part refused.
    #[must_use]
    pub fn new(set: Setting) -> Option<Self> {
        let mut world = World::new(Settings::default());
        let truck = Hauler::new(&mut world, 1, (ROAD, 12.0), set.speed)?;
        let truck = truck.whole(&mut world, 1, set.speed, Kelvin::from_celsius(set.warm)?)?;
        Some(Self { world, works: Works::new(ground(), Weather::default(), vec![]), truck })
    }

    /// One step of 1/240 s. True once it is at the hill's foot and has rolled out.
    pub fn step(&mut self) -> bool {
        self.truck.prepare(&mut self.world, self.works.terrain().world());
        self.world.step();
        let mut commits = Vec::new();
        self.truck.commits(&mut self.world, self.works.terrain().world(), &mut commits);
        let _ = self.works.terrain_mut().step(commits, &Weather::default(), self.world.settings().step);
        self.at().x > HILL[1] + 60.0
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The ground, to draw.
    #[must_use]
    pub fn ground(&self) -> &Ground {
        self.works.terrain().world()
    }

    /// Where the truck is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.truck.front()).map_or(DVec3::ZERO, |p| p.position)
    }

    /// How fast it goes, m/s.
    #[must_use]
    pub fn going(&self) -> f64 {
        self.world.velocity(self.truck.front()).map_or(0.0, |(v, _)| v.length())
    }

    /// What its driver does.
    #[must_use]
    pub fn hands(&self) -> Hands {
        self.truck.machinery().map(|p| p.hands()).unwrap_or_default()
    }

    /// Has him do something else.
    pub fn take(&mut self, hands: Hands) {
        if let Some(p) = self.truck.plant() {
            p.take(hands);
        }
    }

    /// What its panel shows.
    #[must_use]
    pub fn panel(&self) -> Panel {
        self.truck.machinery().map(|p| p.read(&self.world)).unwrap_or_default()
    }

    /// Its bodies.
    #[must_use]
    pub fn parts(&self) -> Option<Parts> {
        self.truck.parts(&self.world)
    }
}
