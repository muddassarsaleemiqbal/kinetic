//! A boat that takes the ground as the tide leaves her (`air-water-hydro.md` §9, beaching): an 8 t workboat, bows in on a
//! beach of wet sand, one body between two couplings. The water floats what it reaches of her hull
//! ([`kn_couple_air_water::HullBody`]) and the sand bears her keel and the edges of her bottom as it bears a machine's belly
//! ([`kn_couple_terrain::Shoe::pan`]): she presses her keel in, lies over on one side of her bottom when the water is too low to hold her
//! up, leaves the mark of it, and floats off as the tide comes back. The tide lies over the sand once a second
//! ([`kn_couple_terrain::soak`]), so what she lies on is as soft as water has made it.
//!
//! `act` turns the tide.

use kn_couple_air_water::Swell;
use kn_couple_terrain::{Shoe, soak};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroCell, MacroMap, MacroTile, PatchKey, Strata};
use kn_units::{Meters, MetersPerSecond, Radians, Seconds};
use kn_water_surface::{Bed, SeaState, Tide, Water};

use super::boat::{Boat, Class, GRAVITY};
use super::crew::{Scene, Sea};
use super::fleet::{PER_FRAME, STEPS};

/// The beach rises a metre in twenty toward the land, +x, the mean tide's waterline at x 0.
const SLOPE: f64 = 0.05;
/// How much sand there is, m, and the patches made of it, 4 m square, along x and along z: what she can come to lie on.
const SAND: i64 = 3;
const MADE: [[i64; 2]; 2] = [[-6, -2], [-1, 0]];
/// Ticks of soil a metre.
const PER_METER: i64 = 25_000;
/// Where she lies along the beach, m, and the tide's highest and lowest there, m.
const BERTH: f64 = -14.0;
const TIDE: [f64; 2] = [0.3, -1.2];
/// How fast the tide runs, m/s: far faster than any, to be watched.
const RUNS: f64 = 0.04;
/// The strips her bottom bears on: how many along her flat keel, from where to where on her, m, her keel under her middle, m, her deadrise's
/// slope, and how far off her keel each lies and how broad it is, m. Upright she stands on her keel and what of her bottom lies next to it,
/// which cannot hold her up; lying over she has her keel and the flat of one side by the chine.
const STRIPS: u32 = 3;
const FLAT: [f64; 2] = [-4.2, 2.3];
const KEEL: f64 = -0.9;
const RISES: f64 = 0.267_949;
const ACROSS: [[f64; 2]; 2] = [[0.0, 0.3], [1.2, 0.6]];
/// Her crew of two, kg, at the starboard rail, m from her middle: no boat lies dead upright, and on a calm day this is what tips her.
const CREW: (f64, DVec3) = (160.0, DVec3::new(-1.0, 0.9, 1.2));

/// The beach, the tide and the boat.
pub struct Aground {
    scene: Scene,
    terrain: Terrain,
    boat: Option<Boat>,
    bears: Vec<Shoe>,
    /// The tide's height now and where it goes, m.
    tide: [f64; 2],
}

/// How she lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lying {
    /// The tide's height, m.
    pub tide: f64,
    /// The still water's depth over the sand under her middle, m.
    pub depth: f64,
    /// The share of her weight the sand bears.
    pub bears: f64,
    /// How far she heels, rad, and how far her bows are up, rad.
    pub heel: f64,
    /// See [`Self::heel`].
    pub trim: f64,
}

impl Default for Aground {
    fn default() -> Self {
        Self::new(6.0)
    }
}

impl Aground {
    /// The tide high, and the boat afloat over the beach with a `wind` of so many m/s blowing in; a flat calm for none.
    #[must_use]
    pub fn new(wind: f64) -> Self {
        let sea = SeaState {
            wind: MetersPerSecond::new(wind),
            fetch: Meters::new(3_000.0),
            peakedness: 3.3,
            spreading: 8.0,
            heading: Radians::new(0.0),
        };
        let mut scene = Scene::new((wind > 0.0).then(|| Sea::of(&sea)));
        let mut terrain = Terrain::new(beach());
        let [[west, east], [south, north]] = MADE;
        for x in west..=east {
            (south..=north).for_each(|z| terrain.make(PatchKey::at(x, z)));
        }
        let world = scene.world_mut();
        let at = DVec3::new(BERTH, TIDE[0], 0.0);
        let boat = Boat::launch(world, Class::Workboat, at, 0.0, false).ok().map(|mut boat| {
            boat.drives.clear();
            boat
        });
        let bears = boat.as_ref().map(|b| strips(world, b.body())).unwrap_or_default();
        Self { scene, terrain, boat, bears, tide: [TIDE[0]; 2] }
    }

    /// Turns the tide.
    pub fn act(&mut self) {
        let [high, low] = TIDE;
        self.tide[1] = if self.tide[1] > low { low } else { high };
    }

    /// The beach's height at `x` as it was made, m.
    #[must_use]
    pub fn slope(x: f64) -> f64 {
        SLOPE * x
    }

    /// The water's height at `(x, z)`, m, to draw: under the sand where the beach is dry.
    #[must_use]
    pub fn surface(&self, x: f64, z: f64) -> f64 {
        let depth = self.tide[0] - Self::slope(x);
        if depth > 0.0 { self.tide[0] + wave(self.scene.sea(), (x, z), depth) } else { Self::slope(x) - 1.0 }
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            self.step();
        }
    }

    /// One step: the tide over the sand, the water and the sand on her, and what she leaves in the sand.
    fn step(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        let [now, to] = self.tide;
        let run = RUNS * dt.value();
        self.tide[0] = now + det::clamp(to - now, -run, run);
        let water = Water {
            sea_level: Meters::new(self.tide[0]),
            tide: Tide::default(),
            ocean: self.scene.sea().map(|s| &s.frame),
            current: DVec3::ZERO,
            coast: None,
            inlets: &[],
            lakes: &[],
            rivers: &[],
        };
        let _ = soak(&mut self.terrain, &water, self.scene.now());
        let (tide, Scene { world, sea, .. }) = (self.tide[0], &mut self.scene);
        let Some(boat) = &mut self.boat else { return };
        let depth = world.pose(boat.body()).map_or(0.0, |p| tide - Self::slope(p.position.x));
        let over = |p: DVec3| Meters::new(tide + wave(sea.as_ref(), (p.x, p.z), depth));
        let swell = sea.as_ref().filter(|_| depth > 0.0).map_or(Swell::CALM, |sea| {
            Swell::under(&boat.hull, world, sea.wavenumber(), |p| {
                let here = sea.frame.over(p.x, p.z, bed(depth));
                (here.lift, here.velocity)
            })
        });
        let _ = boat.load(world, &over, swell, dt);
        let (weighs, stands) = CREW;
        if let Some(at) = world.pose(boat.body()).map(|p| p.transform_point(stands)) {
            world.apply_force(boat.body(), DVec3::NEG_Y * (weighs * GRAVITY), at);
        }
        for strip in &mut self.bears {
            let _ = strip.prepare(world, self.terrain.world());
        }
        let _ = self.scene.step();
        let (world, ground) = (self.scene.world(), self.terrain.world());
        let left = self.bears.iter_mut().flat_map(|s| s.commits(world, ground)).collect();
        let _ = self.terrain.step(left, &Weather::default(), dt);
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// The sand's height at `(x, z)` as she has left it, m.
    #[must_use]
    pub fn sand(&self, x: f64, z: f64) -> f64 {
        self.terrain.world().surface(CellPos::under(Meters::new(x), Meters::new(z)))
    }

    /// Her hull's shell where she is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boat.as_ref().map(|b| b.faces(self.world())).unwrap_or_default()
    }

    /// Where the middle of her flat keel is.
    #[cfg(test)]
    fn keel(&self) -> DVec3 {
        let pose = self.boat.as_ref().and_then(|b| self.world().pose(b.body()));
        pose.map_or(DVec3::ZERO, |p| p.transform_point(DVec3::new(0.5 * (FLAT[0] + FLAT[1]), KEEL, 0.0)))
    }

    /// How she lies.
    #[must_use]
    pub fn lying(&self) -> Option<Lying> {
        let pose = self.world().pose(self.boat.as_ref()?.body())?;
        let (ahead, abeam) = (pose.rotation * DVec3::X, pose.rotation * DVec3::Z);
        let borne: f64 = self.bears.iter().filter_map(|s| s.force(self.world())).map(|f| f.value()).sum();
        Some(Lying {
            tide: self.tide[0],
            depth: self.tide[0] - Self::slope(pose.position.x),
            bears: borne / (Class::Workboat.mass() * GRAVITY),
            heel: det::atan2(-abeam.y, det::hypot(abeam.x, abeam.z)),
            trim: det::atan2(ahead.y, det::hypot(ahead.x, ahead.z)),
        })
    }
}

/// How far the sea stands over its still level at `(x, z)` where that is `depth` deep, m.
fn wave(sea: Option<&Sea>, (x, z): (f64, f64), depth: f64) -> f64 {
    sea.filter(|_| depth > 0.0).map_or(0.0, |sea| sea.frame.over(x, z, bed(depth)).height)
}

/// The bed of her beach where the still water is `depth` deep.
const fn bed(depth: f64) -> Bed {
    Bed { depth: Meters::new(depth), rises: [SLOPE, 0.0] }
}

/// The strips of her bottom that take the ground, from her keel out to both chines.
fn strips(world: &mut World, body: BodyId) -> Vec<Shoe> {
    let long = (FLAT[1] - FLAT[0]) / f64::from(STRIPS);
    let lines = ACROSS.into_iter().flat_map(|[off, broad]| {
        let both = if off > 0.0 { vec![-off, off] } else { vec![off] };
        both.into_iter().map(move |z| (z, broad))
    });
    let places = lines.flat_map(|(z, broad)| {
        (0..STRIPS).map(move |i| (DVec3::new(FLAT[0] + long * (f64::from(i) + 0.5), KEEL + RISES * z.abs(), z), broad))
    });
    let laid = (1_u32..).zip(places);
    laid.filter_map(|(id, (at, broad))| Shoe::pan(world, (body, id), at, [long, broad].map(Meters::new)).ok()).collect()
}

/// The beach: sand, rising all the way.
fn beach() -> MacroMap {
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, SAND * PER_METER)]));
    for tx in -1i64..=0 {
        for tz in -1i64..=0 {
            let mut tile = MacroTile::filled(MacroCell::default());
            for (i, j) in (0i64..128).flat_map(|i| (0i64..128).map(move |j| (i, j))) {
                // The nodes stand 2 m apart, a tenth of a metre of rise.
                if let (Some(c), Ok(e)) = (tile.cell_mut(i, j), i32::try_from((tx * 128 + i) * 100)) {
                    c.elevation_mm = e;
                }
            }
            map.set_tile(tx, tz, tile);
        }
    }
    map
}

#[cfg(test)]
mod tests {
    use super::{Aground, Class, Lying};

    /// Runs `boat` for `seconds`, and what `done` first finds true, if it does.
    fn until(boat: &mut Aground, seconds: u32, done: impl Fn(&Lying) -> bool) -> Option<Lying> {
        (0..60 * seconds).find_map(|_| {
            boat.frame();
            boat.lying().filter(&done)
        })
    }

    /// On a calm day she takes the ground as the water under her comes down to her draught, lies over with a side of her bottom on the
    /// sand, her deadrise's 15 degrees of heel less what her keel has sunk by, all her weight on it, and floats off upright in as much water
    /// as she grounded in, but for the bed she has pressed herself.
    #[test]
    fn she_takes_the_ground_and_floats_off_again() {
        let mut boat = Aground::new(0.0);
        let _ = until(&mut boat, 5, |_| false);
        let draught = 0.9 - Class::Workboat.rides();
        assert!(boat.lying().is_some_and(|l| l.bears == 0.0 && l.heel.abs() < 0.03), "{:?}", boat.lying());
        boat.act();
        let takes = until(&mut boat, 60, |l| l.bears > 0.02).unwrap();
        println!("draught {draught}\ntakes {takes:?}");
        // The sand rises ahead of her and her bows are down: the forward third of her keel takes it first, its middle 1.2 m ahead of hers.
        assert!((takes.depth - draught - (0.05 - takes.trim) * 1.2).abs() < 0.02, "{takes:?}");
        let _ = until(&mut boat, 45, |_| false);
        let dry = boat.lying().unwrap();
        let sunk = Aground::slope(boat.keel().x) - boat.keel().y;
        println!("dry {dry:?}, sunk {sunk}");
        let heel = dry.heel.to_degrees();
        assert!((dry.bears - 1.0).abs() < 0.03 && heel > 10.0 && heel < 15.0, "{dry:?}");
        assert!((dry.trim - 0.05).abs() < 0.03, "{dry:?}");
        boat.act();
        // Clear of it for a second: rocking as she lifts, she is off it for a moment before.
        let clear = core::cell::Cell::new(0);
        let off = until(&mut boat, 60, |l| {
            clear.set(if l.bears == 0.0 { clear.get() + 1 } else { 0 });
            clear.get() == 60
        });
        let off = off.unwrap();
        println!("off {off:?}");
        // Out of the bed she pressed herself.
        assert!((0.02..0.08).contains(&sunk) && (off.depth - (takes.depth - sunk)).abs() < 0.07, "{off:?}");
        // Rolling still from being let go.
        let _ = until(&mut boat, 8, |_| false);
        assert!(boat.lying().is_some_and(|l| l.bears == 0.0 && l.heel.abs() < 0.1), "{:?}", boat.lying());
    }
}
