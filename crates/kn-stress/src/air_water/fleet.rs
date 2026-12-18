//! AW1, a hundred boats in a storm (`air-water.md` §5.1): the boats of [`super::boat`] in a Force 8 JONSWAP sea, each
//! feeling the others' Kelvin wakes, a fifth of them breached and taking on water, stepped at 240 Hz in the order of
//! §6.5: each 60 Hz frame the ocean's two bands and the wakes each boat feels; each step every hull's water, screw,
//! resistance and flooding, then the physics.

use std::time::Instant;

use kn_couple_air_water::Swell;
use kn_hydro::Wake;
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_units::{Meters, MetersPerSecond, MetersPerSecondSquared, Radians, Seconds};
use kn_water_surface::{Ocean, OceanFrame, SeaState};
use rayon::prelude::*;

use super::boat::{Boat, Class, GRAVITY, SEA, water};
use super::scene::{AirWaterScene, FleetSplit, Tally};
use crate::hash::Hasher;

/// Steps a second.
pub const STEPS: u32 = 240;
/// Steps a 60 fps frame.
pub const PER_FRAME: u32 = 4;
/// Boats in a row of the fleet's grid.
const ROW: u32 = 10;
/// The grid's spacing, m: wide enough that no two hulls touch as they drift.
const SPACING: f64 = 80.0;
/// The seed of the sea's waves.
pub(super) const SEED: u64 = 0xA111;

/// A fleet in a sea.
pub struct Fleet {
    world: World,
    boats: Vec<Boat>,
    wakes: Vec<Wake>,
    ocean: Ocean,
    frame: OceanFrame,
    wavenumber: f64,
    steps: u64,
}

/// The Force 8 storm of §5.1: a 20 m/s wind over 185 km of fetch, which JONSWAP makes a sea of about 5.3 m
/// significant height, spread `cos²ˢ` with `s` = 10, the waves heading 0.5 rad off the fleet's course.
#[must_use]
pub fn storm() -> SeaState {
    SeaState {
        wind: MetersPerSecond::new(20.0),
        fetch: Meters::new(185_000.0),
        peakedness: 3.3,
        spreading: 10.0,
        heading: Radians::new(0.5),
    }
}

impl Fleet {
    /// AW1 at `scale`: 100 × `scale` boats, three in five workboats and two in five trawlers, every fifth breached,
    /// in rows of ten heading along x.
    #[must_use]
    pub fn aw1(scale: u32) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let count = 100 * scale.max(1);
        let mut boats = Vec::new();
        for i in 0..count {
            let class = if i % 5 < 3 { Class::Workboat } else { Class::Trawler };
            let at = DVec3::new(SPACING * f64::from(i / ROW), 0.0, SPACING * f64::from(i % ROW));
            if let Ok(boat) = Boat::launch(&mut world, class, at, 0.0, i % 5 == 4) {
                boats.push(boat);
            }
        }
        let wakes = (0..boats.len()).map(|i| Wake::new(u32::try_from(i).unwrap_or(u32::MAX))).collect();
        let sea = storm();
        let ocean = Ocean::new(SEED, &sea, None);
        let frame = ocean.frame(Seconds::new(0.0));
        let peak = sea.peak().value();
        Self { world, boats, wakes, ocean, frame, wavenumber: peak * peak / GRAVITY, steps: 0 }
    }

    /// The simulation's time.
    #[must_use]
    pub fn now(&self) -> Seconds {
        Seconds::new(f64::from(u32::try_from(self.steps).unwrap_or(u32::MAX)) / f64::from(STEPS))
    }

    /// The boats.
    #[must_use]
    pub fn boats(&self) -> &[Boat] {
        &self.boats
    }

    /// The world the boats move in.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The sea's significant wave height.
    #[must_use]
    pub fn significant_height(&self) -> Meters {
        self.ocean.significant_height()
    }

    /// The sea's surface over `(x, z)` now, the wakes left out.
    #[must_use]
    pub fn sea_at(&self, x: f64, z: f64) -> f64 {
        self.frame.surface(x, z).height
    }

    /// One 60 fps frame: four 240 Hz steps.
    pub fn frame(&mut self) -> FleetSplit {
        let mut sum = FleetSplit::default();
        for _ in 0..PER_FRAME {
            sum.add(self.step());
        }
        sum
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> FleetSplit {
        let started = Instant::now();
        let now = self.now();
        if self.steps.is_multiple_of(u64::from(PER_FRAME)) {
            self.sixty(now);
        }
        let dt = self.world.settings().step;
        let (frame, k) = (&self.frame, self.wavenumber);
        for boat in &mut self.boats {
            let rise = boat.felt.0;
            let surface = |p: DVec3| Meters::new(frame.surface(p.x, p.z).height + rise);
            let centre = self.world.pose(boat.body()).map_or(DVec3::ZERO, |p| p.position);
            let swell = Swell { lift: frame.surface(centre.x, centre.z).lift, wavenumber: k };
            let _ = boat.load(&mut self.world, &surface, swell, dt);
        }
        self.emit(now);
        let water = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        self.world.step();
        self.steps += 1;
        FleetSplit { water, physics: started.elapsed().as_secs_f64() * 1e3, edit: 0.0 }
    }

    /// Each 60 Hz frame: the ocean's bands at `now`, and the others' wakes at each boat's centre, boat by boat in
    /// parallel (each reads only the wakes and its own pose, so the thread count changes nothing).
    fn sixty(&mut self, now: Seconds) {
        self.frame = self.ocean.frame(now);
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        let (world, wakes) = (&self.world, &self.wakes);
        self.boats.par_iter_mut().enumerate().for_each(|(i, boat)| {
            let centre = world.pose(boat.body()).map_or(DVec3::ZERO, |p| p.position);
            let own = u32::try_from(i).ok();
            let sample = kn_hydro::wake::sample(wakes, centre, now, gravity, own);
            boat.felt = (sample.height.value(), sample.velocity);
        });
    }

    /// Each boat leaves its wake's node when one is due, its amplitude from its wave-making resistance and beam.
    fn emit(&mut self, now: Seconds) {
        let density = kn_units::KilogramsPerCubicMeter::new(SEA);
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        for (boat, wake) in self.boats.iter().zip(self.wakes.iter_mut()) {
            let (Some(pose), Some((v, _))) = (self.world.pose(boat.body()), self.world.velocity(boat.body())) else {
                continue;
            };
            let Some(hull) = &boat.particulars else { continue };
            let speed = MetersPerSecond::new(DVec3::new(v.x, 0.0, v.z).length());
            let making = kn_hydro::resist::wave_making(hull, &water(), speed);
            let amplitude = kn_hydro::wake::amplitude(making, hull.beam, density, gravity);
            wake.emit(pose.position, v, amplitude, now);
        }
    }

    /// The scene's state hash: the world's, and each boat's flooded water.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        for boat in &self.boats {
            h.f64(boat.flooded());
            h.f64(boat.felt.0);
        }
        h.finish()
    }
}

impl AirWaterScene for Fleet {
    fn frame(&mut self) -> FleetSplit {
        Self::frame(self)
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn tally(&self) -> Tally {
        let mut out = Tally::default();
        let mut speeds = 0.0;
        for boat in &self.boats {
            let (Some(pose), Some((v, _))) = (self.world.pose(boat.body()), self.world.velocity(boat.body())) else {
                continue;
            };
            speeds += v.dot(pose.rotation * DVec3::X);
            out.flooded += boat.flooded();
            if pose.position.y + 0.5 * boat.class.size().y < 0.0 {
                out.awash += 1;
            }
        }
        out.speed = speeds / f64::from(u32::try_from(self.boats.len()).unwrap_or(u32::MAX).max(1));
        out
    }

    fn significant_height(&self) -> Meters {
        Self::significant_height(self)
    }
}
