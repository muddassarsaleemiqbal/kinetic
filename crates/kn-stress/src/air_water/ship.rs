//! AW2, the 100,000-part ship (`air-water.md` §5.1): [`super::vessel`]'s ship, one a scale, in AW1's Force 8 storm
//! and its 20 m/s wind, stepped at 240 Hz in the order of §6.5 (each 60 Hz frame the ocean's bands; each step every
//! ship's water, screws, wind and flooding, then the physics). Two seconds in, the bow is holed; at three, the
//! superstructure breaks away and the parts are split into rigid groups again, timed apart as the edit it is.

use std::time::Instant;

use kn_couple_air_water::Swell;
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_units::{Meters, Seconds};
use kn_water_surface::{Ocean, OceanFrame};

use super::boat::GRAVITY;
use super::fleet::{PER_FRAME, SEED, STEPS, storm};
use super::scene::{AirWaterScene, FleetSplit, Tally};
use super::vessel::{SIZE, Ship};
use crate::hash::Hasher;

/// The ships' spacing across the sea, m.
const SPACING: f64 = 400.0;
/// When the bow is holed, and when the superstructure breaks away, in 240 Hz steps: at 2 s and 3 s.
const EVENTS: [u64; 2] = [480, 720];

/// AW2 at a scale: that many ships.
pub struct Ships {
    world: World,
    ships: Vec<Ship>,
    ocean: Ocean,
    frame: OceanFrame,
    wavenumber: f64,
    wind: DVec3,
    steps: u64,
}

impl Ships {
    /// AW2 at `scale`: `scale` ships abreast, heading along x.
    #[must_use]
    pub fn aw2(scale: u32) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let ships = (0..scale.max(1))
            .filter_map(|i| Ship::launch(&mut world, DVec3::new(0.0, 0.0, SPACING * f64::from(i)), 0.0).ok())
            .collect();
        let sea = storm();
        let ocean = Ocean::new(SEED, &sea, None);
        let frame = ocean.frame(Seconds::new(0.0));
        let peak = sea.peak().value();
        let (heading, speed) = (sea.heading.value(), sea.wind.value());
        let wind = DVec3::new(kn_math::det::cos(heading), 0.0, kn_math::det::sin(heading)) * speed;
        Self { world, ships, ocean, frame, wavenumber: peak * peak / GRAVITY, wind, steps: 0 }
    }

    /// The simulation's time.
    #[must_use]
    pub fn now(&self) -> Seconds {
        Seconds::new(f64::from(u32::try_from(self.steps).unwrap_or(u32::MAX)) / f64::from(STEPS))
    }

    /// The ships.
    #[must_use]
    pub fn ships(&self) -> &[Ship] {
        &self.ships
    }

    /// The world the ships move in.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> FleetSplit {
        let mut split = FleetSplit::default();
        if Some(&self.steps) == EVENTS.first() {
            self.ships.iter_mut().for_each(Ship::hole);
        }
        if Some(&self.steps) == EVENTS.get(1) {
            for ship in &mut self.ships {
                split.edit += ship.break_off(&mut self.world);
            }
        }
        let started = Instant::now();
        if self.steps.is_multiple_of(u64::from(PER_FRAME)) {
            self.frame = self.ocean.frame(self.now());
        }
        let dt = self.world.settings().step;
        let (frame, k, wind) = (&self.frame, self.wavenumber, self.wind);
        let surface = |p: DVec3| Meters::new(frame.surface(p.x, p.z).height);
        for ship in &mut self.ships {
            let centre = self.world.pose(ship.body()).map_or(DVec3::ZERO, |p| p.position);
            let swell = Swell { lift: frame.surface(centre.x, centre.z).lift, wavenumber: k };
            ship.load(&mut self.world, &surface, (swell, wind), dt);
        }
        split.water = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        self.world.step();
        self.steps += 1;
        split.physics = started.elapsed().as_secs_f64() * 1e3;
        split
    }
}

impl AirWaterScene for Ships {
    fn frame(&mut self) -> FleetSplit {
        let mut sum = FleetSplit::default();
        for _ in 0..PER_FRAME {
            sum.add(self.step());
        }
        sum
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        for ship in &self.ships {
            h.f64(ship.flooded());
            h.u64(u64::try_from(ship.groups()).unwrap_or(u64::MAX));
        }
        h.finish()
    }

    fn tally(&self) -> Tally {
        let mut out = Tally::default();
        for ship in &self.ships {
            let (Some(pose), Some((v, _))) = (self.world.pose(ship.body()), self.world.velocity(ship.body())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            out.flooded += ship.flooded();
            if pose.position.y + 0.5 * SIZE.y < 0.0 {
                out.awash += 1;
            }
        }
        out.speed /= f64::from(u32::try_from(self.ships.len()).unwrap_or(u32::MAX).max(1));
        out
    }

    fn significant_height(&self) -> Meters {
        self.ocean.significant_height()
    }
}
