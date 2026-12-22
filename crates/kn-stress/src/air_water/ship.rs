//! AW2, the 100,000-part ship (`air-water.md` §5.1): [`super::vessel`]'s ship, one a scale, in AW1's Force 8 storm
//! and its 20 m/s wind, stepped at 240 Hz in the order of §6.5 (each 60 Hz frame the ocean's bands; each step every
//! ship's water, screws, wind and flooding, then the physics). Two seconds in, the bow is holed; at three, the
//! superstructure breaks away and the parts are split into rigid groups again, timed apart as the edit it is.

use std::time::Instant;

use kn_couple_air_water::Swell;
use kn_math::DVec3;
use kn_physics::World;
use kn_units::Meters;

use super::crew::{Count, Crew, Scene, Sea, Step};
use super::scene::FleetSplit;
use super::seen::Seen;
use super::vessel::{Plant, SIZE, Ship};
use crate::hash::Hasher;
use crate::save::part;

/// The ships' spacing across the sea, m.
const SPACING: f64 = 400.0;
/// When the bow is holed, and when the superstructure breaks away, in 240 Hz steps: at 2 s and 3 s.
const EVENTS: [u64; 2] = [480, 720];

/// Ships in a shared world, holed and broken on cue.
pub struct Ships {
    ships: Vec<Ship>,
    plants: Vec<Plant>,
}

/// AW2 at `scale`: `scale` ships abreast in the storm.
#[must_use]
pub fn aw2(scale: u32) -> Scene {
    let mut scene = Scene::new(Some(Sea::storm()));
    let ships = Ships::launch(scene.world_mut(), scale.max(1), DVec3::ZERO);
    scene.add(Box::new(ships));
    scene
}

impl Ships {
    /// `count` ships abreast from `origin`, heading along x.
    #[must_use]
    pub fn launch(world: &mut World, count: u32, origin: DVec3) -> Self {
        let ships: Vec<Ship> = (0..count)
            .filter_map(|i| Ship::launch(world, origin + DVec3::new(0.0, 0.0, SPACING * f64::from(i)), 0.0).ok())
            .collect();
        let plants = ships.iter().filter_map(Ship::plant).collect();
        Self { ships, plants }
    }

    /// The ships.
    #[must_use]
    pub fn ships(&self) -> &[Ship] {
        &self.ships
    }

    /// Their power plants.
    #[must_use]
    pub fn plants(&self) -> &[Plant] {
        &self.plants
    }
}

impl Crew for Ships {
    fn load(&mut self, world: &mut World, step: &Step<'_>) -> FleetSplit {
        let mut split = FleetSplit::default();
        let Some(sea) = step.sea else { return split };
        if Some(&step.number) == EVENTS.first() {
            self.ships.iter_mut().for_each(Ship::hole);
        }
        if Some(&step.number) == EVENTS.get(1) {
            for ship in &mut self.ships {
                split.edit += ship.break_off(world);
            }
        }
        let started = Instant::now();
        let dt = world.settings().step;
        let (frame, k, wind) = (sea.frame(), sea.wavenumber(), sea.wind());
        let surface = |p: DVec3| Meters::new(frame.surface(p.x, p.z).height);
        for (ship, plant) in self.ships.iter_mut().zip(&mut self.plants) {
            let centre = world.pose(ship.body()).map_or(DVec3::ZERO, |p| p.position);
            let here = frame.surface(centre.x, centre.z);
            let swell = Swell::under(ship.hull(), world, k, |p| {
                let here = frame.surface(p.x, p.z);
                (here.lift, here.velocity)
            });
            ship.work(world, plant, Meters::new(here.height));
            ship.load(world, &surface, (swell, wind), dt);
        }
        split.water = started.elapsed().as_secs_f64() * 1e3;
        split
    }

    fn show(&self, world: &World, out: &mut Seen) {
        self.ships.iter().for_each(|s| s.show(world, out));
    }

    fn hash(&self, _: &World, h: &mut Hasher) {
        for ship in &self.ships {
            h.f64(ship.flooded());
            h.u64(u64::try_from(ship.groups()).unwrap_or(u64::MAX));
            h.f64(ship.rudders.angle());
        }
        for plant in &self.plants {
            h.f64(plant.bus().hertz);
            h.f64(plant.pumped());
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let plants = self.plants.iter().map(Plant::save).collect::<Result<Vec<_>, _>>()?;
        part::write(&(&self.ships, plants), "the ships")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (ships, plants): (Vec<Ship>, Vec<Vec<u8>>) = part::read(bytes, "the ships")?;
        part::same("the ships", ships.len(), self.ships.len())?;
        part::same("their plants", plants.len(), self.plants.len())?;
        for (plant, saved) in self.plants.iter_mut().zip(&plants) {
            plant.load(saved)?;
        }
        self.ships = ships;
        Ok(())
    }

    fn count(&self, world: &World, out: &mut Count) {
        for ship in &self.ships {
            let (Some(pose), Some((v, _))) = (world.pose(ship.body()), world.velocity(ship.body())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            out.craft += 1.0;
            out.flooded += ship.flooded();
            if pose.position.y + 0.5 * SIZE.y < 0.0 {
                out.awash += 1;
            }
        }
    }
}
