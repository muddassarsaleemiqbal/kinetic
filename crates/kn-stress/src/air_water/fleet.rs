//! AW1, a hundred boats in a storm (`air-water.md` §5.1): the boats of [`super::boat`] in a Force 8 JONSWAP sea, each
//! feeling the others' Kelvin wakes, a fifth of them breached and taking on water, stepped at 240 Hz in the order of
//! §6.5: each 60 Hz frame the ocean's two bands and the wakes each boat feels; each step every hull's water, screw,
//! resistance and flooding, then the physics.

use std::time::Instant;

use kn_couple_air_water::Swell;
use kn_hydro::Wake;
use kn_math::DVec3;
use kn_physics::{BodyId, Burden, World};
use kn_units::{Meters, MetersPerSecond, MetersPerSecondSquared, Radians, Seconds};
use kn_water_surface::SeaState;
use rayon::prelude::*;

use super::boat::{Boat, Class, Felt, GRAVITY, SEA, water};
use super::crew::{Count, Crew, Scene, Sea, Step};
use super::rounds::Rounds;
use super::scene::FleetSplit;
use super::seen::Seen;
use crate::hash::Hasher;
use crate::save::part;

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

/// A fleet of boats in a shared world, each leaving its Kelvin wake.
pub struct Fleet {
    boats: Vec<Boat>,
    wakes: Vec<Wake>,
    /// How often each is loaded.
    rounds: Rounds,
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

/// AW1 at `scale`: 100 × `scale` boats in the storm.
#[must_use]
pub fn aw1(scale: u32) -> Scene {
    let mut scene = Scene::new(Some(Sea::storm()));
    let fleet = Fleet::launch(scene.world_mut(), 100 * scale.max(1), DVec3::ZERO);
    scene.add(Box::new(fleet));
    scene
}

impl Fleet {
    /// `count` boats, three in five workboats and two in five trawlers, every fifth breached, in rows of ten heading
    /// along x from `origin`.
    #[must_use]
    pub fn launch(world: &mut World, count: u32, origin: DVec3) -> Self {
        let mut boats = Vec::new();
        for i in 0..count {
            let class = if i % 5 < 3 { Class::Workboat } else { Class::Trawler };
            let at = origin + DVec3::new(SPACING * f64::from(i / ROW), 0.0, SPACING * f64::from(i % ROW));
            if let Ok(boat) = Boat::launch(world, class, at, 0.0, i % 5 == 4) {
                boats.push(boat);
            }
        }
        let wakes = (0..boats.len()).map(|i| Wake::new(u32::try_from(i).unwrap_or(u32::MAX))).collect();
        let rounds = Rounds::new(boats.len());
        Self { boats, wakes, rounds }
    }

    /// The boats.
    #[must_use]
    pub fn boats(&self) -> &[Boat] {
        &self.boats
    }

    /// Each 60 Hz frame: the others' wakes under each boat, boat by boat in parallel (each reads only the
    /// wakes and its own pose, so the thread count changes nothing).
    fn sixty(&mut self, world: &World, now: Seconds) {
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        let wakes = &self.wakes;
        self.boats.par_iter_mut().enumerate().for_each(|(i, boat)| {
            let (Some(pose), own) = (world.pose(boat.body()), u32::try_from(i).ok()) else { return };
            let size = boat.class.size();
            boat.felt = Felt::read(&pose, (size.x, size.z), |p| {
                let sample = kn_hydro::wake::sample(wakes, p, now, gravity, own);
                (sample.height.value(), sample.velocity)
            });
        });
    }

    /// Each boat leaves its wake's node when one is due, its amplitude from its wave-making resistance and beam.
    fn emit(&mut self, world: &World, now: Seconds) {
        let density = kn_units::KilogramsPerCubicMeter::new(SEA);
        let gravity = MetersPerSecondSquared::new(GRAVITY);
        for (boat, wake) in self.boats.iter().zip(self.wakes.iter_mut()) {
            let (Some(pose), Some((v, _))) = (world.pose(boat.body()), world.velocity(boat.body())) else {
                continue;
            };
            let Some(hull) = &boat.particulars() else { continue };
            let speed = MetersPerSecond::new(DVec3::new(v.x, 0.0, v.z).length());
            let making = kn_hydro::resist::wave_making(hull, &water(), speed);
            let amplitude = kn_hydro::wake::amplitude(making, hull.beam, density, gravity);
            wake.emit(pose.position, v, amplitude, now);
        }
    }
}

impl Crew for Fleet {
    fn load(&mut self, world: &mut World, step: &Step<'_>) -> FleetSplit {
        let Some(sea) = step.sea else { return FleetSplit::default() };
        let started = Instant::now();
        if step.number.is_multiple_of(u64::from(PER_FRAME)) {
            self.sixty(world, step.now);
            let place = |b: &Boat| world.pose(b.body()).map(|p| p.position);
            self.rounds.look(step.eye, self.boats.iter().map(place));
        }
        let (frame, k) = (sea.frame(), sea.wavenumber());
        self.rounds.side_by_side(world, self.boats.par_iter_mut(), step.number, |world, boat, _| {
            let felt = boat.felt;
            let read = frame.reader();
            let surface = |p: DVec3| Meters::new(read.level(p.x, p.z) + felt.at(p));
            let mut swell = Swell::under(&boat.hull, world.world(), k, |p| {
                let here = frame.surface(p.x, p.z);
                (here.lift, here.velocity)
            });
            swell.orbit += felt.orbit;
            swell.turns += felt.turns;
            let dt = world.settings().step;
            let _ = boat.load(world, &surface, swell, dt);
        });
        self.emit(world, step.now);
        FleetSplit { water: started.elapsed().as_secs_f64() * 1e3, ..FleetSplit::default() }
    }

    fn aboard(&self) -> Option<BodyId> {
        self.boats.first().map(Boat::body)
    }

    fn show(&self, world: &World, out: &mut Seen) {
        self.boats.iter().for_each(|b| b.show(world, out));
    }

    fn hash(&self, _: &World, h: &mut Hasher) {
        for boat in &self.boats {
            h.f64(boat.flooded());
            h.f64(boat.felt.rise);
            h.f64(boat.slam);
            boat.drives.iter().for_each(|d| h.f64(d.speed()));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(&self.boats, &self.wakes, &self.rounds), "the boats")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (boats, wakes, rounds): (Vec<Boat>, Vec<Wake>, Rounds) = part::read(bytes, "the boats")?;
        part::same("the boats", boats.len(), self.boats.len())?;
        part::same("the boats' wakes", wakes.len(), self.wakes.len())?;
        (self.boats, self.wakes, self.rounds) = (boats, wakes, rounds);
        Ok(())
    }

    fn count(&self, world: &World, out: &mut Count) {
        for boat in &self.boats {
            let (Some(pose), Some((v, _))) = (world.pose(boat.body()), world.velocity(boat.body())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            out.craft += 1.0;
            out.flooded += boat.flooded();
            if pose.position.y + 0.5 * boat.class.size().y < 0.0 {
                out.awash += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests;
