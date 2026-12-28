//! AW5, twenty aircraft and their wakes (`air-water.md` §5.1): [`super::aircraft`]'s light singles by a ridge in a
//! 12 m/s wind across it, a fifth each flying a circuit, leading straight and level with 30 s of wake behind them,
//! trailing 20 s behind a leader with the leader's starboard vortex under their centreline, landing into the wind off a 3° approach
//! and braking to a stop, and (in turn) soaring the ridge's lift or cruising in an icing cloud; all stepped at
//! 240 Hz, the air's loads before the physics.

use std::time::Instant;

use kn_atmo::isa::SurfaceWeather;
use kn_atmo::wake::{Over, VortexSegment, effective_span, initial_circulation, sink_speed, tips};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Seconds};
use rayon::prelude::*;

use super::aircraft::{Aircraft, shedding};
use super::airframe::{FUSELAGE, Parts, WING};
use super::boat::GRAVITY;
use super::crew::{Count, Crew, Scene, Step};
use super::fleet::PER_FRAME;
use super::pilot::{Course, Pilot, Sortie};
use super::ridge::{self, Ridge};
use super::rounds::Rounds;
use super::scene::FleetSplit;
use super::seen::Seen;
use crate::hash::Hasher;
use crate::save::part;

/// The aircraft's whole mass, kg: airframe, five surfaces and the propeller.
const MASS: f64 = FUSELAGE.1 + 50.0 + 25.0;
/// How far around an aircraft other wakes are read, m.
const REACH: f64 = 60.0;
/// How long a leader's wake already reaches behind it, s, and how far behind it its trailer flies, s.
const WAKE: (f64, f64) = (30.0, 20.0);
/// How many 240 Hz steps apart a wake's segments are shed: [`kn_atmo::wake::SHED`]'s quarter second.
const SHED_STEPS: u64 = 60;
/// Each group of five's spacing across the wind, m.
const SPACING: f64 = 400.0;

/// Aircraft in a shared world by a ridge, each reading the others' wakes.
pub struct Airfield {
    craft: Vec<Aircraft>,
    ridge: Ridge,
    near: Vec<Vec<VortexSegment>>,
    /// How often each is loaded.
    rounds: Rounds,
}

/// AW5 at `scale`: 20 × `scale` aircraft in a 12 m/s wind across the ridge.
#[must_use]
pub fn aw5(scale: u32) -> Scene {
    let mut scene = Scene::new(None);
    let field = Airfield::add(scene.world_mut(), 20 * scale.max(1), DVec3::ZERO, DVec3::X * ridge::WIND);
    scene.add(Box::new(field));
    scene
}

/// The standard air's density at `height` m.
fn density(height: f64) -> KilogramsPerCubicMeter {
    kn_atmo::isa::standard(Meters::new(height), SurfaceWeather::STANDARD).density
}

/// A level pose at `at` heading along `along` (level, unit), nose up by `pitch`.
fn level(at: DVec3, along: DVec3, pitch: f64) -> Pose {
    let heading = kn_math::det::atan2(along.z, along.x);
    Pose::new(at, DQuat::from_rotation_y(-heading) * DQuat::from_rotation_z(pitch))
}

/// Aircraft `i`'s sortie and where it starts by `ridge`, given where its leader (aircraft `i − 1`) started.
fn sortie(i: u32, leader: DVec3, ridge: &Ridge) -> (Sortie, DVec3, DVec3) {
    let group = f64::from(i / 5);
    let o = ridge.origin;
    let z = o.z + SPACING * group;
    let east = DVec3::X;
    let course = |at: DVec3, along: DVec3| Course { at, along };
    match i % 5 {
        0 => {
            let centre = DVec3::new(o.x - 800.0, 0.0, z);
            let height = o.y + 300.0 + 20.0 * group;
            (Sortie::Circuit { centre, radius: 900.0, height }, DVec3::new(o.x - 800.0, height, z - 900.0), east)
        }
        1 => {
            let at = DVec3::new(o.x - 1_000.0, o.y + 250.0, z + 120.0);
            (Sortie::Lead { course: course(at, east), height: at.y }, at, east)
        }
        2 => {
            let weight = Newtons::new(MASS * GRAVITY);
            let span = Meters::new(WING.0);
            let gamma = initial_circulation(weight, density(leader.y), MetersPerSecond::new(55.0), span);
            let below = sink_speed(gamma, span).value() * WAKE.1;
            let aside = effective_span(span).value() / 2.0;
            let at = leader + DVec3::new(-55.0 * WAKE.1, -below, aside);
            (Sortie::Trail { course: course(at, east), height: at.y }, at, east)
        }
        3 => {
            let (start, x) = (20.0, o.x + 200.0);
            let at = DVec3::new(x, ridge.ground(x) + start, z + 200.0);
            (Sortie::Landing { course: course(at, -east), start }, at, -east)
        }
        _ if (i / 5).is_multiple_of(2) => {
            let x = o.x + ridge::RIDGE.0 - 450.0;
            let at = DVec3::new(x, ridge.ground(x) + 70.0, z - 600.0);
            (Sortie::Ridge { course: course(at, DVec3::Z), height: at.y }, at, DVec3::Z)
        }
        _ => {
            let at = DVec3::new(o.x - 600.0, o.y + 900.0, z + 300.0);
            (Sortie::Icing { course: course(at, east), height: at.y }, at, east)
        }
    }
}

impl Airfield {
    /// `count` aircraft by a ridge laid from `origin`, in `wind` (level) far upwind of it.
    #[must_use]
    pub fn add(world: &mut World, count: u32, origin: DVec3, wind: DVec3) -> Self {
        let ridge = Ridge { origin, wind };
        let mut leader = DVec3::ZERO;
        let craft: Vec<_> = (0..count).filter_map(|i| Self::put(world, i, &mut leader, &ridge)).collect();
        let rounds = Rounds::new(craft.len());
        Self { craft, ridge, near: Vec::new(), rounds }
    }

    /// Aircraft `i` in the air on its sortie; `leader` is where its leader started, and set by one that leads.
    fn put(world: &mut World, i: u32, leader: &mut DVec3, ridge: &Ridge) -> Option<Aircraft> {
        let (sortie, at, along) = sortie(i, *leader, ridge);
        let leads = matches!(sortie, Sortie::Lead { .. });
        if leads {
            *leader = at;
        }
        let pilot = Pilot::new(sortie);
        let pose = level(at, along, 0.03);
        let air = ridge.wind(at);
        let ground_velocity = along * pilot.speed() + air;
        let parts = Parts::add(world, pose, ground_velocity, i + 1)?;
        let mut aircraft = Aircraft::new(world, parts, pilot);
        if leads {
            let wing = pose.transform_point(WING.3);
            let from = shedding(MASS * GRAVITY, pilot.speed(), (at, density(at.y)), ridge);
            let ends = tips(wing, pose.rotation * DVec3::Z, Meters::new(WING.0));
            let over = Over { ground: &|at| ridge.ground(at.x), wind: &|at| ridge.wind(at) };
            aircraft.wake.seed((Seconds::new(0.0), Seconds::new(WAKE.0)), (ends, ground_velocity), &from, &over);
        }
        Some(aircraft)
    }

    /// The aircraft.
    #[must_use]
    pub fn aircraft(&self) -> &[Aircraft] {
        &self.craft
    }
}

impl Crew for Airfield {
    fn load(&mut self, world: &mut World, step: &Step<'_>) -> FleetSplit {
        let started = Instant::now();
        let dt = world.settings().step.value();
        let now = f64::from(u32::try_from(step.number).unwrap_or(u32::MAX)) * dt;
        if step.number.is_multiple_of(u64::from(PER_FRAME)) {
            self.rounds.look(step.eye, self.craft.iter().map(|a| world.pose(a.body()).map(|p| p.position)));
        }
        let (craft, before): (&[Aircraft], &World) = (&self.craft, world);
        // The others' wakes near each as the step finds them, then each one's loads, side by side.
        self.near.resize(craft.len(), Vec::new());
        let rounds = &self.rounds;
        self.near.par_iter_mut().enumerate().filter(|(k, _)| rounds.due(*k, step.number)).for_each(|(k, near)| {
            near.clear();
            let Some(pose) = craft.get(k).and_then(|a| before.pose(a.body())) else { return };
            for (_, other) in craft.iter().enumerate().filter(|&(j, _)| j != k) {
                other.wake.near(pose.position, Meters::new(REACH), Seconds::new(now), near);
            }
        });
        let ridge = &self.ridge;
        let whole: Vec<[bool; 2]> = self.craft.iter().map(Aircraft::broken).collect();
        let craft = self.craft.par_iter_mut().zip(&self.near);
        self.rounds.side_by_side(world, craft, step.number, |notes, (aircraft, near), steps| {
            // One loaded for several steps sheds in those that the time to shed is one of.
            let shed = (0..u64::from(steps)).any(|s| (step.number + s).is_multiple_of(SHED_STEPS));
            aircraft.load(notes, (now, ridge), near, shed);
        });
        for (aircraft, whole) in self.craft.iter_mut().zip(whole) {
            aircraft.breaks(world, ridge, whole);
        }
        FleetSplit { water: started.elapsed().as_secs_f64() * 1e3, ..FleetSplit::default() }
    }

    fn aboard(&self) -> Option<BodyId> {
        self.craft.first().map(Aircraft::body)
    }

    fn show(&self, world: &World, out: &mut Seen) {
        self.craft.iter().for_each(|a| a.show(world, out));
    }

    fn hash(&self, _: &World, h: &mut Hasher) {
        for craft in &self.craft {
            h.f64(craft.governor.pitch().value());
            h.f64(craft.trim);
            h.u64(u64::try_from(craft.wake.len()).unwrap_or(u64::MAX));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(&self.craft, &self.rounds), "the aircraft")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (craft, rounds): (Vec<Aircraft>, Rounds) = part::read(bytes, "the aircraft")?;
        part::same("the aircraft", craft.len(), self.craft.len())?;
        (self.craft, self.rounds) = (craft, rounds);
        Ok(())
    }

    fn count(&self, world: &World, out: &mut Count) {
        for craft in &self.craft {
            let (Some(pose), Some((v, _))) = (world.pose(craft.body()), world.velocity(craft.body())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            out.craft += 1.0;
            if pose.position.y < self.ridge.ground(pose.position.x) {
                out.awash += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests;
