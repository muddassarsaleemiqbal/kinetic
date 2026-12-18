//! AW5, twenty aircraft and their wakes (`air-water.md` §5.1): [`super::aircraft`]'s light singles by a ridge in a
//! 12 m/s wind across it, a fifth each flying a circuit, leading straight and level with 30 s of wake behind them,
//! trailing 20 s behind a leader with the leader's starboard vortex under their centreline, landing on a 3° approach
//! to float in ground effect, and (in turn) soaring the ridge's lift or cruising in an icing cloud; all stepped at
//! 240 Hz, the air's loads before the physics.

use std::time::Instant;

use kn_atmo::wake::{VortexSegment, effective_span, initial_circulation, sink_speed};
use kn_math::{DQuat, DVec3};
use kn_physics::{Pose, Settings, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons};

use super::aircraft::{Aircraft, shedding};
use super::airframe::{FUSELAGE, Parts, WING};
use super::boat::GRAVITY;
use super::fleet::PER_FRAME;
use super::pilot::{Course, Pilot, Sortie};
use super::ridge;
use super::scene::{AirWaterScene, FleetSplit, Tally};
use super::wake::tips;
use crate::hash::Hasher;

/// The aircraft's whole mass, kg: airframe, five surfaces and the propeller.
const MASS: f64 = FUSELAGE.1 + 50.0 + 25.0;
/// How far around an aircraft other wakes are read, m.
const REACH: f64 = 60.0;
/// How long a leader's wake already reaches behind it, s, and how far behind it its trailer flies, s.
const WAKE: (f64, f64) = (30.0, 20.0);
/// How many 240 Hz steps apart a wake's segments are shed: [`super::wake::SHED`]'s quarter second.
const SHED_STEPS: u64 = 60;
/// Each group of five's spacing across the wind, m.
const SPACING: f64 = 400.0;

/// AW5 at a scale: twenty aircraft a scale.
pub struct Airfield {
    world: World,
    craft: Vec<Aircraft>,
    steps: u64,
    near: Vec<VortexSegment>,
}

/// A level pose at `at` heading along `along` (level, unit), nose up by `pitch`.
fn level(at: DVec3, along: DVec3, pitch: f64) -> Pose {
    let heading = kn_math::det::atan2(along.z, along.x);
    Pose::new(at, DQuat::from_rotation_y(-heading) * DQuat::from_rotation_z(pitch))
}

/// Aircraft `i`'s sortie and where it starts, given where its leader (aircraft `i − 1`) started.
fn sortie(i: u32, leader: DVec3) -> (Sortie, DVec3, DVec3) {
    let group = f64::from(i / 5);
    let z = SPACING * group;
    let east = DVec3::X;
    let course = |at: DVec3, along: DVec3| Course { at, along };
    match i % 5 {
        0 => {
            let centre = DVec3::new(-800.0, 0.0, z);
            let height = 300.0 + 20.0 * group;
            (Sortie::Circuit { centre, radius: 900.0, height }, DVec3::new(-800.0, height, z - 900.0), east)
        }
        1 => {
            let at = DVec3::new(-1_000.0, 250.0, z + 120.0);
            (Sortie::Lead { course: course(at, east), height: at.y }, at, east)
        }
        2 => {
            let weight = Newtons::new(MASS * GRAVITY);
            let span = Meters::new(WING.0);
            let gamma =
                initial_circulation(weight, KilogramsPerCubicMeter::new(1.225), MetersPerSecond::new(55.0), span);
            let below = sink_speed(gamma, span).value() * WAKE.1;
            let aside = effective_span(span).value() / 2.0;
            let at = leader + DVec3::new(-55.0 * WAKE.1, -below, aside);
            (Sortie::Trail { course: course(at, east), height: at.y }, at, east)
        }
        3 => {
            let start = 12.0;
            let at = DVec3::new(-200.0, ridge::ground(-200.0) + start, z + 200.0);
            (Sortie::Landing { course: course(at, east), start }, at, east)
        }
        _ if (i / 5).is_multiple_of(2) => {
            let x = ridge::RIDGE.0 - 450.0;
            let at = DVec3::new(x, ridge::ground(x) + 70.0, z - 600.0);
            (Sortie::Ridge { course: course(at, DVec3::Z), height: at.y }, at, DVec3::Z)
        }
        _ => {
            let at = DVec3::new(-600.0, 900.0, z + 300.0);
            (Sortie::Icing { course: course(at, east), height: at.y }, at, east)
        }
    }
}

impl Airfield {
    /// AW5 at `scale`: 20 × `scale` aircraft.
    #[must_use]
    pub fn aw5(scale: u32) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let mut craft = Vec::new();
        let mut leader = DVec3::ZERO;
        for i in 0..20 * scale.max(1) {
            let (sortie, at, along) = sortie(i, leader);
            if matches!(sortie, Sortie::Lead { .. }) {
                leader = at;
            }
            let pilot = Pilot::new(sortie);
            let pose = level(at, along, 0.03);
            let wind = ridge::wind(at);
            let ground_velocity = along * pilot.speed() + wind;
            let Some(parts) = Parts::add(&mut world, pose, ground_velocity, i + 1) else { continue };
            let mut aircraft = Aircraft::new(parts, pilot);
            if matches!(sortie, Sortie::Lead { .. }) {
                let wing = pose.transform_point(WING.3);
                let from = shedding(MASS * GRAVITY, pilot.speed(), wind);
                let ends = tips(wing, pose.rotation * DVec3::Z, Meters::new(WING.0));
                aircraft.wake.seed(0.0, ends, ground_velocity, WAKE.0, &from);
            }
            craft.push(aircraft);
        }
        Self { world, craft, steps: 0, near: Vec::new() }
    }

    /// The aircraft.
    #[must_use]
    pub fn aircraft(&self) -> &[Aircraft] {
        &self.craft
    }

    /// The world they fly in.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> FleetSplit {
        let started = Instant::now();
        let dt = self.world.settings().step.value();
        let now = f64::from(u32::try_from(self.steps).unwrap_or(u32::MAX)) * dt;
        let shed = self.steps.is_multiple_of(SHED_STEPS);
        for k in 0..self.craft.len() {
            self.near.clear();
            let Some(centre) = self.craft.get(k).and_then(|a| self.world.pose(a.body())).map(|p| p.position) else {
                continue;
            };
            for (j, other) in self.craft.iter().enumerate() {
                if j != k {
                    other.wake.near(centre, REACH, now, &mut self.near);
                }
            }
            if let Some(aircraft) = self.craft.get_mut(k) {
                aircraft.fly(&mut self.world, now, &self.near, shed);
            }
        }
        let water = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        self.world.step();
        self.steps += 1;
        FleetSplit { water, physics: started.elapsed().as_secs_f64() * 1e3, edit: 0.0 }
    }
}

impl AirWaterScene for Airfield {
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
        for craft in &self.craft {
            h.f64(craft.pitch);
            h.u64(u64::try_from(craft.wake.len()).unwrap_or(u64::MAX));
        }
        h.finish()
    }

    fn tally(&self) -> Tally {
        let mut out = Tally::default();
        let mut count = 0.0;
        for craft in &self.craft {
            let (Some(pose), Some((v, _))) = (self.world.pose(craft.body()), self.world.velocity(craft.body())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            count += 1.0;
            if pose.position.y < ridge::ground(pose.position.x) {
                out.awash += 1;
            }
        }
        out.speed /= f64::max(count, 1.0);
        out
    }

    fn significant_height(&self) -> Meters {
        Meters::new(0.0)
    }
}
