//! AW4, a hundred trucks in a crosswind, puddles and a river (`air-water.md` §5.1): [`super::truck`]'s trucks in
//! ten lanes along x at 12 m/s in a 25 m/s crosswind along z, each with its own Dryden turbulence (`kn_atmo`,
//! MIL-F-8785C's low-altitude scales) and sheltered behind a row of buildings upwind (`kn_atmo::wind::shelter`, Raine
//! and Stevenson's windbreak law); two bands of puddles 0.15 m deep, and between them a 40 m ford of a river 1 m deep
//! flowing at 1 m/s across the road. Every second truck has a snorkel; the others drown their engines in the river.
//! All stepped at 240 Hz, the air and the water before the road and the physics.

use std::time::Instant;

use kn_atmo::turbulence::{DrydenState, scales};
use kn_atmo::wind::{ShelterBox, shelter};
use kn_couple_air_water::Medium;
use kn_math::DVec3;
use kn_physics::{Burden, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};
use rayon::prelude::*;

use super::crew::{Count, Crew, Scene, Step, side_by_side};
use super::fleet::SEED;
use super::scene::FleetSplit;
use super::seen::Seen;
use super::truck::{CRUISE, Truck, Underfoot};
use crate::hash::Hasher;
use crate::save::part;

/// AW4's crosswind, m/s, along z.
const CROSSWIND: f64 = 25.0;
/// The turbulence's intensity aloft, m/s.
const ALOFT: f64 = 2.5;
/// The lanes' spacing, m, and a hundred trucks' block's.
const LANES: (f64, f64) = (7.0, 90.0);
/// The ford's span along the road, m, its depth, m, and its flow across the road, m/s.
const RIVER: ([f64; 2], f64, f64) = ([300.0, 340.0], 1.0, 1.0);
/// The puddles' spans along the road, m, and their depth, m.
const PUDDLES: ([[f64; 2]; 2], f64) = ([[262.0, 272.0], [372.0, 382.0]], 0.15);
/// The road's waters from its origin: each one's span along x, m, and its depth, m (the ford, then the puddles).
#[must_use]
pub fn waters() -> Vec<([f64; 2], f64)> {
    let mut out = vec![(RIVER.0, RIVER.1)];
    out.extend(PUDDLES.0.iter().map(|&span| (span, PUDDLES.1)));
    out
}

/// The road at a point, level, with the river's surface and flow on it, a puddle's, or none.
fn road(p: DVec3) -> Underfoot {
    let within = |[a, b]: [f64; 2]| p.x >= a && p.x <= b;
    if within(RIVER.0) {
        Underfoot { level: RIVER.1, flow: DVec3::Z * RIVER.2, ..Underfoot::ROAD }
    } else if PUDDLES.0.iter().any(|&span| within(span)) {
        Underfoot { level: PUDDLES.1, ..Underfoot::ROAD }
    } else {
        Underfoot::ROAD
    }
}

/// Trucks in a shared world on a road with puddles and a ford, behind their windbreaks.
pub struct Convoy {
    trucks: Vec<(Truck, DrydenState)>,
    shelters: Vec<ShelterBox>,
    medium: Medium,
    origin: DVec3,
}

/// AW4 at `scale`: 100 × `scale` trucks in a 25 m/s crosswind.
#[must_use]
pub fn aw4(scale: u32) -> Scene {
    let mut scene = Scene::new(None);
    let convoy = Convoy::add(scene.world_mut(), 100 * scale.max(1), DVec3::ZERO, DVec3::Z * CROSSWIND);
    scene.add(Box::new(convoy));
    scene
}

impl Convoy {
    /// `count` trucks, each hundred in ten lanes of ten behind its own row of buildings, the road, its puddles and
    /// its ford laid from `origin`, in `wind`.
    #[must_use]
    pub fn add(world: &mut World, count: u32, origin: DVec3, wind: DVec3) -> Self {
        let mut trucks = Vec::new();
        let mut shelters = Vec::new();
        for i in 0..count {
            let (block, lane, row) = (i / 100, i % 10, (i / 10) % 10);
            let z = LANES.0 * f64::from(lane) + LANES.1 * f64::from(block);
            let x = 240.0 + 18.0 * f64::from(row) + 5.0 * f64::from(lane % 3);
            let at = DVec3::new(x, 0.0, z);
            let speed = if road(at).depth() > 0.3 { CRUISE.1 } else { CRUISE.0 };
            if let Some(t) = Truck::add(world, origin + at, speed, i % 2 == 1, i + 1) {
                trucks.push((t, DrydenState::REST));
            }
            if i % 100 == 0 {
                shelters.push(ShelterBox {
                    base: origin + DVec3::new(420.0, 0.0, LANES.1 * f64::from(block) - 13.0),
                    half_length: Meters::new(40.0),
                    half_width: Meters::new(3.0),
                    height: Meters::new(8.0),
                    yaw: 0.0,
                    eta: 0.15,
                    open: 0.0,
                    doors: None,
                });
            }
        }
        let medium = Medium {
            wind,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        Self { trucks, shelters, medium, origin }
    }

    /// The trucks.
    pub fn trucks(&self) -> impl Iterator<Item = &Truck> {
        self.trucks.iter().map(|(t, _)| t)
    }
}

impl Crew for Convoy {
    fn load(&mut self, world: &mut World, step: &Step<'_>) -> FleetSplit {
        let started = Instant::now();
        let dt = world.settings().step;
        let along = self.medium.wind.normalize_or_zero();
        let across = DVec3::Y.cross(along);
        let mean = MetersPerSecond::new(self.medium.wind.length());
        let scale = scales(Meters::new(2.0), mean, MetersPerSecond::new(ALOFT));
        let origin = self.origin;
        let here = |p: DVec3| road(p - origin);
        let (still, shelters) = (self.medium, &self.shelters);
        side_by_side(world, self.trucks.par_iter_mut().enumerate(), |world, (index, (truck, dryden))| {
            let Some((pose, (v, _))) = world.pose(truck.chassis).zip(world.velocity(truck.chassis)) else {
                return;
            };
            let speed = MetersPerSecond::new((still.wind - v).length());
            let key = (SEED, u64::try_from(index).unwrap_or(u64::MAX), step.number);
            let [u, side, up] = dryden.step(key, &scale, speed, Meters::new(5.2), dt).linear;
            let lee = shelter(shelters, pose.position, Meters::new(pose.position.y), still.wind);
            let wind = (still.wind + along * u + across * side + DVec3::Y * up) * lee;
            truck.air(world, &Medium { wind, ..still }, &here, dt.value());
            truck.swim(world, &here);
        });
        for (truck, _) in &mut self.trucks {
            truck.breathe(world, &here);
        }
        let air = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        side_by_side(world, self.trucks.par_iter_mut(), |world, (truck, _)| truck.drive(world, &here));
        FleetSplit { water: air, physics: started.elapsed().as_secs_f64() * 1e3, edit: 0.0 }
    }

    fn show(&self, world: &World, out: &mut Seen) {
        out.wheels.extend(self.trucks.iter().flat_map(|(t, _)| t.seen(world)));
    }

    fn hash(&self, _: &World, h: &mut Hasher) {
        for (truck, _) in &self.trucks {
            h.f64(truck.cooling.coolant);
            h.f64(truck.cooling.fan_speed);
            h.f64(truck.cooling.sound.1);
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&self.trucks, "the trucks")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        part::over(bytes, &mut self.trucks, "the trucks")
    }

    fn count(&self, world: &World, out: &mut Count) {
        for (truck, _) in &self.trucks {
            let (Some(pose), Some((v, _))) = (world.pose(truck.chassis), world.velocity(truck.chassis)) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            out.craft += 1.0;
            out.flooded += truck.drowned();
            if !truck.running() {
                out.awash += 1;
            }
        }
    }
}
