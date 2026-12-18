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
use kn_physics::{Settings, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};

use super::boat::GRAVITY;
use super::fleet::{PER_FRAME, SEED};
use super::scene::{AirWaterScene, FleetSplit, Tally};
use super::truck::{CRUISE, Truck};
use crate::hash::Hasher;

/// The crosswind, m/s, along z.
const CROSSWIND: f64 = 25.0;
/// The turbulence's intensity aloft, m/s.
const ALOFT: f64 = 2.5;
/// The lanes' spacing, m, and a hundred trucks' block's.
const LANES: (f64, f64) = (7.0, 90.0);
/// The ford's span along the road, m, its depth, m, and its flow across the road, m/s.
const RIVER: ([f64; 2], f64, f64) = ([300.0, 340.0], 1.0, 1.0);
/// The puddles' spans along the road, m, and their depth, m.
const PUDDLES: ([[f64; 2]; 2], f64) = ([[262.0, 272.0], [372.0, 382.0]], 0.15);
/// No water: a surface under the ground.
const DRY: f64 = -1.0;

/// The water at a point: the river's surface and flow, a puddle's, or none.
fn water(p: DVec3) -> (f64, DVec3) {
    let within = |[a, b]: [f64; 2]| p.x >= a && p.x <= b;
    if within(RIVER.0) {
        (RIVER.1, DVec3::Z * RIVER.2)
    } else if PUDDLES.0.iter().any(|&span| within(span)) {
        (PUDDLES.1, DVec3::ZERO)
    } else {
        (DRY, DVec3::ZERO)
    }
}

/// AW4 at a scale: a hundred trucks a scale.
pub struct Convoy {
    world: World,
    trucks: Vec<(Truck, DrydenState)>,
    shelters: Vec<ShelterBox>,
    medium: Medium,
    steps: u64,
}

impl Convoy {
    /// AW4 at `scale`: 100 × `scale` trucks, each hundred in ten lanes of ten behind its own row of buildings.
    #[must_use]
    pub fn aw4(scale: u32) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let mut trucks = Vec::new();
        let mut shelters = Vec::new();
        for i in 0..100 * scale.max(1) {
            let (block, lane, row) = (i / 100, i % 10, (i / 10) % 10);
            let z = LANES.0 * f64::from(lane) + LANES.1 * f64::from(block);
            let x = 240.0 + 18.0 * f64::from(row) + 5.0 * f64::from(lane % 3);
            let at = DVec3::new(x, 0.0, z);
            let speed = if water(at).0 > 0.3 { CRUISE.1 } else { CRUISE.0 };
            if let Some(t) = Truck::add(&mut world, at, speed, i % 2 == 1, i + 1) {
                trucks.push((t, DrydenState::REST));
            }
            if i % 100 == 0 {
                shelters.push(ShelterBox {
                    base: DVec3::new(420.0, 0.0, LANES.1 * f64::from(block) - 13.0),
                    half_length: Meters::new(40.0),
                    half_width: Meters::new(3.0),
                    height: Meters::new(8.0),
                    yaw: 0.0,
                    eta: 0.15,
                    open: 0.0,
                });
            }
        }
        let medium = Medium {
            wind: DVec3::Z * CROSSWIND,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        Self { world, trucks, shelters, medium, steps: 0 }
    }

    /// The trucks.
    pub fn trucks(&self) -> impl Iterator<Item = &Truck> {
        self.trucks.iter().map(|(t, _)| t)
    }

    /// The world they drive in.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> FleetSplit {
        let started = Instant::now();
        let dt = self.world.settings().step;
        let along = self.medium.wind.normalize_or_zero();
        let across = DVec3::Y.cross(along);
        let scale = scales(Meters::new(2.0), MetersPerSecond::new(CROSSWIND), MetersPerSecond::new(ALOFT));
        for (index, (truck, dryden)) in self.trucks.iter_mut().enumerate() {
            let Some((pose, (v, _))) = self.world.pose(truck.chassis).zip(self.world.velocity(truck.chassis)) else {
                continue;
            };
            let speed = MetersPerSecond::new((self.medium.wind - v).length());
            let key = (SEED, u64::try_from(index).unwrap_or(u64::MAX), self.steps);
            let [u, side, up] = dryden.step(key, &scale, speed, Meters::new(5.2), dt).linear;
            let lee = shelter(&self.shelters, pose.position, Meters::new(pose.position.y), self.medium.wind);
            let wind = (self.medium.wind + along * u + across * side + DVec3::Y * up) * lee;
            truck.air(&mut self.world, &Medium { wind, ..self.medium }, dt.value());
            truck.wade(&mut self.world, &water);
        }
        let air = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        for (truck, _) in &mut self.trucks {
            truck.drive(&mut self.world, &water);
        }
        self.world.step();
        self.steps += 1;
        FleetSplit { water: air, physics: started.elapsed().as_secs_f64() * 1e3, edit: 0.0 }
    }
}

impl AirWaterScene for Convoy {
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
        for (truck, _) in &self.trucks {
            h.f64(truck.cooling.coolant);
            h.f64(truck.cooling.fan_speed);
        }
        h.finish()
    }

    fn tally(&self) -> Tally {
        let mut out = Tally::default();
        let mut count = 0.0;
        for (truck, _) in &self.trucks {
            let (Some(pose), Some((v, _))) = (self.world.pose(truck.chassis), self.world.velocity(truck.chassis))
            else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            count += 1.0;
            out.flooded += truck.drowned();
            if !truck.running() {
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
