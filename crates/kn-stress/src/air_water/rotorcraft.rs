//! AW3, fifty helicopters in a storm and in formation (`air-water.md` §5.1): [`super::heli`]'s helicopters over the
//! sea in a 15 m/s crosswind with each its own Dryden turbulence (`kn_atmo::turbulence`, MIL-F-8785C's low-altitude
//! scales), two in five in formation, one in five hovering in ground effect over the water, one in five descending
//! into its own wake, and one in five autorotating after its engine is cut at 1 s; all stepped at 240 Hz, the rotors'
//! loads before the physics.

use std::time::Instant;

use kn_atmo::turbulence::{DrydenState, scales};
use kn_couple_air_water::Medium;
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};

use super::boat::GRAVITY;
use super::fleet::{PER_FRAME, SEED};
use super::heli::{Helicopter, Role};
use super::scene::{AirWaterScene, FleetSplit, Tally};
use crate::hash::Hasher;

/// The crosswind, m/s, along z.
const CROSSWIND: f64 = 15.0;
/// The turbulence's intensity aloft, m/s.
const ALOFT: f64 = 1.5;
/// The helicopters' spacing, m.
const SPACING: f64 = 40.0;
/// When the autorotating helicopters' engines are cut, in 240 Hz steps: at 1 s.
const CUT: u64 = 240;

/// AW3 at a scale: fifty helicopters a scale.
pub struct Rotorcraft {
    world: World,
    craft: Vec<(Helicopter, DrydenState)>,
    medium: Medium,
    steps: u64,
}

impl Rotorcraft {
    /// AW3 at `scale`: 50 × `scale` helicopters in rows of ten.
    #[must_use]
    pub fn aw3(scale: u32) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let mut craft = Vec::new();
        for i in 0..50 * scale.max(1) {
            let (role, height) = match i % 5 {
                0 | 1 => (Role::Formation, 150.0),
                2 => (Role::Hover, 5.0),
                3 => (Role::Descent, 300.0),
                _ => (Role::Autorotation, 400.0),
            };
            let at = DVec3::new(SPACING * f64::from(i % 10), height, SPACING * f64::from(i / 10));
            if let Some(h) = Helicopter::add(&mut world, role, at, i + 1) {
                craft.push((h, DrydenState::REST));
            }
        }
        let medium = Medium {
            wind: DVec3::Z * CROSSWIND,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        Self { world, craft, medium, steps: 0 }
    }

    /// The helicopters.
    pub fn helicopters(&self) -> impl Iterator<Item = &Helicopter> {
        self.craft.iter().map(|(h, _)| h)
    }

    /// The world they fly in.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> FleetSplit {
        if self.steps == CUT {
            for (h, _) in &mut self.craft {
                if h.role == Role::Autorotation {
                    h.cut();
                }
            }
        }
        let started = Instant::now();
        let dt = self.world.settings().step;
        let along = self.medium.wind.normalize_or_zero();
        let across = DVec3::Y.cross(along);
        for (index, (h, dryden)) in self.craft.iter_mut().enumerate() {
            let Some((pose, (v, _))) = self.world.pose(h.fuselage()).zip(self.world.velocity(h.fuselage())) else {
                continue;
            };
            let height = Meters::new(pose.position.y.max(0.0));
            let scale = scales(height, MetersPerSecond::new(CROSSWIND), MetersPerSecond::new(ALOFT));
            let speed = MetersPerSecond::new((self.medium.wind - v).length());
            let key = (SEED, u64::try_from(index).unwrap_or(u64::MAX), self.steps);
            let g = dryden.step(key, &scale, speed, Meters::new(10.0), dt).linear;
            let [u, side, up] = g;
            h.fly(&mut self.world, &self.medium, along * u + across * side + DVec3::Y * up, 0.0);
        }
        let water = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        self.world.step();
        self.steps += 1;
        FleetSplit { water, physics: started.elapsed().as_secs_f64() * 1e3, edit: 0.0 }
    }
}

impl AirWaterScene for Rotorcraft {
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
        for (craft, _) in &self.craft {
            h.f64(craft.main.state.inflow.at(0.75, 0.0));
        }
        h.finish()
    }

    fn tally(&self) -> Tally {
        let mut out = Tally::default();
        let mut count = 0.0;
        for (h, _) in &self.craft {
            let (Some(pose), Some((v, _))) = (self.world.pose(h.fuselage()), self.world.velocity(h.fuselage())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            count += 1.0;
            if pose.position.y < 0.0 {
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
