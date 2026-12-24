//! AW3, fifty helicopters in a storm and in formation (`air-water.md` §5.1): [`super::heli`]'s helicopters over the
//! sea in a 15 m/s crosswind with each its own Dryden turbulence (`kn_atmo::turbulence`, MIL-F-8785C's low-altitude
//! scales), two in five in formation, one in five hovering in ground effect over the water, one in five descending
//! into its own wake, and one in five autorotating after its engine is cut at 1 s; all stepped at 240 Hz, the rotors'
//! loads before the physics.

use std::time::Instant;

use kn_atmo::turbulence::{DrydenState, scales};
use kn_atmo::wind::Orography;
use kn_atmo::{Air, AtmoQuery, sample_atmo};
use kn_couple_air_water::{Medium, Wash};
use kn_math::DVec3;
use kn_physics::{Burden, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Seconds};
use rayon::prelude::*;

use super::crew::{Count, Crew, Scene, Sea, Step, side_by_side};
use super::fleet::SEED;
use super::heli::{Helicopter, MAIN, Role, airframe};
use super::scene::FleetSplit;
use super::seen::{Seen, rotor};
use crate::hash::Hasher;
use crate::save::part;

/// AW3's crosswind, m/s, along z.
const CROSSWIND: f64 = 15.0;
/// The turbulence's intensity aloft, m/s.
const ALOFT: f64 = 1.5;
/// The helicopters' spacing, m.
const SPACING: f64 = 40.0;
/// When the autorotating helicopters' engines are cut, in 240 Hz steps: at 1 s.
const CUT: u64 = 240;

/// Helicopters in a shared world, each with its own turbulence.
pub struct Rotorcraft {
    craft: Vec<(Helicopter, DrydenState)>,
    medium: Medium,
}

/// AW3 at `scale`: 50 × `scale` helicopters in a 15 m/s crosswind.
#[must_use]
pub fn aw3(scale: u32) -> Scene {
    let mut scene = Scene::new(None);
    let craft = Rotorcraft::add(scene.world_mut(), 50 * scale.max(1), DVec3::ZERO, DVec3::Z * CROSSWIND);
    scene.add(Box::new(craft));
    scene
}

impl Rotorcraft {
    /// `count` helicopters in rows of ten from `origin`, in `wind`: two in five in formation, one in five
    /// hovering, one descending into its wake and one autorotating.
    #[must_use]
    pub fn add(world: &mut World, count: u32, origin: DVec3, wind: DVec3) -> Self {
        let mut craft = Vec::new();
        for i in 0..count {
            let (role, height) = match i % 5 {
                0 | 1 => (Role::Formation, 150.0),
                2 => (Role::Hover, 5.0),
                3 => (Role::Descent, 300.0),
                _ => (Role::Autorotation, 400.0),
            };
            let at = origin + DVec3::new(SPACING * f64::from(i % 10), height, SPACING * f64::from(i / 10));
            if let Some(h) = Helicopter::add(world, role, at, i + 1) {
                craft.push((h, DrydenState::REST));
            }
        }
        let medium = Medium {
            wind,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        Self { craft, medium }
    }

    /// The helicopters.
    pub fn helicopters(&self) -> impl Iterator<Item = &Helicopter> {
        self.craft.iter().map(|(h, _)| h)
    }
}

/// How high the sea stands under a rotor over `at`, m: the mean of its middle's and of four points two thirds of the way out, since the
/// cushion under a disc goes with the water under all of it and not with every ripple.
fn under(sea: &Sea, at: DVec3) -> f64 {
    let out = 2.0 / 3.0 * MAIN.0;
    let points = [(0.0, 0.0), (out, 0.0), (-out, 0.0), (0.0, out), (0.0, -out)];
    points.iter().map(|&(x, z)| 0.2 * sea.frame.level(at.x + x, at.z + z)).sum()
}

/// The mean air of `air` at `at` over the sea.
fn medium(air: &Air<'_>, at: DVec3, now: Seconds) -> Medium {
    let query = AtmoQuery {
        pos: at,
        terrain_y: Meters::new(0.0),
        orography: Orography::default(),
        char_span: Meters::new(0.0),
        exclude_emitter: None,
    };
    let here = sample_atmo(air, &query, now);
    Medium { wind: here.wind_vel, density: here.density, viscosity: here.dynamic_viscosity, sound: here.speed_of_sound }
}

impl Crew for Rotorcraft {
    fn load(&mut self, world: &mut World, step: &Step<'_>) -> FleetSplit {
        if step.number == CUT {
            for (h, _) in &mut self.craft {
                if h.role == Role::Autorotation {
                    h.cut();
                }
            }
        }
        let started = Instant::now();
        let dt = world.settings().step;
        // Every rotor's wash as the step finds it: each machine flies in all the others' and hangs in its own.
        let mut wash = Wash::default();
        wash.read(world, self.craft.iter().flat_map(|(h, _)| [(&h.main, self.medium), (&h.tail, self.medium)]));
        let still = self.medium;
        side_by_side(world, self.craft.par_iter_mut().enumerate(), |world, (index, (h, dryden))| {
            let Some((pose, (v, _))) = world.pose(h.fuselage()).zip(world.velocity(h.fuselage())) else {
                return;
            };
            let medium = step.air.map_or(still, |air| medium(air, pose.position, step.now));
            let along = medium.wind.normalize_or_zero();
            let across = DVec3::Y.cross(along);
            let mean = MetersPerSecond::new(medium.wind.length());
            let height = Meters::new(pose.position.y.max(0.0));
            let scale = scales(height, mean, MetersPerSecond::new(ALOFT));
            let speed = MetersPerSecond::new((medium.wind - v).length());
            let key = (SEED, u64::try_from(index).unwrap_or(u64::MAX), step.number);
            let g = dryden.step(key, &scale, speed, Meters::new(10.0), dt).linear;
            let [u, side, up] = g;
            let under = step.sea.map_or(0.0, |sea| under(sea, pose.position));
            h.fly(world, &medium, along * u + across * side + DVec3::Y * up, (under, (&wash, 2 * index)));
        });
        FleetSplit { water: started.elapsed().as_secs_f64() * 1e3, ..FleetSplit::default() }
    }

    fn show(&self, world: &World, out: &mut Seen) {
        out.sweeps.extend(self.craft.iter().flat_map(|(h, _)| [&h.main, &h.tail]).filter_map(|m| rotor(world, m)));
        let poses = self.craft.iter().filter_map(|(h, _)| world.pose(h.main.carrier));
        out.plates.extend(poses.flat_map(|pose| airframe(&pose)));
    }

    fn hash(&self, _: &World, h: &mut Hasher) {
        for (craft, _) in &self.craft {
            h.f64(craft.main.state.inflow.at(0.75, 0.0));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&self.craft, "the helicopters")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        part::over(bytes, &mut self.craft, "the helicopters")
    }

    fn count(&self, world: &World, out: &mut Count) {
        for (h, _) in &self.craft {
            let (Some(pose), Some((v, _))) = (world.pose(h.fuselage()), world.velocity(h.fuselage())) else {
                continue;
            };
            out.speed += v.dot(pose.rotation * DVec3::X);
            out.craft += 1.0;
            if pose.position.y < 0.0 {
                out.awash += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::air_water::heli::Helicopter;
    use kn_physics::{JointId, JointMotion};

    fn rate(world: &World, shaft: JointId) -> f64 {
        match world.joint_motion(shaft) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        }
    }

    /// One in each role for fifteen seconds, the last one's engine cut at 1 s: its tail rotor, geared to its main one,
    /// turns on at five times its speed, so the pedals still hold its nose; the others' governors hold theirs just under
    /// 42 rad/s, and every one stays upright.
    #[test]
    fn a_dead_engines_rotor_turns_its_tail_and_the_pedals_still_hold_it() {
        let mut scene = Scene::new(None);
        let craft = Rotorcraft::add(scene.world_mut(), 5, DVec3::ZERO, DVec3::Z * CROSSWIND);
        let parts: Vec<_> =
            craft.helicopters().map(|h: &Helicopter| (h.role, h.fuselage(), h.main.shaft, h.tail.shaft)).collect();
        scene.add(Box::new(craft));
        for _ in 0..15 * 240 {
            let _ = scene.step();
        }
        for (role, body, main, tail) in parts {
            let world = scene.world();
            let (main, tail) = (rate(world, main), rate(world, tail));
            let turned = world.pose(body).unwrap().rotation;
            let (up, ahead) = ((turned * DVec3::Y).y, (turned * DVec3::X).x);
            println!(
                "{role:?}: {main:.2} and {tail:.2} rad/s, up {up:.3}, ahead {ahead:.3}, {:?}",
                world.pose(body).unwrap().position
            );
            assert!((tail / main - 5.0).abs() < 0.01, "{role:?}: {tail} against {main}");
            assert!((38.0..50.0).contains(&main) && up > 0.9 && ahead > 0.95, "{role:?}: {main} rad/s, {up}, {ahead}");
        }
    }
}
