//! The machine built and worked: its controls (the soft starter, then each valve on a schedule of its own) and
//! scene A, one machine on the ground.

use kn_math::DVec3;
use kn_net::Handle;
use kn_net::dc::Chopper;
use kn_net::fluid::SectionalValve;
use kn_physics::{BodyDesc, JointKind, Material, Pose, Settings, World};
use kn_units::Seconds;

use super::{axles, frame, jib, oil, winches};
use crate::composite::{Composite, Part};
use crate::rig::{Rig, along, cuboid, cylinder};
use crate::rng::Rng;
use crate::stage::Stage;
use crate::{Coupled, DT_COUPLED};

/// A machine's controls and size.
pub struct Machine {
    valves: Vec<Handle<SectionalValve>>,
    chopper: Handle<Chopper>,
    /// Each valve's schedule: period (s), phase (0..1), and whether it only extends once (the outriggers' jacks).
    schedule: Vec<(f64, f64, bool)>,
    /// Bodies, joints, loops and couplings.
    pub counts: (usize, usize, usize, usize),
    /// The main hook and the boom's base section, whose heights and angle say the hoist and the luffing hold.
    watch: (kn_physics::BodyId, kn_physics::BodyId),
    /// The carrier's bodies and the superstructure's (with everything on it), as ranges of the world's bodies in the
    /// order they were added (for the slew's sweep check).
    #[cfg_attr(not(test), expect(dead_code, reason = "read only by the slew sweep's test"))]
    pub(super) parts: (core::ops::Range<usize>, core::ops::Range<usize>),
}

impl Machine {
    /// Builds a machine of scale `k` at `origin` in `world`, its parts in collision group `group`; returns it and
    /// its network.
    pub fn build(world: &mut World, origin: DVec3, k: u32, group: u32, seed: u64) -> Option<(Self, Coupled<f64>)> {
        Self::build_with(world, (origin, k, group, seed), kn_net::Settings::default())
    }

    /// [`Machine::build`] with its network's `settings` (the physics plan's P2 spike runs it linearly implicit).
    pub fn build_with(
        world: &mut World,
        (origin, k, group, seed): (DVec3, u32, u32, u64),
        settings: kn_net::Settings,
    ) -> Option<(Self, Coupled<f64>)> {
        let bodies_before = world.bodies().count();
        let lines = axles::lines(k);
        let length = axles::carrier_length(lines);
        let mut rig = Rig::new(world, group);
        let mut acts = Vec::new();
        let chassis = frame::carrier(&mut rig, &mut acts, origin, length)?;
        let struts = axles::axles(&mut rig, &mut acts, chassis, (origin, length, lines))?;
        let slewing = rig.world.bodies().count();
        let upper = frame::upper(&mut rig, &mut acts, chassis, origin)?;
        let (head, tip, sheaves, base, half, adapter) = frame::boom(&mut rig, &mut acts, upper, origin)?;
        let up = DVec3::new(-libm::sin(frame::BOOM_ANGLE), libm::cos(frame::BOOM_ANGLE), 0.0);
        jib::jib(&mut rig, adapter, tip, up)?;
        let f = frame::Frame { upper, origin };
        let hook = winches::hoists(&mut rig, &mut acts, &f, sheaves, (head, tip, half))?;
        let carrier_end = rig.world.bodies().count();
        let mut rotors = Vec::new();
        for n in 0..2_u32 {
            let at = origin + DVec3::new(-length / 2.0 + 1.0 + f64::from(n), 1.6, 0.0);
            let rotor = rig.part(cylinder(0.18, 0.5), Material::STEEL, at, along(DVec3::X))?;
            rotors.push(rig.joint(JointKind::Hinge { limits: None }, chassis, rotor, at, DVec3::X)?);
        }
        let (joints, loops) = (rig.joints, rig.loops);
        let rotors = [*rotors.first()?, *rotors.get(1)?];
        let built = oil::build(&acts, rotors, &struts.joints, settings);
        let mut rng = Rng::new(seed);
        let schedule = acts
            .iter()
            .map(|a| {
                let jack = matches!(a.drive, super::spec::Drive::Cylinder { bore, stroke, .. } if bore >= 0.2 && stroke <= 0.5);
                (rng.range(6.0, 14.0), rng.unit(), jack)
            })
            .collect();
        let bodies = rig.world.bodies().count() - bodies_before;
        let machine = Self {
            valves: built.valves,
            chopper: built.chopper,
            schedule,
            counts: (bodies, joints, loops, 1),
            watch: (hook, base),
            parts: (bodies_before..slewing, slewing..carrier_end),
        };
        Some((machine, built.coupled))
    }

    /// The main hook and the boom's base section.
    pub(crate) const fn watch(&self) -> (kn_physics::BodyId, kn_physics::BodyId) {
        self.watch
    }

    /// Moves the controls for time `t` (s since the start): the soft starter ramps the motors up over 3 s; after
    /// 4 s each valve follows its schedule (the jacks extend once, from 4 s to 6 s, then hold).
    pub fn control(&self, net: &mut kn_net::Network<f64>, t: f64) {
        if let Some(c) = net.get_mut(self.chopper) {
            c.set_duty(kn_math::det::min(t / 3.0, 1.0));
        }
        for (valve, &(period, phase, once)) in self.valves.iter().zip(&self.schedule) {
            let command = if t < 4.0 {
                0.0
            } else if once {
                if t < 6.0 { 1.0 } else { 0.0 }
            } else {
                let s = libm::sin(core::f64::consts::TAU * (t / period + phase));
                if s > 0.4 {
                    1.0
                } else if s < -0.4 {
                    -1.0
                } else {
                    0.0
                }
            };
            if let Some(v) = net.get_mut(*valve) {
                v.command = command;
            }
        }
    }
}

/// A world stepped at the coupled rate with one substep, on a concrete ground.
pub(crate) fn coupled_world() -> World {
    coupled_world_with(1)
}

/// A world stepped at the coupled rate with `substeps` substeps a step, on a concrete ground.
pub(crate) fn coupled_world_with(substeps: usize) -> World {
    let settings = Settings { step: Seconds::new(DT_COUPLED), substeps, ..Settings::default() };
    let mut world = World::new(settings);
    let ground = cuboid(2000.0, 1.0, 2000.0);
    // The ground is within every real-world range: nothing to refuse.
    let _ = world.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0))));
    world
}

/// A machine as a part of a scene: its controls drive network `net` of the stage.
pub struct Worked {
    machine: Machine,
    net: usize,
}

impl Worked {
    /// Builds a machine of scale `k` at `origin` into `stage` (its network added to the stage's).
    pub fn add(stage: &mut Stage, origin: DVec3, k: u32, group: u32, seed: u64) -> Option<Self> {
        let (machine, coupled) = Machine::build(&mut stage.world, origin, k, group, seed)?;
        stage.nets.push(coupled);
        Some(Self { machine, net: stage.nets.len() - 1 })
    }

    /// Its network and watched bodies renumbered, its stage taken into another after `nets` networks
    /// (`Stage::absorb`).
    pub fn renumber(&mut self, nets: usize, ids: &kn_physics::Absorbed) {
        self.net += nets;
        let (hook, base) = self.machine.watch;
        self.machine.watch = (ids.body(hook), ids.body(base));
    }
}

impl Part for Worked {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        if let Some(c) = stage.nets.get_mut(self.net) {
            self.machine.control(&mut c.net, t);
        }
        false
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        self.machine.counts
    }

    fn status(&self, stage: &Stage) -> String {
        let (hook, base) = self.machine.watch;
        let w = &stage.world;
        let height = w.pose(hook).map_or(f64::NAN, |p| p.position.y);
        let boom = w.pose(base).map_or(f64::NAN, |p| {
            let along = p.rotation * DVec3::X;
            libm::atan2(along.y, kn_math::det::sqrt(along.x * along.x + along.z * along.z)).to_degrees()
        });
        format!("hook at {height:.3} m, boom at {boom:.2}°")
    }
}

/// Scene A: one monster machine of scale `k`.
#[must_use]
pub fn single(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let parts: Vec<Box<dyn Part>> = Worked::add(&mut stage, DVec3::ZERO, k, 1, seed)
        .into_iter()
        .map(|w| -> Box<dyn Part> { Box::new(w) })
        .collect();
    Composite::new(stage, parts, 4)
}
