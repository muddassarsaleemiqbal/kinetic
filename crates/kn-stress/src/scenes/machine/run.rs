//! The machine built and worked: its controls (the soft starter, then each valve on a schedule of its own) and
//! scene A, one machine on the ground.

use kn_math::DVec3;
use kn_net::Handle;
use kn_net::dc::Chopper;
use kn_net::fluid::SectionalValve;
use kn_physics::{BodyDesc, JointFriction, JointKind, Material, Pose, Settings, World};
use kn_units::{NewtonMeters, Seconds};

use super::{axles, frame, jib, oil, winches};
use crate::composite::{Composite, Part};
use crate::rig::{Rig, along, cuboid, cylinder};
use crate::rng::Rng;
use crate::stage::Stage;
use crate::{Coupled, DT_COUPLED};

/// A machine's controls and size.
pub struct Machine {
    valves: Vec<Handle<SectionalValve>>,
    /// The joint each one's actuator is on.
    joints: Vec<kn_physics::JointId>,
    chopper: Handle<Chopper>,
    /// Its slew's and winches' motor shafts, each with its parking brake's torque.
    brakes: Vec<(kn_physics::JointId, NewtonMeters)>,
    /// The oil under the piston of a cylinder that holds the boom up.
    lift: kn_net::Node,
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

/// The stroke, m, past which a cylinder is not a jack: the boom's lift cylinders are the widest of these.
const LONG: f64 = 0.5;

/// A motor's parking brake, spring-applied on its shaft: 1.25 times the torque it gives at the pumps' 250 bar
/// (`T = Δp D / 2π`, Merritt, *Hydraulic Control Systems*, 1967, chapter 4), what a hoist's holding brake must have (29
/// CFR 1910.179(f)(2)(i)).
fn brake(act: &super::spec::Act) -> Option<(kn_physics::JointId, NewtonMeters)> {
    let super::spec::Drive::Motor { cc } = act.drive else { return None };
    Some((act.joint, NewtonMeters::new(1.25 * 250e5 * cc * 1e-6 / core::f64::consts::TAU)))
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
        let brakes = acts.iter().filter_map(brake).collect();
        let bore = |act: &super::spec::Act| match act.drive {
            super::spec::Drive::Cylinder { bore, stroke, .. } if stroke > LONG => bore,
            _ => 0.0,
        };
        let lift =
            acts.iter().zip(&built.ports).max_by(|a, b| bore(a.0).total_cmp(&bore(b.0))).map(|(_, &port)| port)?;
        let bodies = rig.world.bodies().count() - bodies_before;
        let machine = Self {
            valves: built.valves,
            joints: acts.iter().map(|a| a.joint).collect(),
            chopper: built.chopper,
            brakes,
            lift,
            schedule,
            counts: (bodies, joints, loops, 1),
            watch: (hook, base),
            parts: (bodies_before..slewing, slewing..carrier_end),
        };
        Some((machine, built.coupled))
    }

    /// The node of the oil that holds the boom up, where a gauge goes on.
    pub(crate) const fn lift(&self) -> kn_net::Node {
        self.lift
    }

    /// Whether its operator is working `joint`: the valve of an actuator on it is open.
    pub(crate) fn works(&self, net: &kn_net::Network<f64>, joint: kn_physics::JointId) -> bool {
        let open = |v: Handle<SectionalValve>| net.get(v).is_some_and(|v| v.command != 0.0);
        self.valves.iter().zip(&self.joints).any(|(&v, &j)| j == joint && open(v))
    }

    /// Puts the parking brakes on its slew and winches, or lets them off.
    pub(crate) fn park(&self, world: &mut World, on: bool) {
        for &(shaft, torque) in &self.brakes {
            let torque = if on { torque } else { NewtonMeters::ZERO };
            world.set_joint_friction(shaft, JointFriction { torque, ..JointFriction::default() });
        }
    }

    /// The main hook and the boom's base section.
    pub(crate) const fn watch(&self) -> (kn_physics::BodyId, kn_physics::BodyId) {
        self.watch
    }

    /// Moves the controls for time `t` (s since the start): the soft starter ramps the motors up over 3 s; after
    /// 4 s each valve follows its schedule (the jacks extend once, from 4 s to 6 s, then hold).
    pub fn control(&self, net: &mut kn_net::Network<f64>, t: f64) {
        self.operate(net, t, true);
    }

    /// [`Machine::control`], its operator working the functions only while `works`: otherwise every spool but the jacks'
    /// is let back to its centre.
    pub(crate) fn operate(&self, net: &mut kn_net::Network<f64>, t: f64, works: bool) {
        if let Some(c) = net.get_mut(self.chopper) {
            c.set_duty(kn_math::det::min(t / 3.0, 1.0));
        }
        for (valve, &(period, phase, once)) in self.valves.iter().zip(&self.schedule) {
            let command = if t < 4.0 {
                0.0
            } else if once {
                if t < 6.0 { 1.0 } else { 0.0 }
            } else if !works {
                0.0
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
}

impl crate::archipelago::Movable for Worked {
    fn renumber(&mut self, nets: usize, _: usize, ids: &kn_physics::Absorbed) {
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

/// Scene A: one monster machine of scale `k` on the shipping reduced-coordinate core (used by tests and detection gate).
#[must_use]
pub fn single(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let parts: Vec<Box<dyn Part>> = Worked::add(&mut stage, DVec3::ZERO, k, 1, seed)
        .into_iter()
        .map(|w| -> Box<dyn Part> { Box::new(w) })
        .collect();
    Composite::new(stage, parts, 4)
}
