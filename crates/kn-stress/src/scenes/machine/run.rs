//! The machine built and worked: its controls (the soft starter, then each valve on a schedule of its own) and
//! scene A, one machine on the ground.

use kn_math::DVec3;
use kn_net::Handle;
use kn_net::dc::Chopper;
use kn_net::fluid::SectionalValve;
use kn_physics::{BodyDesc, JointKind, Material, Pose, Settings, World};
use kn_units::Seconds;

use super::{arms, axles, frame, oil, winches};
use crate::composite::{Composite, Part};
use crate::rig::{Rig, along, cuboid, cylinder};
use crate::rng::Rng;
use crate::stage::Stage;
use crate::{Coupled, DT_COUPLED};

/// A machine's controls and size.
pub struct Machine {
    valves: Vec<Handle<SectionalValve>>,
    chopper: Handle<Chopper>,
    struts: Vec<Handle<kn_net::fluid::Cylinder>>,
    /// Each valve's schedule: period (s), phase (0..1), and whether it only extends once (the outriggers' jacks).
    schedule: Vec<(f64, f64, bool)>,
    /// Bodies, joints, loops and couplings.
    pub counts: (usize, usize, usize, usize),
}

/// The tag winches and knuckle arms a machine of scale `k` carries.
fn sizes(k: u32) -> (usize, usize) {
    let k = usize::try_from(k).unwrap_or(1);
    (8 * k, 3 * k)
}

impl Machine {
    /// Builds a machine of scale `k` at `origin` in `world`, its parts in collision group `group`; returns it and
    /// its network.
    pub fn build(world: &mut World, origin: DVec3, k: u32, group: u32, seed: u64) -> Option<(Self, Coupled<f64>)> {
        let bodies_before = world.bodies().count();
        let (tag_count, arm_count) = sizes(k);
        let length = kn_math::det::max(10.0, 4.8 * f64::from(k) + 3.4);
        let mut rig = Rig::new(world, group);
        let mut acts = Vec::new();
        let chassis = frame::carrier(&mut rig, &mut acts, origin, length)?;
        let struts = axles::axles(&mut rig, chassis, origin, length)?;
        let upper = frame::upper(&mut rig, &mut acts, chassis, origin)?;
        let (_, _, sheaves) = frame::boom(&mut rig, &mut acts, upper, origin)?;
        let f = frame::Frame { chassis, upper, length, origin };
        winches::hoists(&mut rig, &mut acts, &f, sheaves)?;
        winches::tags(&mut rig, &mut acts, &f, tag_count)?;
        arms::arms(&mut rig, &mut acts, &f, arm_count)?;
        let mut rotors = Vec::new();
        for n in 0..2_u32 {
            let at = origin + DVec3::new(-length / 2.0 + 1.0 + f64::from(n), 1.6, 0.0);
            let rotor = rig.part(cylinder(0.18, 0.5), Material::STEEL, at, along(DVec3::X))?;
            rotors.push(rig.joint(JointKind::Hinge { limits: None }, chassis, rotor, at, DVec3::X)?);
        }
        let (joints, loops) = (rig.joints, rig.loops);
        let rotors = [*rotors.first()?, *rotors.get(1)?];
        let built = oil::build(&acts, rotors, if std::env::var_os("NOSTRUT").is_some() { &[] } else { &struts.joints });
        let mut rng = Rng::new(seed);
        let schedule = acts
            .iter()
            .map(|a| {
                let jack = matches!(a.drive, super::spec::Drive::Cylinder { bore, stroke, .. } if bore >= 0.2 && stroke <= 0.5);
                (rng.range(6.0, 14.0), rng.unit(), jack)
            })
            .collect();
        let bodies = rig.world.bodies().count() - bodies_before;
        let machine =
            Self { valves: built.valves, chopper: built.chopper, struts: built.struts, schedule, counts: (bodies, joints, loops, 1) };
        Some((machine, built.coupled))
    }

    /// Moves the controls for time `t` (s since the start): the soft starter ramps the motors up over 3 s; after
    /// 4 s each valve follows its schedule (the jacks extend once, from 4 s to 6 s, then hold).
    pub fn control(&self, net: &mut kn_net::Network<f64>, t: f64) {
        if let Some(from) = std::env::var("STRUTTRACE").ok().and_then(|s| s.parse::<f64>().ok())
            && t >= from
        {
            for (i, &h) in self.struts.iter().enumerate() {
                let Some(c) = net.get(h) else { continue };
                let p = c.pressures().map(|p| p.value() / 1e5);
                let d = match net.drive(h) {
                    Some(kn_net::PortDrive::Force { force, damping }) => (force.value(), damping.value()),
                    _ => (0.0, 0.0),
                };
                println!(
                    "t {t:.4} strut {i:2} x {:.5} cap {:9.2} rod {:9.2} bar F {:+.3e} line ({:+.3e}, {:.3e})",
                    c.travel().value(), p[0], p[1], c.force().value(), d.0, d.1
                );
            }
        }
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
    let settings = Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() };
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
}

/// Scene A: one monster machine of scale `k`.
#[must_use]
pub fn single(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world(), DT_COUPLED);
    let parts: Vec<Box<dyn Part>> = Worked::add(&mut stage, DVec3::ZERO, k, 1, seed)
        .into_iter()
        .map(|w| -> Box<dyn Part> { Box::new(w) })
        .collect();
    Composite::new(stage, parts, 4)
}
