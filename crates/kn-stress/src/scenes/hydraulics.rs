//! Scene E: big hydraulics at 240 Hz. At scale 1: 40 cylinders, each lifting a 4 t steel block on a vertical slider;
//! 104 valves (40 directional valves, a check valve ahead of each, 20 port reliefs on the cylinders' cap lines and
//! the 4 pumps' reliefs); 500 hose segments with their oil's compressibility at every node; 8 accumulators. Four
//! pumps on two shafts, each turned by a DC motor from a battery through a soft-starting chopper, feed four groups
//! of ten cylinders. Every valve follows its own seeded schedule from 2 s on.

use kn_math::DVec3;
use kn_net::fluid::{Accumulator, Check, Cylinder, DirectionalValve, HYDRAULIC_OIL, Pump, Relief, Tank};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyDesc, JointId, JointKind, Material, Pose};
use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, Pascals, SquareMeters};

use crate::composite::{Composite, Part};
use crate::rig::{Rig, along, cuboid, cylinder};
use crate::rng::Rng;
use crate::scenes::machine::{coupled_world, supply};
use crate::scenes::parts::hose;
use crate::{Coupled, Stage};

/// Cylinders a group, and groups (one pump each) at scale 1.
const PER_GROUP: usize = 10;
const GROUPS: usize = 4;
/// Segments in each of a cylinder's two lines, and in each group's supply and return.
const LINE_SEGMENTS: u32 = 6;
const SUPPLY_SEGMENTS: u32 = 2;
const RETURN_SEGMENTS: u32 = 3;

/// The rig as a part: its valves, each with its schedule (period s, phase).
pub(crate) struct Rig240 {
    pub(crate) net: usize,
    valves: Vec<(Handle<DirectionalValve>, f64, f64)>,
    chopper: Handle<kn_net::dc::Chopper>,
    counts: (usize, usize, usize, usize),
}

/// One cylinder lifting its block: the slider, and its valve, check, lines and (on every other one) cap relief.
fn ram(
    rig: &mut Rig<'_>,
    c: &mut Coupled<f64>,
    (manifold, tank): (Node, Node),
    at: DVec3,
    relief: bool,
) -> Option<Handle<DirectionalValve>> {
    let oil = HYDRAULIC_OIL;
    let base = rig
        .world
        .add_body(&BodyDesc::fixed(cylinder(0.12, 0.3), Material::STEEL, Pose::new(at, along(DVec3::Y))))
        .ok()?;
    let block = rig.loose(cuboid(0.8, 0.8, 0.8), Material::STEEL, at + DVec3::Y * 0.6, kn_math::DQuat::IDENTITY)?;
    let limits = Some([Meters::new(0.0), Meters::new(1.0)]);
    let joint: JointId = rig.joint(JointKind::Slider { limits }, base, block, at + DVec3::Y * 0.2, DVec3::Y)?;
    let net = &mut c.net;
    let (p, a, b, ca, cb) = (
        net.node(Domain::Hydraulic),
        net.node(Domain::Hydraulic),
        net.node(Domain::Hydraulic),
        net.node(Domain::Hydraulic),
        net.node(Domain::Hydraulic),
    );
    let rated = CubicMetersPerSecond::from_liters_per_minute(120.0);
    net.add(Check::new(manifold, p, Pascals::from_bar(0.5), rated));
    let valve = net.add(DirectionalValve::new([p, tank, a, b], SquareMeters::new(8e-5), oil));
    hose(net, (a, ca), (0.016, 6.0, LINE_SEGMENTS), oil);
    hose(net, (b, cb), (0.016, 6.0, LINE_SEGMENTS), oil);
    if relief {
        net.add(Relief::new(ca, tank, Pascals::from_bar(250.0), rated));
    }
    let cyl = net.add(Cylinder::new(ca, cb, Meters::new(0.1), Meters::new(0.056), Meters::new(1.0), oil));
    c.link(joint, cyl);
    Some(valve)
}

/// Builds the rig of scale `k` into `stage` at `origin`.
pub(crate) fn build(stage: &mut Stage, origin: DVec3, k: u32, seed: u64) -> Option<Rig240> {
    build_with(stage, origin, k, seed, kn_net::Settings::default())
}

/// [`build`], its network solved with `settings` (the latency gate, `gate.rs`).
pub(crate) fn build_with(
    stage: &mut Stage,
    origin: DVec3,
    k: u32,
    seed: u64,
    settings: kn_net::Settings,
) -> Option<Rig240> {
    let oil = HYDRAULIC_OIL;
    let groups = GROUPS * usize::try_from(k.max(1)).ok()?;
    let bodies_before = stage.world.bodies().count();
    let mut rig = Rig::new(&mut stage.world, 0);
    let mut rotors = Vec::new();
    for n in 0..2_u32 {
        let at = origin + DVec3::new(-4.0, 0.6, f64::from(n) * 2.0);
        let frame = rig
            .world
            .add_body(&BodyDesc::fixed(cuboid(0.4, 0.4, 0.4), Material::STEEL, Pose::at(at - DVec3::X * 0.6)))
            .ok()?;
        let rotor = rig.part(cylinder(0.15, 0.6), Material::STEEL, at, kn_math::DQuat::IDENTITY)?;
        rotors.push(rig.joint(JointKind::Hinge { limits: None }, frame, rotor, at, DVec3::X)?);
    }
    let rotors = [*rotors.first()?, *rotors.get(1)?];
    let mut c = Coupled::new(Network::<f64>::new(settings));
    let chopper = supply(&mut c, rotors);
    // One tank, a fitting for each line to it, so each pump's group is its own part of the network.
    let tank = c.net.add_store(1.4, 2.0);
    let fitting = |net: &mut Network<f64>| {
        let node = net.node(Domain::Hydraulic);
        let port = Tank::port(node, tank, net, SquareMeters::new(2.0), CubicMeters::new(2.0), oil);
        net.add(port);
        node
    };
    let mut rng = Rng::new(seed ^ 0xE0E0);
    let mut valves = Vec::new();
    for g in 0..groups {
        let (inlet, out, manifold, back) = (
            c.net.node(Domain::Hydraulic),
            c.net.node(Domain::Hydraulic),
            c.net.node(Domain::Hydraulic),
            c.net.node(Domain::Hydraulic),
        );
        let suction = fitting(&mut c.net);
        hose(&mut c.net, (suction, inlet), (0.05, 1.0, 1), oil);
        let d = CubicMetersPerRadian::from_cc_per_rev(80.0);
        let pump = c.net.add(Pump::new(inlet, out, d, 0.9, 0.02, Pascals::from_bar(250.0), 160.0));
        let [first, second] = rotors;
        c.link(if g % 2 == 0 { first } else { second }, pump);
        let rated = CubicMetersPerSecond::from_liters_per_minute(200.0);
        let drain = fitting(&mut c.net);
        c.net.add(Relief::new(out, drain, Pascals::from_bar(280.0), rated));
        hose(&mut c.net, (out, manifold), (0.025, 4.0, SUPPLY_SEGMENTS), oil);
        let returns = fitting(&mut c.net);
        hose(&mut c.net, (back, returns), (0.032, 4.0, RETURN_SEGMENTS), oil);
        for node in [out, manifold] {
            c.net.add(Accumulator::new(node, CubicMeters::new(0.01), Pascals::from_bar(100.0)));
        }
        let row = f64::from(u32::try_from(g).ok()?);
        for n in 0..PER_GROUP {
            let col = f64::from(u32::try_from(n).ok()?);
            let at = origin + DVec3::new(col * 1.6, 0.3, 4.0 + row * 1.6);
            let valve = ram(&mut rig, &mut c, (manifold, back), at, n % 2 == 0)?;
            valves.push((valve, rng.range(6.0, 14.0), rng.unit()));
        }
    }
    let (joints, loops) = (rig.joints, rig.loops);
    let bodies = stage.world.bodies().count() - bodies_before;
    stage.nets.push(c);
    Some(Rig240 { net: stage.nets.len() - 1, valves, chopper, counts: (bodies, joints, loops, 0) })
}

impl Rig240 {
    /// Drives the rig's chopper and valves directly on `net` at time `t` (s).
    pub(crate) fn drive_net(&self, net: &mut Network<f64>, t: f64) {
        if let Some(ch) = net.get_mut(self.chopper) {
            ch.set_duty(kn_math::det::min(t / 2.0, 1.0));
        }
        for &(valve, period, phase) in &self.valves {
            let s = libm::sin(core::f64::consts::TAU * (t / period + phase));
            let command = if t < 2.0 {
                0.0
            } else if s > 0.3 {
                1.0
            } else if s < -0.3 {
                -1.0
            } else {
                0.0
            };
            if let Some(v) = net.get_mut(valve) {
                v.command = command;
            }
        }
    }

    /// Its body, joint, loop and coupling counts.
    pub(crate) const fn rig_counts(&self) -> (usize, usize, usize, usize) {
        self.counts
    }
}

impl Part for Rig240 {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        if let Some(c) = stage.nets.get_mut(self.net) {
            self.drive_net(&mut c.net, t);
        }
        false
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        self.counts
    }
}

impl crate::archipelago::Movable for Rig240 {
    fn renumber(&mut self, nets: usize, _: usize, _: &kn_physics::Absorbed) {
        self.net += nets;
    }
}

/// Scene E at scale `k`.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let parts: Vec<Box<dyn Part>> =
        build(&mut stage, DVec3::ZERO, k, seed).into_iter().map(|r| -> Box<dyn Part> { Box::new(r) }).collect();
    Composite::new(stage, parts, 4)
}
