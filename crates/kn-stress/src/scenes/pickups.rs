//! Scene B (pickups): a hundred pickup-scale rigs of about 150 bodies, each with a harness of about 300 nodes, at
//! scale 1 (`100 k` rigs at scale `k`), on a grid 14 m apart.
//!
//! Each rig is a wooden chassis with a cab welded on, four trailing arms on sprung, damped hinges, four rubber
//! wheels on hinges at the arms' ends, a 40-link tow chain trailing on the ground and 96 loose crates in its bed.
//! Its harness (its own network) is a 12 V battery on a 100 A main fuse feeding 64 circuits of scene C's kinds
//! (lamps, diodes, relays, stalled motors), and a 48 V traction battery switched to four DC motors, one on each
//! wheel's hinge. The rigs drive from 1 s, stop for a second in every five, and toggle one circuit every step.

use kn_math::{DQuat, DVec3};
use kn_net::dc::{Battery, DcMotor, Fuse, Switch};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{Compliance, JointKind, Material};
use kn_units::{
    Amps, Coulombs, Henries, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Ohms, VoltSecondsPerRadian,
};

use crate::composite::{Composite, Part};
use crate::rig::{Rig, along, capsule, cuboid, cylinder};
use crate::rng::Rng;
use crate::scenes::harness::circuit;
use crate::scenes::machine::coupled_world;
use crate::scenes::parts::cable;
use crate::{Coupled, Stage};

/// Rigs at scale 1, a side of their grid, and their spacing, m.
const RIGS: u32 = 100;
const SPACING: f64 = 14.0;
/// Harness circuits, chain links and crates a rig.
const CIRCUITS: usize = 64;
const LINKS: u32 = 40;
const CRATES: [u32; 3] = [6, 4, 4];

/// One rig's controls.
struct Pickup {
    net: usize,
    switches: Vec<Handle<Switch>>,
    drive: Handle<Switch>,
}

/// The rigs as a part.
struct Pickups {
    rigs: Vec<Pickup>,
    rng: Rng,
    counts: (usize, usize, usize, usize),
}

/// The rig's bodies and joints at `o`; returns the wheels' hinges.
fn body(rig: &mut Rig<'_>, o: DVec3) -> Option<Vec<kn_physics::JointId>> {
    let id = DQuat::IDENTITY;
    let chassis = rig.part(cuboid(4.2, 0.12, 1.6), Material::WOOD, o + DVec3::new(0.0, 0.75, 0.0), id)?;
    let cab = rig.part(cuboid(1.4, 1.0, 1.6), Material::WOOD, o + DVec3::new(-1.3, 1.31, 0.0), id)?;
    rig.joint(JointKind::Fixed, chassis, cab, o + DVec3::new(-1.3, 0.81, 0.0), DVec3::X)?;
    let spring = Compliance {
        angular_stiffness: NewtonMetersPerRadian::new(30_000.0),
        angular_damping: NewtonMeterSecondsPerRadian::new(2_000.0),
        ..Compliance::default()
    };
    let mut wheels = Vec::new();
    for (x, z) in [(-1.4, -0.95), (-1.4, 0.95), (1.4, -0.95), (1.4, 0.95)] {
        let pivot = o + DVec3::new(x, 0.75, z);
        let arm = rig.part(cuboid(0.5, 0.1, 0.1), Material::STEEL, pivot + DVec3::new(0.25, -0.1, 0.0), id)?;
        let desc = rig.desc(JointKind::Hinge { limits: None }, chassis, arm, pivot, DVec3::Z)?.with_compliance(spring);
        rig.add(chassis, arm, &desc)?;
        let hub = pivot + DVec3::new(0.5, -0.2, 0.0);
        let wheel =
            rig.part(cylinder(0.35, 0.25), Material::RUBBER, hub + DVec3::Z * z.signum() * 0.15, along(DVec3::Z))?;
        wheels.push(rig.joint(JointKind::Hinge { limits: None }, arm, wheel, hub, DVec3::Z)?);
    }
    let mut prev = chassis;
    let mut at = o + DVec3::new(2.1, 0.75, 0.0);
    for _ in 0..LINKS {
        let next = at + DVec3::X * 0.1;
        let link = rig.loose(capsule(0.025, 0.05), Material::STEEL, (at + next) * 0.5, id)?;
        rig.joint(JointKind::Ball, prev, link, at, DVec3::X)?;
        (prev, at) = (link, next);
    }
    let [nx, nz, ny] = CRATES;
    for i in 0..nx {
        for j in 0..nz {
            for k in 0..ny {
                let p = DVec3::new(0.3 + 0.33 * f64::from(i), 0.98 + 0.31 * f64::from(k), -0.5 + 0.33 * f64::from(j));
                rig.loose(cuboid(0.3, 0.3, 0.3), Material::WOOD, o + p, id)?;
            }
        }
    }
    Some(wheels)
}

/// The rig's harness, its motors linked to `wheels`.
fn harness(rng: &mut Rng, wheels: &[kn_physics::JointId]) -> (Coupled<f64>, Vec<Handle<Switch>>, Handle<Switch>) {
    let mut c = Coupled::new(Network::<f64>::default());
    let net = &mut c.net;
    let [pos, fed, bus] = [(); 3].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.005), Coulombs::from_amp_hours(80.0)));
    net.add(Fuse::blade(pos, fed, Amps::new(100.0)));
    cable(net, fed, bus, 1.5, 16.0);
    let switches = (0..CIRCUITS).map(|_| circuit(net, rng, bus).0).collect();
    let [traction, switched, motors] = [(); 3].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(traction, Node::REFERENCE, 24, Ohms::new(0.02), Coulombs::from_amp_hours(100.0)));
    let drive = net.add(Switch::new(traction, switched));
    cable(net, switched, motors, 2.0, 35.0);
    for &wheel in wheels {
        let k = VoltSecondsPerRadian::new(0.5);
        let motor = c.net.add(DcMotor::new(motors, Node::REFERENCE, k, Ohms::new(0.1), Henries::new(1e-3)));
        c.link(wheel, motor);
    }
    (c, switches, drive)
}

/// One rig's controls for the step at `t`: its drive closed while the rigs drive, and one circuit toggled, picked from
/// `rng`; whether its network's topology changed.
fn control_rig(rig: &Pickup, stage: &mut Stage, rng: &mut Rng, t: f64) -> bool {
    let driving = t >= 1.0 && libm::fmod(t, 5.0) < 4.0;
    let Some(c) = stage.nets.get_mut(rig.net) else { return false };
    let mut changed = false;
    if let Some(d) = c.net.get_mut(rig.drive) {
        changed |= d.closed != driving;
        d.closed = driving;
    }
    let pick = rng.below(rig.switches.len().max(1));
    if let Some(s) = rig.switches.get(pick).and_then(|&s| c.net.get_mut(s)) {
        s.closed = !s.closed;
        changed = true;
    }
    changed
}

impl Part for Pickups {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        let mut changed = false;
        for rig in &self.rigs {
            changed |= control_rig(rig, stage, &mut self.rng, t);
        }
        changed
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        self.counts
    }
}

/// Rigs at scale `k`.
pub(crate) const fn rigs(k: u32) -> u32 {
    RIGS * if k == 0 { 1 } else { k }
}

/// Rig `r` of `n`'s origin, on a square grid `spacing` apart.
fn origin(r: u32, n: u32, spacing: f64) -> DVec3 {
    let mut side = 1;
    while side * side < n {
        side += 1;
    }
    DVec3::new(f64::from(r % side) * spacing, 0.0, f64::from(r / side) * spacing)
}

/// Scene B (pickups) at scale `k`.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let mut rng = Rng::new(seed ^ 0xB0B0);
    let n = rigs(k);
    let before = stage.world.bodies().count();
    let (mut rigs, mut joints) = (Vec::new(), 0);
    for r in 0..n {
        let mut rig = Rig::new(&mut stage.world, r + 1);
        let Some(wheels) = body(&mut rig, origin(r, n, SPACING)) else { continue };
        joints += rig.joints;
        let (c, switches, drive) = harness(&mut rng, &wheels);
        stage.nets.push(c);
        rigs.push(Pickup { net: stage.nets.len() - 1, switches, drive });
    }
    let bodies = stage.world.bodies().count() - before;
    Composite::new(stage, vec![Box::new(Pickups { rigs, rng, counts: (bodies, joints, 0, 0) })], 4)
}

/// One rig as a part of its own, drawing its harness and its switching from a random source of its own (seeded from
/// the scene's seed and its index), so it does the same on a stage of its own as on a shared one (plan P1,
/// `islands::pickups`).
pub(crate) struct One {
    rig: Pickup,
    rng: Rng,
    counts: (usize, usize, usize, usize),
}

impl One {
    /// Rig `r` of scale `k`'s rigs `spacing` apart, from `seed`, added to `stage`.
    pub(crate) fn add(stage: &mut Stage, r: u32, k: u32, seed: u64, spacing: f64) -> Option<Self> {
        let before = stage.world.bodies().count();
        let mut rng = Rng::new((seed ^ 0xB0B0).wrapping_add(u64::from(r).wrapping_mul(0x9E37_79B9_7F4A_7C15)));
        let mut rig = Rig::new(&mut stage.world, r + 1);
        let wheels = body(&mut rig, origin(r, rigs(k), spacing))?;
        let joints = rig.joints;
        let (c, switches, drive) = harness(&mut rng, &wheels);
        stage.nets.push(c);
        let bodies = stage.world.bodies().count() - before;
        Some(Self { rig: Pickup { net: stage.nets.len() - 1, switches, drive }, rng, counts: (bodies, joints, 0, 0) })
    }
}

impl Part for One {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        control_rig(&self.rig, stage, &mut self.rng, t)
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        self.counts
    }
}

impl crate::archipelago::Movable for One {
    fn renumber(&mut self, nets: usize, _: &kn_physics::Absorbed) {
        self.rig.net += nets;
    }
}
