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
use kn_net::{Domain, Handle, Network, Node, Settings};
use kn_physics::{Compliance, JointKind, Material};
use kn_units::{
    Amps, Coulombs, Henries, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Ohms, VoltSecondsPerRadian,
};

use crate::composite::Part;
use crate::implicit::scene::{FleetIsland, ImplicitIsland, ImplicitScene};
use crate::rig::{Rig, along, capsule, cuboid, cylinder};
use crate::rng::Rng;
use crate::scenes::harness::circuit;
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

/// The rig's harness, its motors linked to `wheels`; its circuits' switches, its drive's, and the bus its circuits hang off.
pub(crate) fn harness(
    rng: &mut Rng,
    wheels: &[kn_physics::JointId],
    settings: Settings,
) -> (Coupled<f64>, Vec<Handle<Switch>>, Handle<Switch>, Node) {
    let mut c = Coupled::new(Network::<f64>::new(settings));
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
    (c, switches, drive, bus)
}

/// One rig's controls for the step at `t`, directly on its network `net`.
fn control_net(rig: &Pickup, net: &mut Network<f64>, rng: &mut Rng, t: f64) -> bool {
    let driving = t >= 1.0 && libm::fmod(t, 5.0) < 4.0;
    let mut changed = false;
    if let Some(d) = net.get_mut(rig.drive) {
        changed |= d.closed != driving;
        d.closed = driving;
    }
    let pick = rng.below(rig.switches.len().max(1));
    if let Some(s) = rig.switches.get(pick).and_then(|&s| net.get_mut(s)) {
        s.closed = !s.closed;
        changed = true;
    }
    changed
}

/// One rig's controls for the step at `t`: its drive closed while the rigs drive, and one circuit toggled, picked from
/// `rng`; whether its network's topology changed.
fn control_rig(rig: &Pickup, stage: &mut Stage, rng: &mut Rng, t: f64) -> bool {
    let Some(c) = stage.nets.get_mut(rig.net) else { return false };
    control_net(rig, &mut c.net, rng, t)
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

/// Scene B (pickups) at scale `k`: each rig stepped as its own whole-frame parallel `kn-implicit` island (with
/// dynamic moving-body contacts, P5 cargo merging, and exact radial DC harness).
#[must_use]
pub fn scene(k: u32, seed: u64) -> ImplicitScene {
    let islands: Vec<FleetIsland> = (0..rigs(k))
        .filter_map(|r| {
            let imp = ImplicitIsland::build_pickup(r, k, seed, SPACING)?;
            Some(FleetIsland::Implicit(Box::new(imp)))
        })
        .collect();
    ImplicitScene::new(islands, 4)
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
        Self::add_with(stage, (r, k, seed, spacing), Settings::default())
    }

    /// As [`One::add`], its harness solved with `settings` (a gate's comparison, `gate::pickup`).
    pub(crate) fn add_with(
        stage: &mut Stage,
        (r, k, seed, spacing): (u32, u32, u64, f64),
        settings: Settings,
    ) -> Option<Self> {
        let before = stage.world.bodies().count();
        let mut rng = Rng::new((seed ^ 0xB0B0).wrapping_add(u64::from(r).wrapping_mul(0x9E37_79B9_7F4A_7C15)));
        let mut rig = Rig::new(&mut stage.world, r + 1);
        let wheels = body(&mut rig, origin(r, rigs(k), spacing))?;
        let joints = rig.joints;
        let (c, switches, drive, _) = harness(&mut rng, &wheels, settings);
        stage.nets.push(c);
        let bodies = stage.world.bodies().count() - before;
        Some(Self { rig: Pickup { net: stage.nets.len() - 1, switches, drive }, rng, counts: (bodies, joints, 0, 0) })
    }
    /// Drives this rig's switches directly on `net` at time `t` (s).
    pub(crate) fn drive_net(&mut self, net: &mut Network<f64>, t: f64) -> bool {
        control_net(&self.rig, net, &mut self.rng, t)
    }

    /// Its body, joint, loop and coupling counts.
    pub(crate) const fn rig_counts(&self) -> (usize, usize, usize, usize) {
        self.counts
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
    fn renumber(&mut self, nets: usize, _: usize, _: &kn_physics::Absorbed) {
        self.rig.net += nets;
    }
}
