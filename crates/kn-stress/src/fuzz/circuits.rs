//! The fuzzer's network cases: random DC circuits, and a coupled actuator (a DC motor on a shaft, and sometimes a
//! pump it turns feeding a cylinder that lifts a load).

use kn_math::DVec3;
use kn_net::dc::{Battery, DcMotor, Diode, Fuse, Lamp, Relay, Resistor, Switch};
use kn_net::fluid::{Cylinder, DirectionalValve, HYDRAULIC_OIL, Pump, Relief, Tank};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointKind, Material, Pose, World};
use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, Meters, Ohms, Pascals, Seconds,
    SquareMeters, VoltSecondsPerRadian, Volts, Watts,
};

use super::Trial;
use super::physics::bounded;
use crate::hash::Hasher;
use crate::rig::{Rig, cuboid, cylinder};
use crate::rng::Rng;
use crate::{Coupled, DT_COUPLED, Stage};

/// A network's checks after a step: solved, converged, every potential finite, conserved at its commit.
fn network_ok<S: kn_net::Scalar>(
    net: &Network<S>,
    report: Result<kn_net::Report, kn_net::SolveError>,
) -> Result<(), String> {
    let r = report.map_err(|e| format!("solve failed: {e:?}"))?;
    if !r.converged {
        return Err(format!("unconverged after {} iterations, residual {:.3e}", r.iterations, r.residual));
    }
    if let Some(n) = net.nodes().find(|&n| !net.potential(n).magnitude().is_finite()) {
        return Err(format!("node {n:?} not finite"));
    }
    if net.imbalance() > 1.0 {
        return Err(format!("imbalance {:.3e} tolerances at the commit", net.imbalance()));
    }
    Ok(())
}

/// A random DC circuit under test, its switches toggled mid-run.
pub(crate) struct NetTrial {
    net: Network<f64>,
    switches: Vec<Handle<Switch>>,
    rng: Rng,
}

/// A random circuit: 2 to 301 nodes, some floating, and one to three times as many elements between random nodes
/// and the reference: resistors from 1 µΩ to 1 GΩ, batteries (some in parallel), diodes, lamps, switches, fuses and
/// relays.
pub(crate) fn circuit(rng: &mut Rng) -> NetTrial {
    let mut net = Network::<f64>::default();
    let n = 2 + rng.below(300);
    let nodes: Vec<Node> = (0..n).map(|_| net.node(Domain::Electric)).collect();
    // Floating nodes: on no element at all.
    for _ in 0..rng.below(5) {
        net.node(Domain::Electric);
    }
    let pick = |rng: &mut Rng| -> Node {
        if rng.chance(0.15) {
            Node::REFERENCE
        } else {
            nodes.get(rng.below(nodes.len())).copied().unwrap_or(Node::REFERENCE)
        }
    };
    let mut switches = Vec::new();
    for _ in 0..n + rng.below(2 * n) {
        let (a, b) = (pick(rng), pick(rng));
        if a == b {
            continue;
        }
        match rng.below(8) {
            0 | 1 => {
                net.add(Resistor::new(a, b, Ohms::new(rng.log_range(1e-6, 1e9))));
            }
            2 => {
                let cells = u8::try_from(1 + rng.below(48)).unwrap_or(6);
                let cap = Coulombs::from_amp_hours(rng.log_range(1.0, 500.0));
                net.add(Battery::lead_acid(a, b, cells, Ohms::new(rng.log_range(1e-4, 1.0)), cap));
            }
            3 => {
                net.add(Diode::rectifier(a, b));
            }
            4 => {
                net.add(Lamp::new(a, b, Volts::new(12.0), Watts::new(rng.range(1.0, 100.0))));
            }
            5 => {
                let mut s = Switch::new(a, b);
                s.closed = rng.chance(0.5);
                switches.push(net.add(s));
            }
            6 => {
                net.add(Fuse::blade(a, b, Amps::new(rng.range(1.0, 100.0))));
            }
            _ => {
                let (c, d) = (pick(rng), pick(rng));
                net.add(Relay::automotive([a, b, c, d]));
            }
        }
    }
    NetTrial { net, switches, rng: Rng::new(rng.next_u64()) }
}

impl Trial for NetTrial {
    fn step(&mut self, _: u32) -> Result<(), String> {
        if !self.switches.is_empty() && self.rng.chance(0.3) {
            let k = self.rng.below(self.switches.len());
            if let Some(s) = self.switches.get(k).and_then(|&s| self.net.get_mut(s)) {
                s.closed = !s.closed;
            }
        }
        let r = self.net.step(Seconds::new(DT_COUPLED));
        network_ok(&self.net, r)
    }

    fn hash(&self, h: &mut Hasher) {
        h.network(&self.net);
    }
}

/// A coupled actuator under test.
pub(crate) struct CoupledTrial {
    stage: Stage,
    bodies: Vec<BodyId>,
    supply: Handle<Switch>,
    valve: Option<Handle<DirectionalValve>>,
}

/// A DC motor from 12 to 600 V on a rotor of 1 g to 1 t, switched every half second; half the time the rotor also
/// turns a pump feeding a cylinder that lifts 1 kg to 100 t on a slider, its valve thrown both ways.
pub(crate) fn coupled(rng: &mut Rng, world: World) -> CoupledTrial {
    let mut stage = Stage::new(world, DT_COUPLED);
    let mut rig = Rig::new(&mut stage.world, 1);
    let frame = rig.world.add_body(&BodyDesc::fixed(
        cuboid(0.3, 0.3, 0.3),
        Material::STEEL,
        Pose::at(DVec3::new(-0.6, 1.0, 0.0)),
    ));
    let shape = cylinder(rng.log_range(0.005, 0.4), rng.log_range(0.01, 1.0));
    let kg = rng.log_range(1e-3, 1e3);
    let material = Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / shape.volume().value().max(1e-12)),
        ..Material::STEEL
    };
    let rotor = rig.part(shape, material, DVec3::new(0.0, 1.0, 0.0), kn_math::DQuat::IDENTITY);
    let mut bodies = vec![rotor];
    let hinge = rig.joint(JointKind::Hinge { limits: None }, frame, rotor, DVec3::new(0.0, 1.0, 0.0), DVec3::X);
    let mut c = Coupled::new(Network::<f64>::default());
    let [pos, on] = [(); 2].map(|()| c.net.node(Domain::Electric));
    let cells = u8::try_from(6 + rng.below(250)).unwrap_or(6);
    c.net.add(Battery::lead_acid(
        pos,
        Node::REFERENCE,
        cells,
        Ohms::new(rng.log_range(1e-3, 0.5)),
        Coulombs::from_amp_hours(100.0),
    ));
    let supply = c.net.add(Switch::new(pos, on));
    let k = VoltSecondsPerRadian::new(rng.log_range(0.01, 5.0));
    let motor =
        c.net.add(DcMotor::new(on, Node::REFERENCE, k, Ohms::new(rng.log_range(0.01, 5.0)), Henries::new(1e-3)));
    let mut valve = None;
    if let Some(h) = hinge {
        c.link(h, motor);
        if rng.chance(0.5) {
            valve = lift(rng, &mut rig, &mut c, h, &mut bodies);
        }
    }
    stage.nets.push(c);
    CoupledTrial { stage, bodies, supply, valve }
}

/// A pump on `shaft` feeding, through a valve, a cylinder that lifts a random load on a slider.
fn lift(
    rng: &mut Rng,
    rig: &mut Rig<'_>,
    c: &mut Coupled<f64>,
    shaft: kn_physics::JointId,
    bodies: &mut Vec<BodyId>,
) -> Option<Handle<DirectionalValve>> {
    let oil = HYDRAULIC_OIL;
    let net = &mut c.net;
    let [tank, out, a, b] = [(); 4].map(|()| net.node(Domain::Hydraulic));
    net.add(Tank::new(tank, SquareMeters::new(0.5), CubicMeters::new(0.5), CubicMeters::new(0.3), oil));
    let pump = net.add(Pump::new(
        tank,
        out,
        CubicMetersPerRadian::from_cc_per_rev(rng.log_range(1.0, 200.0)),
        0.9,
        0.02,
        Pascals::from_bar(250.0),
        160.0,
    ));
    net.add(Relief::new(
        out,
        tank,
        Pascals::from_bar(rng.range(50.0, 350.0)),
        CubicMetersPerSecond::from_liters_per_minute(200.0),
    ));
    let valve = net.add(DirectionalValve::new([out, tank, a, b], SquareMeters::new(rng.log_range(1e-6, 1e-3)), oil));
    let bore = rng.log_range(0.01, 0.4);
    let cyl = net.add(Cylinder::new(
        a,
        b,
        Meters::new(bore),
        Meters::new(bore * 0.5),
        Meters::new(rng.range(0.05, 2.0)),
        oil,
    ));
    c.link(shaft, pump);
    let base = rig.world.add_body(&BodyDesc::fixed(
        cuboid(0.4, 0.2, 0.4),
        Material::STEEL,
        Pose::at(DVec3::new(3.0, 0.1, 0.0)),
    ));
    let shape = cuboid(0.5, 0.5, 0.5);
    let kg = rng.log_range(1.0, 1e5);
    let material = Material { density: kn_units::KilogramsPerCubicMeter::new(kg / 0.125), ..Material::STEEL };
    let load = rig.part(shape, material, DVec3::new(3.0, 0.5, 0.0), kn_math::DQuat::IDENTITY);
    bodies.push(load);
    let slider = rig.joint(
        JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(2.0)]) },
        base,
        load,
        DVec3::new(3.0, 0.25, 0.0),
        DVec3::Y,
    )?;
    c.link(slider, cyl);
    Some(valve)
}

impl Trial for CoupledTrial {
    fn step(&mut self, step: u32) -> Result<(), String> {
        let t = f64::from(step) * DT_COUPLED;
        if let Some(c) = self.stage.nets.first_mut() {
            if let Some(s) = c.net.get_mut(self.supply) {
                s.closed = libm::fmod(t, 1.0) < 0.5;
            }
            if let Some(v) = self.valve.and_then(|v| c.net.get_mut(v)) {
                v.command = if t < 0.3 {
                    0.0
                } else if libm::fmod(t, 0.4) < 0.2 {
                    1.0
                } else {
                    -1.0
                };
            }
        }
        self.stage.step();
        bounded(&self.stage.world, &self.bodies, 1.0e3)?;
        let (fails, unconverged) = self.stage.solve_faults();
        if fails + unconverged > 0 {
            return Err(format!("network solves failed {fails}, unconverged {unconverged}"));
        }
        if self.stage.imbalance() > 1.0 {
            return Err(format!("imbalance {:.3e} tolerances", self.stage.imbalance()));
        }
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        self.stage.hash_into(h);
    }
}
