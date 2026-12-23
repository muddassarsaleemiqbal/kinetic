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

#[cfg(test)]
mod probe;
#[cfg(test)]
mod reduce;

/// The smallest resistance the fuzzer draws, Ω, as the owner's rule that the core simulates only what can be built
/// has it (`docs/decisions.md` §19): a tenth of a milliohm is a 500 A shunt, the smallest real part of its kind
/// (a 50 mV shunt at 500 A is 0.1 mΩ). Below that nothing buildable lies, and a millionth of an ohm beside an
/// ordinary lamp spans eleven decades of conductance, which is more than one linear solve of the matrix can carry:
/// seed 2000274 drew 1.75 µΩ across a shorted battery and left 70 A unbalanced after its solve (`decisions.md`
/// §1113).
const LEAST_OHMS: f64 = 1e-4;

use super::Trial;
use super::physics::{bounded, built, real_density, real_size};
use crate::hash::Hasher;
use crate::rig::{Rig, cuboid, cylinder};
use crate::rng::Rng;
use crate::{Coupled, DT_COUPLED, Stage};

/// A network's checks after a step: solved, converged, every potential finite, conserved at its commit.
pub(crate) fn network_ok<S: kn_net::Scalar>(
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
    pub(crate) net: Network<f64>,
    /// The most Newton iterations a step has taken.
    pub(crate) most: u32,
    switches: Vec<Handle<Switch>>,
    rng: Rng,
}

/// One element of a random circuit, between nodes by index (0 the reference, `i` the `i`th made).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Part {
    Resistor([usize; 2], f64),
    /// Cells, internal resistance (Ω) and capacity (A·h).
    Battery([usize; 2], u8, f64, f64),
    Diode([usize; 2]),
    /// Rated watts at 12 V.
    Lamp([usize; 2], f64),
    /// Closed at the start.
    Switch([usize; 2], bool),
    /// Rated amperes.
    Fuse([usize; 2], f64),
    Relay([usize; 4]),
}

/// A random circuit as drawn: its nodes, floating ones among them, its parts, and the seed of its switching.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Drawn {
    pub(crate) nodes: usize,
    pub(crate) parts: Vec<Part>,
    pub(crate) switching: u64,
}

/// A random circuit: 2 to 301 nodes, some floating, and one to three times as many elements between random nodes
/// and the reference: resistors from 1 µΩ to 1 GΩ, batteries (some in parallel), diodes, lamps, switches, fuses and
/// relays.
pub(crate) fn draw(rng: &mut Rng) -> Drawn {
    let n = 2 + rng.below(300);
    // Floating nodes: on no element at all.
    let floating = rng.below(5);
    let pick = |rng: &mut Rng| -> usize { if rng.chance(0.15) { 0 } else { 1 + rng.below(n) } };
    let mut parts = Vec::new();
    for _ in 0..n + rng.below(2 * n) {
        let (a, b) = (pick(rng), pick(rng));
        if a == b {
            continue;
        }
        parts.push(match rng.below(8) {
            0 | 1 => Part::Resistor([a, b], rng.log_range(LEAST_OHMS, 1e9)),
            2 => {
                let cells = u8::try_from(1 + rng.below(48)).unwrap_or(6);
                let ah = rng.log_range(1.0, 500.0);
                Part::Battery([a, b], cells, rng.log_range(1e-4, 1.0), ah)
            }
            3 => Part::Diode([a, b]),
            4 => Part::Lamp([a, b], rng.range(1.0, 100.0)),
            5 => Part::Switch([a, b], rng.chance(0.5)),
            6 => Part::Fuse([a, b], rng.range(1.0, 100.0)),
            _ => {
                let (c, d) = (pick(rng), pick(rng));
                Part::Relay([a, b, c, d])
            }
        });
    }
    Drawn { nodes: n + floating, parts, switching: rng.next_u64() }
}

/// The circuit drawn, built.
pub(crate) fn build(drawn: &Drawn) -> NetTrial {
    build_with(drawn, kn_net::Settings::default())
}

/// The circuit drawn, built, its network solved with `settings`.
pub(crate) fn build_with(drawn: &Drawn, settings: kn_net::Settings) -> NetTrial {
    let mut net = Network::<f64>::new(settings);
    let nodes: Vec<Node> = (0..drawn.nodes).map(|_| net.node(Domain::Electric)).collect();
    let at = |i: usize| i.checked_sub(1).and_then(|k| nodes.get(k)).copied().unwrap_or(Node::REFERENCE);
    let mut switches = Vec::new();
    for part in &drawn.parts {
        match *part {
            Part::Resistor([a, b], ohms) => {
                net.add(Resistor::new(at(a), at(b), Ohms::new(ohms)));
            }
            Part::Battery([a, b], cells, r, ah) => {
                net.add(Battery::lead_acid(at(a), at(b), cells, Ohms::new(r), Coulombs::from_amp_hours(ah)));
            }
            Part::Diode([a, b]) => {
                net.add(Diode::rectifier(at(a), at(b)));
            }
            Part::Lamp([a, b], watts) => {
                net.add(Lamp::new(at(a), at(b), Volts::new(12.0), Watts::new(watts)));
            }
            Part::Switch([a, b], closed) => {
                let mut s = Switch::new(at(a), at(b));
                s.closed = closed;
                switches.push(net.add(s));
            }
            Part::Fuse([a, b], amps) => {
                net.add(Fuse::blade(at(a), at(b), Amps::new(amps)));
            }
            Part::Relay(t) => {
                net.add(Relay::automotive(t.map(at)));
            }
        }
    }
    NetTrial { net, most: 0, switches, rng: Rng::new(drawn.switching) }
}

/// A random circuit, drawn and built.
pub(crate) fn circuit(rng: &mut Rng) -> NetTrial {
    build(&draw(rng))
}

impl NetTrial {
    /// A step's switching: three steps in ten, one switch thrown.
    pub(crate) fn toggle(&mut self) {
        if !self.switches.is_empty() && self.rng.chance(0.3) {
            let k = self.rng.below(self.switches.len());
            if let Some(s) = self.switches.get(k).and_then(|&s| self.net.get_mut(s)) {
                s.closed = !s.closed;
            }
        }
    }
}

impl Trial for NetTrial {
    fn step(&mut self, _: u32) -> Result<(), String> {
        self.toggle();
        let r = self.net.step(Seconds::new(DT_COUPLED));
        if let Ok(report) = &r {
            self.most = self.most.max(report.iterations);
        }
        network_ok(&self.net, r)
    }

    fn hash(&self, h: &mut Hasher) {
        h.network(&self.net);
    }
}

/// A coupled actuator under test.
pub(crate) struct CoupledTrial {
    stage: Stage,
    /// The rotor first, then the lifted load if there is one.
    bodies: Vec<BodyId>,
    supply: Handle<Switch>,
    valve: Option<Handle<DirectionalValve>>,
    /// The most power the battery can deliver, `E² / (4 R)` at its full open-circuit voltage and internal
    /// resistance (the maximum power transfer theorem), W, and the rotor's moment about its axis, kg·m²: the rotor
    /// can hold no more energy than that power over the time run (see [`CoupledTrial::step`]).
    power: f64,
    inertia: f64,
}

/// A lead-acid cell's open-circuit voltage when full, V (about 2.12 to 2.15 V; Linden and Reddy, *Handbook of
/// Batteries*, 4th ed., chapter 16).
const CELL_FULL: f64 = 2.15;

/// A DC motor from 12 to 600 V on a rotor of a real material (5 mm to 0.8 m across, 5 mm to 1 m long), switched
/// every half second; half the time the rotor also turns a pump feeding a cylinder that lifts a load of a real
/// material, 0.2 to 2 m across, on a slider, its valve thrown both ways.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
pub(crate) fn coupled(rng: &mut Rng, world: World) -> Result<CoupledTrial, String> {
    let mut stage = Stage::new(world);
    let mut rig = Rig::new(&mut stage.world, 1);
    let frame = built(
        rig.world,
        &BodyDesc::fixed(cuboid(0.3, 0.3, 0.3), Material::STEEL, Pose::at(DVec3::new(-0.6, 1.0, 0.0))),
    )?;
    let shape = cylinder(real_size(rng, 0.8) / 2.0, real_size(rng, 1.0));
    let material = Material { density: kn_units::KilogramsPerCubicMeter::new(real_density(rng)), ..Material::STEEL };
    let at = Pose::new(DVec3::new(0.0, 1.0, 0.0), kn_math::DQuat::IDENTITY);
    let rotor = built(rig.world, &BodyDesc::dynamic(shape, material, at))?;
    rig.world.set_group(rotor, rig.group);
    let mut bodies = vec![rotor];
    let hinge = rig.joint(JointKind::Hinge { limits: None }, frame, rotor, DVec3::new(0.0, 1.0, 0.0), DVec3::X);
    let mut c = Coupled::new(Network::<f64>::default());
    let [pos, on] = [(); 2].map(|()| c.net.node(Domain::Electric));
    let cells = u8::try_from(6 + rng.below(250)).unwrap_or(6);
    let internal = rng.log_range(1e-3, 0.5);
    c.net.add(Battery::lead_acid(pos, Node::REFERENCE, cells, Ohms::new(internal), Coulombs::from_amp_hours(100.0)));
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
    let emf = CELL_FULL * f64::from(cells);
    let [inertia, ..] = kn_physics::MassProperties::of(&shape, &material).inertia.map(|i| i.value());
    Ok(CoupledTrial { stage, bodies, supply, valve, power: emf * emf / (4.0 * internal), inertia })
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
    let base = rig
        .world
        .add_body(&BodyDesc::fixed(cuboid(0.4, 0.2, 0.4), Material::STEEL, Pose::at(DVec3::new(3.0, 0.1, 0.0))))
        .ok()?;
    let side = rng.log_range(0.2, 2.0);
    let shape = cuboid(side, side, side);
    let material = Material { density: kn_units::KilogramsPerCubicMeter::new(real_density(rng)), ..Material::STEEL };
    let load = rig.part(shape, material, DVec3::new(3.0, 0.5 * side + 0.25, 0.0), kn_math::DQuat::IDENTITY)?;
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
        // The rotor is bounded by energy: it can hold no more than the battery could have delivered in the time run,
        // its most power `E² / (4 R)` (the lifted load starts at the bottom of its slider, so what it gives back, driving
        // the pump as a motor, came from the battery first). Its spin is read as a spin: on its own axis it has no
        // speed, and a rotor that rang to 1e8 rad/s passed a check of speeds alone (the round 11 review, finding 5).
        // The fuzzer's motors reach tens of thousands of rad/s honestly (600 V at k = 0.01 V·s/rad), so a bound in
        // m/s would read them as faults.
        let ran = (f64::from(step) + 1.0) * DT_COUPLED;
        let most = (2.0 * self.power * ran / self.inertia).sqrt();
        if let Some((_, w)) = self.bodies.first().and_then(|&r| self.stage.world.velocity(r))
            && (!w.is_finite() || w.length() > most)
        {
            return Err(format!(
                "the rotor at {:.1} rad/s, past the {most:.1} its battery's energy allows",
                w.length()
            ));
        }
        bounded(&self.stage.world, self.bodies.get(1..).unwrap_or(&[]), 1.0e3, 0.0)?;
        let (fails, unconverged) = self.stage.solve_faults();
        if fails + unconverged > 0 {
            let last = self.stage.nets.first().map(|c| c.last).unwrap_or_default();
            return Err(format!(
                "network solves failed {fails}, unconverged {unconverged} (the last after {} iterations, residual \
                 {:.3e})",
                last.iterations, last.residual
            ));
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
