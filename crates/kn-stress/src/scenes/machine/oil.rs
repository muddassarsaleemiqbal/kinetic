//! The machine's network: a battery, a soft-starting chopper and two DC motors, each on a shaft with two pumps;
//! each pump feeds a stack of tandem-centre valves in series (each valve's tank port is the next one's pressure
//! port, so a centred valve passes the oil on), every valve's A and B lines run in hose segments to its cylinder or
//! motor, and the last valve returns to the tank.

use kn_net::dc::{Battery, Chopper, DcMotor};
use kn_net::fluid::{Cylinder, DirectionalValve, HYDRAULIC_OIL, HydraulicMotor, Pump, Relief, Tank};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::JointId;
use kn_units::{
    Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, Meters, Ohms, Pascals, SquareMeters,
    VoltSecondsPerRadian,
};

use super::spec::{Act, Drive};
use crate::Coupled;
use crate::scenes::parts::{cable, hose};

/// Pumps (and valve stacks).
const PUMPS: usize = 4;

/// The network and what the machine's controls move.
pub(super) struct Oil {
    pub(super) coupled: Coupled<f64>,
    pub(super) valves: Vec<Handle<DirectionalValve>>,
    pub(super) chopper: Handle<Chopper>,
}

/// The supply: battery, cable, chopper and two motors on the rotors' hinges.
pub(crate) fn supply(c: &mut Coupled<f64>, rotors: [JointId; 2]) -> Handle<Chopper> {
    let net = &mut c.net;
    let (pos, chop, out) = (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
    let cells = Coulombs::from_amp_hours(2000.0);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 240, Ohms::new(0.03), cells));
    cable(net, pos, chop, 6.0, 95.0);
    let chopper = net.add(Chopper::new([chop, Node::REFERENCE], [out, Node::REFERENCE], Ohms::new(0.01)));
    for rotor in rotors {
        let m = c.net.node(Domain::Electric);
        cable(&mut c.net, out, m, 3.0, 50.0);
        let k = VoltSecondsPerRadian::new(3.0);
        let motor = c.net.add(DcMotor::new(m, Node::REFERENCE, k, Ohms::new(0.06), Henries::new(3e-3)));
        c.link(rotor, motor);
    }
    chopper
}

/// Builds the network for `acts`; the pumps' shafts are the two rotors' hinges.
pub(super) fn build(acts: &[Act], rotors: [JointId; 2]) -> Oil {
    let mut c = Coupled::new(Network::<f64>::default());
    let chopper = supply(&mut c, rotors);
    let oil = HYDRAULIC_OIL;
    let tank = c.net.node(Domain::Hydraulic);
    c.net.add(Tank::new(tank, SquareMeters::new(1.0), CubicMeters::new(1.0), CubicMeters::new(0.7), oil));
    let mut valves = Vec::new();
    let per = acts.len().div_ceil(PUMPS).max(1);
    for (n, chain) in acts.chunks(per).enumerate() {
        let inlet = c.net.node(Domain::Hydraulic);
        let mut p = c.net.node(Domain::Hydraulic);
        hose(&mut c.net, (tank, inlet), (0.05, 1.0, 1), oil);
        let d = CubicMetersPerRadian::from_cc_per_rev(60.0);
        let pump = c.net.add(Pump::new(inlet, p, d, 0.9, 0.02, Pascals::from_bar(250.0), 160.0));
        let [first, second] = rotors;
        let rotor = if n % 2 == 0 { first } else { second };
        c.link(rotor, pump);
        let rated = CubicMetersPerSecond::from_liters_per_minute(150.0);
        c.net.add(Relief::new(p, tank, Pascals::from_bar(280.0), rated));
        for act in chain {
            let t = c.net.node(Domain::Hydraulic);
            valves.push(actuator(&mut c, [p, t], act));
            p = t;
        }
        hose(&mut c.net, (p, tank), (0.032, 3.0, 1), oil);
    }
    Oil { coupled: c, valves, chopper }
}

/// One actuator: its valve between `p` and `t`, its two lines in hose segments, and the cylinder or motor.
fn actuator(c: &mut Coupled<f64>, [p, t]: [Node; 2], act: &Act) -> Handle<DirectionalValve> {
    let oil = HYDRAULIC_OIL;
    let mut node = || c.net.node(Domain::Hydraulic);
    let (a, b, ca, cb) = (node(), node(), node(), node());
    let big = match act.drive {
        Drive::Cylinder { bore, .. } => bore >= 0.1,
        Drive::Motor { cc } => cc >= 200.0,
    };
    let (area, bore) = if big { (1.2e-4, 0.016) } else { (2.5e-5, 0.01) };
    let valve = c.net.add(DirectionalValve::new([p, t, a, b], SquareMeters::new(area), oil));
    hose(&mut c.net, (a, ca), (bore, act.hose, 2), oil);
    hose(&mut c.net, (b, cb), (bore, act.hose, 2), oil);
    match act.drive {
        Drive::Cylinder { bore, rod, stroke } => {
            let cyl = Cylinder::new(ca, cb, Meters::new(bore), Meters::new(rod), Meters::new(stroke), oil);
            let h = c.net.add(cyl);
            c.link(act.joint, h);
        }
        Drive::Motor { cc } => {
            let d = CubicMetersPerRadian::from_cc_per_rev(cc);
            let h = c.net.add(HydraulicMotor::new(ca, cb, d, 0.92, 0.02, Pascals::from_bar(250.0), 20.0));
            c.link(act.joint, h);
        }
    }
    valve
}
