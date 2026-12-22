//! The machine's network: a battery, a soft-starting chopper and two DC motors, each on a shaft with two pumps;
//! each pump feeds a bank of open-centre sectional valves (`SectionalValve`): its oil threads every section's
//! open-centre passage back to the tank, each section's pressure port is on the pump's gallery, and its returns and
//! its motor spool's vents go to a tank gallery. Every section's A and B lines run in hose segments to its cylinder
//! or motor through a counterbalance valve on each port. Every line to the tank (each pump's suction, each relief's
//! drain, each bank's two returns) has its own fitting on the one tank (`Tank::port`), so each bank is its own part of
//! the network, solved on its own.

use kn_net::dc::{Battery, Chopper, DcMotor};
use kn_net::fluid::{
    Accumulator, Counterbalance, Cylinder, HYDRAULIC_OIL, HydraulicMotor, Orifice, Pump, Relief, SectionalValve, Tank,
    Volume,
};
use kn_net::{Domain, Handle, Network, Node, Store};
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
    pub(super) valves: Vec<Handle<SectionalValve>>,
    /// Each actuator's port that its extending oil goes in by, a cylinder's cap end.
    pub(super) ports: Vec<Node>,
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

/// Builds the network for `acts` and the suspension's `struts`; the pumps' shafts are the two rotors' hinges.
pub(super) fn build(acts: &[Act], rotors: [JointId; 2], struts: &[JointId], settings: kn_net::Settings) -> Oil {
    let mut c = Coupled::new(Network::<f64>::new(settings));
    let chopper = supply(&mut c, rotors);
    for &joint in struts {
        strut(&mut c, joint);
    }
    let oil = HYDRAULIC_OIL;
    let tank = c.net.add_store(0.7, 1.0);
    let (mut valves, mut ports) = (Vec::new(), Vec::new());
    let per = acts.len().div_ceil(PUMPS).max(1);
    for (n, chain) in acts.chunks(per).enumerate() {
        let inlet = c.net.node(Domain::Hydraulic);
        let mut p = c.net.node(Domain::Hydraulic);
        let suction = fitting(&mut c.net, tank);
        hose(&mut c.net, (suction, inlet), (0.05, 1.0, 1), oil);
        let d = CubicMetersPerRadian::from_cc_per_rev(60.0);
        let pump = c.net.add(Pump::new(inlet, p, d, 0.9, 0.02, Pascals::from_bar(250.0), 160.0));
        let [first, second] = rotors;
        let rotor = if n % 2 == 0 { first } else { second };
        c.link(rotor, pump);
        let rated = CubicMetersPerSecond::from_liters_per_minute(150.0);
        let drain = fitting(&mut c.net, tank);
        c.net.add(Relief::new(p, drain, Pascals::from_bar(280.0), rated));
        // The bank's tank gallery returns through its own hose, and its open-centre passage through another.
        let (gallery, returns) = (p, c.net.node(Domain::Hydraulic));
        for act in chain {
            let n = c.net.node(Domain::Hydraulic);
            let (valve, port) = actuator(&mut c, [p, n, gallery, returns], act);
            valves.push(valve);
            ports.push(port);
            p = n;
        }
        let (open, back) = (fitting(&mut c.net, tank), fitting(&mut c.net, tank));
        hose(&mut c.net, (p, open), (0.032, 3.0, 1), oil);
        hose(&mut c.net, (returns, back), (0.032, 3.0, 1), oil);
    }
    Oil { coupled: c, valves, ports, chopper }
}

/// A new fitting on the machine's tank (1 m² floor, 1 m³), its node.
fn fitting(net: &mut Network<f64>, tank: Store) -> Node {
    let node = net.node(Domain::Hydraulic);
    let port = Tank::port(node, tank, net, SquareMeters::new(1.0), CubicMeters::new(1.0), HYDRAULIC_OIL);
    net.add(port);
    node
}

/// A winch motor's port passages and its counterbalance valve's cavity on each side, m³ (20 cc).
const MOTOR_PORT: f64 = 2e-5;

/// One actuator: its bank section (open-centre passage `centre` to `n`, pressure gallery `p`, tank gallery `t`), its
/// two lines in hose segments to a counterbalance valve on each of the actuator's ports (each piloted from the other
/// line), and the cylinder or motor. Returns its spool and the port its extending oil goes in by. The counterbalance
/// valves sit on the ports, as real ones are screwed into the cylinder or the motor, so the oil they hold is the actuator's own,
/// not the hoses': a held load sinks only by that oil's compression, never by a spool's leak.
fn actuator(c: &mut Coupled<f64>, [centre, n, p, t]: [Node; 4], act: &Act) -> (Handle<SectionalValve>, Node) {
    let oil = HYDRAULIC_OIL;
    let mut node = || c.net.node(Domain::Hydraulic);
    let (a, b, va, vb, ca, cb) = (node(), node(), node(), node(), node(), node());
    let big = match act.drive {
        Drive::Cylinder { bore, .. } => bore >= 0.1,
        Drive::Motor { cc } => cc >= 100.0,
    };
    let (area, bore, rated) = if big { (1.2e-4, 0.016, 150.0) } else { (2.5e-5, 0.01, 40.0) };
    // A motor spool: its lines open to the tank in neutral, so no pressure trapped in one pilots the other side's
    // counterbalance valve. On a tandem centre (lines held) the luffing cylinders' trapped lines piloted both valves
    // to their settings and Newton's method ran out its iterations on the latch (core stress gate, round 8).
    // The open-centre passage, cored to pass the big sections' rated 150 L/min at 1 bar: a bank's neutral drop is
    // a few bar.
    let core =
        SectionalValve::centre_for(CubicMetersPerSecond::from_liters_per_minute(150.0), Pascals::from_bar(1.0), oil);
    let valve = c.net.add(SectionalValve::new([centre, n, p, t, a, b], SquareMeters::new(area), core, oil));
    hose(&mut c.net, (a, va), (bore, act.hose, 2), oil);
    hose(&mut c.net, (b, vb), (bore, act.hose, 2), oil);
    // Set at 1.3 times the highest working pressure, the relief's 160 bar, with a 4.5:1 pilot ratio on a cylinder and
    // 3:1 on a winch's motor (Sun Hydraulics' guidance for a stable load and for an overrunning one).
    let ratio = match act.drive {
        Drive::Cylinder { .. } => 4.5,
        Drive::Motor { .. } => 3.0,
    };
    let rated = CubicMetersPerSecond::from_liters_per_minute(rated);
    let setting = Pascals::from_bar(210.0);
    let poppet = SquareMeters::new(area);
    c.net.add(Counterbalance::new([va, ca, vb], setting, ratio, poppet, rated, oil));
    c.net.add(Counterbalance::new([vb, cb, va], setting, ratio, poppet, rated, oil));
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
            // Each side's oil between the counterbalance valve and the motor: half its working chambers plus the
            // valve block's passages. A cylinder keeps its chambers' oil itself; a motor does not, and without it
            // the two ports' level between two seated valves was set only by their seat leakage.
            let side = CubicMeters::new(cc * 1e-6 / 2.0 + MOTOR_PORT);
            c.net.add(Volume::new(ca, side, oil));
            c.net.add(Volume::new(cb, side, oil));
        }
    }
    (valve, ca)
}

/// A strut's damping orifice, m² (about 13 mm across: 20 bar at 0.5 m/s of a 120 mm bore), and its accumulators: the
/// cap end's 5 L charged to 40 bar, the rod end's 1 L to 3 bar.
const STRUT_ORIFICE: f64 = 1.4e-4;
const STRUT_GAS: (f64, f64) = (5e-3, 1e-3);
const STRUT_CHARGE: (f64, f64) = (40.0, 3.0);

/// A hydropneumatic strut's circuit, sealed and its own (so a part of the network solved on its own): the cylinder's
/// cap end through the damping orifice to its accumulator, its rod end to a second one.
fn strut(c: &mut Coupled<f64>, joint: JointId) {
    let oil = HYDRAULIC_OIL;
    let (bore, rod, stroke) = super::axles::STRUT;
    let (cap, gas, annulus) =
        (c.net.node(Domain::Hydraulic), c.net.node(Domain::Hydraulic), c.net.node(Domain::Hydraulic));
    let h = c.net.add(Cylinder::new(cap, annulus, Meters::new(bore), Meters::new(rod), Meters::new(stroke), oil));
    c.link(joint, h);
    c.net.add(Orifice::new(cap, gas, SquareMeters::new(STRUT_ORIFICE), oil));
    let charge = |bar: f64| Pascals::from_bar(bar);
    c.net.add(Accumulator::new(gas, CubicMeters::new(STRUT_GAS.0), charge(STRUT_CHARGE.0)));
    c.net.add(Accumulator::new(annulus, CubicMeters::new(STRUT_GAS.1), charge(STRUT_CHARGE.1)));
}
