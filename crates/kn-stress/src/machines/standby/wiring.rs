//! What the standby bench is wired of: the AC board on the set's network, and the control panel on its own 24 V.

use kn_couple_machines::{Ups, UpsSpec};
use kn_math::Complex;
use kn_net::ac::{CLASS_10, CapacitorStar, Contactor, InductionMotor, Load, MotorPlate, Source};
use kn_net::control::Program;
use kn_net::dc::{LogicUnit, Resistor};
use kn_net::{Domain, Handle, Network, Node, Norton, NortonEquivalent};
use kn_units::{Amps, Farads, Henries, Hertz, Kelvin, Ohms, RadiansPerSecond, Volts, Watts};

use crate::machines::specs::OMEGA_50;

/// Phase volts.
pub(super) const PHASE: f64 = 400.0 / 1.732_050_807_568_877_2;
/// What always runs on the board: its active power, W, and power factor; and the rack behind the UPS, W.
const ALWAYS: (f64, f64) = (36e3, 0.72);
const RACK: f64 = 2_000.0;
/// The bank's steps, var at 400 V.
pub(super) const STEPS: [f64; 4] = [5e3, 10e3, 15e3, 20e3];
/// A pump's motor's speed at full load, rad/s, and its shaft's drag, W at that speed (found from its plate).
pub(super) const SPEED: f64 = 1_460.0 * core::f64::consts::PI / 30.0;

/// The panel's program: two pumps that take turns, one more when the pit is very high, neither for some seconds after the power is back.
pub const PROGRAM: &str = "\
LD I3         // the board is live
TON T0 3s     // the first pump may start
LD I3
TON T1 6s     // and the second later
LD I1         // from the high float
OR M0
AND I0        // until the low one is dry
ST M0         // pumping
LD M0
DN
ST M1
LD M2
XOR M1        // whose turn it is changes each time
ST M2
LDN M2
OR I2         // both when it is very high
AND M0
AND T0
ST Q0
LD M2
OR I2
AND M0
AND T1
ST Q1
";

/// The board.
pub(super) struct Board {
    pub(super) mains: Handle<Source>,
    /// The switch's two contactors: the mains' and the set's.
    pub(super) transfer: [Handle<Contactor>; 2],
    pub(super) bars: [Node; 3],
    pub(super) incoming: [Node; 3],
    /// The contactor before what the works always draw.
    pub(super) works: Handle<Contactor>,
    pub(super) bank: Vec<(Handle<Contactor>, Handle<CapacitorStar>)>,
    pub(super) pumps: [(Handle<Contactor>, Handle<InductionMotor>); 2],
    /// A pump motor's own drag, N·m at its full speed.
    pub(super) drag: f64,
    pub(super) ups: Ups,
}

/// The 5.5 kW motors' plate (ABB's of class IE2).
fn plate() -> MotorPlate {
    MotorPlate {
        power: Watts::new(5.5e3),
        volts: Volts::new(400.0),
        frequency: Hertz::new(50.0),
        speed: RadiansPerSecond::new(SPEED),
        efficiency: 0.89,
        power_factor: 0.80,
        start_current: 6.7,
        start_torque: 2.2,
        peak_torque: 3.2,
    }
}

/// Wires the board onto `net`, the set's bars at `set`. `None` if no circuit fits the pumps' plate.
pub(super) fn board(net: &mut Network<Complex>, set: [Node; 3]) -> Option<Board> {
    let fitted = plate().fit(Kelvin::from_celsius(90.0)?)?;
    let three = |net: &mut Network<Complex>| [(); 3].map(|()| net.node(Domain::Electric));
    let (incoming, bars) = (three(net), three(net));
    let six = |a: [Node; 3], b: [Node; 3]| [a[0], a[1], a[2], b[0], b[1], b[2]];
    let star = |a: [Node; 3], n: Node| [a[0], a[1], a[2], n];
    let t = Node::REFERENCE;
    // A 400 kVA transformer down the road.
    let mains = Source::balanced(star(incoming, t), Volts::new(PHASE), 0.0, Ohms::new(0.01), Henries::new(6e-5));
    let mains = net.add(mains);
    let transfer = [incoming, set].map(|from| net.add(Contactor::new(six(from, bars))));
    if let Some(k) = net.get_mut(transfer[0]) {
        k.close();
    }
    let volts = Volts::new(PHASE);
    let within = three(net);
    let mut works = Contactor::new(six(bars, within));
    works.close();
    let works = net.add(works);
    net.add(Load::star(star(within, t), [Watts::new(ALWAYS.0 / 3.0); 3], ALWAYS.1, volts, OMEGA_50));
    let bank = STEPS
        .iter()
        .map(|&q| {
            let to = three(net);
            let k = net.add(Contactor::new(six(bars, to)));
            let c = Farads::new(q / (3.0 * OMEGA_50 * PHASE * PHASE));
            (k, net.add(CapacitorStar::new(star(to, t), c)))
        })
        .collect();
    let pumps = [(); 2].map(|()| {
        let (to, n) = (three(net), net.node(Domain::Electric));
        let k = Contactor::new(six(bars, to)).with_overload(Amps::new(plate().current().value()), CLASS_10);
        (net.add(k), net.add(InductionMotor::star(star(to, n), fitted.circuit)))
    });
    let rack = net.node(Domain::Electric);
    let ups = Ups::new(net, UpsSpec::RACK, [bars[0], t], [rack, t]);
    let load = net.add(Norton::new(&[rack, t]));
    if let Some(n) = net.get_mut(load) {
        n.set(NortonEquivalent::two_terminal(Complex::real(RACK / (PHASE * PHASE)), Complex::ZERO));
    }
    Some(Board { mains, transfer, bars, incoming, works, bank, pumps, drag: fitted.drag.value(), ups })
}

/// The panel: a 24 V supply, the controller, its floats' and its relay's contacts, and the pumps' contactors' coils.
pub(super) struct Panel {
    pub(super) net: Network<f64>,
    pub(super) supply: Handle<Norton<f64>>,
    pub(super) unit: Handle<LogicUnit>,
    /// The low, high and very high floats, and the relay that says the board is live.
    pub(super) contacts: [Handle<Resistor>; 4],
    pub(super) coils: [Node; 2],
}

/// An open contact's resistance and a closed one's.
pub(super) const CONTACT: (f64, f64) = (1e8, 0.1);

pub(super) fn panel() -> Option<Panel> {
    let mut net = Network::<f64>::default();
    let t = Node::REFERENCE;
    let rail = net.node(Domain::Electric);
    let supply = net.add(Norton::new(&[rail, t]));
    let inputs = [(); 4].map(|()| net.node(Domain::Electric));
    let contacts = inputs.map(|i| net.add(Resistor::new(rail, i, Ohms::new(CONTACT.0))));
    let coils = [(); 2].map(|()| net.node(Domain::Electric));
    let program = Program::read(PROGRAM).ok()?;
    let unit = net.add(LogicUnit::new([rail, t], program, &inputs, &coils.map(|c| [rail, c])));
    for c in coils {
        // A contactor's coil of 5 W.
        net.add(Resistor::new(c, t, Ohms::new(115.0)));
    }
    Some(Panel { net, supply, unit, contacts, coils })
}
