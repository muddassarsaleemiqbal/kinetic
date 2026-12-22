//! What the switchyard is wired of: the same parts on the 50 Hz network and, for each harmonic, on one of their own.

use kn_math::Complex;
use kn_net::ac::{
    Arc, Breaker, CapacitorStar, Contactor, Core, Injection, Line, Load, Magnetising, Plate, Rectifier, Source,
    Transformer,
};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Amps, Farads, Henries, Meters, Ohms, RadiansPerSecond, VoltAmperes, Volts, Watts};

use crate::machines::specs::OMEGA_50;

const ROOT3: f64 = 1.732_050_807_568_877_2;
/// Phase volts on the board, and line volts of the yard's feeder.
pub(super) const PHASE: f64 = 400.0 / ROOT3;
pub(super) const HIGH: f64 = 11e3;
/// The transformer: its rating, VA, its short-circuit voltage and that's resistive part.
pub(super) const RATING: f64 = 630e3;
const UK: (f64, f64) = (0.04, 0.010_3);
/// The feeder's short-circuit power, VA, and its reactance over its resistance.
const FEEDER: (f64, f64) = (150e6, 8.0);
/// The board's breaker, A, and the multiple of it that trips it at once: set by the bolted fault, and with its maintenance switch on.
pub(super) const BOARD: f64 = 1_000.0;
pub(super) const TRIPS: (f64, f64) = (12.0, 2.5);
/// The workshop on the board: its active power, W, and power factor.
const ALWAYS: (f64, f64) = (180e3, 0.75);
/// The bank's steps, var each at 400 V.
pub(super) const STEP: f64 = 50e3;
pub(super) const STEPS: usize = 6;
/// A detuning reactor's share of its step's reactance, and its reactance over its resistance.
const DETUNED: (f64, f64) = (0.07, 60.0);
/// The board's bars, m apart.
const GAP: f64 = 0.032;

/// A capacitor step: its contactor, its reactor and its cans.
pub(super) struct Step {
    pub(super) switch: Handle<Contactor>,
    pub(super) cans: Handle<CapacitorStar>,
}

/// The parts that every one of its networks has.
pub(super) struct Wires {
    pub(super) net: Network<Complex>,
    pub(super) feeder: Handle<Source>,
    /// The yard's breaker and the board's.
    pub(super) breakers: [Handle<Breaker>; 2],
    pub(super) transformer: Handle<Transformer>,
    pub(super) bank: Vec<Step>,
    pub(super) high: [Node; 3],
    pub(super) bars: [Node; 3],
}

const fn six(a: [Node; 3], b: [Node; 3]) -> [Node; 6] {
    [a[0], a[1], a[2], b[0], b[1], b[2]]
}

const fn star(a: [Node; 3], n: Node) -> [Node; 4] {
    [a[0], a[1], a[2], n]
}

/// Lays them on a network at `order` times 50 Hz, its feeder live only at the first, its bank `detuned` or not.
pub(super) fn lay(order: u32, detuned: bool) -> Wires {
    let mut net = Network::<Complex>::default();
    net.set_frequency(RadiansPerSecond::new(f64::from(order) * OMEGA_50));
    let three = |net: &mut Network<Complex>| [(); 3].map(|()| net.node(Domain::Electric));
    let [incoming, high, low, bars] = [(); 4].map(|()| three(&mut net));
    let t = Node::REFERENCE;
    let z = HIGH * HIGH / FEEDER.0;
    let r = z / libm::sqrt(1.0 + FEEDER.1 * FEEDER.1);
    let emf = Volts::new(if order == 1 { HIGH / ROOT3 } else { 0.0 });
    let inductance = Henries::new(r * FEEDER.1 / OMEGA_50);
    let feeder = net.add(Source::balanced(star(incoming, t), emf, 0.0, Ohms::new(r), inductance));
    // The yard's own breaker has no release: its relay opens it.
    let never = Amps::new(1e6);
    let yard = net.add(Breaker::moulded_case(six(incoming, high), never, never));
    let [a, b, c] = high;
    let [u, v, w] = low;
    let plate = Plate {
        rating: VoltAmperes::new(RATING),
        high: Volts::new(HIGH),
        low: Volts::new(400.0),
        uk: UK.0,
        ur: UK.1,
        omega: OMEGA_50,
    };
    let Plate { rating, high: h, low: l, uk, ur, omega } = plate;
    let transformer = net.add(Transformer::dyn11([a, b, c, u, v, w, t], rating, h, l, uk, ur, omega));
    let main = Breaker::moulded_case(six(low, bars), Amps::new(BOARD), Amps::new(BOARD * TRIPS.0));
    let main = net.add(main);
    net.add(Load::star(star(bars, t), [Watts::new(ALWAYS.0 / 3.0); 3], ALWAYS.1, Volts::new(PHASE), OMEGA_50));
    let farads = STEP / (3.0 * OMEGA_50 * PHASE * PHASE);
    let reacts = if detuned { DETUNED.0 / (OMEGA_50 * farads) } else { 0.0 };
    // Without a reactor its leads are left: half a milliohm and a microhenry.
    let (ohms, henries) = if detuned { (reacts / DETUNED.1, reacts / OMEGA_50) } else { (5e-4, 1e-6) };
    let bank = (0..STEPS)
        .map(|_| {
            let [to, at] = [(); 2].map(|()| three(&mut net));
            let switch = net.add(Contactor::new(six(bars, to)));
            net.add(Line::new(&to, &at, Ohms::new(ohms), Henries::new(henries)));
            let point = net.node(Domain::Electric);
            Step { switch, cans: net.add(CapacitorStar::new(star(at, point), Farads::new(farads))) }
        })
        .collect();
    Wires { net, feeder, breakers: [yard, main], transformer, bank, high, bars }
}

/// What only the 50 Hz network has: the core's branch, the drive's bridge and the arc on the bars.
pub(super) struct Rest {
    pub(super) core: Handle<Magnetising>,
    pub(super) bridge: Handle<Rectifier>,
    pub(super) arc: Handle<Arc>,
}

pub(super) fn rest(w: &mut Wires) -> Rest {
    let (rating, volts) = (VoltAmperes::new(RATING), Volts::new(HIGH));
    let core = w.net.add(Magnetising::delta(w.high, rating, volts, OMEGA_50, Core::DISTRIBUTION));
    let bridge = w.net.add(Rectifier::new(w.bars, Volts::new(400.0)));
    let point = w.net.node(Domain::Electric);
    let arc = w.net.add(Arc::new(star(w.bars, point), Meters::new(GAP)));
    Rest { core, bridge, arc }
}

/// The bridge's harmonic on its own network.
pub(super) fn harmonic(order: u32, detuned: bool) -> (Wires, Handle<Injection>) {
    let mut w = lay(order, detuned);
    let i = w.net.add(Injection::new(w.bars));
    (w, i)
}
