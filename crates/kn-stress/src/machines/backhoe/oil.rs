//! The backhoe loader's hydraulic circuit: one gear pump, the steering first, a pilot-operated bank, and what holds a load when a hose does
//! not.

use kn_net::fluid::{
    BreakerSpec, BurstValve, Check, Cylinder, HYDRAULIC_OIL as OIL, HydraulicHammer, Orifice, PilotCheck,
    PriorityValve, Pump, QuickCoupling, Reducer, Relief, SectionalValve, SpoolCaps, Volume,
};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, Pascals, RadiansPerSecond, SquareMeters,
};

use crate::machines::ram::Ram;

const LPM: f64 = 1.0 / 6e4;
/// The pump's flow, L/min, at its rated speed, rad/s, and the main relief valve, bar.
pub(super) const FLOW: f64 = 130.0;
pub(super) const RATED: f64 = 2_200.0 * core::f64::consts::PI / 30.0;
const RELIEF: f64 = 210.0;
/// The priority valve's spring, bar, and what the steering unit meters at a hard turn of its wheel, L/min.
const FIRST: f64 = 14.0;
const STEERS: f64 = 35.0;
/// The pilot pump's flow, L/min, and its pressure, bar; what a spool's caps take in, L, and the pressures it starts and ends at, bar.
const PILOT: (f64, f64) = (8.0, 30.0);
const CAPS: (f64, f64, f64) = (0.004, 6.0, 18.0);
/// The flow the lift's burst valve shuts at, L/min.
const TRIP: f64 = 160.0;
/// The breaker's quick coupling, a 3/4 in flat-faced one: the way through it and its poppets' faces, mm² (estimates of its class).
const COUPLING: (f64, f64) = (120.0, 180.0);

/// Which section of the bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Function {
    /// The loader's lift, which floats.
    Lift,
    /// The loader's bucket, which regenerates as it dumps.
    Bucket,
    /// A stabiliser's leg.
    Leg,
    /// The breaker on the backhoe's arm.
    Breaker,
}

impl Function {
    /// All of them, in the bank's order from the pump.
    pub const ALL: [Self; 4] = [Self::Lift, Self::Bucket, Self::Leg, Self::Breaker];
}

/// A section of the bank with its joystick's reducers and its spool's caps.
pub(super) struct Section {
    pub(super) valve: Handle<SectionalValve>,
    pub(super) reducers: [Handle<Reducer>; 2],
    pub(super) caps: Handle<SpoolCaps>,
}

/// The circuit's parts.
pub(super) struct Circuit {
    pub(super) net: Network<f64>,
    pub(super) pumps: [Handle<Pump>; 2],
    pub(super) priority: Handle<PriorityValve>,
    pub(super) steering: Handle<SectionalValve>,
    pub(super) sections: [Section; 4],
    /// The steering's, the lift's, the bucket's and the leg's.
    pub(super) rams: [Ram; 4],
    pub(super) guard: Handle<BurstValve>,
    pub(super) check: Handle<PilotCheck>,
    pub(super) hammer: Handle<HydraulicHammer>,
    /// What couples the breaker's hose to the machine's.
    pub(super) coupling: Handle<QuickCoupling>,
    /// The hole in the lift's hose.
    pub(super) burst: Handle<Orifice>,
    pub(super) volumes: Vec<Handle<Volume>>,
    /// The pump's line, the bank's, the lift's cap, the leg's cap and the breaker's line.
    pub(super) gauges: [Node; 5],
}

fn mm2(a: f64) -> SquareMeters {
    SquareMeters::new(1e-6 * a)
}

/// The circuit being laid: its network and the volumes at its nodes.
struct Laying {
    net: Network<f64>,
    volumes: Vec<Handle<Volume>>,
}

impl Laying {
    /// A node holding `litres` of oil.
    fn node(&mut self, litres: f64) -> Node {
        let n = self.net.node(Domain::Hydraulic);
        self.volumes.push(self.net.add(Volume::new(n, CubicMeters::new(1e-3 * litres), OIL)));
        n
    }

    fn ram(&mut self, [cap, rod]: [Node; 2], [bore, thick, stroke]: [f64; 3], mass: f64, at: f64) -> Ram {
        let c = Cylinder::new(cap, rod, Meters::new(bore), Meters::new(thick), Meters::new(stroke), OIL);
        Ram { cylinder: self.net.add(c), mass, stroke, at, speed: 0.0 }
    }

    fn pump(&mut self, to: Node, lpm: f64) -> Handle<Pump> {
        let d = CubicMetersPerRadian::new(lpm * LPM / RATED / 0.95);
        self.net.add(Pump::new(Node::REFERENCE, to, d, 0.9, 0.05, Pascals::from_bar(RELIEF), RATED))
    }

    fn relief(&mut self, at: Node, bar: f64, lpm: f64) {
        let rated = CubicMetersPerSecond::new(lpm * LPM);
        self.net.add(Relief::new(at, Node::REFERENCE, Pascals::from_bar(bar), rated));
    }
}

/// Lays the circuit, its tank the reference and its rams where they rest.
pub(super) fn lay() -> Circuit {
    let t = Node::REFERENCE;
    let mut l = Laying { net: Network::default(), volumes: Vec::new() };
    let [p, first, bank, signal, pilot] = [0.5, 0.1, 0.4, 0.05, 0.1].map(|v| l.node(v));
    let pumps = [l.pump(p, FLOW), l.pump(pilot, PILOT.0)];
    l.relief(p, RELIEF, FLOW);
    l.relief(pilot, PILOT.1, PILOT.0);
    let spring = Pascals::from_bar(FIRST);
    let priority = l.net.add(PriorityValve::new([p, first, bank, signal], spring, mm2(110.0), OIL));
    // The steering unit: closed in its centre, its meter as wide as passes STEERS at the priority valve's spring.
    let wide = SectionalValve::centre_for(CubicMetersPerSecond::new(STEERS * LPM), spring, OIL);
    let [left, right] = [0.2, 0.2].map(|v| l.node(v));
    let unit = SectionalValve::new([t, t, first, t, left, right], wide, SquareMeters::new(1e-9), OIL).blocked();
    let steering = l.net.add(unit);
    for side in [left, right] {
        l.net.add(Check::new(side, signal, Pascals::from_bar(0.2), CubicMetersPerSecond::new(LPM)));
    }
    l.net.add(Orifice::new(signal, t, mm2(0.1), OIL));
    // The bank: its passage through four sections to the tank.
    let ports: [[Node; 2]; 4] = [0; 4].map(|_| [0.3, 0.3].map(|v| l.node(v)));
    let [lift, bucket, leg, breaker] = ports;
    let [n1, n2, n3] = [0.05; 3].map(|v| l.node(v));
    let passage = SectionalValve::centre_for(CubicMetersPerSecond::new(FLOW * LPM), Pascals::from_bar(3.0), OIL);
    let mut section = |[c, n]: [Node; 2], [a, b]: [Node; 2], area: f64, kind: Function| {
        let v = SectionalValve::new([c, n, bank, t, a, b], mm2(area), passage, OIL).blocked().checked();
        let valve = l.net.add(match kind {
            Function::Lift => v.floating(),
            Function::Bucket => v.regenerative(),
            Function::Leg | Function::Breaker => v,
        });
        let caps = [0.02, 0.02].map(|v| l.node(v));
        let reducers = caps.map(|cap| l.net.add(Reducer::new([pilot, cap, t], mm2(8.0), OIL)));
        let [starts, ends] = [CAPS.1, CAPS.2].map(Pascals::from_bar);
        let caps = l.net.add(SpoolCaps::new(caps, CubicMeters::new(1e-3 * CAPS.0), starts, ends));
        Section { valve, reducers, caps }
    };
    let sections = [
        section([bank, n1], lift, 35.0, Function::Lift),
        section([n1, n2], bucket, 60.0, Function::Bucket),
        section([n2, n3], leg, 25.0, Function::Leg),
        section([n3, t], breaker, 60.0, Function::Breaker),
    ];
    let [lifts, legs] = [0.1, 0.1].map(|v| l.node(v));
    let trip = CubicMetersPerSecond::new(TRIP * LPM);
    let guard = l.net.add(BurstValve::new([lifts, lift[0]], trip, Pascals::from_bar(6.0), OIL));
    let burst = l.net.add(Orifice::new(lift[0], t, SquareMeters::ZERO, OIL));
    let check = l.net.add(PilotCheck::new([leg[0], legs, leg[1]], 4.0, mm2(25.0), OIL));
    let tool = l.node(0.2);
    let coupling = l.net.add(QuickCoupling::new([breaker[0], tool], mm2(COUPLING.0), mm2(COUPLING.1), OIL));
    let hammer = l.net.add(HydraulicHammer::new([tool, t], BreakerSpec::LIGHT));
    let rams = [
        l.ram([left, right], [0.063, 0.032, 0.40], 900.0, 0.20),
        l.ram([lifts, lift[1]], [0.115, 0.060, 0.80], 5_000.0, 0.05),
        l.ram([bucket[0], bucket[1]], [0.100, 0.055, 0.70], 1_200.0, 0.10),
        l.ram([legs, leg[1]], [0.100, 0.050, 0.60], 2_500.0, 0.05),
    ];
    let gauges = [p, bank, lifts, legs, tool];
    let (net, volumes) = (l.net, l.volumes);
    Circuit { net, pumps, priority, steering, sections, rams, guard, check, hammer, coupling, burst, volumes, gauges }
}

/// Turning at `rate`, rad/s.
pub(super) fn turning(rate: f64) -> kn_net::PortMotion {
    kn_net::PortMotion::Turning { angle: kn_units::Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}
