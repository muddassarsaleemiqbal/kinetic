//! How the motor's supply stands to earth, and a cable that chafes through to the motor's frame (IEC 60364-4-41 §411.4 and §411.6).
//!
//! - **Earthed** (TN), as nearly every works is: the transformer's star point is joined to earth. A phase that touches the frame is a short through the protective conductor, and the
//!   short-circuit release opens within a step.
//! - **Unearthed** (IT), as a ship's, a hospital theatre's or a furnace's is: the star point hangs free but for an [`InsulationMonitor`]. The first phase to touch leaves everything running,
//!   with the star point risen to a whole phase voltage and the two sound phases at 400 V to earth, and the monitor says so. If nobody looks, the second phase to touch elsewhere is a short
//!   from phase to phase, and everything stops.

use kn_math::Complex;
use kn_net::ac::{CapacitorStar, Contactor, Fault, FaultKind, InsulationMonitor};
use kn_net::{Handle, Network, Node};
use kn_units::{Farads, Ohms, Volts};

/// A fault's way through the chafed cable, the frame and the protective conductor, Ω: 230 V drive 575 A through it.
const TOUCHES: f64 = 0.4;
/// The short-circuit release, in rated currents: a type D's least.
const RELEASES: f64 = 10.0;
/// The monitor's own impedance, Ω, the star point's voltage it calls out at, V, and what the works' cables hold to earth a phase, F.
const MONITOR: (f64, f64) = (100e3, 50.0);
const CABLES: f64 = 0.2e-6;

/// The supply's earthing and the motor's cable.
pub(super) struct Earthing {
    /// What joins the star point to earth.
    joined: Handle<Contactor>,
    monitor: Handle<InsulationMonitor>,
    /// Two of its phases, chafed one after the other.
    touches: [Handle<Fault>; 2],
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EarthReading {
    /// Whether the supply's star point is earthed.
    pub earthed: bool,
    /// How many phases touch the frame.
    pub touching: u32,
    /// The star point's voltage to earth, V, and whether the monitor calls it out.
    pub star: (f64, bool),
}

impl Earthing {
    /// Of a supply whose star point is `star`, earthed, with its `lines` before the contactor and the motor's `ends` after it.
    pub(super) fn new(net: &mut Network<Complex>, star: Node, lines: [Node; 3], ends: [Node; 3]) -> Self {
        let earth = Node::REFERENCE;
        let mut joined = Contactor::new([star, star, star, earth, earth, earth]);
        joined.close();
        let joined = net.add(joined);
        let (own, calls) = MONITOR;
        let monitor = net.add(InsulationMonitor::new([star, earth], Ohms::new(own), Volts::new(calls)));
        let [a, b, c] = lines;
        net.add(CapacitorStar::new([a, b, c, earth], Farads::new(CABLES)));
        let [a, b, c] = ends;
        let touches = [[a, b, c, earth], [b, c, a, earth]].map(|t| net.add(Fault::new(t).through(Ohms::new(TOUCHES))));
        Self { joined, monitor, touches }
    }

    /// Lifts the star point off its earth, or joins it again; and says whether it is earthed.
    pub(super) fn switch(&self, net: &mut Network<Complex>) -> bool {
        let Some(k) = net.get_mut(self.joined) else { return true };
        if k.closed() {
            k.open()
        } else {
            k.close()
        }
        k.closed()
    }

    /// One more of its phases chafes through, or, with both through, a new cable; and says how many touch.
    pub(super) fn chafe(&self, net: &mut Network<Complex>) -> u32 {
        let through = self.touching(net);
        for (n, touch) in (1..).zip(self.touches) {
            if let Some(f) = net.get_mut(touch) {
                f.kind = if through < 2 && n <= through + 1 { FaultKind::LineToEarth } else { FaultKind::None };
            }
        }
        self.touching(net)
    }

    fn touching(&self, net: &Network<Complex>) -> u32 {
        let there = |t: &&Handle<Fault>| net.get(**t).is_some_and(|f| f.kind != FaultKind::None);
        self.touches.iter().filter(there).count().try_into().unwrap_or(2)
    }

    /// Whether what goes into the frame opens the short-circuit release of a motor of `rated` A.
    pub(super) fn releases(&self, net: &Network<Complex>, rated: f64) -> bool {
        self.touches.iter().any(|t| net.get(*t).is_some_and(|f| f.currents()[0].value() > RELEASES * rated))
    }

    pub(super) fn reading(&self, net: &Network<Complex>) -> EarthReading {
        EarthReading {
            earthed: net.get(self.joined).is_some_and(Contactor::closed),
            touching: self.touching(net),
            star: net.get(self.monitor).map_or((0.0, false), |m| (m.displacement().value(), m.alarming())),
        }
    }
}
