//! The VFD behind bench 3's motor: its supply, its DC link, its law and what holds its output back.

use core::f64::consts::PI;

use kn_electric_machine::drive::dc_link::{DcLink, Feed};
use kn_electric_machine::drive::limit::CurrentLimit;
use kn_electric_machine::drive::vf::{SlipCompensation, VfLaw};
use kn_math::Complex;
use kn_net::ac::{Rectifier, Source};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Amps, Farads, Henries, Hertz, NewtonMeters, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use super::{DT, FULL_LOAD, FULL_SLIP, LOWEST, PHASE, StarterReading};
use crate::machines::specs::OMEGA_50;

/// Its boost, V, line to line (an estimate of a fan drive's setting).
const BOOST: f64 = 20.0;
/// Its efficiency from its DC link to the motor (an estimate for a 15 kW drive), its link's capacitance and its
/// rectifier's commutation resistance (estimates).
const EFFICIENCY: f64 = 0.97;
const LINK: f64 = 2e-3;
const RECTIFIER: f64 = 0.05;
/// AC-04's full-load torque, N·m, by which it knows its motor's slip, and the filter on that, s.
const FULL_TORQUE: f64 = 82.367;
const SLIP_LAG: f64 = 0.1;

/// The drive.
pub(super) struct Vfd {
    link: DcLink,
    law: VfLaw,
    front: Front,
    slip: Option<SlipCompensation>,
    /// Its current limit and overload trip.
    pub(super) limit: CurrentLimit,
}

impl Vfd {
    /// Rated at AC-04's full-load current.
    pub(super) fn new() -> Self {
        let link = DcLink::new(
            Farads::new(LINK),
            Feed::Rectifier(Volts::new(400.0), Ohms::new(RECTIFIER)),
            Volts::new(800.0),
            Volts::new(1.35 * 400.0),
        );
        Self {
            link,
            law: VfLaw { rated: Volts::new(400.0), base: Hertz::new(50.0), boost: Volts::new(BOOST) },
            front: Front::new(),
            slip: None,
            limit: CurrentLimit::new(Amps::new(FULL_LOAD)),
        }
    }

    /// Has it make up the motor's slip, or stop, and says which.
    pub(super) fn compensate(&mut self) -> bool {
        self.slip = match self.slip {
            Some(_) => None,
            None => Some(SlipCompensation::new(
                Hertz::new(50.0 * FULL_SLIP),
                NewtonMeters::new(FULL_TORQUE),
                2.0,
                Seconds::new(SLIP_LAG),
            )),
        };
        self.slip.is_some()
    }

    /// Its frequency, Hz, and its voltage, V line to line, for `set` Hz, the motor having given `torque` N·m over the last
    /// step, `was`.
    pub(super) fn output(&mut self, set: f64, torque: f64, was: &StarterReading) -> (f64, f64) {
        let dt = Seconds::new(DT);
        let mut hertz = set;
        if let Some(slip) = &mut self.slip {
            // The power across the gap is the field's torque at the field's speed.
            let now = was.hertz.max(LOWEST);
            let across = Watts::new(torque * PI * now);
            hertz = slip.output(Hertz::new(hertz), (across, Hertz::new(now)), dt).value().max(LOWEST);
        }
        let (out, share) = self.limit.output((Hertz::new(hertz), Hertz::new(LOWEST)), Amps::new(was.amps), dt);
        (out.value(), share * self.law.voltage(out).value())
    }

    /// Steps its supply side, its motor having taken `power` W; the power and the largest line current it drew.
    pub(super) fn feed(&mut self, power: f64) -> (f64, f64) {
        self.front.step(&mut self.link, power / EFFICIENCY)
    }
}

/// The VFD's supply side: the 400 V line and the rectifier that draws from it.
struct Front {
    net: Network<Complex>,
    rectifier: Handle<Rectifier>,
}

impl Front {
    fn new() -> Self {
        let mut net = Network::<Complex>::default();
        let [a, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        let supply = [a, b, c, Node::REFERENCE];
        net.add(Source::balanced(supply, Volts::new(PHASE), 0.0, Ohms::new(1e-6), Henries::new(1e-9)));
        net.set_frequency(RadiansPerSecond::new(OMEGA_50));
        let rectifier = net.add(Rectifier::new([a, b, c], Volts::new(400.0)));
        Self { net, rectifier }
    }

    /// Steps `link` drawing `power`, fed from the supply's voltage now, and the supply giving what the link took.
    /// Returns the power and the largest line current it drew.
    fn step(&mut self, link: &mut DcLink, power: f64) -> (f64, f64) {
        let dt = Seconds::new(DT);
        if let Some(r) = self.net.get(self.rectifier) {
            link.feed = Feed::Rectifier(r.line_voltage(), Ohms::new(RECTIFIER));
        }
        link.step(Watts::new(power), dt);
        if let Some(r) = self.net.get_mut(self.rectifier) {
            r.set_power(link.fed());
        }
        if self.net.step(dt).is_err() {
            return (0.0, 0.0);
        }
        self.net.get(self.rectifier).map_or((0.0, 0.0), |r| (r.input().re, r.line_current().value()))
    }
}
