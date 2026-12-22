//! The VFD behind bench 3's motor: its supply, its DC link, its law and what holds its output back.

use core::f64::consts::PI;

use kn_electric_machine::drive::dc_link::{DcLink, Feed};
use kn_electric_machine::drive::limit::CurrentLimit;
use kn_electric_machine::drive::vf::{SlipCompensation, VfLaw};
use kn_math::Complex;
use kn_net::ac::{Rectifier, Source};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Amps, Farads, Henries, Hertz, NewtonMeters, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use super::{DT, LOWEST, PHASE, Rated, StarterReading};
use crate::machines::specs::OMEGA_50;

/// Its boost: this many times what the motor's stator drops at its rated current (an estimate, under the drive's 1.5 times rated
/// current, which a stator without its field would else draw at once and never leave).
const BOOST: f64 = 1.4;
/// Its efficiency from its DC link to the motor (an estimate for a 15 kW drive), its link's capacitance and its
/// rectifier's commutation resistance (estimates).
const EFFICIENCY: f64 = 0.97;
const LINK: f64 = 2e-3;
const RECTIFIER: f64 = 0.05;
/// The filter on the torque by which it knows its motor's slip, s.
const SLIP_LAG: f64 = 0.1;

/// The drive.
pub(super) struct Vfd {
    link: DcLink,
    law: VfLaw,
    front: Front,
    slip: Option<SlipCompensation>,
    /// The slip and the torque of its motor at full load, as its plate has them.
    plate: (f64, f64),
    /// Its current limit and overload trip.
    pub(super) limit: CurrentLimit,
}

impl Vfd {
    /// A drive set for the motor `rated`.
    pub(super) fn new(rated: &Rated) -> Self {
        let link = DcLink::new(
            Farads::new(LINK),
            Feed::Rectifier(Volts::new(400.0), Ohms::new(RECTIFIER)),
            Volts::new(800.0),
            Volts::new(1.35 * 400.0),
        );
        let drop = 1.732_050_807_568_877_2 * rated.amps * rated.circuit.r1.value();
        Self {
            link,
            law: VfLaw { rated: Volts::new(400.0), base: Hertz::new(50.0), boost: Volts::new(BOOST * drop) },
            front: Front::new(),
            slip: None,
            plate: (rated.slip, rated.torque),
            limit: CurrentLimit::new(Amps::new(rated.amps)),
        }
    }

    /// Has it make up the motor's slip, or stop, and says which.
    pub(super) fn compensate(&mut self) -> bool {
        let (slip, torque) = self.plate;
        self.slip = match self.slip {
            Some(_) => None,
            None => Some(SlipCompensation::new(
                Hertz::new(50.0 * slip),
                NewtonMeters::new(torque),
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
