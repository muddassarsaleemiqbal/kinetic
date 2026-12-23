//! The wiring of a trailer's electric brakes (`docs/catalogue/towing.md`, `brake_controller_electric`): the controller's share of the car's battery, a long thin
//! wire down the car and the drawbar, a plug, and the magnets side by side at its end; and on the trailer a small battery of its own, which a pin pulled out by a lanyard puts across them
//! when the trailer comes off.
//!
//! Four magnets of 3.2 Ω take 15 A at 12 V. Ten metres of 2.5 mm² there and as much back are 0.14 Ω and lose 2 V of it, and with those a quarter of the brake; 0.75 mm² loses two fifths of the volts.

use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_dc::{Battery, Chopper, Resistor, Switch};
use kn_units::{Amps, Coulombs, Kelvin, Meters, Ohms, SquareMeters};

use super::magnet::MagnetSpec;

/// Copper's resistivity at 20 °C, Ω·m (IEC 60028).
const RHO: f64 = 1.7241e-8;
/// The controller's own resistance, Ω, and the breakaway battery's, with what it holds, A·h (the catalogue's 5; its resistance an estimate).
const CONTROLLER: f64 = 0.03;
const OWN: (f64, f64) = (0.03, 5.0);

/// A trailer's brake wiring on a car's network.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct BrakeLead {
    controller: Handle<Chopper>,
    plug: Handle<Switch>,
    pin: Handle<Switch>,
    battery: Handle<Battery>,
    coils: Vec<Handle<Resistor>>,
    spec: MagnetSpec,
}

impl BrakeLead {
    /// From `supply` on `net` by `wire`, its length one way and its copper's section, to `count` magnets of `spec`.
    pub fn lay(
        net: &mut Network<f64>,
        supply: Node,
        (length, section): (Meters, SquareMeters),
        (spec, count): (MagnetSpec, usize),
    ) -> Self {
        let [out, far, magnets, own] = [(); 4].map(|()| net.node(Domain::Electric));
        let earth = Node::REFERENCE;
        let controller = net.add(Chopper::new([supply, earth], [out, earth], Ohms::new(CONTROLLER)));
        let there = 2.0 * RHO * length.value() / section.value();
        net.add(Resistor::new(out, far, Ohms::new(there)));
        let plug = net.add(Switch::new(far, magnets));
        let pin = net.add(Switch::new(own, magnets));
        let (inside, holds) = OWN;
        let battery = net.add(Battery::lead_acid(own, earth, 6, Ohms::new(inside), Coulombs::from_amp_hours(holds)));
        let coils = (0..count).map(|_| net.add(Resistor::new(magnets, earth, spec.cold))).collect();
        let lead = Self { controller, plug, pin, battery, coils, spec };
        lead.set(net, 0.0, true);
        lead
    }

    /// Before the network's step: the controller gives `duty` of the battery's voltage, and the trailer is still `coupled` or has pulled its plug and its pin.
    pub fn set(&self, net: &mut Network<f64>, duty: f64, coupled: bool) {
        if let Some(c) = net.get_mut(self.controller) {
            c.set_duty(duty);
        }
        for (switch, closed) in [(self.plug, coupled), (self.pin, !coupled)] {
            if let Some(s) = net.get_mut(switch) {
                s.closed = closed;
            }
        }
    }

    /// Its `n`th coil as warm as `coil`.
    pub fn warm(&self, net: &mut Network<f64>, n: usize, coil: Kelvin) {
        if let Some(r) = self.coils.get(n).and_then(|c| net.get_mut(*c)) {
            r.set_resistance(self.spec.warm(coil));
        }
    }

    /// What its `n`th magnet took over the last step.
    #[must_use]
    pub fn current(&self, net: &Network<f64>, n: usize) -> Amps {
        self.coils.get(n).and_then(|c| net.get(*c)).map_or(Amps::ZERO, Resistor::current)
    }

    /// The trailer's own battery's charge, 0 to 1.
    #[must_use]
    pub fn charge(&self, net: &Network<f64>) -> f64 {
        net.get(self.battery).map_or(0.0, Battery::state_of_charge)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_units::Seconds;

    /// 12.72 V through 0.006 + 0.03 Ω, the wire's `2 · 0.0172 · 10 / A` and four coils of 3.2 Ω side by side: 3.27 A each by 2.5 mm² and 2.1 A by 0.5 mm². Half the duty gives half
    /// of it. Pulled off, its own battery gives them 3.8 A each and is flat in 20 minutes.
    #[test]
    fn thin_wire_starves_them_and_a_pulled_pin_feeds_them() {
        let amps = |section: f64, duty: f64, coupled: bool| {
            let mut net = Network::<f64>::default();
            let supply = net.node(Domain::Electric);
            net.add(Battery::lead_acid(supply, Node::REFERENCE, 6, Ohms::new(0.006), Coulombs::from_amp_hours(70.0)));
            let wire = (Meters::new(10.0), SquareMeters::new(section * 1e-6));
            let lead = BrakeLead::lay(&mut net, supply, wire, (MagnetSpec::twelve_inch(), 4));
            lead.set(&mut net, duty, coupled);
            net.step(Seconds::new(0.01)).unwrap();
            let first = lead.current(&net, 3).value();
            for _ in 0..1_200 {
                net.step(Seconds::new(1.0)).unwrap();
            }
            (first, lead.charge(&net))
        };
        let hand = |section: f64| 12.72 / (0.036 + 2.0 * RHO * 10.0 / (section * 1e-6) + 0.8) / 4.0;
        for section in [2.5, 0.5] {
            let (got, _) = amps(section, 1.0, true);
            assert!((got / hand(section) - 1.0).abs() < 0.01, "{got} of {}", hand(section));
        }
        assert!(amps(0.5, 1.0, true).0 < 0.65 * amps(2.5, 1.0, true).0);
        assert!((amps(2.5, 0.5, true).0 / amps(2.5, 1.0, true).0 - 0.5).abs() < 0.01);
        let (own, left) = amps(2.5, 0.0, false);
        assert!((own - 12.72 / 0.83 / 4.0).abs() < 0.05 && left < 0.1, "{own} {left}");
    }
}
