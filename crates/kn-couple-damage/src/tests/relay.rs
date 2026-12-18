//! WR-08 in the network: a relay switching a 30 A lamp load erodes by Holm's law and its contact resistance rises in
//! the circuit; closing into a dead short welds it, and it stays closed with its coil off.

use kn_net_core::{Domain, Network, Settings};
use kn_net_dc::{Battery, Relay, Resistor, Switch};
use kn_units::{Amps, Coulombs, Ohms, Seconds};
use kn_wear::{Contact, Load};

use super::close;
use crate::RelayWear;

const STEP: Seconds = Seconds::new(1e-3);

struct Rig {
    net: Network<f64>,
    coil: kn_net_core::Handle<Switch>,
    load: kn_net_core::Handle<Resistor>,
    relay: kn_net_core::Handle<Relay>,
    wear: RelayWear,
}

/// A 12 V battery, a switch feeding a 40 A automotive relay's coil, and its contact feeding `load`.
fn rig(load: Ohms) -> Rig {
    let mut net = Network::<f64>::new(Settings::default());
    let reference = kn_net_core::Node::REFERENCE;
    let (positive, coil_in, lamp) =
        (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Battery::lead_acid(positive, reference, 6, Ohms::new(5e-3), Coulombs::from_amp_hours(70.0)));
    let coil = net.add(Switch::new(positive, coil_in));
    let relay = net.add(Relay::automotive([coil_in, reference, positive, lamp]));
    let load = net.add(Resistor::new(lamp, reference, load));
    let wear = RelayWear::new(Contact::relay(Amps::new(40.0)), Load::Resistive, relay);
    Rig { net, coil, load, relay, wear }
}

impl Rig {
    fn run(&mut self, on: bool, steps: u32) -> bool {
        if let Some(coil) = self.net.get_mut(self.coil) {
            coil.closed = on;
        }
        let mut welded = false;
        for _ in 0..steps {
            self.net.step(STEP).ok();
            welded |= self.wear.sample(&mut self.net);
        }
        welded
    }
}

/// A hundred on-off cycles of a 0.42 Ω load (about 30 A) erode the contacts 2 × 100 × (I/40)^1.6 / 100,000, within
/// 1 %, and the relay carries the eroded contact's resistance.
#[test]
fn wr_08_a_switching_relay_erodes_and_its_resistance_rises_in_the_circuit() {
    let mut rig = rig(Ohms::new(0.42));
    let mut current = 0.0;
    for _ in 0..100 {
        rig.run(true, 50);
        current = rig.net.get(rig.load).map_or(0.0, |load| load.current().value());
        rig.run(false, 50);
    }
    assert!(current > 25.0 && current < 35.0, "load current {current} A");
    let hand = 200.0 * libm::pow(current / 40.0, 1.6) / 1e5;
    assert!(close(rig.wear.contact.eroded(), hand, 1e-2), "eroded {}", rig.wear.contact.eroded());
    let carried = rig.net.get(rig.relay).map_or(0.0, |relay| relay.contact().value());
    assert!(close(carried, rig.wear.contact.resistance().value(), 1e-12));
}

/// Closing into a 30 mΩ dead short draws far past the 160 A making capacity: the contacts weld, and with the coil
/// switched off the relay stays closed and the short stays fed.
#[test]
fn wr_08_closing_into_a_dead_short_welds_the_relay_shut() {
    let mut rig = rig(Ohms::new(0.03));
    assert!(rig.run(true, 50), "closing into the short welds");
    rig.run(false, 100);
    let relay = rig.net.get(rig.relay);
    assert!(relay.is_some_and(|relay| relay.closed() && relay.welded()));
    let short = rig.net.get(rig.load).map_or(0.0, |load| load.current().value());
    assert!(short > 160.0, "the short still carries {short} A");
}
