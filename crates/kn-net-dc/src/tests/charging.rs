//! A DC fast charger on a battery of 350 V behind 0.1 Ω, its contactors a switch of 1 mΩ, against hand figures.

use kn_units::{Amps, Kelvin, Ohms, Seconds, Volts};

use crate::fast_charger::{FastCharger, Rating, Request, Stage, Trouble};
use crate::{Resistor, Switch};
use kn_net_core::{Domain, Handle, Network, Node, Norton, NortonEquivalent};

struct Car {
    net: Network<f64>,
    charger: Handle<FastCharger>,
    contactors: Handle<Switch>,
    asks: Request,
}

fn car(rating: Rating, asks: (f64, f64)) -> Car {
    let mut net = Network::<f64>::default();
    let [plug, pack] = [net.node(Domain::Electric), net.node(Domain::Electric)];
    let charger = net.add(FastCharger::new([plug, Node::REFERENCE], rating));
    let contactors = net.add(Switch::new(plug, pack));
    let battery = net.add(Norton::new(&[pack, Node::REFERENCE]));
    net.get_mut(battery).unwrap().set(NortonEquivalent::thevenin(350.0, 0.1).unwrap());
    net.add(Resistor::new(plug, Node::REFERENCE, Ohms::new(1e7)));
    let asks = Request {
        volts: Volts::new(asks.0),
        amps: Amps::new(asks.1),
        battery: Volts::new(350.0),
        insulation: Ohms::new(1e6),
    };
    net.get_mut(charger).unwrap().plug();
    Car { net, charger, contactors, asks }
}

impl Car {
    fn runs(&mut self, seconds: f64) -> &FastCharger {
        let dt = 1.0 / 240.0;
        let mut time = 0.0;
        while time < seconds {
            let asks = self.asks;
            self.net.get_mut(self.charger).unwrap().hears(Some(asks));
            self.net.step(Seconds::new(dt)).unwrap();
            let closes = self.net.get(self.charger).unwrap().closes();
            self.net.get_mut(self.contactors).unwrap().closed = closes;
            time += dt;
        }
        self.net.get(self.charger).unwrap()
    }
}

/// It tries the insulation for 5 s with nothing on the car, brings its side up, then climbs at 20 A/s to the 200 A asked
/// for, at `350 + 200 · 0.101` = 370.2 V. A shop's 50 kW gives `P / V`: 137 A. Asked for no more than 355 V it holds that, and
/// 45 A go in. Stopped, it is down in 2 s, under 60 V within another, and only then lets the plug go.
#[test]
fn it_checks_climbs_and_gives_the_least_of_its_limits() {
    let mut a = car(Rating::MOTORWAY, (400.0, 200.0));
    let (volts, amps) = a.runs(4.5).gives();
    assert!(amps.value() < 1.0 && (volts.value() - 500.0).abs() < 5.0, "{volts:?} {amps:?}");
    assert!((a.runs(5.5).gives().1.value() - 95.0).abs() < 12.0);
    let (volts, amps) = a.runs(10.0).gives();
    assert!((amps.value() - 200.0).abs() < 0.1 && (volts.value() - 370.2).abs() < 0.01, "{volts:?} {amps:?}");
    assert!(!a.net.get_mut(a.charger).unwrap().unplug());
    a.net.get_mut(a.charger).unwrap().stop();
    a.runs(3.0);
    let free = a.net.get_mut(a.charger).unwrap();
    assert!(free.unplug() && free.stage() == Stage::Idle);
    let amps = car(Rating { amps: Amps::new(250.0), ..Rating::SHOP }, (400.0, 200.0)).runs(20.0).gives().1.value();
    let hand = (-350.0 + f64::sqrt(350.0 * 350.0 + 4.0 * 0.101 * 50e3)) / 0.202;
    assert!((amps / hand - 1.0).abs() < 1e-3, "{amps} against {hand}");
    let amps = car(Rating::MOTORWAY, (355.0, 200.0)).runs(20.0).gives().1.value();
    assert!((amps / (5.0 / 0.111) - 1.0).abs() < 0.01, "{amps}");
}

/// Worn to 0.4 mΩ, a pin at 500 A would settle 91 K over the air: the charger turns down so that it stays under 90 °C. Wet
/// insulation of 20 kΩ stops it before it has given anything, and a car that falls silent, at once.
#[test]
fn it_spares_its_pins_and_stops_on_a_fault() {
    let mut a = car(Rating::MOTORWAY, (480.0, 500.0));
    a.net.get_mut(a.charger).unwrap().pins = Ohms::new(4e-4);
    a.net.get_mut(a.charger).unwrap().air = Kelvin::from_celsius(25.0).unwrap();
    let early = a.runs(40.0).gives().1.value();
    let late = a.runs(1500.0);
    let (hot, amps) = (late.hottest_pin().value() - 273.15, late.gives().1.value());
    assert!(early > 499.0 && amps < 470.0 && hot > 78.0 && hot < 90.0, "{early} A, then {amps} A at {hot}");
    assert!((hot - 25.0 - amps * amps * 4e-4 / 1.1).abs() < 1.0);
    let mut wet = car(Rating::MOTORWAY, (400.0, 200.0));
    wet.asks.insulation = Ohms::new(20e3);
    assert_eq!(wet.runs(6.0).stage(), Stage::Failed(Trouble::Insulation));
    let mut mute = car(Rating::MOTORWAY, (400.0, 200.0));
    mute.runs(20.0);
    mute.net.get_mut(mute.charger).unwrap().hears(None);
    for _ in 0..2 {
        mute.net.step(Seconds::new(1.0 / 240.0)).unwrap();
    }
    let left = mute.net.get(mute.charger).unwrap();
    assert!(left.stage() == Stage::Failed(Trouble::Silent) && left.gives().1.value() < 1e-9);
}
