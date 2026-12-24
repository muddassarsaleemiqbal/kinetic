//! MKR-05: a 2,000 kg twin-axle trailer's electric brakes: four 4 Ω magnets at the end of 9 m of 4 mm² and a seven-pin plug,
//! and the little battery that holds them on if the trailer breaks away.

use kn_net_core::{Domain, Handle, Network, Node, Norton, NortonEquivalent};
use kn_net_dc::Resistor;
use kn_storage::lead_acid::cell;
use kn_storage::pack::{Pack, Thermal};
use kn_units::{Coulombs, JoulesPerKelvin, Kelvin, Ohms, Seconds, WattsPerKelvin};

use super::close;
use crate::PackLink;

/// 4 mm² copper out and back over `length`, by IEC 60028's 1.7241 × 10⁻⁸ Ω m.
fn copper(length: f64) -> f64 {
    1.7241e-8 * 2.0 * length / 4e-6
}

/// Four magnets of 4 Ω side by side from `at` to earth.
fn magnets(net: &mut Network<f64>, at: Node) -> [Handle<Resistor>; 4] {
    core::array::from_fn(|_| net.add(Resistor::new(at, Node::REFERENCE, Ohms::new(4.0))))
}

/// The amperes four magnets draw from `volts` behind `ohms` of wire and plug, and the volts left at them.
fn brakes(volts: f64, ohms: f64) -> (f64, f64) {
    let mut net = Network::<f64>::default();
    let [tow, at] = core::array::from_fn(|_| net.node(Domain::Electric));
    let source = net.add(Norton::new(&[tow, Node::REFERENCE]));
    net.get_mut(source).unwrap().set(NortonEquivalent::thevenin(volts, 1e-6).unwrap());
    net.add(Resistor::new(tow, at, Ohms::new(ohms)));
    let magnets = magnets(&mut net, at);
    net.step(Seconds::new(1.0 / 240.0)).unwrap();
    let total = magnets.iter().map(|&m| net.get(m).unwrap().current().value()).sum();
    (total, net.potential(at))
}

/// Full brake from the tow car's 13.8 V: 77.6 mΩ of copper and 50 mΩ of plug leave 12.24 A and 12.24 V at the magnets (1 %).
/// At 2,000 N a wheel for 3 A that is 8.16 kN, 4.08 m/s², and 60.5 m from 80 km/h (5 %). In 1.5 mm² the same brakes get a
/// tenth less, and take 7 m more road.
#[test]
fn mkr_05_the_wire_sets_how_the_trailer_stops() {
    let stop = |amps: f64| {
        let (mut v, mut x, dt) = (80.0 / 3.6, 0.0, 1.0 / 240.0);
        while v > 0.0 {
            v -= 2000.0 * amps / 3.0 / 2000.0 * dt;
            x += v.max(0.0) * dt;
        }
        x
    };
    let (amps, volts) = brakes(13.8, copper(9.0) + 0.050);
    let road = stop(amps);
    let (thin, _) = brakes(13.8, copper(9.0) * 4.0 / 1.5 + 0.050);
    println!("{amps:.2} A, {volts:.2} V, {road:.1} m; in 1.5 mm² {thin:.2} A and {:.1} m", stop(thin));
    assert!(close(copper(9.0), 0.0776, 0.01) && close(amps, 12.24, 0.01) && close(volts, 12.24, 0.01));
    assert!(close(road, 60.5, 0.05), "{road} m");
    assert!((0.88..0.92).contains(&(thin / amps)) && stop(thin) > road + 5.0, "{thin} A");
}

/// Broken away, on its own 7 Ah battery (30 mΩ, Peukert 1.15) and 4 m of the same wire: 12.03 A from 12.6 V (1 % of what
/// its own rest voltage drives), for `20 h (0.35 / 12.03)^1.15` = 20.5 minutes (5 %), past the quarter of an hour that 49
/// CFR §393.43(d) asks.
#[test]
fn mkr_05_a_runaway_trailer_holds_its_brakes_for_twenty_minutes() {
    let spec = cell(Coulombs::from_amp_hours(7.0), 1.15, Ohms::new(0.030 / 6.0)).unwrap();
    let thermal = Thermal {
        heat_capacity: JoulesPerKelvin::new(400.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(0.5),
        coolant: Kelvin::from_celsius(25.0).unwrap(),
    };
    let mut pack = Pack::new(spec, 6, thermal);
    let mut net = Network::<f64>::default();
    let [post, at] = core::array::from_fn(|_| net.node(Domain::Electric));
    let battery = PackLink::new(&mut net, post, Node::REFERENCE);
    net.add(Resistor::new(post, at, Ohms::new(copper(4.0) / 2.0)));
    magnets(&mut net, at);
    let dt = Seconds::new(0.1);
    let (mut t, mut first, mut charge) = (0.0, 0.0, 0.0);
    // Until the magnets fall under 9 V: 2.25 A each, three quarters of their rating.
    loop {
        battery.before(&mut net, &mut pack, dt);
        net.step(dt).unwrap();
        let reading = battery.after(&net, &mut pack, dt);
        if t == 0.0 {
            first = reading.current.value();
        }
        if net.potential(at) < 9.0 {
            break;
        }
        t += dt.value();
        charge += reading.current.value() * dt.value() / 3600.0;
        assert!(t < 7200.0);
    }
    let mean = charge * 3600.0 / t;
    println!("{first:.2} A at first, {mean:.2} A on average, for {:.1} min, {charge:.2} Ah", t / 60.0);
    let peukert = 20.0 * 60.0 * libm::pow(0.35 / mean, 1.15);
    assert!(close(first, 12.03, 0.02), "{first} A");
    assert!(close(t / 60.0, peukert, 0.05) && t > 15.0 * 60.0, "{} min, Peukert {peukert}", t / 60.0);
}
