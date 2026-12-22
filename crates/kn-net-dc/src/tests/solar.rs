//! A module against its own data sheet and the sky's other days, and a charge controller finding its best point.

use kn_units::{Amps, Coulombs, Kelvin, Ohms, Seconds, Volts, Watts, WattsPerSquareMeter};

use super::close;
use crate::{Battery, Inverter, Panel, PanelSpec, Resistor, Tracker};
use kn_net_core::{Domain, Network, Node};

const DT: Seconds = Seconds::new(1.0 / 240.0);

fn sun(w: f64) -> WattsPerSquareMeter {
    WattsPerSquareMeter::new(w)
}

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap()
}

/// The best of `panel`'s power over its voltages, W, and where, V.
fn best(panel: &Panel) -> (f64, f64) {
    let power = |n: u32| {
        let v = 0.01 * f64::from(n);
        (v * panel.gives(Volts::new(v)).value(), v)
    };
    (0..10_000).map(power).fold((0.0, 0.0), |a, b| if b.0 > a.0 { b } else { a })
}

/// At 1000 W/m² and 25 °C the 400 W module gives its data sheet's points: 12.5 A shorted, 41 V open, 400 W at 34 V (to a
/// hundredth of its voltage). At −15 °C its open circuit stands `−40 K · −0.26 %/K` = 10.4 % higher, and at 60 °C it gives
/// about 0.35 %/K less power; in a fifth of the light, a fifth of the current and a little less voltage.
#[test]
fn a_module_follows_its_data_sheet() {
    let spec = PanelSpec::mono_400();
    let mut panel = Panel::new(Node::REFERENCE, Node::REFERENCE, spec, 1.0);
    let mut in_sun = |light: f64, t: f64| {
        panel.shine(sun(light), celsius(t));
        let (power, at) = best(&panel);
        (panel.gives(Volts::ZERO).value(), panel.open().value(), power, at)
    };
    let (short, open, power, at) = in_sun(1000.0, 25.0);
    assert!(close(short, 12.5, 1e-3) && close(open, 41.0, 1e-3) && close(power, 400.0, 5e-3), "{short} {open} {power}");
    assert!((at - 34.0).abs() < 0.7, "{at}");
    let cold = in_sun(1000.0, -15.0).1;
    assert!(close(cold, 41.0 * 1.104, 0.01), "{cold}");
    let falls = (1.0 - in_sun(1000.0, 60.0).2 / power) / 35.0;
    assert!((0.0025..0.0045).contains(&falls), "{falls} a kelvin");
    let (dim, low, ..) = in_sun(200.0, 25.0);
    assert!(close(dim, 2.5, 1e-3) && low < open && low > 0.9 * open, "{dim} {low}");
    assert!(in_sun(0.0, 25.0).2 == 0.0);
}

/// Two modules on a controller charging a 24 V bank: it finds their best point to 1 % within ten seconds, follows it as a
/// cloud comes over, and the bank gets 96 % of what they give.
#[test]
fn a_controller_finds_the_most_the_panels_have() {
    let mut net = Network::<f64>::default();
    let (string, bank) = (net.node(Domain::Electric), net.node(Domain::Electric));
    let panel = net.add(Panel::new(string, Node::REFERENCE, PanelSpec::mono_400(), 2.0));
    let limits = (Volts::new(28.8), Amps::new(40.0));
    let earth = Node::REFERENCE;
    let tracker = net.add(Tracker::new([string, earth], [bank, earth], 0.96, limits, Volts::new(150.0)));
    net.add(Battery::lead_acid(bank, Node::REFERENCE, 12, Ohms::new(0.01), Coulombs::from_amp_hours(200.0)));
    for (light, warm) in [(800.0, 45.0), (250.0, 28.0)] {
        net.get_mut(panel).unwrap().shine(sun(light), celsius(warm));
        for _ in 0..2_400 {
            net.step(DT).unwrap();
        }
        let most = 2.0
            * best(&{
                let mut one = Panel::new(Node::REFERENCE, Node::REFERENCE, PanelSpec::mono_400(), 1.0);
                one.shine(sun(light), celsius(warm));
                one
            })
            .0;
        let (taken, out) = (net.get(tracker).unwrap().taken().value(), net.get(tracker).unwrap().gives().value());
        assert!(taken > 0.99 * most, "{taken} W of {most}");
        assert!(close(out * net.potential(bank), 0.96 * taken, 0.01), "{out} A");
    }
}

/// A string that is safe in summer breaks its controller on a bright winter morning: four modules open at 164 V are over
/// 150 V as it is, three at 123 V are not, and at −40 °C theirs is 144 V, still under.
#[test]
fn too_long_a_string_breaks_the_controller() {
    let broken = |modules: f64, t: f64| {
        let mut net = Network::<f64>::default();
        let (string, bank) = (net.node(Domain::Electric), net.node(Domain::Electric));
        let panel = net.add(Panel::new(string, Node::REFERENCE, PanelSpec::mono_400(), modules));
        net.get_mut(panel).unwrap().shine(sun(1000.0), celsius(t));
        let limits = (Volts::new(28.8), Amps::new(40.0));
        let ends = ([string, Node::REFERENCE], [bank, Node::REFERENCE]);
        // Its input waits at its open circuit until it starts.
        let tracker = net.add(Tracker::new(ends.0, ends.1, 0.96, limits, Volts::new(150.0)).waiting());
        net.add(Resistor::new(bank, Node::REFERENCE, Ohms::new(1.0)));
        net.step(DT).unwrap();
        net.get(tracker).unwrap().broken()
    };
    assert!(broken(4.0, 25.0) && !broken(3.0, 25.0) && !broken(3.0, -40.0));
}

/// An inverter draws its load's power over its efficiency and its idle, and a flat bank switches it off.
#[test]
fn an_inverter_draws_its_load_and_cuts_off() {
    let run = |volts_each: u8| {
        let mut net = Network::<f64>::default();
        let bank = net.node(Domain::Electric);
        let hours = Coulombs::from_amp_hours(200.0);
        net.add(Battery::lead_acid(bank, Node::REFERENCE, volts_each, Ohms::new(0.005), hours));
        let cut = (Volts::new(21.0), Volts::new(24.0));
        let volts = Volts::new(25.0);
        let inverter = net.add(Inverter::new([bank, Node::REFERENCE], 0.9, Watts::new(15.0), cut, volts));
        net.get_mut(inverter).unwrap().set_load(Watts::new(900.0));
        for _ in 0..240 {
            net.step(DT).unwrap();
        }
        (net.get(inverter).unwrap().draws().value() * net.potential(bank), net.get(inverter).unwrap().on())
    };
    let ((draws, on), (none, off)) = (run(12), run(9));
    assert!(on && close(draws, 1015.0, 1e-3), "{draws} W");
    assert!(!off && none == 0.0, "{none} W");
}
