//! A controller and a time relay on a 24 V rail.

use kn_net_control::{Kind, Program};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_units::{Coulombs, Ohms, Seconds, Volts};

use crate::{Battery, LogicUnit, Resistor, Switch, TimeRelay};

const DT: Seconds = Seconds::new(1.0 / 240.0);

struct Rail {
    net: Network<f64>,
    supply: Handle<Switch>,
    button: Handle<Switch>,
    unit: Handle<LogicUnit>,
    lamp: Node,
    time: f64,
}

/// Two batteries' 25 V through a switch, a button on `I0`, and a lamp of 5 W on `Q0`.
fn rail(program: &str) -> Rail {
    let mut net = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [battery, rail, input, lamp] = [(); 4].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(battery, t, 12, Ohms::new(0.05), Coulombs::new(36e3)));
    let mut switch = |a: Node, b: Node, closed: bool| {
        let mut s = Switch::new(a, b);
        s.closed = closed;
        net.add(s)
    };
    let (supply, button) = (switch(battery, rail, true), switch(rail, input, false));
    let program = Program::read(program).unwrap();
    let unit = net.add(LogicUnit::new([rail, t], program, &[input], &[[rail, lamp]]));
    net.add(Resistor::new(lamp, t, Ohms::new(115.0)));
    Rail { net, supply, button, unit, lamp, time: 0.0 }
}

impl Rail {
    fn run(&mut self, seconds: f64) {
        while self.time < seconds - 1e-9 {
            self.net.step(DT).unwrap();
            self.time += DT.value();
        }
    }

    fn lit(&self) -> bool {
        self.net.potential(self.lamp) > 20.0
    }

    fn set(&mut self, which: Handle<Switch>, closed: bool) {
        self.net.get_mut(which).unwrap().closed = closed;
    }
}

/// It starts in a second and a half; its button's rung closes its contact, and 25 V light the lamp. Its rail gone for a moment it
/// forgets the latch, and starts again with the lamp out.
#[test]
fn a_controller_runs_on_its_rail() {
    let mut r = rail("LD I0\nS M0\nLD M0\nST Q0");
    r.set(r.button, true);
    r.run(1.0);
    assert!(!r.net.get(r.unit).unwrap().runs() && !r.lit());
    r.run(2.0);
    assert!(r.lit() && r.net.get(r.unit).unwrap().input(0));
    r.set(r.button, false);
    r.run(3.0);
    assert!(r.lit(), "latched");
    r.set(r.supply, false);
    r.run(3.1);
    r.set(r.supply, true);
    r.run(6.0);
    let unit = r.net.get(r.unit).unwrap();
    assert!(unit.runs() && !unit.output(0) && !r.lit(), "it forgot");
}

/// An input half way up stays as it was: 10 V neither turns it on nor off.
#[test]
fn an_input_between_its_levels_stays() {
    for (first, stays) in [(24.0, true), (0.0, false)] {
        let mut net = Network::<f64>::default();
        let t = Node::REFERENCE;
        let [rail, input] = [(); 2].map(|()| net.node(Domain::Electric));
        net.add(Battery::lead_acid(rail, t, 12, Ohms::new(0.05), Coulombs::new(36e3)));
        let program = Program::read("LD I0\nST Q0").unwrap();
        let unit = net.add(LogicUnit::new([rail, t], program, &[input], &[]));
        // A pull-up and a pull-down that hold the input at `first`, and then at 10 V.
        let up = net.add(Resistor::new(rail, input, Ohms::new(if first > 0.0 { 1.0 } else { 1e9 })));
        net.add(Resistor::new(input, t, Ohms::new(1e3)));
        for k in 0..960 {
            if k == 480 {
                net.get_mut(up).unwrap().set_resistance(Ohms::new(1_340.0));
            }
            net.step(DT).unwrap();
        }
        let volts = net.potential(input);
        assert!((9.0..12.0).contains(&volts), "{volts}");
        assert_eq!(net.get(unit).unwrap().input(0), stays);
    }
}

/// A time relay of half a second on 24 V closes its contact half a second after it is fed, and opens with its supply.
#[test]
fn a_time_relay_waits() {
    let mut net = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [battery, coil, out] = [(); 3].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(battery, t, 12, Ohms::new(0.05), Coulombs::new(36e3)));
    let mut s = Switch::new(battery, coil);
    s.closed = false;
    let s = net.add(s);
    let k = net.add(TimeRelay::new([coil, t, battery, out], Volts::new(24.0), Kind::OnDelay, Seconds::new(0.5)));
    net.add(Resistor::new(out, t, Ohms::new(100.0)));
    net.add(Resistor::new(coil, t, Ohms::new(1e4)));
    let mut closes = None;
    for step in 0..480 {
        net.get_mut(s).unwrap().closed = (120..420).contains(&step);
        net.step(DT).unwrap();
        if closes.is_none() && net.get(k).unwrap().closed() {
            closes = Some(step);
        }
    }
    assert_eq!(closes, Some(239), "120 steps from the first with its coil fed");
    assert!(!net.get(k).unwrap().closed() && net.potential(out) < 0.1);
}
