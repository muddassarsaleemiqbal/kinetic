//! A point machine on a switch, its motor fed from 60 lead-acid cells through a reversing bridge of four contacts as its
//! circuits ask (`rail.md` §6.2).

use kn_net_core::{Domain, Handle, Network as Circuits, Node, Settings};
use kn_net_dc::{Battery, DcMotor, Switch as Contact};
use kn_rail::creep::Railhead;
use kn_rail_network::{Event, Leg, SwitchId, SwitchState};
use kn_units::{Coulombs, Henries, Newtons, Ohms, Seconds, VoltSecondsPerRadian};

use super::climb::table;
use super::switch::{LEG, facing, trailing};
use super::wagon::placed;
use crate::PointMachine;

const H: f64 = 1.0 / 240.0;

/// The machine, its circuits and its bridge: two contacts that feed it to reverse, then two to normal.
struct Points {
    circuits: Circuits<f64>,
    machine: PointMachine<DcMotor>,
    motor: Handle<DcMotor>,
    bridge: [Handle<Contact>; 4],
    /// The largest current it has drawn, A.
    drew: f64,
}

/// A 700 W motor: 1 V s/rad and 15 Ω, so 8 A as it starts and 2 to 3 A as it runs, as an S 700 K's.
fn points(switch: SwitchId, drag: f64) -> Points {
    let mut circuits = Circuits::<f64>::new(Settings::default());
    let [plus, a, b] = [(); 3].map(|()| circuits.node(Domain::Electric));
    let zero = Node::REFERENCE;
    circuits.add(Battery::lead_acid(plus, zero, 60, Ohms::new(0.2), Coulombs::from_amp_hours(100.0)));
    let k = VoltSecondsPerRadian::new(1.0);
    let motor = circuits.add(DcMotor::new(a, b, k, Ohms::new(15.0), Henries::new(0.05)));
    let bridge = [(plus, a), (b, zero), (plus, b), (a, zero)].map(|(m, n)| circuits.add(Contact::new(m, n)));
    Points { circuits, machine: PointMachine::new(switch, motor, Newtons::new(drag)), motor, bridge, drew: 0.0 }
}

impl Points {
    /// One step of it on `network`.
    fn step(&mut self, network: &mut kn_rail_network::Network) {
        let feed = self.machine.feed(network);
        for (k, contact) in self.bridge.into_iter().enumerate() {
            self.circuits.get_mut(contact).unwrap().closed = if k < 2 { feed > 0.0 } else { feed < 0.0 };
        }
        self.circuits.solve(Seconds::new(H)).unwrap();
        assert!(self.machine.step(&mut self.circuits, network, Seconds::new(H)));
        self.circuits.commit();
        self.drew = self.drew.max(self.circuits.get(self.motor).unwrap().current().value().abs());
    }

    /// Orders it to `leg` and steps it until its circuits leave it alone; how long that took, s.
    fn throw(&mut self, network: &mut kn_rail_network::Network, leg: Leg) -> f64 {
        self.machine.throw(leg);
        let mut t = 0.0;
        while self.machine.feed(network) != 0.0 {
            self.step(network);
            t += H;
        }
        t
    }
}

/// It throws the switch over and proves it in about the S 700 K's 5 s for a 150 mm stroke, drawing 8 A as it starts, and
/// back again, half as much more as it is reversed; while the blades move no contact proves them.
#[test]
fn a_point_machine_throws_its_switch_and_proves_it() {
    let (mut network, _, _, id) = trailing(SwitchState::Normal);
    let mut p = points(id, 2_500.0);
    assert_eq!(p.machine.proved(&network), Some(Leg::Normal));
    p.machine.throw(Leg::Reverse);
    for _ in 0..500 {
        p.step(&mut network);
    }
    assert!(matches!(network.switch(id).unwrap().state, SwitchState::Moving(_)));
    assert_eq!(p.machine.proved(&network), None);
    let over = 500.0 * H + p.throw(&mut network, Leg::Reverse);
    assert_eq!(p.machine.proved(&network), Some(Leg::Reverse));
    let back = p.throw(&mut network, Leg::Normal);
    println!("over in {over:.2} s, back in {back:.2} s, drawing {:.1} A at most", p.drew);
    assert!((over - 5.0).abs() < 0.75 && (back - over).abs() < 0.1, "{over} s, {back} s");
    assert!(p.drew > 6.0 && p.drew < 16.5, "{} A", p.drew);
    assert_eq!(network.switch(id).unwrap().state, SwitchState::Normal);
}

/// A stone between blade and stock rail holds the blades 40 % over. The clutch slips, the machine gives up after its ten
/// seconds, and a wagon that comes to the toe is derailed there. Thrown back, it frees the stone, and goes over whole.
#[test]
fn a_stone_in_the_blades_leaves_the_switch_open_for_the_next_wagon() {
    let (network, approach, id) = facing();
    let mut w = placed(table(), (network, approach), (0.0, 0.0), 8.0, Railhead::Dry);
    let mut p = points(id, 2_500.0);
    p.machine.stone = Some(0.4);
    let tried = p.throw(&mut w.network, Leg::Reverse);
    assert!(tried > 9.9 && tried < 10.1, "{tried} s");
    let SwitchState::Moving(at) = w.network.switch(id).unwrap().state else { panic!("it was thrown") };
    assert!((at - 0.4).abs() < 1e-3, "{at}");
    let mut cleared = w.network.clone();
    while w.along() < LEG + 2.0 {
        w.step();
    }
    assert!(w.sets.first().unwrap().derailed());
    assert_eq!(w.sets.first().unwrap().event(), Some(Event::Split(id)));
    p.throw(&mut cleared, Leg::Normal);
    assert_eq!(p.machine.proved(&cleared), Some(Leg::Normal));
    p.machine.stone = None;
    p.throw(&mut cleared, Leg::Reverse);
    assert_eq!(p.machine.proved(&cleared), Some(Leg::Reverse));
}

/// Blades rusted to their chairs drag with more than its clutch holds, so they stay where they are; and blades a train
/// has bent it moves without ever proving them.
#[test]
fn rusted_or_bent_blades_are_never_proved() {
    let (mut network, _, _, id) = trailing(SwitchState::Normal);
    let mut p = points(id, 6_000.0);
    p.throw(&mut network, Leg::Reverse);
    assert!(p.machine.bar().value() < 1e-9);
    let mut p = points(id, 2_500.0);
    network.damage(id);
    p.throw(&mut network, Leg::Reverse);
    assert!(p.machine.bar().value() > 0.21);
    assert_eq!((p.machine.proved(&network), network.switch(id).unwrap().state), (None, SwitchState::Damaged));
}
