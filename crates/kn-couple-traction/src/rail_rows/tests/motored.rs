//! The wagon with a series motor on each axle, fed by choppers from 250 cells, 530 V: its pull against its motors', the
//! energy it takes, and its wheels on a leafy rail with and without its creep control.

use kn_net_core::{Domain, Handle, Network as Circuits, Node, Settings};
use kn_net_dc::{Battery, Chopper, DcMachine, Field, Saturation};
use kn_rail::creep::Railhead;
use kn_units::{Amps, Coulombs, Henries, KilogramMetersSquared, MetersPerSecond, Ohms, Seconds, VoltSecondsPerRadian};

use super::wagon::{BODY, R0, SET, Wagon, wagon};
use crate::{Motored, SlipControl};

const H: f64 = 1.0 / 240.0;
/// The gear, what it passes on, and the rotor behind it, kg m².
const RATIO: f64 = 4.0;
const PASSES: f64 = 0.97;
const ROTOR: f64 = 4.0;
/// The motors' constant, V s/rad, the resistance of armature and field together, Ω, and the field's flux.
const K: f64 = 6.0;
const OHMS: f64 = 0.12;
const FLUX: Saturation = Saturation { saturated: 1.2, knee: Amps::new(250.0), residual: 0.02 };

struct Loco {
    wagon: Wagon,
    circuits: Circuits<f64>,
    motors: Vec<(Motored<DcMachine>, Handle<DcMachine>, Handle<Chopper>)>,
    control: Option<SlipControl>,
}

/// Standing on a rail of `head`, with creep control or without.
fn loco(speed: f64, head: Railhead, controlled: bool) -> Loco {
    let mut wagon = wagon(0.0, speed, head);
    let mut circuits = Circuits::<f64>::new(Settings::default());
    let line = circuits.node(Domain::Electric);
    circuits.add(Battery::lead_acid(line, Node::REFERENCE, 250, Ohms::new(0.01), Coulombs::from_amp_hours(1_000.0)));
    let mut motors = Vec::new();
    for set in &wagon.sets {
        let fed = circuits.node(Domain::Electric);
        let zero = Node::REFERENCE;
        let chopper = circuits.add(Chopper::new([line, zero], [fed, zero], Ohms::new(0.005)));
        let field =
            Field::Series { resistance: Ohms::new(OHMS / 3.0), inductance: Henries::new(2e-3), saturation: FLUX };
        let (r, l) = (Ohms::new(OHMS * 2.0 / 3.0), Henries::new(2e-3));
        let machine = circuits.add(DcMachine::series(fed, zero, VoltSecondsPerRadian::new(K), r, l, field));
        // Rolling up the track turns a wheelset back about its axle.
        let motored = Motored::new(machine, -RATIO, PASSES);
        assert!(motored.hang(&mut wagon.world, set, KilogramMetersSquared::new(ROTOR)));
        motors.push((motored, machine, chopper));
    }
    let control = controlled.then(|| SlipControl::new(2));
    Loco { wagon, circuits, motors, control }
}

impl Loco {
    /// Each axle's rim speed.
    fn rims(&self) -> Vec<f64> {
        let turn = |s: &crate::Wheelset| self.wagon.world.velocity(s.axle().body).unwrap().1.length();
        self.wagon.sets.iter().map(|s| turn(s) * R0).collect()
    }

    /// One step, each motor's current held to its share of `amps`.
    fn step(&mut self, amps: f64) {
        for (k, (motored, machine, chopper)) in self.motors.iter_mut().enumerate() {
            let share = self.control.as_ref().map_or(1.0, |c| c.shares()[k]);
            let current = self.circuits.get(*machine).unwrap().current().value();
            let feed = self.circuits.get_mut(*chopper).unwrap();
            feed.set_duty(feed.duty() + 2e-5 * (share * amps - current));
            motored.sense(&self.wagon.world, &mut self.circuits, &self.wagon.sets[k]);
        }
        self.circuits.solve(Seconds::new(H)).unwrap();
        for ((motored, ..), set) in self.motors.iter().zip(&self.wagon.sets) {
            assert!(motored.drive(&mut self.wagon.world, &self.circuits, set));
        }
        self.wagon.step();
        for ((motored, ..), set) in self.motors.iter().zip(&self.wagon.sets) {
            motored.settle(&self.wagon.world, &mut self.circuits, set);
        }
        self.circuits.commit();
        let rims = self.rims();
        if let Some(control) = &mut self.control {
            control.watch(rims.into_iter(), Some(MetersPerSecond::new(self.wagon.speed())), Seconds::new(H));
        }
    }
}

/// On a dry rail with 300 A in each motor the wagon gathers speed at what its motors pull: each `k Φ i n η / r`, on the
/// wagon's mass with its wheelsets' and its rotors' turning, within 1 %.
#[test]
fn a_motored_wagon_pulls_what_its_motors_do() {
    let mut l = loco(2.0, Railhead::Dry, true);
    for _ in 0..960 {
        l.step(300.0);
    }
    let from = l.wagon.speed();
    let mut amps = 0.0;
    for _ in 0..240 {
        l.step(300.0);
        amps += l.motors.iter().map(|m| l.circuits.get(m.1).unwrap().current().value()).sum::<f64>() / 480.0;
    }
    let got = l.wagon.speed() - from;
    let (flux, _) = FLUX.flux(amps);
    let pull = 2.0 * K * flux * amps * RATIO * PASSES / R0;
    let turning = 2.0 * (SET * R0 * R0 / 2.0 + ROTOR * RATIO * RATIO) / (R0 * R0);
    let hand = pull / (BODY + 2.0 * SET + turning);
    println!("{amps:.1} A, {pull:.0} N, {got:.4} m/s² against {hand:.4}");
    assert!((got / hand - 1.0).abs() < 0.01, "{got} against {hand}");
}

/// On leaves the same current asks for more than the rail gives. Left to itself each motor runs its wheels up and the wagon
/// gains little; its creep control, by its radar, holds them near the creep where the rail gives the most, and it gains more.
#[test]
fn creep_control_holds_the_wheels_on_a_leafy_rail() {
    let run = |controlled: bool| {
        let mut l = loco(5.0, Railhead::Leaves, controlled);
        let mut wild = 0.0_f64;
        for k in 0..2_400 {
            l.step(300.0);
            if k > 1_200 {
                wild = wild.max(l.rims().into_iter().fold(0.0, f64::max) - l.wagon.speed());
            }
        }
        (l.wagon.speed() - 5.0, wild)
    };
    let (free, held) = (run(false), run(true));
    println!("free {free:?}, held {held:?}");
    assert!(free.1 > 5.0 && held.1 < 1.0, "{free:?} {held:?}");
    assert!(held.0 > 1.3 * free.0, "{free:?} {held:?}");
}
