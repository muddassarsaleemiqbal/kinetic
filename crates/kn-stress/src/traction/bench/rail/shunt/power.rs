//! What drives the shunter and what throws its points: a battery of 250 cells through a chopper to a series motor on each
//! axle, and a signal box's 60 cells through a reversing bridge to the point machine's motor.

use kn_couple_traction::{Motored, PointMachine, SlipControl, Wheelset};
use kn_net_core::{Domain, Handle, Network as Circuits, Node, Settings};
use kn_net_dc::{Battery, Chopper, DcMachine, DcMotor, Field, Saturation, Switch as Contact};
use kn_physics::{JointMotion, World};
use kn_rail_network::{Leg, Network, SwitchId};
use kn_units::{
    Amps, Coulombs, Henries, KilogramMetersSquared, MetersPerSecond, Newtons, Ohms, Seconds, VoltSecondsPerRadian,
};

use crate::traction::train::profile::RADIUS;
use crate::traction::train::vehicle::Vehicle;

/// The motors' gear, what it passes on, and the rotor behind it, kg m².
pub(super) const RATIO: f64 = 4.0;
const PASSES: f64 = 0.97;
const ROTOR: f64 = 4.0;
/// The motors' constant, V s/rad, the resistances of armature and field, Ω, the inductance of each, H, and the field's
/// flux: some 130 kW each at 530 V, estimates of the class.
const K: f64 = 6.0;
const OHMS: [f64; 2] = [0.08, 0.04];
const HENRIES: f64 = 2e-3;
const FLUX: Saturation = Saturation { saturated: 1.2, knee: Amps::new(250.0), residual: 0.02 };
/// The most the driver's controller asks of a motor, A, and what it asks for each m/s the train is short of the speed asked for.
const MOST: f64 = 400.0;
const GAIN: f64 = 400.0;
/// How far a chopper's duty goes each step for each ampere its motor is off what it is asked for.
const FOLLOWS: f64 = 2e-5;
/// The reverser is thrown once the train goes slower than this, m/s, and its motors carry less than this, A.
const STILL: (f64, f64) = (0.2, 10.0);

/// What turns one axle: its gear, its motor and the chopper that feeds it.
struct Turned {
    gear: Motored<DcMachine>,
    motor: Handle<DcMachine>,
    chopper: Handle<Chopper>,
}

/// A battery locomotive's drive.
pub(super) struct Drive {
    circuits: Circuits<f64>,
    turned: Vec<Turned>,
    control: SlipControl,
    /// Whether its creep control is heeded.
    pub controlled: bool,
    /// Which way its reverser stands: 1 up the track, -1 down it.
    ways: f64,
}

impl Drive {
    /// A motor hung on each axle of `loco`, its nose on the bogie's frame where the axles turn in sprung boxes. `None` where the world
    /// has no such wheelset.
    pub fn new(world: &mut World, loco: &Vehicle) -> Option<Self> {
        let sets = &loco.sets;
        let mut circuits = Circuits::<f64>::new(Settings::default());
        let (line, zero) = (circuits.node(Domain::Electric), Node::REFERENCE);
        let charge = Coulombs::from_amp_hours(1_000.0);
        circuits.add(Battery::lead_acid(line, zero, 250, Ohms::new(0.01), charge));
        let mut turned = Vec::new();
        for set in sets {
            let fed = circuits.node(Domain::Electric);
            let chopper = circuits.add(Chopper::new([line, zero], [fed, zero], Ohms::new(0.005)));
            let ([armature, field], l) = (OHMS.map(Ohms::new), Henries::new(HENRIES));
            let field = Field::Series { resistance: field, inductance: l, saturation: FLUX };
            let motor = circuits.add(DcMachine::series(fed, zero, VoltSecondsPerRadian::new(K), armature, l, field));
            // Rolling up the track turns a wheelset back about its axle.
            let mut gear = Motored::new(motor, -RATIO, PASSES);
            if !gear.hang(world, set, KilogramMetersSquared::new(ROTOR)) {
                return None;
            }
            let frame = loco.frames.get(turned.len() * loco.frames.len() / sets.len().max(1)).copied()?;
            if !loco.boxes.is_empty() && !gear.nose(world, set, frame) {
                return None;
            }
            turned.push(Turned { gear, motor, chopper });
        }
        let control = SlipControl::new(sets.len());
        Some(Self { circuits, turned, control, controlled: true, ways: 1.0 })
    }

    /// Each motor's current.
    pub fn amps(&self) -> impl Iterator<Item = f64> {
        self.turned.iter().filter_map(|t| Some(self.circuits.get(t.motor)?.current().value()))
    }

    /// Before the world's step: feeds each motor for the train to go at `asked`, m/s, down the track where it is negative
    /// and not at all where it is nothing, and puts their torques on their wheelsets. False where the circuits won't solve.
    pub fn push(&mut self, world: &mut World, sets: &[Wheelset], (asked, speed): (f64, f64), time: Seconds) -> bool {
        let busy = self.amps().fold(0.0, |m: f64, i| m.max(i.abs()));
        if asked * self.ways < 0.0 && speed.abs() < STILL.0 && busy < STILL.1 {
            self.ways = -self.ways;
            self.turned.iter_mut().for_each(|t| t.gear.reverse());
        }
        let short = if asked * self.ways > 0.0 { (asked - speed) * self.ways } else { 0.0 };
        let wants = (GAIN * short).clamp(0.0, MOST);
        let shares = self.control.shares().iter().copied();
        for ((t, set), share) in self.turned.iter_mut().zip(sets).zip(shares) {
            let share = if self.controlled { share } else { 1.0 };
            let carries = self.circuits.get(t.motor).map_or(0.0, |m| m.current().value());
            if let Some(chopper) = self.circuits.get_mut(t.chopper) {
                let duty = chopper.duty() + FOLLOWS * (share * wants - carries);
                chopper.set_duty(if wants > 0.0 { duty } else { 0.0 });
            }
            t.gear.sense(world, &mut self.circuits, set);
        }
        self.circuits.solve(time).is_ok()
            && self.turned.iter().zip(sets).all(|(t, set)| t.gear.drive(world, &self.circuits, set))
    }

    /// After the world's step: tells the motors how they turned and the creep control how the wheels ran over the ground,
    /// which its radar sees go by at `speed`, m/s.
    pub fn settle(&mut self, world: &World, sets: &[Wheelset], speed: f64, time: Seconds) {
        for (t, set) in self.turned.iter().zip(sets) {
            t.gear.settle(world, &mut self.circuits, set);
        }
        self.circuits.commit();
        self.control.watch(rims(world, sets), Some(MetersPerSecond::new(speed)), time);
    }

    /// How far each motor's shaft has turned with its wheelset, rad, and how fast it turns, rad/s, both about its axle.
    pub fn shafts(world: &World, sets: &[Wheelset]) -> Vec<[f64; 2]> {
        let turn = |set: &Wheelset| match world.joint_motion(set.axle().hinge)? {
            JointMotion::Turning { angle, rate } => Some([-RATIO * angle.value(), -RATIO * rate.value()]),
            JointMotion::Sliding { .. } => None,
        };
        sets.iter().filter_map(turn).collect()
    }
}

/// How fast each wheelset's rims run, m/s.
pub(super) fn rims<'a>(world: &'a World, sets: &'a [Wheelset]) -> impl Iterator<Item = f64> + Clone + 'a {
    sets.iter().map(|s| world.velocity(s.axle().body).map_or(0.0, |v| v.1.length()) * RADIUS)
}

/// The turnout's machine, and the bridge of contacts that feeds it: two to reverse, then two to normal.
pub(super) struct Points {
    circuits: Circuits<f64>,
    pub machine: PointMachine<DcMotor>,
    motor: Handle<DcMotor>,
    bridge: [Handle<Contact>; 4],
}

impl Points {
    /// A 700 W machine on `switch`, its blades dragging on greased chairs with 2.5 kN.
    pub fn new(switch: SwitchId) -> Self {
        let mut circuits = Circuits::<f64>::new(Settings::default());
        let [plus, a, b] = [(); 3].map(|()| circuits.node(Domain::Electric));
        let zero = Node::REFERENCE;
        circuits.add(Battery::lead_acid(plus, zero, 60, Ohms::new(0.2), Coulombs::from_amp_hours(100.0)));
        let k = VoltSecondsPerRadian::new(1.0);
        let motor = circuits.add(DcMotor::new(a, b, k, Ohms::new(15.0), Henries::new(0.05)));
        let bridge = [(plus, a), (b, zero), (plus, b), (a, zero)].map(|(m, n)| circuits.add(Contact::new(m, n)));
        Self { circuits, machine: PointMachine::new(switch, motor, Newtons::new(2_500.0)), motor, bridge }
    }

    /// Orders the blades over to the other route, or back from where they are.
    pub fn throw(&mut self, reverse: bool) {
        self.machine.throw(if reverse { Leg::Reverse } else { Leg::Normal });
    }

    /// Its motor's current.
    pub fn amps(&self) -> f64 {
        self.circuits.get(self.motor).map_or(0.0, |m| m.current().value())
    }

    /// One step of it on `network`. False where its circuits won't solve.
    pub fn step(&mut self, network: &mut Network, time: Seconds) -> bool {
        let feed = self.machine.feed(network);
        let [over, out, back, home] = self.bridge;
        for (contact, closed) in [(over, feed > 0.0), (out, feed > 0.0), (back, feed < 0.0), (home, feed < 0.0)] {
            if let Some(contact) = self.circuits.get_mut(contact) {
                contact.closed = closed;
            }
        }
        let fine = self.circuits.solve(time).is_ok() && self.machine.step(&mut self.circuits, network, time);
        self.circuits.commit();
        fine
    }
}
