//! A level crossing's barrier on its own 24 V power pack (`world-places-validator.md` §7.1), which fails with its arm down.
//!
//! - **Down is what it does alone.** The boom's counterweight leaves it a little too heavy. Oil under a ram holds it up, shut in by a solenoid valve that is open unless current holds it shut.
//!   Take the current away, by the crossing's order, a cut wire or a dead battery, and the arm comes down on its own weight, as fast as its throttle lets the oil out, and
//!   settles on a cushion.
//! - **Up takes the pump:** a permanent-magnet motor and a 1 cm³ pump, for as long as the arm is short of its stop.
//! - **The battery** behind the mains rectifier keeps the coil, the lamps and the pump going when the mains fail, for the night and more; as it runs down its coil lets go.
//! - **The boom breaks off** at the shear pins at its root when something drives through it ([`Barrier::snap`]); the ram is left with the stump.

use kn_net::dc::{Battery, DcMachine, Resistor, Switch};
use kn_net::fluid::{Check, Cushion, Cylinder, HYDRAULIC_OIL as OIL, Orifice, Pump, Relief, Volume};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, Meters, Ohms, Pascals, Radians,
    RadiansPerSecond, Seconds, SquareMeters, VoltSecondsPerRadian,
};

use super::ram::Ram;

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// The boom: its length from its pivot, m, and its mass, kg; and the share of its weight that its counterweight carries.
pub const BOOM: (f64, f64) = (4.6, 40.0);
const BALANCED: f64 = 0.7;
/// The counterweight's and the bracket's inertia about the pivot, kg·m².
const HEAVY: f64 = 60.0;
/// How far up it stands from level, rad: 82°, within the 5 to 10° off upright that the Irish guidelines give.
pub const UP: f64 = 1.431;
/// The ram's arm at the pivot, bore and rod, m.
const ARM: f64 = 0.15;
const RAM: (f64, f64) = (0.040, 0.025);
/// What the pivot and the ram's seals rub, N·s/m at the rod.
const RUBS: f64 = 800.0;
/// The pump, cm³ a turn, its relief valve, bar, and the motor's and pump's inertia, kg·m².
const PUMP: f64 = 1.0;
const RELIEF: f64 = 60.0;
const INERTIA: f64 = 4e-4;
/// The motor: V·s, Ω.
const MOTOR: (f64, f64) = (0.09, 0.35);
/// The valve's throttle and the cushion's spear and own throttle, mm² and m.
const DOWN: f64 = 1.55;
const SPEAR: (f64, f64) = (0.03, 0.36);
/// The battery, Ah and Ω; what the rectifier gives it on the mains, V behind Ω; the coil, Ω, and the voltage it lets its valve go at.
const BATTERY: (f64, f64) = (100.0, 0.02);
const COIL: (f64, f64) = (30.0, 16.0);
/// The lamps and the bells, Ω as one, and the crossing's own relays.
const LAMPS: f64 = 4.0;
const RELAYS: f64 = 60.0;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BarrierReading {
    /// Its boom's angle up from level, rad, and how fast it goes, rad/s.
    pub boom: (f64, f64),
    /// The oil under its ram, bar.
    pub oil: f64,
    /// The battery's voltage and what it gives, A, and its charge left, 0 to 1.
    pub battery: (f64, f64, f64),
    /// The pump motor's speed, r/min.
    pub motor: f64,
    /// Whether the coil holds the valve shut.
    pub held: bool,
    /// Whether every step's networks have settled.
    pub settled: bool,
}

/// What the crossing asks of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Order {
    /// Whether its arm is to stand up.
    pub up: bool,
    /// Whether its lamps and bells are lit.
    pub lit: bool,
}

/// The barrier.
pub struct Barrier {
    wires: Network<f64>,
    battery: Handle<Battery>,
    post: Node,
    feeds: [Handle<Switch>; 3],
    motor: Handle<DcMachine>,
    oil: Network<f64>,
    pump: Handle<Pump>,
    valve: Handle<Orifice>,
    cushion: Handle<Cushion>,
    under: Node,
    ram: Ram,
    speed: f64,
    snapped: bool,
    reading: BarrierReading,
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

impl Barrier {
    /// Its arm up, or down, its battery charged to `charge`.
    #[must_use]
    pub fn new(up: bool, charge: f64) -> Self {
        let mut wires = Network::<f64>::default();
        let [post, run, coil, lamps] = [(); 4].map(|()| wires.node(Domain::Electric));
        let ground = Node::REFERENCE;
        let battery = Battery::lead_acid(post, ground, 12, Ohms::new(BATTERY.1), Coulombs::from_amp_hours(BATTERY.0));
        let battery = wires.add(battery.charged_to(charge));
        let feeds = [run, coil, lamps].map(|to| wires.add(Switch::new(post, to)));
        let motor = wires.add(DcMachine::permanent(
            run,
            ground,
            VoltSecondsPerRadian::new(MOTOR.0),
            Ohms::new(MOTOR.1),
            Henries::new(4e-4),
        ));
        for (node, ohms) in [(coil, COIL.0), (lamps, LAMPS), (post, RELAYS)] {
            wires.add(Resistor::new(node, ground, Ohms::new(ohms)));
        }
        let (oil, parts) = circuit();
        let (l, m) = BOOM;
        let inertia = m * l * l / 3.0 + HEAVY;
        let at = if up { UP * ARM } else { 0.0 };
        let ram = Ram { cylinder: parts.cylinder, mass: inertia / (ARM * ARM), stroke: UP * ARM, at, speed: 0.0 };
        let reading = BarrierReading { boom: (at / ARM, 0.0), settled: true, held: up, ..BarrierReading::default() };
        Self {
            wires,
            battery,
            post,
            feeds,
            motor,
            oil,
            pump: parts.pump,
            valve: parts.valve,
            cushion: parts.cushion,
            under: parts.under,
            ram,
            speed: 0.0,
            snapped: false,
            reading,
        }
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> BarrierReading {
        self.reading
    }

    /// Breaks the boom off at its root: what is left goes on by itself.
    pub fn snap(&mut self) {
        self.snapped = true;
        self.ram.mass = HEAVY / (ARM * ARM);
    }

    /// Whether its boom has been broken off.
    #[must_use]
    pub const fn snapped(&self) -> bool {
        self.snapped
    }

    /// Leaves it `hours` off the mains with its arm as ordered: the coil and the relays draw on the battery.
    pub fn stand(&mut self, hours: f64, order: Order) {
        for _ in 0..count(hours.max(0.0) * 60.0) {
            self.switch(order, false);
            let _ = self.wires.solve(Seconds::new(60.0));
            self.wires.commit();
        }
    }

    fn switch(&mut self, order: Order, pumps: bool) {
        for (feed, closed) in self.feeds.into_iter().zip([pumps, order.up, order.lit]) {
            if let Some(s) = self.wires.get_mut(feed) {
                s.closed = closed;
            }
        }
    }

    /// One 240 Hz step as the crossing orders it.
    pub fn step(&mut self, order: Order) {
        let dt = Seconds::new(DT);
        let volts = self.wires.potential(self.post);
        let held = order.up && (volts > COIL.1 || (volts == 0.0 && self.reading.held));
        self.switch(order, held && self.ram.at < 0.995 * self.ram.stroke);
        let mm2 = |a: f64| SquareMeters::new(1e-6 * a);
        if let Some(v) = self.oil.get_mut(self.valve) {
            v.set_area(mm2(if held { 0.0 } else { DOWN }));
        }
        if let Some(c) = self.oil.get_mut(self.cushion) {
            c.set_left(Meters::new(self.ram.at));
        }
        self.wires.set_motion(self.motor, turning(self.speed));
        self.oil.set_motion(self.pump, turning(self.speed));
        self.ram.sense(&mut self.oil);
        let settled = self.wires.solve(dt).is_ok_and(|r| r.converged) & self.oil.solve(dt).is_ok_and(|r| r.converged);
        let (mut push, mut eases) = (0.0, 0.0);
        for drive in [self.wires.drive(self.motor), self.oil.drive(self.pump)] {
            if let Some(PortDrive::Torque { torque, damping }) = drive {
                push += torque.value();
                eases += damping.value();
            }
        }
        // Its bearings and brushes rub 0.05 N·m, and its check valve keeps the oil from turning it back.
        let rubs = 0.05 / self.speed.max(1.0);
        self.speed = ((INERTIA * self.speed + DT * push) / (INERTIA + DT * (eases + rubs))).max(0.0);
        self.wires.set_motion(self.motor, turning(self.speed));
        self.oil.set_motion(self.pump, turning(self.speed));
        let (l, m) = BOOM;
        let angle = self.ram.at / ARM;
        // Without its boom, the counterweight would throw it up: the stop holds it there.
        let left = if self.snapped { -BALANCED } else { 1.0 - BALANCED };
        let weight = left * m * G * 0.5 * l * libm::cos(angle);
        self.ram.step(&mut self.oil, (-weight / ARM, RUBS), DT);
        self.wires.commit();
        self.oil.commit();
        let r = &mut self.reading;
        r.boom = (self.ram.at / ARM, self.ram.speed / ARM);
        r.oil = 1e-5 * self.oil.potential(self.under);
        if let Some(b) = self.wires.get(self.battery) {
            r.battery = (b.terminal_voltage().value(), b.current().value(), b.state_of_charge());
        }
        r.motor = self.speed * 30.0 / core::f64::consts::PI;
        r.held = held;
        r.settled &= settled;
    }
}

/// So many whole steps.
fn count(n: f64) -> u32 {
    (0..100_000).find(|k| f64::from(*k) >= n).unwrap_or(100_000)
}

struct Parts {
    pump: Handle<Pump>,
    valve: Handle<Orifice>,
    cushion: Handle<Cushion>,
    cylinder: Handle<Cylinder>,
    /// The oil the arm stands on.
    under: Node,
}

/// The pack's circuit, its tank the reference.
fn circuit() -> (Network<f64>, Parts) {
    let mut oil = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [line, under, chamber] = [(); 3].map(|()| oil.node(Domain::Hydraulic));
    for (n, litres) in [(line, 0.03), (under, 0.05)] {
        oil.add(Volume::new(n, CubicMeters::new(1e-3 * litres), OIL));
    }
    let rated = CubicMetersPerSecond::new(4.0 / 6e4);
    let size = CubicMetersPerRadian::from_cc_per_rev(PUMP);
    let pump = oil.add(Pump::new(t, line, size, 0.85, 0.1, Pascals::from_bar(RELIEF), 250.0));
    oil.add(Relief::new(line, t, Pascals::from_bar(RELIEF), rated));
    oil.add(Check::new(line, under, Pascals::from_bar(0.5), rated).seated());
    let mm2 = |a: f64| SquareMeters::new(1e-6 * a);
    let cushion = Cushion::new([chamber, under], mm2(20.0), (mm2(SPEAR.1), Meters::new(SPEAR.0)), OIL);
    let cushion = oil.add(cushion);
    let cylinder = Cylinder::new(chamber, t, Meters::new(RAM.0), Meters::new(RAM.1), Meters::new(UP * ARM), OIL);
    let cylinder = oil.add(cylinder);
    let valve = oil.add(Orifice::new(under, t, mm2(0.0), OIL));
    (oil, Parts { pump, valve, cushion, cylinder, under })
}

#[cfg(test)]
mod tests;
