//! Bench 4's tail lift (`docs/catalogue/hydraulics.md`'s `power_pack_hydraulic`; `PLAN.md` §23.1): a 12 V hydraulic power pack that lifts a
//! tonne on a truck's tail from the truck's own battery.
//!
//! - **The pack:** a 2 kW series motor behind its contactor, a 2.1 cm³ pump, a relief valve at 190 bar, a check valve that holds the load, and a
//!   solenoid valve that lets it down through a compensated throttle, as fast empty as loaded.
//! - **It draws some 200 A,** so an old thin cable takes a volt or two off it and slows the lift, and a flat battery drops its contactor out.
//!   Then there is a **hand pump**, 8 cm³ a stroke, as fast as the person at it can keep giving 100 W.
//! - **Its motor is rated for minutes:** lift after lift heats its winding until its thermal switch opens.
//! - **Its cylinders are cushioned** at the bottom, so the platform settles on the road instead of dropping onto it.
//! - **Its lowering valve** is a spool: held up under load over a night in dirty oil, silt packs round it ([`kn_wear::Silt`]) and the solenoid
//!   no longer moves it.

use core::f64::consts::PI;

use kn_couple_machines::MotorHeat;
use kn_electric_machine::thermal::{Bodies, Cooling, InsulationClass, MachineHeat};
use kn_net::dc::{Battery, DcMachine, Field, Resistor, Saturation, Solenoid, SolenoidSpec, Switch};
use kn_net::fluid::{Check, Compensator, Cushion, Cylinder, HYDRAULIC_OIL as OIL, Orifice, Pump, Relief, Volume};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, JoulesPerKelvin, Kelvin,
    Kilograms, Meters, Newtons, Ohms, Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters, VoltSecondsPerRadian,
    Volts, WattsPerKelvin,
};
use kn_wear::{Dirt, Silt};

use super::ram::Ram;

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// The pump's size, cm³ a turn, its relief valve, bar, and the oil in its tank, L.
const PUMP: f64 = 2.1;
const RELIEF: f64 = 190.0;
const TANK: f64 = 8.0;
/// The motor's armature with the pump's gears, kg·m².
const INERTIA: f64 = 0.003;
/// The truck's battery, Ah and Ω.
const BATTERY: (f64, f64) = (100.0, 0.004);
/// Its cable there and back, Ω: 35 mm², and 16 mm² with a green lug.
const CABLE: (f64, f64) = (0.004, 0.022);
/// The two cylinders as one: its bore and stroke, m; and how many times as far the platform goes as its rod.
const RAM: (f64, f64) = (0.070_7, 0.185);
const LEVER: f64 = 6.0;
/// The platform, kg, and what its hinges rub, N·s/m at the rods.
const PLATFORM: f64 = 150.0;
const RUBS: f64 = 4_000.0;
/// Its cushion's spear, m, and throttle, mm².
const SPEAR: (f64, f64) = (0.018, 0.28);
/// The lowering valve's throttle, mm², and what its compensator holds over that, bar.
const DOWN: (f64, f64) = (3.6, 6.0);
/// The solenoid's push on the lowering spool and its return spring's, N.
const SOLENOID: f64 = 60.0;
const RETURNS: f64 = 20.0;
/// The hand pump: a stroke, cm³, strokes a second at the most, and what a person keeps giving, W.
const HAND: (f64, f64, f64) = (8.0, 0.8, 100.0);
/// The thermal switch opens and closes again at, °C.
const THERMAL: (f64, f64) = (150.0, 90.0);

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TailLiftReading {
    /// Time, s.
    pub time: f64,
    /// The platform's height, m, and speed, m/s, up.
    pub platform: (f64, f64),
    /// The battery's voltage, the motor's own, and its current.
    pub volts: (f64, f64, f64),
    /// The motor's speed, r/min, and winding, °C, and whether its thermal switch is open.
    pub motor: (f64, f64, bool),
    /// The pump's line and the cylinders', bar.
    pub oil: (f64, f64),
    /// Whether the lowering valve is open, and what the silt round its spool holds it with, N.
    pub valve: (bool, f64),
    /// The battery's charge left, 0 to 1.
    pub charge: f64,
    /// How fast the platform last came down onto the road, m/s.
    pub landed: f64,
    /// Whether every step's networks have settled.
    pub settled: bool,
}

/// The tail lift.
pub struct TailLift {
    wires: Network<f64>,
    battery: Handle<Battery>,
    cable: Handle<Resistor>,
    key: Handle<Switch>,
    motor: Handle<DcMachine>,
    lead: Node,
    heat: MotorHeat<DcMachine>,
    oil: Network<f64>,
    pumps: [Handle<Pump>; 2],
    valve: Handle<Orifice>,
    cushion: Handle<Cushion>,
    ends: [Node; 2],
    ram: Ram,
    load: f64,
    button: f64,
    pumping: bool,
    open: bool,
    tripped: bool,
    old: bool,
    speed: f64,
    dirt: Dirt,
    silt: Silt,
    reading: TailLiftReading,
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

/// A 2 kW series motor of a pack's kind, flat out at some 210 A on 11 V (estimates of the class).
fn series(positive: Node) -> DcMachine {
    let field = Field::Series {
        resistance: Ohms::new(0.003),
        inductance: Henries::new(1e-4),
        saturation: Saturation { saturated: 1.0, knee: Amps::new(170.0), residual: 0.05 },
    };
    let k = VoltSecondsPerRadian::new(0.035);
    DcMachine::series(positive, Node::REFERENCE, k, Ohms::new(0.005), Henries::new(1e-4), field)
        .with_brushes(Volts::new(1.0), Amps::new(20.0))
}

/// Its heat: 6 kg, no fan (estimates that make it a motor for two and a half minutes at a time, as packs are rated).
fn warmth(ambient: Kelvin) -> MachineHeat {
    let bodies = Bodies {
        winding: JoulesPerKelvin::new(450.0),
        frame: Some((JoulesPerKelvin::new(2_500.0), WattsPerKelvin::new(3.0))),
        rotor: None,
    };
    let cooling = Cooling {
        natural: WattsPerKelvin::new(1.2),
        fan: WattsPerKelvin::new(0.0),
        rated_speed: RadiansPerSecond::new(260.0),
    };
    MachineHeat::new(bodies, cooling, InsulationClass::H, InsulationClass::H, ambient)
}

impl TailLift {
    /// The lift on the road with `load` kg on it, its battery charged to `charge`. `None` if a part cannot be built.
    #[must_use]
    pub fn new(load: f64, charge: f64) -> Option<Self> {
        let mut wires = Network::<f64>::default();
        let [post, live, turned, lead] = [(); 4].map(|()| wires.node(Domain::Electric));
        let battery =
            Battery::lead_acid(post, Node::REFERENCE, 6, Ohms::new(BATTERY.1), Coulombs::from_amp_hours(BATTERY.0));
        let battery = wires.add(battery.charged_to(charge));
        let cable = wires.add(Resistor::new(post, live, Ohms::new(CABLE.0)));
        let key = wires.add(Switch::new(live, turned));
        wires.add(Solenoid::new([live, turned, lead, Node::REFERENCE], SolenoidSpec::heavy()));
        let motor = wires.add(series(lead));
        let heat = MotorHeat::new(warmth(Kelvin::from_celsius(15.0)?), motor, None);
        let (oil, parts) = circuit();
        let load = load.max(0.0);
        let mass = (PLATFORM + load) * LEVER * LEVER;
        let ram = Ram { cylinder: parts.cylinder, mass, stroke: RAM.1, at: 0.0, speed: 0.0 };
        let charge = charge.clamp(0.0, 1.0);
        Some(Self {
            wires,
            battery,
            cable,
            key,
            motor,
            lead,
            heat,
            oil,
            pumps: parts.pumps,
            valve: parts.valve,
            cushion: parts.cushion,
            ends: parts.ends,
            ram,
            load,
            button: 0.0,
            pumping: false,
            open: false,
            tripped: false,
            old: false,
            speed: 0.0,
            dirt: Dirt::CLEAN,
            silt: Silt::default(),
            reading: TailLiftReading { settled: true, charge, ..TailLiftReading::default() },
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> TailLiftReading {
        self.reading
    }

    /// Its load, kg.
    #[must_use]
    pub const fn load(&self) -> f64 {
        self.load
    }

    /// The button: 1 up, −1 down, 0 let go.
    pub const fn press(&mut self, button: f64) {
        self.button = button.clamp(-1.0, 1.0);
    }

    /// Which way its button is pressed.
    #[must_use]
    pub const fn button(&self) -> f64 {
        self.button
    }

    /// Someone works its hand pump, or stops; says which.
    pub const fn pump(&mut self) -> bool {
        self.pumping = !self.pumping;
        self.pumping
    }

    /// Puts its old thin cable on, or the right one; says whether it is the old one.
    pub fn swap_cable(&mut self) -> bool {
        self.old = !self.old;
        if let Some(r) = self.wires.get_mut(self.cable) {
            r.set_resistance(Ohms::new(if self.old { CABLE.1 } else { CABLE.0 }));
        }
        self.old
    }

    /// Drops `dust` into its tank.
    pub fn spill(&mut self, dust: Kilograms) {
        self.dirt.stir(dust, CubicMeters::new(1e-3 * TANK));
    }

    /// Leaves it as it stands for `time`, its button let go: its motor cools and the silt packs round its valve.
    pub fn leave(&mut self, time: Seconds) {
        self.press(0.0);
        self.pumping = false;
        self.run(3.0);
        let minutes = (time.value() / 60.0).max(0.0);
        let mut left = minutes;
        while left > 0.0 {
            let dt = Seconds::new(60.0 * left.min(1.0));
            self.heat.step(&mut self.wires, dt);
            self.silt.stand(&self.dirt, Pascals::new(self.oil.potential(self.ends[1])), dt);
            left -= 1.0;
        }
        self.step();
    }

    /// Whether the lowering valve's spool moves where it is asked to.
    fn valve(&mut self, held: Pascals) {
        let asked = self.button < 0.0;
        let push = if asked { SOLENOID - RETURNS } else { RETURNS };
        if asked != self.open && self.silt.push(Newtons::new(push)) {
            self.open = asked;
        } else if asked == self.open {
            self.silt.stand(&self.dirt, held, Seconds::new(DT));
        }
        if let Some(v) = self.oil.get_mut(self.valve) {
            v.set_area(SquareMeters::new(if self.open { 1e-6 * DOWN.0 } else { 0.0 }));
        }
    }

    /// The hand pump's speed for the coming step, rad/s of its crank, a stroke a turn: as fast as the arm goes, or as its power lets it.
    fn arm(&self) -> f64 {
        let most = 2.0 * PI * HAND.1;
        let against = self.oil.potential(self.ends[1]).max(0.0) * 1e-6 * HAND.0 / (2.0 * PI);
        if self.pumping { most.min(HAND.2 / against.max(1e-3)) } else { 0.0 }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        let hot = self.heat.heat().winding().to_celsius();
        self.tripped = hot > if self.tripped { THERMAL.1 } else { THERMAL.0 };
        if let Some(k) = self.wires.get_mut(self.key) {
            k.closed = self.button > 0.0 && !self.tripped;
        }
        self.valve(Pascals::new(self.oil.potential(self.ends[1])));
        let hand = self.arm();
        self.wires.set_motion(self.motor, turning(self.speed));
        self.oil.set_motion(self.pumps[0], turning(self.speed));
        self.oil.set_motion(self.pumps[1], turning(hand));
        if let Some(c) = self.oil.get_mut(self.cushion) {
            c.set_left(Meters::new(self.ram.at));
        }
        self.ram.sense(&mut self.oil);
        let settled = self.wires.solve(dt).is_ok_and(|r| r.converged) & self.oil.solve(dt).is_ok_and(|r| r.converged);
        let (mut push, mut eases) = (0.0, 0.0);
        for drive in [self.wires.drive(self.motor), self.oil.drive(self.pumps[0])] {
            if let Some(PortDrive::Torque { torque, damping }) = drive {
                push += torque.value();
                eases += damping.value();
            }
        }
        // Its gears and brushes rub 0.15 N·m, and it does not turn back on its own oil: its check valve holds that.
        let rubs = 0.15 / self.speed.max(1.0);
        self.speed = ((INERTIA * self.speed + DT * push) / (INERTIA + DT * (eases + rubs))).max(0.0);
        self.wires.set_motion(self.motor, turning(self.speed));
        self.oil.set_motion(self.pumps[0], turning(self.speed));
        let falls = self.ram.speed;
        let weight = (PLATFORM + self.load) * G * LEVER;
        self.ram.step(&mut self.oil, (-weight, RUBS), DT);
        if self.ram.at <= 0.0 && falls < -1e-4 && self.reading.platform.0 > 0.0 {
            self.reading.landed = -falls * LEVER;
        }
        self.wires.commit();
        self.oil.commit();
        self.heat.step(&mut self.wires, dt);
        let bar = |n: Node| 1e-5 * self.oil.potential(n);
        let r = &mut self.reading;
        r.time += DT;
        r.settled &= settled;
        r.platform = (self.ram.at * LEVER, self.ram.speed * LEVER);
        if let Some(b) = self.wires.get(self.battery) {
            r.volts = (b.terminal_voltage().value(), self.wires.potential(self.lead), b.current().value());
            r.charge = b.state_of_charge();
        }
        r.motor = (self.speed * 30.0 / PI, self.heat.heat().winding().to_celsius(), self.tripped);
        r.oil = (bar(self.ends[0]), bar(self.ends[1]));
        r.valve = (self.open, self.silt.holds().value());
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

struct Parts {
    pumps: [Handle<Pump>; 2],
    valve: Handle<Orifice>,
    cushion: Handle<Cushion>,
    cylinder: Handle<Cylinder>,
    /// The pump's line and the cylinders'.
    ends: [Node; 2],
}

/// The pack's circuit, its tank the reference.
fn circuit() -> (Network<f64>, Parts) {
    let mut oil = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [line, arm, held, chamber, metered] = [(); 5].map(|()| oil.node(Domain::Hydraulic));
    for (n, litres) in [(line, 0.05), (arm, 0.02), (held, 0.15), (metered, 0.01)] {
        oil.add(Volume::new(n, CubicMeters::new(1e-3 * litres), OIL));
    }
    let rated = CubicMetersPerSecond::new(6.0 / 6e4);
    let mut pump = |to: Node, cc: f64, speed: f64| {
        let size = CubicMetersPerRadian::from_cc_per_rev(cc);
        oil.add(Pump::new(t, to, size, 0.88, 0.08, Pascals::from_bar(RELIEF), speed))
    };
    let pumps = [pump(line, PUMP, 260.0), pump(arm, HAND.0, 2.0 * PI * HAND.1)];
    oil.add(Relief::new(line, t, Pascals::from_bar(RELIEF), rated));
    for from in [line, arm] {
        oil.add(Check::new(from, held, Pascals::from_bar(0.5), rated).seated());
    }
    let mm2 = |a: f64| SquareMeters::new(1e-6 * a);
    let cushion = Cushion::new([chamber, held], mm2(50.0), (mm2(SPEAR.1), Meters::new(SPEAR.0)), OIL);
    let cushion = oil.add(cushion);
    let cylinder = Cylinder::new(chamber, t, Meters::new(RAM.0), Meters::new(0.04), Meters::new(RAM.1), OIL);
    let cylinder = oil.add(cylinder);
    oil.add(Compensator::before([held, metered, t], Pascals::from_bar(DOWN.1), mm2(20.0), OIL));
    let valve = oil.add(Orifice::new(metered, t, mm2(0.0), OIL));
    (oil, Parts { pumps, valve, cushion, cylinder, ends: [line, held] })
}

#[cfg(test)]
mod tests;
