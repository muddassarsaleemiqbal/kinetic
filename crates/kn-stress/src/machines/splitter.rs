//! Bench 4's log splitter (`PLAN.md` §23.1, §24's makers): a 5.5 kW motor on a two-stage pump, an open-centre lever valve, and a ram that
//! drives a wedge into logs.
//!
//! - **The motor** is a catalogue's, found from its rating plate (ABB's 5.5 kW of class IE2), direct on a 400 V line behind a contactor and
//!   its class 10 overload relay.
//! - **The pump** gives 50 L/min in two gears on one shaft. The ram runs out on both at 0.1 m/s; at 45 bar the unloading valve lets the
//!   36 L/min of the large one go, and the small one's 14 L/min push on, to the relief valve's 200 bar and 157 kN. The motor has about
//!   its rated load either way. With its unloading valve stuck shut both push on, and at a hard log the motor stalls.
//! - **The logs** are `kn_impact`'s: clear beech, spruce, and logs with knots that need three and eight times the push. The last stops the
//!   ram on the relief valve.
//! - **Its working hose** from the pump's line to the valve perishes in the sun and rubs on the frame, until it splits at the relief valve's pressure and the
//!   oil goes to the tank instead of the ram ([`kn_net_fluid::Hose`]).
//! - **Its oil** (40 L) is drawn through a strainer and comes back through a 10 µm filter with a bypass valve at 1.7 bar
//!   ([`kn_couple_damage::OilCare`]). A pinch of dust in the tank costs the pump a little if it is at work, and nothing if it idles until
//!   the filter has it; a handful fills the filter, goes round it, and grinds the gears until they push no more. A rag over the strainer starves them, and they rattle.
//! - **How warm that oil is** ([`super::oil_tank`]) is what the circuit's losses, the sun and the wind make it. Left out in a frost it is as thick as
//!   honey: the strainer lets a third of it by, the filter's bypass valve stands open and the ram creeps, until it has warmed or has winter oil in it.
//!   In the summer's sun with its ram held on a log too hard for it, it goes past 85 °C, the small gear slips and the oil ages by the hour.

use core::f64::consts::PI;

use kn_couple_damage::OilCare;
use kn_couple_machines::{Grade, HydraulicOilSpec};
use kn_impact::{Log, Wood};
use kn_math::{Complex, DQuat, DVec3};
use kn_net::ac::{CLASS_10, Contactor, InductionMotor, MotorPlate, Source};
use kn_net::fluid::{
    Check, Cylinder, HYDRAULIC_OIL as OIL, Hose, Pump, Relief, SectionalValve, SpoolSolenoid, Unloader, Volume,
};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, Hertz, Kelvin, Kilograms, Meters, Ohms,
    PascalSeconds, Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters, Volts, Watts,
};
use kn_wear::{Dirt, Filter};

use super::oil_tank::{OilTank, Site};
use super::ram::Ram;
use super::specs::OMEGA_50;

const DT: f64 = 1.0 / 240.0;
const LPM: f64 = 1.0 / 6e4;
/// The motor's speed at full load, rad/s, and its rotor's inertia with the pump's gears, kg·m² (estimate).
const SPEED: f64 = 1_460.0 * PI / 30.0;
const INERTIA: f64 = 0.035;
/// What each gear of the pump gives at that speed, L/min, and where the valve lets the large one go and takes it back, bar.
const GEARS: [f64; 2] = [36.0, 14.0];
/// Its lever valve's lands, mm², and a small solenoid valve's.
const PORTS: (f64, f64) = (60.0, 18.0);
const UNLOADS: [f64; 2] = [45.0, 38.0];
const RELIEF: f64 = 200.0;
/// The ram's bore, rod and stroke, m, and its wedge's mass, kg; the wedge's half-angle's tangent; and the logs' length and how far off the
/// wedge they lie, m.
const RAM: [f64; 3] = [0.100, 0.045, 0.60];
const WEDGE: f64 = 90.0;
const TAPER: f64 = 0.268;
const LENGTH: f64 = 0.45;
const OFF: f64 = 0.08;
/// The least length of ram that pushes the halves clear, m.
const CLEAR: f64 = 0.30;

/// The oil in it, m³, and a pinch of dust, kg.
const OILED: f64 = 0.040;
const PINCH: f64 = 0.003;
/// Its tank, m along, up and across; the oil's temperature after an hour's work in the shop, °C; and how long it is left out, h.
const TANK: DVec3 = DVec3::new(0.50, 0.40, 0.25);
const WORKED: f64 = 50.0;
const NIGHT: u32 = 12;
/// How much of the strainer a rag covers.
const RAG: f64 = 0.985;

/// What lies before the wedge.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Wooden {
    /// Beech, 30 cm, clear.
    #[default]
    Beech,
    /// Spruce, 40 cm, clear.
    Spruce,
    /// Beech, 35 cm, with a knot that needs three times the push.
    Knot,
    /// Beech, 40 cm, a fork of it, that needs eight.
    Fork,
}

impl Wooden {
    /// All of them, in the bench's order.
    pub const ALL: [Self; 4] = [Self::Beech, Self::Spruce, Self::Knot, Self::Fork];

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Beech => "30 cm of clear beech",
            Self::Spruce => "40 cm of clear spruce",
            Self::Knot => "35 cm of beech with a knot",
            Self::Fork => "a 40 cm fork of beech",
        }
    }

    fn log(self) -> Log {
        let (wood, diameter, knots) = match self {
            Self::Beech => (Wood::BEECH, 0.30, 1.0),
            Self::Spruce => (Wood::SPRUCE, 0.40, 1.0),
            Self::Knot => (Wood::BEECH, 0.35, 9.0),
            Self::Fork => (Wood::BEECH, 0.40, 64.0),
        };
        Log::new(wood, Meters::new(diameter), Meters::new(LENGTH), TAPER).knotty(knots)
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SplitterReading {
    /// Time, s.
    pub time: f64,
    /// The motor's speed, r/min, its line current, A, its overload relay's heat as a share of its trip, and whether that has tripped.
    pub motor: (f64, f64, f64, bool),
    /// The line's pressure and the large gear's, bar, and whether that one is let go.
    pub oil: (f64, f64, bool),
    /// The oil's ISO 4406 code, the drop over its filter, bar, the share that goes round that, and whether its red button is up.
    pub filter: ([u8; 3], f64, f64, bool),
    /// The gap in the large gear's faces and the small one's, in new ones, and how full they draw.
    pub gears: ([f64; 2], f64),
    /// The oil's temperature, °C, and viscosity, mm²/s.
    pub warm: (f64, f64),
    /// Where the ram stands, m, its speed, m/s, and its push on the wood, kN.
    pub ram: (f64, f64, f64),
    /// How deep the wedge is in the log and how far its crack has run ahead, m.
    pub log: (f64, f64),
    /// How far its valve's spool stands open, −1 to 1, and the oil's pull on it toward shut, N.
    pub spool: (f64, f64),
    /// Its working hose: what it would burst at now, bar, how far its rubber has perished, how much of its cover is worn through, and what
    /// its split loses, L/min.
    pub hose: (f64, f64, f64, f64),
    /// Whether that hose has split.
    pub burst: bool,
    /// The most push the log has taken, kN, and whether it is split.
    pub most: f64,
    /// Whether the log is in two.
    pub split: bool,
    /// The logs split.
    pub done: u32,
    /// Whether every step's networks have settled.
    pub settled: bool,
}

/// The splitter.
pub struct Splitter {
    line: Network<Complex>,
    switch: Handle<Contactor>,
    motor: Handle<InductionMotor>,
    oil: Network<f64>,
    pumps: [Handle<Pump>; 2],
    ends: [Node; 2],
    care: OilCare,
    tank: OilTank,
    site: Site,
    grade: Grade,
    unloader: Handle<Unloader>,
    valve: Handle<SectionalValve>,
    hose: Handle<Hose>,
    ram: Ram,
    speed: f64,
    drag: f64,
    lever: f64,
    button: bool,
    wooden: Wooden,
    log: Log,
    stuck: bool,
    reading: SplitterReading,
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

impl Splitter {
    /// The splitter standing, its first log laid on. `None` if no circuit fits the motor's plate.
    #[must_use]
    pub fn new() -> Option<Self> {
        let plate = MotorPlate {
            power: Watts::new(5.5e3),
            volts: Volts::new(400.0),
            frequency: Hertz::new(50.0),
            speed: RadiansPerSecond::new(SPEED),
            efficiency: 0.89,
            power_factor: 0.80,
            start_current: 6.7,
            start_torque: 2.2,
            peak_torque: 3.2,
        };
        let fitted = plate.fit(Kelvin::from_celsius(90.0)?)?;
        let mut line = Network::<Complex>::default();
        line.set_frequency(RadiansPerSecond::new(OMEGA_50));
        let mut node = || line.node(Domain::Electric);
        let ([l1, l2, l3], [a, b, c, n]) = ([node(), node(), node()], [node(), node(), node(), node()]);
        let phase = Volts::new(400.0 / 1.732_050_807_568_877_2);
        // A workshop's cable: 0.3 Ω a phase or so.
        let (cable, coil) = (Ohms::new(0.3), Henries::new(1e-4));
        line.add(Source::balanced([l1, l2, l3, Node::REFERENCE], phase, 0.0, cable, coil));
        let switch = Contactor::new([l1, l2, l3, a, b, c]).with_overload(Amps::new(plate.current().value()), CLASS_10);
        let switch = line.add(switch);
        let motor = line.add(InductionMotor::star([a, b, c, n], fitted.circuit));
        let (mut oil, parts) = circuit();
        let spec = HydraulicOilSpec::vg46(CubicMeters::new(OILED), None);
        let site = Site::Shop;
        let tank = OilTank::new(&spec, TANK, Kelvin::from_celsius(WORKED)?, site.day());
        tank.oil.fill(&mut oil);
        let (pumps, care, ends, unloader, valve, cylinder, hose) = parts;
        let ram = Ram { cylinder, mass: WEDGE, stroke: RAM[2], at: 0.0, speed: 0.0 };
        Some(Self {
            line,
            switch,
            motor,
            oil,
            pumps,
            care,
            tank,
            site,
            grade: Grade::Vg46,
            ends,
            unloader,
            valve,
            hose,
            ram,
            speed: 0.0,
            drag: fitted.drag.value(),
            lever: 0.0,
            button: false,
            wooden: Wooden::Beech,
            log: Wooden::Beech.log(),
            stuck: false,
            reading: SplitterReading { settled: true, ..SplitterReading::default() },
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> SplitterReading {
        self.reading
    }

    /// Switches the motor on or off; after a trip, resets the relay first.
    pub fn switch(&mut self) {
        if let Some(k) = self.line.get_mut(self.switch) {
            if k.tripped() {
                k.reset();
            } else if k.closed() {
                k.open();
            } else {
                k.close();
            }
        }
    }

    /// Whether the motor is switched on.
    #[must_use]
    pub fn on(&self) -> bool {
        self.line.get(self.switch).is_some_and(Contactor::closed)
    }

    /// Its ram's bore, rod and stroke, how far off the pusher the log lies with the ram home, and the log's length, m.
    #[must_use]
    pub const fn sizes() -> ([f64; 3], f64, f64) {
        (RAM, OFF, LENGTH)
    }

    /// The lever: 1 the ram out at the wood, −1 back, 0 let go.
    pub fn push_lever(&mut self, to: f64) {
        self.lever = to.clamp(-1.0, 1.0);
    }

    /// Where the lever stands.
    #[must_use]
    pub const fn lever(&self) -> f64 {
        self.lever
    }

    /// Lays `wooden` on, the wedge drawn back clear of it. Refused, `false`, with the wedge where the log is to lie.
    pub fn lay(&mut self, wooden: Wooden) -> bool {
        if self.ram.at > OFF {
            return false;
        }
        (self.wooden, self.log) = (wooden, wooden.log());
        (self.reading.most, self.reading.split) = (0.0, false);
        true
    }

    /// What lies on it.
    #[must_use]
    pub const fn wooden(&self) -> Wooden {
        self.wooden
    }

    /// Sticks the unloading valve shut, or frees it; says whether it is stuck.
    pub fn stick(&mut self) -> bool {
        self.stuck = !self.stuck;
        if let Some(u) = self.oil.get_mut(self.unloader) {
            u.stick(self.stuck);
        }
        self.stuck
    }

    /// Drops a pinch of dust, 3 g, into the tank.
    pub fn spill(&mut self) {
        self.care.spill(Kilograms::new(PINCH));
    }

    /// Swaps its lever valve for a small solenoid valve and a button, or back; says whether it has the button.
    pub fn swap_valve(&mut self) -> bool {
        self.button = !self.button;
        if let Some(v) = self.oil.get_mut(self.valve) {
            if self.button {
                v.refit(SquareMeters::new(1e-6 * PORTS.1), Some(SpoolSolenoid::SIZE_6));
            } else {
                v.refit(SquareMeters::new(1e-6 * PORTS.0), None);
            }
        }
        self.button
    }

    /// Whether a solenoid moves its valve.
    #[must_use]
    pub const fn button(&self) -> bool {
        self.button
    }

    /// A summer of work: a year goes by at 70 °C in the sun, its hose rubbing on the frame; gives how far its rubber has perished.
    pub fn season(&mut self) -> f64 {
        let Some(h) = self.oil.get_mut(self.hose) else { return 0.0 };
        let sun = Kelvin::from_celsius(70.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
        h.age(sun, 0.03, (0.18, 0.08), Seconds::new(365.25 * 24.0 * 3_600.0))
    }

    /// Fits a new hose.
    pub fn rehose(&mut self) {
        if let Some(h) = self.oil.get_mut(self.hose) {
            h.renew();
        }
    }

    /// Lays a rag over the strainer, or takes it off; says whether one lies there.
    pub fn rag(&mut self) -> bool {
        let covered = if self.care.covered() > 0.0 { 0.0 } else { RAG };
        self.care.cover(&mut self.oil, covered);
        covered > 0.0
    }

    /// A new filter, a new pump and new oil, as warm as the old and of the grade for where it stands: VG 22 out in the frost, else VG 46.
    pub fn service(&mut self) {
        self.care.service(&mut self.oil, Dirt::CLEAN);
        self.grade = if self.site == Site::Frost { Grade::Vg22 } else { Grade::Vg46 };
        self.tank.oil.oil = self.grade.oil();
        self.tank.oil.fill(&mut self.oil);
    }

    /// Its oil's grade.
    #[must_use]
    pub const fn grade(&self) -> Grade {
        self.grade
    }

    /// Leaves it standing at `site` overnight, or since the morning; its oil is as cold or as warm as that makes it.
    pub fn leave(&mut self, site: Site) {
        self.site = site;
        self.tank.stand(DQuat::IDENTITY, DVec3::ZERO, site.day());
        self.reading.settled &= self.tank.soak(&mut self.oil, NIGHT);
        self.reading.warm = self.tank.reads();
    }

    /// Where it stands.
    #[must_use]
    pub const fn site(&self) -> Site {
        self.site
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        if let Some(v) = self.oil.get_mut(self.valve) {
            v.command = self.lever;
        }
        let dt = Seconds::new(DT);
        self.line.set_motion(self.motor, turning(self.speed));
        for p in self.pumps {
            self.oil.set_motion(p, turning(self.speed));
        }
        self.ram.sense(&mut self.oil);
        let settled = self.line.solve(dt).is_ok_and(|r| r.converged) && self.oil.solve(dt).is_ok_and(|r| r.converged);
        let (mut push, mut eases) = (0.0, 0.0);
        let mut take = |drive: Option<PortDrive>| {
            if let Some(PortDrive::Torque { torque, damping }) = drive {
                push += torque.value();
                eases += damping.value();
            }
        };
        take(self.line.drive(self.motor));
        self.pumps.iter().for_each(|&p| take(self.oil.drive(p)));
        let next = (INERTIA * self.speed + DT * push) / (INERTIA + DT * (eases + self.drag / SPEED));
        // A gear pump does not turn back on its own oil past its own friction.
        self.speed = next.max(0.0);
        self.line.set_motion(self.motor, turning(self.speed));
        for p in self.pumps {
            self.oil.set_motion(p, turning(self.speed));
        }
        let deep = Meters::new(self.ram.at - OFF);
        let (wood, stiff) = self.log.push(deep);
        let wood = wood.value();
        // The wood's push at the end of the step, where it grows with the wedge's way in.
        self.ram.step(&mut self.oil, (-wood, 400.0 + DT * stiff.max(0.0)), DT);
        self.log.go(Meters::new(self.ram.at - OFF));
        self.line.commit();
        self.oil.commit();
        self.care.sample(&mut self.oil, dt);
        let settled = self.tank.step(&mut self.oil, dt) && settled;
        self.reading.time += DT;
        self.reading.settled &= settled;
        self.read(wood);
    }

    fn read(&mut self, wood: f64) {
        let bar = |n: Node| 1e-5 * self.oil.potential(n);
        let amps = self.line.get(self.motor).map_or(0.0, |m| m.currents()[0].value());
        let (heat, tripped) = self.line.get(self.switch).map_or((0.0, false), |k| (k.heat(), k.tripped()));
        let let_go = self.oil.get(self.unloader).is_some_and(Unloader::unloads);
        let split = self.log.split() && self.ram.at > CLEAR;
        let r = &mut self.reading;
        r.done += u32::from(split && !r.split);
        r.split |= split;
        r.most = r.most.max(1e-3 * wood);
        r.motor = (self.speed * 30.0 / PI, amps, heat, tripped);
        r.oil = (bar(self.ends[1]), bar(self.ends[0]), let_go);
        let (drop, round, up) = self.care.drop(&self.oil);
        r.filter = (self.care.dirt.code(), 1e-5 * drop.value(), round, up);
        for (at, wear) in r.gears.0.iter_mut().zip(self.care.wear()) {
            *at = wear.gap();
        }
        r.gears.1 = self.pumps.first().and_then(|&p| self.oil.get(p)).map_or(1.0, Pump::full);
        r.spool = self.oil.get(self.valve).map_or((0.0, 0.0), |v| (v.spool(), v.flow_force().value()));
        r.warm = self.tank.reads();
        if let Some(h) = self.oil.get(self.hose) {
            let (age, chafe, _) = h.life();
            r.hose = (1e-5 * h.strength().value(), age, chafe, 6e4 * h.lost().value());
            r.burst = h.split();
        }
        r.ram = (self.ram.at, self.ram.speed, 1e-3 * wood);
        r.log = (self.log.travel().value(), self.log.crack().value());
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

type Parts =
    ([Handle<Pump>; 2], OilCare, [Node; 2], Handle<Unloader>, Handle<SectionalValve>, Handle<Cylinder>, Handle<Hose>);

/// The oil's circuit, its tank the reference.
fn circuit() -> (Network<f64>, Parts) {
    let mut oil = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [large, line, feed, cap, rod, suction, back] = [(); 7].map(|()| oil.node(Domain::Hydraulic));
    for (n, litres) in [(large, 0.2), (line, 0.5), (feed, 0.15), (cap, 0.3), (rod, 0.3), (suction, 0.3), (back, 0.3)] {
        oil.add(Volume::new(n, CubicMeters::new(1e-3 * litres), OIL));
    }
    let mut pump = |to: Node, lpm: f64| {
        let d = CubicMetersPerRadian::new(lpm * LPM / SPEED / 0.95);
        oil.add(Pump::new(suction, to, d, 0.9, 0.05, Pascals::from_bar(RELIEF), SPEED).drawing())
    };
    let pumps = [pump(large, GEARS[0]), pump(line, GEARS[1])];
    let rated = CubicMetersPerSecond::new((GEARS[0] + GEARS[1]) * LPM);
    oil.add(Check::new(large, line, Pascals::from_bar(0.3), rated));
    oil.add(Relief::new(line, back, Pascals::from_bar(RELIEF), rated));
    let mm2 = |a: f64| SquareMeters::new(1e-6 * a);
    let [opens, shuts] = UNLOADS.map(Pascals::from_bar);
    let unloader = oil.add(Unloader::new([large, back, line], opens, shuts, mm2(60.0), OIL));
    // Its working hose, 3/4 in and 1.2 m from the pump's line to the valve, rated to work at 100 bar.
    let hose = Hose::new(line, feed, Meters::new(0.019), Meters::new(1.2), OIL).rated(Pascals::from_bar(100.0), t);
    let hose = oil.add(hose);
    let valve = oil.add(SectionalValve::new([feed, back, feed, back, cap, rod], mm2(PORTS.0), mm2(90.0), OIL));
    let [bore, d, stroke] = RAM.map(Meters::new);
    let ram = oil.add(Cylinder::new(cap, rod, bore, d, stroke, OIL));
    // A spin-on element of its class: β10 = 200, 12 g to 3.5 bar, 0.35 bar clean.
    let element = Filter::new(
        200.0,
        Kilograms::new(0.012),
        (Pascals::from_bar(0.35), Pascals::from_bar(3.5)),
        (rated, PascalSeconds::new(0.04)),
        Some(Pascals::from_bar(1.7)),
    );
    let mut care = OilCare::new(&mut oil, [t, suction, back], element, (CubicMeters::new(OILED), Dirt::CLEAN));
    for (pump, lpm) in pumps.into_iter().zip(GEARS) {
        care.watch(pump, CubicMeters::new(lpm * LPM / SPEED / 0.95 * 2.0 * PI));
    }
    (oil, (pumps, care, [large, line], unloader, valve, ram, hose))
}

#[cfg(test)]
mod tests;
