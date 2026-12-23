//! Bench 4's bucket elevator: a farm's grain leg, 22 m tall, that a 5.5 kW motor lifts 50 t/h with through a 5:1 gearbox and a roller chain
//! ([`kn_drivetrain::Chain`], 12B, 19 teeth on 57).
//!
//! - **Its belt** holds to a lagged head pulley by Euler's law, `T₁/T₂ = e^{μπ}`, on its own weight and its take-up. With a stick jammed in its boot it stands,
//!   and the pulley rubs on it: that is what sets grain dust alight, so a motion switch stops the motor when the belt loses a fifth of its speed
//!   (OSHA 1910.272(q)(5)).
//! - **Its buckets** dig their grain out of the boot, which costs what lifting it five metres more would (estimate of the class; CEMA 375 gives such a factor).
//!   A boot fed more than they take fills and drags on them.
//! - **Its dust** hangs in its casing, 3 g to a cubic metre for each tonne an hour, and settles for minutes once it stops ([`leg::Leg`]). A pulley that rubs on its standing belt heats its lagging towards the 290 °C on which grain dust smoulders:
//!   the motor's overload relay cuts it off before that, and somebody who takes that out too lights the cloud. With its panels the casing keeps to a tenth of a bar, and without them it bursts. A fan that draws the dust off leaves too little to burn.
//! - **Its chain** wears by its load, its hours and its oil. Long and slack it jumps teeth at its work; taken up it holds there and jumps
//!   at a jam; a tensioner keeps it on. With a cracked link it snaps as the motor starts on a full leg. Then only the backstop on the head shaft holds the grain. Without that the leg runs back and buries its boot.

mod leg;

use core::f64::consts::PI;

use kn_drivetrain::chain::{Chain, ChainSpec, Links, Loaded};
use kn_math::Complex;
use kn_net::ac::{CLASS_10, Contactor, InductionMotor, MotorPlate, Source};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Henries, Hertz, Kelvin, KilogramMetersSquared, Meters, NewtonMeters, Newtons, Ohms, Radians,
    RadiansPerSecond, Seconds, Volts, Watts,
};

use super::specs::OMEGA_50;
use leg::Leg;

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// The motor's speed at full load, rad/s, its gearbox's ratio and what that passes on, and the turning mass of both at the driving sprocket, kg·m².
const SPEED: f64 = 1_460.0 * PI / 30.0;
const GEARBOX: (f64, f64) = (5.0, 0.96);
const DRIVER: f64 = 0.55;
/// How high it lifts, m, its head pulley's radius, m, and that one's turning mass, kg·m².
const TALL: f64 = 22.0;
const PULLEY: f64 = 0.25;
const HEAD: f64 = 2.5;
/// Its belt's mass with its buckets, kg/m, what a metre of full buckets holds, kg, and its take-up's pull on each leg, N.
const BELT: f64 = 8.0;
const FULL: f64 = 7.0;
const TAKE_UP: f64 = 800.0;
/// How well the lagging holds the belt, and `e^{μπ} − 1` of it.
const LAGGING: f64 = 0.35;
/// The bearings' drag at the belt, N, and what digging costs, m of lift.
const DRAG: f64 = 90.0;
const DIGS: f64 = 5.0;
/// The grain in the boot at which the buckets come up full, at which it begins to drag, and at which its spout backs up, kg, and the drag a kilogram adds, N.
const BOOT: [f64; 3] = [15.0, 80.0, 260.0];
const CHOKES: f64 = 14.0;
/// What a stick holds the belt with, N, and how long it takes to be dragged in, s.
const STICK: (f64, f64) = (9e3, 0.5);
/// The motion switch's share of full speed, and how long it waits at a start, s.
const MOTION: (f64, f64) = (0.8, 4.0);
/// The hours that go by at a press, and what a cracked link has left of its strength.
const HOURS: f64 = 2_000.0;
const CRACKED: f64 = 0.15;
/// The cells its rising leg is followed in.
const CELLS: usize = 44;
const CELL: f64 = 0.5;

const CHAIN: ChainSpec = ChainSpec { links: Links::B12, teeth: [19.0, 57.0], centres: Meters::new(0.8), sag: 0.02 };

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ElevatorReading {
    /// Time, s.
    pub time: f64,
    /// The motor's speed, r/min, its line current, A, its overload relay's heat as a share of its trip, and whether that has tripped.
    pub motor: (f64, f64, f64, bool),
    /// The chain's pull on its tight side, what its slack side keeps and what it would need to keep it on its teeth, N.
    pub chain: (f64, f64, f64),
    /// The hours the chain has run.
    pub hours: f64,
    /// The head shaft's speed, r/min, the belt's, m/s, and what the pulley's rubbing on it heats them with, W.
    pub belt: (f64, f64, f64),
    /// The grain going over the head, t/h, on the rising leg and in the boot, kg.
    pub grain: (f64, f64, f64),
    /// Whether the motion switch has stopped the motor.
    pub stopped: bool,
    /// Whether every step's network has settled.
    pub settled: bool,
}

/// The elevator.
pub struct Elevator {
    line: Network<Complex>,
    switch: Handle<Contactor>,
    motor: Handle<InductionMotor>,
    drag: f64,
    chain: Chain,
    /// The driving sprocket's rate, the head shaft's, rad/s, and the belt's speed, m/s.
    rates: [f64; 2],
    belt: f64,
    slips: bool,
    /// The grain on each cell of the rising leg, from the boot, kg, and how far the belt has gone since a cell last moved on, m.
    leg: [f64; CELLS],
    gone: f64,
    /// How far it has gone in all, m.
    far: f64,
    boot: f64,
    /// The feed, t/h, and what went over the head, smoothed.
    feed: f64,
    over: f64,
    /// Whether a stick lies in the boot, and how far it is dragged in, a share.
    stick: (bool, f64),
    backstop: bool,
    guard: bool,
    since: f64,
    casing: Leg,
    reading: ElevatorReading,
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

impl Elevator {
    /// The elevator standing empty, its chain new, its backstop and its motion switch fitted. `None` if no circuit fits the motor's plate.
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
        line.add(Source::balanced([l1, l2, l3, Node::REFERENCE], phase, 0.0, Ohms::new(0.3), Henries::new(1e-4)));
        let switch = Contactor::new([l1, l2, l3, a, b, c]).with_overload(Amps::new(plate.current().value()), CLASS_10);
        let switch = line.add(switch);
        let motor = line.add(InductionMotor::star([a, b, c, n], fitted.circuit));
        Some(Self {
            line,
            switch,
            motor,
            drag: fitted.drag.value(),
            chain: Chain::new(CHAIN),
            rates: [0.0; 2],
            belt: 0.0,
            slips: false,
            leg: [0.0; CELLS],
            gone: 0.0,
            far: 0.0,
            boot: 0.0,
            feed: 0.0,
            over: 0.0,
            stick: (false, 0.0),
            backstop: true,
            guard: true,
            since: 0.0,
            casing: Leg::new(),
            reading: ElevatorReading { settled: true, ..ElevatorReading::default() },
        })
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> ElevatorReading {
        self.reading
    }

    /// How far its belt has gone, m, and its pulleys' radius.
    #[must_use]
    pub const fn travelled(&self) -> (f64, f64) {
        (self.far, PULLEY)
    }

    /// Its casing and the dust in it.
    #[must_use]
    pub const fn casing(&self) -> &Leg {
        &self.casing
    }

    /// Fits its casing's panels, or welds their holes shut; says whether they are there.
    pub const fn panel(&mut self) -> bool {
        self.casing.panels = !self.casing.panels;
        self.casing.panels
    }

    /// Switches the fan that draws its dust off; says whether it runs.
    pub const fn draw_off(&mut self) -> bool {
        self.casing.drawn = !self.casing.drawn;
        self.casing.drawn
    }

    /// Its chain.
    #[must_use]
    pub const fn chain(&self) -> &Chain {
        &self.chain
    }

    /// Switches the motor on or off; after a trip, resets the relay first.
    pub fn switch(&mut self) {
        self.since = 0.0;
        self.reading.stopped = false;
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

    /// Feeds it `more` tonnes an hour more, to 80, and gives the feed.
    pub fn feed(&mut self, more: f64) -> f64 {
        self.feed = (self.feed + more).clamp(0.0, 80.0);
        self.feed
    }

    /// A stick falls into the boot and holds the belt, or is pulled out; says whether one is there.
    pub const fn jam(&mut self) -> bool {
        self.stick = (!self.stick.0, 0.0);
        self.stick.0
    }

    /// Takes the backstop off the head shaft or fits it again; says whether it is there.
    pub const fn fit_backstop(&mut self) -> bool {
        self.backstop = !self.backstop;
        self.backstop
    }

    /// Whether the head shaft has its backstop, and whether the motion switch works.
    #[must_use]
    pub const fn guards(&self) -> (bool, bool) {
        (self.backstop, self.guard)
    }

    /// Bridges the motion switch, or lets it work again; says whether it works.
    pub const fn bridge(&mut self) -> bool {
        self.guard = !self.guard;
        self.guard
    }

    /// Takes the motor's overload relay out.
    pub fn take_relay(&mut self) {
        if let Some(k) = self.line.get_mut(self.switch) {
            k.remove_overload();
        }
    }

    /// Oils the chain, or lets it run dry; says whether it is oiled.
    pub const fn oil(&mut self) -> bool {
        self.chain.oiled = !self.chain.oiled;
        self.chain.oiled
    }

    /// Lets 2,000 hours go by at the pull it has now, or its everyday one if it stands; gives how much longer the chain is, a share.
    pub fn wear(&mut self) -> f64 {
        let pull = if self.rates[0] > 1.0 { self.chain.pull().value().max(0.0) } else { 2_000.0 };
        let rate = RadiansPerSecond::new(SPEED / GEARBOX.0);
        self.chain.runs(rate, Newtons::new(pull), Seconds::new(3_600.0 * HOURS));
        self.reading.hours += HOURS;
        self.chain.stretch().0
    }

    /// Slides the gearbox out until the chain sags as it should.
    pub fn take_up(&mut self) {
        self.chain.take_up();
    }

    /// Fits a sprung tensioner on the slack side, or takes it off; gives its push, N.
    pub fn tension(&mut self) -> f64 {
        self.chain.tensioner = Newtons::new(if self.chain.tensioner.value() > 0.0 { 0.0 } else { 300.0 });
        self.chain.tensioner.value()
    }

    /// Cracks one of its links.
    pub const fn crack(&mut self) {
        self.chain.sound = CRACKED;
    }

    /// Puts a new chain on.
    pub fn renew(&mut self) {
        self.chain.renew();
        self.reading.hours = 0.0;
    }

    /// What the belt's grip on its pulley can carry, N.
    fn grip(&self) -> f64 {
        let slack = BELT * (TALL * G - self.belt * self.belt) + TAKE_UP;
        libm::expm1(LAGGING * PI) * slack.max(0.0)
    }

    /// The pull back on the belt but for what turns with its speed, N: its grain's weight, and its drag against its way, which falls to nothing with it.
    fn holds_back(&self) -> (f64, f64) {
        let weight = G * self.leg.iter().sum::<f64>();
        let dug = self.leg.first().map_or(0.0, |m| m / CELL) * G * DIGS;
        let choke = CHOKES * (self.boot - BOOT[1]).max(0.0);
        (weight, DRAG + dug + choke + self.stick.1 * STICK.0)
    }

    /// The torque on the driving sprocket and what it loses a rad/s, by the motor through its gearbox.
    fn drive(&self) -> (f64, f64) {
        let at = GEARBOX.0 * self.rates[0];
        let Some(PortDrive::Torque { torque, damping }) = self.line.drive(self.motor) else { return (0.0, 0.0) };
        let (push, eases) = (torque.value(), damping.value() + self.drag / SPEED);
        let through = GEARBOX.0 * GEARBOX.1;
        (through * (push - eases * at), through * GEARBOX.0 * eases)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.line.set_motion(self.motor, turning(GEARBOX.0 * self.rates[0]));
        let settled = self.line.solve(Seconds::new(DT)).is_ok_and(|r| r.converged);
        let (push, eases) = self.drive();
        let (weight, rubs) = self.holds_back();
        let mass = 2.0 * TALL * BELT + self.leg.iter().sum::<f64>();
        let grip = self.grip();
        // Its drag at the step's end, softened round standstill.
        let near = self.belt.abs().max(0.02);
        let (pulls, slope) = (-weight - rubs * self.belt / near, rubs / near);
        let slip = PULLEY * self.rates[1] - self.belt;
        let (inertia, torque, damping) = if self.slips {
            (HEAD, -grip * PULLEY * slip.signum(), 0.0)
        } else {
            (HEAD + mass * PULLEY * PULLEY, pulls * PULLEY, slope * PULLEY * PULLEY)
        };
        // The backstop's rollers wedge as soon as the head shaft would turn back.
        let turns = self.chain.pull().value() * 0.173 + torque;
        let held = self.backstop && self.rates[1] <= 1e-9 && turns < 0.0;
        let head = Loaded {
            inertia: KilogramMetersSquared::new(if held { 1e9 } else { inertia }),
            torque: NewtonMeters::new(if held { 0.0 } else { torque }),
            damping,
        };
        let driver =
            Loaded { inertia: KilogramMetersSquared::new(DRIVER), torque: NewtonMeters::new(push), damping: eases };
        let before = self.rates[1];
        let rates = self.rates.map(RadiansPerSecond::new);
        self.rates = self.chain.step(rates, [driver, head], Seconds::new(DT)).map(RadiansPerSecond::value);
        if self.backstop {
            self.rates[1] = self.rates[1].max(0.0);
        }
        self.grip_or_slip((grip, slip), (pulls, slope, mass), before, held);
        self.lift();
        self.line.set_motion(self.motor, turning(GEARBOX.0 * self.rates[0]));
        self.line.commit();
        self.reading.time += DT;
        self.reading.settled &= settled;
        self.watch();
        self.casing.step(self.over.max(0.0), self.reading.belt.2, DT);
        if self.casing.gone_off()
            && let Some(k) = self.line.get_mut(self.switch)
        {
            // The blast tears its cable off.
            k.open();
        }
        self.read();
    }

    /// The belt with its pulley or against it.
    fn grip_or_slip(
        &mut self,
        (grip, slip): (f64, f64),
        (pulls, slope, mass): (f64, f64, f64),
        before: f64,
        held: bool,
    ) {
        if self.slips {
            self.belt += DT * (pulls + grip * slip.signum()) / (mass + DT * slope);
            let now = PULLEY * self.rates[1] - self.belt;
            if now * slip < 0.0 {
                self.slips = false;
                self.belt = PULLEY * self.rates[1];
            }
            self.reading.belt.2 = grip * now.abs();
        } else {
            let gains = PULLEY * (self.rates[1] - before) / DT;
            let carries = mass * gains - pulls + slope * DT * gains;
            self.belt = PULLEY * self.rates[1];
            self.slips = !held && carries.abs() > grip;
            self.reading.belt.2 = 0.0;
        }
    }

    /// Moves the grain with the belt: out of the boot, up its cells, over the head, or back down.
    fn lift(&mut self) {
        let cell = CELL;
        if self.stick.0 {
            self.stick.1 = (self.stick.1 + DT / STICK.1).min(1.0);
        }
        self.boot = (self.boot + DT * self.feed / 3.6).min(BOOT[2]);
        self.gone += DT * self.belt;
        self.far += DT * self.belt;
        let mut over = 0.0;
        if self.gone >= cell {
            self.gone -= cell;
            over = self.leg.last().copied().unwrap_or(0.0);
            self.leg.rotate_right(1);
            let dug = (FULL * cell * (self.boot / BOOT[0]).min(1.0)).min(self.boot);
            self.boot -= dug;
            if let Some(first) = self.leg.first_mut() {
                *first = dug;
            }
        } else if self.gone < 0.0 {
            self.gone += cell;
            self.boot += self.leg.first().copied().unwrap_or(0.0);
            self.leg.rotate_left(1);
            if let Some(last) = self.leg.last_mut() {
                *last = 0.0;
            }
        }
        self.over += DT / 4.0 * (3.6 * over / DT - self.over);
    }

    /// The motion switch: it stops the motor when the belt is a fifth too slow, once it has had its time to start.
    fn watch(&mut self) {
        if !self.on() {
            self.since = 0.0;
            return;
        }
        self.since += DT;
        let full = PULLEY * SPEED / GEARBOX.0 / 3.0;
        if self.guard && self.since > MOTION.1 && self.belt < MOTION.0 * full {
            self.reading.stopped = true;
            if let Some(k) = self.line.get_mut(self.switch) {
                k.open();
            }
        }
    }

    fn read(&mut self) {
        let amps = self.line.get(self.motor).map_or(0.0, |m| m.currents()[0].value());
        let (heat, tripped) = self.line.get(self.switch).map_or((0.0, false), |k| (k.heat(), k.tripped()));
        let (keeps, needs) = self.chain.slack();
        let r = &mut self.reading;
        r.motor = (GEARBOX.0 * self.rates[0] * 30.0 / PI, amps, heat, tripped);
        r.chain = (self.chain.pull().value(), keeps.value(), needs.value());
        (r.belt.0, r.belt.1) = (self.rates[1] * 30.0 / PI, self.belt);
        r.grain = (self.over, self.leg.iter().sum(), self.boot);
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
