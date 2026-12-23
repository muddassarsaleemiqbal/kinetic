//! Bench 1's fifth station: a light helicopter's gas turbine on a test stand (`docs/catalogue/engines.md`'s `gas_turbine`).
//!
//! - **Its engine** is [`Turboshaft`]: a gas generator that its fuel and its starter turn, and a power turbine that nothing but the gas joins to it.
//! - **Its starter** is a 24 V series motor on the gas generator's gears, off the stand's battery: a flat one turns it too slowly to be lit.
//! - **Its output** drives a flywheel, for a rotor's inertia, and a water brake, whose torque goes with the square of its speed. Its fuel control holds that at one speed whatever
//!   the brake takes.
//! - **What goes wrong** follows from the engine: a control that gives too much surges it, one that shuts too far puts it out, a bird bends its compressor's blades, a hot
//!   day on a mountain leaves it little, and where the little shaft breaks that tells its control how fast the output turns, only the trip on its fuel keeps its power turbine from
//!   bursting.

use core::f64::consts::PI;

use kn_engine::turboshaft::{Feeds, FuelControl, Rating, Turboshaft};
use kn_net::dc::{Battery, DcMachine, Field, Resistor, Saturation, Switch};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{Amps, Coulombs, Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts};

const DT: f64 = 1.0 / 240.0;
/// How many turns its gas generator makes to one of its starter, and its power turbine to one of its output (35,000 and 6,000 rev/min).
const GEARS: (f64, f64) = (4.3, 35.0 / 6.0);
/// The shares of its speed its starter lets go at and its fuel is opened at, by the book and by an impatient hand.
const LETS_GO: f64 = 0.58;
const OPENS: (f64, f64) = (0.12, 0.05);
/// The stand's battery, Ah and Ω, and its cable's, Ω (estimates: a light helicopter's).
const BATTERY: (f64, f64) = (17.0, 0.014);
const CABLE: f64 = 0.004;
/// The flywheel with the brake's rotor, and the power turbine's own two wheels, as its shaft feels them, kg·m². The first takes full power four and a half seconds to bring to speed, as a
/// rotor's does (estimates).
const FLYWHEEL: f64 = 0.080;
const WHEELS: f64 = 0.010;
/// The shares of its set speed at which the trip shuts its fuel, and at which its power turbine's wheels burst (estimates; the rules ask such wheels to stand 1.2).
const TRIP: f64 = 1.15;
const BURST: f64 = 1.5;
/// What its power turbine's wheels and bearings churn at full speed, a share of full power's torque (an estimate).
const CHURNS: f64 = 0.015;
/// What its fuel control gives at the most when it is set wrong, and at the least, shares ([`FuelControl`]).
const WRONG: (f64, f64) = (2.2, 0.05);
/// How much of its compressor's blades a bird bends.
const BIRD: f64 = 0.35;
/// The most its brake takes, a share of full power's torque at full speed.
pub const BRAKE_MOST: f64 = 1.2;

/// Where and when it stands: the air's pressure, Pa, its warmth, K, and what to call it.
pub const DAYS: [(f64, f64, &str); 4] = [
    (101_325.0, 288.15, "sea level, 15 °C"),
    (101_325.0, 253.15, "sea level, -20 °C"),
    (101_325.0, 313.15, "sea level, 40 °C"),
    (79_500.0, 313.15, "2,000 m up, 40 °C"),
];

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TurbineReading {
    /// Time, s.
    pub time: f64,
    /// Its gas generator's, its power turbine's and its output flywheel's speed, rev/min.
    pub rpm: [f64; 3],
    /// The first two as shares of full.
    pub shares: [f64; 2],
    /// What its brake takes, kW, and the torque there, N·m.
    pub brake: (f64, f64),
    /// The gas at its first blades and between its turbines, °C.
    pub gas: [f64; 2],
    /// Behind its compressor, bar over nothing, and the air through it, kg/s.
    pub air: (f64, f64),
    /// Its fuel, kg/h.
    pub fuel: f64,
    /// The battery's voltage, its starter's current, A, and the battery's charge left.
    pub volts: (f64, f64, f64),
    /// How often it has surged.
    pub surges: u32,
    /// Its first blades, °C, and the share of them burnt away.
    pub blades: (f64, f64),
    /// Whether every step's network has settled.
    pub settled: bool,
}

/// Where its start or its run is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// Its fuel is shut.
    Off,
    /// Its starter turns it.
    Cranking,
    /// It burns.
    Running,
    /// Its fuel is open and nothing burns.
    Out,
    /// Its trip has shut its fuel.
    Tripped,
    /// Its power turbine flew apart.
    Burst,
}

/// The stand.
pub struct TestStand {
    engine: Turboshaft,
    control: FuelControl,
    wires: Network<f64>,
    battery: Handle<Battery>,
    key: Handle<Switch>,
    motor: Handle<DcMachine>,
    /// The power turbine's and the flywheel's speed, rad/s of the former.
    turns: f64,
    wheel: f64,
    angles: [f64; 5],
    brake: f64,
    day: usize,
    on: bool,
    starting: bool,
    early: bool,
    /// Its lever pulled back to idle.
    back: bool,
    sheared: bool,
    deaf: bool,
    tripped: bool,
    burst: bool,
    bird: bool,
    guard: bool,
    reading: TurbineReading,
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

/// Its starter: a 24 V series motor, some 500 A as it is switched on (estimates of the class).
fn series(positive: Node) -> DcMachine {
    let field = Field::Series {
        resistance: Ohms::new(0.006),
        inductance: Henries::new(1e-4),
        saturation: Saturation { saturated: 1.0, knee: Amps::new(180.0), residual: 0.05 },
    };
    let k = VoltSecondsPerRadian::new(0.042);
    DcMachine::series(positive, Node::REFERENCE, k, Ohms::new(0.012), Henries::new(1e-4), field)
        .with_brushes(Volts::new(1.5), Amps::new(20.0))
}

impl TestStand {
    /// The stand on day `day` of [`DAYS`], its battery charged to `charge`.
    #[must_use]
    pub fn new(charge: f64, day: usize) -> Self {
        let mut wires = Network::<f64>::default();
        let [post, live, lead] = [(); 3].map(|()| wires.node(Domain::Electric));
        let battery =
            Battery::lead_acid(post, Node::REFERENCE, 12, Ohms::new(BATTERY.1), Coulombs::from_amp_hours(BATTERY.0));
        let battery = wires.add(battery.charged_to(charge));
        wires.add(Resistor::new(post, live, Ohms::new(CABLE)));
        let key = wires.add(Switch::new(live, lead));
        let motor = wires.add(series(lead));
        let mut stand = Self {
            engine: Turboshaft::new(Rating::LIGHT),
            control: FuelControl::new(),
            wires,
            battery,
            key,
            motor,
            turns: 0.0,
            wheel: 0.0,
            angles: [0.0; 5],
            brake: 0.2,
            day: day % DAYS.len(),
            on: false,
            starting: false,
            early: false,
            back: false,
            sheared: false,
            deaf: false,
            tripped: false,
            burst: false,
            bird: false,
            guard: true,
            reading: TurbineReading { settled: true, ..TurbineReading::default() },
        };
        stand.read(0.0, 0.0);
        stand
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> &TurbineReading {
        &self.reading
    }

    /// Its engine.
    #[must_use]
    pub const fn engine(&self) -> &Turboshaft {
        &self.engine
    }

    /// Its shafts, how far each has turned, rad, and how fast, rad/s: its starter, its gas generator, its power turbine, the gear that drives and its flywheel.
    #[must_use]
    pub fn shafts(&self) -> [(f64, f64); 5] {
        let [full, _] = self.engine.rating().speeds;
        let fast = self.engine.spins() * full;
        // Its starter's clutch lets go of the engine that has started.
        let starter = if self.starting && self.engine.spins() < LETS_GO { fast / GEARS.0 } else { 0.0 };
        let rates = [-starter, fast, self.turns, -self.turns / GEARS.1, -self.wheel / GEARS.1];
        let mut out = [(0.0, 0.0); 5];
        for ((o, angle), rate) in out.iter_mut().zip(self.angles).zip(rates) {
            *o = (angle, rate);
        }
        out
    }

    /// Whether its coupling has sheared.
    #[must_use]
    pub const fn parted(&self) -> bool {
        self.sheared
    }

    /// Where it is.
    #[must_use]
    pub const fn stage(&self) -> Stage {
        match (self.burst, self.tripped, self.on, self.starting, self.engine.lit()) {
            (true, ..) => Stage::Burst,
            (_, true, ..) => Stage::Tripped,
            (_, _, false, ..) => Stage::Off,
            (_, _, _, true, _) => Stage::Cranking,
            (_, _, _, _, true) => Stage::Running,
            _ => Stage::Out,
        }
    }

    /// The start button: its starter and its igniter, until it idles. Where it burns or is being started, its fuel is shut instead. Says whether it starts.
    pub const fn press(&mut self) -> bool {
        if self.burst {
            return false;
        }
        let stop = self.starting || (self.on && self.engine.lit());
        self.on = !stop;
        self.starting = !stop;
        self.tripped = false;
        !stop
    }

    /// Opens or shuts its brake's water by `by`; what it takes now, a share of full power's torque.
    pub const fn load(&mut self, by: f64) -> f64 {
        self.brake = (self.brake + by).clamp(0.0, BRAKE_MOST);
        self.brake
    }

    /// The share of full power's torque its brake takes at full speed.
    #[must_use]
    pub const fn brake(&self) -> f64 {
        self.brake
    }

    /// Pulls its lever back to idle at once, or pushes it to flight; says whether it is back.
    pub const fn chop(&mut self) -> bool {
        self.back = !self.back;
        self.back
    }

    /// Whether its lever is back at idle.
    #[must_use]
    pub const fn idles(&self) -> bool {
        self.back
    }

    /// The hand on its fuel opens it as soon as it turns at all, or by the book; says whether early.
    pub const fn hurry(&mut self) -> bool {
        self.early = !self.early;
        self.early
    }

    /// Sets its fuel control's upper stop too high, or right; says whether too high.
    pub const fn enrich(&mut self) -> bool {
        let right = FuelControl::new().most;
        self.control.most = if self.control.most > right { right } else { WRONG.0 };
        self.control.most > right
    }

    /// Sets its fuel control's lower stop too low, or right; says whether too low.
    pub const fn starve(&mut self) -> bool {
        let right = FuelControl::new().least;
        self.control.least = if self.control.least < right { right } else { WRONG.1 };
        self.control.least < right
    }

    /// A bird goes down its intake.
    pub const fn bird(&mut self) {
        self.bird = true;
        self.engine.swallow(BIRD);
    }

    /// Shears the coupling between its engine and its flywheel.
    pub const fn shear(&mut self) {
        self.sheared = true;
    }

    /// Breaks the little shaft that tells its fuel control how fast its output turns, or mends it; says whether it is broken. Broken, it reads nothing and calls for more.
    pub const fn deafen(&mut self) -> bool {
        self.deaf = !self.deaf;
        self.deaf
    }

    /// Takes the trip on its fuel off, or puts it back; says whether it is off.
    pub const fn untrip(&mut self) -> bool {
        self.guard = !self.guard;
        !self.guard
    }

    /// The next of [`DAYS`]; its name.
    pub fn next_day(&mut self) -> &'static str {
        self.day = (self.day + 1) % DAYS.len();
        self.name()
    }

    fn sky(&self) -> (f64, f64, &'static str) {
        DAYS.get(self.day).copied().unwrap_or((101_325.0, 288.15, "sea level, 15 °C"))
    }

    /// Its day's name.
    #[must_use]
    pub fn name(&self) -> &'static str {
        self.sky().2
    }

    /// What is wrong with it: its control's upper stop, its lower one, its compressor, its coupling, its speed's
    /// little shaft, its trip, its starting hand.
    #[must_use]
    pub const fn wrong(&self) -> [bool; 7] {
        let right = FuelControl::new();
        [
            self.control.most > right.most,
            self.control.least < right.least,
            self.bird,
            self.sheared,
            self.deaf,
            !self.guard,
            self.early,
        ]
    }

    /// Its starter's torque on its gas generator over the coming step, N·m.
    fn starter(&mut self) -> f64 {
        let cranks = self.starting && self.engine.spins() < LETS_GO;
        if let Some(s) = self.wires.get_mut(self.key) {
            s.closed = cranks;
        }
        let [full, _] = self.engine.rating().speeds;
        let speed = self.engine.spins() * full / GEARS.0;
        self.wires.set_motion(self.motor, turning(speed));
        self.reading.settled &= self.wires.solve(Seconds::new(DT)).is_ok_and(|r| r.converged);
        let drive = self.wires.drive(self.motor);
        self.wires.commit();
        match drive {
            // Its clutch lets the engine run ahead of it.
            Some(PortDrive::Torque { torque, .. }) if cranks => torque.value().max(0.0) / GEARS.0,
            _ => 0.0,
        }
    }

    /// One step.
    pub fn step(&mut self) {
        let starter = self.starter();
        let [_, full] = self.engine.rating().speeds;
        let opens = if self.early { OPENS.1 } else { OPENS.0 };
        let shut = !self.on || self.tripped || self.burst || (!self.engine.lit() && self.engine.spins() < opens);
        // At idle it is held as if its output wanted nothing.
        let hears = match (self.back, self.deaf) {
            (true, _) => 2.0,
            (_, true) => 0.0,
            _ => self.turns / full,
        };
        let fuel = self.control.meter(&self.engine, shut, hears, DT);
        let (p, t, _) = self.sky();
        let feeds = Feeds { intake: (p, t), behind: p, fuel, starter, igniter: self.starting, output: self.turns };
        let torque = self.engine.step(&feeds, DT).torque;
        let torque = if self.burst { 0.0 } else { torque };
        if self.starting && self.engine.lit() && self.engine.spins() >= LETS_GO {
            self.starting = false;
        }
        // The brake's water, solved with the speed it sets: `T = c ω²`.
        let most = self.engine.rating().power / full;
        let holds = self.brake * most * self.wheel / (full * full);
        let churns = CHURNS * most * self.turns / (full * full);
        if self.sheared {
            self.turns = (self.turns + DT * torque / WHEELS) / (1.0 + DT * churns / WHEELS);
            self.wheel /= 1.0 + DT * holds / FLYWHEEL;
        } else {
            let all = WHEELS + FLYWHEEL;
            self.turns = (self.turns + DT * torque / all) / (1.0 + DT * (holds + churns) / all);
            self.wheel = self.turns;
        }
        self.turns = self.turns.max(0.0);
        self.tripped |= self.guard && self.turns > TRIP * full;
        if self.turns > BURST * full {
            self.burst = true;
            self.turns = 0.0;
        }
        let shafts = self.shafts();
        for (angle, (_, rate)) in self.angles.iter_mut().zip(shafts) {
            *angle = (*angle + DT * rate).rem_euclid(2.0 * PI);
        }
        self.reading.time += DT;
        self.read(fuel, holds * self.wheel);
    }

    fn read(&mut self, fuel: f64, takes: f64) {
        let [first, full] = self.engine.rating().speeds;
        let does = *self.engine.does();
        let celsius = |t: f64| t - 273.15;
        let r = &mut self.reading;
        let spins = self.engine.spins();
        r.shares = [spins, self.turns / full];
        r.rpm = [spins * first, self.turns, self.wheel / GEARS.1].map(|w| w * 30.0 / PI);
        r.brake = (1e-3 * takes * self.wheel, takes * GEARS.1);
        r.gas = does.gas.map(celsius);
        r.air = (1e-5 * does.pressure, does.air);
        r.fuel = 3_600.0 * fuel;
        if let Some(b) = self.wires.get(self.battery) {
            r.volts = (b.terminal_voltage().value(), b.current().value(), b.state_of_charge());
        }
        r.surges = self.engine.surges();
        r.blades = (celsius(self.engine.blades().0), self.engine.blades().1);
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
