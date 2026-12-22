//! Bench 3's hoist (`machines-electric.md` §4.3, §6; `PLAN.md` §23.1): a 2.5 t rope hoist whose 5.5 kW motor hangs on a variable-frequency drive.
//!
//! - **Lifting,** the drive draws from the line through its rectifier and the motor turns a gear and a drum.
//! - **Lowering,** the load turns the motor over its field's speed and the motor gives its power back. The rectifier lets none of it
//!   out, so the DC link's voltage rises until a chopper burns it in a **braking resistor** ([`DcLink::with_chopper`]).
//! - **With that resistor burnt out** the link is at its overvoltage trip in a fraction of a second. The drive lets go of its motor, and
//!   the spring brake, held off only while the drive runs, falls in and stops the load.
//! - **With oil on that brake** nothing stops it: the load runs away to the floor.
//!
//! Its rope is a spring, its brake dry friction, and its gear loses a share of what goes through it either way.

use core::f64::consts::PI;

use kn_electric_machine::drive::dc_link::{Chopper, DcLink, Feed};
use kn_electric_machine::drive::limit::CurrentLimit;
use kn_electric_machine::drive::vf::{SlipCompensation, VfLaw};
use kn_math::Complex;
use kn_net::ac::{InductionMotor, MotorPlate, Source};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Farads, Henries, Hertz, Kelvin, NewtonMeters, Ohms, Radians, RadiansPerSecond, Seconds, Volts, Watts,
};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// The motor's speed at full load, rad/s, and its rotor's inertia with its brake's disc, kg·m².
const SPEED: f64 = 1_460.0 * PI / 30.0;
const INERTIA: f64 = 0.04;
/// The drum's radius, m, the gear before it, and what that lets through.
const DRUM: f64 = 0.10;
const GEAR: f64 = 76.0;
const EFFICIENCY: f64 = 0.92;
/// The rope's stiffness, N/m: 9 mm of six strands, some 4 m of it with its hook block; its damping, N·s/m (estimates).
const ROPE: (f64, f64) = (1.0e6, 6.0e3);
/// The highest its hook goes, m.
const TOP: f64 = 4.0;
/// Its brake's torque, N·m at the motor: 1.8 times its rated load's; and how long it takes to fall in, s.
const BRAKE: f64 = 58.0;
const FALLS: f64 = 0.08;
/// What is left of it with oil on its lining.
const OILY: f64 = 0.35;
/// The least frequency the drive puts out, and at which the brake is let off and falls in, Hz; and how fast it ramps, Hz/s.
const LEAST: f64 = 2.5;
const RAMP: f64 = 25.0;
/// The drive from its link to its motor.
const DRIVE: f64 = 0.97;
/// Its link: its capacitor, its trip, and the resistor with the voltages it comes on and off at.
const LINK: f64 = 6e-4;
const TRIP: f64 = 800.0;
const RESISTOR: (f64, f64, f64) = (60.0, 760.0, 720.0);
/// How many times a step's motor line is taken again at the speed it ends at, and how near is near enough, rad/s.
const TRIES: usize = 8;
const CLOSE: f64 = 1e-3;
/// The parts of a step that the rope is taken in.
const PARTS: u32 = 8;

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HoistReading {
    /// Time, s.
    pub time: f64,
    /// The drive's frequency, Hz, under none while it lowers, and its motor's speed, r/min, and line current, A.
    pub motor: (f64, f64, f64),
    /// What the motor takes from the drive, kW; under none where it gives.
    pub power: f64,
    /// The link's voltage, what the line feeds it and what its resistor burns, kW.
    pub link: (f64, f64, f64),
    /// Whether the drive has tripped on its link's voltage.
    pub tripped: bool,
    /// Whether the brake holds.
    pub braked: bool,
    /// The load's height over the floor, m, and its speed, m/s, up.
    pub load: (f64, f64),
    /// The rope's pull, kN, and the most since it was last lifted off the floor.
    pub rope: (f64, f64),
    /// How fast it last met the floor, m/s.
    pub landed: f64,
    /// What the resistor has burnt, kJ.
    pub burnt: f64,
}

/// The hoist.
pub struct Hoist {
    net: Network<Complex>,
    source: Handle<Source>,
    motor: Handle<InductionMotor>,
    link: DcLink,
    law: VfLaw,
    slip: SlipCompensation,
    limit: CurrentLimit,
    /// The button: 1 up, −1 down, 0 let go.
    button: f64,
    /// The drive's frequency, signed up, Hz, before its slip is made up.
    set: f64,
    /// The brake: 0 off to 1 in; whether its lining is oily.
    brake: f64,
    oily: bool,
    mass: f64,
    /// The motor's speed, rad/s, the drum's rope paid in, m, the load's height and speed.
    omega: f64,
    wound: f64,
    height: f64,
    rise: f64,
    torque: f64,
    reading: HoistReading,
}

impl Hoist {
    /// The hoist with `mass` kg lying on the floor under a slack rope. `None` if no circuit fits its motor's plate.
    #[must_use]
    pub fn new(mass: f64) -> Option<Self> {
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
        let mut net = Network::<Complex>::default();
        let [a, b, c, n] = [0; 4].map(|_| net.node(Domain::Electric));
        let feed =
            Source::balanced([a, b, c, Node::REFERENCE], Volts::new(0.0), 0.0, Ohms::new(1e-6), Henries::new(1e-9));
        let source = net.add(feed);
        let motor = net.add(InductionMotor::star([a, b, c, n], fitted.circuit));
        let rated = plate.current().value();
        let drop = 1.732_050_807_568_877_2 * rated * fitted.circuit.r1.value();
        let slip = 50.0 * (1.0 - SPEED / (50.0 * PI));
        Some(Self {
            net,
            source,
            motor,
            link: DcLink::new(Farads::new(LINK), rectifier(), Volts::new(TRIP), Volts::new(1.35 * 400.0))
                .with_chopper(chopper()),
            law: VfLaw { rated: Volts::new(400.0), base: Hertz::new(50.0), boost: Volts::new(1.4 * drop) },
            slip: SlipCompensation::new(Hertz::new(slip), NewtonMeters::new(5.5e3 / SPEED), 2.0, Seconds::new(0.1)),
            limit: CurrentLimit::new(Amps::new(rated)),
            button: 0.0,
            set: 0.0,
            brake: 1.0,
            oily: false,
            mass: mass.max(1.0),
            omega: 0.0,
            wound: 0.0,
            height: 0.0,
            rise: 0.0,
            torque: 0.0,
            reading: HoistReading { braked: true, ..HoistReading::default() },
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> HoistReading {
        self.reading
    }

    /// How much rope its drum has wound in, m, the drum's radius, the motor's turns for one of the drum's, and how high its load can go, m.
    #[must_use]
    pub const fn drum(&self) -> [f64; 4] {
        [self.wound, DRUM, GEAR, TOP]
    }

    /// Its load, kg.
    #[must_use]
    pub const fn mass(&self) -> f64 {
        self.mass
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

    /// Burns its braking resistor out, or fits a new one; says whether it is out.
    pub fn burn(&mut self) -> bool {
        let out = self.link.chopper().is_some();
        self.link.set_chopper(if out { None } else { Some(chopper()) });
        out
    }

    /// Gets oil on its brake's lining, or cleans it; says whether it is oily.
    pub const fn oil(&mut self) -> bool {
        self.oily = !self.oily;
        self.oily
    }

    /// Resets the drive after a trip.
    pub fn reset(&mut self) {
        self.link.reset();
        self.limit.reset();
    }

    /// The drive's output for the coming step: its frequency, over none, which way its field turns, and whether it runs.
    fn drive(&mut self) -> (f64, f64, bool) {
        let up = if self.height > TOP && self.button > 0.0 { 0.0 } else { self.button };
        let to = if self.link.tripped() { 0.0 } else { 50.0 * up };
        let was = self.set;
        self.set = if self.link.tripped() { 0.0 } else { was + (to - was).clamp(-RAMP * DT, RAMP * DT) };
        if to.abs() > 0.0 && self.set.abs() < LEAST {
            self.set = LEAST * to.signum();
        }
        let runs = self.set.abs() >= LEAST;
        let way = if self.set < 0.0 { -1.0 } else { 1.0 };
        let now = self.reading.motor.0.abs().max(LEAST);
        let across = Watts::new(way * self.torque * PI * now);
        let dt = Seconds::new(DT);
        let hertz = self.slip.output(Hertz::new(self.set.abs()), (across, Hertz::new(now)), dt).value().max(1.0);
        let least = (Hertz::new(hertz), Hertz::new(1.0));
        let (hertz, share) = self.limit.output(least, Amps::new(self.reading.motor.2), dt);
        let volts = if runs { share * self.law.voltage(hertz).value() / 1.732_050_807_568_877_2 } else { 0.0 };
        if let Some(s) = self.net.get_mut(self.source) {
            s.set_balanced(Volts::new(volts), 0.0);
        }
        self.net.set_frequency(RadiansPerSecond::new(2.0 * PI * hertz.value()));
        (hertz.value(), way, runs)
    }

    /// The motor's line at `rate`, up: its torque at rest on it and its fall with speed.
    fn line(&mut self, rate: f64, way: f64) -> (f64, f64) {
        let motion = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(way * rate) };
        self.net.set_motion(self.motor, motion);
        if self.net.solve(Seconds::new(DT)).is_err() {
            return (0.0, 0.0);
        }
        match self.net.drive(self.motor) {
            Some(PortDrive::Torque { torque, damping }) => (way * torque.value(), damping.value()),
            _ => (0.0, 0.0),
        }
    }

    /// The shaft, the rope and the load through a step on the motor's `line`: how they end.
    fn moves(&self, (torque, damping): (f64, f64)) -> Moves {
        let h = DT / f64::from(PARTS);
        let arm = DRUM / GEAR;
        let grips = BRAKE * self.brake * if self.oily { OILY } else { 1.0 };
        let mut m =
            Moves { omega: self.omega, wound: self.wound, height: self.height, rise: self.rise, most: 0.0, met: 0.0 };
        for _ in 0..PARTS {
            let pull = rope(m.wound - m.height, m.omega * arm - m.rise);
            // The gear loses its share from whichever side drives it, and that and the brake only ever hold back.
            let holds = grips + (1.0 - EFFICIENCY) * pull * arm;
            let free = INERTIA * m.omega + h * (torque - pull * arm);
            let still = INERTIA + h * damping;
            m.omega = free.signum() * (free.abs() - h * holds).max(0.0) / still;
            m.wound += h * m.omega * arm;
            let pull = rope(m.wound - m.height, m.omega * arm - m.rise);
            m.most = m.most.max(pull);
            m.rise += h * (pull / self.mass - G);
            m.height += h * m.rise;
            if m.height <= 0.0 && m.rise < 0.0 {
                m.met = m.met.max(-m.rise);
                (m.height, m.rise) = (0.0, 0.0);
            }
        }
        m
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (hertz, way, runs) = self.drive();
        // The brake's coil is fed while the drive runs, and its springs push it in when that ends.
        let to = if runs { 0.0 } else { 1.0 };
        self.brake += (to - self.brake).clamp(-DT / FALLS, DT / FALLS);
        let mut rate = self.omega;
        let mut m = self.moves((0.0, 0.0));
        if runs {
            for _ in 0..TRIES {
                let line = self.line(rate, way);
                self.torque = line.0 - line.1 * rate;
                m = self.moves(line);
                if (m.omega - rate).abs() < CLOSE {
                    break;
                }
                rate = m.omega;
            }
            self.net.commit();
        } else {
            self.torque = 0.0;
        }
        let motor = self.net.get(self.motor).filter(|_| runs);
        let power = motor.map_or(0.0, |m| m.input().re);
        let amps = motor.map_or(0.0, |m| m.currents().iter().fold(0.0_f64, |a, i| a.max(i.value())));
        self.link.step(Watts::new(if power > 0.0 { power / DRIVE } else { power * DRIVE }), Seconds::new(DT));
        (self.omega, self.wound, self.height, self.rise) = (m.omega, m.wound, m.height, m.rise);
        let r = &mut self.reading;
        r.time += DT;
        r.motor = (if runs { way * hertz } else { 0.0 }, self.omega * 30.0 / PI, amps);
        r.power = 1e-3 * power;
        r.link = (self.link.voltage().value(), 1e-3 * self.link.fed().value(), 1e-3 * self.link.braked().value());
        r.burnt += r.link.2 * DT;
        r.tripped = self.link.tripped();
        r.braked = self.brake > 0.5;
        r.load = (self.height, self.rise);
        let pull = 1e-3 * rope(self.wound - self.height, self.omega * DRUM / GEAR - self.rise);
        r.rope = (pull, if self.height <= 0.0 { 0.0 } else { r.rope.1.max(1e-3 * m.most) });
        if m.met > 0.0 && r.load.0 <= 0.0 && m.met > 0.01 {
            r.landed = m.met;
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

/// How a step ends, the rope's most pull in it, N, and how fast the load met the floor, m/s.
struct Moves {
    omega: f64,
    wound: f64,
    height: f64,
    rise: f64,
    most: f64,
    met: f64,
}

/// The rope's pull, N, stretched by `long` and stretching at `rate`: it does not push.
fn rope(long: f64, rate: f64) -> f64 {
    if long > 0.0 { (ROPE.0 * long + ROPE.1 * rate).max(0.0) } else { 0.0 }
}

/// The drive's rectifier on a 400 V line.
const fn rectifier() -> Feed {
    Feed::Rectifier(Volts::new(400.0), Ohms::new(0.1))
}

const fn chopper() -> Chopper {
    let (ohms, on, off) = RESISTOR;
    Chopper { resistor: Ohms::new(ohms), on: Volts::new(on), off: Volts::new(off) }
}

#[cfg(test)]
mod tests;
