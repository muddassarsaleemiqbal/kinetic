//! Bench 3's motor starts (`machines.md` §6.2; AC-04 to AC-07 and EM-02 together): AC-04's 15 kW four-pole motor on a
//! fan, started direct on line, star–delta, by a soft starter or by a VFD from a stiff 400 V, 50 Hz supply, behind a
//! contactor whose class 10 overload relay is set to its full-load current; a phase can be lost while it runs. Its
//! rotor's flux is a state (EM-06), as `machines-electric.md` §3.1 asks of a motor this size, except behind the VFD,
//! whose low frequencies that model does not hold for.
//!
//! Each step is `kn-net-ac`'s own tests' coupled step (`starter_tests.rs`): the port's line from the solve, the shaft
//! (rotor and fan, 0.12 kg·m²) stepped implicitly on it, then the network committed at the step's mean rate.
//! - **Direct on line**: the motor in star across the line.
//! - **Star–delta** (AC-05): wound for 400 V in delta, started in star; the star contactor opens at 80 % of
//!   synchronous speed (a speed relay; a timer set for this load does the same), and the delta contactor closes 50 ms
//!   later (an open transition's dead time).
//! - **Soft starter** (AC-06): from half voltage to full over 5 s, then bypassed; stopped, back down over as long.
//! - **VFD** (AC-07): the motor on the drive's own output, its frequency ramped from 0.5 to 50 Hz over 5 s on a
//!   constant `V/f` law with a 20 V boost (`drive::vf`), the drive's DC link (`drive::dc_link`) fed by a six-pulse
//!   rectifier that draws from the line on a network of its own (`kn_net::ac::Rectifier`). The drive protects the motor itself, so its line has no contactor here.
//!
//! The motor warms with what it loses (`kn_couple_machines::MotorHeat`), and past its insulation's end a winding burns through
//! to its frame. A jammed shaft shows it: the relay is there to trip first, and [`MotorStart::block_relay`] takes it away.

use core::f64::consts::PI;

use kn_couple::Search;
use kn_couple_machines::MotorHeat;
use kn_electric_machine::drive::dc_link::{DcLink, Feed};
use kn_electric_machine::drive::vf::{SlipCompensation, VfLaw};
pub use kn_electric_machine::thermal::Status as Insulation;
use kn_math::Complex;
use kn_net::ac::{CLASS_10, Contactor, Fault, InductionMotor, Rectifier, SoftStarter, Source};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Farads, Henries, Hertz, Kelvin, NewtonMeters, Ohms, Radians, RadiansPerSecond, Seconds, Volts, Watts,
};

use super::specs::{OMEGA_50, ac04, ac04_heat};

const DT: f64 = 1.0 / 240.0;
/// 400 V line to line, per phase.
const PHASE: f64 = 400.0 / 1.732_050_807_568_877_2;
/// The rotor and fan's inertia, kg·m² (`kn-net-ac`'s estimate for this motor and its load).
const INERTIA: f64 = 0.12;
/// AC-04's full-load current (the relay's setting), A, and its slip there.
const FULL_LOAD: f64 = 22.05;
const FULL_SLIP: f64 = 0.028;
/// The star contactor opens at this share of synchronous speed.
const STAR_UNTIL: f64 = 0.8;
/// The open transition's dead time, steps (50 ms).
const DEAD: u32 = 12;
/// The VFD's ramp, s, its lowest frequency, Hz, where the ramp starts, and its boost, V (line to line; estimates of a fan
/// drive's settings).
const RAMP: f64 = 5.0;
const LOWEST: f64 = 0.5;
const BOOST: f64 = 20.0;
/// The most times a step behind the VFD is taken again, and how near its line's rate and its end's must then come, a
/// share of the speed (of 1 rad/s below it).
const TRIES: u32 = 12;
const CLOSE: f64 = 1e-3;
/// The VFD's efficiency from its DC link to the motor (an estimate for a 15 kW drive), its link's capacitance and
/// its rectifier's commutation resistance (estimates).
const DRIVE_EFFICIENCY: f64 = 0.97;
const LINK: f64 = 2e-3;
const RECTIFIER: f64 = 0.05;
/// AC-04's full-load torque, N·m, by which the VFD knows its slip, and the filter on that, s.
const FULL_TORQUE: f64 = 82.367;
const SLIP_LAG: f64 = 0.1;
/// What a winding burnt through half-way along leaves between its line and the frame, Ω: half of AC-04's 0.35.
const BURNT: f64 = 0.175;

/// The air round it, °C: a workshop's, where AC-04's resistances stand as given.
const AIR: f64 = 20.0;

/// How the motor is started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    /// Direct on line.
    Direct,
    /// Star, then delta.
    StarDelta,
    /// A soft starter's voltage ramp.
    Soft,
    /// A VFD's frequency ramp.
    Drive,
}

impl Method {
    /// Every method, in the order the lab steps round them.
    pub const ALL: [Self; 4] = [Self::Direct, Self::StarDelta, Self::Soft, Self::Drive];

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Direct => "direct on line",
            Self::StarDelta => "star-delta",
            Self::Soft => "soft starter",
            Self::Drive => "VFD",
        }
    }
}

/// Where the start stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Run {
    /// Not yet asked to start.
    Stopped,
    /// Running up.
    Starting,
    /// Within 5 % of its full-load speed.
    Running,
    /// Its overload relay tripped.
    Tripped,
    /// Its winding burnt through.
    Burnt,
}

/// What the bench shows each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StarterReading {
    /// Time since the bench started, s.
    pub time: f64,
    /// Where it stands.
    pub run: Run,
    /// Shaft speed, rpm.
    pub rpm: f64,
    /// The forward field's slip.
    pub slip: f64,
    /// The largest line current (for the VFD, the motor's), A RMS.
    pub amps: f64,
    /// The largest of [`Self::amps`] since the start.
    pub peak: f64,
    /// The motor's torque, N·m.
    pub torque: f64,
    /// The power taken from the line, W (for the VFD, its rectifier's).
    pub line: f64,
    /// The largest line current off the supply, A RMS (for the VFD, its rectifier's with its harmonics).
    pub line_amps: f64,
    /// The supply frequency the motor sees, Hz.
    pub hertz: f64,
    /// The relay's hottest pole as a share of its trip.
    pub relay: f64,
    /// When it reached its running speed, s after the start.
    pub started: Option<f64>,
    /// Whether a phase has been lost.
    pub single_phased: bool,
    /// The winding's temperature, °C.
    pub winding: f64,
    /// The frame's, °C.
    pub frame: f64,
    /// Where the winding stands against its insulation.
    pub insulation: Insulation,
    /// Whether its shaft is jammed.
    pub jammed: bool,
}

/// What wires the motor to its supply.
enum Wiring {
    Direct,
    StarDelta { star: Handle<Contactor>, delta: Handle<Contactor>, dead: Option<u32> },
    Soft(Handle<SoftStarter>),
    Drive { link: Box<DcLink>, law: VfLaw, front: Box<Front>, slip: Option<SlipCompensation> },
}

/// The VFD's supply side: the 400 V line and the rectifier that draws from it.
struct Front {
    net: Network<Complex>,
    rectifier: Handle<Rectifier>,
}

impl Front {
    fn new() -> Self {
        let mut net = Network::<Complex>::default();
        let [a, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        let supply = [a, b, c, Node::REFERENCE];
        net.add(Source::balanced(supply, Volts::new(PHASE), 0.0, Ohms::new(1e-6), Henries::new(1e-9)));
        net.set_frequency(RadiansPerSecond::new(OMEGA_50));
        let rectifier = net.add(Rectifier::new([a, b, c], Volts::new(400.0)));
        Self { net, rectifier }
    }

    /// Steps `link` drawing `power`, fed from the supply's voltage now, and the supply giving what the link took.
    /// Returns the power and the largest line current it drew.
    fn step(&mut self, link: &mut DcLink, power: f64) -> (f64, f64) {
        let dt = Seconds::new(DT);
        if let Some(r) = self.net.get(self.rectifier) {
            link.feed = Feed::Rectifier(r.line_voltage(), Ohms::new(RECTIFIER));
        }
        link.step(Watts::new(power), dt);
        if let Some(r) = self.net.get_mut(self.rectifier) {
            r.set_power(link.fed());
        }
        if self.net.step(dt).is_err() {
            return (0.0, 0.0);
        }
        self.net.get(self.rectifier).map_or((0.0, 0.0), |r| (r.input().re, r.line_current().value()))
    }
}

/// The motor-start bench.
pub struct MotorStart {
    method: Method,
    net: Network<Complex>,
    source: Handle<Source>,
    /// The line contactor and its overload relay (none behind a VFD).
    supply: Option<Handle<Contactor>>,
    motor: Handle<InductionMotor>,
    heat: MotorHeat,
    wiring: Wiring,
    omega: f64,
    time: f64,
    from: Option<f64>,
    reading: StarterReading,
}

/// The motor turning at `w` rad/s.
fn turning(w: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(w) }
}

/// The fan's torque against its shaft: `82.367 (ω / ω_fl)²`, which meets AC-04's motor at its full-load point.
fn fan(omega: f64) -> f64 {
    let full = (1.0 - FULL_SLIP) * OMEGA_50 / 2.0;
    82.367 * (omega / full) * (omega / full).abs()
}

impl MotorStart {
    /// The bench wired for `method`, stopped.
    #[must_use]
    pub fn new(method: Method) -> Self {
        let mut net = Network::<Complex>::default();
        let mut node = || net.node(Domain::Electric);
        let lines = [node(), node(), node()];
        let [l1, l2, l3] = lines;
        let source = Source::balanced(
            [l1, l2, l3, Node::REFERENCE],
            Volts::new(PHASE),
            0.0,
            Ohms::new(1e-6),
            Henries::new(1e-9),
        );
        let source = net.add(source);
        net.set_frequency(RadiansPerSecond::new(OMEGA_50));
        let relay = |c: Contactor| c.with_overload(Amps::new(FULL_LOAD), CLASS_10);
        let (supply, motor, wiring) = match method {
            Method::Direct | Method::Drive => {
                let [a, b, c, n] = [0; 4].map(|_| net.node(Domain::Electric));
                let motor = InductionMotor::star([a, b, c, n], ac04());
                let direct = method == Method::Direct;
                let motor = net.add(if direct { motor.with_rotor_flux() } else { motor });
                if direct {
                    let k = net.add(relay(Contactor::new([l1, l2, l3, a, b, c])));
                    (Some(k), motor, Wiring::Direct)
                } else {
                    // The drive's output is the motor's whole supply: its lines are the motor's.
                    let k = net.add(Contactor::new([l1, l2, l3, a, b, c]));
                    if let Some(c) = net.get_mut(k) {
                        c.close();
                    }
                    let law = VfLaw { rated: Volts::new(400.0), base: Hertz::new(50.0), boost: Volts::new(BOOST) };
                    let link = DcLink::new(
                        Farads::new(LINK),
                        Feed::Rectifier(Volts::new(400.0), Ohms::new(RECTIFIER)),
                        Volts::new(800.0),
                        Volts::new(1.35 * 400.0),
                    );
                    (
                        None,
                        motor,
                        Wiring::Drive { link: Box::new(link), law, front: Box::new(Front::new()), slip: None },
                    )
                }
            }
            Method::StarDelta => {
                let [u1, v1, w1, u2, v2, w2, star] = [0; 7].map(|_| net.node(Domain::Electric));
                let motor =
                    net.add(InductionMotor::new([u1, v1, w1, u2, v2, w2], ac04().delta_from_star()).with_rotor_flux());
                let k = net.add(relay(Contactor::new([l1, l2, l3, u1, v1, w1])));
                let star = net.add(Contactor::new([u2, v2, w2, star, star, star]));
                let delta = net.add(Contactor::new([u2, v2, w2, v1, w1, u1]));
                (Some(k), motor, Wiring::StarDelta { star, delta, dead: None })
            }
            Method::Soft => {
                let [x, y, z, a, b, c, n] = [0; 7].map(|_| net.node(Domain::Electric));
                let motor = net.add(InductionMotor::star([a, b, c, n], ac04()).with_rotor_flux());
                let k = net.add(relay(Contactor::new([l1, l2, l3, x, y, z])));
                let soft = net.add(
                    SoftStarter::new([x, y, z, a, b, c], 0.5, Seconds::new(RAMP)).with_soft_stop(Seconds::new(RAMP)),
                );
                (Some(k), motor, Wiring::Soft(soft))
            }
        };
        let [a, b, c] = net.get(motor).map_or([Node::REFERENCE; 3], InductionMotor::starts);
        let burns = net.add(Fault::new([a, b, c, Node::REFERENCE]).through(Ohms::new(BURNT)));
        let air = Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let heat = MotorHeat::new(ac04_heat(air), motor, Some(burns));
        let reading = StarterReading {
            time: 0.0,
            run: Run::Stopped,
            rpm: 0.0,
            slip: 1.0,
            amps: 0.0,
            peak: 0.0,
            torque: 0.0,
            line: 0.0,
            line_amps: 0.0,
            hertz: 50.0,
            relay: 0.0,
            started: None,
            single_phased: false,
            winding: AIR,
            frame: AIR,
            insulation: Insulation::Normal,
            jammed: false,
        };
        Self { method, net, source, supply, motor, heat, wiring, omega: 0.0, time: 0.0, from: None, reading }
    }

    /// How it is started.
    #[must_use]
    pub const fn method(&self) -> Method {
        self.method
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> StarterReading {
        self.reading
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Starts it (nothing once started, or burnt out, its fuses blown).
    pub fn start(&mut self) {
        if self.from.is_some() || self.reading.run == Run::Burnt {
            return;
        }
        self.from = Some(self.time);
        if let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) {
            k.close();
        }
        match &self.wiring {
            Wiring::StarDelta { star, .. } => {
                if let Some(s) = self.net.get_mut(*star) {
                    s.close();
                }
            }
            Wiring::Soft(s) => {
                if let Some(s) = self.net.get_mut(*s) {
                    s.start();
                }
            }
            Wiring::Direct | Wiring::Drive { .. } => {}
        }
        self.reading.run = Run::Starting;
    }

    /// Stops it: off its line at once, or down its soft starter's ramp first. It can be started again.
    pub fn stop(&mut self) {
        if self.from.is_none() || matches!(self.reading.run, Run::Burnt | Run::Tripped) {
            return;
        }
        self.from = None;
        (self.reading.run, self.reading.started) = (Run::Stopped, None);
        match &mut self.wiring {
            Wiring::Soft(s) => {
                if let Some(s) = self.net.get_mut(*s) {
                    s.stop();
                }
                return;
            }
            Wiring::StarDelta { star, delta, dead } => {
                *dead = None;
                for k in [*star, *delta] {
                    if let Some(k) = self.net.get_mut(k) {
                        k.open();
                    }
                }
            }
            Wiring::Direct | Wiring::Drive { .. } => {}
        }
        if let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) {
            k.open();
        }
    }

    /// Whether it has been started and not stopped.
    #[must_use]
    pub const fn started(&self) -> bool {
        self.from.is_some()
    }

    /// Has the VFD make up the motor's slip, or stop making it up; `None` with no drive.
    pub fn compensate(&mut self) -> Option<bool> {
        let Wiring::Drive { slip, .. } = &mut self.wiring else { return None };
        *slip = match slip {
            Some(_) => None,
            None => Some(SlipCompensation::new(
                Hertz::new(50.0 * FULL_SLIP),
                NewtonMeters::new(FULL_TORQUE),
                2.0,
                Seconds::new(SLIP_LAG),
            )),
        };
        Some(slip.is_some())
    }

    /// Loses the line's third phase (a blown fuse, a burnt pole). Refused, `false`, behind a VFD: its rectifier runs
    /// on from two phases and the drive's own protection is not modelled.
    pub fn lose_phase(&mut self) -> bool {
        let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) else { return false };
        k.set_pole(2, false);
        self.reading.single_phased = true;
        true
    }

    /// Jams its shaft where it stands, or frees it.
    pub const fn jam(&mut self) {
        self.reading.jammed = !self.reading.jammed;
    }

    /// Takes its overload relay away, as a worn or wrongly set one is. Refused, `false`, behind a VFD, which has none.
    pub fn block_relay(&mut self) -> bool {
        let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) else { return false };
        k.remove_overload();
        true
    }

    /// Its thermal state.
    #[must_use]
    pub const fn heat(&self) -> &MotorHeat {
        &self.heat
    }

    /// The VFD's frequency now, Hz: its ramp from the start.
    fn ramp(&self) -> f64 {
        self.from.map_or(LOWEST, |t0| (50.0 * (self.time - t0) / RAMP).clamp(LOWEST, 50.0))
    }

    /// Sets the drive's output for this step: its frequency on the ramp and its voltage on its law.
    fn drive_output(&mut self) -> f64 {
        let mut hertz = self.ramp();
        let torque = self.net.get(self.motor).map_or(0.0, |m| m.torque().value());
        if let Wiring::Drive { law, slip, .. } = &mut self.wiring {
            if let Some(slip) = slip {
                // The power across the gap is the field's torque at the field's speed.
                let now = self.reading.hertz.max(LOWEST);
                let across = Watts::new(torque * PI * now);
                hertz = slip.output(Hertz::new(hertz), (across, Hertz::new(now)), Seconds::new(DT)).value().max(LOWEST);
            }
            let running = self.from.is_some();
            let volts = if running { law.voltage(Hertz::new(hertz)).value() / 1.732_050_807_568_877_2 } else { 0.0 };
            if let Some(s) = self.net.get_mut(self.source) {
                s.set_balanced(Volts::new(volts), 0.0);
            }
            self.net.set_frequency(RadiansPerSecond::new(2.0 * PI * hertz));
        }
        hertz
    }

    /// Star–delta's transition: the star contactor opens at its speed, the delta closes after the dead time.
    fn transition(&mut self) {
        let synchronous = OMEGA_50 / 2.0;
        let Wiring::StarDelta { star, delta, dead } = &mut self.wiring else { return };
        match dead {
            None if self.from.is_some() && self.omega >= STAR_UNTIL * synchronous => {
                if let Some(s) = self.net.get_mut(*star).filter(|s| s.closed()) {
                    s.open();
                    *dead = Some(DEAD);
                }
            }
            Some(0) => {
                if let Some(d) = self.net.get_mut(*delta) {
                    d.close();
                }
                *dead = Some(u32::MAX);
            }
            Some(n) if *n != u32::MAX => *n -= 1,
            _ => {}
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let hertz = self.drive_output();
        self.transition();
        let line = self.solve_at(self.omega);
        let (torque, damping) = line.unwrap_or((0.0, 0.0));
        let mut next = (INERTIA * self.omega + DT * (torque - fan(self.omega))) / (INERTIA + DT * damping);
        if !next.is_finite() {
            next = 0.0;
        }
        if matches!(self.wiring, Wiring::Drive { .. }) {
            next = self.taken_again(line, next);
        }
        if self.reading.jammed {
            next = 0.0;
        }
        self.net.set_motion(self.motor, turning(0.5 * (self.omega + next)));
        if line.is_some() {
            self.net.commit();
            self.heat.step(&mut self.net, Seconds::new(DT));
        }
        self.omega = next;
        self.time += DT;
        // A step of the short, and the fuses before the contactor clear it, or the drive's own earth fault trip does.
        let shorted = self.reading.run == Run::Burnt && self.from.is_some();
        self.read(hertz);
        if shorted {
            self.from = None;
            if let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) {
                k.open();
            }
        }
    }

    /// The motor's line solved with it turning at `rate`: its torque at rest on that line, N·m, and its fall with its rate,
    /// N·m·s/rad. `None` where the solve fails.
    fn solve_at(&mut self, rate: f64) -> Option<(f64, f64)> {
        self.net.set_motion(self.motor, turning(rate));
        self.net.solve(Seconds::new(DT)).ok()?;
        match self.net.drive(self.motor) {
            Some(PortDrive::Torque { torque, damping }) => Some((torque.value(), damping.value())),
            _ => None,
        }
    }

    /// The step's end speed `ω'` that meets the shaft's own law there, `J (ω' − ω) = Δt (T(ω') − T_fan)`, from the first
    /// `line` and the speed `next` it ended at: taken again as the game's step is where its commit departs from
    /// its line (`docs/decisions.md` §138). Behind a drive at a low frequency it does: the torque that starts the motor is
    /// flat at standstill and gone a radian a second later, so the first line overshoots synchronous speed.
    fn taken_again(&mut self, line: Option<(f64, f64)>, mut next: f64) -> f64 {
        let Some((_, first)) = line else { return next };
        let load = fan(self.omega);
        let mut search = Search::new(vec![first.max(INERTIA / DT)]);
        let mut at = self.omega;
        for _ in 0..TRIES {
            if (next - at).abs() <= CLOSE * self.omega.abs().max(1.0) {
                break;
            }
            let Some(&[rate]) = search.next(&[at], &[next]).first_chunk() else { break };
            let Some((torque, damping)) = self.solve_at(rate) else { break };
            let end = (INERTIA * self.omega + DT * (torque - load)) / (INERTIA + DT * damping);
            if !end.is_finite() {
                break;
            }
            (at, next) = (rate, end);
        }
        next
    }

    fn read(&mut self, hertz: f64) {
        let motor = self.net.get(self.motor);
        let power = motor.map_or(0.0, |m| m.input().re);
        let contactor = self.supply.and_then(|k| self.net.get(k));
        let amps = match contactor {
            Some(k) => k.currents().iter().fold(0.0_f64, |a, i| a.max(i.value())),
            None => motor.map_or(0.0, |m| m.currents().iter().fold(0.0_f64, |a, i| a.max(i.value()))),
        };
        let (line, line_amps) = match &mut self.wiring {
            Wiring::Drive { link, front, .. } => front.step(link, power / DRIVE_EFFICIENCY),
            _ => (power, amps),
        };
        let r = &mut self.reading;
        r.time = self.time;
        r.rpm = self.omega * 30.0 / PI;
        r.slip = motor.map_or(1.0, InductionMotor::slip);
        r.amps = amps;
        r.torque = motor.map_or(0.0, |m| m.torque().value());
        r.line = line;
        r.line_amps = line_amps;
        r.hertz = hertz;
        r.relay = contactor.map_or(0.0, Contactor::heat);
        if self.from.is_some() {
            r.peak = r.peak.max(amps);
        }
        let heat = self.heat.heat();
        (r.winding, r.frame) = (heat.winding().to_celsius(), heat.frame().to_celsius());
        r.insulation = heat.status();
        if r.insulation == Insulation::Failed {
            r.run = Run::Burnt;
        } else if contactor.is_some_and(Contactor::tripped) {
            r.run = Run::Tripped;
        } else if r.run == Run::Starting && self.omega >= 0.95 * (1.0 - FULL_SLIP) * OMEGA_50 / 2.0 {
            r.run = Run::Running;
            r.started = self.from.map(|t0| self.time - t0);
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
