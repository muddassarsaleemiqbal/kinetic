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
//!   constant `V/f` law with a boost of 1.4 times its stator's own drop (`drive::vf`), the drive's DC link (`drive::dc_link`) fed by a six-pulse
//!   rectifier that draws from the line on a network of its own (`kn_net::ac::Rectifier`). The drive protects the motor
//!   itself (`drive::limit`), so its line has no contactor here.
//!
//! [`Model::Catalogue`] puts another motor of the same power on the same bench, a present-day one found from its catalogue line
//! ([`kn_net::ac::MotorPlate`]): it slips half as much, and its two cages start it as hard.
//!
//! The motor warms with what it loses (`kn_couple_machines::MotorHeat`), and past its insulation's end a winding burns through
//! to its frame. A jammed shaft shows it: the relay is there to trip first, and [`MotorStart::block_relay`] takes it away.

use core::f64::consts::PI;

use kn_couple::Search;
use kn_couple_machines::MotorHeat;
use kn_electric_machine::drive::heatsink::HeatSink;
use kn_electric_machine::drive::limit::CurrentLimit;
pub use kn_electric_machine::thermal::Status as Insulation;
use kn_math::Complex;
use kn_net::ac::{CLASS_10, Contactor, Fault, InductionMotor, SoftStarter, Source};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{Amps, Henries, Kelvin, Ohms, Radians, RadiansPerSecond, Seconds, Volts};

use super::specs::OMEGA_50;

mod devices;
mod drive;
mod earthing;
mod model;
use drive::Vfd;
pub use earthing::EarthReading;
use earthing::Earthing;
pub use model::Model;
use model::Rated;

const DT: f64 = 1.0 / 240.0;
/// 400 V line to line, per phase.
const PHASE: f64 = 400.0 / 1.732_050_807_568_877_2;
/// The star contactor opens at this share of synchronous speed.
const STAR_UNTIL: f64 = 0.8;
/// The open transition's dead time, steps (50 ms).
const DEAD: u32 = 12;
/// The VFD's ramp, s, and its lowest frequency, Hz, where the ramp starts (estimates of a fan drive's settings).
const RAMP: f64 = 5.0;
const LOWEST: f64 = 0.5;
/// The most times a step behind the VFD is taken again, and how near its line's rate and its end's must then come, a
/// share of the speed (of 1 rad/s below it).
const TRIES: u32 = 12;
const CLOSE: f64 = 1e-3;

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
    /// The relay's hottest pole, or the drive's overload, as a share of its trip.
    pub relay: f64,
    /// Whether the drive is holding the motor back to its current limit.
    pub limiting: bool,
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
    /// The soft starter's or the drive's devices' temperature and their heat sink's, °C.
    pub devices: Option<(f64, f64)>,
    /// How its supply stands to earth: `None` behind a drive, whose output has no star point.
    pub earth: Option<EarthReading>,
}

/// What wires the motor to its supply.
enum Wiring {
    Direct,
    StarDelta { star: Handle<Contactor>, delta: Handle<Contactor>, dead: Option<u32> },
    Soft(Handle<SoftStarter>),
    Drive(Box<Vfd>),
}

/// The motor-start bench.
pub struct MotorStart {
    method: Method,
    model: Model,
    rated: Rated,
    net: Network<Complex>,
    source: Handle<Source>,
    /// The line contactor and its overload relay (none behind a VFD).
    supply: Option<Handle<Contactor>>,
    motor: Handle<InductionMotor>,
    heat: MotorHeat,
    wiring: Wiring,
    /// The heat sink of its starter's devices, if it has any.
    sink: Option<HeatSink>,
    earthing: Option<Earthing>,
    omega: f64,
    time: f64,
    from: Option<f64>,
    reading: StarterReading,
}

/// The motor turning at `w` rad/s.
fn turning(w: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(w) }
}

impl MotorStart {
    /// The bench with `model` wired for `method`, stopped. `None` if no circuit fits the model's plate.
    #[must_use]
    pub fn new(method: Method, model: Model) -> Option<Self> {
        let air = Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let rated = Rated::new(model, air)?;
        let mut net = Network::<Complex>::default();
        let mut node = || net.node(Domain::Electric);
        let (lines, point) = ([node(), node(), node()], node());
        let [l1, l2, l3] = lines;
        let source = Source::balanced(
            [l1, l2, l3, if method == Method::Drive { Node::REFERENCE } else { point }],
            Volts::new(PHASE),
            0.0,
            Ohms::new(1e-6),
            Henries::new(1e-9),
        );
        let source = net.add(source);
        net.set_frequency(RadiansPerSecond::new(OMEGA_50));
        let relay = |c: Contactor| c.with_overload(Amps::new(rated.amps), CLASS_10);
        let (supply, motor, wiring) = match method {
            Method::Direct | Method::Drive => {
                let [a, b, c, n] = [0; 4].map(|_| net.node(Domain::Electric));
                let motor = InductionMotor::star([a, b, c, n], rated.circuit);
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
                    (None, motor, Wiring::Drive(Box::new(Vfd::new(&rated))))
                }
            }
            Method::StarDelta => {
                let [u1, v1, w1, u2, v2, w2, star] = [0; 7].map(|_| net.node(Domain::Electric));
                let motor = net.add(
                    InductionMotor::new([u1, v1, w1, u2, v2, w2], rated.circuit.delta_from_star()).with_rotor_flux(),
                );
                let k = net.add(relay(Contactor::new([l1, l2, l3, u1, v1, w1])));
                let star = net.add(Contactor::new([u2, v2, w2, star, star, star]));
                let delta = net.add(Contactor::new([u2, v2, w2, v1, w1, u1]));
                (Some(k), motor, Wiring::StarDelta { star, delta, dead: None })
            }
            Method::Soft => {
                let [x, y, z, a, b, c, n] = [0; 7].map(|_| net.node(Domain::Electric));
                let motor = net.add(InductionMotor::star([a, b, c, n], rated.circuit).with_rotor_flux());
                let k = net.add(relay(Contactor::new([l1, l2, l3, x, y, z])));
                let soft = net.add(
                    SoftStarter::new([x, y, z, a, b, c], 0.5, Seconds::new(RAMP)).with_soft_stop(Seconds::new(RAMP)),
                );
                (Some(k), motor, Wiring::Soft(soft))
            }
        };
        let [a, b, c] = net.get(motor).map_or([Node::REFERENCE; 3], InductionMotor::starts);
        let burns = net.add(Fault::new([a, b, c, Node::REFERENCE]).through(rated.burnt()));
        let earthing = (method != Method::Drive).then(|| Earthing::new(&mut net, point, lines, [a, b, c]));
        let heat = MotorHeat::new(rated.heat.clone(), motor, Some(burns));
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
            limiting: false,
            started: None,
            single_phased: false,
            winding: AIR,
            frame: AIR,
            insulation: Insulation::Normal,
            jammed: false,
            devices: None,
            earth: None,
        };
        let sink = devices::sink(&wiring);
        Some(Self {
            method,
            model,
            rated,
            net,
            source,
            supply,
            motor,
            heat,
            wiring,
            sink,
            earthing,
            omega: 0.0,
            time: 0.0,
            from: None,
            reading,
        })
    }

    /// Which motor it starts.
    #[must_use]
    pub const fn model(&self) -> Model {
        self.model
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
        // Its devices must have cooled first.
        if self.sink.as_mut().is_some_and(|s| !s.reset()) {
            return;
        }
        self.from = Some(self.time);
        if let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) {
            k.close();
        }
        match &mut self.wiring {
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
            Wiring::Drive(d) => d.limit.reset(),
            Wiring::Direct => {}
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
            Wiring::Direct | Wiring::Drive(_) => {}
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
        let Wiring::Drive(d) = &mut self.wiring else { return None };
        Some(d.compensate())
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

    /// Takes its overload relay away, as a worn or wrongly set one is, or switches the drive's overload trip off.
    pub fn block_relay(&mut self) {
        if let Wiring::Drive(d) = &mut self.wiring {
            d.limit.guards = false;
        }
        if let Some(k) = self.supply.and_then(|k| self.net.get_mut(k)) {
            k.remove_overload();
        }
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

    /// Sets the drive's output for this step: its frequency on the ramp and its voltage on its law, as far as its current
    /// limit lets it.
    fn drive_output(&mut self) -> f64 {
        let set = self.ramp();
        let Wiring::Drive(d) = &mut self.wiring else { return set };
        let torque = self.net.get(self.motor).map_or(0.0, |m| m.torque().value());
        let (hertz, volts) = d.output(set, torque, &self.reading);
        let volts = if self.from.is_some() { volts / 1.732_050_807_568_877_2 } else { 0.0 };
        if let Some(s) = self.net.get_mut(self.source) {
            s.set_balanced(Volts::new(volts), 0.0);
        }
        self.net.set_frequency(RadiansPerSecond::new(2.0 * PI * hertz));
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

    /// Lifts its supply's star point off earth, or joins it again; and says whether it is earthed. `None` behind a drive.
    pub fn earth(&mut self) -> Option<bool> {
        Some(self.earthing.as_ref()?.switch(&mut self.net))
    }

    /// One more phase of the motor's cable chafes through to its frame, or, with two through, it has a new cable; and says how many touch. `None` behind a drive.
    pub fn chafe(&mut self) -> Option<u32> {
        Some(self.earthing.as_ref()?.chafe(&mut self.net))
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let hertz = self.drive_output();
        self.transition();
        let line = self.solve_at(self.omega);
        let (torque, damping) = line.unwrap_or((0.0, 0.0));
        let inertia = self.rated.inertia;
        let mut next = (inertia * self.omega + DT * (torque - self.rated.fan(self.omega))) / (inertia + DT * damping);
        if !next.is_finite() {
            next = 0.0;
        }
        if matches!(self.wiring, Wiring::Drive(_)) {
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
        let hot = self.heat_devices() && self.from.is_some();
        if hot {
            self.reading.run = Run::Tripped;
            if let Wiring::Soft(s) = self.wiring
                && let Some(s) = self.net.get_mut(s)
            {
                s.cut();
            }
        }
        let earthed = self.earthing.as_ref().is_some_and(|e| e.releases(&self.net, self.rated.amps));
        if earthed && self.from.is_some() {
            self.reading.run = Run::Tripped;
        }
        if shorted || hot || earthed {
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
        let (load, inertia) = (self.rated.fan(self.omega), self.rated.inertia);
        let mut search = Search::new(vec![first.max(inertia / DT)]);
        let mut at = self.omega;
        for _ in 0..TRIES {
            if (next - at).abs() <= CLOSE * self.omega.abs().max(1.0) {
                break;
            }
            let Some(&[rate]) = search.next(&[at], &[next]).first_chunk() else { break };
            let Some((torque, damping)) = self.solve_at(rate) else { break };
            let end = (inertia * self.omega + DT * (torque - load)) / (inertia + DT * damping);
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
            Wiring::Drive(d) => d.feed(power, devices::lost(&self.rated, amps)),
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
        let drive = if let Wiring::Drive(d) = &self.wiring { Some(&d.limit) } else { None };
        r.relay = contactor.map_or(0.0, Contactor::heat) + drive.map_or(0.0, CurrentLimit::heat);
        r.limiting = drive.is_some_and(CurrentLimit::limiting);
        if self.from.is_some() {
            r.peak = r.peak.max(amps);
        }
        r.earth = self.earthing.as_ref().map(|e| e.reading(&self.net));
        let heat = self.heat.heat();
        (r.winding, r.frame) = (heat.winding().to_celsius(), heat.frame().to_celsius());
        r.insulation = heat.status();
        if r.insulation == Insulation::Failed {
            r.run = Run::Burnt;
        } else if contactor.is_some_and(Contactor::tripped) {
            r.run = Run::Tripped;
        } else if self.from.is_some() && drive.is_some_and(CurrentLimit::tripped) {
            r.run = Run::Tripped;
            self.from = None;
        } else if r.run == Run::Starting && r.rpm >= 0.95 * self.rated.rpm() {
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
