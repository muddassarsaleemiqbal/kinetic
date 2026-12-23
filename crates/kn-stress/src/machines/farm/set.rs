//! One genset: MECH-06's engine, its alternator through the Norton handoff, its AVR, and the shaft they share.

use kn_couple_machines::{EngineMeter, GeneratorLink, MachineMeter, PowerBalance, Terminal};
use kn_electric_machine::synchronous::protection::{Bounds, Limits, Protection, Settings, Trip};
use kn_electric_machine::synchronous::{Avr, SyncMachine};
use kn_engine::engine::{Engine, Inputs};
use kn_math::Complex;
use kn_net::ac::{Breaker, Fault};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Amps, Kelvin, Ohms, Radians, RadiansPerSecond, Seconds};

use super::warmth::{Warmth, WarmthReading};
use crate::machines::specs::{Genset, OMEGA_50, SET_SPEED, regulator};

/// Its starter's torque at the crank from rest, N·m, the speed it runs out at, rad/s, and the speed it is let go at.
const STARTER: f64 = 420.0;
const CRANKS: f64 = 42.0;
const FIRES: f64 = 38.0;
/// The field, per unit, that its iron's residual flux stands for (an estimate: some 4 % of rated voltage at rated speed), and the voltage
/// under which it matters.
const RESIDUAL: f64 = 0.04;
const BUILDS: f64 = 0.2;
/// What is left between its phases where its winding has burnt through, per unit of its base impedance (an estimate).
const CHARRED: f64 = 0.02;
/// The air round it, °C.
const AIR: f64 = 25.0;
/// The balance's window, s.
const WINDOW: f64 = 1.0;

/// A set's reading.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SetReading {
    /// Its shaft's speed, rpm.
    pub rpm: f64,
    /// Its electrical frequency, Hz.
    pub hertz: f64,
    /// Its terminal voltage, per unit of rated (forward sequence).
    pub volts: f64,
    /// Its active output, W.
    pub power: f64,
    /// Its reactive output, var.
    pub reactive: f64,
    /// Its field voltage, per unit.
    pub field: f64,
    /// Its rack, 0 to 1.
    pub rack: f64,
    /// Its boost, bar gauge.
    pub boost: f64,
    /// Its last cycle's `λ`.
    pub lambda: f64,
    /// Its rotor angle against its frame, degrees.
    pub delta: f64,
    /// Whether its breaker is closed.
    pub closed: bool,
    /// Why its protection opened its breaker, until it is synchronised again.
    pub trip: Option<Trip>,
    /// Whether its engine has fuel.
    pub fuelled: bool,
    /// Its alternator's heat.
    #[serde(default)]
    pub warmth: WarmthReading,
}

/// One genset on a farm.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Set {
    make: Genset,
    pub(super) engine: Engine,
    pub(super) machine: SyncMachine,
    pub(super) avr: Avr,
    pub(super) link: GeneratorLink,
    pub(crate) breaker: Handle<Breaker>,
    /// Its shaft.
    pub(super) theta: f64,
    pub(super) omega: f64,
    /// Its own frame, while its breaker is open: angle and electrical frequency.
    pub(crate) own: (f64, f64),
    pub(super) terminal: Terminal,
    engine_meter: EngineMeter,
    machine_meter: MachineMeter,
    pub(super) balances: (PowerBalance, PowerBalance),
    /// Its protection relays, and whether its engine has fuel.
    relay: Protection,
    bounds: Bounds,
    fuelled: bool,
    /// Whether its starter turns it, and whether its tank is dry.
    #[serde(default)]
    cranked: bool,
    #[serde(default)]
    dry: bool,
    /// Whether its exciter works.
    excited: bool,
    /// Whether its regulator's sensing lead is whole.
    sensed: bool,
    warmth: Warmth,
    pub(super) reading: SetReading,
}

impl Set {
    /// A `make` of set at `rpm` on `bus` through its own breaker, its governor's droop `droop`; `None` if its engine cannot be
    /// built.
    pub(crate) fn new(
        net: &mut Network<Complex>,
        make: Genset,
        bus: [Node; 3],
        (rpm, droop): (f64, f64),
        closed: bool,
    ) -> Option<Self> {
        let mut spec = make.engine(droop)?;
        let omega = rpm * core::f64::consts::PI / 30.0;
        if let Some(g) = spec.governor.as_mut() {
            g.setpoint = omega;
        }
        let engine = Engine::new(spec, 0.0, 101_325.0, 298.15, 363.15).ok()?;
        let own: [Node; 3] = core::array::from_fn(|_| net.node(Domain::Electric));
        let link = GeneratorLink::new(net, [own[0], own[1], own[2], Node::REFERENCE]);
        // A moulded-case breaker one size over the set's rated current, its instantaneous release at 10 In.
        let rated = make.breaker();
        let mut breaker = Breaker::moulded_case(
            [own[0], own[1], own[2], bus[0], bus[1], bus[2]],
            rated,
            Amps::new(10.0 * rated.value()),
        );
        if !closed {
            breaker.open();
        }
        let breaker = net.add(breaker);
        let books = engine.books;
        let machine = SyncMachine::new(make.alternator(), 1.0);
        let charred = Ohms::new(CHARRED * machine.params().base_impedance());
        let burns = net.add(Fault::new([own[0], own[1], own[2], Node::REFERENCE]).through(charred));
        let warmth = Warmth::new(&machine, Kelvin::from_celsius(AIR)?, burns);
        Some(Self {
            make,
            engine,
            machine,
            avr: Avr::new(regulator(0.0), 1.0),
            link,
            breaker,
            theta: 0.0,
            omega,
            own: (0.0, 2.0 * omega),
            terminal: Terminal {
                voltages: [Complex::ZERO; 3],
                currents: [Complex::ZERO; 3],
                sensitivity: Complex::ZERO,
            },
            engine_meter: EngineMeter::new(&books),
            machine_meter: MachineMeter::new(),
            balances: (PowerBalance::default(), PowerBalance::default()),
            relay: Protection::new(Settings::DIESEL),
            bounds: Bounds::new(Limits::DIESEL),
            fuelled: true,
            cranked: false,
            dry: false,
            excited: true,
            sensed: true,
            warmth,
            reading: SetReading::default(),
        })
    }

    /// Turns its shaft and its own frame so that its phase A stands at `angle` (electrical, rad): an engine already
    /// running when it is first looked at stands at any angle.
    pub(crate) fn turn(&mut self, angle: f64) {
        self.theta = angle / (f64::from(self.machine.params().poles) / 2.0);
        self.own.0 = angle;
    }

    /// Its electrical speed, rad/s.
    pub(crate) fn electrical(&self) -> f64 {
        f64::from(self.machine.params().poles) / 2.0 * self.omega
    }

    /// Sets its motion against `frame` (angle, electrical frequency) and stamps it.
    pub(crate) fn stamp(&mut self, net: &mut Network<Complex>, frame: (f64, f64)) {
        self.machine.set_motion(
            Radians::new(self.theta),
            RadiansPerSecond::new(self.omega),
            Radians::new(frame.0),
            RadiansPerSecond::new(frame.1),
        );
        self.link.before(net, &self.machine);
    }

    /// After the network's step: the machine, the AVR, the engine and the shaft over `dt`, against `frame`.
    pub(crate) fn advance(&mut self, net: &mut Network<Complex>, frame: (f64, f64), dt: f64) {
        let p = *self.machine.params();
        // Too high a voltage opens its field's breaker with its own: nothing else would bring it down.
        let shut = self.trip() == Some(Trip::OverVoltage);
        // Its regulator feeds the field from its own terminals: on a dead machine it is the iron's residual flux that begins it.
        let still = self.reading.volts < BUILDS;
        let begins = if still { RESIDUAL * self.electrical() / p.rated.value() } else { 0.0 };
        let efd = if self.excited && !shut && !self.warmth.burnt() { self.avr.efd().max(begins) } else { 0.0 };
        let h = Seconds::new(dt);
        self.terminal = self.link.after(net, &mut self.machine, efd, h);
        let (active, reactive) = self.terminal.power();
        let v = self.terminal.voltage() / p.phase_voltage();
        let nu = self.electrical() / p.rated.value();
        self.avr.step_sensing((if self.sensed { v } else { 0.0 }, v), reactive / p.rating.value(), nu, h);
        let rate = RadiansPerSecond::new(self.omega);
        self.machine_meter.record(&self.machine, &self.terminal, rate, RadiansPerSecond::new(frame.1), h);
        let out = self
            .engine
            .step(&Inputs { fuel_on: self.fuelled && !self.dry, ..Inputs::warm(self.theta, self.omega, dt, 0.0) });
        self.engine_meter.record(&out, rate, h);
        let drive = self.machine.drive();
        let j = self.make.inertia();
        self.cranked &= self.omega < FIRES;
        let starter = if self.cranked { STARTER * (1.0 - self.omega / CRANKS) } else { 0.0 };
        let rubs = self.warmth.rubs();
        let w = (j * self.omega + dt * (out.torque + drive.torque.value() + starter - rubs))
            / (j + dt * (out.damping + drive.damping.value()));
        self.omega = if w.is_finite() { w.max(0.0) } else { 0.0 };
        self.warmth.step(net, &self.machine, (efd, v, self.omega), h);
        self.theta += self.omega * dt;
        if self.engine_meter.time().value() >= WINDOW - 0.5 * dt {
            let books = self.engine.books;
            self.balances = (self.engine_meter.balance(&books), self.machine_meter.balance());
            self.engine_meter = EngineMeter::new(&books);
            self.machine_meter = MachineMeter::new();
        }
        let closed = net.get(self.breaker).is_some_and(Breaker::closed);
        if closed {
            self.relay.step(&p, (&self.terminal.voltages, &self.terminal.currents), h);
            self.bounds.step(v, nu, h);
        }
        self.reading = SetReading {
            rpm: self.omega * 30.0 / core::f64::consts::PI,
            hertz: self.electrical() / (2.0 * core::f64::consts::PI),
            volts: v,
            power: active,
            reactive,
            field: efd,
            rack: self.engine.rack,
            boost: (self.engine.air.p_boost - 101_325.0) / 1e5,
            lambda: self.engine.lambda,
            delta: self.machine.delta().value().to_degrees(),
            closed,
            trip: self.trip(),
            fuelled: self.fuelled,
            warmth: self.warmth.reading(),
        };
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// Its last reading.
    #[must_use]
    pub const fn reading(&self) -> SetReading {
        self.reading
    }

    /// Its engine's and its alternator's balances over the last whole second.
    #[must_use]
    pub const fn balances(&self) -> (PowerBalance, PowerBalance) {
        self.balances
    }

    /// Cuts its engine's fuel, or gives it back.
    pub const fn fuel(&mut self, on: bool) {
        self.fuelled = on;
    }

    /// Stands it still, its fuel off.
    pub(crate) const fn rest(&mut self) {
        (self.omega, self.fuelled, self.cranked) = (0.0, false, false);
    }

    /// Runs it or lets it stop, as its own controller does: with its fuel on and its engine slower than it fires, on its starter.
    pub(crate) fn run(&mut self, on: bool) {
        self.cranked = on && (self.cranked || self.omega < 0.5 * FIRES);
        self.fuelled = on;
    }

    /// Runs its tank dry, or fills it; says whether it has fuel.
    pub(crate) const fn starve(&mut self) -> bool {
        self.dry = !self.dry;
        !self.dry
    }

    /// Fails its exciter (a blown rotating diode), or mends it.
    pub const fn excite(&mut self, on: bool) {
        self.excited = on;
    }

    /// Stops up its alternator's louvres, or clears them; and says whether they are stopped up.
    pub const fn stifle(&mut self) -> bool {
        self.warmth.stifled = !self.warmth.stifled;
        self.warmth.stifled
    }

    /// Lets its alternator's drive-end bearing run out of grease, or greases it; and says whether it is dry.
    pub const fn starve_bearing(&mut self) -> bool {
        self.warmth.greased = !self.warmth.greased;
        !self.warmth.greased
    }

    /// Breaks its regulator's voltage-sensing lead, or mends it: broken, it reads no volts and drives its field to the
    /// ceiling.
    pub const fn sense(&mut self, whole: bool) {
        self.sensed = whole;
    }

    /// Whether that lead is whole.
    #[must_use]
    pub const fn sensed(&self) -> bool {
        self.sensed
    }

    /// Why its protection opened its breaker, until it is reset.
    pub(super) fn trip(&self) -> Option<Trip> {
        self.relay.tripped().or(self.bounds.tripped())
    }

    /// Resets its relays.
    pub(super) fn reset(&mut self) {
        self.relay.reset();
        self.bounds.reset();
    }

    /// Whether its exciter works.
    #[must_use]
    pub const fn excited(&self) -> bool {
        self.excited
    }

    /// Its governor's set speed, rad/s.
    #[must_use]
    pub fn setpoint(&self) -> f64 {
        self.engine.governor.map_or(SET_SPEED, |g| g.setpoint)
    }

    /// Moves its governor's set speed to `omega` (rad/s).
    pub fn set_setpoint(&mut self, omega: f64) {
        if let Some(g) = self.engine.governor.as_mut() {
            g.setpoint = omega;
        }
    }

    /// Its AVR's voltage set point, per unit.
    pub fn set_voltage(&mut self, set: f64) {
        self.avr.settings_mut().set = set;
    }

    /// Moves its AVR's voltage set point by `by`, per unit, within 10 % of rated.
    pub(crate) fn nudge_voltage(&mut self, by: f64) {
        let settings = self.avr.settings_mut();
        settings.set = kn_math::det::clamp(settings.set + by, 0.9, 1.1);
    }

    /// Its phase A terminal voltage phasor in its frame.
    #[must_use]
    pub fn phasor(&self) -> Complex {
        self.terminal.voltages.first().copied().unwrap_or(Complex::ZERO)
    }
}

/// The nominal electrical frequency, rad/s.
pub(super) const NOMINAL: f64 = OMEGA_50;
