//! Bench 3's workshop motor: a 1.5 kW single-phase motor off a 230 V socket (`kn_net::ac::SinglePhaseMotor`), turning a compressor
//! with its tank and its pressure switch ([`ShopAirReading`]).
//!
//! Its starting winding and capacitor bring it up, and its centrifugal switch drops them out. The capacitor can be dried out, the switch
//! welded shut or stuck open, the shaft jammed, and the shaft given a push either way. It warms with what it loses, and a
//! thermal protector in its windings cuts it out when they are hot and lets it back in when they have cooled, until it is taken
//! away: then it burns out.
//!
//! A run capacitor can be fitted across the starting one ([`Workshop::fit_run`]), as the dearer motor of the same frame has: it does the same work on less current, and cooler.
//!
//! It can also be fed through a 50 m extension drum ([`Reel`]), paid out or left wound. Wound, the drum's own resistance takes volts off its start, and the drum cooks: its middle passes where PVC softens and its thermal cut-out
//! opens, which stops the motor as surely as its own protector does (`docs/decisions.md` §1091).

use core::f64::consts::PI;

use kn_couple_machines::MotorHeat;
use kn_electric_machine::thermal::Status as Insulation;
use kn_math::Complex;
pub use kn_net::ac::Switch;
use kn_net::ac::{SinglePhaseMotor, Source};
use kn_net::dc::{Reel, ReelSpec, Reeled};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{Amps, Farads, Henries, Kelvin, Meters, Ohms, Radians, RadiansPerSecond, Seconds, Volts};

use super::specs::{OMEGA_50, workshop_heat, workshop_motor};

mod shop_air;
use shop_air::ShopAir;
pub use shop_air::ShopAirReading;

const DT: f64 = 1.0 / 240.0;
/// The socket, V.
const SOCKET: f64 = 230.0;
/// The rotor's and the compressor's flywheel's inertia, kg·m², and the torque that starts the pair of them off dry, N·m (estimates).
const INERTIA: f64 = 0.03;
const STICKS: f64 = 0.4;
/// What is in the compressor's tank at first, bar.
const STORED: f64 = 5.0;
/// What a push gives the shaft, rad/s: a hand on its pulley.
const PUSH: f64 = 40.0;
/// The protector opens at this winding temperature, °C, and shuts again at this one (a motor protector's usual figures).
const PROTECTOR: (f64, f64) = (140.0, 90.0);
const AIR: f64 = 20.0;
/// The run capacitor, F (an estimate of what a motor of this size is sold with).
const RUNS: f64 = 35e-6;
/// The drum paid out a third and in full, m.
const DRUM: (f64, f64) = (17.0, 50.0);

/// What the bench shows each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkshopReading {
    /// Time, s.
    pub time: f64,
    /// Its shaft's speed, rpm (negative: backwards).
    pub rpm: f64,
    /// The current it draws, A RMS.
    pub amps: f64,
    /// Its main and starting windings' currents, A RMS.
    pub windings: [f64; 2],
    /// Its torque, N·m.
    pub torque: f64,
    /// The power it draws, W.
    pub power: f64,
    /// Its winding's temperature, °C, and where that stands against its insulation.
    pub winding: f64,
    /// Where the winding stands against its insulation.
    pub insulation: Insulation,
    /// Whether it is switched on, and whether its protector has cut it out.
    pub on: bool,
    /// Whether its protector has cut it out.
    pub cut: bool,
    /// Whether its starting winding is in.
    pub starting: bool,
    /// Whether its shaft is jammed.
    pub jammed: bool,
    /// Whether its capacitor is good.
    pub capacitor: bool,
    /// Whether it has a run capacitor.
    pub run: bool,
    /// How its centrifugal switch is.
    pub switch: Switch,
    /// Whether it still has its protector.
    pub protected: bool,
    /// How much of the drum is paid out, m, none where it is not plugged through one.
    pub paid: Option<f64>,
    /// The drum's hottest copper, °C, the volts it drops, and whether its cut-out has opened.
    pub drum: (f64, f64, bool),
    /// The compressor it turns.
    pub air: ShopAirReading,
}

/// The workshop motor.
pub struct Workshop {
    net: Network<Complex>,
    source: Handle<Source>,
    motor: Handle<SinglePhaseMotor>,
    heat: MotorHeat<SinglePhaseMotor>,
    /// The extension drum it is fed through, if any.
    reel: Option<Reel>,
    air: ShopAir,
    omega: f64,
    reading: WorkshopReading,
}

/// The motor turning at `w` rad/s.
fn turning(w: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(w) }
}

impl Default for Workshop {
    fn default() -> Self {
        Self::new()
    }
}

impl Workshop {
    /// The motor plugged in, switched off, cold.
    #[must_use]
    pub fn new() -> Self {
        let mut net = Network::<Complex>::default();
        let [l, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        let supply = [l, b, c, Node::REFERENCE];
        let source = net.add(Source::balanced(supply, Volts::ZERO, 0.0, Ohms::new(1e-6), Henries::new(1e-9)));
        net.set_frequency(RadiansPerSecond::new(OMEGA_50));
        let (circuit, starting) = workshop_motor();
        let motor = net.add(SinglePhaseMotor::new([l, Node::REFERENCE], circuit, starting));
        let air = Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let heat = MotorHeat::new(workshop_heat(air), motor, None);
        let air = ShopAir::new(STORED, air);
        let reading = WorkshopReading {
            time: 0.0,
            rpm: 0.0,
            amps: 0.0,
            windings: [0.0; 2],
            torque: 0.0,
            power: 0.0,
            winding: AIR,
            insulation: Insulation::Normal,
            on: false,
            cut: false,
            starting: true,
            jammed: false,
            capacitor: true,
            run: false,
            switch: Switch::Works,
            protected: true,
            paid: None,
            drum: (AIR, 0.0, false),
            air: air.reading,
        };
        Self { net, source, motor, heat, reel: None, air, omega: 0.0, reading }
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> WorkshopReading {
        self.reading
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Switches it on or off.
    pub const fn key(&mut self) {
        self.reading.on = !self.reading.on;
    }

    /// Plugs it through the drum, pays the drum out, or takes the drum away again: none, wound, a third out, all out.
    pub fn plug(&mut self) {
        let air = Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let next = match self.reading.paid {
            None => Some(0.0),
            Some(out) if out < 1.0 => Some(DRUM.0),
            Some(out) if out < DRUM.1 => Some(DRUM.1),
            Some(_) => None,
        };
        match (&mut self.reel, next.map(Meters::new)) {
            // The drum that stands there keeps its heat.
            (Some(reel), Some(out)) => reel.pay(out - reel.paid()),
            (_, out) => self.reel = out.map(|out| Reel::new(ReelSpec::EXTENSION, out, air)),
        }
        self.reading.paid = next;
        self.reading.drum = (AIR, 0.0, false);
    }

    /// Pushes the drum's cut-out in.
    pub fn reset_drum(&mut self) {
        if let Some(reel) = &mut self.reel {
            reel.reset();
        }
    }

    /// Jams its shaft, or frees it.
    pub const fn jam(&mut self) {
        self.reading.jammed = !self.reading.jammed;
    }

    /// Pushes its shaft, forwards or backwards.
    pub fn push(&mut self, forwards: bool) {
        self.omega += if forwards { PUSH } else { -PUSH };
    }

    /// Dries its capacitor out, or fits a good one.
    pub fn dry(&mut self) {
        self.reading.capacitor = !self.reading.capacitor;
        if let Some(m) = self.net.get_mut(self.motor) {
            m.set_capacitor(self.reading.capacitor);
        }
    }

    /// Fits a run capacitor, or takes it off.
    pub fn fit_run(&mut self) {
        self.reading.run = !self.reading.run;
        if let Some(m) = self.net.get_mut(self.motor) {
            m.set_run(self.reading.run.then_some(Farads::new(RUNS)));
        }
    }

    /// Its centrifugal switch: working, welded shut, stuck open, and round again.
    pub fn spoil_switch(&mut self) {
        self.reading.switch = match self.reading.switch {
            Switch::Works => Switch::Welded,
            Switch::Welded => Switch::Open,
            Switch::Open => Switch::Works,
        };
        if let Some(m) = self.net.get_mut(self.motor) {
            m.set_switch(self.reading.switch);
        }
    }

    /// Opens the tap on its compressor's tank, or shuts it.
    pub const fn draw(&mut self, open: bool) {
        self.air.reading.tap = open;
    }

    /// Sticks its compressor's unloading valve shut, or frees it.
    pub const fn stick(&mut self) {
        self.air.reading.stuck = !self.air.reading.stuck;
    }

    /// Bakes its compressor's valves full of carbon, or fits new ones.
    pub fn coke(&mut self) {
        self.air.coke();
    }

    /// Its shaft's angle, rad.
    #[must_use]
    pub const fn angle(&self) -> f64 {
        self.air.angle
    }

    /// Takes its thermal protector away, or puts it back.
    pub const fn protect(&mut self) {
        self.reading.protected = !self.reading.protected;
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let r = &mut self.reading;
        let (opens, shuts) = PROTECTOR;
        r.cut = r.protected && (r.winding > opens || (r.cut && r.winding > shuts));
        // A burnt winding is open: nothing flows.
        let live = self.air.calls() && r.on && !r.cut && r.insulation != Insulation::Failed;
        let air = Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let drum = self.reel.as_mut().map(|reel| reel.step(Amps::new(self.reading.amps), air, DT));
        let (drop, cut) = drum.map_or((0.0, false), |d: Reeled| (d.resistance.value() * self.reading.amps, d.cut));
        if let Some(d) = drum {
            self.reading.drum = (d.hottest.to_celsius(), drop, d.cut);
        }
        let live = live && !cut;
        if let Some(s) = self.net.get_mut(self.source) {
            s.set_balanced(Volts::new(if live { (SOCKET - drop).max(0.0) } else { 0.0 }), 0.0);
        }
        let dt = Seconds::new(DT);
        self.net.set_motion(self.motor, turning(self.omega));
        let line = match self.net.solve(dt).ok().and_then(|_| self.net.drive(self.motor)) {
            Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value()),
            _ => (0.0, 0.0),
        };
        let pump = self.air.solve(self.omega, live, DT);
        let next = if self.reading.jammed { 0.0 } else { self.turned(line, pump) };
        self.air.commit(self.omega, next, DT);
        self.net.set_motion(self.motor, turning(0.5 * (self.omega + next)));
        self.net.commit();
        self.heat.step(&mut self.net, dt);
        self.omega = next;
        self.read();
    }

    /// The shaft's rate after a step on the motor's `line` (its torque at rest and its fall with its rate) and the compressor's, which
    /// together hold still until they are pushed by more than sticks them.
    fn turned(&self, line: (f64, f64), pump: (f64, f64)) -> f64 {
        // A line that rises with the rate is taken as it stands: only one that falls is stepped to its end.
        let ends = |(torque, damping): (f64, f64)| (torque - damping * self.omega, damping.max(0.0));
        let ((a, da), (b, db)) = (ends(line), ends(pump));
        let (now, damping) = (a + b, da + db);
        let toward = |push: f64| (INERTIA * self.omega + DT * (push + damping * self.omega)) / (INERTIA + DT * damping);
        let free = toward(now);
        let held = toward(now - STICKS.copysign(free));
        if held * free <= 0.0 { 0.0 } else { held }
    }

    fn read(&mut self) {
        let Some(m) = self.net.get(self.motor) else { return };
        let heat = self.heat.heat();
        let r = &mut self.reading;
        r.time += DT;
        r.rpm = self.omega * 30.0 / PI;
        r.amps = m.current().value();
        r.windings = m.currents().map(|i| i.value());
        r.torque = m.torque().value();
        r.power = m.input().re;
        r.starting = m.starting();
        (r.winding, r.insulation) = (heat.winding().to_celsius(), heat.status());
        r.air = self.air.reading;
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
