//! Bench 4's hydrostatic station (`hydrostatic_transmission`, `machines-drivetrain.md` §4.5): MECH-05's 4.5 L diesel on
//! its governor drives a 6 t compact loader through a closed oil loop alone ([`kn_net_fluid::Hydrostat`]), on a slope of
//! the operator's choice. There is no clutch and no gearbox: the lever is the pump's stroke, ahead and astern through a
//! standstill, and a machine rolling down its slope turns its pump and is held by its engine.
//!
//! Both sides' pumps and motors are lumped into one 80 cc pump and one 80 cc motor (a loader of this class carries two
//! of about 45 cc and two of 40 to 50; Linde's and Danfoss' data sheets give such units 350 bar and 2,500 to
//! 3,400 rpm), the motor on a 40:1 final drive to 0.42 m wheels. The oil and the driveline turn the same two shafts,
//! solved in one step ([`Stand::step_with`]).
//!
//! **Anti-stall.** The lever's stroke is cut as the engine lugs under its set speed, all of it at 85 % (the "automotive"
//! or load-limiting control every such machine carries, here straight in the speed): pushed past the engine's power the
//! machine slows and the engine does not stall. Rolling down a slope steep enough to spin its engine past a tenth over
//! its set speed, it is cut the same way, all of it at a quarter over: less stroke is a lower gear, and the engine holds
//! it back at a speed it can stand.

use core::f64::consts::PI;

use kn_drivetrain::clutch::{Clutch, ClutchSpec, Stribeck};
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_net::fluid::{HYDRAULIC_OIL, Hydrostat, HydrostatSpec, SwashSpec, SwashUnit, Tank};
use kn_net::{Domain, Network, Node};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, KilogramMetersSquared, Meters, NewtonMeters, Pascals, Seconds, SquareMeters,
};

mod ranges;
pub mod split;

use super::specs::four_five;
use super::stand::Stand;
use crate::Coupled;

const DT: f64 = 1.0 / 240.0;
/// The engine's set speed, rad/s: 2,200 rpm.
const SET: f64 = 2200.0 * PI / 30.0;
/// The machine's mass, kg, its wheels' radius, m, and its final drive.
pub const MASS: f64 = 6000.0;
const WHEEL: f64 = 0.42;
const FINAL: f64 = 40.0;
/// Standard gravity, m/s² (ISO 80000-3).
const G: f64 = 9.806_65;
/// Its rolling resistance, a share of its weight (rubber on a yard, **estimate**).
const ROLLING: f64 = 0.03;
/// Its parking brake, N·m on the motor's shaft.
const PARK: f64 = 600.0;
/// The share of the set speed at which the anti-stall has cut all the lever's stroke, and where it begins to.
const LUGGED: (f64, f64) = (0.85, 0.95);
/// The same for an engine its machine drives: where the cut begins and where it is whole.
const DRIVEN: (f64, f64) = (1.1, 1.25);
/// Engine torque's filter, s.
const SMOOTH: f64 = 0.25;

/// The loop's units: 80 cc, 94 % hydromechanical and 95 % volumetric at 350 bar and 2,500 rpm, over centre in 0.6 s.
fn unit() -> SwashSpec {
    SwashSpec {
        displacement: CubicMetersPerRadian::from_cc_per_rev(80.0),
        efficiency: 0.94,
        slip: 0.05,
        rated: Pascals::from_bar(350.0),
        rated_speed: 2500.0 * PI / 30.0,
        swing: Seconds::new(0.6),
    }
}

/// The loop: reliefs at 380 bar, a 16 cc charge pump at 25 bar, 1.5 L a side, and a bypass a screwdriver opens.
#[must_use]
pub fn loop_spec() -> HydrostatSpec {
    HydrostatSpec {
        pump: unit(),
        motor: unit(),
        charge: CubicMetersPerRadian::from_cc_per_rev(16.0),
        charge_pressure: Pascals::from_bar(25.0),
        relief: Pascals::from_bar(380.0),
        line: CubicMeters::new(1.5e-3),
        bypass: SquareMeters::new(8e-5),
        fluid: HYDRAULIC_OIL,
    }
}

/// MECH-05's diesel on its governor, 4 % over the set speed unloaded, running.
fn engine() -> Option<Engine> {
    let governor = Governor::placed(1.04 * SET, 0.05, 3.0, 600.0, 6.0);
    Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()
}

/// A network with an 80 L tank in it, and the tank's outlet.
fn tank() -> (Network<f64>, Node) {
    let mut net = Network::<f64>::default();
    let tank = net.node(Domain::Hydraulic);
    let (whole, held) = (CubicMeters::new(0.08), CubicMeters::new(0.06));
    net.add(Tank::new(tank, SquareMeters::new(0.15), whole, held, HYDRAULIC_OIL));
    (net, tank)
}

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HydroReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, rpm, and its brake torque, N·m, smoothed over its firing pulses.
    pub engine: (f64, f64),
    /// The pump's stroke, −1 to 1.
    pub stroke: f64,
    /// The machine's speed, km/h, up the slope.
    pub kmh: f64,
    /// The forward line's pressure, the other's and the charge gallery's, bar.
    pub bar: [f64; 3],
    /// What its reliefs blow, L/min.
    pub blown: f64,
    /// The loop's heat, kW.
    pub heat: f64,
    /// The motor's pull at the wheels, N.
    pub pull: f64,
}

/// The station.
pub struct HydroRig {
    stand: Stand,
    oil: Coupled<f64>,
    engine: Engine,
    drive: Hydrostat,
    crank: Shaft,
    out: Shaft,
    brake: Handle<Clutch>,
    lever: f64,
    /// The slope's rise over its run.
    grade: f64,
    /// The most a bank it is pushed into resists it with, N.
    bank: f64,
    fuel: bool,
    parked: bool,
    towed: bool,
    time: f64,
    torque: f64,
}

impl HydroRig {
    /// The station standing on the flat, its engine at its set speed and its lever centred. `None` if a part cannot be
    /// built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let engine = engine()?;
        // The flywheel and the pumps' barrels (estimated); the machine's mass as the motor's shaft feels it, `m r²/i²`.
        let crank = stand.shaft(1.5, SET)?;
        let out = stand.shaft(MASS * (WHEEL / FINAL) * (WHEEL / FINAL) + 0.02, 0.0)?;
        let spec = ClutchSpec {
            faces: 4.0,
            outer: Meters::new(0.1),
            inner: Meters::new(0.07),
            friction: Stribeck::flat(0.12),
            runaway: KilogramMetersSquared::new(0.0),
        };
        let brake = Clutch::new(&mut stand.line, out, None, spec);
        let brake = stand.line.add(brake);
        let (mut net, tank) = tank();
        let drive = Hydrostat::new(&mut net, tank, &loop_spec());
        let mut oil = Coupled::new(net);
        let (engine_joint, out_joint) = (stand.joint(crank)?, stand.joint(out)?);
        oil.link(engine_joint, drive.pump);
        oil.link(engine_joint, drive.charge);
        oil.link(out_joint, drive.motor);
        Some(Self {
            stand,
            oil,
            engine,
            drive,
            crank,
            out,
            brake,
            lever: 0.0,
            grade: 0.0,
            bank: 0.0,
            fuel: true,
            parked: false,
            towed: false,
            time: 0.0,
            torque: 0.0,
        })
    }

    /// Moves the lever, −1 (full astern) to 1.
    pub fn set_lever(&mut self, lever: f64) {
        if lever.is_finite() {
            self.lever = lever.clamp(-1.0, 1.0);
        }
    }

    /// The lever.
    #[must_use]
    pub const fn lever(&self) -> f64 {
        self.lever
    }

    /// Sets the slope it stands on, its rise over its run: positive climbs ahead.
    pub fn set_grade(&mut self, grade: f64) {
        if grade.is_finite() {
            self.grade = grade.clamp(-1.0, 1.0);
        }
    }

    /// The slope.
    #[must_use]
    pub const fn grade(&self) -> f64 {
        self.grade
    }

    /// Puts it to a bank that resists it with up to `most` N, or takes it away.
    pub fn set_bank(&mut self, most: f64) {
        self.bank = if most > 0.0 { most } else { 0.0 };
    }

    /// Turns the engine's key: off cuts its fuel.
    pub fn set_fuel(&mut self, on: bool) {
        self.fuel = on;
    }

    /// Puts the parking brake on, or lets it off.
    pub fn park(&mut self, on: bool) {
        self.parked = on;
    }

    /// Opens the bypass for a tow, or shuts it.
    pub fn tow(&mut self, open: bool) {
        self.towed = open;
        self.drive.tow(&mut self.oil.net, open);
    }

    /// Whether its fuel is on, its parking brake on and its bypass open.
    #[must_use]
    pub const fn state(&self) -> [bool; 3] {
        [self.fuel, self.parked, self.towed]
    }

    /// The weight along the slope, N, and the rolling resistance, N.
    #[must_use]
    pub fn loads(&self) -> (f64, f64) {
        let weight = MASS * G / libm::sqrt(1.0 + self.grade * self.grade);
        (weight * self.grade, weight * ROLLING)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = self.stand.motion(self.crank);
        let out = self.engine.step(&Inputs { fuel_on: self.fuel, ..Inputs::warm(theta, omega, DT, 1.0) });
        self.stand.line.apply(self.crank, out.torque, out.damping);
        let (along, rolling) = self.loads();
        self.stand.line.apply(self.out, -along * WHEEL / FINAL, 0.0);
        if let Some(b) = self.stand.line.get_mut(self.brake) {
            let held = (rolling + self.bank) * WHEEL / FINAL + if self.parked { PARK } else { 0.0 };
            b.set_clamp(b.clamp_for(NewtonMeters::new(held)));
        }
        let turning = omega / SET;
        let lugged = (turning - LUGGED.0) / (LUGGED.1 - LUGGED.0);
        let driven = (DRIVEN.1 - turning) / (DRIVEN.1 - DRIVEN.0);
        self.drive.drive(&mut self.oil.net, self.lever * lugged.min(driven).clamp(0.0, 1.0));
        self.stand.step_with(core::slice::from_mut(&mut self.oil));
        self.time += DT;
        self.torque += (out.torque - out.damping * omega - self.torque) * DT / SMOOTH;
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// Its solves that failed or did not converge.
    #[must_use]
    pub const fn faults(&self) -> (u32, u32) {
        (self.oil.failures, self.oil.unconverged)
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> HydroReading {
        let net = &self.oil.net;
        let [a, b] = self.drive.lines;
        let rate = |s: Shaft| self.stand.motion(s).1;
        let motor = net.get(self.drive.motor).map_or(0.0, |m| m.torque().value());
        HydroReading {
            time: self.time,
            engine: (rate(self.crank) * 30.0 / PI, self.torque),
            stroke: net.get(self.drive.pump).map_or(0.0, SwashUnit::stroke),
            kmh: rate(self.out) * WHEEL / FINAL * 3.6,
            bar: [a, b, self.drive.gallery].map(|n| net.potential(n) / 1e5),
            blown: self.drive.blown(net).value() * 6e4,
            heat: self.drive.heat(net) / 1e3,
            pull: -motor * FINAL / WHEEL,
        }
    }
}

#[cfg(test)]
mod tests;
