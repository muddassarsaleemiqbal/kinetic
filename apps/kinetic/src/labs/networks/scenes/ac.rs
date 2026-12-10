//! The three-phase bench: a DC drive (a 480 V bank, a chopper under a speed governor, a contactor and a DC motor)
//! turns a 30 kVA generator through a shaft; a moulded-case breaker, a Dyn11 transformer and cables feed three
//! lamp banks and a switchable 24 kW heater bank. A fault switch puts a bolted three-phase or line-to-earth fault
//! on the distribution box; the breaker opens by its curve (IEC 60947-2) and the lamps go out.

mod build;

use bevy::prelude::*;
use kn_math::Complex;
use kn_net::ac::{Breaker, Fault, FaultKind, Generator, Line, Load, Trip};
use kn_net::dc::{Battery, Chopper, DcMotor, Switch};
use kn_net::{Handle, Network, Node};
use kn_physics::{JointMotion, World};
use kn_units::{Kelvin, RadiansPerSecond, Seconds};

use super::parts::{AIR, Conductor, Core, PULSE_MAX, PULSE_PER_AMP, rating, rpm, smooth};
use crate::labs::networks::bench::{Bench, DT};
use crate::labs::networks::kit::{Cues, Flow, Kit};
use crate::labs::networks::port::{Line as DriveLine, Port};

/// 50 Hz, in rad/s.
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
/// The set's speed: 1,500 rpm.
const SPEED: f64 = 50.0 * core::f64::consts::PI;
/// The drive motor's torque constant (V·s/rad) and armature resistance with its cables (Ω).
const K: f64 = 1.9;
const R_ARMATURE: f64 = 0.45;
/// The shaft train's moment of inertia, kg·m²: the steel rotor (0.12 m radius, 0.36 m long, 127.8 kg) 0.920, the
/// field (0.15 m, 0.4 m, 221.9 kg) 2.496, the hub 0.020 and the shaft 0.004 (`½ m r²` each).
const INERTIA: f64 = 3.44;
/// The speed loop's natural frequency, rad/s: a tenth of the armature's corner, `R / L` = 45 rad/s, so the
/// current follows the duty within the loop's time, as a cascade's inner loop must.
const BANDWIDTH: f64 = 4.0;
/// The governor's gains, as torque: N·m per rad/s of speed error, and per rad of its integral. An isochronous
/// governor is integral control of speed, with a proportional part for its damping (Kundur, *Power System
/// Stability and Control*, 1994, section 9.1.1). The shaft obeys `J ω̇ = k i − T`, and the armature gives
/// `i = (d V − k ω) / R`, so a torque `τ` asks a duty `τ R / (k V)` and the motor damps the shaft by `k² / R`. The
/// closed loop, `J s² + (k²/R + K_P) s + K_I = 0`, is placed at `ω_n` = [`BANDWIDTH`] with a damping ratio of 1
/// (Ogata, *Modern Control Engineering*, 5th ed., section 5-3): `K_P = 2 ω_n J − k²/R`, `K_I = ω_n² J`. A load
/// step `ΔT` then dips the speed at most `ΔT / (e J ω_n)` at `1/ω_n`, 2.6 % for the 24 kW heaters, and recovers
/// with no overshoot.
const KP: f64 = 2.0 * BANDWIDTH * INERTIA - K * K / R_ARMATURE;
const KI: f64 = BANDWIDTH * BANDWIDTH * INERTIA;
/// The drive's current limit, A.
const CURRENT_LIMIT: f64 = 150.0;

/// Probes.
mod probe {
    pub(super) const BANK: u16 = 0;
    pub(super) const DRIVE: u16 = 1;
    pub(super) const MOTOR: u16 = 2;
    pub(super) const SHAFT: u16 = 3;
    pub(super) const GENERATOR: u16 = 4;
    pub(super) const BREAKER: u16 = 5;
    pub(super) const TRANSFORMER: u16 = 6;
    pub(super) const DISTRIBUTION: u16 = 7;
    pub(super) const FAULT: u16 = 8;
    pub(super) const BANK1: u16 = 9;
    pub(super) const HEATERS: u16 = 12;
    pub(super) const FREQUENCY: u16 = 13;
    pub(super) const VOLTMETER: u16 = 14;
    pub(super) const AMMETER: u16 = 15;
    pub(super) const TACHO: u16 = 16;
    pub(super) const CABLES: u16 = 20;
    pub(super) const GEN_LINE: u16 = 30;
    pub(super) const HV_LINE: u16 = 31;
    pub(super) const LV_LINE: u16 = 32;
    pub(super) const DROP1: u16 = 40;
    pub(super) const HEATER_CABLE: u16 = 44;
}

/// The speed governor: an isochronous PI controller on the shaft's speed ([`KP`], [`KI`]), with the drive's
/// current limit and anti-windup.
#[derive(Clone, Copy, Debug, Default)]
struct Governor {
    on: bool,
    integral: f64,
    duty: f64,
}

/// Book-keeping: timings, failures, and the breaker's expected trip.
#[derive(Clone, Copy, Debug, Default)]
struct Run {
    clock: f64,
    solve_ms: f64,
    failures: u32,
    /// The overload's multiple of rating when it began, and its curve time.
    onset: Option<(f64, f64)>,
}

pub(super) struct Ac {
    dc: Network<f64>,
    net: Network<Complex>,
    battery: Handle<Battery>,
    chopper: Handle<Chopper>,
    contactor: Handle<Switch>,
    motor: Handle<DcMotor>,
    dc_cables: Vec<Conductor>,
    generator: Handle<Generator>,
    /// Generator to breaker, breaker to transformer, transformer to distribution box.
    lines: [Handle<Line>; 3],
    /// The lines' conductors' heat nodes, and each line's conductors' (phases, then the LV neutral).
    heat: Network<f64>,
    cores: [Vec<Core>; 3],
    breaker: Handle<Breaker>,
    lamps: Handle<Load>,
    heaters: Handle<Load>,
    fault: Handle<Fault>,
    /// The distribution box: L1, L2, L3, N.
    bus: [Node; 4],
    /// Each line's sending-end nodes (the fourth the earthed neutral, or none).
    ends: [[Node; 4]; 3],
    motor_port: Port,
    generator_port: Port,
    governor: Governor,
    run: Run,
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Box<dyn Bench>> {
    let bench: Box<dyn Bench> = Box::new(build::build(kit)?);
    Some(bench)
}

impl Ac {
    fn speed(&self, world: &World) -> f64 {
        match world.joint_motion(self.motor_port.joint) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        }
    }

    /// The governor's duty for this step, from the shaft's speed and the motor's current.
    fn govern(&mut self, w: f64) {
        let bank = self.dc.get(self.battery).map_or(1.0, |b| b.terminal_voltage().value()).max(1.0);
        let g = &mut self.governor;
        if let Some(c) = self.dc.get_mut(self.contactor) {
            c.closed = g.on;
        }
        if !g.on {
            g.integral = 0.0;
            g.duty = 0.0;
        } else {
            let e = SPEED - w;
            // The duty for no current at the set speed, then the PI's torque as duty at the bank's voltage.
            let per_torque = R_ARMATURE / (K * bank);
            let raw = K * SPEED / bank + (KP * e + KI * g.integral) * per_torque;
            let limit = ((K * w + CURRENT_LIMIT * R_ARMATURE) / bank).clamp(0.0, 0.98);
            let duty = raw.clamp(0.0, limit);
            if (duty - raw).abs() < 1e-12 {
                g.integral += e * DT;
            }
            g.duty = duty;
        }
        if let Some(c) = self.dc.get_mut(self.chopper) {
            c.set_duty(g.duty);
        }
    }

    /// The voltage of bus phase `k` to the neutral.
    fn phase_voltage(&self, k: usize) -> Complex {
        let at = |i: usize| self.bus.get(i).map_or(Complex::ZERO, |n| self.net.potential(*n));
        at(k) - at(3)
    }

    /// A load's phase currents as phasors: each phase is resistive, so in phase with its voltage.
    fn load_currents(&self, h: Handle<Load>) -> [Complex; 3] {
        let mut out = [Complex::ZERO; 3];
        let Some(load) = self.net.get(h) else { return out };
        for (k, (o, i)) in out.iter_mut().zip(load.currents()).enumerate() {
            let v = self.phase_voltage(k);
            let mag = v.abs();
            if mag > 1e-9 {
                *o = v.scale(i.value() / mag);
            }
        }
        out
    }

    /// Warms each line's conductors by the I²R of the step just committed and sets their resistances from the
    /// temperatures they reach (`kn_net::ac::Line`); a step behind, far shorter than a cable's thermal time
    /// constant of minutes.
    fn warm_lines(&mut self) {
        for (h, cores) in self.lines.iter().zip(&self.cores) {
            let Some(losses) = self.net.get(*h).map(Line::losses) else { continue };
            for (c, w) in cores.iter().zip(losses) {
                if let Some(s) = self.heat.get_mut(c.source) {
                    s.power = w;
                }
            }
        }
        if self.heat.step(Seconds::new(DT)).is_err() {
            self.run.failures += 1;
        }
        for (h, cores) in self.lines.iter().zip(&self.cores) {
            let mut t = [AIR; 4];
            for (slot, c) in t.iter_mut().zip(cores) {
                *slot = self.core_temperature(c);
            }
            if let Some(l) = self.net.get_mut(*h) {
                l.set_temperatures(t);
            }
        }
    }

    fn core_temperature(&self, c: &Core) -> Kelvin {
        Kelvin::new(self.heat.potential(c.node)).unwrap_or(AIR)
    }

    /// Line `line`'s conductor `k`'s temperature.
    fn line_temperature(&self, line: usize, k: usize) -> Kelvin {
        self.cores.get(line).and_then(|c| c.get(k)).map_or(AIR, |c| self.core_temperature(c))
    }

    fn line_flow(&self, line: usize, k: usize, rated: f64) -> Flow {
        let Some(l) = self.lines.get(line).and_then(|h| self.net.get(*h)) else { return Flow::default() };
        let i = l.phasors().get(k).copied().unwrap_or(Complex::ZERO);
        let v = match self.ends.get(line).and_then(|e| e.get(k)) {
            Some(n) if k < 3 => self.net.potential(*n),
            _ => Complex::ZERO,
        };
        ac_flow(i, v, rated, k == 3, self.line_temperature(line, k))
    }
}

/// A three-phase conductor's flow: pulses at its RMS current's speed, the way its active power flows (a neutral's
/// toward the source, as the return), tinted by its conductor's temperature.
fn ac_flow(i: Complex, v: Complex, rated: f64, neutral: bool, heat: Kelvin) -> Flow {
    let mag = i.abs();
    let p = (v * i.conj()).re;
    let sign = if neutral || p < 0.0 { -1.0 } else { 1.0 };
    Flow {
        speed: (sign * mag * PULSE_PER_AMP).clamp(-PULSE_MAX, PULSE_MAX),
        bright: (v.abs() / 240.0).clamp(0.0, 1.0),
        overload: (mag / rated - 1.0).clamp(0.0, 1.0),
        heat: heat.value(),
    }
}

impl Bench for Ac {
    fn title(&self) -> &'static str {
        "Three-phase"
    }

    fn help(&self) -> &'static str {
        "G drive on/off\nT three-phase fault   Y line-to-earth fault\nB close the breaker   N heater bank (overload)"
    }

    fn view(&self) -> (f32, f32, f32) {
        (6.6, 2.8, 1.7)
    }

    fn key(&mut self, key: KeyCode) {
        match key {
            KeyCode::KeyG => self.governor.on = !self.governor.on,
            KeyCode::KeyT | KeyCode::KeyY => {
                let want = if key == KeyCode::KeyT { FaultKind::ThreePhase } else { FaultKind::LineToEarth };
                if let Some(f) = self.net.get_mut(self.fault) {
                    f.kind = if f.kind == want { FaultKind::None } else { want };
                }
            }
            KeyCode::KeyB => {
                if let Some(b) = self.net.get_mut(self.breaker) {
                    b.close();
                    self.run.onset = None;
                }
            }
            KeyCode::KeyN => {
                if let Some(h) = self.net.get_mut(self.heaters) {
                    let on = !h.on[0];
                    h.on = [on; 3];
                }
            }
            _ => {}
        }
    }

    fn before(&mut self, world: &World, lines: &mut Vec<DriveLine>) {
        let start = std::time::Instant::now();
        let w = self.speed(world);
        self.govern(w);
        self.motor_port.sense(world, &mut self.dc, self.motor);
        match self.dc.solve(Seconds::new(DT)) {
            Ok(_) => self.motor_port.drive(&self.dc, self.motor, lines),
            Err(_) => self.run.failures += 1,
        }
        self.net.set_frequency(RadiansPerSecond::new(2.0 * w));
        self.generator_port.sense(world, &mut self.net, self.generator);
        match self.net.solve(Seconds::new(DT)) {
            Ok(_) => self.generator_port.drive(&self.net, self.generator, lines),
            Err(_) => self.run.failures += 1,
        }
        self.run.clock = start.elapsed().as_secs_f64() * 1e3;
    }

    fn after(&mut self, world: &World) {
        let start = std::time::Instant::now();
        self.motor_port.settle(world, &mut self.dc, self.motor, DT);
        self.dc.commit();
        self.generator_port.settle(world, &mut self.net, self.generator, DT);
        self.net.commit();
        self.warm_lines();
        if let Some(b) = self.net.get(self.breaker) {
            let multiple = b.currents().iter().map(|i| i.value()).fold(0.0, f64::max) / b.rating().value();
            let over = b.closed() && multiple > b.law().k && multiple < 7.5;
            if over && self.run.onset.is_none() {
                let curve = b.law().time(multiple).map_or(f64::INFINITY, Seconds::value);
                self.run.onset = Some((multiple, curve));
            } else if !over && b.closed() {
                self.run.onset = None;
            }
        }
        self.run.solve_ms = smooth(self.run.solve_ms, self.run.clock + start.elapsed().as_secs_f64() * 1e3);
    }

    fn flows(&self, out: &mut [Flow]) {
        let mut flows: Vec<Flow> = self.dc_cables.iter().map(|c| c.flow(&self.dc, 480.0)).collect();
        let (r16, r10) = (rating(16.0), rating(10.0));
        for (line, rated, n) in [(0, r16, 3), (1, r16, 3), (2, r10, 4)] {
            for k in 0..n {
                flows.push(self.line_flow(line, k, rated));
            }
        }
        let lamps = self.load_currents(self.lamps);
        for (k, i) in lamps.iter().enumerate() {
            let v = self.phase_voltage(k);
            flows.push(ac_flow(*i, v, rating(2.5), false, AIR));
            flows.push(ac_flow(*i, v, rating(2.5), true, AIR));
        }
        let heat = self.load_currents(self.heaters);
        let mut neutral = Complex::ZERO;
        for (k, i) in heat.iter().enumerate() {
            flows.push(ac_flow(*i, self.phase_voltage(k), rating(6.0), false, AIR));
            neutral += *i;
        }
        flows.push(ac_flow(neutral, Complex::ZERO, rating(6.0), true, AIR));
        for (o, f) in out.iter_mut().zip(flows) {
            *o = f;
        }
    }

    fn cues(&self, world: &World, cues: &mut Cues) {
        let w = self.speed(world);
        let v1 = self.phase_voltage(0).abs();
        let i1 = self.net.get(self.lines[2]).map_or(0.0, |l| l.currents().first().map_or(0.0, |i| i.value()));
        cues.gauges =
            vec![self.net.frequency().value() / core::f64::consts::TAU / 60.0, v1 / 300.0, i1 / 40.0, rpm(w) / 1800.0];
        let lamp =
            |k: usize| self.net.get(self.lamps).map_or(0.0, |l| l.powers().get(k).map_or(0.0, |p| p.value()) / 3000.0);
        cues.glows = vec![lamp(0), lamp(1), lamp(2), if self.governor.on { 1.0 } else { 0.0 }];
        let closed = self.net.get(self.breaker).is_some_and(Breaker::closed);
        let faulted = self.net.get(self.fault).is_some_and(|f| f.kind != FaultKind::None);
        cues.levers = vec![if closed { -0.5 } else { 0.5 }, if faulted { 0.9 } else { 0.0 }];
        cues.fuses.clear();
        cues.heats.clear();
    }

    fn read(&self, world: &World, probe: u16) -> String {
        reading::read(self, world, probe)
    }

    fn panel(&self, world: &World, out: &mut String) {
        for p in [probe::GENERATOR, probe::BREAKER, probe::DISTRIBUTION, probe::DRIVE] {
            out.push_str(&self.read(world, p));
            out.push_str("\n\n");
        }
        if self.run.failures > 0 {
            out.push_str(&format!("SOLVER FAILED {} times\n", self.run.failures));
        }
    }

    fn solve_ms(&self) -> f64 {
        self.run.solve_ms
    }
}

mod reading;
#[cfg(test)]
mod tests;

/// The trip, as words.
fn trip_words(t: Option<(Trip, Seconds)>) -> String {
    match t {
        Some((Trip::Magnetic, s)) => format!("TRIPPED (magnetic) {:.3} s after the overcurrent began", s.value()),
        Some((Trip::Thermal, s)) => format!("TRIPPED (thermal) {:.1} s after the overload began", s.value()),
        None => "open".into(),
    }
}
