//! The hydraulic bench: a 48 V DC motor turns a 4 cc/rev pump through a jaw coupling; a relief valve guards the
//! pump at 100 bar; a 4/3 tandem-centre valve, worked by the arrow keys, feeds a 40/22 mm cylinder through a
//! one-way flow control; the cylinder lifts a hinged aluminium boom carrying 212 kg of steel. At the end of the
//! stroke the relief valve opens.

mod build;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_net::dc::{Battery, DcMotor, Switch};
use kn_net::fluid::{Cylinder, DirectionalValve, Hose, Pump, Relief, Tank};
use kn_net::{Handle, Network, Node};
use kn_physics::{JointId, JointMotion, World};
use kn_units::Seconds;

use super::parts::{AIR, Conductor, rpm, smooth};
use crate::labs::networks::bench::{Bench, DT};
use crate::labs::networks::kit::{Cues, Flow, Kit};
use crate::labs::networks::port::{Line, Port};

/// Probes.
mod probe {
    pub(super) const TANK: u16 = 0;
    pub(super) const BATTERY: u16 = 1;
    pub(super) const SWITCH: u16 = 2;
    pub(super) const MOTOR: u16 = 3;
    pub(super) const COUPLING: u16 = 4;
    pub(super) const PUMP: u16 = 5;
    pub(super) const VALVE: u16 = 6;
    pub(super) const RELIEF: u16 = 7;
    pub(super) const FLOW_CONTROL: u16 = 8;
    pub(super) const CYLINDER: u16 = 9;
    pub(super) const BOOM: u16 = 10;
    pub(super) const GAUGE_P: u16 = 11;
    pub(super) const GAUGE_A: u16 = 12;
    pub(super) const TACHO: u16 = 13;
    pub(super) const CABLES: u16 = 20;
    pub(super) const SUCTION: u16 = 30;
    pub(super) const PRESSURE: u16 = 31;
    pub(super) const RETURN: u16 = 32;
    pub(super) const TANK_LINE: u16 = 33;
    pub(super) const A_LINE: u16 = 34;
    pub(super) const B_LINE: u16 = 35;
}

/// Hose names, in build order.
const HOSES: [&str; 6] = [
    "Suction: 19 mm bore, 0.4 m",
    "Pressure: pump to valve, 10 mm bore, 1.0 m",
    "Relief return: 10 mm bore, 1.3 m",
    "Tank line: valve T, 12 mm bore, 1.3 m",
    "A line: to the cap end, 10 mm bore, 2.8 m",
    "B line: to the rod end, 10 mm bore, 3.2 m",
];
const CABLE_NAMES: [&str; 3] = ["Battery + to switch", "Switch to motor +", "Motor - to battery -"];

/// Where the boom and cylinder are pinned, in the bench's frame.
#[derive(Clone, Copy, Debug)]
struct Geometry {
    pivot: DVec3,
    base: DVec3,
    pin: DVec3,
    dir: DVec3,
    rest: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct Run {
    clock: f64,
    solve_ms: f64,
    failures: u32,
}

pub(super) struct Hydraulic {
    net: Network<f64>,
    battery: Handle<Battery>,
    switch: Handle<Switch>,
    motor: Handle<DcMotor>,
    cables: Vec<Conductor>,
    tank: Handle<Tank>,
    pump: Handle<Pump>,
    relief: Handle<Relief>,
    valve: Handle<DirectionalValve>,
    cylinder: Handle<Cylinder>,
    hoses: [Handle<Hose>; 6],
    /// The pump's outlet and the cylinder's two ports.
    nodes: [Node; 3],
    motor_port: Port,
    pump_port: Port,
    cylinder_port: Port,
    boom_joint: JointId,
    run: Run,
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Box<dyn Bench>> {
    let bench: Box<dyn Bench> = Box::new(build::build(kit)?);
    Some(bench)
}

/// Pascals as bar.
fn bar(p: f64) -> f64 {
    p / 1e5
}

impl Hydraulic {
    fn rate(world: &World, joint: JointId) -> (f64, f64) {
        match world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
            None => (0.0, 0.0),
        }
    }

    fn pressure(&self, i: usize) -> f64 {
        self.nodes.get(i).map_or(0.0, |n| self.net.potential(*n))
    }
}

impl Bench for Hydraulic {
    fn title(&self) -> &'static str {
        "Hydraulics"
    }

    fn help(&self) -> &'static str {
        "P pump motor on/off\nhold Up arrow: raise   hold Down arrow: lower"
    }

    fn view(&self) -> (f32, f32, f32) {
        (5.4, 2.3, 1.3)
    }

    fn key(&mut self, key: KeyCode) {
        if key == KeyCode::KeyP
            && let Some(s) = self.net.get_mut(self.switch)
        {
            s.closed = !s.closed;
        }
    }

    fn held(&mut self, keys: &ButtonInput<KeyCode>) {
        let command = match (keys.pressed(KeyCode::ArrowUp), keys.pressed(KeyCode::ArrowDown)) {
            (true, false) => 1.0,
            (false, true) => -1.0,
            _ => 0.0,
        };
        if let Some(v) = self.net.get_mut(self.valve) {
            v.command = command;
        }
    }

    fn before(&mut self, world: &World, lines: &mut Vec<Line>) {
        let start = std::time::Instant::now();
        self.motor_port.sense(world, &mut self.net, self.motor);
        self.pump_port.sense(world, &mut self.net, self.pump);
        self.cylinder_port.sense(world, &mut self.net, self.cylinder);
        match self.net.solve(Seconds::new(DT)) {
            Ok(_) => {
                self.motor_port.drive(&self.net, self.motor, lines);
                self.pump_port.drive(&self.net, self.pump, lines);
                self.cylinder_port.drive(&self.net, self.cylinder, lines);
            }
            Err(_) => self.run.failures += 1,
        }
        self.run.clock = start.elapsed().as_secs_f64() * 1e3;
    }

    fn after(&mut self, world: &World) {
        let start = std::time::Instant::now();
        self.motor_port.settle(world, &mut self.net, self.motor, DT);
        self.pump_port.settle(world, &mut self.net, self.pump, DT);
        self.cylinder_port.settle(world, &mut self.net, self.cylinder, DT);
        self.net.commit();
        self.run.solve_ms = smooth(self.run.solve_ms, self.run.clock + start.elapsed().as_secs_f64() * 1e3);
    }

    fn flows(&self, out: &mut [Flow]) {
        let mut flows: Vec<Flow> = self.cables.iter().map(|c| c.flow(&self.net, 48.0)).collect();
        for h in &self.hoses {
            let Some(hose) = self.net.get(*h) else { continue };
            flows.push(Flow {
                speed: hose.velocity().value(),
                bright: (bar(hose.pressure().value()) / 120.0).clamp(0.0, 1.0),
                overload: 0.0,
                heat: AIR.value(),
            });
        }
        for (o, f) in out.iter_mut().zip(flows) {
            *o = f;
        }
    }

    fn cues(&self, world: &World, cues: &mut Cues) {
        let (_, w) = Self::rate(world, self.motor_port.joint);
        cues.gauges = vec![bar(self.pressure(0)) / 160.0, bar(self.pressure(1)) / 160.0, rpm(w) / 2000.0];
        let closed = self.net.get(self.switch).is_some_and(|s| s.closed);
        let spool = self.net.get(self.valve).map_or(0.0, DirectionalValve::spool);
        cues.levers = vec![if closed { 0.3 } else { -0.3 }, -0.35 * spool];
        cues.glows.clear();
        cues.fuses.clear();
        cues.heats.clear();
    }

    fn read(&self, world: &World, probe: u16) -> String {
        self.reading(world, probe)
    }

    fn panel(&self, world: &World, out: &mut String) {
        for p in [probe::MOTOR, probe::PUMP, probe::RELIEF, probe::VALVE, probe::CYLINDER, probe::BOOM] {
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

impl Hydraulic {
    fn reading(&self, world: &World, p: u16) -> String {
        let net = &self.net;
        match p {
            probe::TANK => net.get(self.tank).map_or_else(String::new, |t| {
                format!("Oil tank: 600 x 400 x 400 mm\n{:.1} L of oil, level {:.0} mm", t.contents().to_liters(), t.level().value() * 1e3)
            }),
            probe::BATTERY => net.get(self.battery).map_or_else(String::new, |b| {
                format!("Battery: 48 V lead-acid, 200 Ah\nterminals {:.2} V, {:.1} A out", b.terminal_voltage().value(), b.current().value())
            }),
            probe::SWITCH => format!("Pump motor switch (P): {}", if net.get(self.switch).is_some_and(|s| s.closed) { "on" } else { "off" }),
            probe::MOTOR | probe::TACHO => net.get(self.motor).map_or_else(String::new, |m| {
                let (_, w) = Self::rate(world, self.motor_port.joint);
                format!(
                    "Pump motor: DC, k = 0.3 V·s/rad, 0.08 Ω\n{:.1} A, {:.2} N·m, {:.0} rpm",
                    m.current().value(),
                    m.torque().value(),
                    rpm(w)
                )
            }),
            probe::COUPLING => {
                let (_, w) = Self::rate(world, self.pump_port.joint);
                let t = net.get(self.pump).map_or(0.0, |p| p.torque().value());
                format!("Jaw coupling: motor to pump\n{:.0} rpm, carrying {t:.2} N·m", rpm(w))
            }
            probe::PUMP => net.get(self.pump).map_or_else(String::new, |pump| {
                format!(
                    "Pump: 4 cc/rev gear pump\n{:.2} L/min, raising {:.1} bar\n{:.2} N·m on its shaft",
                    pump.flow().to_liters_per_minute(),
                    bar(pump.rise().value()),
                    pump.torque().value()
                )
            }),
            probe::RELIEF => net.get(self.relief).map_or_else(String::new, |r| {
                format!(
                    "Relief valve: cracks at 100 bar\n{:.0} % open, passing {:.2} L/min\npump side at {:.1} bar",
                    r.opening() * 100.0,
                    r.flow().to_liters_per_minute(),
                    bar(self.pressure(0))
                )
            }),
            probe::VALVE => net.get(self.valve).map_or_else(String::new, |v| {
                let f = v.path_flows().map(|q| q.to_liters_per_minute());
                format!(
                    "4/3 valve, tandem centre (Up/Down arrows)\nspool {:+.2}\nP-A {:.2}  B-T {:.2}  P-B {:.2}  A-T {:.2}  P-T {:.2} L/min",
                    v.spool(),
                    f[0],
                    f[1],
                    f[2],
                    f[3],
                    f[4]
                )
            }),
            probe::FLOW_CONTROL => "One-way flow control on the A line\nfree flow to the cylinder (check valve)\n1.5 mm2 orifice back: lowering is metered".into(),
            probe::CYLINDER | probe::GAUGE_A | probe::GAUGE_P => self.read_cylinder(world),
            probe::BOOM => {
                let (angle, rate) = Self::rate(world, self.boom_joint);
                format!(
                    "Boom: 2.5 m aluminium, 212 kg steel load\nangle {:+.1} deg from rest, {:+.2} deg/s",
                    angle.to_degrees(),
                    rate.to_degrees()
                )
            }
            p if p >= probe::SUCTION => {
                let n = usize::from(p - probe::SUCTION);
                match (self.hoses.get(n).and_then(|h| net.get(*h)), HOSES.get(n)) {
                    (Some(h), Some(name)) => format!(
                        "{name}\n{:.2} L/min, {:.2} m/s\nmean pressure {:.1} bar",
                        h.flow().to_liters_per_minute(),
                        h.velocity().value(),
                        bar(h.pressure().value())
                    ),
                    _ => String::new(),
                }
            }
            p => {
                let n = usize::from(p.saturating_sub(probe::CABLES));
                match (self.cables.get(n), CABLE_NAMES.get(n)) {
                    (Some(c), Some(name)) => c.read(net, name),
                    _ => String::new(),
                }
            }
        }
    }

    fn read_cylinder(&self, world: &World) -> String {
        let Some(c) = self.net.get(self.cylinder) else { return String::new() };
        let [cap, rod] = c.pressures();
        let (travel, speed) = Self::rate(world, self.cylinder_port.joint);
        format!(
            "Cylinder: 40/22 mm x 400 mm\ncap {:.1} bar, rod {:.1} bar\nforce {:.0} N\ntravel {:.0} mm, {:+.1} mm/s",
            bar(cap.value()),
            bar(rod.value()),
            c.force().value(),
            travel * 1e3,
            speed * 1e3
        )
    }
}
