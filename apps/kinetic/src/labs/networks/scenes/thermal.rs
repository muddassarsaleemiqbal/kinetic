//! The fuel and coolant bench: a burner's DC motor turns its fuel pump, whose regulator holds 10 bar at a 0.4 gph
//! nozzle; the flame heats a water jacket; a second motor turns the coolant pump; a wax thermostat opens the jacket
//! to the radiator once the coolant reaches 82 °C, and a bypass keeps the coolant moving before then. The flame,
//! the jacket, the radiator and the coolant carrying heat between them are a heat network (`kn-net`'s thermal
//! domain), glued each step to the fuel and coolant flows.

mod build;

use bevy::prelude::*;
use kn_net::dc::{Battery, DcMotor, Switch};
use kn_net::fluid::{Burner, COOLANT, Hose, Pump, Relief, Tank, Thermostat};
use kn_net::heat::{Convection, HeatSource, Transport};
use kn_net::{Handle, Network, Node};
use kn_physics::{JointMotion, World};
use kn_units::{Kelvin, KilogramsPerSecond, Seconds, Watts};

use super::parts::{AIR, Conductor, rpm, smooth};
use crate::labs::networks::bench::{Bench, DT};
use crate::labs::networks::kit::{Cues, Flow, Kit};
use crate::labs::networks::port::{Line, Port};

/// Probes.
mod probe {
    pub(super) const FUEL_TANK: u16 = 0;
    pub(super) const BATTERY: u16 = 1;
    pub(super) const SWITCHES: u16 = 2;
    pub(super) const BURNER_MOTOR: u16 = 3;
    pub(super) const FUEL_PUMP: u16 = 4;
    pub(super) const BURNER: u16 = 5;
    pub(super) const JACKET: u16 = 6;
    pub(super) const COOLANT_MOTOR: u16 = 7;
    pub(super) const COOLANT_PUMP: u16 = 8;
    pub(super) const EXPANSION: u16 = 9;
    pub(super) const THERMOSTAT: u16 = 10;
    pub(super) const RADIATOR: u16 = 11;
    pub(super) const GAUGE_JACKET: u16 = 12;
    pub(super) const GAUGE_FUEL: u16 = 13;
    pub(super) const GAUGE_RADIATOR: u16 = 14;
    pub(super) const GAUGE_FLOW: u16 = 15;
    pub(super) const CABLES: u16 = 20;
    pub(super) const FUEL_SUCTION: u16 = 30;
    pub(super) const NOZZLE_LINE: u16 = 31;
    pub(super) const FUEL_RETURN: u16 = 32;
    pub(super) const EXPANSION_LINE: u16 = 33;
    pub(super) const PUMP_LINE: u16 = 34;
    pub(super) const HOT_LINE: u16 = 35;
    pub(super) const COLD_LINE: u16 = 36;
    pub(super) const BYPASS: u16 = 37;
}

const CABLE_NAMES: [&str; 5] = [
    "Battery + to switches",
    "Burner switch to motor",
    "Burner motor return",
    "Pump switch to motor",
    "Pump motor return",
];
const FUEL_NAMES: [&str; 3] =
    ["Fuel suction: 6 mm bore, 1.0 m", "Nozzle line: 4 mm bore, 1.0 m", "Regulator return: 6 mm bore, 1.2 m"];
const COOLANT_NAMES: [&str; 5] = [
    "Expansion tank line: 16 mm bore, 0.6 m",
    "Pump to jacket: 16 mm bore, 1.2 m",
    "Thermostat to radiator: 16 mm bore, 2.0 m",
    "Radiator to pump: 16 mm bore, 2.2 m",
    "Bypass: 8 mm bore, 1.0 m",
];

/// The heat network and its elements.
struct Heat {
    net: Network<f64>,
    jacket: Node,
    radiator: Node,
    flame: Handle<HeatSource>,
    lagging: Handle<Convection>,
    fins: Handle<Convection>,
    out: Handle<Transport>,
    back: Handle<Transport>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Run {
    clock: f64,
    solve_ms: f64,
    failures: u32,
    /// Simulated time since the flame lit, and when the thermostat began to open, s.
    lit: Option<f64>,
    opened: Option<f64>,
    time: f64,
}

pub(super) struct Thermal {
    net: Network<f64>,
    heat: Heat,
    battery: Handle<Battery>,
    /// The burner's and the coolant pump's switches.
    switches: [Handle<Switch>; 2],
    /// The burner's and the coolant pump's motors.
    motors: [Handle<DcMotor>; 2],
    cables: Vec<Conductor>,
    fuel_tank: Handle<Tank>,
    fuel_pump: Handle<Pump>,
    regulator: Handle<Relief>,
    burner: Handle<Burner>,
    fuel_hoses: [Handle<Hose>; 3],
    fuel_node: Node,
    expansion: Handle<Tank>,
    coolant_pump: Handle<Pump>,
    thermostat: Handle<Thermostat>,
    core: Handle<Hose>,
    coolant_hoses: [Handle<Hose>; 5],
    /// The burner motor, the fuel pump, the coolant motor, the coolant pump.
    ports: [Port; 4],
    run: Run,
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Box<dyn Bench>> {
    let bench: Box<dyn Bench> = Box::new(build::build(kit)?);
    Some(bench)
}

impl Thermal {
    fn temperature(&self, node: Node) -> f64 {
        self.heat.net.potential(node)
    }

    fn rate(world: &World, port: &Port) -> f64 {
        match world.joint_motion(port.joint) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        }
    }

    /// Each port in turn: (port, its element's handle as a closure target).
    fn sense(&mut self, world: &World) {
        let [p0, p1, p2, p3] = &mut self.ports;
        p0.sense(world, &mut self.net, self.motors[0]);
        p1.sense(world, &mut self.net, self.fuel_pump);
        p2.sense(world, &mut self.net, self.motors[1]);
        p3.sense(world, &mut self.net, self.coolant_pump);
    }

    fn settle(&mut self, world: &World) {
        let [p0, p1, p2, p3] = &self.ports;
        p0.settle(world, &mut self.net, self.motors[0], DT);
        p1.settle(world, &mut self.net, self.fuel_pump, DT);
        p2.settle(world, &mut self.net, self.motors[1], DT);
        p3.settle(world, &mut self.net, self.coolant_pump, DT);
    }

    /// The heat network's step: the flame's heat and the coolant's mass flow through the radiator, from this step's
    /// fuel and coolant flows.
    fn heat_step(&mut self) {
        let flame = self.net.get(self.burner).map_or(Watts::ZERO, Burner::heat);
        let through = self.net.get(self.core).map_or(0.0, |h| h.flow().value());
        let m = KilogramsPerSecond::new(through * COOLANT.density.value());
        if let Some(s) = self.heat.net.get_mut(self.heat.flame) {
            s.power = flame;
        }
        for h in [self.heat.out, self.heat.back] {
            if let Some(t) = self.heat.net.get_mut(h) {
                t.mass_flow = m;
            }
        }
        if self.heat.net.step(Seconds::new(DT)).is_err() {
            self.run.failures += 1;
        }
    }

    /// The temperature of the coolant leaving the pump: the radiator's and the bypass's returns mixed.
    fn mixed(&self) -> f64 {
        let (tj, tr) = (self.temperature(self.heat.jacket), self.temperature(self.heat.radiator));
        let radiator = self.net.get(self.core).map_or(0.0, |h| h.flow().value().abs());
        let bypass = self.coolant_hoses.get(4).and_then(|h| self.net.get(*h)).map_or(0.0, |h| h.flow().value().abs());
        if radiator + bypass > 1e-9 { (radiator * tr + bypass * tj) / (radiator + bypass) } else { tj }
    }
}

impl Bench for Thermal {
    fn title(&self) -> &'static str {
        "Fuel and coolant"
    }

    fn help(&self) -> &'static str {
        "O burner on/off\nL coolant pump on/off"
    }

    fn view(&self) -> (f32, f32, f32) {
        (4.5, 2.2, 0.4)
    }

    fn key(&mut self, key: KeyCode) {
        let n = match key {
            KeyCode::KeyO => 0,
            KeyCode::KeyL => 1,
            _ => return,
        };
        if let Some(s) = self.switches.get(n).and_then(|h| self.net.get_mut(*h)) {
            s.closed = !s.closed;
        }
    }

    fn before(&mut self, world: &World, lines: &mut Vec<Line>) {
        let start = std::time::Instant::now();
        let tj = Kelvin::new(self.temperature(self.heat.jacket)).unwrap_or(AIR);
        if let Some(t) = self.net.get_mut(self.thermostat) {
            t.set_coolant(tj);
        }
        self.sense(world);
        match self.net.solve(Seconds::new(DT)) {
            Ok(_) => {
                let [p0, p1, p2, p3] = &self.ports;
                p0.drive(&self.net, self.motors[0], lines);
                p1.drive(&self.net, self.fuel_pump, lines);
                p2.drive(&self.net, self.motors[1], lines);
                p3.drive(&self.net, self.coolant_pump, lines);
            }
            Err(_) => self.run.failures += 1,
        }
        self.run.clock = start.elapsed().as_secs_f64() * 1e3;
    }

    fn after(&mut self, world: &World) {
        let start = std::time::Instant::now();
        self.settle(world);
        self.net.commit();
        self.heat_step();
        self.run.time += DT;
        let lit = self.net.get(self.burner).is_some_and(|b| b.heat().value() > 1000.0);
        match (lit, self.run.lit) {
            (true, None) => self.run.lit = Some(self.run.time),
            (false, Some(_)) => self.run.lit = None,
            _ => {}
        }
        let open = self.net.get(self.thermostat).is_some_and(|t| t.opening() > 0.0);
        if open && self.run.opened.is_none() {
            self.run.opened = Some(self.run.time);
        }
        self.run.solve_ms = smooth(self.run.solve_ms, self.run.clock + start.elapsed().as_secs_f64() * 1e3);
    }

    fn flows(&self, out: &mut [Flow]) {
        let mut flows: Vec<Flow> = self.cables.iter().map(|c| c.flow(&self.net, 12.0)).collect();
        let hose = |h: &Handle<Hose>, scale: f64, heat: f64| {
            self.net.get(*h).map_or_else(Flow::default, |x| Flow {
                speed: x.velocity().value(),
                bright: (x.pressure().value() / scale).clamp(0.0, 1.0),
                overload: 0.0,
                heat,
            })
        };
        for h in &self.fuel_hoses {
            flows.push(hose(h, 12e5, AIR.value()));
        }
        let (tj, tr, mix) = (self.temperature(self.heat.jacket), self.temperature(self.heat.radiator), self.mixed());
        for (h, t) in self.coolant_hoses.iter().zip([mix, mix, tj, tr, tj]) {
            flows.push(hose(h, 1.5e5, t));
        }
        for (o, f) in out.iter_mut().zip(flows) {
            *o = f;
        }
    }

    fn cues(&self, world: &World, cues: &mut Cues) {
        let celsius = |k: f64| k - 273.15;
        let (tj, tr) = (self.temperature(self.heat.jacket), self.temperature(self.heat.radiator));
        let fuel = self.net.potential(self.fuel_node) / 1e5;
        let flow = self.net.get(self.coolant_pump).map_or(0.0, |p| p.flow().to_liters_per_minute());
        cues.gauges = vec![celsius(tj) / 120.0, fuel / 15.0, celsius(tr) / 120.0, flow / 40.0];
        let flame = self.net.get(self.burner).map_or(0.0, |b| b.heat().value() / 16_600.0);
        cues.glows = vec![flame];
        let lever = |h: &Handle<Switch>| if self.net.get(*h).is_some_and(|s| s.closed) { 0.3 } else { -0.3 };
        let opening = self.net.get(self.thermostat).map_or(0.0, Thermostat::opening);
        cues.levers = vec![lever(&self.switches[0]), lever(&self.switches[1]), 1.2 * opening];
        cues.heats = vec![tj, tr];
        cues.fuses.clear();
        let _ = world;
    }

    fn read(&self, world: &World, probe: u16) -> String {
        reading::read(self, world, probe)
    }

    fn panel(&self, world: &World, out: &mut String) {
        for p in [probe::BURNER, probe::JACKET, probe::THERMOSTAT, probe::RADIATOR, probe::COOLANT_PUMP] {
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
