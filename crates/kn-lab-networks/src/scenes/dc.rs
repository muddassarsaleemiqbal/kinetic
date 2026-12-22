//! The 12 V bench: a battery, a rocker switch, a 20 A blade fuse, a 21 W lamp and a DC motor turning a flywheel,
//! all wired with copper cable; a second switch puts a 0.33 Ω heater across the supply, an overload the fuse
//! clears by its curve (ISO 8820-3). An alternator on a spindle charges the battery ([`charging`]).

use bevy::prelude::*;
use kn_net::dc::{Battery, DcMotor, Fuse, Lamp, Resistor, Switch};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{JointFriction, JointKind, Material, World};
use kn_units::{Amps, Coulombs, Henries, NewtonMeters, Ohms, Seconds, VoltSecondsPerRadian, Volts, Watts};

use super::parts::{Conductor, cable, rpm, smooth};
use crate::bench::{Bench, DT};
use crate::kit::{Carrier, Cues, Flow, Kit, Paint, cuboid, cylinder, sphere, v};
use kn_couple::{Line, Port};

mod charging;
use charging::Charging;

/// The motor's torque constant, V·s/rad: no-load speed E/k = 212 rad/s (2,020 rpm) on a full battery.
const MOTOR_K: f64 = 0.06;
/// Probes.
const BATTERY: u16 = 0;
const MAIN: u16 = 1;
const FUSE: u16 = 2;
const LAMP: u16 = 3;
const HEATER_SWITCH: u16 = 4;
const HEATER: u16 = 5;
const MOTOR: u16 = 6;
const FLYWHEEL: u16 = 7;
const AMMETER: u16 = 8;
const VOLTMETER: u16 = 9;
const TACHO: u16 = 10;
const ALTERNATOR: u16 = 11;
/// Cables' probes start here.
const CABLES: u16 = 20;
/// Cable names, in build order.
const NAMES: [&str; 13] = [
    "Battery + to switch",
    "Switch to fuse",
    "Fuse to bus",
    "Bus to lamp",
    "Lamp return",
    "Bus to motor",
    "Motor return",
    "Bus to heater switch",
    "Heater switch to heater",
    "Heater return",
    "Return to battery -",
    "Alternator to battery +",
    "Alternator's return",
];

struct Dc {
    net: Network<f64>,
    battery: Handle<Battery>,
    main: Handle<Switch>,
    fuse: Handle<Fuse>,
    lamp: Handle<Lamp>,
    heater_switch: Handle<Switch>,
    heater: Handle<Resistor>,
    motor: Handle<DcMotor>,
    port: Port,
    charging: Charging,
    cables: Vec<Conductor>,
    /// The overload's current, as a multiple of the fuse's rating, when it began.
    onset: Option<f64>,
    clock: f64,
    solve_ms: f64,
    failures: u32,
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Box<dyn Bench>> {
    furniture(kit);
    let ground = kit.world.bodies().next()?;
    // The rotor inside the motor's housing, the shaft and the flywheel: one rotating assembly on the rotor's
    // bearings (dry friction 0.02 N·m).
    let axis = v(1.0, 0.0, 0.0);
    let rotor = kit.body(
        cylinder(0.035, 0.1),
        Material::STEEL,
        v(0.95, 0.92, 0.0),
        kn_math::DQuat::IDENTITY,
        Paint::Rgb([120, 90, 60], true),
        Some(MOTOR),
    )?;
    let shaft = kit.body(
        cylinder(0.006, 0.2),
        Material::STEEL,
        v(1.06, 0.92, 0.0),
        kn_math::DQuat::IDENTITY,
        Paint::Rgb([200, 200, 205], true),
        Some(FLYWHEEL),
    )?;
    let wheel = kit.body(
        cylinder(0.08, 0.02),
        Material::STEEL,
        v(1.14, 0.92, 0.0),
        kn_math::DQuat::IDENTITY,
        Paint::Rgb([150, 158, 170], true),
        Some(FLYWHEEL),
    )?;
    kit.rider(
        wheel,
        cuboid(0.003, 0.06, 0.012),
        kn_physics::Pose::at(v(0.0115, 0.045, 0.0)),
        Paint::Rgb([250, 250, 250], false),
    );
    let bearing = kit.at(0.95, 0.92, 0.0);
    let mut hinge = kit.desc(JointKind::Hinge { limits: None }, ground, rotor, bearing, axis)?;
    hinge.friction = JointFriction { torque: NewtonMeters::new(0.02), ..JointFriction::default() };
    let joint = kit.joint_desc(ground, rotor, &hinge)?;
    kit.joint(JointKind::Fixed, rotor, shaft, kit.at(1.0, 0.92, 0.0), axis)?;
    kit.joint(JointKind::Fixed, shaft, wheel, kit.at(1.14, 0.92, 0.0), axis)?;

    let mut net = Network::<f64>::default();
    let mut node = || net.node(Domain::Electric);
    let (pos, s_in, s_out, f_in, f_out, bus) = (node(), node(), node(), node(), node(), node());
    let (lamp_a, lamp_b, m_a, m_b, h_in, h_out, h_a, h_b, neg) =
        (node(), node(), node(), node(), node(), node(), node(), node(), node());
    let (g_a, g_b) = (node(), node());
    let battery = net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let main = net.add(Switch::new(s_in, s_out));
    let fuse = net.add(Fuse::blade(f_in, f_out, Amps::new(20.0)));
    let lamp = net.add(Lamp::new(lamp_a, lamp_b, Volts::new(12.0), Watts::new(21.0)));
    let heater_switch = net.add(Switch::new(h_in, h_out));
    let heater = net.add(Resistor::new(h_a, h_b, Ohms::new(0.33)));
    let k = VoltSecondsPerRadian::new(MOTOR_K);
    let motor = net.add(DcMotor::new(m_a, m_b, k, Ohms::new(0.5), Henries::new(1e-3)));
    let charging = Charging::new(kit, &mut net, (g_a, g_b), ALTERNATOR)?;
    let runs = [
        (pos, s_in, 0.7, 2.5),
        (s_out, f_in, 0.25, 2.5),
        (f_out, bus, 0.2, 2.5),
        (bus, lamp_a, 0.5, 1.0),
        (lamp_b, neg, 0.5, 1.0),
        (bus, m_a, 1.4, 2.5),
        (m_b, neg, 1.4, 2.5),
        (bus, h_in, 0.75, 2.5),
        (h_out, h_a, 0.4, 2.5),
        (h_b, neg, 0.75, 2.5),
        (neg, Node::REFERENCE, 1.2, 2.5),
        (g_a, pos, 0.8, 16.0),
        (g_b, Node::REFERENCE, 0.8, 16.0),
    ];
    let cables = runs.iter().map(|&(a, b, l, mm2)| cable(&mut net, a, b, l, mm2)).collect();
    wires(kit);
    Some(Box::new(Dc {
        net,
        battery,
        main,
        fuse,
        lamp,
        heater_switch,
        heater,
        motor,
        port: Port::new(joint),
        charging,
        cables,
        onset: None,
        clock: 0.0,
        solve_ms: 0.0,
        failures: 0,
    }))
}

/// The table, the battery, the switches, the fuse holder, the lamp, the heater, the motor's housing and the
/// gauge board.
fn furniture(kit: &mut Kit) {
    let wood = Paint::Rgb([150, 110, 70], false);
    let black = Paint::Rgb([25, 25, 28], false);
    kit.prop(cuboid(3.4, 0.05, 1.1), v(0.0, 0.775, 0.0), wood, None);
    for (x, z) in [(-1.6, -0.48), (1.6, -0.48), (-1.6, 0.48), (1.6, 0.48)] {
        kit.prop(cuboid(0.06, 0.75, 0.06), v(x, 0.375, z), wood, None);
    }
    kit.prop(cuboid(0.28, 0.2, 0.18), v(-1.3, 0.9, 0.0), Paint::Rgb([40, 42, 48], false), Some(BATTERY));
    let post = |kit: &mut Kit, x: f64, rgb| {
        kit.turned(cylinder(0.012, 0.03), v(x, 1.015, 0.05), along_y(), Paint::Rgb(rgb, false), Some(BATTERY));
    };
    post(kit, -1.38, [200, 30, 30]);
    post(kit, -1.22, [30, 30, 30]);
    kit.prop(cuboid(0.07, 0.03, 0.07), v(-0.85, 0.815, 0.25), black, Some(MAIN));
    kit.lever(cuboid(0.012, 0.012, 0.05), v(-0.85, 0.836, 0.25), 0, Paint::Rgb([200, 40, 40], false), Some(MAIN));
    kit.prop(cuboid(0.07, 0.025, 0.045), v(-0.55, 0.8125, 0.25), black, Some(FUSE));
    kit.prop(cuboid(0.019, 0.019, 0.005), v(-0.55, 0.835, 0.25), Paint::Fuse(0, [235, 205, 40]), Some(FUSE));
    for z in [0.25, 0.1] {
        kit.prop(cuboid(0.06, 0.02, 0.04), v(-0.3, 0.81, z), Paint::Rgb([60, 60, 66], false), None);
    }
    kit.turned(cylinder(0.018, 0.06), v(0.0, 0.83, -0.15), along_y(), Paint::Rgb([170, 170, 175], true), Some(LAMP));
    kit.prop(sphere(0.03), v(0.0, 0.89, -0.15), Paint::Glow(0, [255, 214, 150]), Some(LAMP));
    kit.prop(cuboid(0.07, 0.03, 0.07), v(0.45, 0.815, 0.25), black, Some(HEATER_SWITCH));
    kit.lever(
        cuboid(0.012, 0.012, 0.05),
        v(0.45, 0.836, 0.25),
        1,
        Paint::Rgb([230, 150, 30], false),
        Some(HEATER_SWITCH),
    );
    kit.prop(cuboid(0.25, 0.08, 0.12), v(0.5, 0.84, -0.25), Paint::Rgb([110, 100, 92], true), Some(HEATER));
    kit.prop(cylinder(0.05, 0.12), v(0.95, 0.92, 0.0), Paint::Rgb([30, 60, 120], false), Some(MOTOR));
    kit.prop(cuboid(0.08, 0.07, 0.07), v(0.95, 0.835, 0.0), Paint::Rgb([30, 60, 120], false), Some(MOTOR));
    kit.prop(cuboid(1.2, 0.3, 0.02), v(-0.6, 1.05, -0.47), Paint::Rgb([45, 48, 55], false), None);
    let dials = [(-0.95, AMMETER, "A\n0-40"), (-0.6, VOLTMETER, "V\n0-16"), (-0.25, TACHO, "rpm\n0-2500")];
    for (n, (x, probe, legend)) in dials.into_iter().enumerate() {
        kit.gauge(v(x, 1.05, -0.455), v(0.0, 0.0, 1.0), legend, u16::try_from(n).unwrap_or(0), probe);
    }
}

/// A rotation standing a cylinder (local x) upright.
fn along_y() -> kn_math::DQuat {
    kn_math::DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)
}

/// The cables, in the same order as the network's.
fn wires(kit: &mut Kit) {
    let r = 0.004;
    let paths: [&[kn_math::DVec3]; 13] = [
        &[v(-1.38, 1.03, 0.05), v(-1.38, 1.07, 0.15), v(-1.1, 0.83, 0.25), v(-0.88, 0.83, 0.25)],
        &[v(-0.82, 0.83, 0.25), v(-0.58, 0.83, 0.25)],
        &[v(-0.52, 0.83, 0.25), v(-0.33, 0.83, 0.25)],
        &[v(-0.28, 0.83, 0.25), v(-0.1, 0.83, 0.0), v(-0.02, 0.84, -0.15)],
        &[v(0.02, 0.84, -0.15), v(-0.1, 0.825, 0.05), v(-0.28, 0.825, 0.1)],
        &[v(-0.27, 0.83, 0.27), v(0.3, 0.83, 0.38), v(0.88, 0.83, 0.2), v(0.93, 0.97, 0.03)],
        &[v(0.97, 0.97, 0.03), v(0.92, 0.825, 0.15), v(0.3, 0.825, 0.13), v(-0.27, 0.825, 0.1)],
        &[v(-0.27, 0.83, 0.24), v(0.2, 0.83, 0.3), v(0.42, 0.83, 0.25)],
        &[v(0.48, 0.83, 0.25), v(0.66, 0.83, 0.05), v(0.63, 0.85, -0.22)],
        &[v(0.37, 0.85, -0.22), v(0.2, 0.825, -0.05), v(-0.27, 0.825, 0.09)],
        &[v(-0.33, 0.825, 0.1), v(-1.0, 0.83, 0.1), v(-1.22, 1.07, 0.12), v(-1.22, 1.03, 0.05)],
        &[v(-0.68, 0.94, -0.22), v(-0.75, 1.0, -0.05), v(-1.2, 1.1, 0.0), v(-1.38, 1.07, 0.03), v(-1.38, 1.03, 0.05)],
        &[v(-0.72, 0.94, -0.28), v(-0.85, 0.99, -0.12), v(-1.12, 1.07, 0.0), v(-1.22, 1.03, 0.05)],
    ];
    for (n, path) in paths.into_iter().enumerate() {
        kit.wire(path, r, Carrier::DcLow, CABLES + u16::try_from(n).unwrap_or(0));
    }
}

impl Bench for Dc {
    fn title(&self) -> &'static str {
        "12 V"
    }

    fn help(&self) -> &'static str {
        "Z main switch\nX heater switch (overload)\nC fit a new 20 A fuse\nB alternator's speed\nN burn or short a diode of it"
    }

    fn key(&mut self, key: KeyCode) {
        match key {
            KeyCode::KeyZ => toggle(&mut self.net, self.main),
            KeyCode::KeyX => toggle(&mut self.net, self.heater_switch),
            KeyCode::KeyC => {
                if let Some(f) = self.net.get_mut(self.fuse)
                    && f.blown()
                {
                    f.replace();
                    self.onset = None;
                }
            }
            KeyCode::KeyB => self.charging.next_speed(),
            KeyCode::KeyN => self.charging.next_fault(&mut self.net),
            _ => {}
        }
    }

    fn before(&mut self, world: &World, lines: &mut Vec<Line>) {
        let start = std::time::Instant::now();
        self.port.sense(world, &mut self.net, self.motor);
        self.charging.sense(world, &mut self.net);
        match self.net.solve(Seconds::new(DT)) {
            Ok(_) => {
                self.port.drive(&self.net, self.motor, lines);
                self.charging.drive(&self.net, lines);
            }
            Err(_) => self.failures += 1,
        }
        self.clock = start.elapsed().as_secs_f64() * 1e3;
    }

    fn after(&mut self, world: &World) {
        let start = std::time::Instant::now();
        self.port.settle(world, &mut self.net, self.motor, DT);
        self.charging.settle(world, &mut self.net);
        self.net.commit();
        if let Some(f) = self.net.get(self.fuse) {
            let multiple = f.current().value().abs() / f.rating().value();
            let over = multiple > 1.2 && !f.blown();
            if over && self.onset.is_none() {
                self.onset = Some(multiple);
            } else if !over && !f.blown() {
                self.onset = None;
            }
        }
        self.solve_ms = smooth(self.solve_ms, self.clock + start.elapsed().as_secs_f64() * 1e3);
    }

    fn flows(&self, out: &mut [Flow]) {
        for (f, c) in out.iter_mut().zip(&self.cables) {
            *f = c.flow(&self.net, 12.0);
        }
    }

    fn cues(&self, world: &World, cues: &mut Cues) {
        let net = &self.net;
        let amps = net.get(self.battery).map_or(0.0, |b| b.current().value());
        let volts = net.get(self.battery).map_or(0.0, |b| b.terminal_voltage().value());
        let speed = self.speed(world);
        cues.gauges = vec![amps / 40.0, volts / 16.0, rpm(speed) / 2500.0];
        cues.glows = vec![net.get(self.lamp).map_or(0.0, Lamp::glow)];
        cues.fuses = vec![net.get(self.fuse).is_some_and(Fuse::blown)];
        let lever = |h| if net.get(h).is_some_and(|s: &Switch| s.closed) { 0.3 } else { -0.3 };
        cues.levers = vec![lever(self.main), lever(self.heater_switch)];
        cues.heats.clear();
    }

    fn read(&self, world: &World, probe: u16) -> String {
        let net = &self.net;
        match probe {
            BATTERY | VOLTMETER => net.get(self.battery).map_or_else(String::new, |b| {
                format!(
                    "Battery: 12 V lead-acid, 60 Ah, 10 mΩ\nEMF {:.2} V, terminals {:.2} V\n{:.2} A out, {:.1} W\ncharge {:.1} %",
                    b.emf().value(),
                    b.terminal_voltage().value(),
                    b.current().value(),
                    b.power().value(),
                    b.state_of_charge() * 100.0
                )
            }),
            MAIN | HEATER_SWITCH => {
                let h = if probe == MAIN { self.main } else { self.heater_switch };
                let closed = net.get(h).is_some_and(|s| s.closed);
                let name = if probe == MAIN { "Main switch (Z)" } else { "Heater switch (X)" };
                let i = net.get(h).map_or(0.0, |s| s.current().value());
                format!("{name}: {}\n{i:.2} A", if closed { "closed" } else { "open" })
            }
            FUSE => self.read_fuse(),
            LAMP => net.get(self.lamp).map_or_else(String::new, |l| {
                format!(
                    "Lamp: 12 V 21 W filament\n{:.2} A, {:.1} W\nfilament {:.0} K, {:.2} Ω",
                    l.current().value(),
                    l.power().value(),
                    l.filament().value(),
                    l.resistance().value()
                )
            }),
            HEATER => net.get(self.heater).map_or_else(String::new, |r| {
                let (i, u) = (r.current().value(), r.voltage().value());
                format!("Heater: 0.33 Ω\n{i:.2} A, {u:.2} V, {:.0} W", i * u)
            }),
            MOTOR | FLYWHEEL | TACHO => self.read_motor(world),
            ALTERNATOR => self.charging.read(net),
            AMMETER => format!("Ammeter (battery): {:.2} A", net.get(self.battery).map_or(0.0, |b| b.current().value())),
            p => {
                let n = usize::from(p.saturating_sub(CABLES));
                match (self.cables.get(n), NAMES.get(n)) {
                    (Some(c), Some(name)) => c.read(net, name),
                    _ => String::new(),
                }
            }
        }
    }

    fn panel(&self, world: &World, out: &mut String) {
        for probe in [BATTERY, ALTERNATOR, FUSE, LAMP, MOTOR, HEATER] {
            out.push_str(&self.read(world, probe));
            out.push_str("\n\n");
        }
        if self.failures > 0 {
            out.push_str(&format!("SOLVER FAILED {} times\n", self.failures));
        }
    }

    fn solve_ms(&self) -> f64 {
        self.solve_ms
    }
}

impl Dc {
    fn speed(&self, world: &World) -> f64 {
        match world.joint_motion(self.port.joint) {
            Some(kn_physics::JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        }
    }

    fn read_fuse(&self) -> String {
        let Some(f) = self.net.get(self.fuse) else { return String::new() };
        let multiple = f.current().value().abs() / f.rating().value();
        let mut s = format!(
            "Fuse: 20 A blade (ISO 8820-3)\n{}\n{:.2} A = {:.2} x rating\nelement heat {:.0} % of melting",
            if f.blown() { "BLOWN (C fits a new one)" } else { "intact" },
            f.current().value(),
            multiple,
            100.0 * f.heat() / f.law().limit()
        );
        if let Some(m) = self.onset {
            let curve = f.law().time(m).map_or(f64::INFINITY, Seconds::value);
            s.push_str(&format!("\noverload began at {m:.2} x: its curve opens it in {curve:.2} s"));
        }
        if let Some(t) = f.blew_after() {
            s.push_str(&format!("\nopened {:.3} s after the overload began", t.value()));
        }
        s
    }

    fn read_motor(&self, world: &World) -> String {
        let Some(m) = self.net.get(self.motor) else { return String::new() };
        let speed = self.speed(world);
        format!(
            "DC motor: k = 0.06 V·s/rad, 0.5 Ω\n{:.2} A, back-EMF {:.2} V\n{:.3} N·m on the shaft\n{:.0} rpm ({speed:.1} rad/s)\nflywheel 160 x 20 mm steel",
            m.current().value(),
            m.back_emf().value(),
            m.torque().value(),
            rpm(speed)
        )
    }
}

/// Flips a switch.
fn toggle(net: &mut Network<f64>, h: Handle<Switch>) {
    if let Some(s) = net.get_mut(h) {
        s.closed = !s.closed;
    }
}
