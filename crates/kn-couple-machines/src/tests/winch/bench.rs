//! MECH-07's winch on a world: the oil network of `kn-net-fluid` and the driveline of `kn-drivetrain` on the same
//! hinges, the hydraulic motor's and the pump's mechanical ports coupled to their joints through `kn-couple`
//! (`docs/decisions.md` §213, §247).
//!
//! The circuit: a tank, a suction hose and a pump of 40 L/min delivery on a shaft held at 1,500 rpm, a relief, one
//! section of an open-centre valve with a motor spool (its A and B lines open to the tank in neutral, as a
//! counterbalance valve needs), 5 m hoses to the winch, a counterbalance valve on the motor's lifting port piloted
//! from the other line, and the 50 cc motor. The driveline: the motor's shaft, a spring-applied brake on it released
//! by the higher of the two lines' pressures, a 20:1 planetary set with its ring held and its 92 % on the sun, and the
//! drum's shaft carrying the load's weight as a torque and its mass as `m r²`.

use kn_couple::{Line, Port};
use kn_drivetrain::clutch::{Clutch, ClutchSpec, Stribeck};
use kn_drivetrain::gearbox::Planetary;
use kn_drivetrain::{Handle as Part, Shaft};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{Counterbalance, HYDRAULIC_OIL, Hose, HydraulicMotor, Pump, Relief, SectionalValve, Tank, Volume};
use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, KilogramMetersSquared, Meters, NewtonMeters};
use kn_units::{Newtons, Pascals, Seconds, SquareMeters};

use super::super::rig::Rig;

/// The load, kg, and its weight, N (standard gravity, ISO 80000-3).
pub const MASS: f64 = 2000.0;
pub const WEIGHT: f64 = MASS * 9.806_65;
/// The drum's radius, m.
pub const DRUM: f64 = 0.15;
/// The gearbox's ratio and efficiency.
pub const RATIO: f64 = 20.0;
pub const GEAR_EFFICIENCY: f64 = 0.92;
/// The motor's displacement, m³/rev, and its hydromechanical and volumetric efficiencies.
pub const DISPLACEMENT: f64 = 50e-6;
pub const ETA_HM: f64 = 0.92;
pub const ETA_V: f64 = 0.95;
/// The pump's delivery, m³/s.
pub const DELIVERY: f64 = 40e-3 / 60.0;

/// The pump's shaft speed, rad/s (1,500 rpm).
const PUMP_SPEED: f64 = 1500.0 * core::f64::consts::TAU / 60.0;
/// The prime mover's stiffness about that speed, N·m·s/rad: the pump's 120 N·m at 250 bar moves it 0.02 %.
const GOVERNOR: f64 = 4000.0;
/// The brake's capacity on the motor's shaft, N·m (1.5 times the motor's lifting torque), and the line pressures
/// between which it lifts off, Pa.
const BRAKE: f64 = 240.0;
const BRAKE_LIFTS: [f64; 2] = [10e5, 25e5];

/// The bench.
pub struct Winch {
    pub rig: Rig,
    pub net: Network<f64>,
    pub motor: Handle<HydraulicMotor>,
    pub cbv: Handle<Counterbalance>,
    valve: Handle<SectionalValve>,
    pump: Handle<Pump>,
    brake: Option<Part<Clutch>>,
    gear: Part<Planetary>,
    ports: [Port; 2],
    /// The motor's, the drum's and the pump's shafts.
    pub shafts: [Shaft; 3],
    /// The valve's A and B lines, the motor's two ports (L behind the counterbalance valve, and B), the pump's outlet.
    pub nodes: [Node; 5],
    /// Every hydraulic node, for the cavitation check.
    pub every: Vec<Node>,
    /// Steps whose solve or commit did not converge.
    pub unconverged: u32,
    /// Steps the world split into substeps, whose mean rate is not their end rate (`settle` takes it as such).
    pub split: u32,
    /// The largest gap between the motor's mean rate over a step, from its hinge's angles, and its rate, rad/s.
    pub drift: f64,
}

impl Winch {
    /// The winch with the load hanging at rest, the valve centred; without its brake if `braked` is false.
    pub fn new(braked: bool) -> Self {
        let mut rig = Rig::new();
        // The motor's rotor and the brake's discs (estimated); the drum (estimated) and the load's `m r²`.
        let motor = rig.shaft(0.006, 0.0);
        let drum = rig.shaft(MASS * DRUM * DRUM + 1.5, 0.0);
        let pump_shaft = rig.shaft(0.02, PUMP_SPEED);
        // One stage of `1 + k` = 20 (a winch's two or three stages folded into one, their 92 % on the sun).
        let set = Planetary::new(&mut rig.line, (Some(motor), None, Some(drum)), (10.0, 190.0), GEAR_EFFICIENCY);
        let gear = rig.line.add(set);
        let brake = braked.then(|| {
            let spec = ClutchSpec {
                faces: 6.0,
                outer: Meters::new(0.06),
                inner: Meters::new(0.04),
                friction: Stribeck::flat(0.1),
                runaway: KilogramMetersSquared::new(0.0),
            };
            let mut b = Clutch::new(&mut rig.line, motor, None, spec);
            b.set_clamp(b.clamp_for(NewtonMeters::new(BRAKE)));
            rig.line.add(b)
        });
        rig.line.apply(drum, -WEIGHT * DRUM, 0.0);
        rig.link();
        let joint = |rig: &Rig, s| rig.link.as_ref().and_then(|l| l.joint_of(s)).expect("a linked shaft");
        let ports = [Port::new(joint(&rig, motor)), Port::new(joint(&rig, pump_shaft))];

        let oil = HYDRAULIC_OIL;
        let mut net = Network::<f64>::default();
        let mut node = || net.node(Domain::Hydraulic);
        let (tank, inlet, outlet, p, r, va, vb, wa, l, wb) =
            (node(), node(), node(), node(), node(), node(), node(), node(), node(), node());
        net.add(Tank::new(tank, SquareMeters::new(0.2), CubicMeters::new(0.08), CubicMeters::new(0.06), oil));
        let rated = Pascals::from_bar(250.0);
        // The case's 40 L/min is the pump's delivery: no slip.
        let d_pump = CubicMetersPerRadian::new(DELIVERY / PUMP_SPEED);
        let pump = net.add(Pump::new(inlet, outlet, d_pump, 0.9, 0.0, rated, PUMP_SPEED));
        let full = CubicMetersPerSecond::new(DELIVERY);
        net.add(Relief::new(outlet, tank, Pascals::from_bar(300.0), full));
        // An NG6-size section: 13 bar a work path and 10 bar through the open centre at 40 L/min.
        let centre = SectionalValve::centre_for(full, Pascals::from_bar(10.0), oil);
        let valve = net.add(SectionalValve::new([p, r, p, r, va, vb], SquareMeters::new(2e-5), centre, oil));
        // The counterbalance valve: the case's 280 bar and 3:1, its poppet and check sized for 40 L/min.
        let setting = Pascals::from_bar(280.0);
        let cbv = net.add(Counterbalance::new([wa, l, wb], setting, 3.0, SquareMeters::new(1e-5), full, oil));
        // The motor: `η_v` = 0.95 at the case's lifting point (its leakage `G` passes 5/95 of `D ω` at 218 bar and
        // 760 rpm; the constructor's `slip` is that fraction of `D ω`).
        let omega = DELIVERY * ETA_V / DISPLACEMENT * core::f64::consts::TAU;
        let dp = WEIGHT * DRUM / (RATIO * GEAR_EFFICIENCY) / (ETA_HM * DISPLACEMENT / core::f64::consts::TAU);
        let d = CubicMetersPerRadian::from_cc_per_rev(DISPLACEMENT * 1e6);
        let slip = (1.0 - ETA_V) / ETA_V;
        let motor_el = net.add(HydraulicMotor::new(l, wb, d, ETA_HM, slip, Pascals::new(dp), omega));
        let every = vec![tank, inlet, outlet, p, r, va, vb, wa, l, wb];
        let lines = [(tank, inlet, 0.025, 0.6), (outlet, p, 0.013, 1.0), (r, tank, 0.016, 1.0)];
        let lines = lines.into_iter().chain([(va, wa, 0.013, 5.0), (vb, wb, 0.013, 5.0)]);
        for (x, y, bore, length) in lines {
            net.add(Hose::new(x, y, Meters::new(bore), Meters::new(length), oil));
            let half = 0.5 * core::f64::consts::FRAC_PI_4 * bore * bore * length;
            for n in [x, y] {
                net.add(Volume::new(n, CubicMeters::new(half), oil));
            }
        }
        // The motor's port behind the counterbalance valve and its passages (estimated).
        net.add(Volume::new(l, CubicMeters::new(5e-5), oil));
        Self {
            rig,
            net,
            motor: motor_el,
            cbv,
            valve,
            pump,
            brake,
            gear,
            ports,
            shafts: [motor, drum, pump_shaft],
            nodes: [va, vb, l, wb, outlet],
            every,
            unconverged: 0,
            drift: 0.0,
            split: 0,
        }
    }

    /// Moves the spool: 1 lifts, −1 lowers, 0 centres.
    pub fn spool(&mut self, command: f64) {
        if let Some(v) = self.net.get_mut(self.valve) {
            v.command = command;
        }
    }

    /// The torque the gearbox puts on the drum, N·m: its carrier's, `−(1 + k)` times its sun's.
    pub fn drum_torque(&self) -> f64 {
        self.rig.line.get(self.gear).map_or(0.0, |g| -(1.0 + g.k()) * g.sun_torque().value())
    }

    /// The brake's capacity and whether it held, for the record.
    pub fn brake(&self) -> Option<(f64, bool, f64)> {
        let b = self.brake.and_then(|b| self.rig.line.get(b))?;
        Some((b.capacity().value(), b.sticking(), b.torque().value()))
    }

    /// A node's gauge pressure, Pa.
    pub fn pressure(&self, n: Node) -> f64 {
        self.net.potential(n)
    }

    /// The load's speed up the drum, m/s.
    pub fn line_speed(&self) -> f64 {
        self.rig.rate(self.shafts[1]) * DRUM
    }

    /// The motor's pressure drop, its lifting port over its other, Pa.
    pub fn motor_drop(&self) -> f64 {
        self.pressure(self.nodes[2]) - self.pressure(self.nodes[3])
    }

    /// The pump's delivery, m³/s.
    pub fn delivery(&self) -> f64 {
        self.net.get(self.pump).map_or(0.0, |p| p.flow().value())
    }

    /// One step: the brake set from the lines' pressures at the last commit; the ports sensed and the network
    /// solved; the ports' drive lines and the prime mover's on the pump; the driveline's link sets every shaft's
    /// drive, and the ported shafts' lines then take the driveline's own drive on them as well and replace it; the
    /// world steps, the link and the ports read it, and the network commits.
    pub fn step(&mut self) {
        let h = self.rig.h();
        let [va, vb, ..] = self.nodes;
        let shuttle = self.pressure(va).max(self.pressure(vb));
        if let Some(b) = self.brake.and_then(|b| self.rig.line.get_mut(b)) {
            let held = ((BRAKE_LIFTS[1] - shuttle) / (BRAKE_LIFTS[1] - BRAKE_LIFTS[0])).clamp(0.0, 1.0);
            let clamp = b.clamp_for(NewtonMeters::new(BRAKE)).value() * held;
            b.set_clamp(Newtons::new(clamp));
        }
        let [motor_port, pump_port] = &mut self.ports;
        motor_port.sense(&self.rig.world, &mut self.net, self.motor);
        pump_port.sense(&self.rig.world, &mut self.net, self.pump);
        let solved = self.net.solve(Seconds::new(h)).expect("a positive step");
        self.unconverged += u32::from(!solved.converged);
        let mut lines = Vec::new();
        motor_port.drive(&self.net, self.motor, &mut lines);
        pump_port.drive(&self.net, self.pump, &mut lines);
        add(&mut lines, pump_port.joint, GOVERNOR * PUMP_SPEED, GOVERNOR);
        let link = self.rig.link.as_mut().expect("linked");
        link.before(&mut self.rig.world, &mut self.rig.line);
        for (port, shaft) in [(&*motor_port, self.shafts[0]), (&*pump_port, self.shafts[2])] {
            if let Some(d) = self.rig.line.drives().get(shaft.index()) {
                add(&mut lines, port.joint, d.effort, d.damping);
            }
        }
        kn_couple::apply(&mut self.rig.world, &lines);
        self.rig.world.step();
        self.split += u32::from(self.rig.world.substeps_last() > 1);
        link.after(&self.rig.world, &mut self.rig.line);
        let mean = motor_port.mean_rate(&self.rig.world, h).unwrap_or(0.0);
        self.drift = self.drift.max((mean - self.rig.rate(self.shafts[0])).abs());
        settle(&self.rig.world, &mut self.net, motor_port.joint, self.motor);
        settle(&self.rig.world, &mut self.net, pump_port.joint, self.pump);
        self.net.commit();
        self.unconverged += u32::from(!self.net.report().converged);
    }
}

/// After the world's step: tells the network a ported joint's angle and its rate at the step's end, which is its mean
/// rate over the step (`x₁ = x₀ + h v₁`). `Port::settle` takes the mean from the angles, and a loaded rigid bounded
/// row (the brake holding) lets the angles drift while the rates hold (issue #114, item 3; `docs/decisions.md` §212):
/// the drift read as the motor turning, about 1.3 rad/s with the brake on, and the network pumped oil for it.
fn settle<T: kn_net_core::Element<f64>>(
    world: &kn_physics::World,
    net: &mut Network<f64>,
    joint: kn_physics::JointId,
    h: Handle<T>,
) {
    if let Some(kn_physics::JointMotion::Turning { angle, rate }) = world.joint_motion(joint) {
        net.set_motion(h, kn_net_core::PortMotion::Turning { angle, rate });
    }
}

/// Adds `effort − damping ω` to a joint's line.
fn add(lines: &mut Vec<Line>, joint: kn_physics::JointId, effort: f64, damping: f64) {
    match lines.iter_mut().find(|l| l.joint == joint) {
        Some(l) => {
            l.effort += effort;
            l.damping += damping;
        }
        None => lines.push(Line { joint, rotary: true, effort, damping }),
    }
}
