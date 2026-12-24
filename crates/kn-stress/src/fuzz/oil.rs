//! The fuzzer's hydraulic machines: a tank, pumps on a turning shaft, reliefs, accumulators, hoses, and valves thrown at random that work cylinders under loads and
//! motors on wheels, some behind counterbalance valves, with a hose that may burst mid-run.

use kn_math::{DQuat, DVec3};
use kn_net::fluid::{
    Accumulator, Check, Counterbalance, Cylinder, HYDRAULIC_OIL, Hose, HydraulicMotor, Orifice, Pump, Relief,
    SectionalValve, Tank, Volume,
};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointId, JointKind, Material, World};
use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, Pascals, SquareMeters};

use super::Trial;
use super::physics::{bounded, built};
use crate::hash::Hasher;
use crate::rig::{Rig, cuboid, cylinder};
use crate::rng::Rng;
use crate::{Coupled, Stage};

const BAR: f64 = 1e5;
/// The most a real machine's parts are rated to hold is some 700 bar; an oil column stopped dead at 100 m/s rises by 1,400 bar (`ρ c Δv`). Past ten times the first something is wrong.
const MOST: f64 = 7_000.0 * BAR;
/// No oil is drawn below a vacuum: an atmosphere under the outside air, and a tolerance.
const LEAST: f64 = -1.1 * BAR;

/// A hydraulic machine under test.
pub(super) struct Oil {
    stage: Stage,
    bodies: Vec<BodyId>,
    nodes: Vec<Node>,
    /// The engine's torque at a standstill, N·m, and the speed it is set to, rad/s.
    stalls: f64,
    speed: f64,
    valves: Vec<Handle<SectionalValve>>,
    burst: Option<(u32, Handle<Orifice>, SquareMeters)>,
    rng: Rng,
    /// What it is, for a failure's report.
    made: String,
}

/// What one line works with: the oil it is given and the pressure its relief holds.
struct Line {
    out: Node,
    tank: Node,
    flow: f64,
    relief: f64,
}

fn node(net: &mut Network<f64>, nodes: &mut Vec<Node>) -> Node {
    let n = net.node(Domain::Hydraulic);
    nodes.push(n);
    n
}

fn lpm(flow: f64) -> CubicMetersPerSecond {
    CubicMetersPerSecond::new(flow)
}

/// The opening that passes `flow` at a drop of `drop` (`Q = 0.62 A √(2 Δp / ρ)`).
fn passes(flow: f64, drop: f64) -> SquareMeters {
    SquareMeters::new(flow / (0.62 * (2.0 * drop / 870.0).sqrt()))
}

/// A hose from `from` that carries `flow` at 1 to 8 m/s, and the node at its far end, which holds the hose's own oil:
/// a line between a valve and the actuator is full of it, and a node with none has none to pull apart, so one shut in
/// at both ends by a check and a seated poppet had nothing to take the hose's weep and no pressure would balance it
/// (`docs/decisions.md` §1119).
fn hosed(rng: &mut Rng, net: &mut Network<f64>, nodes: &mut Vec<Node>, from: Node, flow: f64) -> Node {
    let to = node(net, nodes);
    let bore = (flow / rng.range(1.0, 8.0) / core::f64::consts::FRAC_PI_4).sqrt();
    let length = rng.log_range(0.2, 20.0);
    net.add(Hose::new(from, to, Meters::new(bore), Meters::new(length), HYDRAULIC_OIL));
    let held = core::f64::consts::FRAC_PI_4 * bore * bore * length;
    net.add(Volume::new(to, CubicMeters::new(held), HYDRAULIC_OIL));
    to
}

/// A random hydraulic machine.
pub(super) fn oil(rng: &mut Rng, world: World) -> Result<Oil, String> {
    let mut stage = Stage::new(world);
    let mut rig = Rig::new(&mut stage.world, 1);
    let mut c = Coupled::new(Network::<f64>::default());
    let mut nodes = Vec::new();
    let steel = Material::STEEL;
    let frame = built(
        rig.world,
        &BodyDesc::fixed(cuboid(0.3, 0.3, 0.3), steel, kn_physics::Pose::at(DVec3::new(-0.6, 1.0, 0.0))),
    )?;
    let flywheel = built(
        rig.world,
        &BodyDesc::dynamic(cylinder(0.2, 0.1), steel, kn_physics::Pose::new(DVec3::Y, DQuat::IDENTITY)),
    )?;
    rig.world.set_group(flywheel, rig.group);
    let mut bodies = vec![flywheel];
    let shaft = rig
        .joint(JointKind::Hinge { limits: None }, frame, flywheel, DVec3::Y, DVec3::X)
        .ok_or("no bearing for the shaft")?;
    let tank = node(&mut c.net, &mut nodes);
    let room = CubicMeters::new(1.0);
    c.net.add(Tank::new(tank, SquareMeters::new(1.0), room, CubicMeters::new(0.6), HYDRAULIC_OIL));
    let (mut valves, mut torque, mut made) = (Vec::new(), 0.0, String::new());
    let mut burst = None;
    for p in 0..=rng.below(2) {
        let cc = rng.log_range(2.0, 200.0);
        let line = Line {
            out: node(&mut c.net, &mut nodes),
            tank,
            flow: cc * 1e-6 / core::f64::consts::TAU * 160.0,
            relief: rng.range(50.0, 350.0) * BAR,
        };
        torque += cc * 1e-6 / core::f64::consts::TAU * line.relief;
        made += &format!("[{cc:.0} cc, relief {:.0} bar", line.relief / BAR);
        feed(rng, &mut c, &line, shaft);
        let sections = 1 + rng.below(3);
        let mut passage = line.out;
        for v in 0..sections {
            let next = if v + 1 == sections { tank } else { node(&mut c.net, &mut nodes) };
            let at = DVec3::new(3.0 + 3.0 * f64::from(u8::try_from(4 * p + v).unwrap_or(0)), 0.0, 0.0);
            let through = [passage, next];
            valves.push(consumer(rng, &mut rig, (&mut c, &mut nodes), (&line, through), at, (&mut bodies, &mut made))?);
            passage = next;
        }
        if rng.chance(0.2) {
            let hole = c.net.add(Orifice::new(line.out, tank, SquareMeters::new(1e-12), HYDRAULIC_OIL));
            let area = passes(line.flow, rng.log_range(0.5, 100.0) * BAR);
            burst = Some((60 + u32::try_from(rng.below(120)).unwrap_or(0), hole, area));
            made += ", bursts";
        }
        made += "] ";
    }
    stage.nets.push(c);
    Ok(Oil {
        stage,
        bodies,
        nodes,
        stalls: torque * rng.range(0.5, 4.0),
        speed: 0.0,
        valves,
        burst,
        rng: Rng::new(rng.next_u64()),
        made,
    })
}

/// A line's pump on `shaft`, its relief, and sometimes a check before an accumulator, or the line's own oil.
fn feed(rng: &mut Rng, c: &mut Coupled<f64>, line: &Line, shaft: JointId) {
    let charged = rng.chance(0.4);
    let at_pump = if charged { c.net.node(Domain::Hydraulic) } else { line.out };
    let displacement = CubicMetersPerRadian::new(line.flow / 160.0);
    let slip = rng.range(0.01, 0.1);
    let pump = c.net.add(Pump::new(
        line.tank,
        at_pump,
        displacement,
        rng.range(0.8, 0.95),
        slip,
        Pascals::new(line.relief),
        160.0,
    ));
    c.link(shaft, pump);
    let rated = lpm(line.flow * rng.range(1.0, 3.0));
    c.net.add(Relief::new(at_pump, line.tank, Pascals::new(line.relief), rated));
    if charged {
        c.net.add(Check::new(at_pump, line.out, Pascals::new(0.5 * BAR), lpm(line.flow)));
        let gas = CubicMeters::new(rng.log_range(2e-4, 5e-2));
        c.net.add(Accumulator::new(line.out, gas, Pascals::new(line.relief * rng.range(0.2, 0.9))));
    }
    // Its galleries and lines: a line with no oil in it would hold any tension.
    c.net.add(Volume::new(line.out, CubicMeters::new(rng.log_range(1e-5, 1e-2)), HYDRAULIC_OIL));
    if charged {
        c.net.add(Volume::new(at_pump, CubicMeters::new(rng.log_range(1e-5, 1e-3)), HYDRAULIC_OIL));
    }
}

/// A section of the valve bank on `line` and what it works at `at`: a cylinder under a load, or a motor turning a wheel.
fn consumer(
    rng: &mut Rng,
    rig: &mut Rig<'_>,
    (c, nodes): (&mut Coupled<f64>, &mut Vec<Node>),
    (line, [before, after]): (&Line, [Node; 2]),
    at: DVec3,
    (bodies, made): (&mut Vec<BodyId>, &mut String),
) -> Result<Handle<SectionalValve>, String> {
    let flow = line.flow * rng.log_range(0.2, 2.0);
    let [a, b] = [(); 2].map(|()| node(&mut c.net, nodes));
    let area = passes(flow, rng.log_range(3.0, 30.0) * BAR);
    // Its passage lets the pump's whole flow by at a few bar.
    let passage = passes(line.flow, rng.range(0.5, 5.0) * BAR);
    let section = SectionalValve::new([before, after, line.out, line.tank, a, b], area, passage, HYDRAULIC_OIL);
    let section = match rng.below(3) {
        0 => section,
        1 => section.blocked(),
        _ => section.proportional(),
    };
    let valve = c.net.add(section);
    let [mut a, mut b] = [a, b];
    let hosing = rng.chance(0.6);
    if hosing {
        (a, b) = (hosed(rng, &mut c.net, nodes, a, flow), hosed(rng, &mut c.net, nodes, b, flow));
    }
    let share = rng.log_range(0.02, 1.3);
    let holds = rng.chance(0.4);
    if holds {
        let load = node(&mut c.net, nodes);
        let setting = Pascals::new(line.relief * share.clamp(0.1, 1.0) * 1.3);
        let ratio = rng.range(1.5, 10.0);
        c.net.add(Counterbalance::new([a, load, b], setting, ratio, area, lpm(flow), HYDRAULIC_OIL));
        // The valve's own inlet gallery and the stub of line into it hold oil. Without it that node is left with
        // nothing but the sectional valve and a counterbalance seated shut, so there is nowhere for a drop of oil
        // to go and no pressure a drop of oil can set: the solve has no step there to take and cycles (§1342).
        c.net.add(Volume::new(a, CubicMeters::new(0.05 * flow + 1e-5), HYDRAULIC_OIL));
        a = load;
    }
    let base = built(
        rig.world,
        &BodyDesc::fixed(cuboid(0.2, 0.1, 0.2), Material::STEEL, kn_physics::Pose::at(at + DVec3::Y * 0.05)),
    )?;
    if rng.chance(0.65) {
        // A cylinder that moves at 0.02 to 1 m/s, its load a share of what the relief can lift.
        let bore = (flow / rng.log_range(0.02, 1.0) / core::f64::consts::FRAC_PI_4).sqrt().clamp(0.01, 0.4);
        let lifts = line.relief * core::f64::consts::FRAC_PI_4 * bore * bore;
        let kg = (lifts * share / 9.81).clamp(2.0, 2e5);
        let side = kn_math::det::pow(kg / Material::STEEL.density.value(), 1.0 / 3.0);
        let centre = at + DVec3::Y * (0.5 * side + 0.15);
        let load = rig.part(cuboid(side, side, side), Material::STEEL, centre, DQuat::IDENTITY).ok_or("no load")?;
        bodies.push(load);
        let stroke = rng.range(0.05, 2.0);
        let limits = Some([Meters::new(0.0), Meters::new(stroke)]);
        let slider = rig
            .joint(JointKind::Slider { limits }, base, load, at + DVec3::Y * 0.15, DVec3::Y)
            .ok_or("no slider for the load")?;
        let rod = bore * rng.range(0.3, 0.8);
        let cylinder =
            c.net.add(Cylinder::new(a, b, Meters::new(bore), Meters::new(rod), Meters::new(stroke), HYDRAULIC_OIL));
        c.link(slider, cylinder);
        *made += &format!(", {kg:.0} kg on {:.0} mm by {stroke:.2} m", bore * 1e3);
    } else {
        // A motor that turns at 5 to 300 rad/s, on a wheel of its size, its galleries and lines holding oil: a node with no
        // oil at all has none to pull apart, and would hold any tension.
        let per = flow / rng.log_range(5.0, 300.0);
        let held = CubicMeters::new(core::f64::consts::TAU * per + rng.log_range(1e-5, 2e-3));
        for side in [a, b] {
            c.net.add(Volume::new(side, held, HYDRAULIC_OIL));
        }
        let motor =
            HydraulicMotor::new(a, b, CubicMetersPerRadian::new(per), 0.9, 0.05, Pascals::new(line.relief), 100.0);
        let motor = c.net.add(motor);
        let radius = rng.log_range(0.05, 0.6);
        let centre = at + DVec3::Y * (radius + 0.2);
        let wheel =
            rig.part(cylinder(radius, 0.3 * radius), Material::STEEL, centre, DQuat::IDENTITY).ok_or("no wheel")?;
        bodies.push(wheel);
        let hinge = rig
            .joint(JointKind::Hinge { limits: None }, base, wheel, centre, DVec3::X)
            .ok_or("no bearing for the wheel")?;
        c.link(hinge, motor);
        *made += &format!(", a motor of {:.0} cc on {radius:.2} m", per * 1e6 * core::f64::consts::TAU);
    }
    if holds {
        *made += " held";
    }
    if hosing {
        *made += " hosed";
    }
    Ok(valve)
}

impl Trial for Oil {
    fn step(&mut self, step: u32) -> Result<(), String> {
        if step.is_multiple_of(60) {
            self.speed = if self.rng.chance(0.15) { 0.0 } else { self.rng.range(20.0, 260.0) };
        }
        // The engine: it pulls its stall at a standstill and none at its speed. (Its joint's drive is the pumps'.)
        if let Some(&wheel) = self.bodies.first()
            && let Some((_, w)) = self.stage.world.velocity(wheel)
        {
            let share = (self.speed - w.x) / kn_math::det::max(self.speed, 20.0);
            // A pair of forces on its rim, 0.2 m out.
            let force = DVec3::Z * (self.stalls * share.clamp(-1.0, 1.0) / 0.4);
            for side in [1.0, -1.0] {
                self.stage.world.apply_force(wheel, force * side, DVec3::Y * (1.0 + 0.2 * side));
            }
        }
        if let Some(c) = self.stage.nets.first_mut() {
            for &v in &self.valves {
                if self.rng.chance(0.04)
                    && let Some(v) = c.net.get_mut(v)
                {
                    let part = self.rng.range(-1.0, 1.0);
                    v.command = self.rng.one(0.0, &[1.0, -1.0, part]);
                }
            }
            if let Some((_, hole, area)) = self.burst.filter(|b| b.0 == step)
                && let Some(hole) = c.net.get_mut(hole)
            {
                hole.set_area(area);
            }
        }
        self.stage.step();
        if std::env::var_os("KN_FZ_SAY").is_some() {
            let bars: Vec<f64> = self.nodes.iter().map(|&n| self.at(n) / BAR).collect();
            let rates: Vec<f64> = self
                .bodies
                .iter()
                .filter_map(|&b| self.stage.world.velocity(b))
                .map(|(v, w)| kn_math::det::max(v.length(), w.length()))
                .collect();
            println!("{step} {bars:.0?} bar, {rates:.2?} m/s or rad/s{}", if step == 0 { &self.made } else { "" });
        }
        self.check().map_err(|what| format!("{what}; {}", self.made))
    }

    fn hash(&self, h: &mut Hasher) {
        self.stage.hash_into(h);
    }
}

impl Oil {
    /// A node's gauge pressure, Pa.
    fn at(&self, n: Node) -> f64 {
        self.stage.nets.first().map_or(0.0, |c| c.net.potential(n))
    }

    fn check(&self) -> Result<(), String> {
        let (fails, unconverged) = self.stage.solve_faults();
        if fails + unconverged > 0 {
            let last = self.stage.nets.first().map(|c| c.last).unwrap_or_default();
            return Err(format!(
                "network solves failed {fails}, unconverged {unconverged} (the last after {} iterations, residual \
                 {:.3e})",
                last.iterations, last.residual
            ));
        }
        if self.stage.imbalance() > 1.0 {
            return Err(format!("imbalance {:.3e} tolerances", self.stage.imbalance()));
        }
        for (k, &n) in self.nodes.iter().enumerate() {
            let p = self.at(n);
            if !(LEAST..MOST).contains(&p) {
                return Err(format!("node {k} at {:.1} bar", p / BAR));
            }
        }
        bounded(&self.stage.world, &self.bodies, 0.0, 0.0)
    }
}
