//! The damage lab's air hose, bench 7, that comes apart (`docs/decisions.md` §1031): 7 m of 19 mm hose from a site compressor to a paving breaker, and the claw coupling between the hose and the tool.
//!
//! - **The claws** hold by a quarter turn and the rub of their gaskets, which the pressure presses together. A hose that was laid with turns in it twists them back, and the breaker, each time it strikes, lets them give
//!   way by a little. A pin through them stops that.
//! - **Apart**, the hose's open end lets out all that the hose passes, at the speed of sound, and what leaves pushes it back along itself ([`Escape`]). A hose cannot hold such a push out: it whips
//!   ([`FlexHose`]) until the compressor's valve is shut.
//! - **What stops it**: an air fuse at the compressor, which more flow than a tool takes sweeps shut; and a steel sling across the coupling, which keeps the end with the breaker.

use core::f64::consts::PI;

use kn_couple_machines::{FlexHose, FlexHoseSpec};
use kn_math::{DVec3, det};
use kn_net::fluid::{AIR, ATMOSPHERE, AirFuse, Escape, Pipe, Receiver, Supply, Valve, Walls};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{
    Anchor, BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, RopeDesc, RopeId, Settings, Shape, World,
};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, CubicMetersPerSecondPascal, Kelvin, KilogramsPerCubicMeter, KilogramsPerMeter,
    KilogramsPerSecond, Meters, Newtons, Pascals, Seconds,
};

const DT: f64 = 1.0 / 480.0;
/// The compressor's separator, m³, its delivery, m³/s of free air, and the pressures it stops and starts delivering at, bar.
const SEPARATOR: f64 = 0.060;
const DELIVERY: f64 = 10.0 / 60.0;
const LOADS: (f64, f64) = (7.0, 6.6);
/// The hose: its bore and length, m, and its pieces.
const HOSE: (f64, f64, u32) = (0.019, 7.0, 28);
/// Its outlet on the compressor, m.
const OUTLET: DVec3 = DVec3::new(0.0, 0.55, 0.0);
/// What the breaker takes, m³/s of free air at 6 bar, how often it strikes, 1/s, and its mass, kg.
const TAKES: f64 = 1.6 / 60.0;
const STRIKES: f64 = 21.0;
const BREAKER: f64 = 30.0;
/// The claws: their gaskets' radius, m, their rub, and what their own squeeze presses them with, N.
const CLAWS: (f64, f64, f64) = (0.016, 0.5, 120.0);
/// What the hose twists with, N·m² (**estimate**: a rubber tube's is some four fifths of what it bends with), and how far a blow lets the claws go, rad for each N·m of twist (**estimate**).
const TWISTS: f64 = 1.2;
const GIVES: f64 = 2.0e-3;
/// Their quarter turn, rad.
const QUARTER: f64 = 0.5 * PI;
/// What the fuse passes, kg/s: 4 m³/min of free air.
const FUSE: f64 = 4.0 / 60.0 * 1.2;
/// The sling: its length, m, its cable's thickness, m, its stiffness, N, and what it breaks at, N.
const SLING: (f64, f64, f64, f64) = (0.55, 0.0032, 4.5e5, 8_000.0);
/// The cans about its end: their size, m, and mass, kg.
const CANS: (f64, f64, f64) = (0.14, 0.40, 5.0);

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WhipReading {
    /// Time, s.
    pub time: f64,
    /// The gauge pressures at the compressor and at the hose's end, bar.
    pub bar: [f64; 2],
    /// What the hose passes, m³/min of free air.
    pub passes: f64,
    /// How far its claws have turned back, rad, what twists them and what holds them, N·m.
    pub claws: (f64, f64, f64),
    /// Whether the coupling has come apart.
    pub apart: bool,
    /// What its mouth pushes back with, N, how fast the air leaves it, m/s, and how fast the claw goes, m/s.
    pub mouth: (f64, f64, f64),
    /// The fastest that the claw has gone, m/s, and what it carried then, J.
    pub fastest: (f64, f64),
    /// Whether the fuse has shut, what the sling holds, N, and whether that has parted.
    pub fuse: bool,
    /// See `fuse`.
    pub sling: (f64, bool),
    /// How many cans lie.
    pub down: usize,
    /// The steps whose network did not settle.
    pub unsettled: u32,
}

/// The compressor, its hose and the breaker.
pub struct Whip {
    world: World,
    net: Network<f64>,
    /// The compressor's node, the hose's start and its end.
    nodes: [Node; 3],
    supply: Handle<Supply>,
    /// Before the hose, at the tool and at the open mouth.
    valves: [Handle<Valve>; 3],
    hose: FlexHose,
    breaker: BodyId,
    coupling: JointId,
    cable: Option<RopeId>,
    cans: Vec<BodyId>,
    poppet: AirFuse,
    delivers: bool,
    /// Whether the compressor's valve is open, and whether the breaker's trigger is held.
    pub open: bool,
    /// See `open`.
    pub trigger: bool,
    /// Whether a pin is through the claws, and how many turns the hose was laid with.
    pub pinned: bool,
    /// See `pinned`.
    pub rolled: f64,
    /// Whether an air fuse is on the compressor's outlet.
    pub fused: bool,
    reading: WhipReading,
}

impl Whip {
    /// The hose laid and coupled, the breaker down, with `slung` its sling on. `None` if the world will not take it.
    #[must_use]
    pub fn new(slung: bool) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let slab = Shape::cuboid(DVec3::new(30.0, 1.0, 30.0));
        world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        let house = Shape::cuboid(DVec3::new(2.0, 1.1, 1.2));
        let house =
            world.add_body(&BodyDesc::fixed(house, Material::STEEL, Pose::at(DVec3::new(-1.05, 0.65, 0.0)))).ok()?;
        let (_, long, count) = HOSE;
        let ends = 0.06;
        let falls = OUTLET.y - ends;
        let way = DVec3::new(det::sqrt(long * long - falls * falls), -falls, 0.0) / long;
        let hose = FlexHose::lay(&mut world, &FlexHoseSpec::air(), (house, OUTLET, way), (Meters::new(long), count))?;
        // It lies down before it is coupled.
        (0..1440).for_each(|_| world.step());
        let (end, tip) = hose.end()?;
        let (at, ahead, _) = hose.mouth(&world)?;
        let size = DVec3::new(0.62, 0.11, 0.11);
        let iron =
            Material { density: KilogramsPerCubicMeter::new(BREAKER / (size.x * size.y * size.z)), ..Material::STEEL };
        let level = DVec3::new(ahead.x, 0.0, ahead.z).normalize_or(DVec3::X);
        let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, level);
        let place = Pose::new(DVec3::new(at.x, 0.5 * size.y + 0.002, at.z) + level * (0.5 * size.x + 0.02), turn);
        let breaker = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), iron, place)).ok()?;
        let pose = world.pose(end)?;
        let desc =
            JointDesc::new(JointKind::Ball, tip, place.inverse().transform_point(pose.transform_point(tip)), DVec3::X);
        let coupling = world.add_joint(end, breaker, &desc).ok()?;
        let cable = if slung { Some(sling(&mut world, end, breaker, size)?) } else { None };
        let mut cans = Vec::new();
        for k in 0..7u32 {
            let round = PI * (f64::from(k) / 3.0 - 1.0);
            let (s, c) = det::sin_cos(round);
            cans.push(can(&mut world, at + DVec3::new(1.6 * c - 0.6, 0.0, 2.2 * s))?);
        }
        let (net, nodes, supply, valves) = plumbing();
        Some(Self {
            world,
            net,
            nodes,
            supply,
            valves,
            hose,
            breaker,
            coupling,
            cable,
            cans,
            poppet: AirFuse::new(KilogramsPerSecond::new(FUSE)),
            delivers: true,
            open: true,
            trigger: false,
            pinned: false,
            rolled: 0.0,
            fused: false,
            reading: WhipReading::default(),
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> WhipReading {
        self.reading
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its hose, the breaker and the cans, to draw.
    #[must_use]
    pub const fn hose(&self) -> &FlexHose {
        &self.hose
    }

    /// See [`Self::hose`].
    #[must_use]
    pub const fn breaker(&self) -> BodyId {
        self.breaker
    }

    /// Whether it has its sling, and where that lies.
    #[must_use]
    pub fn sling(&self) -> Option<Vec<DVec3>> {
        let mut out = Vec::new();
        self.world.rope_path(self.cable?, &mut out);
        Some(out)
    }

    /// Knocks the claws round, whatever holds them but a pin.
    pub fn knock(&mut self) {
        if !self.pinned {
            self.reading.claws.0 = QUARTER;
        }
    }

    fn bar(&self, node: usize) -> f64 {
        self.nodes.get(node).map_or(0.0, |n| self.net.potential(*n)) * 1e-5
    }

    /// One 480 Hz step.
    pub fn step(&mut self) {
        let start = self.valves[0];
        let passed = self.net.get(start).map_or(0.0, |v| v.flow().value());
        let bar = [0, 1, 2].map(|k| self.bar(k));
        self.set_valves(passed, bar);
        self.reading.unsettled += u32::from(self.net.step(Seconds::new(DT)).is_err());
        self.turn_claws(bar[2]);
        let mouth = self.valves[2];
        let out = KilogramsPerSecond::new(self.net.get(mouth).map_or(0.0, |v| v.flow().value()));
        let gone = Escape::of(out, Meters::new(HOSE.0), AIR, Kelvin::STANDARD_AMBIENT);
        self.hose.recoil(&mut self.world, gone.push);
        self.world.step();
        self.read(passed, bar, gone);
    }

    fn set_valves(&mut self, passed: f64, bar: [f64; 3]) {
        let [ahead, start, _] = bar.map(|b| Pascals::new(1e5 * b));
        let fuse = self.poppet.opening(KilogramsPerSecond::new(passed), (ahead, start), Seconds::new(DT));
        let tap = if self.open { 1.0 } else { 0.0 } * if self.fused { fuse } else { 1.0 };
        let tool = if self.trigger && !self.reading.apart { 1.0 } else { 0.0 };
        let mouth = if self.reading.apart { 1.0 } else { 0.0 };
        for (valve, opening) in self.valves.into_iter().zip([tap, tool, mouth]) {
            if let Some(v) = self.net.get_mut(valve) {
                v.set_opening(opening);
            }
        }
        let (stops, starts) = LOADS;
        self.delivers = if self.delivers { bar[0] < stops } else { bar[0] < starts };
        let gives = if self.delivers { DELIVERY } else { 0.0 };
        let node = self.nodes[0];
        if let Some(s) = self.net.get_mut(self.supply) {
            *s = Supply::free_air(node, CubicMetersPerSecond::new(gives), AIR, (ATMOSPHERE, Kelvin::STANDARD_AMBIENT));
        }
    }

    /// The hose's twist against the gaskets' rub, and what the breaker's blows let go of it.
    fn turn_claws(&mut self, bar: f64) {
        if self.reading.apart {
            return;
        }
        let (radius, rub, squeeze) = CLAWS;
        let back = self.reading.claws.0;
        let twist = TWISTS / HOSE.1 * (2.0 * PI * self.rolled - back).max(0.0);
        let holds = rub * radius * (squeeze + 1e5 * bar.max(0.0) * PI * radius * radius);
        let mut turns = 0.0;
        if !self.pinned {
            if twist > holds {
                turns = 6.0 * DT;
            } else if self.trigger && bar > 2.0 {
                turns = GIVES * twist * STRIKES * DT;
            }
        }
        self.reading.claws = (back + turns, twist, holds);
        if back + turns >= QUARTER {
            self.reading.apart = self.world.break_joint_now(self.coupling);
        }
    }

    fn read(&mut self, passed: f64, bar: [f64; 3], gone: Escape) {
        let speed = self.hose.mouth(&self.world).map_or(0.0, |m| m.2.length());
        let holds = self.cable.and_then(|c| self.world.rope_tension(c, 0)).map_or(0.0, Newtons::value);
        let (_, _, _, breaks) = SLING;
        let parted = self.reading.sling.1 || holds > breaks && self.cable.is_some_and(|c| self.world.part_rope(c));
        let lies = |b: &&BodyId| self.world.pose(**b).is_some_and(|p| (p.rotation * DVec3::X).y.abs() < 0.7);
        let down = self.cans.iter().filter(lies).count();
        let r = &mut self.reading;
        r.time += DT;
        r.bar = [bar[0], bar[2]];
        r.passes = 60.0 * passed / 1.2;
        r.mouth = (gone.push.value(), gone.speed.value(), speed);
        if r.apart && speed > r.fastest.0 {
            r.fastest = (speed, 0.5 * FlexHoseSpec::air().end.value() * speed * speed);
        }
        r.fuse = self.fused && self.poppet.shut();
        r.sling = (holds, parted);
        r.down = down;
    }

    /// One 60 fps frame of eight steps.
    pub fn frame(&mut self) {
        (0..8).for_each(|_| self.step());
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

/// The cable from the hose behind its claw to the breaker, slack.
fn sling(world: &mut World, end: BodyId, breaker: BodyId, size: DVec3) -> Option<RopeId> {
    let (long, thick, stiff, _) = SLING;
    let (from, to) = (DVec3::new(-0.08, 0.02, 0.0), DVec3::new(-0.5 * size.x + 0.2, 0.5 * size.y, 0.0));
    let rope = world
        .add_rope(&RopeDesc {
            start: (end, Anchor::Point(from)),
            sheaves: Vec::new(),
            end: (breaker, to),
            diameter: Meters::new(thick),
            mass: KilogramsPerMeter::new(0.04),
            stiffness: Newtons::new(stiff),
            retardation: Seconds::new(0.002),
            tension: Newtons::ZERO,
        })
        .ok()?;
    let laid = world.rope_length(rope)?.value();
    world.sink_rope(rope, Meters::new(laid - long));
    Some(rope)
}

/// A can of paint on the slab at `at`.
fn can(world: &mut World, at: DVec3) -> Option<BodyId> {
    let (radius, tall, mass) = CANS;
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * tall), radius: Meters::new(radius) };
    let up = kn_math::DQuat::from_rotation_z(0.5 * PI);
    let tin = Material { density: KilogramsPerCubicMeter::new(mass / shape.volume().value()), ..Material::STEEL };
    let pose = Pose::new(DVec3::new(at.x, 0.5 * tall, at.z), up);
    world.add_body(&BodyDesc::dynamic(shape, tin, pose)).ok()
}

/// Its air: the separator, the tap, the hose, and at its end the tool and the mouth.
fn plumbing() -> (Network<f64>, [Node; 3], Handle<Supply>, [Handle<Valve>; 3]) {
    let warm = Kelvin::STANDARD_AMBIENT;
    let mut net = Network::<f64>::default();
    let nodes = [0; 3].map(|_| net.node(Domain::Pneumatic));
    let [tank, start, end] = nodes;
    let full = Pascals::from_bar(LOADS.0);
    let hold = |n: Node, v: f64| Receiver::new(n, CubicMeters::new(v), AIR, Walls::Isothermal, warm).charged(full);
    net.add(hold(tank, SEPARATOR));
    let (bore, long, _) = HOSE;
    // The hose's own air, half at each end.
    let half = PI * bore * bore / 8.0 * long;
    net.add(hold(start, half));
    net.add(hold(end, half));
    let supply = net.add(Supply::new(tank, KilogramsPerSecond::ZERO));
    let (passes, critical) = Escape::mouth(Meters::new(bore), AIR);
    let tap = net.add(Valve::new(tank, start, passes * 2.0, 0.35));
    net.add(Pipe::new(start, end, (Meters::new(bore), Meters::new(long)), AIR, warm));
    let tool = CubicMetersPerSecondPascal::new(TAKES / (7e5 * 0.9));
    let tool = net.add(Valve::new(end, Node::REFERENCE, tool, 0.35));
    let mouth = net.add(Valve::new(end, Node::REFERENCE, passes, critical));
    (net, nodes, supply, [tap, tool, mouth])
}

#[cfg(test)]
mod tests;
