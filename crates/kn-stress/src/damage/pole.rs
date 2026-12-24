//! Bench 7's power pole (`docs/decisions.md` §1034): a truck off the road into a wood pole that carries three live wires of 11 kV, and somebody who walks up to see.
//!
//! - **The pole** is a member at its ground line ([`Member`]), 230 mm of pine; the wires on it are ropes to its neighbours, 55 m off either way. Broken off, it hangs from its own wires, and they hold it or part.
//! - **A wire that parts** falls from where it broke. What comes from the substation's side lies on the ground live, and is an earth electrode ([`Fallen`]).
//! - **The substation** has a relay for earth faults and one for each phase's current, and closes again after each trip, twice, because most faults on such lines are a branch that has blown off. On wet ground it trips in a second, and puts the wire back on
//!   five seconds later. On dry sand or a road it sees nothing, and the wire lies there live for good.
//! - **Whoever walks towards it** has a part of the ground's voltage between their feet: less, the shorter their steps.

use core::f64::consts::{FRAC_PI_2, TAU};

use kn_math::{Complex, DQuat, DVec3};
use kn_net::ac::{Contactor, Fallen, Leak, Line, Load, Source};
use kn_net::protection::{Dependence, Relay};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{
    Anchor, BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, RopeDesc, RopeId, Settings, Shape, World,
};
use kn_structure::{Member, Section};
use kn_units::{
    Amps, Henries, KilogramsPerCubicMeter, KilogramsPerMeter, Meters, Newtons, Ohms, Pascals, Seconds, Siemens, Volts,
    Watts,
};

const DT: f64 = 1.0 / 240.0;
/// The truck: its body's size, m, its mass, kg, and the drag of its locked wheels, a share of its weight.
const TRUCK: (DVec3, f64, f64) = (DVec3::new(6.5, 1.6, 2.4), 9_000.0, 0.5);
/// Its front, from the bumper up to the cab's roof: how high over its body's middle, m, how stiff there, N/m, and what it folds at, N (a truck's frame horns, and the thin sheet over them; **estimates**).
const FRONT: [(f64, f64, f64); 3] = [(-0.45, 1.2e6, 450e3), (1.0, 0.3e6, 80e3), (2.05, 0.3e6, 80e3)];
/// How far off the pole it starts, m.
const FROM: f64 = 6.0;
/// The pole: how high it holds its arm, m, how wide it is at the ground and on the average, m, and what a cubic metre of wet pine weighs, kg.
const POLE: (f64, f64, f64, f64) = (8.5, 0.23, 0.195, 650.0);
/// The arm: its length, m, and mass, kg; and the wires' places on it, m.
const ARM: (f64, f64) = (2.2, 45.0);
const PINS: [f64; 3] = [-1.0, 0.0, 1.0];
/// How far off its neighbours are, m, the wires' tension as they hang, N, their stiffness, N, their mass, kg/m, their radius, m, and what they part at new, N (50 mm² of aluminium on steel).
const SPAN: f64 = 55.0;
const WIRE: (f64, f64, f64, f64, f64) = (3_500.0, 4.2e6, 0.21, 4.8e-3, 17_500.0);
/// A phase's voltage, the substation's own inductance and what its star point is earthed through, Ω.
const PHASE: f64 = 6_351.0;
const FEEDS: f64 = 3e-3;
const EARTHED: f64 = 6.35;
/// The line to the pole, Ω and H (5 km), and what it feeds beyond, W a phase.
const LINE: (f64, f64) = (2.7, 5.6e-3);
const LOAD: f64 = 250e3;
/// The earth-fault relay and the one that watches each phase: what they start at, A, and their dial; how long the breaker rests before it closes again, s, and how often it does.
const RELAYS: ([f64; 2], f64) = ([20.0, 200.0], 0.1);
const RESTS: [f64; 2] = [5.0, 15.0];
/// The current through two legs that throws a person's muscles into cramp, A: they fall.
const CRAMPS: f64 = 0.010;

/// The ground it stands on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Footing {
    /// Loam after rain.
    #[default]
    Wet,
    /// Dry sand.
    Dry,
    /// Asphalt.
    Road,
}

impl Footing {
    /// Its resistivity, Ω·m (**estimates** within what IEEE Std 80-2013's table 7 gives: 100, 1,000 and more, and for dry asphalt millions).
    #[must_use]
    pub const fn resistivity(self) -> f64 {
        match self {
            Self::Wet => 100.0,
            Self::Dry => 5_000.0,
            Self::Road => 2e6,
        }
    }
}

/// How it is set up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wreckers {
    /// The truck's speed, km/h.
    pub speed: f64,
    /// The share of their strength that rust and wind have left the wires.
    pub sound: f64,
    /// The ground.
    pub ground: Footing,
}

impl Default for Wreckers {
    fn default() -> Self {
        Self { speed: 60.0, sound: 0.35, ground: Footing::Wet }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PoleReading {
    /// Time, s.
    pub time: f64,
    /// The truck's speed, km/h.
    pub speed: f64,
    /// Whether the pole has broken off, how high its arm still is, m, and how hard its wires pull, the hardest, N.
    pub broken: bool,
    /// See `broken`.
    pub arm: f64,
    /// See `broken`.
    pub pulls: f64,
    /// The wires that have parted, on the substation's side and beyond.
    pub parted: [usize; 2],
    /// The metres of wire on the ground, and the current into it, A.
    pub lies: f64,
    /// See `lies`.
    pub leaks: f64,
    /// Whether the line is live, how often it has tripped, and whether it stays off.
    pub live: bool,
    /// See `live`.
    pub trips: u32,
    /// See `live`.
    pub locked: bool,
    /// How far from the wire the person is, m, the voltage between their feet, V, the current through their legs, A, and whether that has thrown them down.
    pub walker: (f64, f64, f64, bool),
}

/// The line's network.
struct Wires {
    net: Network<Complex>,
    source: Handle<Source>,
    breaker: Handle<Contactor>,
    beyond: Handle<Contactor>,
    faults: [Handle<Leak>; 3],
}

/// The scene.
pub struct PoleCrash {
    world: World,
    set: Wreckers,
    truck: BodyId,
    pole: BodyId,
    foot: JointId,
    /// Each wire's two spans: from the substation's side, and on.
    spans: [[Option<RopeId>; 2]; 3],
    wires: Wires,
    /// The earth's and the phases'.
    relays: [Relay; 2],
    /// How far its front has folded at each height, m.
    folded: [f64; 3],
    /// Whether its driver has braked.
    brakes: bool,
    /// How long the breaker has been open, s.
    open: f64,
    /// How far from the wire the person stands, m, and how long their steps are, m.
    away: f64,
    /// Whether they shuffle, their feet together.
    pub shuffles: bool,
    fell: bool,
    reading: PoleReading,
}

impl PoleCrash {
    /// The truck on its way to it. `None` if the world or the network will not take it.
    #[must_use]
    pub fn new(set: Wreckers) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let slab = Shape::cuboid(DVec3::new(120.0, 1.0, 140.0));
        world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        let (size, mass, _) = TRUCK;
        let slides = Material {
            density: KilogramsPerCubicMeter::new(mass / (size.x * size.y * size.z)),
            friction: 0.0,
            ..Material::STEEL
        };
        let place = Pose::at(DVec3::new(-FROM - 0.5 * size.x, 0.5 * size.y + 0.45, 0.2));
        let truck = BodyDesc::dynamic(Shape::cuboid(size), slides, place);
        let truck = world.add_body(&BodyDesc { velocity: DVec3::X * (set.speed / 3.6), ..truck }).ok()?;
        let (pole, foot) = plant(&mut world)?;
        // Its front folds, which its box does not: that push is its own.
        world.ignore_contacts(truck, pole);
        let mut spans = [[None; 2]; 3];
        for (wire, x) in spans.iter_mut().zip(PINS) {
            for (span, side) in wire.iter_mut().zip([-1.0, 1.0]) {
                *span = Some(string(&mut world, pole, (x, side))?);
            }
        }
        let (starts, dial) = RELAYS;
        Some(Self {
            world,
            set,
            truck,
            pole,
            foot,
            spans,
            wires: wire(),
            relays: starts.map(|at| Relay::new(Dependence::Standard, Amps::new(at), dial, None, None)),
            folded: [0.0; 3],
            brakes: false,
            open: 0.0,
            away: 25.0,
            shuffles: false,
            fell: false,
            reading: PoleReading { live: true, arm: POLE.0, ..PoleReading::default() },
        })
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> PoleReading {
        self.reading
    }

    /// How it was set up.
    #[must_use]
    pub const fn set(&self) -> Wreckers {
        self.set
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The person goes `by` metres nearer.
    pub fn walk(&mut self, by: f64) {
        if !self.fell {
            self.away = (self.away - by).clamp(0.5, 40.0);
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.brake();
        self.crush();
        self.world.step();
        self.reading.time += DT;
        self.part();
        self.feed();
        self.read();
    }

    /// The truck's locked wheels carry it and slow it.
    fn brake(&mut self) {
        let (size, mass, drags) = TRUCK;
        let (Some(pose), Some((v, spin))) = (self.world.pose(self.truck), self.world.velocity(self.truck)) else {
            return;
        };
        let weight = mass * 9.806_65;
        for (x, z) in [(-0.4, -0.45), (-0.4, 0.45), (0.4, -0.45), (0.4, 0.45)] {
            let at = pose.transform_point(DVec3::new(x * size.x, -0.5 * size.y, z * size.z));
            // A corner's springs and dampers hold the body 0.45 m up.
            let down = 0.45 - at.y;
            let sinks = -(v + spin.cross(at - pose.position)).y;
            let holds = (0.25 * weight * (1.0 + down / 0.06) + 20_000.0 * sinks).max(0.0);
            self.world.apply_force(self.truck, DVec3::Y * holds, at);
        }
        // Before the pole its driver has not seen it.
        self.brakes |= pose.position.x + 0.5 * size.x > -0.2;
        if self.brakes {
            // Up to what its wheels grip, and nothing once it stands.
            let flat = DVec3::new(v.x, 0.0, v.z) * (-20.0 * mass);
            self.world.apply_force(self.truck, flat.clamp_length_max(drags * weight), pose.position);
        }
    }

    /// The truck's front against the pole, at the bumper and up its cab: a spring as far as it holds, and then it folds. The bumper kicks a broken pole's foot away, and the cab then carries the rest along.
    fn crush(&mut self) {
        let (size, ..) = TRUCK;
        let (Some(truck), Some(pole)) = (self.world.pose(self.truck), self.world.pose(self.pole)) else { return };
        let (ahead, across) = (truck.rotation * DVec3::X, truck.rotation * DVec3::Z);
        let up = pole.rotation * DVec3::X;
        if up.y.abs() < 0.05 {
            return;
        }
        for ((high, stiff, folds), folded) in FRONT.into_iter().zip(&mut self.folded) {
            let front = truck.transform_point(DVec3::new(0.5 * size.x, high, 0.0));
            // Where the pole passes this height.
            let along = (front.y - pole.position.y) / up.y;
            let at = pole.position + up * along;
            let into = (front - at).dot(ahead) + 0.5 * POLE.2 - *folded;
            let beside = (at - front).dot(across).abs() > 0.5 * size.z;
            if along.abs() > 0.5 * POLE.0 || into <= 0.0 || into > 1.0 || beside {
                continue;
            }
            *folded += (into - folds / stiff).max(0.0);
            let speeds = |b: BodyId, p: &Pose| {
                self.world.velocity(b).map_or(DVec3::ZERO, |(v, spin)| v + spin.cross(at - p.position))
            };
            let closes = (speeds(self.truck, &truck) - speeds(self.pole, &pole)).dot(ahead);
            let push = (stiff * into.min(folds / stiff) + 8e3 * closes).max(0.0);
            self.world.apply_force(self.pole, ahead * push, at);
            self.world.apply_force(self.truck, ahead * -push, at);
        }
    }

    /// The wires that pull past what they hold.
    fn part(&mut self) {
        let breaks = WIRE.4 * self.set.sound;
        self.reading.pulls = 0.0;
        for wire in &mut self.spans {
            for (span, parted) in wire.iter_mut().zip(&mut self.reading.parted) {
                let Some(rope) = *span else { continue };
                let pulls = self.world.rope_tension(rope, 0).map_or(0.0, Newtons::value);
                self.reading.pulls = self.reading.pulls.max(pulls);
                if pulls > breaks && self.world.part_rope(rope) {
                    *span = None;
                    *parted += 1;
                }
            }
        }
    }

    /// Where the arm holds wire `k`.
    fn pin(&self, k: usize) -> DVec3 {
        let at = DVec3::new(POLE.0 * 0.5, 0.0, PINS.get(k).copied().unwrap_or(0.0));
        self.world.pose(self.pole).map_or(DVec3::ZERO, |p| p.transform_point(at))
    }

    /// How much of wire `k`'s live side lies on the ground, m.
    fn grounded(&self, k: usize) -> f64 {
        let near = self.spans.get(k).is_some_and(|w| w[0].is_some());
        if !near {
            // It hangs down from the pole before, and the rest lies out.
            SPAN - POLE.0
        } else if self.pin(k).y < 0.5 {
            // Its pole lies on the ground with it.
            0.25 * SPAN
        } else {
            0.0
        }
    }

    /// The substation, the wires on the ground and the relay.
    fn feed(&mut self) {
        let dt = Seconds::new(DT);
        let soil = self.set.ground.resistivity();
        let mut longest = Fallen { length: Meters::ZERO, radius: Meters::new(WIRE.3), soil };
        let lies = [0, 1, 2].map(|k| self.grounded(k));
        for ((leak, length), phase) in self.wires.faults.into_iter().zip(lies).zip(0..3) {
            let on = Fallen { length: Meters::new(length), ..longest };
            if length > longest.length.value() {
                longest = on;
            }
            if let Some(leak) = self.wires.net.get_mut(leak) {
                leak.set(Siemens::new(if length > 0.0 { 1.0 / on.resistance().value() } else { 0.0 }));
            }
            // Beyond a wire that has parted nothing is fed.
            let whole = self.spans.get(phase).is_some_and(|w| w.iter().all(Option::is_some));
            if let Some(k) = self.wires.net.get_mut(self.wires.beyond) {
                k.set_pole(phase, whole);
            }
        }
        let _ = self.wires.net.step(dt);
        let net = &self.wires.net;
        let into = self.wires.faults.map(|f| net.get(f).map_or(0.0, |l| l.current().value()));
        // Three wires down alike have their currents cancel in the earth, and the phases' relay sees those.
        let sees = net.get(self.wires.source).map_or([0.0; 2], |s| {
            let [a, b, c] = s.current_phasors();
            [(a + b + c).abs(), a.abs().max(b.abs()).max(c.abs())]
        });
        let r = &mut self.reading;
        (r.lies, r.leaks) = (lies.iter().sum(), into.iter().fold(0.0, |m: f64, i| m.max(*i)));
        if r.live {
            let trips =
                self.relays.iter_mut().zip(sees).fold(false, |t, (k, i)| k.step(Amps::new(i), Amps::ZERO, dt) | t);
            if trips {
                (r.live, r.trips, self.open) = (false, r.trips + 1, 0.0);
                self.relays.iter_mut().for_each(Relay::reset);
            }
        } else {
            self.open += DT;
            let rest = usize::try_from(r.trips).ok().and_then(|n| n.checked_sub(1)).and_then(|n| RESTS.get(n));
            match rest {
                Some(rest) if self.open > *rest => r.live = true,
                Some(_) => {}
                None => r.locked = true,
            }
        }
        if let Some(k) = self.wires.net.get_mut(self.wires.breaker) {
            if r.live { k.close() } else { k.open() }
        }
        let pace = if self.shuffles { 0.1 } else { 0.8 };
        let (volts, amps) = if longest.length.value() > 0.0 {
            longest.step(Amps::new(r.leaks), (Meters::new(self.away), Meters::new(pace)))
        } else {
            (Volts::new(0.0), Amps::new(0.0))
        };
        self.fell |= amps.value() > CRAMPS;
        r.walker = (self.away, volts.value(), amps.value(), self.fell);
    }

    fn read(&mut self) {
        let arm = self.pin(1).y;
        let speed = self.world.velocity(self.truck).map_or(0.0, |(v, _)| v.length());
        let r = &mut self.reading;
        (r.speed, r.arm, r.broken) = (3.6 * speed, arm, self.world.is_broken(self.foot));
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// The truck's locked wheels, a metre's tyres a little out of its sides: where each stands, its axle along its own z, and its radius and width, m.
    #[must_use]
    pub fn wheels(&self) -> Vec<(Pose, [f64; 2])> {
        let Some(pose) = self.world.pose(self.truck) else { return Vec::new() };
        let (size, ..) = TRUCK;
        let (radius, wide) = (0.45, 0.3);
        let at = |x: f64, side: f64| DVec3::new(x * size.x, -0.5 * size.y, side * (0.5 * (size.z - wide) + 0.03));
        [-0.32, 0.36]
            .into_iter()
            .flat_map(|x| [-1.0, 1.0].map(|side| at(x, side)))
            .map(|p| (Pose::new(pose.transform_point(p), pose.rotation), [radius, wide]))
            .collect()
    }

    /// What its world does not show, as boxes: the neighbours, the wires, the truck's cab, and the person.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        let mut line = |from: DVec3, to: DVec3, thick: f64| {
            let along = to - from;
            let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::X));
            out.push((DVec3::new(along.length(), thick, thick), Pose::new(0.5 * (from + to), turn)));
        };
        let (high, ..) = POLE;
        for (side, which) in [(-1.0, 0), (1.0, 1)] {
            let foot = DVec3::Z * (side * SPAN);
            line(foot, foot + DVec3::Y * (high + 0.4), 0.2);
            let arm = 0.5 * ARM.0;
            line(foot + DVec3::new(-arm, high, 0.0), foot + DVec3::new(arm, high, 0.0), 0.1);
            for (k, x) in PINS.into_iter().enumerate() {
                let far = foot + DVec3::new(x, high, 0.0);
                if self.spans.get(k).and_then(|w| w.get(which)).is_some_and(Option::is_some) {
                    let near = self.pin(k);
                    // Its sag, `w L² / 8 H`, in six straight pieces.
                    let pulls = self.reading.pulls.max(WIRE.0);
                    let sag = WIRE.2 * 9.806_65 * SPAN * SPAN / (8.0 * pulls);
                    let at = |n: u32| {
                        let s = f64::from(n) / 6.0;
                        far.lerp(near, s) - DVec3::Y * (4.0 * sag * s * (1.0 - s))
                    };
                    (0..6).for_each(|n| line(at(n), at(n + 1), 0.02));
                } else {
                    let down = DVec3::new(far.x, 0.02, far.z - side * 1.5);
                    line(far, down, 0.02);
                    line(down, DVec3::new(far.x + 0.4 * x, 0.02, far.z - side * (SPAN - high)), 0.02);
                }
            }
        }
        // The person stands beside the wire that lies, or walks along the line's edge.
        let at = DVec3::new(1.0 + self.away, 0.0, -0.5 * SPAN);
        let (size, up) =
            if self.fell { (DVec3::new(1.75, 0.25, 0.45), 0.13) } else { (DVec3::new(0.3, 1.75, 0.45), 0.875) };
        out.push((size, Pose::at(at + DVec3::Y * up)));
        if let Some(pose) = self.world.pose(self.truck) {
            let (size, ..) = TRUCK;
            let mut put = |of: DVec3, at: DVec3| out.push((of, Pose::new(pose.transform_point(at), pose.rotation)));
            put(DVec3::new(1.9, 1.3, size.z), DVec3::new(0.5 * size.x - 1.0, 0.5 * size.y + 0.65, 0.0));
        }
        out
    }
}

/// The pole in the ground, and the member at its ground line.
fn plant(world: &mut World) -> Option<(BodyId, JointId)> {
    let (high, wide, mean, wet) = POLE;
    let up = DQuat::from_rotation_z(FRAC_PI_2);
    let stub = Shape::Cylinder { half_length: Meters::new(0.5), radius: Meters::new(0.5 * wide) };
    let stub = world.add_body(&BodyDesc::fixed(stub, Material::WOOD, Pose::new(DVec3::Y * -0.52, up))).ok()?;
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * high), radius: Meters::new(0.5 * mean) };
    let (long, heavy) = ARM;
    let pine = Material { density: KilogramsPerCubicMeter::new(wet), ..Material::WOOD };
    let pole = world.add_body(&BodyDesc::dynamic(shape, pine, Pose::new(DVec3::Y * (0.5 * high), up))).ok()?;
    let beam = DVec3::new(long, 0.12, 0.10);
    let oak = Material { density: KilogramsPerCubicMeter::new(heavy / (beam.x * beam.y * beam.z)), ..Material::WOOD };
    let top = DVec3::Y * (high + 0.10);
    let arm = world.add_body(&BodyDesc::dynamic(Shape::cuboid(beam), oak, Pose::at(top))).ok()?;
    let hold = JointDesc {
        frame_parent: DQuat::IDENTITY,
        frame_child: up,
        ..JointDesc::new(JointKind::Fixed, DVec3::X * (0.5 * high), DVec3::Y * -0.10, DVec3::X)
    };
    world.add_joint(pole, arm, &hold).ok()?;
    // Green pine bears 55 MPa (USDA RUS Bulletin 1724E-150's 8,000 psi), and snaps without giving way first.
    let strong = Pascals::new(55.2e6);
    let material = Material { yield_strength: strong, ultimate_strength: strong, ..Material::WOOD };
    let section = Section::Round { diameter: Meters::new(wide) };
    let foot = JointDesc::new(JointKind::Fixed, DVec3::X * 0.52, DVec3::X * (-0.5 * high), DVec3::X);
    let foot = world.add_joint(stub, pole, &foot.with_member(Member { section, material })).ok()?;
    Some((pole, foot))
}

/// A wire at `x` on the arm to the neighbour on `side`.
fn string(world: &mut World, pole: BodyId, (x, side): (f64, f64)) -> Option<RopeId> {
    let (tension, stiff, mass, radius, _) = WIRE;
    let far = Pose::at(DVec3::new(x, POLE.0, side * SPAN));
    // It is inside the arm that the neighbour is drawn with, 0.1 m thick.
    let post = world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.08)), Material::WOOD, far)).ok()?;
    world
        .add_rope(&RopeDesc {
            start: (post, Anchor::Point(DVec3::ZERO)),
            sheaves: Vec::new(),
            // The pole's own axis is its x; the arm's length lies along its -y.
            end: (pole, DVec3::new(0.5 * POLE.0, -x, 0.0)),
            diameter: Meters::new(2.0 * radius),
            mass: KilogramsPerMeter::new(mass),
            stiffness: Newtons::new(stiff),
            retardation: Seconds::new(0.004),
            tension: Newtons::new(tension),
        })
        .ok()
}

/// The substation, the line and what it feeds.
fn wire() -> Wires {
    let mut net = Network::<Complex>::default();
    let three = |net: &mut Network<Complex>| [(); 3].map(|()| net.node(Domain::Electric));
    let (bars, out, here, on) = (three(&mut net), three(&mut net), three(&mut net), three(&mut net));
    let point = net.node(Domain::Electric);
    let six = |a: [Node; 3], b: [Node; 3]| [a[0], a[1], a[2], b[0], b[1], b[2]];
    let star = |a: [Node; 3], n: Node| [a[0], a[1], a[2], n];
    let source = Source::balanced(star(bars, point), Volts::new(PHASE), 0.0, Ohms::new(0.05), Henries::new(FEEDS));
    let source = net.add(source);
    let mut neutral = Leak::new(point, Node::REFERENCE);
    neutral.set(Siemens::new(1.0 / EARTHED));
    net.add(neutral);
    let mut shut = |a: [Node; 3], b: [Node; 3]| {
        let mut k = Contactor::new(six(a, b));
        k.close();
        net.add(k)
    };
    let (breaker, beyond) = (shut(bars, out), shut(here, on));
    net.add(Line::new(&out, &here, Ohms::new(LINE.0), Henries::new(LINE.1)));
    let volts = Volts::new(PHASE);
    net.add(Load::star(star(on, Node::REFERENCE), [Watts::new(LOAD); 3], 0.95, volts, 50.0 * TAU));
    let faults = here.map(|n| net.add(Leak::new(n, Node::REFERENCE)));
    Wires { net, source, breaker, beyond, faults }
}

#[cfg(test)]
mod tests;
