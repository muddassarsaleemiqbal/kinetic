//! A mobile crane set up on its outriggers (`docs/catalogue/lifting.md` §1; `weather-precip.md` §7's crane limits): a carrier on four pads, a superstructure with its
//! counterweight on a slewing ring, a boom in two sections, a winch, and a rope over the boom's head to the load. Every part is a body of the world's and the pads only
//! lie on the ground, so what tips it is its weights and nothing else.
//!
//! Four levers slew, luff, telescope and hoist it. Its limiter ([`Limiter`]) works its load chart out from its own weights and steel, feels its load in the
//! moment that its luffing rams hold, and stops what makes things worse past the rated load. With its key turned the crane goes over. A switch at the head stops the hook before it is drawn into it.
//!
//! The sheave at its head is a wheel of its own that the rope turns, and bending over it costs the rope 2 % of its pull ([`SheaveLoss`]): the winch hoists with
//! that much more than the load and lowers with that much less.
//!
//! For scrap and plate it hangs a [`magnet`](MagnetReading) on its hook, which holds its load by its pull alone and drops it a second or so after its current goes.
//!
//! The wind pushes its load and its boom. A steel block hardly feels it; a wall panel of the same weight has five times less wind in its chart.
//!
//! The masses, speeds and torques are **estimates** of a 50 t class crane's on a single-line hook.

pub use kn_couple_machines::Ruled;
use kn_couple_machines::{Asks, Limiter, Rating, Stance};
use kn_couple_rigging::{SheaveLoss, choker, sheave::ROLLING};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    Anchor, BodyDesc, BodyId, Drum, ExternalKind, ExternalRowId, Grip, JointDesc, JointId, JointKind, JointMotion,
    Material, Pose, RopeDesc, RopeId, RowSide, Sense, Settings, Shape, Sheave, World,
};
use kn_terrain_world::GRAVITY;
use kn_units::{
    Kilograms, KilogramsPerCubicMeter, KilogramsPerMeter, Meters, MetersPerSecond, NewtonMeters, Newtons, Radians,
    Seconds,
};
use kn_wear::slew::{SlewRing, SlewSpec};

mod magnet;

pub use magnet::MagnetReading;

use magnet::{MASS, Magnet, PLATE, PLATES, SIZE};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// The carrier's size, m, and mass, kg, and its middle over the ground.
const CARRIER: (DVec3, f64, f64) = (DVec3::new(9.5, 0.8, 2.5), 26_000.0, 1.3);
/// Its pads: their reach ahead of and behind the slewing centre and to either side, their size, m, and mass, kg.
const PADS: [f64; 3] = [4.2, 3.6, 3.2];
const PAD: (DVec3, f64) = (DVec3::new(0.6, 0.9, 0.6), 250.0);
/// The superstructure and the counterweight: each its size, mass and place from the slewing centre on the ground.
const HOUSE: (DVec3, f64, DVec3) = (DVec3::new(4.0, 1.2, 2.2), 9_000.0, DVec3::new(-0.4, 2.4, 0.0));
const COUNTER: (DVec3, f64, DVec3) = (DVec3::new(0.9, 1.2, 2.4), 9_000.0, DVec3::new(-3.3, 2.4, 0.0));
/// The boom's foot pin, its base section and the one that slides out of it: size, m, and mass, kg.
const FOOT: DVec3 = DVec3::new(-1.0, 3.0, 0.0);
const BASE: (DVec3, f64) = (DVec3::new(11.0, 0.75, 0.55), 4_200.0);
const INNER: (DVec3, f64) = (DVec3::new(11.0, 0.6, 0.45), 2_700.0);
/// The head sheave's width, m, and mass, kg.
const WHEEL: (f64, f64) = (0.08, 100.0);
const OUT: f64 = 9.0;
/// The moment its root may carry: 5.7 × 10⁻³ m³ of box, 10 mm thick, at two thirds of S690's yield.
const ROOT: f64 = 2.6e6;
/// How high the boom stands as built, rad, and how high it may, and how low.
const RAISED: f64 = 1.0;
const LUFFS: [f64; 2] = [0.05, 1.4];
/// The drum's radius and width, m, and its place; the head's sheave and the rope's diameter, m.
const DRUM: (f64, f64) = (0.35, 0.9);
const WINCH: DVec3 = DVec3::new(-2.0, 3.6, 0.0);
const HEAD: f64 = 0.30;
const ROPE: f64 = 0.032;
/// What its hook may carry, kg, and the wind its chart allows, m/s.
const HOOK: f64 = 20_000.0;
const WIND: f64 = 9.8;
/// How far the load hangs under the head as built, m.
const HANGS: f64 = 7.0;
/// The pipe: its size, m, and its mass, kg.
const PIPE: (DVec3, f64) = (DVec3::new(6.0, 0.55, 0.55), 3_000.0);
/// Its choke: how far the sling goes round it, degrees, and how far off its middle the bad lift is laid, m.
const CHOKE: (f64, f64) = (270.0, 1.2);
/// How fast the sling creeps along a pipe it cannot hold, m/s (an estimate: a choke gives by inches, not at once).
const CREEPS: f64 = 0.25;
/// What the sling is rated at, t, before it is choked.
const SLING: f64 = 10.0;

/// The slewing, luffing, telescoping and hoisting drives: their speeds, rad/s and m/s, and their greatest torques and force.
const DRIVES: [(f64, f64); 4] = [(0.10, 2.5e5), (0.035, 4.0e6), (0.25, 9.0e5), (1.2, 1.2e5)];
/// How near the head the hook may come before a switch stops whatever brings it nearer, m.
const BLOCK: f64 = 1.5;
/// How fast a lever's speed comes on, 1/s of the whole.
const EASES: f64 = 0.8;
/// The air's density, kg/m³, and the boom's drag area for each metre, m².
const AIR: f64 = 1.2;
const BOOM_SAIL: f64 = 1.0;

/// What hangs on the hook.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Load {
    /// A 12 t block of steel.
    #[default]
    Block,
    /// An 8 t precast wall, 8 m by 3.5.
    Wall,
    /// A 1.35 t magnet, three steel plates on the ground under it.
    Magnet,
    /// A 3 t pipe, 6 m long, in a wire choker at its middle.
    Pipe,
    /// The same pipe choked 1.2 m off its middle, which is more than the wrap will hold.
    PipeOff,
}

impl Load {
    /// Its size, m, its mass, kg, and its drag area across its face, m².
    const fn make(self) -> (DVec3, f64, f64) {
        match self {
            Self::Block => (DVec3::new(1.15, 1.15, 1.15), 12_000.0, 1.6),
            Self::Wall => (DVec3::new(8.0, 3.5, 0.12), 8_000.0, 1.4 * 28.0),
            Self::Magnet => (SIZE, MASS, 0.4),
            Self::Pipe | Self::PipeOff => (PIPE.0, PIPE.1, 0.4 * PIPE.0.x),
        }
    }

    /// How far from its middle the choke is laid, m.
    const fn choked(self) -> f64 {
        match self {
            Self::PipeOff => CHOKE.1,
            _ => 0.0,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Block => "12 t of steel",
            Self::Wall => "an 8 t wall panel, 28 m²",
            Self::Magnet => "a 1.35 t magnet",
            Self::Pipe => "a 3 t pipe in a choker at its middle",
            Self::PipeOff => "a 3 t pipe choked 1.2 m off its middle",
        }
    }
}

/// The levers, each -1 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Levers {
    /// Slew to the left.
    pub slew: f64,
    /// Boom up.
    pub luff: f64,
    /// Boom out.
    pub telescope: f64,
    /// Hoist up.
    pub hoist: f64,
}

/// What the crane shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LifterReading {
    /// Time, s.
    pub time: f64,
    /// The boom's angle over level, degrees, its length and its head's reach from the slewing centre, m.
    pub boom: (f64, f64, f64),
    /// The load the limiter feels, what it may lift there, t, and what rules that.
    pub load: (f64, f64, Ruled),
    /// The share of the rated load.
    pub used: f64,
    /// Whether the limiter stops it, and whether its key is turned.
    pub limiter: (bool, bool),
    /// The wind, m/s, and what the load on the hook may be lifted in.
    pub wind: (f64, f64),
    /// How far the load hangs from under the head, m.
    pub swing: f64,
    /// What the rope pulls on its winch's side of the head and on its load's, kN.
    pub rope: (f64, f64),
    /// How many of its pads have left the ground, and how far it leans, degrees.
    pub stands: (usize, f64),
    /// A choked sling: how far from the load's middle it lies, m, whether it is creeping, and whether it has come
    /// off the end. Zero and false where nothing is choked.
    pub choke: (f64, bool, bool),
    /// What the sling may lift choked as it lies, t.
    pub choker: f64,
    /// Its slewing ring: the play a dial gauge reads at the rim, mm, the lash in its teeth, degrees, how many of
    /// its bolts have broken, and whether its maker would condemn it.
    pub ring: (f64, f64, u32, bool),
}

/// The crane.
pub struct Lifter {
    world: World,
    carrier: BodyId,
    pads: Vec<BodyId>,
    house: BodyId,
    counter: BodyId,
    sections: [BodyId; 2],
    load: BodyId,
    hung: Load,
    /// Where the choke lies from the load's middle, m, and whether it has come off the end.
    choke: (f64, bool),
    /// Its slewing ring, and how far through the ring's lash the pinion stands, rad.
    ring: SlewRing,
    through: f64,
    magnet: Option<Magnet>,
    rope: RopeId,
    sheave: SheaveLoss,
    /// The slewing, luffing, telescoping and hoisting drives.
    drives: [ExternalRowId; 4],
    rates: [f64; 4],
    luffs: JointId,
    slides: JointId,
    levers: Levers,
    limiter: Limiter,
    rating: Rating,
    wind: f64,
    time: f64,
}

fn part(world: &mut World, shape: Shape, mass: f64, at: DVec3, turn: DQuat) -> Option<BodyId> {
    let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
    world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, Pose::new(at, turn))).ok()
}

/// A joint between `(parent, child)` at world point `at`, its x along world `axis`.
fn joint(
    world: &mut World,
    (parent, child): (BodyId, BodyId),
    kind: JointKind,
    at: DVec3,
    axis: DVec3,
) -> Option<JointId> {
    let (p, c) = (world.pose(parent)?, world.pose(child)?);
    let frame = DQuat::from_rotation_arc(DVec3::X, axis);
    let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = p.inverse().transform_point(at);
    desc.frame_parent = p.rotation.inverse() * frame;
    desc.anchor_child = c.inverse().transform_point(at);
    desc.frame_child = c.rotation.inverse() * frame;
    world.add_joint(parent, child, &desc).ok()
}

/// The rope's metal, m².
fn steel() -> f64 {
    0.58 * core::f64::consts::FRAC_PI_4 * ROPE * ROPE
}

/// The rope from `drum` over the head's `wheel` down to `load`, fast `top` over its middle, tight with its `mass`.
fn reeve(
    world: &mut World,
    (drum, wheel, load): (BodyId, BodyId, BodyId),
    (top, aside): (f64, f64),
    mass: f64,
) -> Option<RopeId> {
    let wound = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(DRUM.0 + 0.5 * ROPE),
        width: Meters::new(DRUM.1),
        spooled: Meters::new(60.0),
        sense: Sense::Negative,
    };
    let sheave = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(HEAD + 0.5 * ROPE),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    };
    world
        .add_rope(&RopeDesc {
            start: (drum, Anchor::Drum(wound)),
            sheaves: vec![(wheel, sheave)],
            end: (load, DVec3::new(aside, top, 0.0)),
            diameter: Meters::new(ROPE),
            mass: KilogramsPerMeter::new(steel() * Material::STEEL.density.value()),
            stiffness: Newtons::new(steel() * 1.0e11),
            retardation: Seconds::new(0.01),
            tension: Newtons::new(mass * G),
        })
        .ok()
}

impl Lifter {
    /// The crane set up on level concrete with `hung` on its hook, off the ground. `None` if a part cannot be built.
    #[must_use]
    pub fn new(hung: Load) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let floor = Shape::cuboid(DVec3::new(80.0, 1.0, 80.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        let still = DQuat::IDENTITY;
        let hinge = JointKind::Hinge { limits: None };
        let carrier = part(&mut world, Shape::cuboid(CARRIER.0), CARRIER.1, DVec3::Y * CARRIER.2, still)?;
        let [ahead, behind, side] = PADS;
        let mut pads = Vec::with_capacity(4);
        for (x, z) in [(ahead, side), (ahead, -side), (-behind, side), (-behind, -side)] {
            let at = DVec3::new(x, 0.5 * PAD.0.y, z);
            let pad = part(&mut world, Shape::cuboid(PAD.0), PAD.1, at, still)?;
            joint(&mut world, (carrier, pad), JointKind::Fixed, at, DVec3::X)?;
            pads.push(pad);
        }
        let house = part(&mut world, Shape::cuboid(HOUSE.0), HOUSE.1, HOUSE.2, still)?;
        let counter = part(&mut world, Shape::cuboid(COUNTER.0), COUNTER.1, COUNTER.2, still)?;
        joint(&mut world, (house, counter), JointKind::Fixed, COUNTER.2, DVec3::X)?;
        let up = DQuat::from_rotation_z(RAISED);
        let along = up * DVec3::X;
        let base = part(&mut world, Shape::cuboid(BASE.0), BASE.1, FOOT + along * (0.5 * BASE.0.x), up)?;
        let inner_at = FOOT + along * (BASE.0.x - 0.5 * INNER.0.x + 0.5);
        let inner = part(&mut world, Shape::cuboid(INNER.0), INNER.1, inner_at, up)?;
        // The drum across the crane: a cylinder's own axis is x.
        let across = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let barrel = Shape::Cylinder { half_length: Meters::new(0.5 * DRUM.1), radius: Meters::new(DRUM.0) };
        let drum = part(&mut world, barrel, 600.0, WINCH, across)?;
        let head = inner_at + along * (0.5 * INNER.0.x);
        let rim = Shape::Cylinder { half_length: Meters::new(0.5 * WHEEL.0), radius: Meters::new(HEAD) };
        let wheel = part(&mut world, rim, WHEEL.1, head, across)?;
        let (size, mass, _) = hung.make();
        let hook = head + DVec3::new(HEAD + 0.5 * ROPE, -HANGS, 0.0);
        let load = part(&mut world, Shape::cuboid(size), mass, hook - DVec3::Y * (0.5 * size.y), still)?;
        let magnet = if hung == Load::Magnet {
            let plates = (0..PLATES).map(|n| {
                let at = DVec3::new(hook.x, (f64::from(n) + 0.5) * PLATE.y, 0.0);
                part(&mut world, Shape::cuboid(PLATE), 7_850.0 * PLATE.x * PLATE.y * PLATE.z, at, still)
            });
            Some(Magnet::new(plates.collect::<Option<_>>()?))
        } else {
            None
        };
        let own = [carrier, house, counter, base, inner, drum, wheel];
        for (n, a) in own.iter().enumerate() {
            for b in own.iter().skip(n + 1).chain(&pads) {
                world.ignore_contacts(*a, *b);
            }
        }
        world.ignore_contacts(inner, load);
        world.ignore_contacts(wheel, load);
        let slews = joint(&mut world, (carrier, house), hinge, DVec3::Y * 1.75, DVec3::Y)?;
        let luffs = joint(&mut world, (house, base), hinge, FOOT, DVec3::Z)?;
        let travel = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(OUT)]) };
        let slides = joint(&mut world, (base, inner), travel, inner_at, along)?;
        let winds = joint(&mut world, (house, drum), hinge, WINCH, DVec3::Z)?;
        let turns = joint(&mut world, (inner, wheel), hinge, head, DVec3::Z)?;
        let rope = reeve(&mut world, (drum, wheel, load), (0.5 * size.y, hung.choked()), mass)?;
        let sheave = SheaveLoss::new(rope, 0, turns, Meters::new(HEAD + 0.5 * ROPE), ROLLING);
        let mut drive = |joint: JointId, (_, cap): (f64, f64)| {
            let side = RowSide::Joint { joint, j: DVec3::X };
            world.add_external_row(&[side], ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).ok()
        };
        let [slew, luff, telescope, hoist] = DRIVES;
        let drives = [drive(slews, slew)?, drive(luffs, luff)?, drive(slides, telescope)?, drive(winds, hoist)?];
        let rating = Rating {
            pads: PADS.map(Meters::new),
            share: 0.85,
            root: NewtonMeters::new(ROOT),
            hook: Kilograms::new(HOOK),
            wind: MetersPerSecond::new(WIND),
        };
        Some(Self {
            world,
            carrier,
            pads,
            house,
            counter,
            sections: [base, inner],
            load,
            hung,
            choke: (hung.choked(), false),
            ring: SlewRing::new(SlewSpec::CRANE),
            through: 0.0,
            magnet,
            rope,
            sheave,
            drives,
            rates: [0.0; 4],
            luffs,
            slides,
            levers: Levers::default(),
            limiter: Limiter::default(),
            rating,
            wind: 0.0,
            time: 0.0,
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Puts the levers at `to`.
    pub const fn hold(&mut self, to: Levers) {
        self.levers = to;
    }

    /// Blows at `speed` m/s across the crane, along z.
    pub const fn blow(&mut self, speed: f64) {
        self.wind = speed;
    }

    /// Turns the limiter's key, or turns it back; and says whether it is out of action.
    pub const fn turn_key(&mut self) -> bool {
        self.limiter.overridden = !self.limiter.overridden;
        self.limiter.overridden
    }

    /// Switches the magnet on its hook on or off, and says whether it is on. Without one, it does nothing.
    pub fn switch(&mut self) -> bool {
        self.magnet.as_mut().is_some_and(Magnet::switch)
    }

    /// What the magnet on its hook shows, if one hangs there.
    #[must_use]
    pub fn magnet(&self) -> Option<MagnetReading> {
        self.magnet.as_ref().map(|m| m.reading(&self.world))
    }

    /// The world, to read.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// What hangs on its hook.
    #[must_use]
    pub const fn hung(&self) -> Load {
        self.hung
    }

    /// The boom's head in the world, and where the rope comes down off its sheave.
    fn head(&self) -> (DVec3, DVec3) {
        let Some(p) = self.world.pose(self.sections[1]) else { return (DVec3::ZERO, DVec3::ZERO) };
        let head = p.transform_point(DVec3::X * (0.5 * INNER.0.x));
        let out = p.rotation * DVec3::X;
        (head, head + DVec3::new(out.x, 0.0, out.z).normalize_or_zero() * (HEAD + 0.5 * ROPE))
    }

    /// The rope left between the head's sheave and the load, m.
    fn hangs(&self) -> f64 {
        self.world.rope_span_length(self.rope, 1).map_or(f64::INFINITY, Meters::value)
    }

    /// Reads its stance, as its limiter's angle and length sensors give it, and hands it to `ask`.
    fn stance<T>(&self, ask: impl FnOnce(&Stance) -> T) -> T {
        let at = |b: BodyId| self.world.pose(b).map_or(DVec3::ZERO, |p| p.position);
        let centre = self.world.pose(self.carrier).unwrap_or(Pose::IDENTITY);
        // Seen from the carrier: its own axes, heights left out.
        let level = |p: DVec3| {
            let q = centre.inverse().transform_point(p);
            DVec3::new(q.x, 0.0, q.z)
        };
        let foot = self.world.pose(self.house).map_or(DVec3::ZERO, |p| p.transform_point(FOOT - HOUSE.2));
        let [base, inner] = self.sections.map(at);
        let parts = [
            (Kilograms::new(CARRIER.1 + 4.0 * PAD.1), DVec3::ZERO),
            (Kilograms::new(HOUSE.1 + 600.0), level(at(self.house))),
            (Kilograms::new(COUNTER.1), level(at(self.counter))),
            (Kilograms::new(BASE.1), level(base)),
            (Kilograms::new(INNER.1), level(inner)),
            (Kilograms::new(WHEEL.1), level(self.head().0)),
        ];
        let arm = |p: DVec3| (level(p) - level(foot)).length();
        let boom = NewtonMeters::new(G * (BASE.1 * arm(base) + INNER.1 * arm(inner) + WHEEL.1 * arm(self.head().0)));
        let line = self
            .world
            .rope_span(self.rope, 0)
            .map_or(0.0, |(from, to)| (to - from).normalize_or_zero().cross(foot - from).length());
        ask(&Stance { parts: &parts, head: level(self.head().1), foot: level(foot), boom, line: Meters::new(line) })
    }

    fn motion(&self, joint: JointId) -> f64 {
        match self.world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => 0.0,
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let [_, luff, ..] = self.drives;
        let rams = NewtonMeters::new(self.world.external_row_force(luff).unwrap_or(0.0).max(0.0));
        let (rating, mut limiter) = (self.rating, self.limiter);
        self.stance(|s| limiter.feel(&rating, s, rams, Seconds::new(DT)));
        self.limiter = limiter;
        let Levers { slew, luff, telescope, hoist } = self.levers;
        let mut lets = limiter.lets(Asks { hoist, luff, telescope });
        if self.hangs() < BLOCK {
            (lets.hoist, lets.telescope) = (lets.hoist.min(0.0), lets.telescope.min(0.0));
        }
        let angle = RAISED + self.motion(self.luffs);
        let [low, high] = LUFFS;
        let luff =
            if (lets.luff > 0.0 && angle >= high) || (lets.luff < 0.0 && angle <= low) { 0.0 } else { lets.luff };
        let mut turns = 0.0;
        for (((n, (row, rate)), want), (speed, cap)) in self
            .drives
            .into_iter()
            .zip(&mut self.rates)
            .enumerate()
            .zip([slew, luff, lets.telescope, lets.hoist])
            .zip(DRIVES)
        {
            let to = want.clamp(-1.0, 1.0) * speed;
            *rate += (to - *rate).clamp(-EASES * speed * DT, EASES * speed * DT);
            // The slew pinion runs through the ring's lash before it turns the house.
            let drives = if n == 0 { through(&mut self.through, self.ring.slack().value(), *rate) } else { *rate };
            if n == 0 {
                turns = drives.abs() * DT;
            }
            self.world.set_external_row(row, ExternalKind::Bounded { cap, slope: 0.0, rate: drives });
        }
        self.wear(turns);
        let push = 0.5 * AIR * self.wind * self.wind.abs();
        let face = self.world.pose(self.load).map_or(1.0, |p| (p.rotation * DVec3::Z).z.abs());
        let [thin, thick] = [1.4, self.hung.make().2];
        for (body, sail) in [
            (self.load, thin + (thick - thin).max(0.0) * face),
            (self.sections[0], BOOM_SAIL * BASE.0.x),
            (self.sections[1], BOOM_SAIL * self.motion(self.slides)),
        ] {
            if let Some(p) = self.world.pose(body) {
                self.world.apply_force(body, DVec3::Z * push * sail, p.position);
            }
        }
        if let Some(magnet) = &mut self.magnet {
            magnet.pull(&mut self.world, self.load);
        }
        self.creep();
        self.sheave.step(&mut self.world);
        self.world.step();
        self.time += DT;
    }

    /// Wears the ring by the angle the house has just turned, under the moment its load makes.
    fn wear(&mut self, by: f64) {
        let felt = self.limiter.felt().value() * GRAVITY;
        let reach = self.reach();
        self.ring.turn(NewtonMeters::new(felt * reach), Radians::new(by));
    }

    /// How far its boom's head reaches from the slewing centre, m.
    fn reach(&self) -> f64 {
        self.stance(|s| s.head.length())
    }

    /// Its slewing ring, to read.
    #[must_use]
    pub const fn ring(&self) -> &SlewRing {
        &self.ring
    }

    /// Wears its ring as `turns` turns near its rated moment would, for a used crane.
    pub fn wear_ring(&mut self, turns: f64) {
        self.ring.worn(turns, NewtonMeters::new(0.8 * SlewSpec::CRANE.rated.value()));
    }

    /// Where the choke lies, whether it is creeping and whether it has come off the end.
    fn choking(&self) -> (f64, bool, bool) {
        if !matches!(self.hung, Load::Pipe | Load::PipeOff) {
            return (0.0, false, false);
        }
        let (size, mass, _) = self.hung.make();
        let gives = choker::slides(
            choker::Sling::Wire,
            Radians::new(CHOKE.0.to_radians()),
            Newtons::new(mass * G),
            (Meters::new(self.choke.0), Meters::new(0.5 * size.x)),
        );
        (self.choke.0, gives && !self.choke.1, self.choke.1)
    }

    /// What the sling may lift as it is choked, t: the riggers' table for the choke's own angle.
    fn choker_rating(&self) -> f64 {
        if matches!(self.hung, Load::Pipe | Load::PipeOff) {
            SLING * choker::rating(choker::Sling::Wire, Radians::new(CHOKE.0.to_radians()))
        } else {
            SLING
        }
    }

    /// A choked sling that cannot hold its load creeps along it, and comes off its end.
    fn creep(&mut self) {
        if !matches!(self.hung, Load::Pipe | Load::PipeOff) || self.choke.1 {
            return;
        }
        let (size, mass, _) = self.hung.make();
        let half = 0.5 * size.x;
        let weight = Newtons::new(mass * G);
        let wrap = Radians::new(CHOKE.0.to_radians());
        let off = Meters::new(self.choke.0);
        // It only creeps while it hangs clear of the ground and the rope has it.
        let hangs = self.hangs() > 0.1;
        if hangs && choker::slides(choker::Sling::Wire, wrap, weight, (off, Meters::new(half))) {
            self.choke.0 += CREEPS * DT;
            if self.choke.0 >= half {
                self.choke = (half, true);
                self.world.part_rope(self.rope);
            }
        }
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// Its rope, which no body shows, as boxes from the drum to the head and down to the load: each its size, m, and its place.
    #[must_use]
    pub fn ropes(&self) -> Vec<(DVec3, Pose)> {
        (0..2)
            .filter_map(|n| self.world.rope_span(self.rope, n))
            .map(|(a, b)| {
                let along = b - a;
                let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::X));
                (DVec3::new(along.length(), 1.5 * ROPE, 1.5 * ROPE), Pose::new(0.5 * (a + b), turn))
            })
            .collect()
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// What it shows now.
    #[must_use]
    pub fn reading(&self) -> LifterReading {
        let (rated, ruled) = self.stance(|s| self.rating.rated(s));
        let (head, drops) = self.head();
        let reach = self.stance(|s| s.head.length());
        let (size, mass, sail) = self.hung.make();
        let hangs = self.world.pose(self.load).map_or(drops, |p| p.transform_point(DVec3::Y * (0.5 * size.y)));
        let foot =
            self.world.pose(self.sections[0]).map_or(DVec3::ZERO, |p| p.transform_point(DVec3::X * (-0.5 * BASE.0.x)));
        let along = head - foot;
        let lifted = |b: &&BodyId| {
            self.world.pose(**b).is_some_and(|p| {
                let corner = p.rotation.inverse() * DVec3::NEG_Y;
                p.position.y - 0.5 * PAD.0.y * corner.y.abs() > 0.02
            })
        };
        let up = self.world.pose(self.carrier).map_or(DVec3::Y, |p| p.rotation * DVec3::Y);
        // The span from the drum ends on the sheave, the one to the load starts there.
        let at_sheave = |n: usize| {
            self.world
                .rope_end_tensions(self.rope, n)
                .map_or(0.0, |[from, to]| 1e-3 * (if n == 0 { to } else { from }).value())
        };
        LifterReading {
            time: self.time,
            boom: (
                libm::asin((along.y / along.length().max(1e-9)).clamp(-1.0, 1.0)).to_degrees(),
                along.length(),
                reach,
            ),
            load: (1e-3 * self.limiter.felt().value(), 1e-3 * rated.value(), ruled),
            used: self.limiter.used(),
            limiter: (self.limiter.stops(), self.limiter.overridden),
            wind: (self.wind, self.rating.allows(Kilograms::new(mass), sail).value()),
            swing: libm::hypot(hangs.x - drops.x, hangs.z - drops.z),
            rope: (at_sheave(0), at_sheave(1)),
            stands: (self.pads.iter().filter(lifted).count(), libm::acos(up.y.clamp(-1.0, 1.0)).to_degrees()),
            choke: self.choking(),
            choker: self.choker_rating(),
            ring: {
                let r = self.ring.reading();
                (r.play, r.slack, r.broken, r.condemned)
            },
        }
    }
}

#[cfg(test)]
mod tests;

/// A pinion running through a ring's lash: `at` is how far through it stands, rad, and the rate it passes on is
/// nothing until the lash is taken up the way it is going.
fn through(at: &mut f64, lash: f64, rate: f64) -> f64 {
    let half = 0.5 * lash.max(0.0);
    *at = (*at + rate * DT).clamp(-half, half);
    if (rate > 0.0 && *at >= half) || (rate < 0.0 && *at <= -half) { rate } else { 0.0 }
}
