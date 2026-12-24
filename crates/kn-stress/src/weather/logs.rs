//! The logs at the edge of the weather lab's wood (`world-buildings-vegetation.md` §2.4): three lie over trestles and are cut up with
//! chain saws. The first is cut from above only: it sags, closes on the bar and stops the chain, until a cut from below frees it. The second is cut a third in
//! from above and finished from below, as a sawyer does it. The third hangs over its trestle, opens as it is cut from above and drops
//! its end. Nobody is drawn at the saws yet.

use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use kn_couple_tree::{Log, Sawing};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_tree::{Saw, Side, Species, Stem};
use kn_units::Meters;

/// Where the logs lie across the ground, where each begins along it, and each one's trestles from there, m.
const ACROSS: f64 = 41.0;
const FROM: [f64; 3] = [84.0, 95.0, 106.0];
const TRESTLES: [[f64; 2]; 3] = [[0.4, 7.6], [0.4, 7.6], [0.4, 5.0]];
/// The stem they are of, breast width and height, m, where on it each begins and ends, and where it is cut.
const STEM: [f64; 2] = [0.42, 30.0];
const ENDS: [f64; 2] = [1.0, 9.0];
const CUTS: [f64; 3] = [5.0, 5.0, 6.3];
/// How high a trestle's fork is, m, how its boards measure, and how far each stands off its middle.
const HIGH: f64 = 0.8;
const BOARD: DVec3 = DVec3::new(0.1, 1.2, 0.08);
const APART: f64 = 0.35;
/// When the saws start, and how long one sticks before somebody cuts from below, s.
pub(super) const STARTS: f64 = 3.0;
const WAITS: f64 = 8.0;
/// The share of the grip that stops the chain from which a bar is stuck.
pub(super) const STUCK: f64 = 0.95;
/// A saw as it is drawn: how far its chain's two runs stand apart, its bar's height and thickness between them, thinner than it is so that its sides keep clear of the kerf's, its cutters' size and spacing, m, and its engine's
/// size.
const BAR: f64 = 0.09;
const PLATE: [f64; 2] = [0.074, 0.002];
/// Wider than the kerf, since a thing this small is drawn widened from afar and the bar in its midst is too: a third of the difference between them is left then, which has to tell them apart.
const TOOTH: DVec3 = DVec3::new(0.018, 0.012, 0.016);
const PITCH: f64 = 0.06;
/// How far a cutter leans back on its chain, rad: its face is never in one plane with the bar's end as it goes by it.
const RAKE: f64 = 0.06;
/// More parts of a kind than one log has.
pub(super) const MANY: usize = 100;
const ENGINE: DVec3 = DVec3::new(0.42, 0.24, 0.2);

/// What a part of the logs' place is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    /// A length of a log.
    Log,
    /// The wood that still holds a cut's two sides together.
    Holds,
    /// A trestle's board.
    Trestle,
    /// A saw's engine.
    Engine,
    /// Its bar.
    Bar,
    /// A cutter on its chain.
    Cutter,
    /// The notch in a tree that is felled ([`Fells`](super::fells::Fells)), and a wedge behind it.
    Notch,
    /// A wedge.
    Wedge,
}

/// A part as it is seen: what it is, its number among those of its kind, which stays its own, its shape, how far that is stretched along its own axes, and where it stands.
#[derive(Clone, Copy, Debug)]
pub struct Bit {
    /// What it is.
    pub kind: Kind,
    /// Its number.
    pub number: usize,
    /// Its shape.
    pub shape: Shape,
    /// How far that is stretched.
    pub size: DVec3,
    /// Where it stands.
    pub pose: Pose,
}

/// One log and its saw.
#[derive(Clone, Debug)]
struct Cut {
    sawing: Sawing,
    /// The side it is cut from now.
    side: Side,
    /// How long its bar has been stuck, s.
    stuck: f64,
    /// Whether the bar was ever stuck.
    sat: bool,
    /// How far its chain has run, m.
    ran: f64,
    /// When it parted, s.
    parted: Option<f64>,
}

/// The logs.
#[derive(Clone, Debug)]
pub struct Logs {
    cuts: Vec<Cut>,
    boards: Vec<Pose>,
}

impl Logs {
    /// The logs on their trestles; none where a part cannot be built.
    pub(crate) fn new(world: &mut World) -> Option<Self> {
        let mut boards = Vec::new();
        for (from, pair) in FROM.into_iter().zip(TRESTLES) {
            for (at, side) in pair.into_iter().flat_map(|at| [(at, -1.0), (at, 1.0)]) {
                let place = DVec3::new(from + at, HIGH, ACROSS + side * APART);
                let pose = Pose::new(place, DQuat::from_rotation_x(side * FRAC_PI_4));
                world.add_body(&BodyDesc::fixed(Shape::cuboid(BOARD), Material::WOOD, pose)).ok()?;
                boards.push(pose);
            }
        }
        let stem = Stem::new(Species::Spruce, Meters::new(STEM[0]), Meters::new(STEM[1]));
        let mut cuts = Vec::new();
        for (from, up) in FROM.into_iter().zip(CUTS) {
            // Its axis lies a little over where the boards hold it.
            let axes = Pose::new(DVec3::new(from - ENDS[0], HIGH + 0.4, ACROSS), DQuat::from_rotation_z(-FRAC_PI_2));
            let log = Log::lay(world, stem, ENDS.map(Meters::new), axes)?;
            let sawing = Sawing::new(world, log, Meters::new(up), &Saw::FORESTER)?;
            cuts.push(Cut { sawing, side: Side::Over, stuck: 0.0, sat: false, ran: 0.0, parted: None });
        }
        Some(Self { cuts, boards })
    }

    /// After a step of the world, `clock` s from the start.
    pub(crate) fn after(&mut self, world: &mut World, clock: f64) {
        let (saw, dt) = (Saw::FORESTER, world.settings().step.value());
        let stalls = saw.stalls().value();
        for (n, cut) in self.cuts.iter_mut().enumerate().filter(|(_, c)| c.parted.is_none()) {
            let kerf = &cut.sawing.kerf;
            let done = n == 1 && kerf.over >= kerf.thick / 3.0;
            if done || cut.stuck > WAITS {
                cut.side = Side::Under;
            }
            let side = (clock >= STARTS).then_some(cut.side);
            if cut.sawing.after(world, &saw, side) {
                cut.parted = Some(clock);
            }
            let gripped = cut.sawing.met.grip.value() / stalls;
            if side.is_some() {
                cut.ran += saw.speed.value() * (1.0 - gripped).clamp(0.0, 1.0) * dt;
            }
            if gripped > STUCK {
                cut.stuck += dt;
                cut.sat = true;
            }
        }
    }

    /// How each gets on, in words.
    #[must_use]
    pub fn told(&self) -> Vec<String> {
        let told = |(n, cut): (usize, &Cut)| {
            let kerf = &cut.sawing.kerf;
            let (moment, met) = (cut.sawing.moment().value() / 1e3, &cut.sawing.met);
            let bends = if moment >= 0.0 { "sags" } else { "hangs" };
            let left = kerf.left().value() * 100.0;
            let now = match (cut.parted, cut.side) {
                (Some(t), _) if cut.sat => format!("held its saw's bar, freed from below, parted after {t:.0} s"),
                (Some(t), _) => format!("parted after {t:.0} s"),
                (None, Side::Over) if cut.stuck > 0.0 => {
                    format!(
                        "has closed on the bar with {:.0} N and stopped the chain, {left:.0} cm of wood left",
                        met.grip.value()
                    )
                }
                (None, Side::Over) => format!("cut from above, {left:.0} cm of wood left"),
                (None, Side::Under) => format!("cut from below, {left:.0} cm of wood left"),
            };
            format!("log {} {bends} with {:.1} kN m: {now}", n + 1, moment.abs())
        };
        self.cuts.iter().enumerate().map(told).collect()
    }

    /// What is seen of them.
    #[must_use]
    pub fn seen(&self, world: &World) -> Vec<Bit> {
        let whole = |kind, number, shape, pose| Bit { kind, number, shape, size: DVec3::ONE, pose };
        let boards = self.boards.iter().enumerate();
        let mut out: Vec<_> = boards.map(|(n, &p)| whole(Kind::Trestle, n, Shape::cuboid(BOARD), p)).collect();
        for (n, cut) in self.cuts.iter().enumerate() {
            let logs = cut.sawing.sides.iter().flat_map(|log| log.seen(world)).enumerate();
            out.extend(logs.map(|(k, (_, shape, pose))| whole(Kind::Log, n * MANY + k, shape, pose)));
            cut.saw(world, n * MANY, &mut out);
        }
        out
    }
}

impl Cut {
    /// Its saw and the wood it has left, numbered from `first`. What of the bar and its chain is in the log is hidden by it and left out.
    fn saw(&self, world: &World, first: usize, out: &mut Vec<Bit>) {
        let (kerf, saw) = (&self.sawing.kerf, Saw::FORESTER);
        let [low, _] = &self.sawing.sides;
        let (Some(at), Some(way)) = (low.point(world, self.sawing.up), low.way(world)) else { return };
        // Along the log, up across it, and level across it: the plane of the cut.
        let level = way.cross(DVec3::Y).normalize_or(DVec3::Z);
        let up = level.cross(way);
        let turn = DQuat::from_rotation_arc(DVec3::X, way);
        let half = 0.5 * kerf.thick.value();
        let left = kerf.left().value();
        if self.parted.is_none() {
            let [bottom, top] = [kerf.under.value() - half, half - kerf.over.value()];
            let widest = bottom.abs().max(top.abs()).min(0.97 * half);
            let wide = 2.0 * libm::sqrt(half * half - widest * widest);
            let size = DVec3::new(saw.kerf.value() + 0.004, left.max(0.002) * 0.98, wide);
            let pose = Pose::new(at + up * (0.5 * (bottom + top)), turn);
            out.push(Bit { kind: Kind::Holds, number: first, shape: Shape::cuboid(DVec3::ONE), size, pose });
        }
        // The bar's edge is at the bottom of its cut; done with, the saw is held clear beside the log.
        let (edge, over) = match self.side {
            Side::Over => (half - kerf.over.value(), 1.0),
            Side::Under => (kerf.under.value() - half, -1.0),
        };
        let held = Held { at, axes: [way, up, level], half, edge, over, clear: self.parted.is_some(), ran: self.ran };
        held.draws(first, out);
    }
}

/// A saw as it is held in a cut.
pub(super) struct Held {
    /// The middle of the wood at the cut.
    pub at: DVec3,
    /// Along the wood, out of the cut and level across it.
    pub axes: [DVec3; 3],
    /// The wood's half thickness, and how far from its middle towards its skin the bar's edge is, m.
    pub half: f64,
    /// That edge.
    pub edge: f64,
    /// Which way out of the cut lies along the second axis: 1 or −1.
    pub over: f64,
    /// Whether it is done and held clear.
    pub clear: bool,
    /// How far its chain has run, m.
    pub ran: f64,
}

impl Held {
    /// Its parts, numbered from `first`. What of the bar and its chain is in the wood is hidden by it and left out.
    pub(super) fn draws(&self, first: usize, out: &mut Vec<Bit>) {
        let &Self { at, axes: [_, up, level], half, edge, over, clear, ran } = self;
        let aside = if clear { 0.8 } else { 0.0 };
        let long = Saw::FORESTER.reach.value();
        // From here on its own frame: `x` along the bar to its nose, `y` up, `z` along the log.
        let frame = DQuat::from_mat3(&kn_math::DMat3::from_cols(-level, up, -level.cross(up)));
        // How far its middle lies out of the wood's, along the bar.
        let axis = aside + 0.5 * long - half - 0.05;
        let middle = at + up * (edge + over * 0.5 * BAR) + level * axis;
        let place = |p: DVec3, about: f64| Pose::new(middle + frame * p, frame * DQuat::from_rotation_z(about));
        // How far either side of its middle the log hides it, along the bar.
        let [near, far] = [edge, edge + over * BAR];
        let deep = if near * far <= 0.0 { 0.0 } else { near.abs().min(far.abs()) };
        let hides = if clear { 0.0 } else { libm::sqrt((half * half - deep * deep).max(0.0)) };
        let reach = 0.5 * (long - BAR + PLATE[0]);
        let ends =
            if hides > 0.0 { [[-reach, axis - hides], [axis + hides, reach]] } else { [[-reach, reach], [0.0, 0.0]] };
        for (n, [from, to]) in ends.into_iter().enumerate().filter(|(_, [from, to])| to - from > 0.002) {
            let shape = Shape::cuboid(DVec3::new(1.0, PLATE[0], PLATE[1]));
            let size = DVec3::new(to - from, 1.0, 1.0);
            let pose = place(DVec3::X * (0.5 * (from + to)), 0.0);
            out.push(Bit { kind: Kind::Bar, number: first + n, shape, size, pose });
        }
        let engine = place(DVec3::new(-0.5 * (long + ENGINE.x) - 0.01, 0.02, 0.0), 0.0);
        let shape = Shape::cuboid(ENGINE);
        out.push(Bit { kind: Kind::Engine, number: first, shape, size: DVec3::ONE, pose: engine });
        // Its cutters go round the bar's straights and its two round ends.
        let radius = 0.5 * BAR;
        let straight = long - BAR;
        let round = 2.0 * straight + PI * BAR;
        let places = (0..200_u32).map(|n| f64::from(n) * PITCH).take_while(|&s| s + PITCH <= round);
        for (n, s) in places.enumerate() {
            let (p, about) = loop_at(libm::fmod(ran + s, round), straight, radius);
            if (p[0] - axis).abs() < hides + PITCH {
                continue;
            }
            let pose = place(DVec3::new(p[0], p[1], 0.0), about + RAKE);
            out.push(Bit {
                kind: Kind::Cutter,
                number: first + n,
                shape: Shape::cuboid(TOOTH),
                size: DVec3::ONE,
                pose,
            });
        }
    }
}

/// Where `s` along a chain round a bar is, m from the bar's middle, and which way it runs there, rad: out along the top, round the nose, back below.
fn loop_at(s: f64, straight: f64, radius: f64) -> ([f64; 2], f64) {
    let (half, turn) = (0.5 * straight, PI * radius);
    if s < straight {
        ([s - half, radius], 0.0)
    } else if s < straight + turn {
        let a = (s - straight) / radius;
        ([half + radius * libm::sin(a), radius * libm::cos(a)], -a)
    } else if s < 2.0 * straight + turn {
        ([half - (s - straight - turn), -radius], PI)
    } else {
        let a = (s - 2.0 * straight - turn) / radius;
        ([-half - radius * libm::sin(a), -radius * libm::cos(a)], PI - a)
    }
}

#[cfg(test)]
mod tests {
    use kn_physics::Settings;

    use super::*;

    /// The first log stops its saw and is freed from below, the second parts without stopping it, and the third drops its end.
    #[test]
    fn each_log_is_cut_as_it_lies() {
        let mut world = World::new(Settings::default());
        let slab = Shape::cuboid(DVec3::new(400.0, 1.0, 400.0));
        world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).unwrap();
        let mut logs = Logs::new(&mut world).unwrap();
        for n in 0..240 * 40_u32 {
            world.step();
            logs.after(&mut world, f64::from(n) / 240.0);
            if n % 960 == 0 {
                println!("{:.0} s: {:?}", f64::from(n) / 240.0, logs.told());
            }
        }
        println!("{:?}", logs.told());
        let [first, second, third] = [0, 1, 2].map(|n: usize| (logs.cuts[n].parted.unwrap(), logs.cuts[n].sat));
        assert!(first.1 && !second.1 && !third.1 && first.0 > second.0 + 5.0 && third.0 < 15.0);
        assert!(logs.seen(&world).iter().all(|b| b.pose.position.is_finite() && b.pose.position.y > -0.2));
    }
}
