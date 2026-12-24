//! The run: the machine, its ground, what its operator does and what its tracks show.

use core::f64::consts::{FRAC_PI_2, TAU};

use kn_couple_traction::{End, Guides, Held};
use kn_math::DVec3;
use kn_physics::{BodyId, Pose, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{GRAVITY, MACRO_CELLS_PER_TILE, MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_track::running::Seal;
use kn_track::steer::pivot_moment;
use kn_units::{CubicMeters, Meters, NewtonMeters, Newtons, Seconds};

use super::gear::{self, guides};
use super::look;
use crate::seen::Moving;
use crate::terrain::dozer::HULL as DOZER_HULL;
use crate::traction::crawler::{Spec, Undercarriage, body, box_inertia, set_down};
use crate::traction::{dozer, excavator};

/// How long it stands once set down before it moves, s, and how long it takes to come to its speed.
const STAND: f64 = 1.5;
const EASE: f64 = 1.5;
/// Its travel, m/s, and its turning rates in a turn under way and on the spot, rad/s: a careful operator's on a slope.
const TRAVEL: f64 = 0.6;
const TURNS: [f64; 2] = [0.15, 0.25];
/// How fast the operator turns back onto the heading they mean, 1/s.
const HOLD: f64 = 1.0;
/// The error past which they turn back no faster, rad: a machine that one track no longer drives gets no nearer it.
const ASTRAY: f64 = 0.5;
/// The side slope: TR-05's 25°.
const SLOPE: f64 = 25.0;
/// The mud's moisture byte, saturation 0.88: T2's. A shade wetter, at 225, the 40 t dozer lies too heavily on its belly to pull itself along.
const MUD: u8 = 224;
/// The mud under the belted tractor, a loam field's at a saturation of 0.67, wet enough to smear: it rubs at Wong's 38° still, where wet
/// clay has so little hold that the belts never ask their drums for what mud lets those pass.
const SMEARING: u8 = 170;
/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The grease let out while the valve is open, m³/s: 100 cm³ a second empties an adjuster in some four seconds.
const LEAK: f64 = 100e-6;
/// The stations past this share of the run from its middle are its ends': the last of either track, whose shoes have
/// sheared furthest sideways.
const END: f64 = 0.4;
/// The share of a belt's cords that a sharp rock cuts through.
const CUT: f64 = 0.25;
/// The averaging of what is read, s.
const SMOOTH: f64 = 0.25;

/// The machine on the bench.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Machine {
    /// C2's 20 t excavator's undercarriage, its upper works and arm the weight on it.
    #[default]
    Excavator,
    /// C2's 40 t bulldozer, its blade up.
    Dozer,
    /// A 16 t farm tractor on rubber belts, which its drums drive by friction alone.
    Tractor,
}

/// The ground it works.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lie {
    /// Firm loam, level.
    #[default]
    Loam,
    /// Ground wet to mud, level: heavy clay, and under the farm tractor a loam field.
    Mud,
    /// Firm clay on a 25° slope, which it drives along: a loam's grip, 0.55 of the load once its shoes slide, holds
    /// the 0.47 that the slope asks only while they pull at nothing else, and a machine that drives on it slides down.
    Slope,
}

/// What its operator does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Move {
    /// Straight on.
    #[default]
    Straight,
    /// A steady turn under way, on a slope from along it to down it.
    Turn,
    /// Round on the spot, one track forward and one back, on a slope a quarter turn to face down it.
    Pivot,
}

/// A track of the machine.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Side {
    /// Its thrust on the machine, N.
    pub thrust: f64,
    /// Its chain's static tension, N, and how far its top run hangs, m.
    pub tension: f64,
    /// How far its top run hangs, m.
    pub sag: f64,
    /// How much longer its chain is than new, a share, how deep its sprocket's teeth are hollowed, m, and how long the flat is on its stuck roller, m.
    pub worn: [f64; 3],
    /// What its worn running gear drags on it, N.
    pub drag: f64,
    /// Whether its band slips on its drum.
    pub slips: bool,
    /// Whether its band has snapped.
    pub snapped: bool,
    /// How its idler's and its sprocket's flanges hold it.
    pub ends: [Held; 2],
    /// The end it came off at, if it is off.
    pub off: Option<End>,
}

/// What it shows after a step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reading {
    /// Its speed along its heading, m/s, and its turning rate, rad/s.
    pub speed: f64,
    /// Its turning rate, rad/s.
    pub yaw: f64,
    /// The moment the ground turns it back with, N·m, smoothed.
    pub moment: f64,
    /// The closed form's, `μ_t W L / 4` a track, N·m, were every shoe held sideways as those at its ends are: a little
    /// over the ground's, whose shoes by the middle have sheared less.
    pub formula: f64,
    /// Its tracks, left then right.
    pub sides: [Side; 2],
    /// Each road wheel's load, N, the left track's rear to front, then the right's.
    pub loads: Vec<f64>,
    /// Its stations' mean depth in the ground, m.
    pub sinkage: f64,
}

/// Where its tracks stand and how they are made, to draw them: they have no bodies of their own.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// The hull's pose.
    pub pose: Pose,
    /// The tracks' centres either side of the hull's middle, m.
    pub gauge: f64,
    /// The height of their bottoms in the hull's frame, m.
    pub bottom: f64,
    /// Each track's length on the ground, m: its sprocket stands over its rear end and its idler over its front.
    pub run: f64,
    /// The sprocket's and the idler's radius, m.
    pub radius: f64,
    /// The shoes' width, m.
    pub width: f64,
    /// How far each track's sprocket has turned about the hull's `z`, rad, the left one's first.
    pub turned: [f64; 2],
}

/// The bench.
pub struct Crawl {
    world: World,
    terrain: Terrain,
    hull: BodyId,
    spec: Spec,
    mass: f64,
    tracks: Undercarriage,
    guides: [Guides; 2],
    setting: (Machine, Lie, Move),
    /// Whether the outer track's grease valve is open ([`Self::outer`]).
    leaking: bool,
    clock: f64,
    /// The heading its operator means, rad about the vertical from +x.
    heading: f64,
    reading: Reading,
}

impl Crawl {
    /// `machine` on `lie`, its operator to do `what`. `None` if it cannot be built.
    #[must_use]
    pub fn new(machine: Machine, lie: Lie, what: Move) -> Option<Self> {
        let (spec, size, mass) = match machine {
            Machine::Excavator => (excavator::machine::SPEC, excavator::machine::HULL, excavator::machine::MASS),
            Machine::Dozer => (dozer::machine::SPEC, DOZER_HULL, dozer::machine::MASS),
            Machine::Tractor => (gear::TRACTOR, gear::TRACTOR_HULL, gear::TRACTOR_MASS),
        };
        let map = ground(lie, machine);
        let mut world = World::new(Settings::default());
        let pose = set_down(&map, (0.0, 0.0), &spec.feet(size.y))?;
        let m = mass - 2.0 * spec.sprocket;
        let hull = body(&mut world, (m, size), box_inertia(m, size), pose, 1)?;
        let tracks = Undercarriage::new(&mut world, (hull, pose, size.y), (spec, mass * GRAVITY), 1)?;
        let one = fresh(machine)?;
        let reading = Reading { loads: vec![0.0; tracks.feet().len()], ..Reading::default() };
        Some(Self {
            world,
            terrain: Terrain::new(map),
            hull,
            spec,
            mass,
            tracks,
            guides: [one.clone(), one],
            setting: (machine, lie, what),
            leaking: false,
            clock: 0.0,
            heading: 0.0,
            reading,
        })
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = self.world.settings().step.value();
        self.clock += dt;
        self.steer(dt);
        for (k, g) in self.guides.iter().enumerate() {
            if let Some(torque) = self.tracks.tracks().get(k).and_then(|t| g.wedged(t.track())) {
                self.tracks.wedge(&mut self.world, k, torque);
            }
        }
        for (k, g) in self.guides.iter().enumerate() {
            self.tracks.drum(k, g.drum());
            self.tracks.teeth(k, g.teeth());
            let drag = self.tracks.tracks().get(k).map(|t| g.drag(t.track()));
            self.tracks.drag(k, drag.unwrap_or_default());
        }
        self.tracks.prepare(&mut self.world, self.terrain.world());
        self.world.step();
        let mut commits = Vec::new();
        self.tracks.commits(&self.world, self.terrain.world(), &mut commits);
        let _ = self.terrain.step(commits, &Weather::default(), Seconds::new(dt));
        let outer = self.outer();
        if self.leaking
            && let Some(g) = self.guides.get_mut(outer)
        {
            g.bleed(CubicMeters::new(LEAK * dt));
        }
        if self.tracks.down() {
            for (g, t) in self.guides.iter_mut().zip(self.tracks.tracks()) {
                if let Some((kind, wet)) = t.soil(self.terrain.world()) {
                    g.stand_in(kind, wet);
                }
                let _ = g.step(&self.world, t.track());
            }
        }
        self.read(dt);
    }

    /// Asks its sprockets for the move's speed and turn, and brings it back onto the heading its operator means: a
    /// machine on a slope, or with one track dragging, turns away from it.
    fn steer(&mut self, dt: f64) {
        let ease = ((self.clock - STAND) / EASE).clamp(0.0, 1.0);
        let (speed, turn) = match self.setting.2 {
            Move::Straight => (TRAVEL, 0.0),
            Move::Turn => (TRAVEL, TURNS[0]),
            Move::Pivot => (0.0, TURNS[1]),
        };
        // The slope rises to its left: it turns to the right, down it, and there it stays.
        let turn = match self.setting.1 {
            Lie::Slope if self.heading > -FRAC_PI_2 => -turn,
            Lie::Slope => 0.0,
            Lie::Loam | Lie::Mud => turn,
        };
        self.heading += ease * turn * dt;
        let Some(pose) = self.world.pose(self.hull) else { return };
        let ahead = pose.rotation * DVec3::X;
        let off = self.heading - libm::atan2(-ahead.z, ahead.x);
        let off = (off - TAU * libm::round(off / TAU)).clamp(-ASTRAY, ASTRAY);
        self.tracks.steer(&mut self.world, ease * speed, ease * (turn + HOLD * off));
    }

    /// Reads the machine after its step.
    fn read(&mut self, dt: f64) {
        let (Some(pose), Some((v, w))) = (self.world.pose(self.hull), self.world.velocity(self.hull)) else { return };
        let (ahead, up) = (pose.rotation * DVec3::X, pose.rotation * DVec3::Y);
        let r = &mut self.reading;
        (r.speed, r.yaw) = (v.dot(ahead), w.dot(up));
        r.loads = self.tracks.loads();
        r.sinkage = self.tracks.sinkage();
        let ease = dt / SMOOTH;
        let (mut moment, mut load, mut ends) = (0.0, 0.0, [0.0; 2]);
        let sides = self.tracks.tracks().iter().zip(&self.guides).zip(&mut r.sides);
        for ((track, guides), side) in sides {
            let forces = track.track().forces();
            let loads = track.track().loads();
            // The stations stand alike under both tracks; only their place along it turns the machine.
            for ((f, foot), n) in forces.iter().zip(self.tracks.feet()).zip(&loads) {
                moment += foot.x * f[1].value();
                load += n.value();
                if foot.x.abs() > END * self.spec.run {
                    ends = [ends[0] + f[1].value().abs(), ends[1] + n.value()];
                }
            }
            let thrust: f64 = forces.iter().map(|f| f[0].value()).sum();
            side.thrust += (thrust - side.thrust) * ease;
            side.tension = guides.settled().tension.value();
            side.sag = guides.sag().value();
            side.ends = *guides.held();
            side.worn = [guides.stretch(), guides.hook().value(), guides.flat()[0].value()];
            side.drag = guides.drag(track.track()).value();
            side.off = guides.off();
            side.slips = track.track().slips();
            side.snapped = guides.snapped();
        }
        r.moment += (moment.abs() - r.moment) * ease;
        let friction = if ends[1] > 0.0 { ends[0] / ends[1] } else { 0.0 };
        let formula = pivot_moment(friction, Newtons::new(load), Meters::new(self.spec.run));
        r.formula += (formula - r.formula) * ease;
    }

    /// Which track is outermost in its turn, 0 the left and 1 the right: the one its idler steers and its slack throws.
    const fn outer(&self) -> usize {
        if matches!(self.setting.1, Lie::Slope) { 0 } else { 1 }
    }

    /// Opens or shuts the outer track's grease valve: the left's on the slope, where it turns to its right.
    pub const fn leak(&mut self) {
        self.leaking = !self.leaking;
    }

    /// Runs the outer track `kilometres` more on joints that have lost their grease, and on a front roller whose bearing has run dry and stuck. False for a belt, which has neither.
    pub fn neglect(&mut self, kilometres: f64) -> bool {
        let outer = self.outer();
        let (Some(g), Some(t)) = (self.guides.get_mut(outer), self.tracks.tracks().get(outer)) else { return false };
        if !g.seize(0) {
            return false;
        }
        g.wear_to(g.stretch(), Seal::Dry);
        g.run_on(t.track(), Meters::new(1e3 * kilometres));
        true
    }

    /// A sharp rock cuts through a quarter of the outer track's cords. False for a steel chain, which has none.
    pub fn cut(&mut self) -> bool {
        let outer = self.outer();
        let rubber = matches!(self.setting.0, Machine::Tractor);
        if rubber && let Some(g) = self.guides.get_mut(outer) {
            g.cut(CUT);
        }
        rubber
    }

    /// Puts a track that came off back on, and fills both adjusters to their setting. False where it cannot.
    pub fn refit(&mut self) -> bool {
        let Some(new) = fresh(self.setting.0) else { return false };
        self.leaking = false;
        for (k, g) in self.guides.iter_mut().enumerate() {
            if g.off().is_some() {
                self.tracks.wedge(&mut self.world, k, NewtonMeters::new(0.0));
            }
            *g = new.clone();
        }
        true
    }

    /// What it shows now.
    #[must_use]
    pub const fn reading(&self) -> &Reading {
        &self.reading
    }

    /// The machine, its ground and its move, and whether its grease is running out.
    #[must_use]
    pub const fn setting(&self) -> (Machine, Lie, Move, bool) {
        let (machine, lie, what) = self.setting;
        (machine, lie, what, self.leaking)
    }

    /// Where the hull is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.hull).map_or(DVec3::ZERO, |p| p.position)
    }

    /// The ground's push up on its belly, N: a bogged machine's.
    #[must_use]
    pub fn belly(&self) -> f64 {
        self.tracks.belly(&self.world)
    }

    /// The machine's mass, kg.
    #[must_use]
    pub const fn mass(&self) -> f64 {
        self.mass
    }

    /// Its sprockets, each with its radius and width, m.
    #[must_use]
    pub fn sprockets(&self) -> Vec<(BodyId, [f64; 2])> {
        let size = [self.spec.radius, 0.5 * self.spec.plate.width.value()];
        self.tracks.tracks().iter().map(|t| (t.track().gear().sprocket, size)).collect()
    }

    /// Its undercarriage, to draw.
    #[must_use]
    pub fn frame(&self) -> Option<Frame> {
        let Spec { run, radius, gauge, plate, .. } = self.spec;
        let bottom = self.tracks.feet().first()?.y;
        let pose = self.world.pose(self.hull)?;
        let turned = self.tracks.turned(&self.world);
        Some(Frame { pose, gauge, bottom, run, radius, width: plate.width.value(), turned })
    }

    /// What its machine is over its tracks, which its box stands for.
    #[must_use]
    pub fn moving(&self) -> Moving {
        let mut out = Moving::default();
        if let Some((hull, foot)) = self.world.pose(self.hull).zip(self.tracks.feet().first()) {
            look::show(self.setting.0, &hull, (&self.spec, foot.y), &mut out);
            out.clad.push(self.hull);
        }
        out
    }

    /// Its bodies' world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The ground, to draw.
    #[must_use]
    pub const fn ground(&self) -> &Ground {
        self.terrain.world()
    }
}

/// The guides of `machine`'s tracks, set as its crew sets them.
fn fresh(machine: Machine) -> Option<Guides> {
    match machine {
        Machine::Excavator => guides(&excavator::machine::SPEC, gear::EXCAVATOR),
        Machine::Dozer => guides(&dozer::machine::SPEC, gear::DOZER),
        Machine::Tractor => gear::belted(),
    }
}

/// The ground of `lie`: level, or rising toward −z, the driver's left.
fn ground(lie: Lie, machine: Machine) -> MacroMap {
    let field = lie == Lie::Mud && machine == Machine::Tractor;
    let kind = if lie == Lie::Loam || field { SoilKind::Loam } else { SoilKind::Clay };
    let map = MacroMap::flat(0, Strata::new(&[(kind, 5 * PER_METER)]));
    match lie {
        Lie::Loam => map,
        Lie::Mud => map.with_moisture(if field { SMEARING } else { MUD }),
        Lie::Slope => {
            let mut map = map;
            let side = MACRO_CELLS_PER_TILE;
            // A macro node every 2 m.
            let rise = 2000.0 * libm::tan(SLOPE.to_radians());
            for (tx, tz) in [(-1, -1), (-1, 0), (0, -1), (0, 0)] {
                let mut tile = MacroTile::filled(MacroCell::default());
                for j in 0..side {
                    let node = i32::try_from(tz * side + j).unwrap_or(0);
                    let height = libm::round(-rise * f64::from(node));
                    for i in 0..side {
                        if let Some(cell) = tile.cell_mut(i, j) {
                            cell.elevation_mm = whole(height);
                        }
                    }
                }
                map.set_tile(tx, tz, tile);
            }
            map
        }
    }
}

/// A whole number of millimetres.
#[expect(clippy::cast_possible_truncation, clippy::as_conversions, reason = "rounded and far inside i32's range")]
const fn whole(mm: f64) -> i32 {
    mm as i32
}
