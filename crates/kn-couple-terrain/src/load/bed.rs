//! A tipping body's load: a dump truck's, a trailer's, a hauler's (`terrain.md` §6.5). It does not run out as a bucket's
//! does: raised past the angle its friction on steel holds it at, it slides back as one mass, and breaks into parcels at
//! the tail.
//!
//! **At rest** it rides the bed as its payload, a level block over the bed's whole length. Each step what it feels along
//! the floor, gravity less the bed's own acceleration, is weighed against what holds it, `N tan δ + c_a A` (its kinds'
//! soil–steel friction and adhesion, §3.5, by their shares of its mass). So it slides when the bed is up, or when a
//! truck drives off under it with its gate open, and hangs on in a bed of wet clay long after sand would have gone.
//!
//! **Sliding** it is a body of its own on a slider along the floor. That is what a payload moved along its bed would
//! not do: 22 t against a frame of 6 t is most of the mass on that line, and its push on the bed as it starts, runs
//! and leaves has to be solved with the bed's motion, not a step behind it. Its friction is the slider's, set each step
//! from the last step's normal force; its adhesion is gone once it has moved by its shear displacement (§3.5's `K`),
//! and back when it stops. Of its mass a hundredth is the body's own and the rest its payload, so what has left is
//! counted to the tick.
//!
//! **Filled** out of a loader's or an excavator's bucket it takes what falls on it out of the air, with its blow ([`BedLoad::catch`]).
//!
//! **At the tail** what stands past the edge breaks off and falls at the block's own speed. Come to rest again on a bed
//! let down, what is left rides the bed where it stopped.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointError, JointFriction, JointId, JointKind, JointMotion, MassProperties, Material,
    Payload, Pose, Shape, World,
};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeters, Newtons};

use super::carried::volume;

/// The share of a sliding load that is its body's own mass, the rest its payload.
const OWN: f64 = 0.01;
/// A load that has kept slower than this, m/s, for [`SETTLED`], s, has stopped.
const STILL: f64 = 1e-3;
const SETTLED: f64 = 0.25;
/// What others meet of a sliding load is a plate this thick, m, as far in from its front, which stays on the bed to the last: all of its length would
/// stand out past the tail as it goes.
const PLATE: f64 = 0.02;
const INSIDE: f64 = 0.04;
/// How much of the load's height and width that takes up: a little less, so that it is not seen in the load drawn round it.
const WITHIN: f64 = 0.95;
/// How far under its floor a parcel that has just come through is still taken for one that fell on it, m: more than it falls in a step.
const UNDER: f64 = 0.2;
/// How far out from its side what rolls off it starts, m, and how fast, m/s.
const ASIDE: f64 = 0.15;
const ROLLS: f64 = 0.5;

/// A tipping body's floor, in the body's own frame from its centre of mass.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Floor {
    /// The middle of its edge at the front wall, and of its edge at the tail.
    pub ends: [DVec3; 2],
    /// The direction up through it.
    pub up: DVec3,
    /// Its width.
    pub width: Meters,
}

/// A load that slides.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Block {
    body: BodyId,
    slide: JointId,
    /// Its body's own mass, kg.
    own: f64,
    /// Its height as it set off. Its body's centre is [`INSIDE`] its front, half way up.
    height: f64,
    /// Where its front stood as it set off, m from the front wall.
    from: f64,
    /// How long it has stood, s.
    stood: f64,
}

/// A tipping body's load.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BedLoad {
    /// Its number in the terrain's commits, and the commits made.
    id: u32,
    sub: u32,
    bed: BodyId,
    /// The collision group of the machine it rides.
    group: u32,
    floor: Floor,
    soil: Ledger,
    /// Where its front stands, m from the front wall, and how long it is.
    front: f64,
    length: f64,
    /// Whether the tailgate is shut.
    shut: bool,
    block: Option<Block>,
    /// Its velocity at its centre as last read, for what it feels.
    before: Option<DVec3>,
}

impl BedLoad {
    /// An empty bed on `bed`, a machine of collision group `group`, its commits numbered `id`; its tailgate shut. `None`
    /// for a floor of no length or width, or not finite.
    #[must_use]
    pub fn new(id: u32, bed: BodyId, group: u32, floor: Floor) -> Option<Self> {
        let along = floor.ends[1] - floor.ends[0];
        let up = floor.up.normalize_or_zero();
        let real = along.is_finite() && along.length() > 1e-3 && up.length() > 0.5 && floor.width.value() > 1e-3;
        // Square to the floor.
        let up = (up - along * (up.dot(along) / along.length_squared())).normalize_or_zero();
        let floor = Floor { up, ..floor };
        (real && up.length() > 0.5).then(|| Self {
            id,
            sub: 0,
            bed,
            group,
            floor,
            soil: Ledger::new(),
            front: 0.0,
            length: (floor.ends[1] - floor.ends[0]).length(),
            shut: true,
            block: None,
            before: None,
        })
    }

    /// What it holds.
    #[must_use]
    pub const fn soil(&self) -> &Ledger {
        &self.soil
    }

    /// Whether it is sliding.
    #[must_use]
    pub const fn sliding(&self) -> bool {
        self.block.is_some()
    }

    /// Where its front edge stands, from the front wall, and how long it is.
    #[must_use]
    pub const fn stands(&self) -> [Meters; 2] {
        [Meters::new(self.front), Meters::new(self.length)]
    }

    /// Opens the tailgate, or shuts it: shut on a load that slides, it stops nothing before the load has gone.
    pub fn open(&mut self, open: bool) {
        self.shut = !open;
    }

    /// The floor's length, and its direction from the front wall to the tail in the bed's frame.
    fn along(&self) -> (f64, DVec3) {
        let along = self.floor.ends[1] - self.floor.ends[0];
        let length = along.length();
        (length, along / length)
    }

    /// Takes in all of `soil`, let down on it at rest, spread over the bed from its front wall to its tail. False, and
    /// nothing moved, where it slides, a count would overflow or the bed takes no payload.
    pub fn fill(&mut self, world: &mut World, soil: &mut Ledger) -> bool {
        self.fill_at(world, soil, DVec3::ZERO)
    }

    /// [`Self::fill`] with soil that comes at `speed`, whose blow the bed takes.
    fn fill_at(&mut self, world: &mut World, soil: &mut Ledger, speed: DVec3) -> bool {
        let (mut next, mut from) = (self.soil, *soil);
        if self.block.is_some() || !next.absorb(&mut from) {
            return false;
        }
        let kept = (self.soil, self.front, self.length);
        (self.soil, self.front, self.length) = (next, 0.0, self.along().0);
        if !world.set_body_payload(self.bed, self.ridden(), speed) {
            (self.soil, self.front, self.length) = kept;
            return false;
        }
        *soil = from;
        true
    }

    /// Takes in what falls on it out of the air over `ground`, `room` m³ at most, with its blow, as the terrain's commits that take it out of the
    /// air: the parcels down on its load, or on its bare floor. What comes past that room rolls off the nearer side. A load that slides takes
    /// none.
    pub fn catch(&mut self, world: &mut World, ground: &Ground, room: f64) -> Vec<Commit> {
        let (Some(pose), Some((v, w))) = (world.pose(self.bed), world.velocity(self.bed)) else { return Vec::new() };
        if self.block.is_some() || ground.parcels().is_empty() {
            return Vec::new();
        }
        let (length, _) = self.along();
        let (axes, half, top) = (self.axes(), 0.5 * self.floor.width.value(), self.height());
        let (mut soil, mut blow, mut mass, mut out) = (Ledger::new(), DVec3::ZERO, 0.0, Vec::new());
        let mut free = room - volume(&self.soil);
        for p in ground.parcels() {
            let at = DVec3::from_array(p.position.map(Meters::value));
            let on = axes.transpose() * (pose.inverse().transform_point(at) - self.floor.ends[0]);
            // Down to the load's top and not under the floor.
            if !(0.0..=length).contains(&on.x) || on.z.abs() > half || on.y > top || on.y < -UNDER {
                continue;
            }
            let mut one = Ledger::new();
            if !one.add(p.kind, u64::from(p.ticks)) {
                continue;
            }
            free -= volume(&one);
            if free < 0.0 {
                // Over the side, at the bed's own speed.
                let side = if on.z < 0.0 { -1.0 } else { 1.0 };
                let rim = self.floor.ends[0] + axes * DVec3::new(on.x, top, side * (half + ASIDE));
                let from = pose.transform_point(rim);
                let speed = v + w.cross(from - pose.position) + pose.rotation * (axes * DVec3::Z) * side * ROLLS;
                out.extend(self.launch(&one, from, speed));
            } else {
                let m = one.mass().value();
                if !soil.absorb(&mut one) {
                    continue;
                }
                (blow, mass) = (blow + DVec3::from_array(p.velocity.map(MetersPerSecond::value)) * m, mass + m);
            }
            let [x, _, z] = p.position;
            self.sub = self.sub.wrapping_add(1);
            let edit = Edit::Catch { cell: CellPos::under(x, z), parcel: p.id };
            out.push(Commit { body: self.id, sub: self.sub, edit });
        }
        if soil.total() > 0 && !self.fill_at(world, &mut soil, blow / mass) {
            // It takes no payload: what it would have caught falls on, and nothing is lost.
            return Vec::new();
        }
        out
    }

    /// How deep it lies, m.
    #[must_use]
    pub fn height(&self) -> f64 {
        volume(&self.soil) / (self.floor.width.value() * self.length.max(1e-3))
    }

    /// Where it is on its bed, lying or sliding, to draw it: in the bed's frame its middle, how it is turned, along it, up and across, and its size, m.
    #[must_use]
    pub fn lies(&self) -> Option<(DVec3, DQuat, DVec3)> {
        let size = DVec3::new(self.length, self.height(), self.floor.width.value());
        (self.soil.total() > 0).then(|| (self.middle(), DQuat::from_mat3(&self.axes()), size))
    }

    /// A block of `mass`, `length` long and `height` high, its inertia about its middle along the floor's axes: along
    /// it, up through it and across it.
    fn inertia(&self, mass: f64, length: f64, height: f64) -> DVec3 {
        let (l, h, w) = (length * length, height * height, self.floor.width.value() * self.floor.width.value());
        DVec3::new(h + w, l + w, l + h) * (mass / 12.0)
    }

    /// The floor's axes in the bed's frame: along it, up through it and across it.
    fn axes(&self) -> DMat3 {
        let (_, t) = self.along();
        DMat3::from_cols(t, self.floor.up, t.cross(self.floor.up))
    }

    /// Its middle in the bed's frame.
    fn middle(&self) -> DVec3 {
        let (_, t) = self.along();
        self.floor.ends[0] + t * (self.front + 0.5 * self.length) + self.floor.up * (0.5 * self.height())
    }

    /// The middle of a sliding load's plate in the bed's frame.
    fn plate(&self) -> DVec3 {
        self.middle() - self.along().1 * (0.5 * self.length - INSIDE)
    }

    /// The payload it is to its bed at rest.
    fn ridden(&self) -> Payload {
        let mass = self.soil.mass().value();
        if mass <= 0.0 {
            return Payload::NONE;
        }
        let axes = self.axes();
        let own = DMat3::from_diagonal(self.inertia(mass, self.length, self.height()));
        let inertia = axes * own * axes.transpose();
        // Symmetric to the last bit.
        let inertia = (inertia + inertia.transpose()) * 0.5;
        Payload { mass: Kilograms::new(mass), centre: self.middle(), inertia }
    }

    /// The tangent of its friction on steel, its adhesion, Pa, and the displacement that breaks that, m: its kinds' by
    /// their shares of its mass.
    fn grip(&self) -> [f64; 3] {
        let whole = self.soil.mass().value();
        SoilKind::ALL.iter().fold([0.0; 3], |[mu, stick, shear], &k| {
            let mut one = Ledger::new();
            let mass = if one.add(k, self.soil.ticks(k)) { one.mass().value() } else { 0.0 };
            let (share, p) = (if whole > 0.0 { mass / whole } else { 0.0 }, k.params());
            [
                mu + share * libm::tan(p.steel_friction.value()),
                stick + share * p.adhesion.value(),
                shear + share * p.shear_modulus.value(),
            ]
        })
    }

    /// Before the world's step: sets it sliding if its bed no longer holds it, and sets a sliding one's friction.
    ///
    /// # Errors
    ///
    /// The world's for a body or joint it refuses, the load then still on its bed.
    pub fn prepare(&mut self, world: &mut World) -> Result<(), JointError> {
        let step = world.settings().step.value();
        if let Some(b) = self.block {
            let normal = world.joint_load(b.slide).map_or(0.0, |l| l.force.y.abs());
            let friction = self.held(normal, self.moved(world, &b));
            world.set_joint_friction(b.slide, friction);
            return Ok(());
        }
        let Some((v, w)) = world.velocity(self.bed) else { return Ok(()) };
        let Some(pose) = world.pose(self.bed) else { return Ok(()) };
        let mass = self.soil.mass().value();
        if mass <= 0.0 {
            self.before = None;
            return Ok(());
        }
        let here = v + w.cross(pose.rotation * self.middle());
        let felt = world.settings().gravity - self.before.map_or(DVec3::ZERO, |b| (here - b) / step);
        self.before = Some(here);
        let (_, t) = self.along();
        let pulled = mass * felt.dot(pose.rotation * t);
        let normal = -mass * felt.dot(pose.rotation * self.floor.up);
        // The front wall and a shut gate hold it by themselves.
        if self.shut || pulled <= self.held(normal, 0.0).force.value() {
            return Ok(());
        }
        self.let_go(world, pose, (v, w), normal)
    }

    /// What holds it on `normal` newtons, `moved` metres from where it stood.
    fn held(&self, normal: f64, moved: f64) -> JointFriction {
        let [mu, stick, shear] = self.grip();
        let stuck = if moved.abs() < shear { stick * self.floor.width.value() * self.length } else { 0.0 };
        JointFriction { torque: NewtonMeters::ZERO, force: Newtons::new(mu * kn_math::det::max(normal, 0.0) + stuck) }
    }

    /// How far a sliding load has come, m.
    fn moved(&self, world: &World, b: &Block) -> f64 {
        match world.joint_motion(b.slide) {
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => self.front - b.from,
        }
    }

    /// Takes the load off its bed as a body sliding on it, moving as the bed does.
    fn let_go(&mut self, world: &mut World, pose: Pose, (v, w): (DVec3, DVec3), normal: f64) -> Result<(), JointError> {
        let (mass, height) = (self.soil.mass().value(), self.height());
        let (own, plate) = (OWN * mass, self.plate());
        let i = self.inertia(own, self.length, height);
        let size = DVec3::new(PLATE, WITHIN * height, WITHIN * self.floor.width.value());
        let turned = DQuat::from_mat3(&self.axes());
        let place = Pose::new(pose.transform_point(plate), pose.rotation * turned);
        let mut desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, place).with_mass(MassProperties {
            mass: Kilograms::new(own),
            inertia: [i.x, i.y, i.z].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(volume(&self.soil)),
        });
        desc.velocity = v + w.cross(pose.rotation * plate);
        desc.angular_velocity = w;
        let Ok(body) = world.add_body(&desc) else { return Err(JointError::NoSuchBody) };
        world.set_group(body, self.group);
        let mut joint = JointDesc::new(JointKind::Slider { limits: None }, plate, DVec3::ZERO, DVec3::X);
        (joint.frame_parent, joint.frame_child) = (turned, DQuat::IDENTITY);
        joint.friction = self.held(normal, 0.0);
        let slide = match world.add_joint(self.bed, body, &joint) {
            Ok(j) => j,
            Err(e) => {
                world.remove_body(body);
                return Err(e);
            }
        };
        let b = Block { body, slide, own, height, from: self.front, stood: 0.0 };
        let going = v + w.cross(pose.rotation * self.middle());
        world.set_body_payload(self.bed, Payload::NONE, going);
        world.set_body_payload(body, self.slid(&b), going);
        self.block = Some(b);
        self.before = None;
        Ok(())
    }

    /// The payload a sliding load is to its body: all but the body's own mass, at the middle of what is left of it.
    fn slid(&self, b: &Block) -> Payload {
        let mass = self.soil.mass().value() - b.own;
        if mass <= 0.0 {
            return Payload::NONE;
        }
        // Its front is where it was: it is shortened from the tail.
        let centre = DVec3::X * (0.5 * self.length - INSIDE);
        Payload {
            mass: Kilograms::new(mass),
            centre,
            inertia: DMat3::from_diagonal(self.inertia(mass, self.length, b.height)),
        }
    }

    /// After the world's step: a sliding load's front is where it has come to, what stands past the tail breaks off as
    /// parcels in flight, and a load that has stopped rides its bed again.
    pub fn commits(&mut self, world: &mut World) -> Vec<Commit> {
        let Some(mut b) = self.block else { return Vec::new() };
        let (bed, _) = self.along();
        let (travel, rate) = match world.joint_motion(b.slide) {
            Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
            _ => return Vec::new(),
        };
        self.front = kn_math::det::max(b.from + travel, 0.0);
        let mut out = Vec::new();
        let past = self.front + self.length - bed;
        if past > 0.0 {
            out = self.shed(world, &b, past);
            if self.block.is_none() {
                return out;
            }
        }
        let step = world.settings().step.value();
        b.stood = if rate.abs() < STILL { b.stood + step } else { 0.0 };
        self.block = Some(b);
        if b.stood > SETTLED {
            self.settle(world, &b);
        }
        out
    }

    /// Breaks the last `past` metres off a sliding load.
    fn shed(&mut self, world: &mut World, b: &Block, past: f64) -> Vec<Commit> {
        let (Some(pose), Some((v, w))) = (world.pose(b.body), world.velocity(b.body)) else { return Vec::new() };
        // Over the tail edge at half the block's height, moving as what breaks off does: it takes what the load has less.
        let edge = pose.position + pose.rotation * (DVec3::X * (self.length - INSIDE - past));
        let carries = |load: &Payload| (v + w.cross(pose.rotation * load.centre)) * load.mass.value();
        let had = v * b.own + carries(&self.slid(b));
        let share = past / self.length;
        let whole = share >= 1.0 || self.soil.mass().value() * (1.0 - share) < 2.0 * b.own;
        let part = Kilograms::new(share * self.soil.mass().value());
        let ticks = if whole { u64::MAX } else { ticks_in(part).map_or(0, |t| t.0) };
        let gone = self.soil.take(ticks);
        let keeps = if whole {
            self.length = self.along().0;
            self.front = 0.0;
            self.block = None;
            world.remove_body(b.body);
            DVec3::ZERO
        } else {
            self.length -= past;
            let left = self.slid(b);
            // It leaves at the load's own speed at what is left of it: no kick.
            let entry = v + w.cross(pose.rotation * left.centre);
            world.set_body_payload(b.body, left, entry);
            v * b.own + carries(&left)
        };
        let mass = gone.mass().value();
        if mass <= 0.0 {
            return Vec::new();
        }
        self.launch(&gone, edge, (had - keeps) / mass)
    }

    /// Puts a load that has stopped back on its bed as its payload, where it stands.
    fn settle(&mut self, world: &mut World, b: &Block) {
        let (Some(pose), Some((v, w))) = (world.pose(b.body), world.velocity(b.body)) else { return };
        let v = v + w.cross(pose.rotation * self.slid(b).centre);
        world.remove_body(b.body);
        self.block = None;
        world.set_body_payload(self.bed, self.ridden(), v);
    }

    /// `soil` as parcels in flight from `at` at `speed`, one commit a kind.
    fn launch(&mut self, soil: &Ledger, at: DVec3, speed: DVec3) -> Vec<Commit> {
        let mut out = Vec::new();
        for kind in SoilKind::ALL {
            let mut left = soil.ticks(kind);
            while left > 0 {
                let ticks = u32::try_from(left).unwrap_or(u32::MAX);
                left -= u64::from(ticks);
                self.sub = self.sub.wrapping_add(1);
                let edit = Edit::Launch {
                    kind,
                    ticks,
                    position: [at.x, at.y, at.z].map(Meters::new),
                    velocity: [speed.x, speed.y, speed.z].map(MetersPerSecond::new),
                };
                out.push(Commit { body: self.id, sub: self.sub, edit });
            }
        }
        out
    }
}
