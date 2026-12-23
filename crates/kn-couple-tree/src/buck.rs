//! A log cut across with a chain saw where it lies (`world-buildings-vegetation.md` §2.4).
//!
//! For as long as the cut goes on, the log is two bodies welded at it. The weld's own moment is what the log's weight and whatever
//! it lies on or under bend it with there, so the kerf closes or opens as it would. Once what is left breaks, the weld goes and both
//! ends fall as they will.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{
    Assembly, BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Part, Parts, Pose, Shape, World,
};
use kn_tree::{Bite, Kerf, Saw, Side, Stem};
use kn_units::{Kilograms, Meters, MetersPerSecond, NewtonMeters, Newtons};

use crate::look::{Look, onto};
use crate::raise::{lengths, timber};
use crate::tree::{State, Tree};

/// The shortest log worth a body, m.
const SHORT: f64 = 0.15;
/// How long the weld's moment is taken over, s: a contact's knocks bend no wood.
const OVER: f64 = 0.05;

/// A length of a stem, off its stump.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Log {
    /// The stem it is of.
    pub stem: Stem,
    /// Where on that it begins and ends, over the stem's foot.
    pub from: Meters,
    /// Its end.
    pub to: Meters,
    /// Whether the crown is still on it.
    pub crown: bool,
    /// Its body, and how the stem's own axes, its foot at their origin and its way up `y`, lie in it.
    pub body: BodyId,
    /// Those axes.
    pub axes: Pose,
}

/// What a log of `stem` between `from` and `to` is made of, in the stem's own axes; its tip and crown with it where `to` is its height.
fn made(stem: &Stem, [from, to]: [Meters; 2], crown: bool) -> Option<Assembly> {
    if crown {
        return timber(stem, from);
    }
    // What stands over a height is a smaller tree's stem of the same taper: its mass, and its first and second moments about the foot.
    let over = |up: Meters| {
        let top = Stem { foot: stem.width(up), height: stem.height - up, ..*stem };
        let (mass, low, (first, second)) = (top.above(Meters::new(0.0)).value(), up.value(), top.moments());
        [mass, mass * (low + first), mass * (second + 2.0 * low * first + low * low)]
    };
    let whole = over(from);
    let past = if to.value() < stem.height.value() { over(to) } else { [0.0; 3] };
    let [mass, first, second] = [whole[0] - past[0], whole[1] - past[1], whole[2] - past[2]];
    let centre = first / mass;
    let radius = 0.5 * stem.width((from + to) * 0.5).value();
    let across = second - mass * centre * centre + 0.25 * mass * radius * radius;
    let along = 0.5 * mass * radius * radius;
    let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let parts = lengths(stem, [from, to]).map(|(shape, middle)| Part::new(shape, DVec3::Y * middle).turned(upright));
    Some(Assembly {
        parts: Parts::new(parts.collect())?,
        mass: Kilograms::new(mass),
        centre: DVec3::Y * centre,
        inertia: DMat3::from_diagonal(DVec3::new(across, det::min(along, across), across)),
    })
}

impl Log {
    /// A log of `stem` between two heights of it, limbed, laid down with the stem's axes at `axes` (world), its foot at their origin and its way
    /// up `y`. None where it is too short or the world refused it.
    #[must_use]
    pub fn lay(world: &mut World, stem: Stem, ends: [Meters; 2], axes: Pose) -> Option<Self> {
        Self::put(world, stem, ends, false, axes, (DVec3::ZERO, DVec3::ZERO))
    }

    /// One with or without its crown that goes on as something that turned about the stem's foot did.
    fn put(
        world: &mut World,
        stem: Stem,
        [from, to]: [Meters; 2],
        crown: bool,
        axes: Pose,
        (v, w): (DVec3, DVec3),
    ) -> Option<Self> {
        if to.value() - from.value() < SHORT {
            return None;
        }
        let made = made(&stem, [from, to], crown)?;
        let mut like = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, axes);
        (like.velocity, like.angular_velocity) = (v, w);
        let (body, frame) = world.add_assembly(&made, &like).ok()?;
        Some(Self { stem, from, to, crown, body, axes: frame.inverse() })
    }

    /// The point `up` the stem on its axis (world).
    #[must_use]
    pub fn point(&self, world: &World, up: Meters) -> Option<DVec3> {
        Some(world.pose(self.body)?.transform_point(self.axes.transform_point(DVec3::Y * up.value())))
    }

    /// The way up the stem (world).
    #[must_use]
    pub fn way(&self, world: &World) -> Option<DVec3> {
        Some(world.pose(self.body)?.rotation * (self.axes.rotation * DVec3::Y))
    }

    /// Its lengths as they are seen, each its shape and where it stands.
    #[must_use]
    pub fn seen(&self, world: &World) -> Vec<(Look, Shape, Pose)> {
        let Some(axes) = world.pose(self.body).map(|p| onto(p, &self.axes)) else { return Vec::new() };
        let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let on = |high: f64| onto(axes, &Pose::new(DVec3::Y * high, upright));
        lengths(&self.stem, [self.from, self.to]).map(|(shape, high)| (Look::Stem, shape, on(high))).collect()
    }
}

/// A log with a saw's cut in it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sawing {
    /// The cut.
    pub kerf: Kerf,
    /// Its two sides: the one nearer the stem's foot, and the one nearer its tip.
    pub sides: [Log; 2],
    /// Where it is, up the stem.
    pub up: Meters,
    /// What holds the two together still.
    weld: Option<JointId>,
    /// What bends the log there, above 0 where it sags, N·m.
    bent: f64,
    /// What the saw last met.
    pub met: Bite,
}

impl Sawing {
    /// Marks a cut `up` the stem of `log` for `saw`. None, and the log as it was, where that is not on it or leaves too short an end.
    #[must_use]
    pub fn new(world: &mut World, log: Log, up: Meters, saw: &Saw) -> Option<Self> {
        let pose = world.pose(log.body)?;
        let (v, w) = world.velocity(log.body)?;
        let axes = onto(pose, &log.axes);
        let moves = (v + w.cross(axes.position - pose.position), w);
        let half = saw.kerf * 0.5;
        if up.value() - half.value() - log.from.value() < SHORT || log.to.value() - up.value() - half.value() < SHORT {
            return None;
        }
        let low = Log::put(world, log.stem, [log.from, up - half], false, axes, moves)?;
        let Some(high) = Log::put(world, log.stem, [up + half, log.to], log.crown, axes, moves) else {
            world.remove_body(low.body);
            return None;
        };
        let point = DVec3::Y * up.value();
        let anchors = [low, high].map(|l| l.axes.transform_point(point));
        let mut weld = JointDesc::new(JointKind::Fixed, anchors[0], anchors[1], DVec3::Y);
        (weld.frame_parent, weld.frame_child) = (low.axes.rotation, high.axes.rotation);
        let Ok(weld) = world.add_joint(low.body, high.body, &weld) else {
            world.remove_body(low.body);
            world.remove_body(high.body);
            return None;
        };
        world.remove_body(log.body);
        let kerf = Kerf::new(log.stem.species, log.stem.width(up));
        let met = Bite { closed: Meters::new(0.0), grip: Newtons::new(0.0), rate: MetersPerSecond::new(0.0) };
        Some(Self { kerf, sides: [low, high], up, weld: Some(weld), bent: 0.0, met })
    }

    /// Whether it has parted.
    #[must_use]
    pub const fn parted(&self) -> bool {
        self.weld.is_none()
    }

    /// What bends the log at the cut, above 0 where it sags.
    #[must_use]
    pub const fn moment(&self) -> NewtonMeters {
        NewtonMeters::new(self.bent)
    }

    /// After a step of the world: `saw` cuts on from `side`, or rests. True in the step the log parts.
    pub fn after(&mut self, world: &mut World, saw: &Saw, side: Option<Side>) -> bool {
        let Some(weld) = self.weld else { return false };
        let (Some(load), Some(frame)) = (world.joint_load(weld), world.joint_frame(weld)) else { return false };
        let Some(way) = self.sides[1].way(world) else { return false };
        // About the level axis across the log: what the near side puts on the far one, which turns that end's tip up where the log sags.
        let across = DVec3::Y.cross(way).normalize_or_zero();
        let dt = world.settings().step;
        let now = (frame.rotation * load.moment).dot(across);
        self.bent += (now - self.bent) * det::min(dt.value() / OVER, 1.0);
        self.met = match side {
            Some(side) => self.kerf.cuts(saw, side, self.moment(), dt),
            None => self.kerf.bite(saw, Side::Over, self.moment()),
        };
        if !(self.kerf.breaks(self.moment()) || self.kerf.left().value() <= 0.0) {
            return false;
        }
        self.weld = None;
        world.break_joint_now(weld)
    }
}

impl Tree {
    /// What lies of it once it is down, to cut up.
    #[must_use]
    pub fn log(&self) -> Option<Log> {
        let (stem, down) = (self.planted.stem, self.down()?);
        Some(Log { stem, from: down.from, to: stem.height, crown: true, body: down.log, axes: down.axes })
    }

    /// It is `log` that is left of it, once some of it is cut off.
    pub fn left(&mut self, log: &Log) {
        if let State::Down(down) = &mut self.state {
            (down.from, down.log, down.axes) = (log.from, log.body, log.axes);
        }
    }
}

#[cfg(test)]
mod tests;
