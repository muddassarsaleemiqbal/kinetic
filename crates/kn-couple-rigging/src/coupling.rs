//! A jaw that closes on an eye by where the two are, and gives way past what it is made to bear.
//!
//! **It latches by its geometry.** A jaw has a seat, a mouth and lips ([`Jaw`]); an eye is what goes into it, a ball, a
//! kingpin or a ring ([`Eye`]). The jaw's cheeks ([`Jaw::cheeks`]) are shapes on its body, a V that narrows from the lips
//! to the seat, so a pin that misses the seat by less than half the gape is led to it by contact, and one that misses the
//! gape strikes a lip. The latch falls when the eye's centre comes within `catch` of the seat from the mouth's side with
//! its axis along the jaw's: UN Regulation 55 (Annex 5) asks the same of a real automatic one, that it engages and locks by the push of coupling up alone and shows when it has not.
//!
//! **It holds as its kind does** ([`Hold`]): a kingpin turns in plan, a ball round its cone, a ring is loose on its hook.
//! The two bodies touch each other away from it (`World::set_joint_folding`), so a rig folds until its bodies meet.
//!
//! **It gives way by force.** What the coupling carries is the joint's own load. Toward the mouth the lock holds it,
//! any other way the neck, the pin or the hook's bowl ([`Grade`]). A hook opens first, and then its latch no longer reaches ([`crate::gear`]). A knock is a momentum, not a force: the load that
//! steel sees from one is `J √(k / m)`, the peak of the reduced mass `m` on the coupling's stiffness `k` (Harris and
//! Piersol, *Shock and Vibration Handbook*, 5th ed., McGraw-Hill 2002, ch. 8: a pulse far shorter than the period). The
//! world's joints are rigid and take a momentum within one step, `J / dt`; read through a lag of `√(m / k)` a pulse
//! peaks at that same `J √(k / m)` and a steady load at itself.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{BallLimits, BodyId, JointDesc, JointError, JointId, JointKind, Part, Pose, Shape, World};
use kn_units::{Meters, Newtons, Radians};

use crate::Grade;
use crate::gear::{LATCH, hook_opens};

/// How a latched coupling lets its two bodies move.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Hold {
    /// Turning about the jaw's `up` alone: a kingpin in a fifth wheel's jaws, whose plate pitches on its own bearings.
    Pin,
    /// Any way within limits: a coupling head on its ball.
    Ball(BallLimits),
    /// Any way, its centre loose by this much: a ring on a hook, a drawbar eye on a pintle.
    Loose(Meters),
}

/// The part that closes: where it is on its body, and how the eye comes into it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Jaw {
    /// Where the eye's centre lies when it is home, in the body's axes, m.
    pub seat: DVec3,
    /// The way out of it, a unit vector in the body's axes: rearward for a fifth wheel, down for a coupling head.
    pub mouth: DVec3,
    /// The way the eye's axis points when it is home, a unit vector: up for a kingpin and for a tow ball's neck.
    pub up: DVec3,
    /// The way the eye's own `ahead` points when the two stand unfolded, a unit vector across `up`.
    pub ahead: DVec3,
    /// How far out the lips stand from the seat.
    pub depth: Meters,
    /// How wide they stand open there.
    pub gape: Meters,
    /// How near the seat the eye's centre must come for the latch to fall.
    pub catch: Meters,
    /// How far the eye's axis may lean from the jaw's as it does.
    pub tilt: Radians,
}

/// What a jaw closes on: a ball, a kingpin or a ring.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Eye {
    /// Its centre in the body's axes, m.
    pub centre: DVec3,
    /// Its axis in the body's axes, a unit vector.
    pub axis: DVec3,
    /// The way that is along the jaw's `ahead` when the two stand unfolded, a unit vector across the axis: what a
    /// ball's twist, and a pin's angle, is counted from.
    pub ahead: DVec3,
    /// The radius the cheeks bear on.
    pub radius: Meters,
}

/// How a coupling stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum State {
    /// Open, ready to latch, or waiting for the eye it let go of to leave it.
    Open {
        /// Whether it latches when an eye comes home.
        ready: bool,
    },
    /// Latched, by this joint.
    Shut(JointId),
    /// Broken: it latches no more.
    Failed,
}

/// What a step did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    /// The latch fell.
    Latched,
    /// The lock was pulled open by this load toward the mouth.
    Opened(Newtons),
    /// The coupling itself broke under this load.
    Broke(Newtons),
}

/// Why a coupling did not let go: the pull toward its mouth that pins its lock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Held(pub Newtons);

/// A coupling between a jaw and an eye.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coupling {
    /// The jaw's body and the eye's.
    pub bodies: [BodyId; 2],
    /// The jaw.
    pub jaw: Jaw,
    /// What goes into it.
    pub eye: Eye,
    /// How it holds.
    pub hold: Hold,
    /// What it bears.
    pub grade: Grade,
    state: State,
    /// The eye's centre from the seat at the last step, in the jaw's body's axes, m.
    last: Option<DVec3>,
    /// What the steel feels of the load on the eye's body, in the jaw's body's axes, N.
    felt: DVec3,
    /// How much wider a hook's throat stands than it was made, as a share.
    opened: f64,
}

impl Jaw {
    /// The same jaw in a body's own axes, given here in the frame its parts were given in: `own` is that body's pose in
    /// the frame, as `World::add_assembly` gives it back.
    #[must_use]
    pub fn on(self, own: &Pose) -> Self {
        let (into, turn) = (own.inverse(), own.rotation.conjugate());
        Self {
            seat: into.transform_point(self.seat),
            mouth: turn * self.mouth,
            up: turn * self.up,
            ahead: turn * self.ahead,
            ..self
        }
    }

    /// The cheeks that lead an eye of radius `radius` home, `height` tall along `up` and `thick` through, in the body's
    /// axes: two that narrow from the lips to where they both bear on it with its centre at the seat, or four round a
    /// mouth that opens along `up`, a coupling head's over its ball. They are parts of the jaw's body, and touch the eye
    /// until the latch falls.
    #[must_use]
    pub fn cheeks(&self, radius: Meters, height: Meters, thick: Meters) -> Vec<Part> {
        let (r, t) = (radius.value(), thick.value());
        let (out, half) = (self.depth.value(), self.gape.value() / 2.0);
        let lip = det::hypot(out, half);
        // The inner face runs through the lip at a distance `r` from the seat.
        let slope = det::atan2(half, out) - det::asin(det::min(r / lip, 1.0));
        let (sin, cos) = det::sin_cos(slope);
        // From a radius behind the eye's own side to the lip.
        let (from, to) = (-r, out * cos + half * sin);
        let along_up = self.mouth.dot(self.up).abs() > 0.5;
        let across = if along_up { self.ahead } else { self.up.cross(self.mouth) };
        let sides = [across, -across, across.cross(self.mouth), -across.cross(self.mouth)];
        let plate = |side: &DVec3| {
            let (face, normal) = (self.mouth * cos + *side * sin, *side * cos - self.mouth * sin);
            let centre = self.seat + face * ((from + to) / 2.0) + normal * (r + t / 2.0);
            let turn = DQuat::from_mat3(&DMat3::from_cols(face, normal, face.cross(normal)));
            Part::new(Shape::cuboid(DVec3::new(to - from, t, height.value())), centre).turned(turn.normalize())
        };
        sides.iter().take(if along_up { 4 } else { 2 }).map(plate).collect()
    }
}

impl Eye {
    /// The same eye in a body's own axes ([`Jaw::on`]).
    #[must_use]
    pub fn on(self, own: &Pose) -> Self {
        let turn = own.rotation.conjugate();
        Self {
            centre: own.inverse().transform_point(self.centre),
            axis: turn * self.axis,
            ahead: turn * self.ahead,
            ..self
        }
    }

    /// A pin of its radius along its axis, `length` long, in the body's axes.
    #[must_use]
    pub fn pin(&self, length: Meters) -> Part {
        let turn = DQuat::from_rotation_arc(DVec3::X, self.axis);
        Part::new(Shape::Cylinder { half_length: length * 0.5, radius: self.radius }, self.centre).turned(turn)
    }

    /// A ball of its radius.
    #[must_use]
    pub const fn ball(&self) -> Part {
        Part::new(Shape::Sphere { radius: self.radius }, self.centre)
    }
}

impl Coupling {
    /// An open coupling between a jaw and an eye on `bodies`, ready to latch.
    #[must_use]
    pub const fn new(bodies: [BodyId; 2], jaw: Jaw, eye: Eye, hold: Hold, grade: Grade) -> Self {
        Self {
            bodies,
            jaw,
            eye,
            hold,
            grade,
            state: State::Open { ready: true },
            last: None,
            felt: DVec3::ZERO,
            opened: 0.0,
        }
    }

    /// How it stands.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// The joint that holds it shut.
    #[must_use]
    pub const fn joint(&self) -> Option<JointId> {
        match self.state {
            State::Shut(j) => Some(j),
            _ => None,
        }
    }

    /// How much wider a hook's throat stands than it was made, as a share of itself: past [`crate::gear::LATCH`] its latch keeps nothing in.
    #[must_use]
    pub const fn opened(&self) -> f64 {
        self.opened
    }

    /// What it carries, as its steel feels it, and how much of that pulls the eye toward the mouth (less than nothing
    /// where it is pressed home).
    #[must_use]
    pub fn load(&self) -> (Newtons, Newtons) {
        // The joint's force on the eye's body holds it in: the eye pulls the other way.
        (Newtons::new(self.felt.length()), Newtons::new(-self.felt.dot(self.jaw.mouth)))
    }

    /// Reads where the two are after a step of the world, latches on an eye that has come home, and gives way to a load
    /// past its grade. Call it once a step.
    ///
    /// # Errors
    ///
    /// The world refused the joint (two bodies whose masses differ too much, say): the coupling stays open.
    pub fn step(&mut self, world: &mut World) -> Result<Option<Event>, JointError> {
        match self.state {
            State::Open { ready } => self.close(world, ready),
            State::Shut(joint) if world.is_broken(joint) => {
                self.state = State::Failed;
                Ok(Some(Event::Broke(self.load().0)))
            }
            State::Shut(joint) => Ok(self.bear(world, joint)),
            State::Failed => Ok(None),
        }
    }

    /// Lets go, as a release handle does, and stays open until the eye has left it.
    ///
    /// # Errors
    ///
    /// The lock is loaded toward the mouth by more than its release works under ([`Grade::release`]).
    pub fn release(&mut self, world: &mut World) -> Result<(), Held> {
        let State::Shut(joint) = self.state else { return Ok(()) };
        let (_, out) = self.load();
        if out > self.grade.release {
            return Err(Held(out));
        }
        world.break_joint_now(joint);
        self.state = State::Open { ready: false };
        self.felt = DVec3::ZERO;
        Ok(())
    }

    /// Looks for the eye, `ready` to latch or not.
    fn close(&mut self, world: &mut World, ready: bool) -> Result<Option<Event>, JointError> {
        let [on_jaw, on_eye] = self.bodies;
        let (Some(jaw), Some(eye)) = (world.pose(on_jaw), world.pose(on_eye)) else { return Ok(None) };
        let centre = eye.transform_point(self.eye.centre);
        let at = jaw.inverse().transform_point(centre) - self.jaw.seat;
        let before = self.last.replace(at).unwrap_or(at);
        if !ready {
            // Gone from between the lips: it may latch again.
            self.state = State::Open { ready: at.length() > self.jaw.depth.value() };
            return Ok(None);
        }
        let axis = (jaw.rotation.conjugate() * eye.rotation) * self.eye.axis;
        let lean = det::atan2(axis.cross(self.jaw.up).length(), axis.dot(self.jaw.up));
        let from_mouth = before.dot(self.jaw.mouth) >= -self.jaw.catch.value();
        if nearest(before, at).length() > self.jaw.catch.value() || !from_mouth || lean > self.jaw.tilt.value() {
            return Ok(None);
        }
        let joint = self.join(world, &jaw, &eye, centre)?;
        (self.state, self.felt) = (State::Shut(joint), DVec3::ZERO);
        Ok(Some(Event::Latched))
    }

    /// Holds the eye where it came home, turning about its own axis.
    fn join(&self, world: &mut World, jaw: &Pose, eye: &Pose, centre: DVec3) -> Result<JointId, JointError> {
        let kind = match self.hold {
            Hold::Pin => JointKind::Hinge { limits: None },
            Hold::Ball(_) | Hold::Loose(_) => JointKind::Ball,
        };
        let on_eye = basis(self.eye.axis, self.eye.ahead);
        let mut on_jaw = basis(self.jaw.up, self.jaw.ahead);
        if matches!(self.hold, Hold::Pin) {
            // Its axis is the pin's as it stands, up to `tilt` off the jaw's.
            let pin = jaw.rotation.conjugate() * (eye.rotation * self.eye.axis);
            on_jaw = DQuat::from_rotation_arc(self.jaw.up, pin) * on_jaw;
        }
        let mut desc = JointDesc::new(kind, jaw.inverse().transform_point(centre), self.eye.centre, DVec3::X);
        (desc.frame_parent, desc.frame_child) = (on_jaw.normalize(), on_eye);
        let joint = world.add_joint(self.bodies[0], self.bodies[1], &desc)?;
        match self.hold {
            Hold::Pin => {}
            Hold::Ball(limits) => {
                world.set_ball_limits(joint, Some(limits));
            }
            Hold::Loose(play) => {
                world.set_joint_clearance(joint, play);
            }
        }
        // The two touch each other past the jaw itself, its cheeks and the plate round it.
        let round = 2.0 * det::hypot(self.jaw.depth.value(), self.jaw.gape.value());
        world.set_joint_folding(joint, Some(Meters::new(round)));
        Ok(joint)
    }

    /// Feels the joint's load, and gives way past the grade.
    fn bear(&mut self, world: &mut World, joint: JointId) -> Option<Event> {
        let (load, frame) = (world.joint_load(joint)?, world.joint_frame(joint)?);
        let jaw = world.pose(self.bodies[0])?;
        // On the eye's body: the joint's child, unless the world turned the two round (an eye that never moves).
        let sign = if world.joint_bodies(joint).is_some_and(|(_, child)| child == self.bodies[1]) { 1.0 } else { -1.0 };
        let now = jaw.rotation.conjugate() * (frame.rotation * load.force) * sign;
        let step = world.settings().step.value();
        let lag = det::sqrt(self.mass(world) / self.grade.stiffness.value());
        self.felt += (now - self.felt) * (1.0 - det::exp(-step / lag));
        let (all, out) = self.load();
        if let Some(limit) = self.grade.limit {
            self.opened = self.opened.max(hook_opens(all, limit));
        }
        let lock = if self.opened > LATCH { Newtons::ZERO } else { self.grade.lock };
        let gone = if out > lock {
            self.state = State::Open { ready: false };
            Event::Opened(out)
        } else if all > self.grade.body {
            self.state = State::Failed;
            Event::Broke(all)
        } else {
            return None;
        };
        world.break_joint_now(joint);
        self.felt = DVec3::ZERO;
        Some(gone)
    }

    /// The two bodies' reduced mass, kg.
    fn mass(&self, world: &World) -> f64 {
        let of = |b: BodyId| world.moving_mass(b).map_or(0.0, |m| 1.0 / m.value());
        1.0 / det::max(of(self.bodies[0]) + of(self.bodies[1]), 1e-9)
    }
}

/// The turn that takes x to `up` and y to `ahead`, a joint's frame.
fn basis(up: DVec3, ahead: DVec3) -> DQuat {
    DQuat::from_mat3(&DMat3::from_cols(up, ahead, up.cross(ahead))).normalize()
}

/// The point of the way from `a` to `b` nearest the origin.
fn nearest(a: DVec3, b: DVec3) -> DVec3 {
    let way = b - a;
    let along = way.length_squared();
    if along > 0.0 { a + way * det::clamp(-a.dot(way) / along, 0.0, 1.0) } else { b }
}
