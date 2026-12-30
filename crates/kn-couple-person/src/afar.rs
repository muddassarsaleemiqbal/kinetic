//! A person seen from afar: one upright body on two legs that no solver sees, in place of the fifteen segments of a full one
//! ([`Person`]), wherever a full one walks: up stairs and ramps, over mud, on a deck that moves (decisions §1622).
//!
//! - **The body.** All they weigh and carry, at their centre of mass, moving as that did, with the inertia they have standing. Its capsule
//!   ends [`CLEAR`] over the ground, higher than any step that is walked up, so that what they walk over never meets it; people, machines
//!   and what stands higher do.
//! - **The legs.** They push it up from the ground under it, whose height the one who has them walk there knows ([`Footing`]), as a spring
//!   and a damper do that bring it to its standing height in a few tenths of a second, and never pull. What they push against
//!   is pushed back: a deck bears their weight, and is pushed by their stride.
//! - **The walk and the balance** are the reduced body's ([`Reduced`]), the walk's force no more than what the legs bear lets the boots grip.
//! - **What they cannot do,** fall, stumble, get up, climb, swim or reach, is a full body's: one who has been pushed as hard as would cost
//!   them a step says so ([`Afar::is_shoved`]), and is to be made whole again at once, as they are to be before anyone comes near.
//! - **What is seen** of them is a figure of the fifteen segments that walks as people do ([`Afar::figure`]), and a change to a full body or back is
//!   drawn over a third of a second ([`Fade`]).

use core::f64::consts::TAU;

use kn_math::{DQuat, DVec3, det};
use kn_person_body::{Joint, Layout, Segment};
use kn_person_crowd::Handoff;
use kn_person_motion::Cadence;
use kn_person_motion::gait::Ground;
use kn_physics::{BodyId, Pose, Shape, World};
use kn_units::{Kilograms, MetersPerSecond};

use crate::lod::spawn_full;
use crate::reduced::Reduced;
use crate::rig::{Person, SpawnError, Start, stands};

mod fade;
#[cfg(test)]
mod tests;

pub use fade::Fade;

/// How far over the ground its capsule ends, m: over the highest step that is walked up, 0.38 m (`person-body-balance.md` PER-05).
pub(crate) const CLEAR: f64 = 0.45;
/// How fast the legs bring the body to its height, 1/s, without passing it: a stair's 180 mm taken in half a second, about a step's time
/// (estimate).
const RISES: f64 = 10.0;
/// The most the legs push, over the weight: what people push with as they walk down stairs and land (estimate).
const PUSHES: f64 = 3.0;
/// How far below its height the ground may be for the legs to reach it, m (estimate: a high step down).
const REACHES: f64 = 0.4;
/// The velocity others' pushes have given them, m/s, at which they are to be made whole: half of what a person takes with one step (PER-02's
/// 60 N·s on 80 kg), and how fast it is forgotten, 1/s (estimate).
const SHOVED: f64 = 0.35;
const FORGETS: f64 = 3.0;
/// The speed at which the figure's joints swing as measured, m/s: their natural walk's.
const NATURAL: f64 = 1.4;

/// How far ahead the ground is to be asked for whose height the legs are given, s of their way: they lag that much behind it.
pub const LOOKS: f64 = 2.0 / RISES;

/// What they stand on, as the one who has them walk there knows it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Footing {
    /// The ground's height under them, world, m: where they are in [`LOOKS`].
    pub height: f64,
    /// Its velocity there: a deck's.
    pub moves: DVec3,
    /// The body it is, which is pushed back; none for the ground itself.
    pub on: Option<BodyId>,
    /// How well boots grip it.
    pub grip: f64,
}

/// A person seen from afar.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Afar {
    body: Reduced,
    /// The way they face, rad about +y from +x.
    heading: f64,
    /// The gait's phase, of a cycle, from the left heel's strike.
    phase: f64,
    /// How fast they go over what they stand on.
    speed: f64,
    /// How what they stand on moved the step before: they go with it as it gathers speed.
    moved: Option<DVec3>,
    /// The velocity they should have after this step if nobody pushes them, and what others' pushes have given them of late.
    foreseen: Option<DVec3>,
    shoved: DVec3,
}

/// The bodies of `person` in `world`.
fn bodies(person: &Person) -> impl Iterator<Item = BodyId> + '_ {
    Segment::ALL.into_iter().filter_map(|s| person.body(s))
}

impl Afar {
    /// Takes `person` out of `world`, with the body they `carry` if any, and puts them there as one, in collision group `group`: all of it at
    /// their own centre of mass, moving as all of it did.
    ///
    /// # Errors
    ///
    /// A body the world refuses; `person` is still there then.
    pub fn of(world: &mut World, person: &Person, carry: Option<BodyId>, group: u32) -> Result<Self, SpawnError> {
        let held = carry.and_then(|b| Some((b, world.moving_mass(b)?.value())));
        let own = person.layout().segments.iter().filter_map(|s| Some((person.body(s.segment)?, s.mass.value())));
        let (mut mass, mut push, mut at) = (0.0, DVec3::ZERO, DVec3::ZERO);
        for (m, v, p) in own.filter_map(|(b, m)| Some((m, world.velocity(b)?.0, world.pose(b)?.position))) {
            (mass, push, at) = (mass + m, push + v * m, at + p * m);
        }
        let at = at / mass.max(f64::MIN_POSITIVE);
        if let Some((m, v)) = held.and_then(|(b, m)| Some((m, world.velocity(b)?.0))) {
            (mass, push) = (mass + m, push + v * m);
        }
        let velocity = push / mass.max(f64::MIN_POSITIVE);
        let faces = person.facing();
        let body = Reduced::on_legs(world, person.layout(), (Kilograms::new(mass), at, velocity), group)?;
        let ankles = [Joint::AnkleLeft, Joint::AnkleRight].map(|j| person.ankle(world, j).unwrap_or(at));
        let ahead = (ankles[0] - ankles[1]).dot(faces) >= 0.0;
        for b in bodies(person).chain(carry).collect::<Vec<_>>() {
            world.remove_body(b);
        }
        let speed = velocity.with_y(0.0).length();
        let heading = det::atan2(-faces.z, faces.x);
        let phase = if ahead { 0.0 } else { 0.5 };
        Ok(Self { body, heading, phase, speed, moved: None, foreseen: None, shoved: DVec3::ZERO })
    }

    /// Takes them out of `world` and puts a full body of `layout` there, standing where they did on `ground` and moving as they did, in collision
    /// group `group`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn made_whole(
        &self,
        world: &mut World,
        layout: Layout,
        ground: &impl Ground,
        group: u32,
    ) -> Result<Person, SpawnError> {
        let (position, _) = self.body.state(world, ground).ok_or(SpawnError::Body)?;
        let (velocity, _) = world.velocity(self.body.body).ok_or(SpawnError::Body)?;
        self.body.remove(world);
        let h = Handoff { position, velocity, heading: -self.heading, phase: self.phase };
        spawn_full(world, layout, &h, velocity, ground, group)
    }

    /// Has them go at `velocity` over what they stand on for the next step of `world`, facing `faces`.
    pub fn go(&mut self, world: &mut World, (velocity, faces): (DVec3, DVec3), on: &Footing) {
        let (Some((v, _)), Some(pose)) = (world.velocity(self.body.body), world.pose(self.body.body)) else { return };
        let h = world.settings().step.value();
        if let Some(foreseen) = self.foreseen {
            self.shoved += (v - foreseen).with_y(0.0) - self.shoved * det::min(FORGETS * h, 1.0);
        }
        // The legs: `F = m (g + ω² (e − h u) − 2 ω u) / (1 + h (2 ω + h ω²))`, `e` what they lack of their height and `u` how fast they rise, as an
        // implicit step of the spring and the damper on the mass alone gives it.
        let mass = self.body.mass();
        let g = kn_person_balance::lipm::G;
        // What they stand on carries them with it as it gathers speed.
        let gathers = self.moved.replace(on.moves).map_or(DVec3::ZERO, |was| (on.moves - was) / h);
        let (lacks, rises) = (on.height + self.body.height - pose.position.y, v.y - on.moves.y);
        let asks = g + gathers.y + RISES * RISES * (lacks - h * rises) - 2.0 * RISES * rises;
        let bears = if lacks > -REACHES { mass * asks / (1.0 + h * RISES * (2.0 + h * RISES)) } else { 0.0 };
        let bears = bears.clamp(0.0, PUSHES * mass * g);
        // Their stride, and what it takes to go with what they stand on.
        let most = on.grip * bears;
        let along = self.body.stride(v, on.moves + velocity.with_y(0.0), most) + gathers.with_y(0.0) * mass;
        let along = along * (most / along.length().max(most).max(f64::MIN_POSITIVE));
        self.body.hold_upright(world);
        let push = along + DVec3::Y * bears;
        world.apply_force(self.body.body, push, pose.position);
        if let Some(on_body) = on.on {
            world.apply_force(on_body, -push, pose.position.with_y(on.height));
        }
        self.foreseen = Some(v + along * (h / mass));
        // What is seen of them.
        self.heading = det::atan2(-faces.z, faces.x);
        self.speed = (v - on.moves).with_y(0.0).length();
        if self.speed > 0.1 {
            let cadence = Cadence::at(MetersPerSecond::new(self.speed), kn_units::Meters::new(self.body.height * TALL));
            let cycle = 2.0 * cadence.time.value();
            self.phase = if cycle > 0.0 { (self.phase + h / cycle).fract() } else { self.phase };
        }
    }

    /// Whether others have pushed them so hard that they are to be made whole again.
    #[must_use]
    pub fn is_shoved(&self) -> bool {
        self.shoved.length() > SHOVED
    }

    /// Their centre of mass, and its velocity.
    #[must_use]
    pub fn centre(&self, world: &World) -> Option<(DVec3, DVec3)> {
        Some((world.pose(self.body.body)?.position, world.velocity(self.body.body)?.0))
    }

    /// Their one body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.body.body
    }

    /// Moves them by `shift`, to stand still there.
    pub fn put(&mut self, world: &mut World, shift: DVec3) {
        if let Some(pose) = world.pose(self.body.body) {
            let to = Pose { position: pose.position + shift, ..pose };
            let _ = world.teleport(self.body.body, to, DVec3::ZERO, DVec3::ZERO);
        }
        (self.moved, self.foreseen) = (None, None);
    }

    /// Takes them out of `world`.
    pub fn remove(&self, world: &mut World) {
        self.body.remove(world);
    }

    /// Their segments as they are seen, those of `layout`, on ground of height `ground` under them: each one's shape and pose, by
    /// [`Segment::index`], their arms before them where they `carry` something. The legs swing as measured on people at their own pace (Winter,
    /// *Biomechanics and Motor Control of Human Movement*, 4th ed., 2009, appendix A; fitted by eye), less far the slower they go, and the
    /// lower foot stands on the ground.
    #[must_use]
    pub fn figure(&self, world: &World, layout: &Layout, ground: f64, carry: bool) -> Option<[(Shape, Pose); 15]> {
        let at = world.pose(self.body.body)?.position;
        let turn = DQuat::from_rotation_y(self.heading);
        let (standing, leaned) = stands(layout, Pose::at(DVec3::ZERO), DVec3::Y);
        let swing = det::min(self.speed / NATURAL, 1.2);
        let bump = |phase: f64, at: f64, wide: f64| {
            let off = (phase - at + 0.5).rem_euclid(1.0) - 0.5;
            det::exp(-0.5 * (off / wide) * (off / wide))
        };
        let mut offsets = [DQuat::IDENTITY; 14];
        let mut put = |joint: Joint, bend: f64| {
            if let Some(slot) = offsets.get_mut(joint.index()) {
                *slot = DQuat::from_rotation_z(bend);
            }
        };
        let legs = [
            (0.0, [Joint::HipLeft, Joint::KneeLeft, Joint::AnkleLeft], [Joint::ShoulderLeft, Joint::ElbowLeft]),
            (0.5, [Joint::HipRight, Joint::KneeRight, Joint::AnkleRight], [Joint::ShoulderRight, Joint::ElbowRight]),
        ];
        for (behind, [hip, knee, ankle], [shoulder, elbow]) in legs {
            let phase = (self.phase + behind).fract();
            let thigh = swing * (0.17 + 0.35 * det::cos(TAU * (phase + 0.05)));
            let shank = swing * (0.05 + 0.25 * bump(phase, 0.14, 0.07) + 1.0 * bump(phase, 0.73, 0.1));
            put(hip, thigh);
            put(knee, -shank);
            put(ankle, (shank - thigh).clamp(-0.35, 0.25));
            let (arm, forearm) = if carry { (0.3, 1.2) } else { (-0.35 * swing * det::cos(TAU * phase), 0.3 * swing) };
            put(shoulder, arm);
            put(elbow, forearm);
        }
        let pelvis = standing.get(Segment::Pelvis.index()).copied()?;
        let start = Start { offsets, pelvis, moving: [DVec3::ZERO; 3] };
        let poses = start.poses(layout, &leaned, &standing);
        // Let down until the lower foot stands where it stood.
        let foot = |all: &[Pose; 15]| {
            let feet =
                [Segment::FootLeft, Segment::FootRight].map(|s| all.get(s.index()).map_or(0.0, |p| p.position.y));
            det::min(feet[0], feet[1])
        };
        let down = foot(&standing) - foot(&poses);
        // Their centre of mass where the body is, their feet on the ground.
        let weighs = layout.segments.iter().map(|s| s.mass.value());
        let over =
            poses.iter().zip(weighs).fold((DVec3::ZERO, 0.0), |(p, m), (pose, w)| (p + pose.position * w, m + w));
        let shift = (-over.0 / over.1.max(f64::MIN_POSITIVE)).with_y(down);
        let mut all = layout.segments.map(|s| (s.shape, Pose::at(DVec3::ZERO)));
        for (slot, pose) in all.iter_mut().zip(poses) {
            let position = at.with_y(ground) + turn * (pose.position + shift);
            slot.1 = Pose { position, rotation: turn * pose.rotation };
        }
        Some(all)
    }
}

/// A standing person's stature over the height of their centre of mass (Winter 2009, table 4.1: 0.553 to 0.56 of it).
const TALL: f64 = 1.8;
