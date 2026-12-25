//! How a lunge starts: a high step's landing, a long step's out of a deep lean, or a rise from hands and feet.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_body::{Joint, Segment};
use kn_person_motion::gait::SwingPath;
use kn_person_motion::gait::swing::HIGH_FACE;
use kn_physics::World;

use super::{Kind, Lunge, Phase};
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, flat};
use crate::water::AFLOAT;

/// The least a deep step's foot lands ahead of the other for its landing to be a lunge, m (estimate,
/// `docs/decisions.md` §583).
const AHEAD: f64 = 0.2;
/// The speed to the right past which a rise steps up with the left foot, m/s (estimate, §711).
const DRIFTS: f64 = 0.1;

impl Person {
    /// A lunge of `kind` on foot `front`, from the body as it stands.
    fn lunge(&self, world: &World, (kind, phase): (Kind, Phase), front: usize, foot: DVec3, lean: f64) -> Lunge {
        let (c, v) = self.centre_of_mass(world);
        Lunge {
            kind,
            phase,
            front,
            foot,
            from: c,
            rear: self.ankle(world, Leg::of(1 - front).ankle).unwrap_or(foot),
            at: c,
            going: v - self.support.velocity,
            lean,
            path: None,
            wrists: [None; 2],
            place: None,
            t: 0.0,
            stood: 0.0,
        }
    }

    /// The pelvis's forward lean along `heading`, rad: past π/2 with the hips over the shoulders, and on past π rather than
    /// round to −π, so a body folded down onto its hands comes back up the way it went.
    fn leaning(&self, world: &World, heading: DVec3) -> f64 {
        let pelvis = self.body(Segment::Pelvis).and_then(|b| world.pose(b)).map_or(self.upright, |p| p.rotation);
        let up = pelvis * self.upright.inverse() * DVec3::Y;
        let lean = det::atan2(up.dot(heading), up.y);
        if lean < -core::f64::consts::FRAC_PI_2 { lean + core::f64::consts::TAU } else { lean }
    }

    /// The lunge a walking step's touchdown on foot `front` starts, if it landed a face higher than [`HIGH_FACE`] over
    /// the other.
    pub(crate) fn mounting(&self, world: &World, front: usize) -> Option<Lunge> {
        let rise = self.ground_height(world, front) - self.ground_height(world, 1 - front);
        let foot = self.ankle(world, Leg::of(front).ankle)?;
        let lean = self.walk.map_or(0.0, |w| w.lean);
        (rise > HIGH_FACE).then(|| self.lunge(world, (Kind::Step, Phase::Both), front, foot, lean))
    }

    /// The lunge of `kind` a deep capture step's touchdown on foot `front` starts, if it landed well ahead of the other.
    pub(crate) fn catching(&self, world: &World, front: usize, kind: Kind) -> Option<Lunge> {
        let heading = self.facing();
        let foot = self.ankle(world, Leg::of(front).ankle)?;
        let rear = self.ankle(world, Leg::of(1 - front).ankle)?;
        let lean = self.leaning(world, heading);
        ((foot - rear).dot(heading) > AHEAD).then(|| self.lunge(world, (kind, Phase::Both), front, foot, lean))
    }

    /// The standing step of the other foot to `place`, its ankle's, the weight carried over foot `stays`.
    pub(crate) fn shifting(&self, world: &World, stays: usize, place: DVec3) -> Option<Lunge> {
        let foot = self.ankle(world, Leg::of(stays).ankle)?;
        let kind = if self.on_ice() { Kind::Careful } else { Kind::Shift };
        let lunge = self.lunge(world, (kind, Phase::Both), stays, foot, 0.0);
        Some(Lunge { place: Some(place), ..lunge })
    }

    /// The rise from hands and feet: a foot steps up under the body along `heading`, the hands planted where they are. It
    /// is the right foot, or the left where the body drifts to the right, so it comes to stand over the rear one's side.
    pub(crate) fn rising(&self, world: &World, heading: DVec3) -> Option<Lunge> {
        let across = DVec3::Y.cross(heading);
        let (c, v) = self.centre_of_mass(world);
        let front = usize::from((v - self.support.velocity).dot(across) > -DRIFTS);
        let (rear, side) = (Leg::of(1 - front), if front == 0 { 1.0 } else { -1.0 });
        let kind = self.rises_as(world);
        let [ahead, inward] = self.tuned(kind).step;
        let sole = self.sole_plan();
        // The ground, under the rear toes.
        let foot = world.pose(self.body(rear.foot)?)?.rotation;
        let toe = self.ankle(world, rear.ankle)? + foot * DVec3::new(sole.toe.value(), -sole.ankle.value(), 0.0);
        // Water that carries the body lets that foot off the ground (§962).
        let toe = if self.gravity(world) < AFLOAT * G { toe.with_y(self.lies_at(toe)) } else { toe };
        let ground = |x: f64, z: f64| self.on_slope(kind, toe, DVec3::new(x, toe.y, z)).y;
        let hip = self.anchor(world, Leg::of(front).hip)?;
        let to = flat(c) + heading * ahead + across * ((hip - c).dot(across) - side * inward);
        let to = to.with_y(ground(to.x, to.z) + sole.ankle.value());
        let from = self.ankle(world, Leg::of(front).ankle)?;
        let path = SwingPath::over(from, to, heading, &sole, &ground);
        let lunge = self.lunge(world, (kind, Phase::Reach(0.0)), front, to, self.leaning(world, heading));
        let wrists = [Joint::WristLeft, Joint::WristRight].map(|j| self.anchor(world, j));
        Some(Lunge { path: Some(path), wrists, ..lunge })
    }

    /// Whether the person is coming up over one foot: a high step's mount, a rise from the ground or a deep landing.
    #[must_use]
    pub fn is_lunging(&self) -> bool {
        matches!(self.gait, Gait::Lunging(_))
    }
}
