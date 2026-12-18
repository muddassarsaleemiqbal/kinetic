//! Standing still: every joint held at rest, and the ankles' torques from the capture point (§2.1).
//!
//! Standing, the body is a stiff pendulum on its ankles, and the ankles move the centre of pressure under the soles
//! to bring the capture point to the quiet-stance point 4 cm ahead of them (`docs/decisions.md` §341). The torques
//! are set outright, between each shank and the ground under its foot ([`crate::hold`]), and low-passed: a spring on
//! the shank's angle, tried first, overshot the lean and tipped the body onto its toes. On a slope the feet lie on the
//! ground and the legs stand upright; the weight's line is vertical, so the same law holds with the soles' reach
//! measured across the ground.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::hold::Posture;
use crate::rig::Person;
use crate::statics::Support;

/// The capture point's tracking gain (§2.1).
const GAIN: f64 = 2.0;
/// The ankle torques' low-pass corner, Hz: estimate (`docs/decisions.md` §345).
const SMOOTHING: f64 = 8.0;

impl Person {
    /// The posture that stands still, facing `heading` (a horizontal unit vector, world): every joint at rest, and
    /// the ankles' torques from the capture point.
    ///
    /// The centre of pressure asked for is §2.1's `p = ξ + k (ξ − ξ_ref)`, k = 2, with `ξ_ref` the quiet-stance point
    /// `lead` ahead of the ankles, along `heading`, clamped to the soles' reach; each foot carries half the weight
    /// through it, so its ankle's torque is `(m g / 2) ŷ × (p − a)` on the flexion axis. The capture point then
    /// returns to `ξ_ref` at `ω k` per second, and the body stands still over it.
    #[must_use]
    pub fn standing_posture(&mut self, world: &World, heading: DVec3) -> Posture {
        let stance = Stance::of(&self.layout);
        let heading = DVec3::new(heading.x, 0.0, heading.z).normalize_or(DVec3::X);
        let (Some(ankles), (com, vel)) = (self.ankles(world), self.centre_above_ankles(world)) else {
            return Posture::default();
        };
        let omega = kn_person_balance::lipm::omega(G, com.y - ankles.y);
        let xi = (com.x - ankles.x + vel.x / omega) * heading.x + (com.z - ankles.z + vel.z / omega) * heading.z;
        let (heel, toe) = self.reach_along(world, heading);
        let target = stance.lead.value();
        let p = det::clamp(xi + GAIN * (xi - target), heel, toe);
        let half = 0.5 * stance.mass.value() * G;
        let torque = |j: Joint| {
            let a = self.ankle(world, j)?;
            let shank = self.body(j.parent()).and_then(|b| world.pose(b))?;
            let _ = shank;
            // Each foot's centre of pressure sits level with its own ankle across the body, `p` along it; the
            // ground's push there turns the shank about the ankle by `d × (N ŷ)`.
            let d = heading * (p + (ankles - a).dot(heading));
            Some(d.cross(DVec3::Y * half))
        };
        let soles = [Segment::FootLeft, Segment::FootRight].map(|f| self.sole_support(world, f, &stance, 0.5));
        let asked = [torque(Joint::AnkleLeft), torque(Joint::AnkleRight)];
        // Low-passed at 8 Hz, so a step's change of torque never rings the foot on its contact.
        let k = 1.0 - det::exp(-core::f64::consts::TAU * SMOOTHING * world.settings().step.value());
        let mut out = [None; 2];
        for ((o, last), a) in out.iter_mut().zip(self.ankle_torques.iter_mut()).zip(asked) {
            if let Some(a) = a {
                *last += (a - *last) * k;
                *o = Some(*last);
            }
        }
        let feet = [Joint::AnkleLeft, Joint::AnkleRight].map(|j| {
            let a = self.ankle(world, j)?;
            let at = a + heading * (p + (ankles - a).dot(heading));
            Some(Support { at, load: half })
        });
        Posture { soles, ankle_torques: out, feet, ..Posture::default() }
    }

    /// How far behind and ahead of the ankles' midpoint, along `heading`, the soles' functional reach goes: the
    /// nearer of the two feet each way.
    fn reach_along(&self, world: &World, heading: DVec3) -> (f64, f64) {
        let stance = Stance::of(&self.layout);
        let mid = self.ankles(world).unwrap_or(DVec3::ZERO);
        let (mut heel, mut toe) = (f64::NEG_INFINITY, f64::INFINITY);
        for (foot, ankle) in [(Segment::FootLeft, Joint::AnkleLeft), (Segment::FootRight, Joint::AnkleRight)] {
            let (Some(pose), Some(a)) = (self.body(foot).and_then(|b| world.pose(b)), self.ankle(world, ankle)) else {
                continue;
            };
            let forward = pose.rotation * DVec3::X;
            let along = |d: f64| (a + forward * d - mid).dot(heading);
            heel = det::max(heel, along(-stance.foot.behind.value()));
            toe = det::min(toe, along(stance.foot.ahead.value()));
        }
        if heel <= toe { (heel, toe) } else { (0.0, 0.0) }
    }

    /// The ankle `joint`'s centre, world.
    #[must_use]
    pub fn ankle(&self, world: &World, joint: Joint) -> Option<DVec3> {
        let place = self.layout.joint(joint)?;
        let shank = world.pose(self.body(joint.parent())?)?;
        let standing = self.layout.segment(joint.parent())?;
        Some(shank.position + shank.rotation * (standing.rotation.inverse() * (place.anchor - standing.centre)))
    }

    /// The torque the `foot`'s sole can carry about its ankle bearing `share` of the weight: the weight's part
    /// along the sole's normal times the reach to the heel (toes up), to the toe (toes down) and to the side.
    #[must_use]
    pub fn sole_support(&self, world: &World, foot: Segment, stance: &Stance, share: f64) -> Option<[f64; 3]> {
        let pose = world.pose(self.body(foot)?)?;
        let along = det::max((pose.rotation * DVec3::Y).y, 0.0);
        let load = share * stance.mass.value() * kn_person_balance::lipm::G * along;
        let reach = stance.foot;
        Some([load * reach.behind.value(), load * reach.ahead.value(), load * 0.5 * 0.8 * stance.sole_width.value()])
    }

    /// The pelvis's position, world.
    #[must_use]
    pub fn pelvis(&self, world: &World) -> Option<DVec3> {
        self.body(Segment::Pelvis).and_then(|b| world.pose(b)).map(|p| p.position)
    }

    /// The ankles' midpoint, world.
    #[must_use]
    pub fn ankles(&self, world: &World) -> Option<DVec3> {
        Some((self.ankle(world, Joint::AnkleLeft)? + self.ankle(world, Joint::AnkleRight)?) * 0.5)
    }
}
