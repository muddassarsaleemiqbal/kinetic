//! Standing still: every joint held at rest, the ankles' torques from the capture point, and the hips' pike when the
//! ankles cannot hold it (§2.1).
//!
//! Standing, the body is a stiff pendulum on its ankles, and the ankles move the centre of pressure under the soles
//! to bring the capture point to the quiet-stance point 4 cm ahead of them (`docs/decisions.md` §341). Across the
//! heading the same law shares the weight between the feet, bringing the capture point over the ankles' midpoint
//! (§375). The torques are set outright, between each shank and the ground under its foot ([`crate::hold`]), and
//! low-passed: a spring on the shank's angle, tried first, overshot the lean and tipped the body onto its toes. On a
//! slope the feet lie on the ground and the legs stand upright; the weight's line is vertical, so the same law holds
//! with the soles' reach measured across the ground.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::hold::Posture;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::Gait;

/// The share of the weight the swing foot is pressed with while a step is called (estimate, §361).
const ANTICIPATION: f64 = 0.8;
/// How far out past its ankle, over the sole's width, a foot's centre of pressure may go across the heading: the
/// swing's 0.4 (estimate, §361).
pub(crate) const SIDE_REACH: f64 = 0.4;
/// The capture point's tracking gain (§2.1).
const GAIN: f64 = 2.0;
/// The ankle torques' low-pass corner, Hz: estimate (`docs/decisions.md` §345).
pub(crate) const SMOOTHING: f64 = 8.0;
/// How far the hips flex in the hip strategy, degrees: estimate, past §2.1's low end of 40° (`docs/decisions.md`
/// §346).
const PIKE: f64 = 60.0;
/// How long the hips hold the pike, s: estimate (§346).
const PIKE_TIME: f64 = 0.25;

impl Person {
    /// The posture that keeps the person on their feet, facing `heading` (a horizontal unit vector, world): standing
    /// still on both feet, the hips piking when the ankles cannot hold the capture point, and a capture step when
    /// the hips cannot either ([`crate::step`]). Moves the step on by one step of the world.
    #[must_use]
    pub fn standing_posture(&mut self, world: &World, heading: DVec3) -> Posture {
        let heading = DVec3::new(heading.x, 0.0, heading.z).normalize_or(DVec3::X);
        self.read_support(world);
        match self.gait {
            Gait::Standing => {
                let (mut posture, xi, heel, toe) = self.both_feet(world, heading);
                let margin = Stance::of(&self.layout).hip_margin();
                if self.stepping && (xi > toe + margin || xi < heel - margin) {
                    self.call_step(world, heading);
                    return posture;
                }
                let pike = self.pike(xi, heel, toe, world.settings().step.value());
                for j in [Joint::HipLeft, Joint::HipRight] {
                    if let (Some(o), Some(axes)) = (posture.offsets.get_mut(j.index()), self.axes.get(j.index())) {
                        *o = DQuat::from_axis_angle(axes[0], pike);
                    }
                }
                posture
            }
            Gait::Reacting { side, left } => {
                let (mut posture, ..) = self.both_feet(world, heading);
                // The anticipatory shift: the legs press the swing foot harder, so the ground's push moves the body
                // toward the stance foot before the swing foot lifts.
                let weight = Stance::of(&self.layout).mass.value() * G;
                for (i, f) in posture.feet.iter_mut().enumerate() {
                    if let Some(f) = f {
                        f.load = weight * if i == side { ANTICIPATION } else { 1.0 - ANTICIPATION };
                    }
                }
                for j in [Joint::HipLeft, Joint::HipRight] {
                    if let (Some(o), Some(u)) = (posture.offsets.get_mut(j.index()), self.pelvis_upright(world, j)) {
                        *o = u;
                    }
                }
                if left <= 1 {
                    self.lift(world, side, heading, None);
                } else {
                    self.gait = Gait::Reacting { side, left: left - 1 };
                }
                posture
            }
            Gait::Swinging(_) => self.swing_posture(world, heading),
        }
    }

    /// Standing on both feet, every joint at rest, the ankles' torques from the capture point; with the capture
    /// point's equilibrium on the support (`ξ − a_ff/ω²`, the capture point itself on a still one) along the heading
    /// from the ankles' midpoint, and the soles' reach behind and ahead.
    ///
    /// The centre of pressure asked for is §2.1's `p = ξ + k (ξ − ξ_ref)`, k = 2, with `ξ_ref` the quiet-stance point
    /// `lead` ahead of the ankles, along `heading`, clamped to the soles' reach; each foot carries half the weight
    /// through it, so its ankle's torque is `(m g / 2) ŷ × (p − a)` on the flexion axis. The capture point then
    /// returns to `ξ_ref` at `ω k` per second, and the body stands still over it.
    fn both_feet(&mut self, world: &World, heading: DVec3) -> (Posture, f64, f64, f64) {
        let stance = Stance::of(&self.layout);
        let (Some(ankles), (com, vel)) = (self.ankles(world), self.centre_above_ankles(world)) else {
            return (Posture::default(), 0.0, 0.0, 0.0);
        };
        let omega = kn_person_balance::lipm::omega(G, com.y - ankles.y);
        let rel = vel - self.support.velocity;
        let xi = (com.x - ankles.x + rel.x / omega) * heading.x + (com.z - ankles.z + rel.z / omega) * heading.z;
        let (heel, toe) = self.reach_along(world, heading);
        // On a support that accelerates, the lean over the resting centre of pressure: `ξ* = x_rest + a_ff / ω²`,
        // and the law `p = ξ − a_ff/ω² − ξ̇*/ω + k (ξ − ξ*)` (§342).
        let dt = world.settings().step.value();
        let shift = self.support.feed.dot(heading) / (omega * omega);
        let rate = if dt > 0.0 { (shift - self.support.shift) / dt } else { 0.0 };
        self.support.shift = shift;
        let target = stance.lead.value() + shift;
        let p = det::clamp(xi - shift - rate / omega + GAIN * (xi - target), heel, toe);
        let (shares, offsets) = self.across_feet(world, heading, (ankles, com, rel, omega));
        let weight = stance.mass.value() * G;
        let ankle = [self.ankle(world, Joint::AnkleLeft), self.ankle(world, Joint::AnkleRight)];
        let across = DVec3::Y.cross(heading);
        // Each foot's centre of pressure: `p` along the heading from the ankles' midpoint, and across, under its own
        // ankle or past it toward the side the law leans to; the ground's push there turns the shank about the ankle
        // by `d × (N ŷ)`.
        let cop = |i: usize| {
            let a = ankle.get(i).copied().flatten()?;
            let d = heading * (p + (ankles - a).dot(heading)) + across * offsets.get(i).copied().unwrap_or(0.0);
            Some((a, d, weight * shares.get(i).copied().unwrap_or(0.5)))
        };
        let soles = [Segment::FootLeft, Segment::FootRight].map(|f| self.sole_support(world, f, &stance, 0.5));
        let asked = [cop(0).map(|(_, d, n)| d.cross(DVec3::Y * n)), cop(1).map(|(_, d, n)| d.cross(DVec3::Y * n))];
        // Low-passed at 8 Hz, so a step's change of torque never rings the foot on its contact.
        let k = 1.0 - det::exp(-core::f64::consts::TAU * SMOOTHING * dt);
        let mut out = [None; 2];
        for ((o, last), a) in out.iter_mut().zip(self.ankle_torques.iter_mut()).zip(asked) {
            if let Some(a) = a {
                let last = last.get_or_insert(a);
                *last += (a - *last) * k;
                *o = Some(*last);
            }
        }
        let feet = [
            cop(0).map(|(a, d, load)| Support { at: a + d, load }),
            cop(1).map(|(a, d, load)| Support { at: a + d, load }),
        ];
        (Posture { soles, ankle_torques: out, feet, ..Posture::default() }, xi - shift, heel, toe)
    }

    /// The law across the heading on both feet (§2.1, its sideways half): the centre of pressure that brings the
    /// capture point back over the ankles' midpoint (on an accelerating support, over its equilibrium `a_ff/ω²` to
    /// the side), clamped to the reach of the soles. Between the ankles it is made by sharing the weight between the
    /// feet, each foot's centre of pressure under its own ankle; past one ankle that foot carries it all, its centre
    /// of pressure out toward its edge (§375). Each foot's share of the weight and its centre of pressure's offset
    /// across, left then right.
    fn across_feet(
        &mut self,
        world: &World,
        heading: DVec3,
        (mid, com, rel, omega): (DVec3, DVec3, DVec3, f64),
    ) -> ([f64; 2], [f64; 2]) {
        let stance = Stance::of(&self.layout);
        let across = DVec3::Y.cross(heading);
        let dt = world.settings().step.value();
        let lateral = (com - mid).dot(across) + rel.dot(across) / omega;
        let shift = self.support.feed.dot(across) / (omega * omega);
        let rate = if dt > 0.0 { (shift - self.support.shift_across) / dt } else { 0.0 };
        self.support.shift_across = shift;
        let place =
            [Joint::AnkleLeft, Joint::AnkleRight].map(|j| self.ankle(world, j).map_or(0.0, |a| (a - mid).dot(across)));
        let [left, right] = place;
        let side = SIDE_REACH * stance.sole_width.value();
        let (low, high) = (det::min(left, right), det::max(left, right));
        let p = det::clamp(lateral - shift - rate / omega + GAIN * (lateral - shift), low - side, high + side);
        let span = left - right;
        let w_left = if span.abs() > 1e-6 { det::clamp((p - right) / span, 0.0, 1.0) } else { 0.5 };
        let past = p - det::clamp(p, low, high);
        let offsets = [if w_left >= 1.0 { past } else { 0.0 }, if w_left <= 0.0 { past } else { 0.0 }];
        ([w_left, 1.0 - w_left], offsets)
    }

    /// The hip strategy (§2.1, Pratt et al. 2006's flywheel): once the capture point leaves the soles' reach, the
    /// hips flex toward it (the trunk pikes over a forward push, arches back from a backward one) by [`PIKE`] for
    /// [`PIKE_TIME`], then return to rest over as long again before they may pike again. The drives' strength
    /// clamps the hips' torque, so the pike is §2.1's bang-bang flywheel. The flexion angle this step, rad.
    fn pike(&mut self, xi: f64, heel: f64, toe: f64, step: f64) -> f64 {
        let (sign, left) = self.pike;
        if left > 0.0 {
            self.pike = (sign, left - step);
            return if left > PIKE_TIME { sign * PIKE.to_radians() } else { 0.0 };
        }
        let out = if xi > toe {
            1.0
        } else if xi < heel {
            -1.0
        } else {
            0.0
        };
        if out == 0.0 {
            return 0.0;
        }
        self.pike = (out, 2.0 * PIKE_TIME - step);
        out * PIKE.to_radians()
    }

    /// How far behind and ahead of the ankles' midpoint, along `heading`, the soles' functional reach goes: the
    /// nearer of the two feet each way.
    pub(crate) fn reach_along(&self, world: &World, heading: DVec3) -> (f64, f64) {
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
