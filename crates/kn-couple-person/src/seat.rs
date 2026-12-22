//! Sitting down onto a seat and sitting with relaxed legs (`person-motion-interaction.md` §3.1, step 3; PER-11 (a);
//! `docs/decisions.md` §449).
//!
//! - **Sitting down.** From standing, the hips and knees flex together to the seated angles over the sit's course,
//!   the shanks kept upright over level feet, so the pelvis goes back and down onto a seat behind the calves; the trunk
//!   leans forward on the way (most at the middle) to keep the weight over the feet until the seat takes it, as people
//!   do sitting down (the reverse of rising from a chair, Schenkman et al. 1990). The legs carry the body down: the
//!   feet share the weight at the ankles for the drives' static torques.
//! - **Seated.** The legs hold their own shape only (the swing's gains, tuned to the leg alone, §361) and lean on the
//!   floor: each foot is fed the weight of its shank and foot and half its thigh, the rest of the thigh resting on
//!   the cushion, so the drives neither lift the legs off the floor nor press them into it. The trunk leans back onto
//!   the backrest by the recline asked.
//!
//! The legs and trunk are held to the pelvis as if it stood upright (as a climber's are, §447), so the pelvis keeps
//! its place between them.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::hold::Posture;
use crate::leg::{Bend, Leg};
use crate::rig::Person;
use crate::statics::Support;
use crate::step::flat;

/// The seated hip flexion, rad: thighs level (90°).
const HIP: f64 = core::f64::consts::FRAC_PI_2;
/// The seated knee flexion, rad: shanks upright under level thighs (90°).
const KNEE: f64 = core::f64::consts::FRAC_PI_2;
/// The shoulders' flexion once seated, rad (estimate, §449): the upper arms 30° forward of hanging.
const SHOULDER: f64 = 0.52;
/// The elbows' flexion once seated, rad (estimate, §449): the forearms over the thighs.
const ELBOW: f64 = 1.05;
/// How stiffly seated legs hold their shape, over a standing leg's springs: a quarter, so feet that stand a few
/// centimetres off neither prop the thighs up nor hang from them (estimate, §587).
const RESTING: f64 = 0.25;
/// The trunk's forward lean at the middle of sitting down, rad (estimate, §449): about 30°, the trunk flexion of
/// rising from a chair at seat-off (Schenkman et al. 1990, the figure from memory).
const FORWARD: f64 = 0.5;

impl Person {
    /// The posture `share` of the way from standing (0) to seated (1), the trunk at last reclined `recline` rad back
    /// from upright. Below 1 the legs carry the body ([`Self::seated_posture`] is the posture once seated).
    #[must_use]
    pub fn sitting_posture(&self, world: &World, share: f64, recline: f64) -> Posture {
        let s = det::clamp(share, 0.0, 1.0);
        let lean = FORWARD * det::sin(core::f64::consts::PI * s) - recline * s;
        let mut posture = self.seat_shape(s, lean);
        let weight = Stance::of(&self.layout).mass.value() * G;
        // Each foot bears what the body's place between them puts on it.
        let left = self.over_left(world);
        for (slot, (ankle, share)) in
            posture.feet.iter_mut().zip([(Joint::AnkleLeft, left), (Joint::AnkleRight, 1.0 - left)])
        {
            *slot = self.ankle(world, ankle).map(|at| Support::up(at, share * weight));
        }
        posture
    }

    /// How far the centre of mass stands from the right ankle to the left, 0 to 1.
    fn over_left(&self, world: &World) -> f64 {
        let (Some(l), Some(r)) = (self.ankle(world, Joint::AnkleLeft), self.ankle(world, Joint::AnkleRight)) else {
            return 0.5;
        };
        let apart = flat(l - r);
        let (c, _) = self.centre_of_mass(world);
        let span = apart.length_squared();
        if span > 0.0 { det::clamp((c - r).dot(apart) / span, 0.0, 1.0) } else { 0.5 }
    }

    /// The seated posture with relaxed legs, the trunk reclined `recline` rad back from upright.
    #[must_use]
    pub fn seated_posture(&self, world: &World, recline: f64) -> Posture {
        let mut posture = self.seat_shape(1.0, -recline);
        posture.free = [true, true];
        posture.yielding = [Some((RESTING, 1.0)); 2];
        for (slot, (ankle, leg)) in posture.feet.iter_mut().zip([
            (Joint::AnkleLeft, [Segment::ShankLeft, Segment::FootLeft, Segment::ThighLeft]),
            (Joint::AnkleRight, [Segment::ShankRight, Segment::FootRight, Segment::ThighRight]),
        ]) {
            let [shank, foot, thigh] = leg.map(|s| self.layout.segment(s).map_or(0.0, |b| b.mass.value()));
            *slot = self.ankle(world, ankle).map(|at| Support::up(at, (shank + foot + 0.5 * thigh) * G));
        }
        posture
    }

    /// The hips and knees `share` of the way to seated, the feet level under upright shanks, the trunk leaned
    /// `lean` rad forward of upright (back if negative), all held to the pelvis as if it stood upright.
    fn seat_shape(&self, share: f64, lean: f64) -> Posture {
        let mut posture = Posture::default();
        for side in 0..2 {
            let leg = Leg::of(side);
            let bend = Bend { hip: share * HIP, knee: share * KNEE, out: 0.0 };
            let Some((hip, knee)) = self.bend_offsets_from(leg, bend, self.upright) else { continue };
            let level = self.spawned.get(leg.foot.index()).copied().unwrap_or(DQuat::IDENTITY);
            let ankle = self.foot_offset_from(leg, self.upright, hip, knee, level);
            for (joint, offset) in [(leg.hip, Some(hip)), (leg.knee, Some(knee)), (leg.ankle, ankle)] {
                if let (Some(o), Some(q)) = (posture.offsets.get_mut(joint.index()), offset) {
                    *o = q;
                }
            }
        }
        // Forward is toward the heading at the spawn; the lean turns the trunk about the body's right.
        let rest = self.layout.segment(Segment::Pelvis).map_or(DQuat::IDENTITY, |p| p.rotation);
        let right = (self.upright * (rest.inverse() * DVec3::X)).cross(DVec3::Y).normalize_or(DVec3::Z);
        let turn = DQuat::from_axis_angle(right, -lean);
        if let Some(o) = posture.offsets.get_mut(Joint::Lumbar.index()) {
            *o = self.upright.inverse() * turn * self.upright;
        }
        // The arms brought forward over the thighs, the hands in the lap, as they come once seated.
        for (joint, angle) in [
            (Joint::ShoulderLeft, SHOULDER),
            (Joint::ShoulderRight, SHOULDER),
            (Joint::ElbowLeft, ELBOW),
            (Joint::ElbowRight, ELBOW),
        ] {
            let parent = self.spawned.get(joint.parent().index()).copied().unwrap_or(DQuat::IDENTITY);
            if let Some(o) = posture.offsets.get_mut(joint.index()) {
                *o = parent.inverse() * DQuat::from_axis_angle(right, -share * angle) * parent;
            }
        }
        posture
    }
}
