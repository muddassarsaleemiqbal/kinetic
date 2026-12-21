//! Standing on uneven ground: each foot's leg reaching its own ground, the pelvis lowered for the lower foot
//! (`person-motion-interaction.md` §2.1, steps 3 and 4; `kn-person-motion`'s `foot`).
//!
//! The standing law (`crate::stand`) holds every leg at rest, straight, so with one foot over lower ground than the
//! other, that foot hangs and the body leans over the other. On uneven ground the hips and knees are instead set by
//! the leg's two-link solution (`crate::leg`) to put each ankle at its own ground's height, from hips as they would
//! stand with the higher leg straight, lowered by `kn-person-motion`'s pelvis drop, so neither leg stretches past
//! its reach and both feet keep their contact. The ankles' balance law is unchanged. The hips' targets are set from the
//! pelvis turned on by part of its turn from the heading, so the hips turn it back (`docs/decisions.md` §469).

use kn_math::{DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_person_motion::foot::pelvis_drop;
use kn_person_motion::gait::plan::Ground;
use kn_physics::World;
use kn_units::Meters;

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, flat};

/// The difference in the feet's grounds under which the ground counts as level, m (estimate, `docs/decisions.md`
/// §417).
const LEVEL: f64 = 0.005;
/// The share of the pelvis's turn about the vertical from the heading by which the hips' targets are set further on
/// (estimate, `docs/decisions.md` §469): 0.3, 0.5 and 0.75 held 6–12 cm within 4.2°, 0.75 with the most margin; 1.0
/// turned 21–23° at 10 and 12 cm, and the other sign doubled the turn.
const TURN_ON: f64 = 0.75;
/// The share of the leg's length the straighter leg is held to, so neither knee locks (estimate, §417).
const STRAIGHT: f64 = 0.995;

impl Person {
    /// [`Person::standing_posture`] over `ground` (its height under any point, world): on level ground the same; with
    /// the feet over grounds more than 5 mm apart, each leg set to reach its own ground and the pelvis lowered for
    /// the lower foot.
    #[must_use]
    pub fn standing_posture_on(&mut self, world: &World, heading: DVec3, ground: &impl Ground) -> Posture {
        let mut posture = self.standing_posture(world, heading);
        if self.gait != Gait::Standing {
            return posture;
        }
        let lift = self.layout.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        let reach = match (self.layout.joint(Joint::HipLeft), self.layout.joint(Joint::AnkleLeft)) {
            (Some(h), Some(a)) => (h.anchor - a.anchor).length(),
            _ => return posture,
        };
        let legs = [Leg::of(0), Leg::of(1)];
        let (Some(a0), Some(a1), Some(h0), Some(h1)) = (
            self.ankle(world, Joint::AnkleLeft),
            self.ankle(world, Joint::AnkleRight),
            self.anchor(world, Joint::HipLeft),
            self.anchor(world, Joint::HipRight),
        ) else {
            return posture;
        };
        let grounds = [ground.height(a0.x, a0.z), ground.height(a1.x, a1.z)];
        let [g0, g1] = grounds;
        if (g0 - g1).abs() < LEVEL {
            return posture;
        }
        let high = det::max(g0, g1);
        let Some(now_pelvis) =
            self.body(kn_person_body::Segment::Pelvis).and_then(|b| world.pose(b)).map(|p| p.rotation)
        else {
            return posture;
        };
        // The hips' targets are set from the pelvis turned on about the vertical by [`TURN_ON`] of its turn from the
        // heading: the hips, holding the thighs to that frame over feet the ground holds, turn the pelvis back toward
        // the heading (§469).
        let forward = flat(now_pelvis * (self.upright.inverse() * heading));
        let turn = det::atan2(heading.cross(forward).y, forward.dot(heading));
        let now_pelvis = DQuat::from_rotation_y(TURN_ON * turn) * now_pelvis;
        let targets = [DVec3::new(a0.x, g0 + lift, a0.z), DVec3::new(a1.x, g1 + lift, a1.z)];
        // The hips as they would stand with the higher leg straight, lowered so neither leg stretches past its reach.
        let nominal = [h0, h1].map(|h| DVec3::new(h.x, high + lift + reach, h.z));
        let drop = pelvis_drop(nominal, targets, Meters::new(STRAIGHT * reach / kn_person_motion::foot::STRETCH));
        for ((leg, target), (now, standing)) in legs.iter().zip(targets).zip([h0, h1].iter().zip(nominal)) {
            let hip = standing - DVec3::Y * drop.value();
            let ankle = *now + (target - hip);
            if let Some((hip_offset, knee)) =
                self.bend_to(world, *leg, ankle).and_then(|b| self.bend_offsets(world, *leg, b))
            {
                // Held from the pelvis as it stands rather than from upright in the world: the hips' twist then ties
                // the pelvis's turn to the legs on their feet, as standing at rest does (held in the world, the
                // pelvis turned freely about the vertical, 44° in 3 s).
                if let Some(o) = posture.offsets.get_mut(leg.hip.index()) {
                    *o = self.upright.inverse() * now_pelvis * hip_offset;
                }
                if let Some(o) = posture.offsets.get_mut(leg.knee.index()) {
                    *o = knee;
                }
            }
        }
        posture
    }
}
