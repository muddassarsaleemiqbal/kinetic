//! The walk's double support (`docs/decisions.md` §428): from a step's touchdown until the rear foot lifts, both feet
//! stand, so the combined centre of pressure the capture point's law asks for may lie anywhere from the rear foot's toe
//! to the front foot's toe, not only under the front sole. Behind the front heel it stands for the rear foot's share of
//! the weight at the rear toe, the trailing leg's push-off (Winter, *Biomechanics and Motor Control of Human Movement*,
//! 4th ed., 2009, §7.2: the ankle plantarflexors' burst at the end of stance is the gait's main positive work; Kuo,
//! Donelan & Ruina, *Exerc. Sport Sci. Rev.* 33, 2005: the push-off before the collision is what keeps a walk going).
//!
//! The ground's whole moment about the front ankle, the weight through the combined centre of pressure, is passed to
//! the front shank through its stance row ([`crate::hold`]). Its effect on the body is the two feet's: the moment of the
//! ground's push about the front ankle is the same whichever foot carries what share, so long as both stand.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_physics::World;

use super::down::Way;
use super::lift::Next;
use super::{DOUBLE, LEAST_LEFT, goal, pitch};
use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::{Swing, flat};

impl Person {
    /// The posture of a walk's double support after a touchdown, the rear foot `sw.side` still down: both hips holding
    /// the pelvis upright, the front knee coming back from its landing, the front ankle passing to the ground the
    /// weight's moment through the combined centre of pressure. None when no walk goes on.
    pub(crate) fn walk_double(&mut self, world: &World, sw: &Swing, heading: DVec3) -> Option<Posture> {
        let walk = self.walk.filter(|w| w.going)?;
        let next = walk.next?;
        let stance = Stance::of(&self.layout);
        let (rear, front) = (Leg::of(sw.side), Leg::of(1 - sw.side));
        let fi = 1 - sw.side;
        let st = self.ankle(world, front.ankle)?;
        let ra = self.ankle(world, rear.ankle)?;
        let left = det::max(walk.cadence.double.value(), DOUBLE) - sw.t + next.time(walk.cadence.swing.value());
        let (xi, w) = self.whole_capture(world, sw.ground);
        let base = flat(st);
        let way = Way::of(&next);
        let high = super::high_step(&next).map(|_| Self::held_over(base, flat(next.to), heading, stance.lead.value()));
        let goal = goal(base, flat(next.to), heading, w, &walk.cadence, (high, way.climbs.inside));
        let e = det::exp(w * det::max(left, LEAST_LEFT));
        let falls = pitch::Falls { omega: w, gravity: self.gravity(world), speed: walk.cadence.speed.value() };
        let p = (goal - xi * e) / (1.0 - e) - heading * pitch::pull((st, next.to), heading, &falls, &way);
        let across = DVec3::Y.cross(heading);
        // Along the heading, from the front ankle: from the rear foot's toe (or the front heel, if nearer) to the front
        // toe; across it, within the front sole's reach.
        let (heel, toe) = (-stance.foot.behind.value(), stance.foot.ahead.value());
        let rear_toe = (flat(ra) - base).dot(heading) + toe;
        let along = det::clamp((p - base).dot(heading), det::min(rear_toe, heel), toe);
        let side = crate::stand::SIDE_REACH * stance.sole_width.value();
        let aside = det::clamp((p - base).dot(across), -side, side);
        // A walk's ankles press as for the whole weight in water too: with only what the feet bear, waders fell (§960).
        let weight = (stance.mass.value() + self.carried_mass()) * G;
        let combined = base + heading * along + across * aside + DVec3::Y * st.y;
        let mut posture = Posture::default();
        let asked = (combined - st).cross(DVec3::Y * weight);
        let k = 1.0 - det::exp(-core::f64::consts::TAU * crate::stand::SMOOTHING * world.settings().step.value());
        if let Some(last) = self.ankle_torques.get_mut(fi) {
            let last = last.get_or_insert(asked);
            *last += (asked - *last) * k;
            if let Some(slot) = posture.ankle_torques.get_mut(fi) {
                *slot = Some(*last);
            }
        }
        if let Some(slot) = posture.feet.get_mut(fi) {
            *slot = Some(Support::up(combined, weight));
        }
        if let Some(slot) = posture.soles.get_mut(fi) {
            *slot = self.sole_support(world, front.foot, &stance, 1.0);
        }
        for (joint, offset) in [
            (front.hip, self.pelvis_upright(world, front.hip)),
            (rear.hip, self.pelvis_upright(world, rear.hip)),
            (front.knee, self.knee_return(world, fi)),
        ] {
            if let (Some(o), Some(q)) = (posture.offsets.get_mut(joint.index()), offset) {
                *o = q;
            }
        }
        // Up steep ground the front knee lifts and the pelvis leans ([`super::lift`]).
        let gentle = posture.offsets.get(front.knee.index()).copied().unwrap_or_default();
        let onward = Next { to: next.to, left: next.time(walk.cadence.swing.value()), way };
        for (joint, offset) in [
            (front.hip, self.pelvis_lean(world, front.hip, (st, onward), heading)),
            (rear.hip, self.pelvis_lean(world, rear.hip, (st, onward), heading)),
            (front.knee, self.stance_lift(world, fi, (onward, heading), gentle)),
            // Down from the tread behind, the rear knee gives as the front leg takes the body ([`super::treads`]).
            (rear.knee, self.rear_gives(world, sw.side)),
        ] {
            if let (Some(o), Some(q)) = (posture.offsets.get_mut(joint.index()), offset) {
                *o = q;
            }
        }
        Some(posture)
    }
}
