//! The walk up to a high step (a face higher than a stair's riser, up to a truck's 400 mm; `docs/decisions.md` §468, §539).
//!
//! The body comes up a high step only if the foot that swings up it lands with the body where one leg can carry it on
//! ([`crate::lunge`]), so everything before is arranged for that: the walk slows; the footfall before it is set
//! [`APPROACH`] from the nose, by a short step if need be; the rear foot lifts as the capture point comes over the front
//! one; and the body is held over that foot, a little toward the other side, while the long swing lasts.

use kn_math::{DVec3, det};
use kn_person_motion::gait::SwingPath;
use kn_person_motion::gait::plan::{self, Envelope, Ground, Step};
use kn_person_motion::gait::swing::HIGH_FACE;
use kn_units::{Meters, MetersPerSecond};

use super::{DOUBLE, Walk};
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::flat;

/// How far behind a high step's nose the footfall before it is placed at the most, ankle to nose, m (estimate,
/// `docs/decisions.md` §468): with the body held over that foot, the swing foot's ankle stands about 0.2 m ahead of
/// the hip as its toe passes the nose, so its shank is no further from upright than the ankle's dorsiflexion.
const APPROACH: f64 = 0.52;
/// The same behind a step no higher than a stair's riser, m (tried with 0.30, 0.36 and 0.42, §1226): nearer, the foot had no room to swing up, and stood still
/// behind the body until it fell.
const STAIR_APPROACH: f64 = 0.42;
/// How far toward the stance toe, over the sole's reach ahead of the ankle, the capture point is held while a high
/// step's foot swings up (estimate, §468).
pub(super) const HOLD: f64 = 1.2;
/// How far toward the new foot across the heading the capture point is held then, over the way out to it (searched,
/// `docs/decisions.md` §539): nearer the stance foot than a stride's, so the weight passes along the line between the feet.
const INSIDE: f64 = 0.3;
/// How near the front ankle across the heading, on the rear foot's side, the capture point has come when the rear foot
/// lifts for a high step, m (searched, §539).
const PASSED: f64 = 0.02;
/// The nearest and the widest a high step's foot lands to the stance foot across the heading, m (searched, §539).
pub(super) const HIGH_WIDTHS: [f64; 2] = [0.10, 0.22];
/// The fastest the walk comes to a high step (searched, §539) and climbs stairs (§585), m/s.
const HIGH_PACE: f64 = 0.6;
/// How far ahead a high step's face is looked for, as probes of the ground this far apart, m (estimate, §539): two steps
/// of a brisk walk.
const FACE_SPACING: f64 = 0.05;
const FACE_PROBES: i32 = 30;
/// How far behind the body a face still holds the pace, as such probes: 0.3 m, a tread's length, so a flight's last step is
/// taken as the others were (estimate, §585).
const BEHIND_PROBES: i32 = 6;
/// The lowest face the walk slows for, m: under a stair's 150 mm riser and over a doorstep (estimate, §585).
const LEAST_FACE: f64 = 0.1;
/// The most a footfall may rise or fall and still count as on its stance foot's level, m (estimate, §468).
const LEVEL: f64 = 0.05;
/// How much farther than [`APPROACH`] from its nose a high step is still taken, m (estimate, §539).
const NEAR_ENOUGH: f64 = 0.05;
/// The shortest step taken to hold a footfall back from a high step, m (estimate, §468).
const LEAST_APPROACH: f64 = 0.1;

impl Person {
    /// `speed`, held to [`HIGH_PACE`] with a step's face among the [`FACE_PROBES`] ahead along `heading` or the
    /// [`BEHIND_PROBES`] behind: a person slows for a truck's step, and the body comes to it near enough the line between
    /// the feet to be carried up it; and climbs stairs at about that pace whatever their pace on the level (people climb
    /// at 0.4 to 0.6 m/s along the stair, Fujiyama & Tyler 2004, the figure from memory, to verify). Before a step down it is
    /// held to [`super::treads::PACE`].
    pub(super) fn before_a_step(
        &self,
        world: &kn_physics::World,
        heading: DVec3,
        speed: MetersPerSecond,
        ground: &impl Ground,
    ) -> MetersPerSecond {
        if speed.value() <= HIGH_PACE {
            return speed;
        }
        let (c, _) = self.centre_of_mass(world);
        // From a tread behind to two steps ahead, the ground's rise from one probe to the next.
        let height = |n: i32| {
            let p = c + heading * (f64::from(n) * FACE_SPACING);
            ground.height(p.x, p.z)
        };
        // Only a face the walk takes: at a higher one it stops ([`Envelope`]).
        let steps_up = |rise: f64| rise > LEAST_FACE && rise <= Envelope::PERSON.walk.value();
        let near = (1 - BEHIND_PROBES..=FACE_PROBES).any(|n| steps_up(height(n) - height(n - 1)));
        let drops = (1 - BEHIND_PROBES..=FACE_PROBES).any(|n| height(n - 1) - height(n) > LEAST_FACE);
        if near {
            MetersPerSecond::new(HIGH_PACE)
        } else if drops {
            MetersPerSecond::new(kn_math::det::min(speed.value(), super::treads::PACE))
        } else {
            speed
        }
    }

    /// Whether a face higher than a stair's riser, one the walk takes, is as near as where they slow for it ([`Self::before_a_step`]).
    pub(super) fn lunges_ahead(&self, world: &kn_physics::World, heading: DVec3, ground: &impl Ground) -> bool {
        let (c, _) = self.centre_of_mass(world);
        let height = |n: i32| {
            let p = c + heading * (f64::from(n) * FACE_SPACING);
            ground.height(p.x, p.z)
        };
        let steps_up = |rise: f64| rise > HIGH_FACE && rise <= Envelope::PERSON.walk.value();
        (1 - BEHIND_PROBES..=FACE_PROBES).any(|n| steps_up(height(n) - height(n - 1)))
    }

    /// `step` (from the stance foot's ground point `from`, its ankle `st`, the new foot `aside` of it, along
    /// `heading`), held back to [`APPROACH`] short of a high step's nose when the step after it is one (§468): the
    /// body is held over this foot while the next swings up, and the next foot's shank clears the nose only with the
    /// hip that far behind it. A high step from farther off than that is put off for a short step up to it, so the body
    /// has no more than a lunge's reach to be carried over the foot that lands (§539). Before a stair's first step or a kerb the same, from
    /// [`STAIR_APPROACH`] (§1226).
    pub(super) fn approach(
        &self,
        step: Step,
        (from, st): (DVec3, DVec3),
        (aside, heading): (DVec3, DVec3),
        walk: &Walk,
        ground: &impl Ground,
    ) -> Step {
        let Step::Walk(f) = step else { return step };
        let sole = self.sole_plan();
        let lift = DVec3::Y * sole.ankle.value();
        if f.rise.value().abs() > LEVEL {
            // A high step from too far off: a short step up to it first.
            let path = SwingPath::over(st, f.at + lift, heading, &sole, ground);
            let Some((nose, approach)) = step_up(&path, f.rise.value()) else { return step };
            let off = (nose - flat(from)).dot(heading);
            // A stair's first step is within a stride from as far as [`APPROACH`].
            let short = if approach < APPROACH && off <= APPROACH { 0.0 } else { off - approach };
            if short < NEAR_ENOUGH {
                return step;
            }
            let short = Meters::new(det::max(short, LEAST_APPROACH));
            return plan::next(from, aside, heading, short, &sole, &Envelope::PERSON, ground);
        }
        let full = walk.cadence.length;
        let Step::Walk(g) = plan::next(f.at, -aside, heading, full, &sole, &Envelope::PERSON, ground) else {
            return step;
        };
        let path = SwingPath::over(st, g.at + lift, heading, &sole, ground);
        let Some((nose, approach)) = step_up(&path, g.rise.value()) else { return step };
        let along = (f.at - from).dot(heading);
        let held = det::max((nose - flat(from)).dot(heading) - approach, LEAST_APPROACH);
        if held >= along {
            return step;
        }
        plan::next(from, aside, heading, Meters::new(held), &sole, &Envelope::PERSON, ground)
    }

    /// Whether, before a high step (`next`), the capture point has come over the front foot across `heading`: the rear foot
    /// lifts then, not at the double support's end, because until it does its share of the weight goes on pushing the
    /// body out past the front foot, which the long swing up a high step cannot bring back.
    pub(super) fn passed_across(
        &self,
        world: &kn_physics::World,
        sw: &crate::step::Swing,
        (next, heading): (&SwingPath, DVec3),
    ) -> bool {
        if high_step(next).is_none() || sw.t < DOUBLE {
            return false;
        }
        let Some(front) = self.ankle(world, Leg::of(1 - sw.side).ankle) else { return false };
        let across = DVec3::Y.cross(heading);
        let (xi, _) = self.whole_capture(world, sw.ground);
        let out = if sw.side == 0 { 1.0 } else { -1.0 };
        (xi - flat(front)).dot(across) * out < PASSED
    }

    /// Where the capture point is held over the stance foot, its ankle over `base`, while the foot stepping to `target`
    /// swings up a high step: `ahead` of it along `heading`, and [`INSIDE`] of the way to the target across.
    pub(super) fn held_over(base: DVec3, target: DVec3, heading: DVec3, ahead: f64) -> DVec3 {
        let across = DVec3::Y.cross(heading);
        base + heading * ahead + across * ((target - base).dot(across) * INSIDE)
    }
}

/// The nose of a step up by `rise`, and how far behind it at the most the footfall before it is placed; none for a rise that is no step's face.
fn step_up(path: &SwingPath, rise: f64) -> Option<(DVec3, f64)> {
    let low = || path.nose.filter(|_| rise > LEAST_FACE).map(|(at, ..)| (at, STAIR_APPROACH));
    high_step(path).map(|at| (at, APPROACH)).or_else(low)
}

/// A high step's nose: a swing up a face higher than a stair's riser ([`SwingPath::high`]).
pub(crate) fn high_step(path: &SwingPath) -> Option<DVec3> {
    path.nose.filter(|_| path.high()).map(|(at, ..)| at)
}
