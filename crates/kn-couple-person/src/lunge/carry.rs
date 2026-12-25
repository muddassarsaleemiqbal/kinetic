//! A lunge moved on by a step of the world: the reference, the lean, the push, the limbs, and the next phase.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_physics::World;

use super::{Kind, Lunge, Phase};
use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, flat};

/// The least way over the front foot the rise is spread along, m (estimate, `docs/decisions.md` §539).
const LEAST_WAY: f64 = 0.05;
/// How far short of straight the rear leg is held, how short the leg must run and how far the heel must have risen for
/// the foot to stand on its toes, m and rad (estimates, §539).
const NEARLY_STRAIGHT: f64 = 0.005;
/// The same for a standing step, whose rear foot stays flat (tried, §1364: 0.005, 0.01 and 0.02 alike).
const REACHES: f64 = 0.01;
const RUNS_OUT: f64 = 0.01;
const RISEN: f64 = 0.08;
/// The farthest the hips are asked from where they stand, m (estimate, §539).
pub(super) const NEAREST: f64 = 0.05;

impl Person {
    /// The posture of `lunge`, facing `heading`, and the lunge moved on by a step of the world.
    pub(crate) fn lunging(&mut self, world: &World, mut lunge: Lunge, heading: DVec3) -> Posture {
        let dt = world.settings().step.value();
        let (front, rear) = (Leg::of(lunge.front), Leg::of(1 - lunge.front));
        let (Some(fa), Some(ra)) = (self.ankle(world, front.ankle), self.ankle(world, rear.ankle)) else {
            self.gait = Gait::Standing;
            return Posture::default();
        };
        // The ground no higher than the front ankle shows it.
        if !matches!(lunge.phase, Phase::Reach(_)) {
            lunge.foot.y = det::min(lunge.foot.y, fa.y);
        }
        let (top, acceleration) = self.reference(world, &mut lunge, heading, (fa, ra));
        let axis = DVec3::Y.cross(heading).normalize_or(DVec3::Z);
        let pelvis = DQuat::from_axis_angle(axis, lunge.lean) * self.upright;
        // The rear foot stands on its toes once its leg runs out, or its heel has left the ground.
        let (c, _) = self.centre_of_mass(world);
        let hip = self.anchor(world, rear.hip).unwrap_or(c) + (lunge.at - c).clamp_length_max(NEAREST);
        let (thigh, shank) = self.leg_lengths(rear).unwrap_or_default();
        let short = (hip - ra).length() - (thigh + shank - NEARLY_STRAIGHT);
        let toes = match lunge.phase {
            Phase::Reach(_) => true,
            // A standing step's stance is as wide as it is long: a heel raised there would push the body back.
            Phase::Both if lunge.kind.is_standing_step() => false,
            Phase::Both => short > RUNS_OUT || self.heel_up(world, 1 - lunge.front) > RISEN,
            _ => false,
        };
        let shared = self.lunge_push(world, &lunge, heading, (acceleration, pelvis, toes));
        let posture = self.lunge_posture(world, &mut lunge, &shared, (heading, pelvis, toes.then_some(short)));
        lunge.t += dt;
        if lunge.phase == Phase::Beside {
            lunge.stood += dt;
        }
        self.gait = match self.next_phase(world, lunge, heading, ((fa, ra), top)) {
            Some(lunge) => Gait::Lunging(lunge),
            None => {
                self.pike = (0.0, 0.0);
                Gait::Standing
            }
        };
        posture
    }

    /// Moves the reference and the lean on by a step of the world: the centre of mass's height standing up, world, and
    /// the reference's acceleration.
    fn reference(&self, world: &World, lunge: &mut Lunge, heading: DVec3, (fa, ra): (DVec3, DVec3)) -> (f64, DVec3) {
        let k = self.tuned(lunge.kind);
        let dt = world.settings().step.value();
        let stance = Stance::of(&self.layout);
        let across = DVec3::Y.cross(heading);
        let toward = if (ra - fa).dot(across) > 0.0 { 1.0 } else { -1.0 };
        let level = lunge.foot.y - self.sole_plan().ankle.value();
        let [past, held, held_lean] = k.reaching;
        let goal = match lunge.phase {
            Phase::Reach(_) => flat(lunge.foot) + heading * past,
            Phase::Both => flat(lunge.foot) + heading * k.over + across * (toward * k.aside),
            Phase::Alone(_) => flat(lunge.foot) + heading * k.alone + across * (toward * k.inward),
            Phase::Beside => flat(fa + ra) * 0.5 + heading * stance.lead.value(),
        };
        // Leaned into a wind as one who stands in it is (§1290).
        let goal = goal + flat(self.support.feed) * (stance.height.value() / self.gravity(world));
        let top = level + k.height * stance.height.value();
        // On both feet the rise follows the way over the front foot.
        let high = match lunge.phase {
            Phase::Reach(_) => level + held,
            Phase::Both if !lunge.kind.is_standing_step() => {
                let whole = det::max((goal - lunge.from).dot(heading), LEAST_WAY);
                let way = det::clamp((lunge.at - lunge.from).dot(heading) / whole, 0.0, 1.0);
                let [begins, ends] = k.rise;
                let share = det::clamp((way - begins) / det::max(ends - begins, LEAST_WAY), 0.0, 1.0);
                lunge.from.y + (top - lunge.from.y) * share
            }
            // A standing step's hips no higher than the rear leg reaches (§1364).
            Phase::Both => det::min(top, self.reached_height(world, lunge, ra)),
            _ => top,
        };
        let mut a = (goal - flat(lunge.at)) * k.along * k.along - flat(lunge.going) * 2.0 * k.along;
        a.y = (high - lunge.at.y) * k.up * k.up - lunge.going.y * 2.0 * k.up;
        let a = a.clamp_length_max(k.fastest);
        lunge.going += a * dt;
        lunge.at += lunge.going * dt;
        let [leaned, rate] = k.lean;
        let lean = match lunge.phase {
            Phase::Reach(_) => held_lean,
            Phase::Both => leaned,
            _ => 0.0,
        };
        lunge.lean += det::clamp(lean - lunge.lean, -rate * dt, rate * dt);
        (top, a)
    }

    /// The greatest height of `lunge`'s reference from which its rear leg still reaches its ankle, at `ra`.
    fn reached_height(&self, world: &World, lunge: &Lunge, ra: DVec3) -> f64 {
        let rear = Leg::of(1 - lunge.front);
        let (c, _) = self.centre_of_mass(world);
        let hip = self.anchor(world, rear.hip).unwrap_or(c) + lunge.at - c;
        let (thigh, shank) = self.leg_lengths(rear).unwrap_or_default();
        let longest = thigh + shank - REACHES;
        let reach = det::sqrt(det::max(longest * longest - flat(hip - ra).length_squared(), 0.0));
        lunge.at.y - (hip.y - ra.y - reach)
    }
}

impl Lunge {
    /// Whether the hands may bear in this lunge.
    pub(crate) fn uses_hands(&self) -> bool {
        matches!(self.kind, Kind::Up | Kind::UpSlope | Kind::UpSlick)
    }
}
