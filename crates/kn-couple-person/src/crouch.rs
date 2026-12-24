//! Crouching (`person-body-balance.md` §2.3's lowered centre of mass; `person-physiology-camera.md` §5's crouch key;
//! `docs/decisions.md` §1266).
//!
//! Standing on both feet the knees bend and the trunk leans ahead with them, so the centre of mass stays over the feet as the
//! hips go down and back; the ankles' standing law ([`crate::stand`]) holds it there as it does upright, and the legs carry the
//! weight through the joints' own torques. The head stays level. A push that takes a step ends it: they step upright, and go down
//! again once both feet stand.
//!
//! Walking, the hips go down by 0.15 m at most, for one bent leg at a time carries the body. The rear foot lifts soon after the
//! other comes down and its knee gives, the steps are timed for that, and they come up over two steps before they stop. Uphill they
//! walk upright.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_person_body::Joint;
use kn_physics::World;
use kn_units::Meters;

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, Phase};

/// How far the hips go down at most, m: the ankles' range ends there (tried, §1266).
pub const LOWEST: Meters = Meters::new(0.34);
/// How fast they go down and come up, m/s (estimate).
const RATE: f64 = 0.3;
/// The lowest they walk, m of the hips: one leg carries the body at a time (tried, §1266).
pub(crate) const WALKED: f64 = 0.15;
/// How fast they go down and come up walking, but for while a foot comes down, m/s: at 0.5 the body rose off the foot that came down
/// (tried, §1266).
const RATE_WALKING: f64 = 0.25;
/// How low they are where they come up and go down at that rate, m (tried, §1266).
const EASED: f64 = 0.1;
/// The fastest they walk crouched, m/s, and the slowest as they come up to stop (tried, §1266): slower, they fell as they stopped.
pub(crate) const FASTEST: f64 = 0.9;
pub(crate) const RISING: f64 = 0.9;
/// The slowest they walk on level ground as they go down or come up, m/s (tried, §1266): a slower step's body strayed to a side.
pub(crate) const CHANGING: f64 = 0.7;
/// The fastest they walk uphill until they have come up, m/s (tried, §1266).
pub(crate) const UPHILL: f64 = 0.7;
/// How soon after a foot has left the ground they start down, walking, s (tried, §1266).
const LEAVES: f64 = 0.03;
/// How still they stand before they go down, m/s, and for how long, s (tried, §1266).
const STILL: f64 = 0.05;
const SETTLED: f64 = 0.3;
/// How far apart they set their feet after a walk to go down, over the stance width at rest (tried, §1266).
const WIDER: f64 = 1.6;
/// How far the trunk leans ahead for each metre the hips go down, rad/m, and the most (tried, §1266).
const LEANS: f64 = 2.6;
const LEANS_MOST: f64 = 0.95;
/// The most with what their hands' work bends them as well, rad (an estimate).
const BENT_MOST: f64 = 1.3;
/// How much further for each metre the capture point is behind the quiet-stance point, rad/m ([`crate::land`]'s).
const RIGHTS: f64 = 2.0;
/// The share of the lean that the neck takes back.
const LOOKS: f64 = 0.8;

/// How low they are asked to crouch, and are, m.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Crouch {
    asked: f64,
    pub(crate) low: f64,
    /// Whether they come up to stop a walk, and the footfalls it had when they last walked bent.
    pub(crate) comes_up: bool,
    pub(crate) bent_at: Option<u32>,
    /// Whether they walk uphill.
    pub(crate) climbs: bool,
    /// How long they have stood still before they go down, s.
    stood: f64,
}

impl Crouch {
    /// How far they are from upright to as low as they walk, 0 to 1.
    pub(crate) fn share(&self) -> f64 {
        det::min(self.low / WALKED, 1.0)
    }

    /// How low they are to be: not at all while they walk uphill, where bent they fell within some seconds (tried, §1266).
    fn aim(&self) -> f64 {
        if self.climbs { 0.0 } else { self.asked }
    }
}

impl Person {
    /// Asks them to crouch with the hips `lower` than standing, to [`LOWEST`], from the next step on; zero has them stand.
    pub fn crouch(&mut self, lower: Meters) {
        self.crouch.asked = det::clamp(lower.value(), 0.0, LOWEST.value());
    }

    /// How low they crouch now.
    #[must_use]
    pub fn crouched_by(&self) -> Meters {
        Meters::new(self.crouch.low)
    }

    /// Where a closing step sets its foot from the other, `aside`: [`WIDER`] than at rest with a crouch asked for, since a
    /// walk brings the feet near each other and one bent leg cannot carry the body back from over it.
    pub(crate) fn wide_to_crouch(&self, aside: DVec3) -> DVec3 {
        let width = self.layout.stance_width().value();
        if self.crouch.aim() > 0.0 { aside.clamp_length_min(width * WIDER) } else { aside }
    }

    /// Whether they have stood still on both feet for [`SETTLED`], moved on by a step of the world: gone down on a foot that had
    /// just come down, its leg turned out under them.
    fn settles(&mut self, world: &World) -> bool {
        let stands = [0, 1].iter().all(|s| self.ground_under(world, Leg::of(*s).foot).is_some());
        let still = (self.centre_of_mass(world).1 - self.support.velocity).length() < STILL;
        let stood = if stands && still { self.crouch.stood + world.settings().step.value() } else { 0.0 };
        self.crouch.stood = stood;
        stood >= SETTLED
    }

    /// Whether they are as low as they are to walk.
    pub(crate) fn crouched_to_walk(&self) -> bool {
        (self.crouch.low - det::min(self.crouch.aim(), WALKED)).abs() < 1e-6
    }

    /// The crouch's posture, moved on by a step of the world, no lower than `most` m; none when they stand upright or are in a step.
    pub(crate) fn crouching(&mut self, world: &World, heading: DVec3, most: f64) -> Option<Posture> {
        let (asked, low) = (self.crouch.aim(), self.crouch.low);
        let asked = det::min(asked, most);
        if self.gait != Gait::Standing || self.walk.is_some() {
            self.crouch.low = 0.0;
            return None;
        }
        if low <= 0.0 && (asked <= 0.0 || !self.settles(world)) {
            return None;
        }
        let rate = RATE * world.settings().step.value();
        self.crouch.low = det::clamp(asked, low - rate, low + rate);
        self.read_support(world);
        // The bend that both hands' work asked for goes on in the crouch.
        self.bends(world.settings().step.value());
        let (posture, along, ends) = self.crouched_low(world, heading, self.crouch.low, 1.0);
        let margin = self.margin(world);
        if self.stepping && (along > ends[1] + margin || along < ends[0] - margin) {
            self.call_step(world, heading);
        }
        Some(posture)
    }

    /// Both feet standing with the hips `low` m lower than straight legs hold them, carrying `load` weights; how far ahead of the
    /// ankles the capture point is, and how far behind and ahead the soles reach.
    pub(crate) fn crouched_low(
        &mut self,
        world: &World,
        heading: DVec3,
        low: f64,
        load: f64,
    ) -> (Posture, f64, [f64; 2]) {
        let (mut posture, along, heel, toe) = self.both_feet(world, heading);
        for t in posture.ankle_torques.iter_mut().flatten() {
            *t *= load;
        }
        for f in posture.feet.iter_mut().flatten() {
            f.force *= load;
        }
        let lead = Stance::of(&self.layout).lead.value() + self.lean;
        // With a tool in the hands the ankles alone right them, as they do upright: the trunk's swing shoved the hands, what the hands felt
        // moved where they meant to stand, and the trunk swung back, four times a second (§1270).
        let rights = if self.at_work(world) { 0.0 } else { RIGHTS };
        let lean = det::clamp(LEANS * low + rights * (lead - along), 0.0, LEANS_MOST) * det::min(low / 0.05, 1.0);
        // As much further as their work bends them, and the legs leaned aside against what pulls there, as they stand to it.
        let lean = det::min(lean + self.bent(), BENT_MOST);
        let tilt = self.lean_across();
        let across = DVec3::Y.cross(heading).normalize_or(DVec3::Z);
        let turn = DQuat::from_axis_angle(across, lean);
        for side in [0, 1] {
            let leg = Leg::of(side);
            if let Some(q) = self.knee_offset(leg, self.bend_for(leg, low)) {
                posture.set(leg.knee, q);
            }
            let aside = |joint: Joint, tilt: f64| {
                self.axes.get(joint.index()).map_or(DQuat::IDENTITY, |a| DQuat::from_axis_angle(a[1], tilt))
            };
            if let Some(q) = self.pelvis_over(world, leg.hip, turn * self.upright) {
                posture.set(leg.hip, aside(leg.hip, tilt) * q);
            }
            posture.set(leg.ankle, aside(leg.ankle, -tilt));
        }
        // The head level and the arms hanging, whatever the trunk's lean.
        for (joint, back) in [(Joint::Neck, LOOKS), (Joint::ShoulderLeft, 1.0), (Joint::ShoulderRight, 1.0)] {
            if let Some(parent) = self.spawned.get(joint.parent().index()) {
                let turn = DQuat::from_axis_angle(parent.inverse() * across, -lean * back);
                posture.set(joint, turn);
            }
        }
        (posture, along, [heel, toe])
    }

    /// A walk's posture with the legs that carry the weight bent, and the trunk leaning ahead over them, moved on by a step of
    /// the world: as low as asked, to [`WALKED`].
    pub(crate) fn stooped(&mut self, world: &World, heading: DVec3, posture: &mut Posture) {
        let (asked, low) = (self.crouch.aim(), self.crouch.low);
        // They start down as a foot leaves the ground: begun later in a step, the foot in the air came down to a side.
        let leaves = matches!(self.gait, Gait::Swinging(sw) if sw.phase != Phase::Shift && sw.t < LEAVES);
        if low <= 0.0 && !leaves {
            return;
        }
        // Near straight a leg's knee turns fast for each millimetre of the hips: slower there, so that it turns as fast.
        let most = RATE_WALKING * det::sqrt(det::clamp(low / EASED, 0.02, 1.0)) * world.settings().step.value();
        // The hips keep their height while a foot comes down: let down or up with them, it landed in its swing and slid on.
        let lands = matches!(self.gait, Gait::Swinging(sw) if sw.phase == Phase::Lower);
        let most = if lands { 0.0 } else { most };
        let aim = if self.crouch.comes_up { 0.0 } else { det::min(asked, WALKED) };
        self.crouch.low = det::clamp(aim, low - most, low + most);
        // Upright again, or down from it, they read their pace afresh: caught up from the other's, it ran ahead of what was asked.
        if (low > 0.0) != (self.crouch.low > 0.0)
            && let Some(w) = self.walk.as_mut()
        {
            w.forget_pace();
        }
        let low = self.crouch.low;
        if low > 0.0 {
            self.crouch.bent_at = Some(self.footfalls());
        }
        if low <= 0.0 {
            return;
        }
        let across = DVec3::Y.cross(heading).normalize_or(DVec3::Z);
        let lean = LEANS * low;
        let held = DQuat::from_axis_angle(across, lean) * self.upright;
        for side in [0, 1] {
            let leg = Leg::of(side);
            if posture.feet.get(side).is_none_or(Option::is_none) {
                // The rear leg's knee gives as the body goes on: straightened, it threw the body up and across.
                let resting = posture.free.get(side).is_some_and(|f| !f);
                if let (true, Some(bent), Some(axis)) =
                    (resting, self.flexion(world, leg.knee), self.axes.get(leg.knee.index()).and_then(|a| a.first()))
                {
                    posture.set(leg.knee, DQuat::from_axis_angle(*axis, bent));
                }
                continue;
            }
            if let Some(q) = self.knee_offset(leg, self.bend_for(leg, low)) {
                posture.set(leg.knee, q);
            }
            if let Some(q) = self.pelvis_held(world, leg.hip, held) {
                posture.set(leg.hip, q);
            }
        }
        if let Some(parent) = self.spawned.get(Joint::Neck.parent().index()) {
            posture.set(Joint::Neck, DQuat::from_axis_angle(parent.inverse() * across, -lean * LOOKS));
        }
    }
}
