//! The step's states and their changes.

use kn_math::{DQuat, DVec3};
use kn_person_balance::lipm::{Stance, capture_step, omega};
use kn_person_body::Joint;
use kn_physics::World;

use crate::leg::Leg;
use crate::rig::Person;

/// Where the person is in a step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) enum Gait {
    /// On both feet, the ankles' and hips' law in charge.
    Standing,
    /// A step called: the foot `side` (0 left, 1 right) lifts after `left` more steps.
    Reacting { side: usize, left: u32 },
    /// A foot swings.
    Swinging(Swing),
    /// Coming up over one foot, the other behind ([`crate::lunge`]).
    Lunging(crate::lunge::Lunge),
}

/// A swing's phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) enum Phase {
    /// The hip swings, the knee tucked.
    Tuck,
    /// The knee reaches out over the target.
    Reach,
    /// The foot comes down onto it.
    Lower,
    /// Down again behind (or beside) the stance foot after a capture step, it stays where it is while the weight
    /// moves onto the stance foot, before it lifts to close up.
    Shift,
}

/// A foot in the air.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Swing {
    /// The foot that swings: 0 left, 1 right.
    pub(crate) side: usize,
    /// Seconds since it lifted.
    pub(crate) t: f64,
    /// Its ankle at lift-off, world, carried with the support since.
    pub(crate) from: DVec3,
    /// The ground's height under the stance foot.
    pub(crate) ground: f64,
    /// Where on the ground plane that foot stands, and the ground's rise there for each metre along x and z, as its contacts have it.
    pub(crate) stands: DVec3,
    pub(crate) slope: DVec3,
    /// Its offset across the heading from the stance ankle, where it lands.
    pub(crate) aside: DVec3,
    /// The capture point predicted at lift-off for the planned touchdown, on the ground plane.
    pub(crate) predicted: DVec3,
    pub(crate) phase: Phase,
    /// Seconds since the foot began to come down (0 before).
    pub(crate) lowering: f64,
    /// Whether it has left the ground.
    pub(crate) aloft: bool,
    /// The feet's level rotation, world, as they stood before the step.
    pub(crate) sole: DQuat,
    /// A capture step (aimed at the capture point), or the closing step (beside the stance foot).
    pub(crate) capture: bool,
    /// A capture step out of a deep lean, and the lunge it lands as ([`super::deep`]).
    pub(crate) deep: Option<crate::lunge::Kind>,
    /// A walking step's planned swing, lift-off to footfall, ankle to ankle ([`crate::walk`]).
    pub(crate) plan: Option<kn_person_motion::gait::SwingPath>,
}

/// The ground's rise over its run that a step takes for level, and from which it is no ground to step on (estimates, §1221).
const LEVEL: f64 = 0.01;
const STEEPEST: f64 = 0.6;

impl Swing {
    /// The ground's height at `at`, on the slope the stance foot stands on.
    pub(crate) fn under(&self, at: DVec3) -> f64 {
        self.ground + self.slope.dot(at - self.stands)
    }
}

/// The stance knee's return to straight after a capture step's landing: the leg that landed is bent by the
/// collision, and a spring on a straight target sends the body up at a metre a second, which lifts it off the foot
/// (`docs/decisions.md` §375). The target instead comes back to straight along a minimum-jerk path.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Rise {
    /// The leg that landed: 0 left, 1 right.
    pub(crate) side: usize,
    /// Its knee's flexion at touchdown, rad.
    pub(crate) from: f64,
    /// Seconds since touchdown.
    pub(crate) t: f64,
}

/// A capture step's landing, world, on the ground plane.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Landing {
    /// The capture point at touchdown as predicted at lift-off.
    pub predicted: DVec3,
    /// The stepping ankle at touchdown.
    pub ankle: DVec3,
    /// The capture point just after touchdown, once the touchdown's collision is over (0.05 s on).
    pub capture: DVec3,
    /// The swing's length, s.
    pub swing: f64,
}

impl Person {
    /// Whether the person takes capture steps (on by default). Off, the ankles and hips alone hold a push: the
    /// feet-in-place limit (PER-02 (d)).
    pub fn set_stepping(&mut self, on: bool) {
        self.stepping = on;
    }

    /// The capture steps taken (the closing steps after them not counted).
    #[must_use]
    pub fn steps_taken(&self) -> u32 {
        self.steps
    }

    /// The last capture step's landing.
    #[must_use]
    pub fn landing(&self) -> Option<Landing> {
        self.landing
    }

    /// Whether the person stands on both feet, no step under way.
    #[must_use]
    pub fn is_standing(&self) -> bool {
        self.gait == Gait::Standing
    }

    /// The capture point of the whole body over the ground at height `ground` (world), on the ground plane, and `ω`
    /// there; its velocity is taken against the support's ([`crate::support`]), and on a support that accelerates it is
    /// the point it would hold still over, `ξ − a_ff/ω²` (§342).
    pub(crate) fn whole_capture(&self, world: &World, ground: f64) -> (DVec3, f64) {
        let (c, v) = self.centre_of_mass(world);
        let w = omega(self.gravity(world), c.y - ground);
        (flat(c + (v - self.support.velocity) / w - self.support.feed / (w * w)), w)
    }

    /// How much faster over the ground at height `ground` the whole body goes, m/s, as told by its angular momentum about
    /// the foot it stands on, than its centre of mass does: `L × ŷ / (m h)`, `L` its angular momentum about that centre.
    ///
    /// Only what pushes on the foot off the line to the centre changes the momentum about the foot, so that it falls as
    /// a pendulum's does; the centre's own speed also takes what the parts do to one another, and gives it back once
    /// they are still again (Gong and Grizzle, "Zero dynamics, pendulum models, and angular momentum in feedback
    /// control of bipedal locomotion", *Journal of Dynamic Systems, Measurement, and Control* 144 (12), 2022).
    pub(crate) fn spun(&self, world: &World, ground: f64) -> DVec3 {
        let (c, v) = self.centre_of_mass(world);
        let (mut turning, mut mass) = (DVec3::ZERO, 0.0);
        for &body in &self.bodies {
            let (Some(pose), Some((lin, ang)), Some(m)) = (world.pose(body), world.velocity(body), world.mass(body))
            else {
                continue;
            };
            let inertia = DVec3::from_array(m.inertia.map(|i| i.value()));
            turning += (pose.position - c).cross((lin - v) * m.mass.value())
                + pose.rotation * (inertia * (pose.rotation.inverse() * ang));
            mass += m.mass.value();
        }
        let arm = mass * (c.y - ground);
        if arm > 0.0 { flat(turning.cross(DVec3::Y) / arm) } else { DVec3::ZERO }
    }

    /// The flexion of `joint` from its rest about its first drive axis, rad: the angle `a` for which the child stands
    /// at `R_p · Q(axis, a) · rest`, read as the rotation vector's part along that axis.
    pub(crate) fn flexion(&self, world: &World, joint: Joint) -> Option<f64> {
        let i = joint.index();
        let pp = world.pose(*self.bodies.get(joint.parent().index())?)?.rotation;
        let pc = world.pose(*self.bodies.get(joint.child().index())?)?.rotation;
        let axis = self.axes.get(i)?.first().copied()?;
        Some(kn_math::rotation_vector(pp.inverse() * pc * self.rest.get(i)?.inverse()).dot(axis))
    }

    /// The ground's height under foot `side`, from its ankle.
    pub(crate) fn ground_height(&self, world: &World, side: usize) -> f64 {
        let lift = self.layout.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        self.ankle(world, Leg::of(side).ankle).map_or(0.0, |a| a.y - lift)
    }

    /// The ground's rise for each metre along x and z under foot `side`, as its contacts' push has it; none on what is as good as level, or
    /// too steep to be stood on.
    fn slope_under(&self, world: &World, side: usize) -> DVec3 {
        let foot = Leg::of(side).foot;
        let Some(foot) = self.body(foot).filter(|_| self.may_touch(world, foot.index())) else { return DVec3::ZERO };
        let mut touches = Vec::new();
        world.touches(foot, &mut touches);
        let push = touches
            .iter()
            .filter(|t| !self.bodies.contains(&t.other))
            .map(|t| t.normal * kn_math::det::max(t.force.dot(t.normal), 0.0))
            .fold(DVec3::ZERO, |a, b| a + b);
        if push.y <= 0.0 {
            return DVec3::ZERO;
        }
        let slope = DVec3::new(-push.x, 0.0, -push.z) / push.y;
        if (LEVEL..STEEPEST).contains(&slope.length()) { slope } else { DVec3::ZERO }
    }

    /// Calls a capture step toward the whole body's capture point.
    pub(crate) fn call_step(&mut self, world: &World, heading: DVec3) {
        let stance = Stance::of(&self.layout);
        let (Some(left), Some(right), Some(mid)) =
            (self.ankle(world, Joint::AnkleLeft), self.ankle(world, Joint::AnkleRight), self.ankles(world))
        else {
            return;
        };
        let (xi, _) = self.whole_capture(world, self.ground_height(world, 0));
        let across = flat(left - right).normalize_or(DVec3::Y.cross(heading));
        let side = if flat(xi - mid).dot(across) > 0.01 { 0 } else { 1 };
        let dt = world.settings().step.value();
        let left_steps = (1_u32..10_000).find(|n| f64::from(*n) * dt >= stance.reaction.value() - 1e-12).unwrap_or(1);
        self.gait = Gait::Reacting { side, left: left_steps };
        self.pike = (0.0, 0.0);
    }

    /// Lifts foot `side` for a capture step, or (`capture` false) for the closing step, which lands `aside` across
    /// the heading from the stance foot. The feet's level is `sole`, or, unset, the stance foot's as it stands.
    pub(crate) fn lift(&mut self, world: &World, side: usize, heading: DVec3, close: Option<(DVec3, DQuat)>) {
        let stance = Stance::of(&self.layout);
        let (Some(from), Some(st), Some(foot)) = (
            self.ankle(world, Leg::of(side).ankle),
            self.ankle(world, Leg::of(1 - side).ankle),
            self.body(Leg::of(1 - side).foot).and_then(|b| world.pose(b)).map(|p| p.rotation),
        ) else {
            self.gait = Gait::Standing;
            return;
        };
        let ground = self.ground_height(world, 1 - side);
        let off = flat(from - st);
        let (xi, w) = self.whole_capture(world, ground);
        let predicted = capture_step(xi, super::swing::edge(&stance, st, xi, heading), w, stance.swing, DVec3::ZERO);
        let (aside, sole, capture) = match close {
            Some((aside, sole)) => (aside, sole, false),
            None => (off - heading * off.dot(heading), foot, true),
        };
        let deep = if capture { self.leans_deep(world, st, heading) } else { None };
        self.gait = Gait::Swinging(Swing {
            side,
            t: 0.0,
            from,
            ground,
            stands: flat(st),
            slope: self.slope_under(world, 1 - side),
            aside,
            predicted,
            phase: Phase::Tuck,
            lowering: 0.0,
            aloft: false,
            sole,
            capture,
            deep,
            plan: None,
        });
    }

    /// The swing `swing` has touched down: a capture step records its landing and the weight then shifts onto it
    /// before the rear foot closes up; the closing step stands the person on both feet again.
    pub(crate) fn touch_down(&mut self, world: &World, swing: &Swing) {
        if !swing.capture {
            self.gait = Gait::Standing;
            self.pike = (0.0, 0.0);
            self.rise = None;
            return;
        }
        if swing.plan.is_some() {
            self.walk_landed();
            if let Some(lunge) = self.mounting(world, swing.side) {
                self.gait = Gait::Lunging(lunge);
                self.rise = None;
                return;
            }
        }
        self.stumbles = false;
        let leg = Leg::of(swing.side);
        let ankle = self.ankle(world, leg.ankle).map_or(DVec3::ZERO, flat);
        let (capture, _) = self.whole_capture(world, swing.ground);
        self.landing = Some(Landing { predicted: swing.predicted, ankle, capture, swing: swing.t });
        self.rise = self.flexion(world, leg.knee).map(|from| Rise { side: swing.side, from, t: 0.0 });
        self.steps = self.steps.saturating_add(1);
        if let Some(kind) = swing.deep
            && let Some(lunge) = self.catching(world, swing.side, kind)
        {
            self.gait = Gait::Lunging(lunge);
            self.rise = None;
            return;
        }
        let rear = Leg::of(1 - swing.side);
        let Some(from) = self.ankle(world, rear.ankle) else {
            self.gait = Gait::Standing;
            return;
        };
        self.gait = Gait::Swinging(Swing {
            side: 1 - swing.side,
            t: 0.0,
            from,
            ground: swing.under(ankle),
            stands: ankle,
            slope: swing.slope,
            aside: -swing.aside,
            predicted: swing.predicted,
            phase: Phase::Shift,
            lowering: 0.0,
            aloft: false,
            sole: swing.sole,
            capture: false,
            deep: None,
            plan: None,
        });
    }
}

/// `v` on the ground plane.
pub(crate) fn flat(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z)
}
