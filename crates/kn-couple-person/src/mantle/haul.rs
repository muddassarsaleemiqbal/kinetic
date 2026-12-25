//! Out of deep water over its edge: a pool's side, a quay, a boat's low deck (`person.md` §9.3, `docs/decisions.md` §963).
//!
//! With no ground under the feet nothing pushes the body up but the arms, and palms laid on the edge slip off it as soon as they
//! pull. So the swimmer takes hold of it: a hand near the edge grasps it as it would a rung ([`Person::grasp`]), with a wet
//! hand's grip, and the legs kick on till both have it. They bring the legs down under them, pull the chest up over the hands and
//! lean out over them, press, and swing the legs up beside the hands. From the frog's crouch the climb is the trench's
//! ([`super::POSES`]): the hands let go, once the body is past the edge, and reach on, and the person lies on the ground above and
//! gets up as after any fall.

use kn_math::DVec3;
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Segment};
use kn_person_interact::grip::pull_off;
use kn_physics::{BodyId, World};
use kn_units::Meters;

use super::{Edge, Mantle, OUT, OVER, PAST, Pose, REACHES, Refusal, Rests, pose};
use crate::hands::Grasp;
use crate::hold::Posture;
use crate::rig::Person;
use crate::step::{Gait, flat};
use crate::walk::turn::between;

/// The highest edge over the water hauled over (tried, §963).
pub const HIGHEST_OUT: Meters = Meters::new(0.25);
/// How near the edge the shoulders are for the hands to reach it, m, and how far round from facing it still serves, rad.
const NEAR: f64 = 0.5;
const ASKEW: f64 = 0.4;
/// How long the hands reach for the edge before the swimmer gives it up, s, and when each part of the reach ends: back from the
/// edge and up, and over it.
const GIVES_UP: f64 = 3.0;
const LIFTS: f64 = 0.19;
const OVERS: f64 = 0.38;
/// How near the edge a hand is to take hold of it: over or under it, and before it, m.
const HOLDS: f64 = 0.06;
const SHORT: f64 = 0.05;
/// How far past the edge, and from how far over it, what the hands will hold is looked for, m.
const PALM: f64 = 0.1;
const PROBE: f64 = 0.2;
/// How long they hang from both hands before the movement begins, s.
const HANGS: f64 = 1.0;
/// When the hands let go, s into the haul: in the frog's crouch, as they reach on (searched, §963).
const LETS_GO: f64 = 6.67;
/// How far past the edge the body is by then for the hands to let go, m; short of it they would slide back in (tried, §963).
const PAST_IT: f64 = 0.15;

/// The body hanging from its hands.
const HANGING: Pose = pose(1.0, [0.02, -0.05], 0.1, [0.15, 0.1, 0.4], 0.3);
/// The poses of the haul up to the frog's crouch, as [`super::POSES`] (searched, §963).
pub(super) const HAUL: [Pose; 9] = [
    pose(1.277, [0.251, -0.554], 0.369, [1.972, 0.000, 1.755], -0.335),
    pose(0.534, [-0.263, 0.500], 1.600, [0.329, 0.140, 1.048], -0.708),
    pose(1.108, [0.546, 0.294], 1.061, [0.213, 0.375, 1.157], -0.646),
    pose(0.192, [-0.163, 0.419], -0.201, [0.231, 0.457, 1.230], -0.141),
    pose(0.141, [0.093, -0.675], 0.378, [0.143, 0.312, 0.491], -0.528),
    pose(0.582, [-0.761, -0.155], 0.413, [-0.600, 0.063, 0.000], -1.000),
    pose(0.546, [-0.900, -0.933], 1.600, [-0.070, 0.043, 0.701], -0.770),
    pose(0.483, [-0.507, -0.764], 1.600, [1.333, 0.390, 0.019], -0.324),
    pose(1.188, [0.478, -0.637], 1.577, [2.073, 0.543, 0.000], 1.000),
];

/// A haul out of the water under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Haul {
    /// What the edge belongs to.
    on: BodyId,
    /// A point on the edge and the way over it, in its frame: a boat goes on with the water.
    at: DVec3,
    over: DVec3,
    /// Each hand's hold on it, left then right.
    holds: [Option<Grasp>; 2],
    /// How far they have come.
    stage: Stage,
}

/// How far a haul has come, with the time since that began, s.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
enum Stage {
    /// The hands reach for the edge.
    Reaches(f64),
    /// Both hold it, and the body hangs from them.
    Hangs(f64),
    /// Up and over: the climb has it ([`super::Mantle`]).
    Climbs(f64),
}

impl Haul {
    /// The point on the edge and the way over it, world; none once what it belonged to is gone.
    fn edge(&self, world: &World) -> Option<(DVec3, DVec3)> {
        let pose = world.pose(self.on)?;
        Some((pose.transform_point(self.at), flat(pose.rotation * self.over).normalize_or(DVec3::X)))
    }
}

impl Person {
    /// Begins to haul a swimmer out of the water over `edge`; [`Self::balance_posture`] then goes through it.
    ///
    /// # Errors
    /// Why it cannot be done from here.
    pub fn haul_out(&mut self, world: &World, edge: &Edge) -> Result<(), Refusal> {
        let level = self.afloat(world).filter(|_| self.is_swimming() && !self.is_out()).ok_or(Refusal::NotSwimming)?;
        let height = Meters::new(edge.at.y - level);
        if height > HIGHEST_OUT {
            return Err(Refusal::TooHigh(height - HIGHEST_OUT));
        }
        if height.value() < 0.0 {
            return Err(Refusal::TooLow(-height));
        }
        let over = flat(edge.over).normalize_or(DVec3::X);
        let shoulders = [Side::Left, Side::Right].map(|s| self.torso(world, s).map(|t| t.shoulder));
        let near = shoulders.iter().all(|s| s.is_some_and(|s| (edge.at - s).dot(over) < NEAR));
        // A swimmer lies along the way they go.
        let along = flat(self.trunk(world) * DVec3::Y).normalize_or(over);
        if self.haul.is_some() || self.mantle.is_some() || !near || between(along, over).abs() > ASKEW {
            return Err(Refusal::NotBefore);
        }
        // What the hands will hold: whatever lies under a point a hand's breadth past the edge.
        let above = edge.at + over * PALM + DVec3::Y * PROBE;
        let hand = self.body(Segment::HandLeft).ok_or(Refusal::NotBefore)?;
        let seen = world.first_between(hand, (above, above - DVec3::Y * (2.0 * PROBE)), Meters::new(0.0), &self.bodies);
        let (on, _) = seen.ok_or(Refusal::NotBefore)?;
        let pose = world.pose(on).ok_or(Refusal::NotBefore)?;
        let (at, over) = (pose.inverse().transform_point(edge.at), pose.rotation.inverse() * over);
        self.haul = Some(Haul { on, at, over, holds: [None; 2], stage: Stage::Reaches(0.0) });
        Ok(())
    }

    /// Whether the person is hauling themselves out of the water.
    #[must_use]
    pub const fn is_hauling_out(&self) -> bool {
        self.haul.is_some()
    }

    /// The posture of a swimmer who reaches for the edge or hangs from it, moved on by a step of the world; none for anyone else,
    /// or once the climb has them.
    pub(crate) fn hanging(&mut self, world: &World) -> Option<Posture> {
        let haul = self.haul?;
        let (edge, over) = haul.edge(world)?;
        let dt = world.settings().step.value();
        let stage = match haul.stage {
            _ if self.is_out() => return None,
            Stage::Reaches(_) if haul.holds.iter().all(Option::is_some) => Stage::Hangs(0.0),
            Stage::Reaches(t) => Stage::Reaches(t + dt),
            Stage::Hangs(t) if t < HANGS => Stage::Hangs(t + dt),
            Stage::Hangs(_) => {
                (self.swim, self.walk, self.gait) = (None, None, Gait::Standing);
                self.face(between(self.facing(), over));
                let [l, r] = self.on_the_edge(world, &haul, (edge, over));
                let held = |wrist, else_at: DVec3| self.anchor(world, wrist).map_or(else_at, |w| w.with_y(else_at.y));
                let wrists = [held(Joint::WristLeft, l), held(Joint::WristRight, r)];
                self.mantle = Some(Mantle::out(Rests::on(world, Some(haul.on), wrists)));
                Stage::Climbs(0.0)
            }
            Stage::Climbs(t) => Stage::Climbs(t + dt),
        };
        self.haul = Some(Haul { stage, ..haul });
        let wrists = self.on_the_edge(world, &haul, (edge, over));
        let by = match stage {
            Stage::Climbs(_) => return None,
            Stage::Hangs(_) => return Some(self.over_pose(world, &HANGING, wrists)),
            Stage::Reaches(t) if t < LIFTS => DVec3::Y * 0.25 - over * 0.12,
            Stage::Reaches(t) if t < OVERS => DVec3::Y * 0.25,
            Stage::Reaches(_) => DVec3::ZERO,
        };
        // The legs kick on, which keeps them square to the edge and at it till both hands hold.
        let mut posture = self.swimming(world, (over, 1.0), None)?;
        self.arms_to(world, wrists.map(|w| w + by), &mut posture);
        Some(posture)
    }

    /// Where the wrists go on the edge, left then right: abreast of the body.
    fn on_the_edge(&self, world: &World, haul: &Haul, (at, over): (DVec3, DVec3)) -> [DVec3; 2] {
        let c = self.centre_of_mass(world).0;
        let left = DVec3::Y.cross(over);
        // Once a hand holds, the other goes beside it.
        let [l, r] = &haul.holds;
        let held =
            |hold: &Option<Grasp>, wrist, out| hold.as_ref().and(self.anchor(world, wrist)).map(|w| w - left * out);
        let middle = held(l, Joint::WristLeft, OUT).or(held(r, Joint::WristRight, -OUT)).unwrap_or(c);
        let middle = flat(middle + over * (at - middle).dot(over)) + DVec3::Y * at.y;
        [OUT, -OUT].map(|out| middle + over * PAST + left * out + DVec3::Y * OVER)
    }

    /// Takes hold of the edge with each hand that has reached it, and lets go as the haul is over, or given up.
    pub(crate) fn hold_the_edge(&mut self, world: &mut World) {
        let Some(mut haul) = self.haul else { return };
        let edge = haul.edge(world);
        if let (Stage::Climbs(t), Some((at, over))) = (haul.stage, edge)
            && t > LETS_GO
            && !self.is_out()
        {
            let c = self.centre_of_mass(world).0 - at;
            if c.dot(over) < PAST_IT || c.y < 0.0 {
                // Not over yet: letting go now they would slide back in. They hang on and pull again.
                self.mantle = None;
                self.haul = Some(Haul { stage: Stage::Hangs(0.0), ..haul });
                return;
            }
        }
        let over = match haul.stage {
            Stage::Reaches(t) => t > GIVES_UP,
            Stage::Hangs(_) => false,
            Stage::Climbs(t) => t > LETS_GO || self.mantle.is_none(),
        };
        let Some((edge, way)) = edge.filter(|_| !over && !self.is_out()) else {
            for grasp in haul.holds.into_iter().flatten() {
                grasp.release(world);
            }
            self.haul = None;
            return;
        };
        if !matches!(haul.stage, Stage::Reaches(_)) {
            return;
        }
        let grip = pull_off(1.0, 1.0, false).value();
        for (side, hold) in [Side::Left, Side::Right].into_iter().zip(&mut haul.holds) {
            let Some(point) = self.grip_point(world, side).filter(|_| hold.is_none()) else { continue };
            let past = (point - edge).dot(way);
            if (point.y - edge.y).abs() < HOLDS && past > -SHORT {
                let at = point + way * (kn_math::det::max(past, 0.02) - past) + DVec3::Y * (edge.y + 0.01 - point.y);
                *hold = self.grasp(world, side, haul.on, at, [grip; 3]).ok();
            }
        }
        self.haul = Some(haul);
    }
}

impl Mantle {
    /// The climb out of the water, from the hands on the edge at `wrists`.
    const fn out(wrists: Rests) -> Self {
        Self { t: REACHES, wrists, bears: None, loose: 0.0, out: true }
    }
}
