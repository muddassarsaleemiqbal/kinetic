//! The stance leg's lift (`docs/decisions.md` §441): up steep ground and stairs the stance knee does the climb's work,
//! holding the hip over the line from the stance ankle to the next footfall, and the pelvis leans forward over it.
//!
//! - **The line.** The hip is asked to stand a straight leg's length over the line from the stance ankle to the next
//!   footfall's ankle, where the hip is along the heading: `y* = y_ankle + k d + L`, `k` the line's pitch and `d` the
//!   hip's way past the ankle. Behind the ankle uphill that is lower than a straight leg holds it, so the knee bends
//!   to `r* = |(Δxz, y* − y_ankle)|` (the law of cosines, [`crate::leg`]); past it the leg is straight. The centre of
//!   mass held at one height over the line walks the slope as the level (Kajita et al., "The 3D linear inverted
//!   pendulum mode", *IROS* 2001), so the knee's extension from a bent landing does the lifting work that the vault
//!   over a straight leg cannot.
//! - **The hip's way to it.** The hip–ankle distance asked moves from the leg's own at touchdown toward `r*` at a rate
//!   that changes by at most [`ACCELERATION`] a second, up to [`Climb::rises`] extending and [`Climb::sinks`] bending: a
//!   knee landed bent and straightened at once under a body already rising throws it off its foot (§428).
//! - **The lean.** The pelvis (and the trunk on it) leans forward by [`Climb::leans`] of the pitch, to at most [`LEAN_MOST`],
//!   so the weight comes over the knee and the hip's extensors share the lift (stair ascent's trunk flexion; McFadyen
//!   & Winter, "An integrated biomechanical analysis of normal stair ascent and descent", *J. Biomech.* 21, 1988).
//!   Upright, the stance knee carried 190 N·m of its 210 N·m at 80° up a stair; leaned, about 130 N·m.
//! - **Down.** The same knee lets the hip down in time for the front foot to reach lower ground ([`super::down`]), and the
//!   pelvis leans back.
//! - **Gentle and steep.** Below [`Climb::gentle`] the walk is as before (§428): the straight leg vaults, the speed paying for
//!   the climb through the slope's pull in the capture point's law, the step shortened. Above [`Climb::steep`] the lift and
//!   the lean hold, and neither the pull nor the shortening; between, each is shared by [`Climb::steepness`]. Knee flexion
//!   and the knee extensors' work grow with the grade (Lay, Hass & Gregor, "The effects of sloped surfaces on
//!   locomotion: a kinematic and kinetic analysis", *J. Biomech.* 39, 2006).

use kn_math::{DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_person_motion::Cadence;
use kn_physics::World;
use kn_units::Meters;

use super::Ground;
use super::{down, pitch};
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::flat;

/// How the stance knee and the pelvis take a climb.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Climb {
    /// The pitch up to which the straight leg's vault carries it at a brisk walk, and from which the knee does it all.
    gentle: f64,
    steep: f64,
    /// How much less the first, and what lies between the two, are at a slow walk, over themselves: the less speed there is to
    /// pay for the climb, the sooner the knee lifts.
    slow_less: [f64; 2],
    /// How much shorter than straight the stance leg stands, over its length, when the lift begins to straighten it whatever the
    /// pitch, and wholly at twice that.
    bent: f64,
    /// The fastest the asked hip–ankle distance grows, m/s, and how much faster over the speed the ground rises under the walk.
    rises: f64,
    rises_with: f64,
    /// The fastest it shrinks, m/s.
    sinks: f64,
    /// The pelvis's forward lean over the pitch, rad per unit pitch.
    leans: f64,
    /// How much of the pendulum's shift the centre of pressure is asked for, and the most of it, m ([`super::pitch`]).
    pub(super) pulls: f64,
    pub(super) farthest: f64,
    /// The first step from standing, over a whole one's length.
    pub(super) first: f64,
    /// How much shorter a step is planned, over the ground's rise over its run.
    pub(super) shorter: f64,
    /// How far inside of the next footfall, across the heading, the capture point is brought at the least, m (§1219).
    pub(super) inside: f64,
}

/// Up a step's face or a stair, and on level ground (estimates, §441 and §585; about 6.8° and 11.3°, read ankle to ankle; bent
/// past about 45°, for a walk's own landing bends it less).
pub(crate) const STEPS: Climb = Climb {
    gentle: 0.12,
    steep: 0.20,
    slow_less: [0.0; 2],
    bent: 0.08,
    rises: 0.35,
    rises_with: 0.0,
    sinks: 0.5,
    leans: 0.8,
    pulls: 1.0,
    farthest: 1.0,
    first: 0.5,
    shorter: 2.0,
    inside: 0.0,
};
/// Up a slope: searched in the engine over walks from level ground onto slopes of 1 in 17 to 1 in 4 and from standing on them, at 0.4 to
/// 1.3 m/s, and out of water (§960). The knee straightens half as fast: straightened faster it throws the body up, and the unloaded foot slides
/// back down the slope. The body's vault over a straight leg costs it more speed than the pull alone, and past the heel there is
/// no centre of pressure to ask for.
pub(crate) const RAMP: Climb = Climb {
    gentle: 0.046,
    steep: 0.293,
    slow_less: [0.262, 0.157],
    bent: 0.015,
    rises: 0.141,
    rises_with: 0.407,
    sinks: 0.449,
    leans: 0.941,
    pulls: 1.217,
    farthest: 0.084,
    first: 0.651,
    shorter: 1.596,
    inside: 0.06,
};
/// The ground's rise over its run from which it counts as a slope up.
pub(super) const SLOPED: f64 = 0.04;
/// How far off one line the ground ahead may lie to count as a slope, not steps, m (estimate, §960).
const UNEVEN: f64 = 0.02;
/// The brisk walk and the slow one [`Climb`]'s are given for, m/s.
const BRISK: f64 = 1.2;
const SLOW: f64 = 0.4;

impl Climb {
    /// Up the ground's rise `k` over the next `run` m from `from` along `heading`: a slope where it lies along one line, steps where
    /// it does not.
    pub(super) fn ahead(k: f64, (from, along): (DVec3, DVec3), ground: &impl Ground) -> Self {
        let run = along.length();
        let smooth = [0.25, 0.5, 0.75].iter().all(|s| {
            let p = from + along * *s;
            (ground.height(p.x, p.z) - from.y - k * run * s).abs() < UNEVEN
        });
        if k > SLOPED && smooth { RAMP } else { STEPS }
    }

    /// How far pitch `k` lies from gentle to steep for a walk at `speed`, 0 to 1.
    pub(crate) fn steepness(&self, k: f64, speed: f64) -> f64 {
        let slow = det::clamp((BRISK - speed) / (BRISK - SLOW), 0.0, 1.0);
        let [first, between] = self.slow_less;
        let gentle = self.gentle * (1.0 - first * slow);
        det::clamp((k - gentle) / ((self.steep - self.gentle) * (1.0 - between * slow)), 0.0, 1.0)
    }
}

/// The shortest step up a slope from standing on it, for the reference's stature, m, and that stature, m (tried, §964: 0.35 to 0.54).
const LONG: f64 = 0.48;
const STATURE: f64 = 1.755;

/// How fast its rate may change, m/s² (estimate, §441).
const ACCELERATION: f64 = 2.0;
/// The fastest it shrinks walking down, m/s, and how fast its rate may change there, m/s² (estimates, §800).
const DOWN_RATE: f64 = 1.0;
const DOWN_ACCELERATION: f64 = 4.0;
/// The shortest it is asked, over the leg's length: a knee bent past about 120° carries no body (as [`crate::leg`]'s).
const SHORTEST: f64 = 0.45;
/// The most it leans, rad: 20° (estimate, §441).
const LEAN_MOST: f64 = 0.35;
/// How fast the lean changes, rad/s (estimate, §441).
const LEAN_RATE: f64 = 0.5;
/// The stance knee's lift under way: the leg, the hip–ankle distance asked and its rate.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Lift {
    side: usize,
    reach: f64,
    rate: f64,
}

/// The footfall a standing leg works toward.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Next {
    /// Its ankle, world.
    pub(super) to: DVec3,
    /// How long until it, s.
    pub(super) left: f64,
    /// What the way down to it asks, where it lies lower.
    pub(super) way: down::Way,
}

impl Person {
    /// The step of `cadence` along `heading` on the ground there: on a slippery floor quick and short (§966); up a slope a slow walk's is no shorter than [`LONG`] (§964). Shorter ones leave the body beside the standing foot for longer than its fall to that side allows.
    pub(super) fn strides_up(&self, world: &World, cadence: Cadence, heading: DVec3, ground: &impl Ground) -> Cadence {
        let cadence = cadence.gripped(self.footing());
        let c = self.centre_of_mass(world).0;
        let (from, along) = (c.with_y(ground.height(c.x, c.z)), heading * super::AHEAD);
        let ahead = from + along;
        let rise = (ground.height(ahead.x, ahead.z) - from.y) / super::AHEAD;
        if Climb::ahead(rise, (from, along), ground) != RAMP {
            return cadence;
        }
        cadence.striding(Meters::new(LONG * self.layout.build.stature().value() / STATURE))
    }

    /// The stance knee's offset for leg `side` walking to the next footfall along `heading`: `gentle` (the knee's return from its landing, [`Person::knee_return`]'s) turned toward the lift's by the line's
    /// [`Climb::steepness`], or by how bent the knee still is ([`Climb::bent`]), and the lift moved on by a step of the world. None (and
    /// no lift kept) over gentle ground on a leg near straight.
    pub(crate) fn stance_lift(
        &mut self,
        world: &World,
        side: usize,
        (Next { to, left, way }, heading): (Next, DVec3),
        gentle: DQuat,
    ) -> Option<DQuat> {
        let leg = Leg::of(side);
        let (a, h) = (self.ankle(world, leg.ankle)?, self.anchor(world, leg.hip)?);
        let k = pitch::pitch(a, to, heading);
        let (l1, l2) = self.leg_lengths(leg)?;
        let full = l1 + l2;
        // Onto a flight's top the line is level, but the knee that came up the last riser is still bent.
        let short = 1.0 - (h - a).length() / full;
        let mut walk = self.walk?;
        let speed = walk.cadence.speed.value();
        let climb = way.climbs;
        let steep = det::max(
            det::max(climb.steepness(k, speed), down::share(k)),
            det::clamp((short - climb.bent) / climb.bent, 0.0, 1.0),
        );
        if steep <= 0.0 {
            walk.lift = None;
            self.walk = Some(walk);
            return None;
        }
        let (height, sink, most) = if k < 0.0 {
            (way.hip_height((a, to), full, left), DOWN_RATE, DOWN_ACCELERATION)
        } else {
            (k * (h - a).dot(heading) + full, climb.sinks, ACCELERATION)
        };
        let wanted = det::clamp(det::hypot(flat(h - a).length(), height), SHORTEST * full, full);
        let dt = world.settings().step.value();
        let Lift { reach, rate, .. } =
            walk.lift.filter(|l| l.side == side).unwrap_or(Lift { side, reach: (h - a).length(), rate: 0.0 });
        let rises = climb.rises + climb.rises_with * det::max(k, 0.0) * speed;
        let asked = if dt > 0.0 { det::clamp((wanted - reach) / dt, -sink, rises) } else { 0.0 };
        let rate = rate + det::clamp(asked - rate, -most * dt, most * dt);
        let reach = det::clamp(reach + rate * dt, SHORTEST * full, full);
        walk.lift = Some(Lift { side, reach, rate });
        self.walk = Some(walk);
        let lifted = self.knee_offset(leg, self.bend_for(leg, full - reach))?;
        Some(gentle.slerp(lifted, steep))
    }

    /// The offset for hip `joint` that holds the pelvis leaned forward over the line from the stance ankle `st` to the
    /// next footfall by its [`Climb::steepness`] (upright over gentle or level ground, back downhill), the lean moved on
    /// by a step of the world.
    pub(crate) fn pelvis_lean(
        &mut self,
        world: &World,
        joint: Joint,
        (st, Next { to, way, .. }): (DVec3, Next),
        heading: DVec3,
    ) -> Option<DQuat> {
        let k = pitch::pitch(st, to, heading);
        let mut walk = self.walk?;
        let steep = way.climbs.steepness(k, walk.cadence.speed.value());
        let target = if k < 0.0 {
            -way.leans * k * down::share(k)
        } else {
            det::clamp(way.climbs.leans * k * steep, 0.0, LEAN_MOST)
        };
        let most = LEAN_RATE * world.settings().step.value();
        walk.lean += det::clamp(target - walk.lean, -most, most);
        self.walk = Some(walk);
        // As [`Person::pelvis_upright`], with the upright turned forward about the axis across the heading.
        let thigh = world.pose(self.body(joint.child())?)?.rotation;
        let rest = *self.rest.get(joint.index())?;
        let leaned = DQuat::from_axis_angle(DVec3::Y.cross(heading).normalize_or(DVec3::Z), walk.lean) * self.upright;
        Some(leaned.inverse() * thigh * rest.inverse())
    }
}

#[cfg(test)]
mod tests {
    use super::{RAMP, STEPS};

    /// Gentle ground keeps the vault, steep ground the lift, and between they are shared in proportion.
    #[test]
    fn steepness_from_gentle_to_steep() {
        for (climb, half) in [(STEPS, 0.16), (RAMP, 0.1695)] {
            assert_eq!(climb.steepness(0.0, 1.2), 0.0);
            assert_eq!(climb.steepness(-0.3, 1.2), 0.0);
            assert_eq!(climb.steepness(0.045, 1.2), 0.0);
            assert!((climb.steepness(half, 1.2) - 0.5).abs() < 1e-12);
            assert_eq!(climb.steepness(0.64, 1.2), 1.0);
        }
        // Up a slope, the slower the walk, the more of the climb the knee does.
        let at = |speed: f64| RAMP.steepness(0.1, speed);
        assert!(at(0.4) > at(0.8) && at(0.8) > at(1.2));
    }
}
