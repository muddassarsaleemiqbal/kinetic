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
//!   that changes by at most [`ACCELERATION`] a second, up to [`RISE_RATE`] extending and [`SINK_RATE`] bending: a
//!   knee landed bent and straightened at once under a body already rising throws it off its foot (§428).
//! - **The lean.** The pelvis (and the trunk on it) leans forward by [`LEAN`] of the pitch, to at most [`LEAN_MOST`],
//!   so the weight comes over the knee and the hip's extensors share the lift (stair ascent's trunk flexion; McFadyen
//!   & Winter, "An integrated biomechanical analysis of normal stair ascent and descent", *J. Biomech.* 21, 1988).
//!   Upright, the stance knee carried 190 N·m of its 210 N·m at 80° up a stair; leaned, about 130 N·m.
//! - **Down.** The same knee lets the hip down in time for the front foot to reach lower ground ([`super::down`]), and the
//!   pelvis leans back.
//! - **Gentle and steep.** Below [`GENTLE`] the walk is as before (§428): the straight leg vaults, the speed paying for
//!   the climb through the slope's pull in the capture point's law, the step shortened. Above [`STEEP`] the lift and
//!   the lean hold, and neither the pull nor the shortening; between, each is shared by [`steepness`]. Knee flexion
//!   and the knee extensors' work grow with the grade (Lay, Hass & Gregor, "The effects of sloped surfaces on
//!   locomotion: a kinematic and kinetic analysis", *J. Biomech.* 39, 2006).

use kn_math::{DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_physics::World;

use super::{down, pitch};
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::flat;

/// The fastest the asked hip–ankle distance grows, m/s (estimate, §441).
const RISE_RATE: f64 = 0.35;
/// The fastest it shrinks, m/s (estimate, §441).
const SINK_RATE: f64 = 0.5;
/// How fast its rate may change, m/s² (estimate, §441).
const ACCELERATION: f64 = 2.0;
/// The fastest it shrinks walking down, m/s, and how fast its rate may change there, m/s² (estimates, §800).
const DOWN_RATE: f64 = 1.0;
const DOWN_ACCELERATION: f64 = 4.0;
/// The shortest it is asked, over the leg's length: a knee bent past about 120° carries no body (as [`crate::leg`]'s).
const SHORTEST: f64 = 0.45;
/// The pelvis's forward lean over the line's pitch, rad per unit pitch (estimate, §441).
const LEAN: f64 = 0.8;
/// The most it leans, rad: 20° (estimate, §441).
const LEAN_MOST: f64 = 0.35;
/// How fast the lean changes, rad/s (estimate, §441).
const LEAN_RATE: f64 = 0.5;
/// The pitch up to which the straight leg's vault carries the climb: about 6.8° (estimate, §441). The pitch is read
/// ankle to ankle, so on a 5° slope it strays to 0.11 as the rear heel lifts.
const GENTLE: f64 = 0.12;
/// The pitch from which the stance knee carries it all: about 11.3° (estimate, §441).
const STEEP: f64 = 0.20;
/// How much shorter than straight the stance leg stands, over its length, when the lift begins to straighten it on level
/// ground too, and wholly at twice that: a knee bent past about 45° (estimate, §585). A walk's own landing bends it less.
const BENT: f64 = 0.08;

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

/// How far pitch `k` lies from gentle to steep, 0 to 1 ([`GENTLE`], [`STEEP`]).
pub(crate) fn steepness(k: f64) -> f64 {
    det::clamp((k - GENTLE) / (STEEP - GENTLE), 0.0, 1.0)
}

impl Person {
    /// The stance knee's offset for leg `side` walking to the next footfall along `heading`: `gentle` (the knee's return from its landing, [`Person::knee_return`]'s) turned toward the lift's by the line's
    /// [`steepness`], or by how bent the knee still is ([`BENT`]), and the lift moved on by a step of the world. None (and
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
        let steep = det::max(det::max(steepness(k), down::share(k)), det::clamp((short - BENT) / BENT, 0.0, 1.0));
        let mut walk = self.walk?;
        if steep <= 0.0 {
            walk.lift = None;
            self.walk = Some(walk);
            return None;
        }
        let (height, sink, most) = if k < 0.0 {
            (way.hip_height((a, to), full, left), DOWN_RATE, DOWN_ACCELERATION)
        } else {
            (k * (h - a).dot(heading) + full, SINK_RATE, ACCELERATION)
        };
        let wanted = det::clamp(det::hypot(flat(h - a).length(), height), SHORTEST * full, full);
        let dt = world.settings().step.value();
        let Lift { reach, rate, .. } =
            walk.lift.filter(|l| l.side == side).unwrap_or(Lift { side, reach: (h - a).length(), rate: 0.0 });
        let asked = if dt > 0.0 { det::clamp((wanted - reach) / dt, -sink, RISE_RATE) } else { 0.0 };
        let rate = rate + det::clamp(asked - rate, -most * dt, most * dt);
        let reach = det::clamp(reach + rate * dt, SHORTEST * full, full);
        walk.lift = Some(Lift { side, reach, rate });
        self.walk = Some(walk);
        let lifted = self.knee_offset(leg, self.bend_for(leg, full - reach))?;
        Some(gentle.slerp(lifted, steep))
    }

    /// The offset for hip `joint` that holds the pelvis leaned forward over the line from the stance ankle `st` to the
    /// next footfall by its [`steepness`] (upright over gentle or level ground, back downhill), the lean moved on
    /// by a step of the world.
    pub(crate) fn pelvis_lean(
        &mut self,
        world: &World,
        joint: Joint,
        (st, Next { to, way, .. }): (DVec3, Next),
        heading: DVec3,
    ) -> Option<DQuat> {
        let k = pitch::pitch(st, to, heading);
        let target =
            if k < 0.0 { -way.leans * k * down::share(k) } else { det::clamp(LEAN * k * steepness(k), 0.0, LEAN_MOST) };
        let most = LEAN_RATE * world.settings().step.value();
        let mut walk = self.walk?;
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
    use super::steepness;

    /// Gentle ground keeps the vault, steep ground the lift, and between they are shared in proportion.
    #[test]
    fn steepness_from_gentle_to_steep() {
        assert_eq!(steepness(0.0), 0.0);
        assert_eq!(steepness(-0.3), 0.0);
        assert_eq!(steepness(0.0875), 0.0);
        assert!((steepness(0.16) - 0.5).abs() < 1e-12);
        assert!((steepness(0.176) - 0.7).abs() < 1e-3);
        assert_eq!(steepness(0.64), 1.0);
    }
}
