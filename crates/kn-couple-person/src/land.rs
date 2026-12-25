//! Landing a drop (§4.1, PER-06 (a)): crouched in the air, the knees giving under a set ground force on touchdown,
//! then standing up into the standing law.
//!
//! - **In the air.** As soon as neither foot touches anything and the body falls faster than [`DROPPING`], the knees
//!   bend to [`AIR_LOWER`] with the ankles under the hips and the feet level, so the legs meet the ground bent: a
//!   straight knee holds a load of thousands of newtons through its short moment arm and does not yield
//!   (`docs/decisions.md` §402).
//! - **Absorbing.** From the first touch, the knees are held where they are, so their springs only damp,
//!   and the feet's supports ask the joints' static torques ([`crate::statics`]) for a ground force of [`FORCE`]
//!   body weights: the legs give under the drop at that force, clamped to each drive's strength. The ankles put the
//!   standing law's centre of pressure under the same force. The trunk leans ahead by [`TRUNK`] of the knees' bend,
//!   and further while the capture point lies behind the quiet-stance point, up to [`LEAN_MOST`], so the centre of
//!   mass stays over the feet as the hips go back.
//! - **Rising.** Once the centre of mass no longer goes down, the knees come back straight from the deepest bend
//!   along a minimum-jerk path over [`RISE`] (Flash & Hogan 1985), the feet carrying the body's weight, and the
//!   standing law takes over.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::fall::State;
use kn_person_balance::lipm::Stance;
use kn_person_body::Joint;
use kn_physics::World;

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::Gait;

/// The centre of mass's downward speed, m/s, past which a body with neither foot on anything crouches for its
/// landing: about 5 cm of free fall (estimate, `docs/decisions.md` §404).
const DROPPING: f64 = 1.0;
/// How far the hip is brought toward the ankle in the air, m: the knees bent about 40° (estimate, §404).
const AIR_LOWER: f64 = 0.06;
/// How far ahead of the hips the feet reach for each m/s the body flies on, s, and at most, m (estimates, §1267).
const AHEAD: f64 = 0.25;
const AHEAD_MOST: f64 = 0.35;
/// The ground force the legs give under while absorbing, over the body's weight (estimate, §404). From 1.5 m,
/// `v² / (2 (n − 1) g)` stops the body within 0.3 m at six body weights; the drives' strengths cap it well below that
/// once the knees are bent, so in the world the legs give further (to about 110° at the knee).
const FORCE: f64 = 6.0;
/// The trunk's lean ahead over the knees' bend (estimate, §404).
const TRUNK: f64 = 0.5;
/// How much further ahead the trunk leans for the capture point behind the standing law's quiet-stance point, rad/m
/// (estimate, §404): without it, a landing that left the body drifting back fell back as the knees straightened.
const LEAN_GAIN: f64 = 4.0;
/// The trunk's greatest lean, rad: 46° (estimate, §404); past it the trunk folded onto the thighs.
const LEAN_MOST: f64 = 0.8;
/// The centre of mass's upward speed, m/s, at which the drop counts as stopped (estimate, §404).
const STOPPED: f64 = 0.0;
/// How long the knees take to come back straight from the deepest bend, s (estimate, §404).
const RISE: f64 = 0.8;
/// The knees' bend past which the body counts as crouched for the fall machine's landing, rad: 20° (estimate,
/// §404).
const CROUCHED: f64 = 0.35;

/// Where a landing stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) enum Phase {
    /// Off the ground, crouched for the landing.
    Air,
    /// On the ground, the knees giving.
    Absorb,
    /// Standing back up from the knees' bend `from` (each leg's flexion about its first drive axis, rad), `t` s in.
    Rise { from: [f64; 2], t: f64 },
}

impl Person {
    /// The landing's posture, or none when no landing is under way: crouched in the air, absorbing, or rising
    /// (`state` the fall machine's). Moves the landing on by one step of the world.
    pub(crate) fn landing_posture(&mut self, world: &World, heading: DVec3, state: State) -> Option<Posture> {
        if !matches!(state, State::Standing | State::Airborne | State::Landing) {
            self.drop = None;
            return None;
        }
        let touching = [0, 1].map(|s| self.ground_under(world, Leg::of(s).foot).is_some());
        let falling = self.support.velocity.y - self.centre_of_mass(world).1.y;
        let drop = match self.drop {
            None if self.gait == Gait::Standing && !touching.iter().any(|t| *t) && falling > DROPPING => Phase::Air,
            None => return None,
            Some(Phase::Air) if touching.iter().any(|t| *t) => {
                self.support.starts_again();
                Phase::Absorb
            }
            Some(Phase::Absorb) if -falling >= STOPPED => {
                let from = [0, 1].map(|s| self.flexion(world, Leg::of(s).knee).unwrap_or(0.0));
                Phase::Rise { from, t: 0.0 }
            }
            Some(Phase::Rise { t, .. }) if t >= RISE => {
                self.drop = None;
                return None;
            }
            Some(d) => d,
        };
        if drop != Phase::Air {
            self.read_support(world);
        }
        let dt = world.settings().step.value();
        self.drop = Some(match drop {
            Phase::Rise { from, t } => Phase::Rise { from, t: t + dt },
            d => d,
        });
        Some(match drop {
            Phase::Air => self.crouched_in_air(world, heading),
            Phase::Absorb => self.absorbing(world, heading, None),
            Phase::Rise { from, t } => self.absorbing(world, heading, Some((from, t))),
        })
    }

    /// Whether the knees are bent enough to count as a crouched landing: both past [`CROUCHED`].
    pub(crate) fn crouched(&self, world: &World) -> bool {
        [Joint::KneeLeft, Joint::KneeRight]
            .iter()
            .all(|k| self.neutral_flexion(world, *k).is_some_and(|f| f > CROUCHED))
    }

    /// In the air: each ankle under its hip, the hip brought [`AIR_LOWER`] toward it, the feet level as they spawned.
    pub(crate) fn crouched_in_air(&self, world: &World, heading: DVec3) -> Posture {
        let mut posture = Posture::default();
        // As far ahead as the body flies on over what they left, which goes on too, while the legs give.
        let (c, v) = self.centre_of_mass(world);
        let v = crate::step::flat(v - self.support.velocity);
        let ahead = (v * AHEAD).clamp_length_max(AHEAD_MOST);
        for side in [0, 1] {
            let leg = Leg::of(side);
            let Some(hip) = self.anchor(world, leg.hip) else { continue };
            let reach = self.leg_reach(leg) - AIR_LOWER;
            // Under the centre of mass: a body that tips has it off its hips.
            let under = crate::step::flat(c - hip).dot(heading) * heading;
            let bend = self.bend_to(world, leg, hip - DVec3::Y * reach + under + ahead);
            if let Some((h, k)) = bend.and_then(|b| self.bend_offsets(world, leg, b)) {
                set(&mut posture, leg.hip, h);
                set(&mut posture, leg.knee, k);
            }
            let foot = self.spawned.get(leg.foot.index()).copied();
            if let Some(a) = foot.and_then(|f| self.foot_offset(world, leg, f)) {
                set(&mut posture, leg.ankle, a);
            }
        }
        posture
    }

    /// On the ground: the standing law's feet, the knees held where they stand (absorbing) or on their way back from
    /// `rise`'s bend, the pelvis leaning ahead with them, and the feet's supports asking for [`FORCE`] body weights
    /// while absorbing, the weight while rising.
    fn absorbing(&mut self, world: &World, heading: DVec3, rise: Option<([f64; 2], f64)>) -> Posture {
        let (mut posture, xi, heel, toe) = self.both_feet(world, heading);
        // Coming off the feet's edge, a landing is stepped out of ([`crate::step`]).
        let margin = Stance::of(&self.layout).hip_margin();
        if rise.is_some() && self.stepping && (xi > toe + margin || xi < heel - margin) {
            (self.drop, self.stumbles) = (None, true);
            self.call_step(world, heading);
        }
        let lead = Stance::of(&self.layout).lead.value();
        let share = match rise {
            Some((_, t)) => 1.0 - crate::step::minimum_jerk(t / RISE),
            None => 1.0,
        };
        let force = if rise.is_some() { 1.0 } else { FORCE };
        // The ankles' torques too: the standing law's centre of pressure under the ground force asked for.
        for t in posture.ankle_torques.iter_mut().flatten() {
            *t *= force;
        }
        for f in posture.feet.iter_mut().flatten() {
            f.force *= force;
        }
        let mut bent = 0.0;
        let now = [0, 1].map(|s| self.flexion(world, Leg::of(s).knee).unwrap_or(0.0));
        let mean = |k: [f64; 2]| 0.5 * k.iter().sum::<f64>();
        // They straighten together: held each to its own way up, the longer leg took the weight and pushed them over sideways.
        let up = rise.map_or(0.0, |(from, _)| mean(from) * share - mean(now));
        for side in [0, 1] {
            let leg = Leg::of(side);
            let knee = now.get(side).copied().unwrap_or(0.0) + up;
            if let Some(axis) = self.axes.get(leg.knee.index()).and_then(|a| a.first().copied()) {
                set(&mut posture, leg.knee, DQuat::from_axis_angle(axis, knee));
            }
            bent += 0.5 * self.neutral_flexion(world, leg.knee).map_or(0.0, |f| det::max(f, 0.0));
        }
        let lean = DQuat::from_axis_angle(
            DVec3::Y.cross(heading).normalize_or(DVec3::Z),
            det::clamp(TRUNK * bent + LEAN_GAIN * (lead - xi), 0.0, LEAN_MOST),
        );
        for hip in [Joint::HipLeft, Joint::HipRight] {
            if let Some(o) = self.pelvis_over(world, hip, lean * self.upright) {
                set(&mut posture, hip, o);
            }
        }
        posture
    }

    /// The hip `joint`'s offset that holds the pelvis at the world rotation `pelvis`, the thigh as it stands.
    pub(crate) fn pelvis_held(&self, world: &World, joint: Joint, pelvis: DQuat) -> Option<DQuat> {
        let thigh = world.pose(self.body(joint.child())?)?.rotation;
        let rest = *self.rest.get(joint.index())?;
        Some(pelvis.inverse() * thigh * rest.inverse())
    }

    /// [`Self::pelvis_held`] about the hip's flexion axis alone, at rest about the others: standing on both feet the legs stay side by side
    /// under the pelvis, and hold it over the feet's middle. Free to lean, they let the body drift off sideways as it rose.
    pub(crate) fn pelvis_over(&self, world: &World, joint: Joint, pelvis: DQuat) -> Option<DQuat> {
        let held = self.pelvis_held(world, joint, pelvis)?;
        let flexes = self.axes.get(joint.index())?.first().copied()?;
        Some(DQuat::from_axis_angle(flexes, held.to_scaled_axis().dot(flexes)))
    }

    /// The leg's full length, hip to ankle, m.
    fn leg_reach(&self, leg: Leg) -> f64 {
        let at = |j: Joint| self.layout.joint(j).map(|p| p.anchor);
        match (at(leg.hip), at(leg.knee), at(leg.ankle)) {
            (Some(h), Some(k), Some(a)) => (k - h).length() + (a - k).length(),
            _ => 0.0,
        }
    }
}

/// Sets `joint`'s offset in `posture`.
fn set(posture: &mut Posture, joint: Joint, q: DQuat) {
    if let Some(o) = posture.offsets.get_mut(joint.index()) {
        *o = q;
    }
}
