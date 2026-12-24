//! Both hands at one's work, and the trunk bent as far over it as they need (decisions §1215).
//!
//! A hand's reach ([`Person::reach_posture`]) adds what lean it lacks to the trunk as it stands: right for a hand that touches something and is done. Held there, the lean it lacks shrinks as
//! the trunk leans, and the trunk hangs half way. Somebody at work bends once and stays bent. So here the bend is found from the trunk upright over the pelvis, for both hands in turn, with
//! some of the arms left over, and each arm is then solved from where the trunk is. Work lower or further off than the back bends to by itself bends the hips as well, the legs going back under
//! the weight by the standing law.

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Segment};
use kn_person_interact::reach::{Grip, Torso, reach};
use kn_person_motion::limb::{Limb, Refusal};
use kn_physics::World;
use kn_units::Radians;

use crate::hands::arm_of;
use crate::hold::Posture;
use crate::rig::Person;

/// How much of an arm is left over once the trunk is bent, m, and the most the trunk bends, rad (estimates).
/// How far a hand leads the tool it is driving, m: the arm reaches for where the tool is going, not where it is, and
/// the grip carries it along (an estimate, §1116).
const LEADS: f64 = 0.12;
const SPARE: f64 = 0.04;
const MOST: f64 = 0.7;
/// How far the back bends before the hips do, how far they do at most, rad, and how fast, rad/s (estimates).
const BACK: f64 = 0.4;
const HIPS: f64 = 0.8;
const BENDS: f64 = 0.8;
/// And back up, rad/s: half as fast, for the trunk's swing up carries the hips forward, and at 0.8 it took them a step ahead now and then.
const RISES: f64 = 0.4;
/// How far inside its length an arm is kept that would go further, m.
const INSIDE: f64 = 0.005;
/// How far a hand turns on what it holds, a little further each time, rad.
const TURNS: [f64; 10] = [0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8, 1.0, -1.0];
/// How fast a joint of an arm at work is turned at most, rad/s: about what a quick reach turns the elbow at (an estimate).
const TURNS_AT: f64 = 6.0;
/// How much stiffer an arm is held with a tool in its hand (an estimate: a kilogram beyond the wrist where the hand is half of one).
const STIFFER: f64 = 4.0;

/// What the hands, left then right, are at.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AtWork {
    /// Where each goes, where it goes anywhere.
    pub grips: [Option<Grip>; 2],
    /// Whether nothing holds it there, so that it corrects its own miss.
    pub free: [bool; 2],
    /// What bears on it and where, N, world, where something does.
    pub loads: [Option<(DVec3, DVec3)>; 2],
    /// Where each is on its way to, where that is further on: the trunk bends for that, so a hand that is about to
    /// reach down the shaft is leaned for before it moves (`docs/decisions.md` §1116).
    pub toward: [Option<DVec3>; 2],
}

impl Person {
    /// Sets the arms in `posture` to do what `hands` are to, and the trunk bent as they need. Whether each is within reach and nothing stands between.
    pub fn work(&mut self, world: &World, hands: &AtWork, posture: &mut Posture) -> [bool; 2] {
        let AtWork { grips, toward, free, loads } = hands;
        for (slot, load) in posture.hands.iter_mut().zip(loads) {
            *slot = load.or(*slot);
        }
        // What is in the hand is moved with it: the arm is set as much stiffer as it is heavier.
        if loads.iter().any(Option::is_some) {
            posture.arms = Some((STIFFER, 1.0));
        }
        let sides = [Side::Left, Side::Right];
        let (mut reached, mut far) = ([false; 2], false);
        let (Some(lumbar), Some(pelvis)) = (self.anchor(world, Joint::Lumbar), self.upright(world)) else {
            return reached;
        };
        let arm = Limb::arm(&self.layout);
        let bent = |lean: DQuat, now: &Torso| {
            let shoulder = now.rotation.inverse() * (now.shoulder - now.lumbar);
            let rotation = lean * pelvis;
            Torso { rotation, lumbar, shoulder: lumbar + rotation * shoulder }
        };
        // The second hand's bend may take the first out of its reach: twice round.
        let mut lean = DQuat::IDENTITY;
        let led = [0, 1].map(|k: usize| {
            let to = toward.get(k).copied().flatten();
            grips.get(k).copied().flatten().map(|g| match to {
                Some(to) => Grip { point: g.point + (to - g.point).clamp_length_max(LEADS), ..g },
                None => g,
            })
        });
        let bound = [0, 1].map(|k: usize| {
            let to = toward.get(k).copied().flatten();
            grips.get(k).copied().flatten().map(|g| Grip { point: to.unwrap_or(g.point), ..g })
        });
        for (side, grip) in sides.into_iter().zip(bound).chain(sides.into_iter().zip(bound)) {
            let (Some(grip), Some(now)) = (grip, self.torso(world, side)) else { continue };
            let from = bent(lean, &now);
            let point = grip.point + (grip.point - from.shoulder).normalize_or_zero() * SPARE;
            if let Ok(r) = reach(&arm, side, &from, &Grip { point, ..grip }, Radians::new(MOST)) {
                lean = r.lean * lean;
            }
        }
        for (k, (side, grip)) in sides.into_iter().zip(&led).enumerate() {
            let (Some(grip), Some(now)) = (grip, self.torso(world, side)) else { continue };
            let aimed = if free.get(k).is_some_and(|f| *f) { self.trimmed(world, side, grip) } else { *grip };
            let none = Radians::new(0.0);
            let across = self.turned() * DVec3::Z;
            // From where the trunk is, or while it is on its way, from where it will be.
            // Where the wrist will not go so far, the hand turns on the handle; past the arm's length it goes as far as that.
            let solve = |turn: f64, short: f64| {
                let point = aimed.point + (now.shoulder - aimed.point).normalize_or_zero() * short;
                let aimed = Grip { point, hand: DQuat::from_axis_angle(across, turn) * aimed.hand };
                reach(&arm, side, &now, &aimed, none)
                    .map(|r| (r, now))
                    .or_else(|_| reach(&arm, side, &bent(lean, &now), &aimed, none).map(|r| (r, bent(lean, &now))))
            };
            let mut solved = solve(0.0, 0.0);
            let mut short = 0.0;
            if let Err(Refusal::OutOfReach { distance, reach }) = solved {
                far = true;
                short = distance.value() - reach.value() + INSIDE;
                solved = solve(0.0, short);
            }
            for turn in TURNS {
                if solved.is_err() {
                    solved = solve(turn, short);
                }
            }
            if let Ok((mut r, from)) = solved
                && !self.behind(world, side, &from, &aimed, &r)
            {
                r.lean = DQuat::IDENTITY;
                self.set_arm(side, &r, posture);
                if let Some(slot) = reached.get_mut(k) {
                    *slot = true;
                }
            }
        }
        self.goes_on(world, hands, posture, reached);
        self.bend.1 = if far { HIPS } else { lean.angle_between(DQuat::IDENTITY) + self.bend.0 - BACK };
        if lean != DQuat::IDENTITY
            && let Some(spawn) = self.facing_x(Segment::Pelvis)
            && let Some(o) = posture.offsets.get_mut(Joint::Lumbar.index())
        {
            *o = spawn.inverse() * (pelvis.inverse() * lean * pelvis) * spawn;
        }
        reached
    }

    /// Each arm at work goes on from how it was last held, no joint faster than [`TURNS_AT`]: where no way of holding it was found this step, as it was. Set anew
    /// each step, it jumped wherever the wrist or the elbow came to another way round, and hung for the steps that found none (§1270).
    fn goes_on(&mut self, world: &World, hands: &AtWork, posture: &mut Posture, reached: [bool; 2]) {
        let (held, last) = &mut self.worked;
        let (now, step) = (world.steps(), world.settings().step.value());
        if now > *last + 1 {
            *held = [[None; 3]; 2];
        }
        *last = now;
        let sides = [Side::Left, Side::Right];
        for (((side, held), found), grip) in sides.into_iter().zip(held.iter_mut()).zip(reached).zip(&hands.grips) {
            for (joint, was) in arm_of(side).0.into_iter().zip(held.iter_mut()) {
                let Some(o) = posture.offsets.get_mut(joint.index()) else { continue };
                *was = match (*was, grip, found) {
                    (_, None, _) | (None, _, false) => None,
                    (None, _, true) => Some(*o),
                    (Some(was), _, false) => Some(was),
                    (Some(was), _, true) => {
                        let far = was.angle_between(*o);
                        Some(if far > TURNS_AT * step { was.slerp(*o, TURNS_AT * step / far) } else { *o })
                    }
                };
                if let Some(q) = was {
                    *o = *q;
                }
            }
        }
    }

    /// Whether a hand was at work on something over the last step.
    pub(crate) fn at_work(&self, world: &World) -> bool {
        let (held, last) = &self.worked;
        world.steps() <= *last + 1 && held.iter().flatten().any(Option::is_some)
    }

    /// The hips' bend, gone on by `step` s toward what the work last asked for, rad. Unasked, it goes.
    pub(crate) fn bends(&mut self, step: f64) -> f64 {
        let (now, want) = self.bend;
        let now = now + (want.clamp(0.0, HIPS) - now).clamp(-RISES * step, BENDS * step);
        self.bend = (now, 0.0);
        now
    }

    /// The pelvis's rotation from standing upright facing +x.
    fn upright(&self, world: &World) -> Option<DQuat> {
        Some(world.pose(self.body(Segment::Pelvis)?)?.rotation * self.facing_x(Segment::Pelvis)?.inverse())
    }
}
